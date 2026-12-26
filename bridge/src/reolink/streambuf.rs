//! Reader and test writer for the Reolink firmware's shared-memory stream
//! buffer (`libstreambuffer.so` / `libbase.so`).
//!
//! The layout and locking come from those ARM binaries and were checked
//! against the stock `rtsp` under qemu. `device` writes in mode 2
//! (`write_video`/`write_audio`). Main-stream video frames carry an extended
//! header with the camera's AI metadata (timestamp, frame counter, AI frame
//! size and detection boxes), wrapped in a small LZ4-frame TLV; see
//! [`parse_ai_metadata`].
//!
//! The stock processes (`rtsp`, `recorder`, `netserver`, `device`) read and
//! write encoded frames through this buffer.  A reader here is a drop-in
//! replacement for the RTSP hop: open channel/stream, register a reader slot,
//! follow the writer and yield [`Frame`]s. The writer side
//! (`streambuf_writer.rs`) is built for tests only.
//!
//! It is wired into the bridge as `camera::VideoSource::StreamBuffer` for the
//! direct `reolink::Device` backend: `media::streambuf` reads frames here and
//! feeds `xflv::Muxer`; if the buffer cannot be opened it returns an error and
//! the stream task retries. Video payloads are Annex B access units (with
//! SPS/PPS prepended to keyframes by the stock writer); audio payloads are ADTS
//! AAC frames (format index 4 / `'5'`, 16 kHz mono AAC-LC, as `device` writes
//! in the emulated camera).
//!
//! The camera has streams 0, 1, 4, 6 and 7; 0 (`video1`), 1 (`video2/3`) and
//! 4 carry H.264 and 16 kHz ADTS AAC, the same in the emulated camera (stream
//! 0 131072x56 blocks, 1 and 4 x8, 6 x2, 7 x8). On the bench camera the main
//! stream is 2560x1920 at 15-20 fps with a keyframe every 30 frames (SPS, PPS,
//! IDR), the sub stream 640x480 at 10 fps, keyframe every 40; one slice per
//! frame (`device` never splits).
//!
//! H.265 is parsed (fourcc `H265`) but disabled by this firmware: `router`
//! clamps `ENC`'s main `vtype` to 0 (`check_vtype`), `SetEnc` ignores
//! `vType`, and a `MSG_CFG_ENC_NOTIFY` with `vtype=1` stops `device`'s
//! encoder until `device` restarts.
//!
//! The main stream's AI metadata is 152 bytes on keyframes and 104 or 144 on
//! others without detections on the bench camera (192-272 with the emulated
//! person scene); the sub streams carry only the 8-byte keyframe prefix. It
//! has no day/night, exposure or motion grid, and its last 8-byte record is
//! undecoded. The bench camera's AI runs at 10 frames/s, its timestamp 49 ms
//! before the video frame's. Its writer in `device` is `Na_thread_avencoder`
//! (`FUN_0009c1ec`), slots from `FUN_0009be94`, metadata `FUN_000b3984`.
//! [`Frame::ai`] moves and extends Protect's detections (`aiboxes`,
//! `protect::events`).

use super::le;
use anyhow::{bail, Context, Result};
use std::os::raw::{c_int, c_void};
use std::ptr;
use std::sync::atomic::{fence, AtomicU32, Ordering};
use std::time::{Duration, Instant};

/// How often a reader looks for the next frame: the stock `rtsp`'s usual
/// `usleep(10000)` between tries (frames come every 40-66 ms).
const POLL: Duration = Duration::from_millis(10);
/// How often a reader checks that its shared-memory segment is still the
/// live one (not removed/recreated or reset by a restarted writer).
const CHECK_INTERVAL: Duration = Duration::from_millis(500);
/// How long the async stream waits without a frame before returning an error,
/// so a stream task can reopen the buffer after `device` or `router` restarts.
const IDLE_TIMEOUT: Duration = Duration::from_secs(5);
const HEADER_SIZE: usize = 0x2bd0;
const KEY_CHANNEL_STRIDE: u32 = 5;
const KEY_HEADER_BASE: u32 = 0x10;
const KEY_DATA_BASE: u32 = 0x200;
const SHM_READER_FLAGS: c_int = 0x180; // 0600 (no IPC_CREAT)

const OFF_ENCODER: usize = 0x08;
const OFF_BLOCK_SIZE: usize = 0x4c;
const OFF_BLOCK_COUNT: usize = 0x50;
const OFF_READER_COUNT: usize = 0x54;
const OFF_DATA_SIZE: usize = 0x58;
const OFF_WRITE_POS: usize = 0x5c;
const OFF_WRITE_CYCLE: usize = 0x60;
const OFF_PARSE_CYCLE: usize = 0x64;
const OFF_PARSE_POS: usize = 0x68;
const OFF_INFO_BUF: usize = 0x84;
const OFF_INFO_CAP: usize = 0x884;
const OFF_INFO_LEN: usize = 0x888;
const OFF_READERS: usize = 0x88c;
const READER_SLOT_SIZE: usize = 0x2c;
const READER_SLOTS: usize = 16;
const SLOT_IN_USE: usize = 0x00;
const SLOT_READ_POS: usize = 0x04;
const SLOT_READ_CYCLE: usize = 0x08;
const SLOT_OWNER: usize = 0x0c;
const SLOT_SEQ_ISSET: usize = 0x10;
const OFF_HDR_SIZE: usize = 0x2bc8;
const OFF_LOCK_MAIN: usize = 0x2b74;
const OFF_LOCK_POS: usize = 0x2b84;
const OFF_MODE: usize = 0x2b8c;

const BLOCK_INFO_SIZE: usize = 0xcc;

const INFO_CAPACITY: usize = 0x800;

// Shared-memory spinlocks (libbase bc_shmtx).

fn shm_ptr(id: c_int, readonly: bool) -> Result<*mut u8> {
    let flags = if readonly { libc::SHM_RDONLY } else { 0 };
    let p = unsafe { libc::shmat(id, ptr::null::<c_void>(), flags) };
    if p == (-1isize as *mut c_void) {
        bail!("shmat({id}) failed: {}", std::io::Error::last_os_error());
    }
    Ok(p.cast::<u8>())
}

struct Shm {
    id: c_int,
    ptr: *mut u8,
    remove_on_drop: bool,
}

// The mapped memory is shared between processes; the Rust wrappers only hand
// out one Writer/Reader per mapping.
unsafe impl Send for Shm {}

impl Shm {
    fn open(key: u32, size: usize, readonly: bool) -> Result<Shm> {
        let id = unsafe { libc::shmget(key as libc::key_t, size, SHM_READER_FLAGS) };
        if id < 0 {
            bail!(
                "shmget(key={key:#x}, size={size}, reader) failed: {}",
                std::io::Error::last_os_error()
            );
        }
        let p = shm_ptr(id, readonly)?;
        Ok(Shm {
            id,
            ptr: p,
            remove_on_drop: false,
        })
    }
}

impl Drop for Shm {
    fn drop(&mut self) {
        unsafe {
            libc::shmdt(self.ptr.cast::<c_void>());
            if self.remove_on_drop {
                libc::shmctl(self.id, libc::IPC_RMID, ptr::null_mut());
            }
        }
    }
}

fn lock_word(ptr: *mut u8, off: usize) -> &'static AtomicU32 {
    // SAFETY: offsets are 4-byte aligned inside a page-aligned shm mapping;
    // the C side uses the same 32-bit word with LDREX/STREX + DMB.
    unsafe { &*(ptr.add(off) as *const AtomicU32) }
}

fn wrlock(ptr: *mut u8, off: usize) {
    let w = lock_word(ptr, off);
    let pid = (std::process::id() & 0xffff) << 16;
    loop {
        if w.load(Ordering::Relaxed) == 0 {
            fence(Ordering::Acquire);
            if w.compare_exchange(0, pid, Ordering::Acquire, Ordering::Relaxed)
                .is_ok()
            {
                return;
            }
        }
        std::thread::yield_now();
    }
}

fn wrunlock(ptr: *mut u8, off: usize) {
    let w = lock_word(ptr, off);
    let pid = (std::process::id() & 0xffff) << 16;
    fence(Ordering::Release);
    if w.load(Ordering::Relaxed) == pid {
        w.store(0, Ordering::Release);
    }
    fence(Ordering::Release);
}

fn rdlock(ptr: *mut u8, off: usize) {
    let w = lock_word(ptr, off);
    loop {
        let v = w.load(Ordering::Relaxed);
        if v == (v & 0xffff) {
            fence(Ordering::Acquire);
            if w.compare_exchange(v, v + 1, Ordering::Acquire, Ordering::Relaxed)
                .is_ok()
            {
                return;
            }
        }
        std::thread::yield_now();
    }
}

fn rdunlock(ptr: *mut u8, off: usize) {
    let w = lock_word(ptr, off);
    loop {
        let v = w.load(Ordering::Relaxed);
        let low = v & 0xffff;
        if low == 0 {
            return;
        }
        fence(Ordering::Acquire);
        if w.compare_exchange(v, v - 1, Ordering::Release, Ordering::Relaxed)
            .is_ok()
        {
            fence(Ordering::Release);
            return;
        }
        std::thread::yield_now();
    }
}

struct Guard {
    ptr: *mut u8,
    off: usize,
    write: bool,
}

impl Drop for Guard {
    fn drop(&mut self) {
        if self.write {
            wrunlock(self.ptr, self.off);
        } else {
            rdunlock(self.ptr, self.off);
        }
    }
}

fn lock_wr(ptr: *mut u8, off: usize) -> Guard {
    wrlock(ptr, off);
    Guard {
        ptr,
        off,
        write: true,
    }
}

fn lock_rd(ptr: *mut u8, off: usize) -> Guard {
    rdlock(ptr, off);
    Guard {
        ptr,
        off,
        write: false,
    }
}

unsafe fn rd_u32(ptr: *const u8, off: usize) -> u32 {
    ptr::read_volatile(ptr.add(off) as *const u32)
}
unsafe fn wr_u32(ptr: *mut u8, off: usize, v: u32) {
    ptr::write_volatile(ptr.add(off) as *mut u32, v)
}

fn header_key(channel: u32, stream: u32) -> u32 {
    channel * KEY_CHANNEL_STRIDE + KEY_HEADER_BASE + stream
}
fn data_key(channel: u32, stream: u32) -> u32 {
    channel * KEY_CHANNEL_STRIDE + KEY_DATA_BASE + stream
}
fn align8(n: usize) -> usize {
    (n + 7) & !7
}

fn copy_ring(ptr: *const u8, size: usize, pos: usize, out: &mut [u8]) {
    let first = (size - pos).min(out.len());
    unsafe {
        ptr::copy_nonoverlapping(ptr.add(pos), out.as_mut_ptr(), first);
        if out.len() > first {
            ptr::copy_nonoverlapping(ptr, out.as_mut_ptr().add(first), out.len() - first);
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VideoCodec {
    H264,
    H265,
}

impl VideoCodec {
    /// Protect's name for it.
    pub fn name(self) -> &'static str {
        match self {
            VideoCodec::H264 => "h264",
            VideoCodec::H265 => "h265",
        }
    }

    fn from_fourcc(b: &[u8]) -> Option<Self> {
        match b {
            b"H264" => Some(VideoCodec::H264),
            b"H265" => Some(VideoCodec::H265),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameKind {
    Video {
        codec: VideoCodec,
        keyframe: bool,
    },
    /// Audio frame; `format` is the stock 0..=4 index stored as `'1'..'5'`.
    /// `device` writes index 4 (`'5'`): a 16 kHz mono AAC-LC ADTS frame.
    Audio {
        format: u8,
    },
}

/// The AI object types in the stream-buffer metadata. `device`'s type slots
/// are person, face, vehicle, dog/cat, other and package; the wire tags are
/// 1, 4, 2, 3 (twice, animal then other) and 5.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AiObject {
    Person,
    Face,
    Vehicle,
    Animal,
    Other,
    Package,
}

/// One box from the active (`tag 3`) AI group. Coordinates are in the AI
/// frame's own space, [`AiMetadata::width`] x [`AiMetadata::height`]
/// (544x416 on the bench camera), not the main video resolution.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AiDetection {
    pub object: AiObject,
    pub x1: u16,
    pub y1: u16,
    pub x2: u16,
    pub y2: u16,
    pub score: u16,
    /// Class/type field from the tracked record (0 when the record omits it).
    pub class: u16,
    /// 8011's state byte (0 when the record omits it). A 1 starts or extends
    /// 8011's detection by 5 s; a person in view mostly has 0.
    pub flag: u8,
}

/// Decoded main-stream AI metadata. `device` writes three groups (raw, tracked,
/// active); this exposes the active group, the same set the 8011 message's
/// boxes come from.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AiMetadata {
    /// AI frame timestamp, microseconds (tag 1 in each record).
    pub timestamp_us: u64,
    /// AI frame counter, incremented per frame (tag 5).
    pub seq: u64,
    /// AI detection frame width and height (tag 3).
    pub width: u16,
    pub height: u16,
    pub detections: Vec<AiDetection>,
}

/// One frame read from the stream buffer.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Frame {
    pub kind: FrameKind,
    /// Video header timestamp (u64 at offset 16), microseconds; 0 for audio.
    pub pts: u64,
    /// Keyframe extra-header seconds (`time()` at offset 24), 0 if none.
    pub time: u32,
    /// Main-stream AI metadata, when the extended header carries it.
    pub ai: Option<AiMetadata>,
    /// Video payload (Annex B NAL(s), excluding the 24-byte header, extra
    /// header and padding) or audio payload.
    pub data: Vec<u8>,
}

struct ParsedHeader {
    total: usize,
    kind: FrameKind,
    payload_offset: usize,
    payload_len: usize,
    pts: u64,
    time: u32,
    ai: Option<AiMetadata>,
}

fn parse_header(h: &[u8; 24], data_size: usize) -> Option<ParsedHeader> {
    if h[0] < b'0' || h[0] > b'O' {
        return None;
    }
    let tag = u16::from_le_bytes([h[2], h[3]]);
    if tag == 0x6364 {
        // 'd','c' video header
        let keyframe = match h[1] {
            b'0' => true,
            b'1' | b'5' => false,
            _ => return None,
        };
        let codec = VideoCodec::from_fourcc(&h[4..8])?;
        let payload_len = u32::from_le_bytes([h[8], h[9], h[10], h[11]]) as usize;
        if payload_len == 0 || payload_len >= data_size {
            return None;
        }
        let extra_len = u16::from_le_bytes([h[12], h[13]]) as usize;
        let total = 24usize
            .checked_add(extra_len)?
            .checked_add(align8(payload_len))?;
        if total > data_size {
            return None;
        }
        let pts = u64::from_le_bytes(h[16..24].try_into().ok()?);
        Some(ParsedHeader {
            total,
            kind: FrameKind::Video { codec, keyframe },
            payload_offset: 24 + extra_len,
            payload_len,
            pts,
            time: 0, // filled from the extra header when present
            ai: None,
        })
    } else if tag == 0x6277 {
        // 'w','b' audio header
        let format = h[1].checked_sub(b'1')?;
        if format > 4 {
            return None;
        }
        let payload_len = u16::from_le_bytes([h[4], h[5]]) as usize;
        if payload_len >= data_size {
            return None;
        }
        let total = 8usize.checked_add(align8(payload_len))?;
        if total > data_size {
            return None;
        }
        Some(ParsedHeader {
            total,
            kind: FrameKind::Audio { format },
            payload_offset: 8,
            payload_len,
            pts: 0,
            time: 0,
            ai: None,
        })
    } else {
        None
    }
}

// Main-stream video frames (stream 0) carry an extra header between the
// 24-byte frame header and the payload. On a keyframe its first 8 bytes are
// `time()` (u32), the stream's resolution enum (u8), a flag byte and a packed
// flags byte; non-keyframes have no 8-byte prefix. What follows is the AI
// metadata blob built by `device`'s `FUN_000b3984`:
//
//   0xff, u16 total_len - 3, version 1,
//   fixed fields (tag 0x0b, tag 0x08 + u64 pts, tag 0x02 + lengths,
//   tag 0x04 + "lz4 "), then a standard LZ4 frame of `compressed_len` bytes
//   at +30 (compressed_len at +28..30). The blob is zero-padded to 8 bytes.
//
// The LZ4 frame decompresses to nested TLV (tag u8, len u16 LE, value):
// outer tags 1/2/3 are the raw/tracked/active groups, each with six inner
// records (tags 1 person, 4 face, 2 vehicle, 3 animal, 3 other, 5 package).
// An inner payload has tag 2 len 0 when there is no data, otherwise tag 1
// (u64 AI timestamp us), tag 5 (u64 frame counter), tag 3 (u16 width, height)
// and tag 4 (or tag 6 for `other`) box records: five u16 x1,y1,x2,y2,score,
// then optionally u16 class and a flag byte. The active group's
// records equal 8011's for the same AI frame (box, counter, timestamp; bench
// camera and emulator), and the flag is 8011's state byte. It is 1 only now and
// then while a person walks: `device` broadcasts 8011 on a 1 and clears it 5 s
// after the last one. The group lists objects with flag 0 too, a person in view
// after 8011 cleared among them.

const AI_WRAPPER_LEN: usize = 30;
const AI_MAX_EXTRA: usize = 4096;
const AI_MAX_PLAINTEXT: usize = 16 * 1024;
const LZ4_MAGIC: u32 = 0x184d_2204;

fn tlv_next<'a>(buf: &'a [u8], pos: &mut usize) -> Option<(u8, &'a [u8])> {
    let start = *pos;
    if start.checked_add(3)? > buf.len() {
        return None;
    }
    let len = le::u16_at(buf, start + 1) as usize;
    let end = start.checked_add(3)?.checked_add(len)?;
    if end > buf.len() {
        return None;
    }
    *pos = end;
    Some((buf[start], &buf[start + 3..end]))
}

fn lz4_block(src: &[u8], out: &mut Vec<u8>, max: usize) -> Option<()> {
    let mut i = 0usize;
    while i < src.len() {
        let token = src[i];
        i += 1;
        let mut lit_len = (token >> 4) as usize;
        if lit_len == 15 {
            loop {
                let b = *src.get(i)?;
                i += 1;
                lit_len = lit_len.checked_add(b as usize)?;
                if b != 255 {
                    break;
                }
            }
        }
        if i.checked_add(lit_len)? > src.len() || out.len().checked_add(lit_len)? > max {
            return None;
        }
        out.extend_from_slice(&src[i..i + lit_len]);
        i += lit_len;
        if i == src.len() {
            break;
        }
        if i + 2 > src.len() {
            return None;
        }
        let offset = u16::from_le_bytes([src[i], src[i + 1]]) as usize;
        i += 2;
        if offset == 0 || offset > out.len() {
            return None;
        }
        let mut match_len = (token & 0x0f) as usize + 4;
        if (token & 0x0f) == 15 {
            loop {
                let b = *src.get(i)?;
                i += 1;
                match_len = match_len.checked_add(b as usize)?;
                if b != 255 {
                    break;
                }
            }
        }
        if out.len().checked_add(match_len)? > max {
            return None;
        }
        let start = out.len() - offset;
        for k in 0..match_len {
            let b = out[start + k];
            out.push(b);
        }
    }
    Some(())
}

/// Decompress one standard LZ4 frame (magic 0x184D2204), bounded to `max`
/// bytes of output. The content/block checksums are skipped, not checked.
fn lz4_decompress(src: &[u8], max: usize) -> Option<Vec<u8>> {
    if src.len() < 7 || u32::from_le_bytes(src[0..4].try_into().ok()?) != LZ4_MAGIC {
        return None;
    }
    let flg = src[4];
    if flg >> 6 != 1 {
        return None;
    }
    let mut pos = 6usize;
    if flg & 0x08 != 0 {
        pos = pos.checked_add(8)?;
    }
    if flg & 0x01 != 0 {
        pos = pos.checked_add(4)?;
    }
    pos = pos.checked_add(1)?; // header checksum
    if pos > src.len() {
        return None;
    }
    let mut out = Vec::new();
    loop {
        if pos.checked_add(4)? > src.len() {
            return None;
        }
        let block = u32::from_le_bytes(src[pos..pos + 4].try_into().ok()?);
        pos += 4;
        if block == 0 {
            break;
        }
        let uncompressed = block & 0x8000_0000 != 0;
        let len = (block & 0x7fff_ffff) as usize;
        let end = pos.checked_add(len)?;
        if end > src.len() {
            return None;
        }
        if uncompressed {
            if out.len().checked_add(len)? > max {
                return None;
            }
            out.extend_from_slice(&src[pos..end]);
        } else {
            lz4_block(&src[pos..end], &mut out, max)?;
        }
        pos = end;
        if flg & 0x10 != 0 {
            pos = pos.checked_add(4)?;
            if pos > src.len() {
                return None;
            }
        }
    }
    if flg & 0x04 != 0 && pos.checked_add(4)? > src.len() {
        return None;
    }
    Some(out)
}

fn parse_ai_plaintext(plain: &[u8]) -> Option<AiMetadata> {
    let mut meta = AiMetadata {
        timestamp_us: 0,
        seq: 0,
        width: 0,
        height: 0,
        detections: Vec::new(),
    };
    let mut have_info = false;
    let mut pos = 0usize;
    while pos < plain.len() {
        let (tag, group) = tlv_next(plain, &mut pos)?;
        if !(1..=3).contains(&tag) {
            continue;
        }
        let active = tag == 3;
        let mut boxes = Vec::new();
        let mut inner_pos = 0usize;
        let mut animal_seen = false;
        while inner_pos < group.len() {
            let (inner_tag, inner) = tlv_next(group, &mut inner_pos)?;
            let object = match inner_tag {
                1 => AiObject::Person,
                4 => AiObject::Face,
                2 => AiObject::Vehicle,
                3 => {
                    if animal_seen {
                        AiObject::Other
                    } else {
                        animal_seen = true;
                        AiObject::Animal
                    }
                }
                5 => AiObject::Package,
                _ => continue,
            };
            let mut p = 0usize;
            while p < inner.len() {
                let (ptag, value) = tlv_next(inner, &mut p)?;
                match ptag {
                    1 if value.len() == 8 => {
                        meta.timestamp_us = le::u64_at(value, 0);
                        have_info = true;
                    }
                    5 if value.len() == 8 => {
                        meta.seq = le::u64_at(value, 0);
                        have_info = true;
                    }
                    3 if value.len() == 4 => {
                        meta.width = le::u16_at(value, 0);
                        meta.height = le::u16_at(value, 2);
                        have_info = true;
                    }
                    4 | 6 if value.len() >= 10 && active => boxes.push(AiDetection {
                        object,
                        x1: le::u16_at(value, 0),
                        y1: le::u16_at(value, 2),
                        x2: le::u16_at(value, 4),
                        y2: le::u16_at(value, 6),
                        score: le::u16_at(value, 8),
                        class: if value.len() >= 12 {
                            le::u16_at(value, 10)
                        } else {
                            0
                        },
                        flag: if value.len() >= 13 { value[12] } else { 0 },
                    }),
                    _ => {}
                }
            }
        }
        if active {
            meta.detections = boxes;
        }
    }
    (have_info || !meta.detections.is_empty()).then_some(meta)
}

/// Parse a video frame's extended header into [`AiMetadata`], if it has the
/// LZ4 TLV. Keyframes have an 8-byte `time()`/flags prefix before the blob.
fn parse_ai_metadata(extra: &[u8], keyframe: bool) -> Option<AiMetadata> {
    let body = if keyframe { extra.get(8..)? } else { extra };
    if body.len() < AI_WRAPPER_LEN || body[0] != 0xff || body[3] != 1 || &body[23..27] != b"lz4 " {
        return None;
    }
    let compressed_len = le::u16_at(body, 28) as usize;
    let end = AI_WRAPPER_LEN.checked_add(compressed_len)?;
    if end > body.len() {
        return None;
    }
    let plain = lz4_decompress(&body[AI_WRAPPER_LEN..end], AI_MAX_PLAINTEXT)?;
    parse_ai_plaintext(&plain)
}

fn decode_encoder(v: u32) -> Result<VideoCodec> {
    match v {
        0 => Ok(VideoCodec::H264),
        1 => Ok(VideoCodec::H265),
        v => bail!("unknown stream buffer encoder {v}"),
    }
}

/// Read just the header's encoder field for a stream buffer, without
/// registering a reader slot. Useful before a stream starts (e.g. reporting
/// the codec to Protect).
pub fn probe_encoder(channel: u32, stream: u32) -> Result<VideoCodec> {
    let header = Shm::open(header_key(channel, stream), HEADER_SIZE, true)?;
    decode_encoder(unsafe { rd_u32(header.ptr, OFF_ENCODER) })
}

pub struct Reader {
    header: Shm,
    data: Shm,
    channel: u32,
    stream: u32,
    header_key: u32,
    data_key: u32,
    last_check: Instant,
    block_size: usize,
    block_count: usize,
    data_size: usize,
    slot: usize,
    pos: usize,
    cycle: u32,
    overruns: u64,
}

unsafe impl Send for Reader {}

struct Snapshot {
    write_pos: usize,
    write_cycle: u32,
    visible_pos: usize,
    visible_cycle: u32,
}

impl Reader {
    /// Attach to an existing stream buffer and register a reader slot,
    /// starting at the writer's current visible position (like stock
    /// `add_reader` + `get_readpos(POS_CUR)`).
    pub fn open(channel: u32, stream: u32) -> Result<Reader> {
        let header = Shm::open(header_key(channel, stream), HEADER_SIZE, false)
            .with_context(|| format!("opening stream buffer header ch{channel} stream{stream}"))?;
        let hdr_size = unsafe { rd_u32(header.ptr, OFF_HDR_SIZE) };
        if hdr_size as usize != HEADER_SIZE {
            bail!(
                "stream buffer header size {hdr_size:#x} != {HEADER_SIZE:#x} \
                 (firmware/library version mismatch)"
            );
        }
        let block_size = unsafe { rd_u32(header.ptr, OFF_BLOCK_SIZE) } as usize;
        let block_count = unsafe { rd_u32(header.ptr, OFF_BLOCK_COUNT) } as usize;
        let data_size = unsafe { rd_u32(header.ptr, OFF_DATA_SIZE) } as usize;
        if block_size == 0 || block_count == 0 || data_size != block_size * block_count {
            bail!("bad stream buffer geometry: block_size={block_size} count={block_count} data_size={data_size}");
        }
        let data_len = data_size
            .checked_add(block_count * BLOCK_INFO_SIZE)
            .context("stream buffer data size overflow")?;
        let data = Shm::open(data_key(channel, stream), data_len, true)
            .with_context(|| format!("opening stream buffer data ch{channel} stream{stream}"))?;

        // Register a reader slot, like c_streambuf_imp::add_reader.
        let _main = lock_wr(header.ptr, OFF_LOCK_MAIN);
        let count = unsafe { rd_u32(header.ptr, OFF_READER_COUNT) };
        if count as usize >= READER_SLOTS {
            bail!("stream buffer already has {READER_SLOTS} readers");
        }
        let mut slot = None;
        for i in 0..READER_SLOTS {
            let base = OFF_READERS + i * READER_SLOT_SIZE;
            if unsafe { rd_u32(header.ptr, base + SLOT_IN_USE) } == 0 {
                slot = Some(i);
                break;
            }
        }
        let slot = slot.context("no free stream buffer reader slot")?;
        let base = OFF_READERS + slot * READER_SLOT_SIZE;
        let mode = unsafe { rd_u32(header.ptr, OFF_MODE) };
        let (start_pos, start_cycle) = if mode == 0 {
            (
                unsafe { rd_u32(header.ptr, OFF_PARSE_POS) } as usize,
                unsafe { rd_u32(header.ptr, OFF_PARSE_CYCLE) },
            )
        } else {
            (
                unsafe { rd_u32(header.ptr, OFF_WRITE_POS) } as usize,
                unsafe { rd_u32(header.ptr, OFF_WRITE_CYCLE) },
            )
        };
        unsafe {
            wr_u32(header.ptr, base + SLOT_OWNER, 0);
            wr_u32(header.ptr, base + SLOT_READ_POS, start_pos as u32);
            wr_u32(header.ptr, base + SLOT_READ_CYCLE, start_cycle);
            wr_u32(header.ptr, base + SLOT_SEQ_ISSET, 0);
            wr_u32(header.ptr, base + SLOT_IN_USE, 1);
            wr_u32(header.ptr, OFF_READER_COUNT, count + 1);
        }
        drop(_main);
        Ok(Reader {
            header,
            data,
            channel,
            stream,
            header_key: header_key(channel, stream),
            data_key: data_key(channel, stream),
            last_check: Instant::now(),
            block_size,
            block_count,
            data_size,
            slot,
            pos: start_pos,
            cycle: start_cycle,
            overruns: 0,
        })
    }

    /// Number of times the reader was lapped by the writer and resynced.
    pub fn overruns(&self) -> u64 {
        self.overruns
    }

    pub fn block_size(&self) -> usize {
        self.block_size
    }

    pub fn block_count(&self) -> usize {
        self.block_count
    }

    /// The stock writer's buffered SPS/PPS/SEI bytes (`hdr+0x84`), each NAL
    /// prefixed with a 4-byte start code. Empty when the writer has none.
    pub fn info_buffer(&self) -> Vec<u8> {
        let _main = lock_wr(self.header.ptr, OFF_LOCK_MAIN);
        let len = unsafe { rd_u32(self.header.ptr, OFF_INFO_LEN) } as usize;
        let cap = unsafe { rd_u32(self.header.ptr, OFF_INFO_CAP) } as usize;
        let len = len.min(cap).min(INFO_CAPACITY);
        let mut out = vec![0u8; len];
        if len > 0 {
            unsafe {
                ptr::copy_nonoverlapping(self.header.ptr.add(OFF_INFO_BUF), out.as_mut_ptr(), len);
            }
        }
        out
    }

    /// The video codec recorded in the buffer header (`hdr+0x08`).
    pub fn encoder(&self) -> Result<VideoCodec> {
        decode_encoder(unsafe { rd_u32(self.header.ptr, OFF_ENCODER) })
    }

    fn snapshot(&self) -> Snapshot {
        let _pos = lock_rd(self.header.ptr, OFF_LOCK_POS);
        let mode = unsafe { rd_u32(self.header.ptr, OFF_MODE) };
        let write_pos = unsafe { rd_u32(self.header.ptr, OFF_WRITE_POS) } as usize;
        let write_cycle = unsafe { rd_u32(self.header.ptr, OFF_WRITE_CYCLE) };
        let parse_pos = unsafe { rd_u32(self.header.ptr, OFF_PARSE_POS) } as usize;
        let parse_cycle = unsafe { rd_u32(self.header.ptr, OFF_PARSE_CYCLE) };
        let (visible_pos, visible_cycle) = if mode == 0 {
            (parse_pos, parse_cycle)
        } else {
            (write_pos, write_cycle)
        };
        Snapshot {
            write_pos,
            write_cycle,
            visible_pos,
            visible_cycle,
        }
    }

    fn update_slot(&self) {
        let base = OFF_READERS + self.slot * READER_SLOT_SIZE;
        unsafe {
            wr_u32(self.header.ptr, base + SLOT_READ_POS, self.pos as u32);
            wr_u32(self.header.ptr, base + SLOT_READ_CYCLE, self.cycle);
        }
    }

    fn advance(&mut self, n: usize) {
        let mut p = self.pos + n;
        while p >= self.data_size {
            p -= self.data_size;
            self.cycle = self.cycle.wrapping_add(1);
        }
        self.pos = p;
        self.update_slot();
    }

    fn resync(&mut self, snap: &Snapshot) {
        self.pos = snap.visible_pos.min(self.data_size.saturating_sub(1));
        self.cycle = snap.visible_cycle;
        self.overruns += 1;
        self.update_slot();
    }

    fn overrun(&self, snap: &Snapshot) -> bool {
        let dc = snap.write_cycle.wrapping_sub(self.cycle);
        match dc {
            0 => self.pos > snap.write_pos,
            1 => self.pos < snap.write_pos,
            _ => true,
        }
    }

    fn available(&self, snap: &Snapshot) -> Option<usize> {
        if self.cycle == snap.visible_cycle {
            if self.pos <= snap.visible_pos {
                Some(snap.visible_pos - self.pos)
            } else {
                None
            }
        } else if snap.visible_cycle.wrapping_sub(self.cycle) == 1 {
            if self.pos >= snap.visible_pos {
                Some(self.data_size - self.pos + snap.visible_pos)
            } else {
                None
            }
        } else {
            None
        }
    }

    /// Check, at most every [`CHECK_INTERVAL`], that this reader's shared
    /// memory is still live and its slot wasn't wiped by a writer reset.
    fn check_current(&mut self) -> Result<()> {
        if self.last_check.elapsed() < CHECK_INTERVAL {
            return Ok(());
        }
        self.last_check = Instant::now();
        let base = OFF_READERS + self.slot * READER_SLOT_SIZE;
        if unsafe { rd_u32(self.header.ptr, base + SLOT_IN_USE) } == 0 {
            bail!(
                "stream buffer ch{} stream{} was reset (reader slot cleared)",
                self.channel,
                self.stream
            );
        }
        let h = unsafe { libc::shmget(self.header_key as libc::key_t, 1, 0) };
        let d = unsafe { libc::shmget(self.data_key as libc::key_t, 1, 0) };
        if h != self.header.id || d != self.data.id {
            bail!(
                "stream buffer ch{} stream{} was replaced (shm segment changed)",
                self.channel,
                self.stream
            );
        }
        Ok(())
    }

    pub fn try_next_frame(&mut self) -> Result<Option<Frame>> {
        self.check_current()?;
        loop {
            let snap = self.snapshot();
            if self.overrun(&snap) {
                self.resync(&snap);
                return Ok(None);
            }
            let avail = match self.available(&snap) {
                Some(n) => n,
                None => return Ok(None),
            };
            if avail < 8 {
                return Ok(None);
            }
            let mut h = [0u8; 24];
            let n = avail.min(24);
            copy_ring(self.data.ptr, self.data_size, self.pos, &mut h[..n]);
            // Stock requires 24 bytes to copy its header scratch, which makes
            // a trailing 16-byte audio frame wait for more data; an audio
            // header only needs 8 bytes, so accept it here too.
            let audio_tag = u16::from_le_bytes([h[2], h[3]]) == 0x6277;
            if avail < 24 && !audio_tag {
                return Ok(None);
            }
            let Some(mut parsed) = parse_header(&h, self.data_size) else {
                if avail < 24 {
                    return Ok(None);
                }
                // Not at a frame boundary: stock Find_next_frame_rawdata skips
                // one byte when asked (param_9 == 1).
                self.advance(1);
                continue;
            };
            if parsed.total > avail {
                return Ok(None);
            }
            // Extended header: keyframe time() in the first u32, then the
            // LZ4 AI metadata blob (keyframes after 8 bytes, others at 0).
            if let FrameKind::Video { keyframe, .. } = parsed.kind {
                let extra_len = parsed.payload_offset - 24;
                if extra_len > 0 {
                    let mut extra = vec![0u8; extra_len.min(AI_MAX_EXTRA)];
                    copy_ring(
                        self.data.ptr,
                        self.data_size,
                        (self.pos + 24) % self.data_size,
                        &mut extra,
                    );
                    if keyframe && extra.len() >= 4 {
                        parsed.time = u32::from_le_bytes(extra[..4].try_into().unwrap());
                    }
                    if keyframe || extra.len() == extra_len {
                        parsed.ai = parse_ai_metadata(&extra, keyframe);
                    }
                }
            }
            let mut data = vec![0u8; parsed.payload_len];
            copy_ring(
                self.data.ptr,
                self.data_size,
                (self.pos + parsed.payload_offset) % self.data_size,
                &mut data,
            );
            // If the writer lapped us while we copied, discard and resync.
            let after = self.snapshot();
            if self.overrun(&after) {
                self.resync(&after);
                return Ok(None);
            }
            self.advance(parsed.total);
            return Ok(Some(Frame {
                kind: parsed.kind,
                pts: parsed.pts,
                time: parsed.time,
                ai: parsed.ai,
                data,
            }));
        }
    }

    /// Block until the next frame arrives (polling; run on a dedicated thread
    /// or use [`Reader::into_stream`] in async code) or `timeout` passes.
    pub fn next_frame_timeout(&mut self, timeout: Duration) -> Result<Option<Frame>> {
        let deadline = std::time::Instant::now() + timeout;
        loop {
            if let Some(f) = self.try_next_frame()? {
                return Ok(Some(f));
            }
            if std::time::Instant::now() >= deadline {
                return Ok(None);
            }
            std::thread::sleep(POLL);
        }
    }

    /// Run the blocking reader on a thread and expose it as a stream. An
    /// idle stream returns an error after [`IDLE_TIMEOUT`] and stops its
    /// thread, so the caller can reopen the buffer.
    ///
    /// The queue is bounded: a stalled media sink must not make the reader
    /// copy every frame into memory. When the queue is full, frames are
    /// dropped until the next keyframe so the resumed stream still decodes.
    pub fn into_stream(
        mut self,
    ) -> impl futures_util::Stream<Item = Result<Frame>> + Send + 'static {
        const FRAME_QUEUE: usize = 8;
        let (tx, rx) = tokio::sync::mpsc::channel::<Result<Frame>>(FRAME_QUEUE);
        std::thread::spawn(move || {
            let mut dropping = false;
            loop {
                match self.next_frame_timeout(IDLE_TIMEOUT) {
                    Ok(Some(f)) => {
                        if dropping {
                            if !matches!(f.kind, FrameKind::Video { keyframe: true, .. }) {
                                continue;
                            }
                            dropping = false;
                        }
                        match tx.try_send(Ok(f)) {
                            Ok(()) => {}
                            Err(tokio::sync::mpsc::error::TrySendError::Full(_)) => {
                                if !dropping {
                                    tracing::debug!(
                                        channel = self.channel,
                                        stream = self.stream,
                                        "stream buffer reader behind; dropping to next keyframe"
                                    );
                                }
                                dropping = true;
                            }
                            Err(tokio::sync::mpsc::error::TrySendError::Closed(_)) => break,
                        }
                    }
                    Ok(None) => {
                        let _ = tx.try_send(Err(anyhow::anyhow!(
                            "stream buffer ch{} stream{}: no frames for {}s",
                            self.channel,
                            self.stream,
                            IDLE_TIMEOUT.as_secs()
                        )));
                        break;
                    }
                    Err(e) => {
                        let _ = tx.try_send(Err(e));
                        break;
                    }
                }
            }
        });
        futures_util::stream::unfold(rx, |mut rx| async move {
            rx.recv().await.map(|item| (item, rx))
        })
    }
}

impl Drop for Reader {
    fn drop(&mut self) {
        let _main = lock_wr(self.header.ptr, OFF_LOCK_MAIN);
        let base = OFF_READERS + self.slot * READER_SLOT_SIZE;
        unsafe {
            let count = rd_u32(self.header.ptr, OFF_READER_COUNT);
            if count > 0 {
                wr_u32(self.header.ptr, OFF_READER_COUNT, count - 1);
            }
            wr_u32(self.header.ptr, base + SLOT_IN_USE, 0);
            wr_u32(self.header.ptr, base + SLOT_READ_POS, 0);
            wr_u32(self.header.ptr, base + SLOT_READ_CYCLE, 0);
            wr_u32(self.header.ptr, base + SLOT_OWNER, 0);
            wr_u32(self.header.ptr, base + SLOT_SEQ_ISSET, 0);
        }
    }
}

#[cfg(any(test, feature = "test-support"))]
#[path = "streambuf_writer.rs"]
mod writer;
#[cfg(any(test, feature = "test-support"))]
pub use writer::Writer;

#[cfg(test)]
mod tests {
    use super::writer::*;
    use super::*;

    unsafe fn rd_u64(ptr: *const u8, off: usize) -> u64 {
        ptr::read_volatile(ptr.add(off) as *const u64)
    }

    fn unique_channel() -> u32 {
        // Avoid the camera's real channel 0 keys and keep parallel unit tests
        // from colliding (SysV keys are global to the host).
        static NEXT: AtomicU32 = AtomicU32::new(0x100);
        NEXT.fetch_add(1, Ordering::Relaxed)
    }

    #[test]
    fn video_header_layout_round_trip() {
        let hdr = [
            b'0', b'0', b'd', b'c', b'H', b'2', b'6', b'4', 0x10, 0, 0, 0, 8, 0, 0, 0, 0x78, 0x56,
            0x34, 0x12, 0, 0, 0, 0,
        ];
        let p = parse_header(&hdr, 4096).unwrap();
        assert_eq!(p.total, 24 + 8 + 16);
        assert_eq!(p.payload_offset, 32);
        assert_eq!(p.payload_len, 16);
        assert_eq!(p.pts, 0x1234_5678);
        assert_eq!(
            p.kind,
            FrameKind::Video {
                codec: VideoCodec::H264,
                keyframe: true
            }
        );
    }

    #[test]
    fn audio_header_layout_round_trip() {
        let hdr = [
            b'0', b'1', b'w', b'b', 0x0a, 0, 0x0a, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
            0,
        ];
        let p = parse_header(&hdr, 4096).unwrap();
        assert_eq!(p.total, 8 + 16);
        assert_eq!(p.payload_offset, 8);
        assert_eq!(p.payload_len, 10);
        assert_eq!(p.kind, FrameKind::Audio { format: 0 });
    }

    #[test]
    fn parses_real_keyframe_ai_header_without_boxes() {
        let extra = include_bytes!("../../tests/fixtures/streambuf-real-key-152.bin");
        let meta = parse_ai_metadata(extra, true).expect("real keyframe metadata");
        assert_eq!(meta.timestamp_us, 16_748_132_295);
        assert_eq!(meta.seq, 167_370);
        assert_eq!((meta.width, meta.height), (544, 416));
        assert!(meta.detections.is_empty());
        assert_eq!(
            u32::from_le_bytes(extra[..4].try_into().unwrap()),
            1_797_777_560
        );
    }

    #[test]
    fn parses_minimal_nonkey_header_as_no_metadata() {
        let extra = include_bytes!("../../tests/fixtures/streambuf-real-nonkey-104.bin");
        assert!(parse_ai_metadata(extra, false).is_none());
    }

    #[test]
    fn parses_emulated_person_and_vehicle_boxes() {
        let extra = include_bytes!("../../tests/fixtures/streambuf-emu-key-272.bin");
        let meta = parse_ai_metadata(extra, true).expect("emulated keyframe metadata");
        assert_eq!(meta.timestamp_us, 200_420_669);
        assert_eq!(meta.seq, 68);
        assert_eq!((meta.width, meta.height), (544, 416));
        assert_eq!(meta.detections.len(), 2);
        assert_eq!(
            meta.detections[0],
            AiDetection {
                object: AiObject::Person,
                x1: 191,
                y1: 60,
                x2: 427,
                y2: 364,
                score: 96,
                class: 1,
                flag: 0,
            }
        );
        assert_eq!(
            meta.detections[1],
            AiDetection {
                object: AiObject::Vehicle,
                x1: 0,
                y1: 255,
                x2: 83,
                y2: 332,
                score: 54,
                class: 8,
                flag: 0,
            }
        );

        let extra = include_bytes!("../../tests/fixtures/streambuf-emu-key-192.bin");
        let meta = parse_ai_metadata(extra, true).expect("emulated keyframe metadata");
        assert_eq!((meta.timestamp_us, meta.seq), (267_405_653, 94));
        assert_eq!(
            meta.detections,
            vec![AiDetection {
                object: AiObject::Person,
                x1: 45,
                y1: 60,
                x2: 278,
                y2: 365,
                score: 96,
                class: 1,
                flag: 0,
            }]
        );
    }

    #[test]
    fn rejects_bad_headers() {
        let mut hdr = [0u8; 24];
        assert!(parse_header(&hdr, 4096).is_none());
        hdr[0] = b'0';
        hdr[1] = b'0';
        hdr[2..4].copy_from_slice(b"dc");
        hdr[4..8].copy_from_slice(b"H264");
        hdr[8..12].copy_from_slice(&16u32.to_le_bytes());
        assert!(parse_header(&hdr, 4096).is_some());
        hdr[1] = b'9';
        assert!(parse_header(&hdr, 4096).is_none());
        hdr[1] = b'0';
        hdr[4..8].copy_from_slice(b"XXXX");
        assert!(parse_header(&hdr, 4096).is_none());
        hdr[4..8].copy_from_slice(b"H265");
        assert_eq!(
            parse_header(&hdr, 4096).unwrap().kind,
            FrameKind::Video {
                codec: VideoCodec::H265,
                keyframe: true
            }
        );
    }

    #[test]
    fn reader_writer_round_trip() {
        let ch = unique_channel();
        let mut w = Writer::create(ch, 0, 4096, 8).unwrap();
        let mut r = Reader::open(ch, 0).unwrap();
        // SPS/PPS are buffered and prepended to the IDR frame.
        let sps = [0x67u8, 0x42, 0x00, 0x1e];
        let pps = [0x68u8, 0xce, 0x3c, 0x80];
        let idr = [0x65u8, 0x88, 0x84, 0x00, 0x11, 0x22];
        assert!(w.write_nal(&sps, 0, VideoCodec::H264).unwrap().is_none());
        assert!(w.write_nal(&pps, 0, VideoCodec::H264).unwrap().is_none());
        assert!(w.write_nal(&idr, 1000, VideoCodec::H264).unwrap().is_some());
        let pframe = [0x41u8, 0x9a, 0x11, 0x22];
        w.write_nal(&pframe, 2000, VideoCodec::H264).unwrap();

        let f1 = r
            .next_frame_timeout(Duration::from_secs(1))
            .unwrap()
            .unwrap();
        assert_eq!(
            f1.kind,
            FrameKind::Video {
                codec: VideoCodec::H264,
                keyframe: true
            }
        );
        assert_eq!(f1.pts, 1000);
        assert!(f1.data.starts_with(&[0, 0, 0, 1]));
        assert!(f1.data.windows(sps.len()).any(|x| x == sps));
        assert!(f1.data.windows(pps.len()).any(|x| x == pps));
        assert!(f1.data.windows(idr.len()).any(|x| x == idr));

        let f2 = r
            .next_frame_timeout(Duration::from_secs(1))
            .unwrap()
            .unwrap();
        assert_eq!(
            f2.kind,
            FrameKind::Video {
                codec: VideoCodec::H264,
                keyframe: false
            }
        );
        assert_eq!(f2.pts, 2000);
        assert_eq!(f2.data, [&[0, 0, 0, 1][..], &pframe].concat());

        let aac = [0x21u8, 0x10, 0x04, 0x60, 0x8c, 0x1c];
        w.write_audio(&aac, 2, 0).unwrap();
        let f3 = r
            .next_frame_timeout(Duration::from_secs(1))
            .unwrap()
            .unwrap();
        assert_eq!(f3.kind, FrameKind::Audio { format: 2 });
        assert_eq!(f3.data, aac);
        assert_eq!(r.overruns(), 0);
    }

    #[test]
    fn wrap_around_and_reader_lag() {
        let ch = unique_channel();
        // Small ring: 256 bytes/block, 4 blocks = 1024 bytes.
        let mut w = Writer::create(ch, 0, 256, 4).unwrap();
        let mut r = Reader::open(ch, 0).unwrap();
        let payload = [0x41u8; 60];
        // Write and read across several wraps.
        for i in 0..80u64 {
            let frame = [0x41u8, (i & 0xff) as u8, 0x55, 0x66];
            let key = i % 20 == 0;
            let nal = if key {
                &[0x65u8, (i & 0xff) as u8, 1, 2, 3, 4][..]
            } else {
                &frame[..]
            };
            w.write_nal(nal, i * 100, VideoCodec::H264).unwrap();
            let f = r
                .next_frame_timeout(Duration::from_secs(1))
                .unwrap()
                .unwrap();
            assert_eq!(f.pts, i * 100);
            assert_eq!(
                f.kind,
                FrameKind::Video {
                    codec: VideoCodec::H264,
                    keyframe: key
                }
            );
            assert!(f.data.ends_with(nal));
        }
        assert_eq!(r.overruns(), 0);

        // Let the writer lap the reader: write more than the whole ring.
        for i in 80..110u64 {
            w.write_video_frame(&payload, false, i * 100, VideoCodec::H264)
                .unwrap();
        }
        // The next poll detects the overrun, resyncs to the end, and returns
        // no frame until new data arrives.
        assert!(r.try_next_frame().unwrap().is_none());
        assert_eq!(r.overruns(), 1);
        w.write_video_frame(&[0x41, 0xaa, 0xbb], false, 99_999, VideoCodec::H264)
            .unwrap();
        let f = r
            .next_frame_timeout(Duration::from_secs(1))
            .unwrap()
            .unwrap();
        assert_eq!(f.pts, 99_999);
        assert_eq!(f.data, vec![0x41, 0xaa, 0xbb]);
    }

    #[test]
    fn mode_zero_waits_for_parse_position() {
        let ch = unique_channel();
        let mut w = Writer::create(ch, 0, 4096, 4).unwrap();
        let mut r = Reader::open(ch, 0).unwrap();
        w.write_video_frame(&[0, 0, 0, 1, 0x65, 1, 2, 3], true, 42, VideoCodec::H264)
            .unwrap();
        // Switch header to parsed mode without advancing parse pos: the
        // reader must not see the frame until parse catches up.
        unsafe { wr_u32(w.header.ptr, OFF_MODE, 0) };
        assert!(r.try_next_frame().unwrap().is_none());
        unsafe {
            wr_u32(
                w.header.ptr,
                OFF_PARSE_POS,
                rd_u32(w.header.ptr, OFF_WRITE_POS),
            );
            wr_u32(
                w.header.ptr,
                OFF_PARSE_CYCLE,
                rd_u32(w.header.ptr, OFF_WRITE_CYCLE),
            );
        }
        let f = r
            .next_frame_timeout(Duration::from_secs(1))
            .unwrap()
            .unwrap();
        assert_eq!(f.pts, 42);
    }

    #[test]
    fn h265_encoder_and_audio_do_not_overwrite_it() {
        let ch = unique_channel();
        let mut w = Writer::create(ch, 0, 4096, 4).unwrap();
        let mut r = Reader::open(ch, 0).unwrap();
        let vps = [0x40u8, 0x01, 0x0c, 0x01];
        let idr = [0x26u8, 0x01, 0xaf, 0x08, 0x80];
        assert!(w.write_nal(&vps, 0, VideoCodec::H265).unwrap().is_none());
        assert!(w.write_nal(&idr, 1000, VideoCodec::H265).unwrap().is_some());
        assert_eq!(probe_encoder(ch, 0).unwrap(), VideoCodec::H265);
        w.write_audio(&[0x21, 0x10, 0x04, 0x60, 0x8c, 0x1c], 2, 0)
            .unwrap();
        assert_eq!(probe_encoder(ch, 0).unwrap(), VideoCodec::H265);
        assert_eq!(r.encoder().unwrap(), VideoCodec::H265);
        let f = r
            .next_frame_timeout(Duration::from_secs(1))
            .unwrap()
            .unwrap();
        assert_eq!(
            f.kind,
            FrameKind::Video {
                codec: VideoCodec::H265,
                keyframe: true
            }
        );
        assert!(f.data.ends_with(&idr));
    }

    #[test]
    fn header_fields_and_keyframe_index() {
        let ch = unique_channel();
        let mut w = Writer::create(ch, 0, 512, 4).unwrap();
        w.write_video_frame(&[0, 0, 0, 1, 0x65, 9, 8, 7], true, 123, VideoCodec::H264)
            .unwrap();
        let p = w.header.ptr;
        unsafe {
            assert_eq!(rd_u32(p, OFF_CHANNEL), ch);
            assert_eq!(rd_u32(p, OFF_STREAM), 0);
            assert_eq!(rd_u32(p, OFF_BLOCK_SIZE), 512);
            assert_eq!(rd_u32(p, OFF_BLOCK_COUNT), 4);
            assert_eq!(rd_u32(p, OFF_DATA_SIZE), 2048);
            assert_eq!(rd_u32(p, OFF_HDR_SIZE), HEADER_SIZE as u32);
            assert_eq!(rd_u32(p, OFF_MODE), 1);
            assert_eq!(rd_u32(p, OFF_KFRAME_LIST + 4), 1);
            assert_eq!(rd_u32(p, OFF_KFRAME_LIST + 8), 0); // pos
            assert_eq!(rd_u64(p, OFF_KFRAME_LIST + 8 + 16), 123); // pts
            assert_eq!(rd_u64(p, OFF_CUR_PTS), 123);
            assert_eq!(rd_u32(p, OFF_TOTAL_BYTES) as usize, 24 + 8 + 8);
            assert_eq!(rd_u32(p, OFF_FRAME_COUNT), 1);
            assert_eq!(rd_u32(p, OFF_VIDEO_INFO), 0);
        }
        w.set_video_info(1920, 1080, 15);
        unsafe {
            assert_eq!(rd_u32(p, OFF_VIDEO_INFO), 1);
            assert_eq!(rd_u32(p, OFF_VIDEO_INFO + 4), 1920);
            assert_eq!(rd_u32(p, OFF_VIDEO_INFO + 8), 1080);
            assert_eq!(rd_u32(p, OFF_VIDEO_INFO + 12), 15);
        }
    }

    #[test]
    fn reader_detects_a_reset_or_removed_buffer() {
        let ch = unique_channel();
        let mut w = Writer::create(ch, 0, 4096, 4).unwrap();
        let mut r = Reader::open(ch, 0).unwrap();
        w.write_video_frame(&[0, 0, 0, 1, 0x65, 1], true, 7, VideoCodec::H264)
            .unwrap();
        assert!(r.try_next_frame().unwrap().is_some());

        // A writer reset wipes our reader slot.
        let base = OFF_READERS + r.slot * READER_SLOT_SIZE;
        unsafe { wr_u32(w.header.ptr, base + SLOT_IN_USE, 0) };
        r.last_check = Instant::now() - CHECK_INTERVAL;
        let e = r.try_next_frame().unwrap_err().to_string();
        assert!(e.contains("reset"), "{e}");

        // A removed/recreated segment is detected even if the old mapping
        // still has our slot marked in use.
        drop(w);
        let _w2 = Writer::create(ch, 0, 4096, 4).unwrap();
        unsafe { wr_u32(r.header.ptr, base + SLOT_IN_USE, 1) };
        r.last_check = Instant::now() - CHECK_INTERVAL;
        let e = r.try_next_frame().unwrap_err().to_string();
        assert!(e.contains("replaced"), "{e}");
    }

    #[tokio::test]
    async fn async_stream_yields_frames() {
        let ch = unique_channel();
        let mut w = Writer::create(ch, 0, 4096, 4).unwrap();
        let r = Reader::open(ch, 0).unwrap();
        let mut s = Box::pin(r.into_stream());
        use futures_util::StreamExt;
        w.write_video_frame(&[0, 0, 0, 1, 0x65, 1], true, 7, VideoCodec::H264)
            .unwrap();
        let f = tokio::time::timeout(Duration::from_secs(1), s.next())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        assert_eq!(f.pts, 7);
    }
}
