//! Reader and test writer for the Reolink firmware's shared-memory stream
//! buffer (`libstreambuffer.so` / `libbase.so`).
//!
//! The layout and locking come from those ARM binaries and were checked
//! against the stock `rtsp` under qemu. `device` writes in mode 2
//! (`write_video`/`write_audio`). Main-stream video frames carry an extended
//! header with the camera's AI metadata (timestamp, frame counter, AI frame
//! size and detection boxes), wrapped in a small LZ4-frame TLV; see
//! [`super::ai_metadata`].
//!
//! `device` writes encoded frames to this buffer and the other stock processes
//! read them. A reader registers in a slot, follows the writer and yields
//! [`Frame`]s ([`super::stream`] sends them to Protect). The writer side
//! (`streambuf_writer.rs`) is built for tests only.
//!
//! Video payloads are Annex B access units (with SPS/PPS prepended to
//! keyframes by the stock writer); audio payloads are ADTS AAC frames (format
//! index 4 / `'5'`, 16 kHz mono AAC-LC, as `device` writes in the emulated
//! camera).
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
//! `protect::live`).

use super::ai_metadata::{self, AiMetadata};
use super::le;
use crate::camera::VideoCodec;
use anyhow::{bail, Context, Result};
use std::os::raw::{c_int, c_void};
use std::ptr;
use std::sync::atomic::{fence, AtomicU32, Ordering};
use std::time::{Duration, Instant};

/// How often a reader looks for the next frame: the stock `rtsp`'s usual
/// `usleep(10000)` between tries (frames come every 40-66 ms).
const POLL: Duration = Duration::from_millis(10);
/// How long to wait for a lock, held for microseconds otherwise: a process that
/// died holding one never releases it, and waiting blocks the whole bridge.
const LOCK_TIMEOUT: Duration = Duration::from_millis(250);
/// After how many looks for a frame a reader checks that its shared-memory
/// segment is still the live one (not removed/recreated or reset by a restarted
/// writer): under a second. Counted because a look at the clock is two system
/// calls on the camera (musl tries `clock_gettime64` first, which Linux 4.19
/// doesn't have).
const CHECK_EVERY: u32 = 32;
/// How long [`Reader::next_frame`] waits without a frame before returning an
/// error, so a stream task can reopen the buffer after `device` or `router`
/// restarts.
const IDLE_TIMEOUT: Duration = Duration::from_secs(5);
/// How many frames in a row [`Reader::next_frame`] finds waiting before it
/// skips to the next keyframe. Just under a second of the bench camera's audio
/// and video (26-36 frames/s): Protect drops video that is a second late, and a
/// skip loses up to a keyframe interval (2-4 s).
const MAX_BEHIND: u32 = 24;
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

/// Between tries for the lock at `off`; an error once it took too long. `since`
/// is the first try's time.
fn lock_wait(since: &mut Option<Instant>, off: usize) -> Result<()> {
    if since.get_or_insert_with(Instant::now).elapsed() > LOCK_TIMEOUT {
        bail!("stream buffer lock {off:#x} is stuck");
    }
    std::thread::yield_now();
    Ok(())
}

fn wrlock(ptr: *mut u8, off: usize) -> Result<()> {
    let mut since = None;
    let w = lock_word(ptr, off);
    let pid = (std::process::id() & 0xffff) << 16;
    loop {
        if w.load(Ordering::Relaxed) == 0 {
            fence(Ordering::Acquire);
            if w.compare_exchange(0, pid, Ordering::Acquire, Ordering::Relaxed)
                .is_ok()
            {
                return Ok(());
            }
        }
        lock_wait(&mut since, off)?;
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

fn rdlock(ptr: *mut u8, off: usize) -> Result<()> {
    let mut since = None;
    let w = lock_word(ptr, off);
    loop {
        let v = w.load(Ordering::Relaxed);
        if v == (v & 0xffff) {
            fence(Ordering::Acquire);
            if w.compare_exchange(v, v + 1, Ordering::Acquire, Ordering::Relaxed)
                .is_ok()
            {
                return Ok(());
            }
        }
        lock_wait(&mut since, off)?;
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

fn lock_wr(ptr: *mut u8, off: usize) -> Result<Guard> {
    wrlock(ptr, off)?;
    Ok(Guard {
        ptr,
        off,
        write: true,
    })
}

fn lock_rd(ptr: *mut u8, off: usize) -> Result<Guard> {
    rdlock(ptr, off)?;
    Ok(Guard {
        ptr,
        off,
        write: false,
    })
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
    // SAFETY: `out` is as long as the length passed.
    unsafe { copy_ring_raw(ptr, size, pos, out.as_mut_ptr(), out.len()) }
}

/// Fill `out` with `len` bytes, without clearing it first.
fn copy_ring_to_vec(ptr: *const u8, size: usize, pos: usize, len: usize, out: &mut Vec<u8>) {
    out.clear();
    out.reserve(len);
    // SAFETY: there is room for `len` bytes, and all of them are written.
    unsafe {
        copy_ring_raw(ptr, size, pos, out.as_mut_ptr(), len);
        out.set_len(len);
    }
}

unsafe fn copy_ring_raw(ptr: *const u8, size: usize, pos: usize, out: *mut u8, len: usize) {
    let first = (size - pos).min(len);
    ptr::copy_nonoverlapping(ptr.add(pos), out, first);
    if len > first {
        ptr::copy_nonoverlapping(ptr, out.add(first), len - first);
    }
}

fn codec_from_fourcc(b: &[u8]) -> Option<VideoCodec> {
    match b {
        b"H264" => Some(VideoCodec::H264),
        b"H265" => Some(VideoCodec::H265),
        _ => None,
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
    let tag = le::u16_at(h, 2);
    if tag == 0x6364 {
        // 'd','c' video header
        let keyframe = match h[1] {
            b'0' => true,
            b'1' | b'5' => false,
            _ => return None,
        };
        let codec = codec_from_fourcc(&h[4..8])?;
        let payload_len = le::u32_at(h, 8) as usize;
        if payload_len == 0 || payload_len >= data_size {
            return None;
        }
        let extra_len = le::u16_at(h, 12) as usize;
        let total = 24usize
            .checked_add(extra_len)?
            .checked_add(align8(payload_len))?;
        if total > data_size {
            return None;
        }
        let pts = le::u64_at(h, 16);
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
        let payload_len = le::u16_at(h, 4) as usize;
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
    /// Since the last check ([`CHECK_EVERY`]).
    looks: u32,
    block_size: usize,
    block_count: usize,
    data_size: usize,
    slot: usize,
    pos: usize,
    cycle: u32,
    overruns: u64,
    /// A frame's buffer to use again ([`Reader::recycle`]).
    spare: Vec<u8>,
    /// Frames [`Reader::next_frame`] found waiting since it last caught up.
    behind: u32,
    /// Frames were skipped, or none read yet: only a keyframe decodes.
    need_keyframe: bool,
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
        let _main = lock_wr(header.ptr, OFF_LOCK_MAIN)?;
        let mut count = unsafe { rd_u32(header.ptr, OFF_READER_COUNT) };
        if count as usize >= READER_SLOTS {
            count = unsafe { free_dead_slots(header.ptr) };
        }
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
            looks: 0,
            block_size,
            block_count,
            data_size,
            slot,
            pos: start_pos,
            cycle: start_cycle,
            overruns: 0,
            spare: Vec::new(),
            behind: 0,
            need_keyframe: true,
        })
    }

    /// Number of times the reader was lapped by the writer, or fell behind, and
    /// resynced.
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
    pub fn info_buffer(&self) -> Result<Vec<u8>> {
        let _main = lock_wr(self.header.ptr, OFF_LOCK_MAIN)?;
        let len = unsafe { rd_u32(self.header.ptr, OFF_INFO_LEN) } as usize;
        let cap = unsafe { rd_u32(self.header.ptr, OFF_INFO_CAP) } as usize;
        let len = len.min(cap).min(INFO_CAPACITY);
        let mut out = vec![0u8; len];
        if len > 0 {
            unsafe {
                ptr::copy_nonoverlapping(self.header.ptr.add(OFF_INFO_BUF), out.as_mut_ptr(), len);
            }
        }
        Ok(out)
    }

    /// The video codec recorded in the buffer header (`hdr+0x08`).
    pub fn encoder(&self) -> Result<VideoCodec> {
        decode_encoder(unsafe { rd_u32(self.header.ptr, OFF_ENCODER) })
    }

    fn snapshot(&self) -> Result<Snapshot> {
        let _pos = lock_rd(self.header.ptr, OFF_LOCK_POS)?;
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
        Ok(Snapshot {
            write_pos,
            write_cycle,
            visible_pos,
            visible_cycle,
        })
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
        self.need_keyframe = true;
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

    /// Check, every [`CHECK_EVERY`] looks, that this reader's shared
    /// memory is still live and its slot wasn't wiped by a writer reset.
    fn check_current(&mut self) -> Result<()> {
        self.looks += 1;
        if self.looks < CHECK_EVERY {
            return Ok(());
        }
        self.looks = 0;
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
            let snap = self.snapshot()?;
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
            let audio_tag = le::u16_at(&h, 2) == 0x6277;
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
                    let mut extra = vec![0u8; extra_len.min(ai_metadata::MAX_LEN)];
                    copy_ring(
                        self.data.ptr,
                        self.data_size,
                        (self.pos + 24) % self.data_size,
                        &mut extra,
                    );
                    if keyframe && extra.len() >= 4 {
                        parsed.time = le::u32_at(&extra, 0);
                    }
                    if keyframe || extra.len() == extra_len {
                        parsed.ai = ai_metadata::parse(&extra, keyframe);
                    }
                }
            }
            let mut data = std::mem::take(&mut self.spare);
            copy_ring_to_vec(
                self.data.ptr,
                self.data_size,
                (self.pos + parsed.payload_offset) % self.data_size,
                parsed.payload_len,
                &mut data,
            );
            // If the writer lapped us while we copied, discard and resync.
            let after = self.snapshot()?;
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

    /// Block until the next frame arrives (polling; async code uses
    /// [`Reader::next_frame`]) or `timeout` passes.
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

    /// Done with `frame`: its buffer is used for the next one.
    pub fn recycle(&mut self, frame: Frame) {
        self.spare = frame.data;
    }

    /// The next frame, starting with a keyframe. An error when none came for
    /// [`IDLE_TIMEOUT`], so the caller can reopen the buffer.
    ///
    /// The camera's ring buffer (seconds of video) is the queue: a stalled
    /// media sink costs no memory. A caller more than [`MAX_BEHIND`] frames
    /// behind goes on with the next live keyframe, so the resumed stream
    /// decodes.
    pub async fn next_frame(&mut self) -> Result<Frame> {
        loop {
            let frame = match tokio::time::timeout(IDLE_TIMEOUT, self.arrival()).await {
                Ok(frame) => frame?,
                Err(_) => bail!(
                    "stream buffer ch{} stream{}: no frames for {}s",
                    self.channel,
                    self.stream,
                    IDLE_TIMEOUT.as_secs()
                ),
            };
            if self.behind > MAX_BEHIND {
                tracing::debug!(
                    channel = self.channel,
                    stream = self.stream,
                    "stream buffer reader behind; skipping to the next keyframe"
                );
                let snap = self.snapshot()?;
                self.resync(&snap);
                self.behind = 0;
            } else if !self.need_keyframe
                || matches!(frame.kind, FrameKind::Video { keyframe: true, .. })
            {
                self.need_keyframe = false;
                return Ok(frame);
            }
            self.recycle(frame);
        }
    }

    /// Whatever frame comes next, counting those that were already there.
    async fn arrival(&mut self) -> Result<Frame> {
        loop {
            if let Some(frame) = self.try_next_frame()? {
                self.behind += 1;
                return Ok(frame);
            }
            self.behind = 0;
            tokio::time::sleep(POLL).await;
        }
    }
}

/// Free the slots of readers that were killed, which nothing else does before
/// the camera restarts: those the writer has lapped twice (a live reader starts
/// over once it is lapped). Returns how many are still in use. Call it with the
/// main lock held.
unsafe fn free_dead_slots(header: *mut u8) -> u32 {
    let write_cycle = rd_u32(header, OFF_WRITE_CYCLE);
    let mut in_use = 0;
    for i in 0..READER_SLOTS {
        let base = OFF_READERS + i * READER_SLOT_SIZE;
        if rd_u32(header, base + SLOT_IN_USE) == 0 {
            continue;
        }
        if write_cycle.wrapping_sub(rd_u32(header, base + SLOT_READ_CYCLE)) >= 2 {
            wr_u32(header, base + SLOT_IN_USE, 0);
        } else {
            in_use += 1;
        }
    }
    wr_u32(header, OFF_READER_COUNT, in_use);
    in_use
}

impl Drop for Reader {
    fn drop(&mut self) {
        let Ok(_main) = lock_wr(self.header.ptr, OFF_LOCK_MAIN) else {
            return; // the next reader to find no free slot frees it
        };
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
        r.looks = CHECK_EVERY;
        let e = r.try_next_frame().unwrap_err().to_string();
        assert!(e.contains("reset"), "{e}");

        // A removed/recreated segment is detected even if the old mapping
        // still has our slot marked in use.
        drop(w);
        let _w2 = Writer::create(ch, 0, 4096, 4).unwrap();
        unsafe { wr_u32(r.header.ptr, base + SLOT_IN_USE, 1) };
        r.looks = CHECK_EVERY;
        let e = r.try_next_frame().unwrap_err().to_string();
        assert!(e.contains("replaced"), "{e}");
    }

    #[test]
    fn a_stuck_lock_is_an_error() {
        let ch = unique_channel();
        let w = Writer::create(ch, 0, 4096, 4).unwrap();
        let mut r = Reader::open(ch, 0).unwrap();
        let held = lock_wr(w.header.ptr, OFF_LOCK_POS).unwrap();
        let e = r.try_next_frame().unwrap_err().to_string();
        assert!(e.contains("stuck"), "{e}");
        drop(held);
        assert!(r.try_next_frame().unwrap().is_none());
    }

    #[test]
    fn slots_of_killed_readers_are_used_again() {
        let ch = unique_channel();
        let mut w = Writer::create(ch, 0, 256, 4).unwrap();
        let open = || Reader::open(ch, 0);
        let killed: Vec<_> = (1..READER_SLOTS).map(|_| open().unwrap()).collect();
        let mut live = open().unwrap();
        assert!(open().is_err());
        for i in 0..100 {
            w.write_video_frame(&[0x41; 60], false, i, VideoCodec::H264)
                .unwrap();
            live.try_next_frame().unwrap().unwrap();
        }
        let _new = open().unwrap();
        w.write_video_frame(&[0x41; 60], false, 100, VideoCodec::H264)
            .unwrap();
        assert_eq!(live.try_next_frame().unwrap().unwrap().pts, 100);
        drop(killed);
    }

    #[tokio::test]
    async fn a_reader_behind_skips_to_the_next_keyframe() {
        let ch = unique_channel();
        let mut w = Writer::create(ch, 0, 4096, 4).unwrap();
        let mut r = Reader::open(ch, 0).unwrap();
        let mut write = |keyframe, pts| {
            let nal = if keyframe { 0x65 } else { 0x41 };
            w.write_video_frame(&[0, 0, 0, 1, nal, 1], keyframe, pts, VideoCodec::H264)
                .unwrap();
        };
        // The stream starts with a keyframe.
        write(false, 1);
        write(true, 2);
        assert_eq!(r.next_frame().await.unwrap().pts, 2);

        for pts in 3..40 {
            write(false, pts);
        }
        // A few of the waiting frames, then the first live keyframe.
        let mut pts = 2;
        while let Ok(frame) = tokio::time::timeout(POLL * 3, r.next_frame()).await {
            pts += 1;
            assert_eq!(frame.unwrap().pts, pts);
        }
        assert!(pts <= 2 + u64::from(MAX_BEHIND), "{pts}");
        write(false, 40);
        write(true, 41);
        write(false, 42);
        assert_eq!(r.next_frame().await.unwrap().pts, 41);
        assert_eq!(r.next_frame().await.unwrap().pts, 42);
    }
}
