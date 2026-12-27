//! The stream buffer's writer side, for tests without a camera: creates a
//! buffer in the format `device` writes and writes frames as it does
//! (`c_Streambuf_imp::Nalu_write` / `write_audio`). Built only
//! for tests (`cfg(test)` or the `test-support` feature), never for the camera.

use super::*;
use std::time::{SystemTime, UNIX_EPOCH};

// Header and block-info fields only the writer sets.
pub(super) const SHM_WRITER_FLAGS: c_int = 0x380; // IPC_CREAT | 0600
pub(super) const OFF_CHANNEL: usize = 0x00;
pub(super) const OFF_STREAM: usize = 0x04;
pub(super) const OFF_VIDEO_INFO: usize = 0xb4c;
pub(super) const OFF_TOTAL_BYTES: usize = 0xb5c;
pub(super) const OFF_FRAME_COUNT: usize = 0xb60;
pub(super) const OFF_KFRAME_LIST: usize = 0xb68;
pub(super) const KFRAME_ENTRY_SIZE: usize = 0x20;
pub(super) const KFRAME_ENTRIES: usize = 256;
pub(super) const OFF_CUR_PTS: usize = 0x2bc0;
pub(super) const OFF_CAMERA_STAT: usize = 0x2bcc;
pub(super) const OFF_LOCK_INFO: usize = 0x2b7c;
pub(super) const OFF_VIDEO_SERIAL: usize = 0x2bbc;
pub(super) const BLOCK_CYCLE: usize = 0x00;
pub(super) const BLOCK_LIST_HEAD: usize = 0x04;
pub(super) const BLOCK_LIST_COUNT: usize = 0x08;
pub(super) const BLOCK_ENTRY_BASE: usize = 0x0c;
pub(super) const BLOCK_ENTRIES: usize = 24;
pub(super) const BLOCK_ENTRY_SIZE: usize = 8;

impl Shm {
    fn create(key: u32, size: usize) -> Result<Shm> {
        let mut id = unsafe { libc::shmget(key as libc::key_t, size, SHM_WRITER_FLAGS) };
        if id < 0 {
            // An existing segment may be smaller than requested: remove it and
            // retry.  Stock `create_shm` expects the writer to own the segment.
            let old = unsafe { libc::shmget(key as libc::key_t, 1, 0) };
            if old >= 0 {
                unsafe { libc::shmctl(old, libc::IPC_RMID, ptr::null_mut()) };
                id = unsafe { libc::shmget(key as libc::key_t, size, SHM_WRITER_FLAGS) };
            }
        }
        if id < 0 {
            bail!(
                "shmget(key={key:#x}, size={size}, writer) failed: {}",
                std::io::Error::last_os_error()
            );
        }
        let p = shm_ptr(id, false)?;
        unsafe { ptr::write_bytes(p, 0, size) };
        Ok(Shm {
            id,
            ptr: p,
            remove_on_drop: true,
        })
    }
}

impl VideoCodec {
    fn fourcc(self) -> &'static [u8; 4] {
        match self {
            VideoCodec::H264 => b"H264",
            VideoCodec::H265 => b"H265",
        }
    }
    fn byte(self) -> u8 {
        match self {
            VideoCodec::H264 => b'0',
            VideoCodec::H265 => b'1',
        }
    }
}

unsafe fn wr_u64(ptr: *mut u8, off: usize, v: u64) {
    ptr::write_volatile(ptr.add(off) as *mut u64, v)
}

fn now_secs() -> u32 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs() as u32)
}

fn copy_into_ring(ptr: *mut u8, size: usize, pos: usize, src: &[u8]) {
    let first = (size - pos).min(src.len());
    unsafe {
        ptr::copy_nonoverlapping(src.as_ptr(), ptr.add(pos), first);
        if src.len() > first {
            ptr::copy_nonoverlapping(src.as_ptr().add(first), ptr, src.len() - first);
        }
    }
}

/// Creates and writes a stream buffer in the same format as the stock writer.
pub struct Writer {
    pub(super) header: Shm,
    pub(super) data: Shm,
    pub(super) channel: u32,
    pub(super) stream: u32,
    pub(super) block_size: usize,
    pub(super) block_count: usize,
    pub(super) data_size: usize,
}

unsafe impl Send for Writer {}

impl Writer {
    /// Create (or reinitialise) a channel/stream buffer.  `block_size` is the
    /// stock block/chunk size (`hdr+0x4c`), `block_count` the number of blocks
    /// (`hdr+0x50`); the data ring is `block_size * block_count` bytes plus
    /// `block_count` 0xcc-byte block-info records.
    pub fn create(
        channel: u32,
        stream: u32,
        block_size: usize,
        block_count: usize,
    ) -> Result<Writer> {
        if block_size == 0 || block_count == 0 {
            bail!("block_size and block_count must be nonzero");
        }
        let data_size = block_size
            .checked_mul(block_count)
            .context("stream buffer data size overflow")?;
        if data_size > u32::MAX as usize {
            bail!("stream buffer data size too large");
        }
        let data_len = data_size
            .checked_add(block_count * BLOCK_INFO_SIZE)
            .context("stream buffer data size overflow")?;
        let header = Shm::create(header_key(channel, stream), HEADER_SIZE)?;
        let data = Shm::create(data_key(channel, stream), data_len)?;

        let w = Writer {
            header,
            data,
            channel,
            stream,
            block_size,
            block_count,
            data_size,
        };
        unsafe {
            wr_u32(w.header.ptr, OFF_CHANNEL, channel);
            wr_u32(w.header.ptr, OFF_STREAM, stream);
            wr_u32(w.header.ptr, OFF_BLOCK_SIZE, block_size as u32);
            wr_u32(w.header.ptr, OFF_BLOCK_COUNT, block_count as u32);
            wr_u32(w.header.ptr, OFF_READER_COUNT, 0);
            wr_u32(w.header.ptr, OFF_DATA_SIZE, data_size as u32);
            wr_u32(w.header.ptr, OFF_WRITE_POS, 0);
            wr_u32(w.header.ptr, OFF_WRITE_CYCLE, 0);
            wr_u32(w.header.ptr, OFF_PARSE_POS, 0);
            wr_u32(w.header.ptr, OFF_PARSE_CYCLE, 0);
            wr_u32(w.header.ptr, OFF_INFO_CAP, INFO_CAPACITY as u32);
            wr_u32(w.header.ptr, OFF_INFO_LEN, 0);
            wr_u32(w.header.ptr, OFF_VIDEO_INFO, 0);
            wr_u32(w.header.ptr, OFF_TOTAL_BYTES, 0);
            wr_u32(w.header.ptr, OFF_FRAME_COUNT, 0);
            wr_u32(w.header.ptr, OFF_KFRAME_LIST, 0);
            wr_u32(w.header.ptr, OFF_KFRAME_LIST + 4, 0);
            wr_u32(w.header.ptr, OFF_CUR_PTS, 0);
            wr_u32(w.header.ptr, OFF_CUR_PTS + 4, 0);
            wr_u32(w.header.ptr, OFF_VIDEO_SERIAL, 0);
            wr_u32(w.header.ptr, OFF_CAMERA_STAT, 0);
            wr_u32(w.header.ptr, OFF_HDR_SIZE, HEADER_SIZE as u32);
            // Nalu_write/write_video change the mode to 1/2 (raw ring); the
            // stock router creates with mode 0.
            wr_u32(w.header.ptr, OFF_MODE, 1);
            wr_u32(w.header.ptr, OFF_MODE + 4, 1);
            for off in [OFF_LOCK_MAIN, OFF_LOCK_INFO, OFF_LOCK_POS] {
                wr_u32(w.header.ptr, off, 0);
                wr_u32(w.header.ptr, off + 4, 0x800);
            }
            // Block info records: cycle = 0, empty sbkframeinfo lists.
            for i in 0..block_count {
                let blk = w.data.ptr.add(data_size + i * BLOCK_INFO_SIZE);
                wr_u32(blk, BLOCK_CYCLE, 0);
                wr_u32(blk, BLOCK_LIST_HEAD, 0);
                wr_u32(blk, BLOCK_LIST_COUNT, 0);
                ptr::write_bytes(
                    blk.add(BLOCK_ENTRY_BASE),
                    0,
                    BLOCK_ENTRIES * BLOCK_ENTRY_SIZE,
                );
            }
        }
        Ok(w)
    }

    pub fn channel(&self) -> u32 {
        self.channel
    }
    pub fn stream(&self) -> u32 {
        self.stream
    }
    pub fn block_size(&self) -> usize {
        self.block_size
    }
    pub fn block_count(&self) -> usize {
        self.block_count
    }
    pub fn data_size(&self) -> usize {
        self.data_size
    }

    /// Write a pre-framed Annex B access unit as one BaiChuan video frame
    /// (`_streambuf` 24-byte header + optional 8-byte keyframe time + payload
    /// + zero padding to 8 bytes).
    pub fn write_video_frame(
        &mut self,
        annex_b: &[u8],
        keyframe: bool,
        pts: u64,
        codec: VideoCodec,
    ) -> Result<()> {
        self.write_video_bytes(annex_b, keyframe, pts, codec, false)
    }

    fn write_video_bytes(
        &mut self,
        payload: &[u8],
        keyframe: bool,
        pts: u64,
        codec: VideoCodec,
        clear_info: bool,
    ) -> Result<()> {
        if payload.is_empty() {
            bail!("empty video payload");
        }
        let payload_len = payload.len();
        let extra_len = if keyframe { 8usize } else { 0 };
        let total = 24 + extra_len + align8(payload_len);
        if total > self.data_size {
            bail!(
                "frame of {total} bytes does not fit in {} byte ring",
                self.data_size
            );
        }
        let time = now_secs();
        let mut bytes = Vec::with_capacity(total);
        bytes.push(codec.byte());
        bytes.push(if keyframe { b'0' } else { b'1' });
        bytes.extend_from_slice(b"dc");
        bytes.extend_from_slice(codec.fourcc());
        bytes.extend_from_slice(&(payload_len as u32).to_le_bytes());
        bytes.extend_from_slice(&(extra_len as u16).to_le_bytes());
        bytes.extend_from_slice(&0u16.to_le_bytes());
        bytes.extend_from_slice(&pts.to_le_bytes());
        if keyframe {
            bytes.extend_from_slice(&time.to_le_bytes());
            bytes.extend_from_slice(&0u32.to_le_bytes());
        }
        bytes.extend_from_slice(payload);
        bytes.resize(total, 0);
        self.write_frame_bytes(
            &bytes,
            Some(codec),
            keyframe.then_some((time, pts)),
            clear_info,
        )
    }

    /// Write one NAL unit like stock `c_streambuf_imp::Nalu_write`: SPS/PPS/SEI
    /// NALs are buffered and prepended to the next frame; an IDR NAL becomes a
    /// keyframe frame; other NALs become non-keyframe frames.
    pub fn write_nal(
        &mut self,
        nal: &[u8],
        pts: u64,
        codec: VideoCodec,
    ) -> Result<Option<(bool, u64, u32)>> {
        if nal.is_empty() {
            bail!("empty NAL");
        }
        let (is_info, keyframe) = match codec {
            VideoCodec::H264 => {
                let t = nal[0] & 0x1f;
                (matches!(t, 6..=8), t == 5)
            }
            VideoCodec::H265 => {
                let t = (nal[0] >> 1) & 0x3f;
                (matches!(t, 32 | 33 | 34 | 39), matches!(t, 16..=21))
            }
        };
        if is_info {
            let _main = lock_wr(self.header.ptr, OFF_LOCK_MAIN)?;
            let len = unsafe { rd_u32(self.header.ptr, OFF_INFO_LEN) } as usize;
            let need = 4 + nal.len();
            if len + need > INFO_CAPACITY {
                bail!("info buffer overflow ({len}+{need} > {INFO_CAPACITY})");
            }
            unsafe {
                let dst = self.header.ptr.add(OFF_INFO_BUF + len);
                ptr::copy_nonoverlapping([0u8, 0, 0, 1].as_ptr(), dst, 4);
                ptr::copy_nonoverlapping(nal.as_ptr(), dst.add(4), nal.len());
                wr_u32(self.header.ptr, OFF_INFO_LEN, (len + need) as u32);
            }
            return Ok(None);
        }
        let info_len = unsafe { rd_u32(self.header.ptr, OFF_INFO_LEN) } as usize;
        let mut payload = Vec::with_capacity(info_len + 4 + nal.len());
        if info_len > 0 {
            let mut info = vec![0u8; info_len];
            unsafe {
                ptr::copy_nonoverlapping(
                    self.header.ptr.add(OFF_INFO_BUF),
                    info.as_mut_ptr(),
                    info_len,
                );
            }
            payload.extend_from_slice(&info);
        }
        payload.extend_from_slice(&[0, 0, 0, 1]);
        payload.extend_from_slice(nal);
        let time = now_secs();
        self.write_video_bytes(&payload, keyframe, pts, codec, true)?;
        Ok(Some((keyframe, pts, time)))
    }

    /// Write an audio frame: 8-byte `{codec+'0', format+'1', 'w','b', len,
    /// len}` header + payload + zero padding to 8 bytes.
    pub fn write_audio(&mut self, data: &[u8], format: u8, codec: u8) -> Result<()> {
        if format > 4 {
            bail!("audio format index {format} out of range 0..=4");
        }
        let len = u16::try_from(data.len()).context("audio frame too long")?;
        let total = 8 + align8(data.len());
        if total > self.data_size {
            bail!("audio frame of {total} bytes does not fit in ring");
        }
        let mut bytes = Vec::with_capacity(total);
        bytes.push(codec + b'0');
        bytes.push(format + b'1');
        bytes.extend_from_slice(&0x6277u16.to_le_bytes());
        bytes.extend_from_slice(&len.to_le_bytes());
        bytes.extend_from_slice(&len.to_le_bytes());
        bytes.extend_from_slice(data);
        bytes.resize(total, 0);
        self.write_frame_bytes(&bytes, None, None, false)
    }

    fn write_frame_bytes(
        &mut self,
        bytes: &[u8],
        codec: Option<VideoCodec>,
        keyframe: Option<(u32, u64)>,
        clear_info: bool,
    ) -> Result<()> {
        let _main = lock_wr(self.header.ptr, OFF_LOCK_MAIN)?;
        let start_pos = unsafe { rd_u32(self.header.ptr, OFF_WRITE_POS) } as usize;
        let start_cycle = unsafe { rd_u32(self.header.ptr, OFF_WRITE_CYCLE) };
        self.clear_overwritten(bytes.len());
        self.put_bytes(bytes);
        unsafe {
            if let Some(codec) = codec {
                wr_u32(self.header.ptr, OFF_ENCODER, codec as u32);
            }
            wr_u32(
                self.header.ptr,
                OFF_TOTAL_BYTES,
                rd_u32(self.header.ptr, OFF_TOTAL_BYTES).wrapping_add(bytes.len() as u32),
            );
            wr_u32(
                self.header.ptr,
                OFF_FRAME_COUNT,
                rd_u32(self.header.ptr, OFF_FRAME_COUNT).wrapping_add(1),
            );
            if let Some((time, pts)) = keyframe {
                wr_u32(self.header.ptr, OFF_VIDEO_SERIAL, pts as u32);
                wr_u32(self.header.ptr, OFF_CUR_PTS, pts as u32);
                wr_u32(self.header.ptr, OFF_CUR_PTS + 4, (pts >> 32) as u32);
                self.push_keyframe(start_pos, start_cycle, time, pts);
                self.push_block_info(start_pos, start_cycle, time);
            }
            if clear_info {
                wr_u32(self.header.ptr, OFF_INFO_LEN, 0);
            }
        }
        Ok(())
    }

    fn put_bytes(&mut self, mut src: &[u8]) {
        while !src.is_empty() {
            let pos = unsafe { rd_u32(self.header.ptr, OFF_WRITE_POS) } as usize;
            let chunk = src.len().min(self.data_size - pos);
            copy_into_ring(self.data.ptr, self.data_size, pos, &src[..chunk]);
            {
                let _pos = lock_wr(self.header.ptr, OFF_LOCK_POS).unwrap();
                let mut new_pos = pos + chunk;
                if new_pos >= self.data_size {
                    new_pos -= self.data_size;
                    let cyc = unsafe { rd_u32(self.header.ptr, OFF_WRITE_CYCLE) };
                    unsafe { wr_u32(self.header.ptr, OFF_WRITE_CYCLE, cyc.wrapping_add(1)) };
                }
                unsafe { wr_u32(self.header.ptr, OFF_WRITE_POS, new_pos as u32) };
            }
            src = &src[chunk..];
        }
    }

    fn clear_overwritten(&mut self, len: usize) {
        let wpos = unsafe { rd_u32(self.header.ptr, OFF_WRITE_POS) } as usize;
        let wcycle = unsafe { rd_u32(self.header.ptr, OFF_WRITE_CYCLE) };
        // Purge keyframes whose start lies in the bytes about to be overwritten.
        let contains = |p: usize| -> bool {
            if len >= self.data_size {
                true
            } else if wpos + len <= self.data_size {
                p >= wpos && p < wpos + len
            } else {
                p >= wpos || p < wpos + len - self.data_size
            }
        };
        let head = unsafe { rd_u32(self.header.ptr, OFF_KFRAME_LIST) };
        let count = unsafe { rd_u32(self.header.ptr, OFF_KFRAME_LIST + 4) };
        let mut kept: Vec<[u32; 8]> = Vec::with_capacity(count as usize);
        for i in 0..count {
            let idx = ((head + i) & 0xff) as usize;
            let off = OFF_KFRAME_LIST + 8 + idx * KFRAME_ENTRY_SIZE;
            let mut entry = [0u32; 8];
            for (j, w) in entry.iter_mut().enumerate() {
                *w = unsafe { rd_u32(self.header.ptr, off + j * 4) };
            }
            if !contains(entry[0] as usize) {
                kept.push(entry);
            }
        }
        if kept.len() != count as usize || head != 0 {
            unsafe {
                wr_u32(self.header.ptr, OFF_KFRAME_LIST, 0);
                wr_u32(self.header.ptr, OFF_KFRAME_LIST + 4, kept.len() as u32);
            }
            for (i, entry) in kept.iter().enumerate() {
                let off = OFF_KFRAME_LIST + 8 + i * KFRAME_ENTRY_SIZE;
                for (j, w) in entry.iter().enumerate() {
                    unsafe { wr_u32(self.header.ptr, off + j * 4, *w) };
                }
            }
        }
        // Clear block-info lists for blocks overlapped by the write.
        let start_blk = wpos / self.block_size;
        let end_blk = if len == 0 {
            start_blk
        } else {
            (wpos + len - 1) / self.block_size
        };
        let mut blk = start_blk;
        loop {
            let b = blk % self.block_count;
            let base = self.data_size + b * BLOCK_INFO_SIZE;
            unsafe {
                let blkptr = self.data.ptr.add(base);
                wr_u32(blkptr, BLOCK_CYCLE, wcycle);
                wr_u32(blkptr, BLOCK_LIST_HEAD, 0);
                wr_u32(blkptr, BLOCK_LIST_COUNT, 0);
                ptr::write_bytes(
                    blkptr.add(BLOCK_ENTRY_BASE),
                    0,
                    BLOCK_ENTRIES * BLOCK_ENTRY_SIZE,
                );
            }
            if blk >= end_blk || len >= self.data_size {
                if len >= self.data_size && blk + 1 < start_blk + self.block_count {
                    blk += 1;
                    continue;
                }
                break;
            }
            blk += 1;
        }
    }

    fn push_keyframe(&mut self, pos: usize, cycle: u32, time: u32, pts: u64) {
        let head = unsafe { rd_u32(self.header.ptr, OFF_KFRAME_LIST) };
        let count = unsafe { rd_u32(self.header.ptr, OFF_KFRAME_LIST + 4) };
        if count as usize >= KFRAME_ENTRIES {
            return;
        }
        let idx = ((head + count) & 0xff) as usize;
        let off = OFF_KFRAME_LIST + 8 + idx * KFRAME_ENTRY_SIZE;
        let serial = unsafe { rd_u32(self.header.ptr, OFF_VIDEO_SERIAL) };
        unsafe {
            wr_u32(self.header.ptr, off, pos as u32);
            wr_u32(self.header.ptr, off + 4, cycle);
            wr_u32(self.header.ptr, off + 8, time);
            wr_u32(self.header.ptr, off + 12, 0);
            wr_u64(self.header.ptr, off + 16, pts);
            wr_u32(self.header.ptr, off + 24, serial);
            wr_u32(self.header.ptr, off + 28, 0);
            wr_u32(self.header.ptr, OFF_KFRAME_LIST + 4, count + 1);
        }
    }

    fn push_block_info(&mut self, pos: usize, cycle: u32, time: u32) {
        let blk_idx = (pos / self.block_size) % self.block_count;
        let base = self.data_size + blk_idx * BLOCK_INFO_SIZE;
        unsafe {
            let blk = self.data.ptr.add(base);
            if rd_u32(blk, BLOCK_CYCLE) != cycle {
                wr_u32(blk, BLOCK_CYCLE, cycle);
                wr_u32(blk, BLOCK_LIST_HEAD, 0);
                wr_u32(blk, BLOCK_LIST_COUNT, 0);
                ptr::write_bytes(
                    blk.add(BLOCK_ENTRY_BASE),
                    0,
                    BLOCK_ENTRIES * BLOCK_ENTRY_SIZE,
                );
            }
            let head = rd_u32(blk, BLOCK_LIST_HEAD);
            let count = rd_u32(blk, BLOCK_LIST_COUNT);
            if count as usize >= BLOCK_ENTRIES {
                return;
            }
            let slot = ((head + count) % BLOCK_ENTRIES as u32) as usize;
            let entry = blk.add(BLOCK_ENTRY_BASE + slot * BLOCK_ENTRY_SIZE);
            wr_u32(entry, 0, (pos % self.block_size) as u32);
            wr_u32(entry, 4, time);
            wr_u32(blk, BLOCK_LIST_COUNT, count + 1);
        }
    }

    /// Update the header's `video_info_t` (width/height/...); kept for callers
    /// that know the SPS geometry.  Four u32 fields at `hdr+0xb4c`; the first is
    /// the stock "valid" flag forced to 1 by `set_video_info`.
    pub fn set_video_info(&mut self, width: u32, height: u32, fps: u32) {
        let _info = lock_wr(self.header.ptr, OFF_LOCK_INFO).unwrap();
        unsafe {
            wr_u32(self.header.ptr, OFF_VIDEO_INFO, 1);
            wr_u32(self.header.ptr, OFF_VIDEO_INFO + 4, width);
            wr_u32(self.header.ptr, OFF_VIDEO_INFO + 8, height);
            wr_u32(self.header.ptr, OFF_VIDEO_INFO + 12, fps);
        }
    }
}
