//! The stream buffer's writer side, for tests without a camera: creates a
//! buffer in the format `device` writes and writes frames as it does
//! (`c_Streambuf_imp::write_video` / `write_audio`). Built only
//! for tests (`cfg(test)` or the `test-support` feature), never for the camera.

use super::*;
use std::time::{SystemTime, UNIX_EPOCH};

// Header fields only the writer sets. The stock writer also indexes keyframes
// (firmware/re/FIRMWARE.md), which neither this one nor the reader does.
pub(super) const SHM_WRITER_FLAGS: c_int = 0x380; // IPC_CREAT | 0600
pub(super) const OFF_CHANNEL: usize = 0x00;
pub(super) const OFF_STREAM: usize = 0x04;
pub(super) const OFF_TOTAL_BYTES: usize = 0xb5c;
pub(super) const OFF_FRAME_COUNT: usize = 0xb60;
pub(super) const OFF_CUR_PTS: usize = 0x2bc0;
pub(super) const OFF_LOCK_INFO: usize = 0x2b7c;
pub(super) const OFF_VIDEO_SERIAL: usize = 0x2bbc;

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

fn now_secs() -> u32 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs() as u32)
}

/// `nals` as one Annex B access unit, the payload of a video frame: a
/// keyframe's starts with its SPS and PPS.
pub fn access_unit(nals: &[&[u8]]) -> Vec<u8> {
    nals.iter()
        .flat_map(|n| [&[0, 0, 0, 1], *n].concat())
        .collect()
}

/// Creates and writes a stream buffer in the same format as the stock writer.
pub struct Writer {
    pub(super) header: Shm,
    pub(super) data: Shm,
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
            data_size,
        };
        unsafe {
            wr_u32(w.header.ptr, OFF_CHANNEL, channel);
            wr_u32(w.header.ptr, OFF_STREAM, stream);
            wr_u32(w.header.ptr, OFF_BLOCK_SIZE, block_size as u32);
            wr_u32(w.header.ptr, OFF_BLOCK_COUNT, block_count as u32);
            wr_u32(w.header.ptr, OFF_DATA_SIZE, data_size as u32);
            wr_u32(w.header.ptr, OFF_INFO_CAP, INFO_CAPACITY as u32);
            wr_u32(w.header.ptr, OFF_HDR_SIZE, HEADER_SIZE as u32);
            // The stock router creates with mode 0; write_video changes it to 2.
            wr_u32(w.header.ptr, OFF_MODE, 2);
            wr_u32(w.header.ptr, OFF_MODE + 4, 1);
            for off in [OFF_LOCK_MAIN, OFF_LOCK_INFO, OFF_LOCK_POS] {
                wr_u32(w.header.ptr, off + 4, 0x800);
            }
        }
        Ok(w)
    }

    /// Write a picture (an [`access_unit`]) as `device` does in the sub
    /// streams: only keyframes have an extended header, their time.
    pub fn write_video(
        &mut self,
        payload: &[u8],
        keyframe: bool,
        pts: u64,
        codec: VideoCodec,
    ) -> Result<()> {
        let time = [now_secs().to_le_bytes(), [0; 4]].concat();
        let extra = if keyframe { &time[..] } else { &[] };
        self.write_video_with(extra, payload, keyframe, pts, codec)
    }

    /// Write a picture with the extended header `extra`, which in the main
    /// stream carries the AI metadata ([`ai_metadata`]): 24-byte header,
    /// `extra`, payload, zero padding to 8 bytes.
    pub fn write_video_with(
        &mut self,
        extra: &[u8],
        payload: &[u8],
        keyframe: bool,
        pts: u64,
        codec: VideoCodec,
    ) -> Result<()> {
        if payload.is_empty() {
            bail!("empty video payload");
        }
        let payload_len = payload.len();
        let extra_len = u16::try_from(extra.len()).context("extended header too long")?;
        let total = 24 + extra.len() + align8(payload_len);
        if total > self.data_size {
            bail!(
                "frame of {total} bytes does not fit in {} byte ring",
                self.data_size
            );
        }
        let mut bytes = Vec::with_capacity(total);
        bytes.push(codec.byte());
        bytes.push(if keyframe { b'0' } else { b'1' });
        bytes.extend_from_slice(b"dc");
        bytes.extend_from_slice(codec.fourcc());
        bytes.extend_from_slice(&(payload_len as u32).to_le_bytes());
        bytes.extend_from_slice(&extra_len.to_le_bytes());
        bytes.extend_from_slice(&0u16.to_le_bytes());
        bytes.extend_from_slice(&pts.to_le_bytes());
        bytes.extend_from_slice(extra);
        bytes.extend_from_slice(payload);
        bytes.resize(total, 0);
        self.write_frame_bytes(&bytes, Some(codec), keyframe.then_some(pts))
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
        self.write_frame_bytes(&bytes, None, None)
    }

    fn write_frame_bytes(
        &mut self,
        bytes: &[u8],
        codec: Option<VideoCodec>,
        key_pts: Option<u64>,
    ) -> Result<()> {
        let _main = lock_wr(self.header.ptr, OFF_LOCK_MAIN)?;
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
            if let Some(pts) = key_pts {
                wr_u32(self.header.ptr, OFF_VIDEO_SERIAL, pts as u32);
                wr_u32(self.header.ptr, OFF_CUR_PTS, pts as u32);
                wr_u32(self.header.ptr, OFF_CUR_PTS + 4, (pts >> 32) as u32);
            }
        }
        Ok(())
    }

    fn put_bytes(&mut self, mut src: &[u8]) {
        while !src.is_empty() {
            let pos = unsafe { rd_u32(self.header.ptr, OFF_WRITE_POS) } as usize;
            let chunk = src.len().min(self.data_size - pos);
            // SAFETY: the chunk ends at the end of the ring at the latest.
            unsafe { ptr::copy_nonoverlapping(src.as_ptr(), self.data.ptr.add(pos), chunk) };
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
}
