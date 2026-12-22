//! Snapshots over the message bus, as `cgiserver`'s `cmd=Snap` takes them
//! (`cgi_cmd_snap`; `device`'s handler is `FUN_00056174`): `MSG_SNAP_SNAPPIC`
//! to `AUTO`, which routes it to `device`'s `SNAP` module (114). `device`
//! writes a JPEG under `/mnt/tmp` and answers with its path; the bridge reads
//! the file and posts `MSG_SNAP_DEL` with the path so `device` can delete it
//! (it also deletes unreleased files after a timeout). A request within about
//! 100 ticks of a finished one gets that same snapshot again.

use super::bus::Bus;
use super::store::AUTO;
use anyhow::{ensure, Context, Result};
use std::time::{Duration, Instant};

pub const MSG_SNAP_SNAPPIC: u32 = 13001;
pub const MSG_SNAP_DEL: u32 = 13004;
/// `{chn, type, width, height, quality, 0...}`.
const REQUEST_LEN: usize = 52;
/// The path, NUL-padded, then 16 bytes not decoded.
const REPLY_LEN: usize = 144;
const PATH_LEN: usize = 128;
/// `cgiserver`'s wait for the answer.
const TIMEOUT: Duration = Duration::from_millis(28_000);

/// The SNAPPIC request: channel 0, a JPEG (type 0) at the stream's own size
/// (width and height 0), quality 100, as `cgiserver` sends for `cmd=Snap`
/// without a size.
pub fn request() -> Vec<u8> {
    request_sized(0, 0)
}

/// The SNAPPIC request for a JPEG at least `width` x `height`: channel 0,
/// stream 0, quality 100. `device` ignores the stream field when both width
/// and height are nonzero and its media adapter picks the smallest configured
/// stream encoder whose area covers the request (on the bench camera the
/// 640x480 sub stream for Protect's 640x360 and 360x360 cuts; the main stream
/// only for requests larger than its third stream).
pub fn request_sized(width: u32, height: u32) -> Vec<u8> {
    let mut d = vec![0u8; REQUEST_LEN];
    d[8..12].copy_from_slice(&width.to_le_bytes());
    d[12..16].copy_from_slice(&height.to_le_bytes());
    d[16..20].copy_from_slice(&100u32.to_le_bytes());
    d
}

/// The width and height from a JPEG's SOF marker, if it has one.
pub fn jpeg_size(data: &[u8]) -> Option<(u32, u32)> {
    let mut i = 2;
    while i + 4 <= data.len() {
        if data[i] != 0xff {
            i += 1;
            continue;
        }
        let marker = data[i + 1];
        if marker == 0xff {
            i += 1;
            continue;
        }
        // Standalone markers with no length field.
        if marker == 0xd8 || marker == 0x01 || (0xd0..=0xd7).contains(&marker) {
            i += 2;
            continue;
        }
        if marker == 0xd9 || marker == 0xda {
            break;
        }
        let len = usize::from(u16::from_be_bytes([data[i + 2], data[i + 3]]));
        if len < 2 || i + 2 + len > data.len() {
            return None;
        }
        if matches!(marker, 0xc0..=0xc3 | 0xc5..=0xc7 | 0xc9..=0xcb | 0xcd..=0xcf) {
            if len < 7 {
                return None;
            }
            let h = u32::from(u16::from_be_bytes([data[i + 5], data[i + 6]]));
            let w = u32::from(u16::from_be_bytes([data[i + 7], data[i + 8]]));
            return (w > 0 && h > 0).then_some((w, h));
        }
        i += 2 + len;
    }
    None
}

pub fn reply_path(data: &[u8]) -> Result<String> {
    ensure!(
        data.len() == REPLY_LEN,
        "bus: SNAPPIC answer is {} bytes, expected {REPLY_LEN}",
        data.len()
    );
    let p = &data[..PATH_LEN];
    let end = p.iter().position(|&b| b == 0).unwrap_or(PATH_LEN);
    let path = std::str::from_utf8(&p[..end]).context("bus: SNAPPIC path isn't UTF-8")?;
    ensure!(!path.is_empty(), "bus: SNAPPIC answer has no path");
    Ok(path.to_string())
}

/// The u32 at offset 128 of a SNAPPIC answer: `device` sends the JPEG's byte
/// size there (non-zero on success; the failure reply has 0).
pub fn reply_size(data: &[u8]) -> Result<u32> {
    ensure!(
        data.len() == REPLY_LEN,
        "bus: SNAPPIC answer is {} bytes, expected {REPLY_LEN}",
        data.len()
    );
    Ok(u32::from_le_bytes(data[128..132].try_into().unwrap()))
}

/// `MSG_SNAP_DEL`'s payload: the path in 128 NUL-padded bytes.
fn del(path: &str) -> Vec<u8> {
    let mut d = vec![0u8; PATH_LEN];
    let n = path.len().min(PATH_LEN - 1);
    d[..n].copy_from_slice(&path.as_bytes()[..n]);
    d
}

pub async fn snap(bus: &Bus) -> Result<Vec<u8>> {
    snap_request(bus, request()).await
}

/// The JPEG may be a different size; the caller crops/scales it.
pub async fn snap_sized(bus: &Bus, width: u32, height: u32) -> Result<Vec<u8>> {
    snap_request(bus, request_sized(width, height)).await
}

async fn snap_request(bus: &Bus, request: Vec<u8>) -> Result<Vec<u8>> {
    let started = Instant::now();
    let a = bus
        .request(AUTO, MSG_SNAP_SNAPPIC, request, TIMEOUT)
        .await?;
    let reply_ms = started.elapsed().as_millis() as u64;
    ensure!(a.ret >= 0, "bus: SNAPPIC failed ({})", a.ret);
    let path = reply_path(&a.data)?;
    let declared = reply_size(&a.data)?;
    let jpeg = tokio::fs::read(&path).await;
    // Release it whether or not it read: `device` deletes it once released.
    if let Err(e) = bus.post(AUTO, MSG_SNAP_DEL, del(&path)) {
        tracing::debug!("bus: SNAP_DEL {path}: {e:#}");
    }
    let jpeg = jpeg.with_context(|| format!("bus: reading the snapshot {path}"))?;
    ensure!(
        jpeg.starts_with(&[0xff, 0xd8]),
        "bus: snapshot {path} isn't a JPEG"
    );
    tracing::debug!(
        len = jpeg.len(),
        declared,
        reply_ms,
        total_ms = started.elapsed().as_millis() as u64,
        %path,
        "bus <- snapshot"
    );
    Ok(jpeg)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::reolink::bus::fake_router::{serve, Seen};
    use std::sync::{Arc, Mutex};
    use tokio::sync::mpsc;

    #[test]
    fn request_matches_cgiserver() {
        let r = request();
        assert_eq!(r.len(), 52);
        assert_eq!(&r[16..20], &100u32.to_le_bytes());
        assert!(r[..16].iter().chain(&r[20..]).all(|&b| b == 0));
    }

    #[test]
    fn sized_request_encodes_width_height_and_quality() {
        let r = request_sized(640, 360);
        assert_eq!(r.len(), 52);
        assert_eq!(&r[0..4], &0u32.to_le_bytes());
        assert_eq!(&r[4..8], &0u32.to_le_bytes());
        assert_eq!(&r[8..12], &640u32.to_le_bytes());
        assert_eq!(&r[12..16], &360u32.to_le_bytes());
        assert_eq!(&r[16..20], &100u32.to_le_bytes());
        assert!(r[20..].iter().all(|&b| b == 0));
    }

    #[test]
    fn jpeg_size_reads_the_sof_marker() {
        let px = vec![128u8; 7 * 5 * 3];
        let mut buf = Vec::new();
        jpeg_encoder::Encoder::new(&mut buf, 80)
            .encode(&px, 7, 5, jpeg_encoder::ColorType::Rgb)
            .unwrap();
        assert_eq!(jpeg_size(&buf), Some((7, 5)));
        assert_eq!(jpeg_size(&[0xff, 0xd8, 0xff, 0xd9]), None);
        assert_eq!(jpeg_size(&[1, 2, 3]), None);
    }

    #[test]
    fn reply_paths() {
        let mut d = vec![0u8; 144];
        d[..14].copy_from_slice(b"/mnt/tmp/a.jpg");
        d[128..132].copy_from_slice(&1234u32.to_le_bytes());
        d[140] = 7; // the trailing bytes don't matter
        assert_eq!(reply_path(&d).unwrap(), "/mnt/tmp/a.jpg");
        assert_eq!(reply_size(&d).unwrap(), 1234);
        assert!(reply_path(&d[..100]).is_err());
        assert!(reply_size(&d[..100]).is_err());
        assert!(reply_path(&[0u8; 144]).is_err());
        assert_eq!(del("/x").len(), 128);
    }

    /// The bus snapshot against a fake `device`: the request it gets, the
    /// file read, and the DEL that releases it.
    #[tokio::test]
    async fn snapshot_over_a_fake_bus() {
        let _test_lock = crate::reolink::bus::TEST_BUS_LOCK.lock().await;
        let dir = std::env::temp_dir().join(format!("ringer-snap-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let jpeg_path = dir.join("00_20261215120000000.jpg");
        std::fs::write(&jpeg_path, [0xff, 0xd8, 1, 2, 3, 0xff, 0xd9]).unwrap();
        let sock = dir.join("bus");
        let seen = Arc::new(Mutex::new(Seen {
            snap_path: Some(jpeg_path.to_string_lossy().into_owned()),
            ..Seen::default()
        }));
        let (_press, press_rx) = mpsc::unbounded_channel();
        tokio::spawn(serve(sock.clone(), seen.clone(), press_rx));
        tokio::time::sleep(Duration::from_millis(50)).await;
        let (events, _rx) = mpsc::unbounded_channel();
        let bus = Bus::default();
        tokio::spawn(bus.clone().run(sock.to_string_lossy().into_owned(), events));
        while !bus.connected() {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }

        let jpeg = snap(&bus).await.unwrap();
        assert_eq!(jpeg, [0xff, 0xd8, 1, 2, 3, 0xff, 0xd9]);
        // Let the fake `device` process the DEL (it deletes the file) before
        // writing the next one.
        tokio::time::sleep(Duration::from_millis(100)).await;
        std::fs::write(&jpeg_path, [0xff, 0xd8, 4, 5, 6, 0xff, 0xd9]).unwrap();
        let sized = snap_sized(&bus, 640, 360).await.unwrap();
        assert_eq!(sized, [0xff, 0xd8, 4, 5, 6, 0xff, 0xd9]);
        tokio::time::sleep(Duration::from_millis(100)).await;
        {
            let s = seen.lock().unwrap();
            assert_eq!(s.snaps, vec![request(), request_sized(640, 360)]);
            assert_eq!(
                s.snap_dels,
                vec![
                    del(&jpeg_path.to_string_lossy()),
                    del(&jpeg_path.to_string_lossy())
                ]
            );
        }

        // device refuses: an error, and nothing to release.
        seen.lock().unwrap().snap_path = None;
        assert!(snap(&bus).await.is_err());
        assert!(snap_sized(&bus, 640, 360).await.is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
