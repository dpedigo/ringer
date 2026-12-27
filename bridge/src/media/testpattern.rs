//! The video source for testing: an ffmpeg test pattern and tone, with the
//! overlay Protect sets drawn on it.

use super::snapshot::{ffmpeg, tmp_path};
use super::{sink, xflv};
use crate::camera::{settings::Overlay, VideoCodec};
use anyhow::{Context, Result};
use std::process::Stdio;
use tokio::io::AsyncReadExt;
use tokio::process::Command;

/// Of the tone's AAC.
const SAMPLE_RATE: u32 = 48_000;

/// drawtext text-file content for an overlay (None = nothing to draw). Written
/// to a file so the filter graph needs no escaping; only drawtext's expansion
/// syntax applies: `%%` is a literal %, `\:` a colon inside %{localtime:...}.
pub fn overlay_text(o: &Overlay) -> Option<String> {
    let mut parts = Vec::new();
    if let Some(name) = o.name.as_deref().filter(|n| !n.is_empty()) {
        parts.push(name.replace('%', "%%"));
    }
    if o.date == Some(true) {
        let fmt = o.date_format.as_deref().unwrap_or("%Y-%m-%d %H:%M:%S");
        parts.push(format!("%{{localtime:{}}}", fmt.replace(':', "\\:")));
    }
    (!parts.is_empty()).then(|| parts.join("  "))
}

/// The JPEG the video1 stream writes once a second, for snapshots.
pub fn snapshot_path(mac: &str) -> std::path::PathBuf {
    tmp_path(mac, "-video1.jpg")
}

/// ffmpeg command producing plain FLV (H.264 + 48 kHz mono AAC) on stdout from
/// a test pattern + tone; for video1 also a JPEG a second at
/// [`snapshot_path`].
fn ffmpeg_cmd(t: &sink::Target, mac: &str, overlay: Option<&str>) -> Command {
    let key = t.key.as_str();
    let xflv::StreamInfo {
        width: w,
        height: h,
        fps,
        ..
    } = t.info;
    let mut c = ffmpeg();
    c.arg("-y");
    let src = format!("testsrc2=size={w}x{h}:rate={fps}");
    c.args(["-re", "-f", "lavfi", "-i", &src]);
    c.args([
        "-re",
        "-f",
        "lavfi",
        "-i",
        &format!("sine=frequency=440:sample_rate={SAMPLE_RATE}"),
    ]);
    // The overlay, drawn top-left like a UniFi camera.
    let mut vf = "null".to_string();
    if let Some(text) = overlay {
        let file = tmp_path(mac, &format!("-{key}.osd"));
        if std::fs::write(&file, text).is_ok() {
            vf = format!(
                "drawtext=textfile={}:fontsize={}:fontcolor=white:box=1:boxcolor=black@0.4:boxborderw=6:x=16:y=16",
                file.display(),
                (h / 24).max(12)
            );
        }
    }
    let snapshots = key == "video1";
    let graph = if snapshots {
        format!("[0:v]{vf},split=2[v][s];[s]fps=1[j]")
    } else {
        format!("[0:v]{vf}[v]")
    };
    c.args(["-filter_complex", &graph, "-map", "[v]", "-map", "1:a"]);
    let g = (fps * t.idr_secs).to_string();
    let b = t.info.video_bps.to_string();
    // As a real camera: no B-frames, fixed IDR interval, BT.709.
    c.args([
        "-c:v",
        "libx264",
        "-preset",
        "veryfast",
        "-tune",
        "zerolatency",
        "-pix_fmt",
        "yuv420p",
        "-profile:v",
        "main",
        "-bf",
        "0",
        // One slice per frame: zerolatency turns sliced threads on, and
        // Protect's live view showed black with multi-slice frames.
        "-x264-params",
        "sliced-threads=0",
        "-g",
        &g,
        "-keyint_min",
        &g,
        "-sc_threshold",
        "0",
        "-b:v",
        &b,
        "-maxrate",
        &b,
        "-bufsize",
        &b,
        "-colorspace",
        "bt709",
        "-color_primaries",
        "bt709",
        "-color_trc",
        "bt709",
    ]);
    c.args(["-c:a", "aac", "-b:a", "64k", "-ac", "1"])
        .args(["-ar", &SAMPLE_RATE.to_string()]);
    c.args(["-f", "flv", "-flvflags", "no_duration_filesize", "-"]);
    if snapshots {
        c.args(["-map", "[j]", "-q:v", "4", "-f", "image2", "-update", "1"]);
        c.args(["-atomic_writing", "1"]).arg(snapshot_path(mac));
    }
    c.stdin(Stdio::null()).stdout(Stdio::piped());
    c
}

/// Takes ffmpeg's FLV apart into the frames a camera has.
#[derive(Default)]
struct Demuxer {
    buf: Vec<u8>,
    /// Past the FLV header.
    started: bool,
}

impl Demuxer {
    const HEADER: usize = 13; // with PreviousTagSize0

    /// Take the next bytes from ffmpeg, and append what they complete to
    /// `out` through `mux`, as stream `key`.
    fn feed(&mut self, data: &[u8], key: &str, mux: &mut xflv::Muxer, out: &mut Vec<u8>) {
        self.buf.extend_from_slice(data);
        if !self.started {
            if self.buf.len() < Self::HEADER {
                return;
            }
            self.buf.drain(..Self::HEADER);
            self.started = true;
        }
        let mut rest = &self.buf[..];
        while rest.len() >= 11 {
            let size = u32::from_be_bytes([0, rest[1], rest[2], rest[3]]) as usize;
            let end = 11 + size + 4;
            if rest.len() < end {
                break;
            }
            let ts = u32::from_be_bytes([rest[7], rest[4], rest[5], rest[6]]);
            tag(rest[0], ts, &rest[11..11 + size], key, mux, out);
            rest = &rest[end..];
        }
        let used = self.buf.len() - rest.len();
        self.buf.drain(..used);
    }
}

/// One FLV tag; ffmpeg's own onMetaData is skipped.
fn tag(kind: u8, ts: u32, body: &[u8], key: &str, mux: &mut xflv::Muxer, out: &mut Vec<u8>) {
    match (kind, body) {
        // H.264: the frame type and codec, 0 = sequence header or 1 = NAL
        // units, and the composition time (0: no B-frames).
        (9, [0x17 | 0x27, 0, _, _, _, avcc @ ..]) => mux.avc_sequence_header(avcc, out),
        (9, [first @ (0x17 | 0x27), 1, _, _, _, data @ ..]) => {
            let mut nals = split_nals(data);
            nals.retain(|n| !xflv::is_avc_param(n));
            if !nals.is_empty() {
                mux.feed_access_unit(VideoCodec::H264, &nals, ts, *first == 0x17, out);
            }
        }
        (8, [0xAF, 0, asc @ ..]) => {
            mux.aac_sequence_header(asc, out);
            mux.enable_transcoder(asc, SAMPLE_RATE, 1);
        }
        (8, [0xAF, 1, au @ ..]) => {
            mux.push_aac(key, au);
            mux.feed_audio_frame(au, ts, out);
        }
        _ => {}
    }
}

/// The NAL units in `data`, each after its 4-byte length.
fn split_nals(mut data: &[u8]) -> Vec<&[u8]> {
    let mut nals = Vec::new();
    while let Some((len, rest)) = data.split_first_chunk::<4>() {
        let Some((nal, rest)) = rest.split_at_checked(u32::from_be_bytes(*len) as usize) else {
            break;
        };
        if !nal.is_empty() {
            nals.push(nal);
        }
        data = rest;
    }
    nals
}

/// One push of a stream to Protect: ffmpeg -> extended FLV -> TCP. Returns
/// when either side ends.
pub async fn stream_once(t: &sink::Target, mac: &str, overlay: Option<&str>) -> Result<()> {
    let key = t.key.as_str();
    let mut child = ffmpeg_cmd(t, mac, overlay)
        .spawn()
        .context("spawning ffmpeg")?;
    let mut src = child.stdout.take().context("ffmpeg stdout")?;
    let mut mux = xflv::Muxer::new();
    let mut sink = sink::Sink::connect(t, &mux).await?;
    tracing::info!(
        key,
        host = t.host,
        port = t.port,
        name = t.info.name,
        "media connected, bootstrap sent"
    );

    let mut demux = Demuxer::default();
    let mut ibuf = vec![0u8; 64 * 1024];
    let mut out = Vec::new();
    loop {
        tokio::select! {
            n = src.read(&mut ibuf) => {
                let n = n?;
                if n == 0 {
                    anyhow::bail!("ffmpeg ended ({:?})", child.wait().await.ok());
                }
                demux.feed(&ibuf[..n], key, &mut mux, &mut out);
                sink.send(&mut out).await?;
            }
            r = sink.watch_server(&mux) => r?,
        }
        sink.report(&mux);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn overlay_text_escapes() {
        let o = Overlay {
            name: Some("Front 100%".into()),
            date: Some(true),
            date_format: Some("%Y-%m-%d %H:%M".into()),
            ..Overlay::default()
        };
        assert_eq!(
            overlay_text(&o).unwrap(),
            "Front 100%%  %{localtime:%Y-%m-%d %H\\:%M}"
        );
        assert_eq!(overlay_text(&Overlay::default()), None);
    }

    /// The video1 ffmpeg streams FLV and keeps a JPEG of the same picture,
    /// with the overlay, for snapshots.
    #[tokio::test]
    async fn video1_writes_snapshots() {
        let mac = format!("AABBCC{:06X}", std::process::id() & 0xff_ffff);
        let path = snapshot_path(&mac);
        let _ = std::fs::remove_file(&path);
        let target = sink::Target {
            host: String::new(),
            port: 0,
            key: "video1".into(),
            info: xflv::StreamInfo {
                name: "test".into(),
                stream_id: 0,
                width: 1920,
                height: 1080,
                fps: 15,
                video_bps: 2_800_000,
                audio_bps: 64_000,
            },
            idr_secs: 5,
            on_codec: None,
            connected: Default::default(),
        };
        let mut child = ffmpeg_cmd(&target, &mac, Some("Front")).spawn().unwrap();
        let mut out = child.stdout.take().unwrap();
        let mut flv = [0u8; 3];
        out.read_exact(&mut flv).await.unwrap();
        assert_eq!(&flv, b"FLV");
        let drain = tokio::spawn(async move {
            let mut buf = vec![0u8; 64 * 1024];
            while out.read(&mut buf).await.is_ok_and(|n| n > 0) {}
        });
        let mut jpeg = Vec::new();
        for _ in 0..100 {
            tokio::time::sleep(std::time::Duration::from_millis(100)).await;
            jpeg = std::fs::read(&path).unwrap_or_default();
            if !jpeg.is_empty() {
                break;
            }
        }
        child.kill().await.unwrap();
        drain.abort();
        let _ = std::fs::remove_file(&path);
        let _ = std::fs::remove_file(tmp_path(&mac, "-video1.osd"));
        assert!(
            jpeg.starts_with(&[0xff, 0xd8]) && jpeg.ends_with(&[0xff, 0xd9]),
            "no snapshot JPEG at {} ({} bytes)",
            path.display(),
            jpeg.len()
        );
    }

    /// However ffmpeg's output is cut up, the muxer gets whole frames.
    #[test]
    fn demuxes_ffmpegs_flv() {
        let mut flv = vec![0; Demuxer::HEADER];
        let mut tag = |kind: u8, ts: u8, body: &[u8]| {
            flv.extend_from_slice(&[kind, 0, 0, body.len() as u8, 0, 0, ts, 0, 0, 0, 0]);
            flv.extend_from_slice(body);
            flv.extend_from_slice(&[0; 4]);
        };
        tag(18, 0, b"onMetaData");
        tag(9, 0, &[0x17, 0, 0, 0, 0, 1, 0x4d]);
        // An SPS, which goes only in the sequence header, and the picture.
        tag(
            9,
            0,
            &[0x17, 1, 0, 0, 0, 0, 0, 0, 2, 0x67, 9, 0, 0, 0, 2, 0x65, 7],
        );
        tag(9, 66, &[0x27, 1, 0, 0, 0, 0, 0, 0, 2, 0x41, 8]);
        for step in [1, 7, flv.len()] {
            let (mut demux, mut mux, mut out) =
                (Demuxer::default(), xflv::Muxer::new(), Vec::new());
            for part in flv.chunks(step) {
                demux.feed(part, "video1", &mut mux, &mut out);
            }
            let has = |body: &[u8]| out.windows(body.len()).any(|w| w == body);
            assert!(has(&[0x17, 0, 0, 0, 0, 1, 0x4d]), "sequence header");
            assert!(has(&[0x17, 1, 0, 0, 0, 0, 0, 0, 2, 0x65, 7]), "keyframe");
            assert!(has(&[0x27, 1, 0, 0, 0, 0, 0, 0, 2, 0x41, 8]), "frame");
            assert_eq!((mux.stats.tags, mux.stats.keyframes), (3, 1));
        }
    }
}
