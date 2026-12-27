//! The video source for testing: an ffmpeg test pattern and tone, with the OSD
//! Protect sets drawn on it.

use super::snapshot::{ffmpeg, tmp_path};
use super::{sink, xflv};
use crate::camera::Osd;
use anyhow::{Context, Result};
use std::process::Stdio;
use tokio::io::AsyncReadExt;
use tokio::process::Command;

/// drawtext text-file content for an OSD (None = nothing to draw). Written to
/// a file so the filter graph needs no escaping; only drawtext's expansion
/// syntax applies: `%%` is a literal %, `\:` a colon inside %{localtime:...}.
fn osd_text(o: &Osd) -> Option<String> {
    let mut parts = Vec::new();
    if !o.tag.is_empty() {
        parts.push(o.tag.replace('%', "%%"));
    }
    if let Some(fmt) = &o.date {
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
fn ffmpeg_cmd(t: &sink::Target, mac: &str) -> Command {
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
        "sine=frequency=440:sample_rate=48000",
    ]);
    // OSD from ChangeOsdSettings, drawn top-left like a UniFi camera.
    let mut vf = "null".to_string();
    if let Some(text) = osd_text(&t.osd) {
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
    c.args(["-c:a", "aac", "-b:a", "64k", "-ar", "48000", "-ac", "1"]);
    c.args(["-f", "flv", "-flvflags", "no_duration_filesize", "-"]);
    if snapshots {
        c.args(["-map", "[j]", "-q:v", "4", "-f", "image2", "-update", "1"]);
        c.args(["-atomic_writing", "1"]).arg(snapshot_path(mac));
    }
    c.stdin(Stdio::null()).stdout(Stdio::piped());
    c
}

/// One push of a stream to Protect: ffmpeg -> extended FLV -> TCP. Returns
/// when either side ends.
pub async fn stream_once(t: &sink::Target, mac: &str) -> Result<()> {
    let key = t.key.as_str();
    let mut child = ffmpeg_cmd(t, mac).spawn().context("spawning ffmpeg")?;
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

    let mut ibuf = vec![0u8; 64 * 1024];
    loop {
        tokio::select! {
            n = src.read(&mut ibuf) => {
                let n = n?;
                if n == 0 {
                    anyhow::bail!("ffmpeg ended ({:?})", child.wait().await.ok());
                }
                let out = mux.feed(&ibuf[..n]);
                sink.write(&out).await?;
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
    fn osd_text_escapes() {
        let o = Osd {
            tag: "Front 100%".into(),
            date: Some("%Y-%m-%d %H:%M".into()),
        };
        assert_eq!(
            osd_text(&o).unwrap(),
            "Front 100%%  %{localtime:%Y-%m-%d %H\\:%M}"
        );
        assert_eq!(osd_text(&Osd::default()), None);
    }

    /// The video1 ffmpeg streams FLV and keeps a JPEG of the same picture,
    /// with the OSD, for snapshots.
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
            osd: Osd {
                tag: "Front".into(),
                date: None,
            },
            on_codec: None,
            connected: Default::default(),
        };
        let mut child = ffmpeg_cmd(&target, &mac).spawn().unwrap();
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
}
