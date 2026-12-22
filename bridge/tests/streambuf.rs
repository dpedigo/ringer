//! The stream buffer end to end: frames written in the camera's format (the
//! test-only writer) reach a fake Protect's media server through the bridge
//! (the reader and writer unit tests are in `src/reolink/streambuf.rs`).
mod common;

use ringer::reolink::streambuf;

use common::{
    adopt, flv_bodies, free_tcp_port, free_udp_port, scan, step, FakeProtect, FeedGuard, MAC,
};
use ringer::Args;
use serde_json::json;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;
use tokio::io::AsyncReadExt;

fn generate_clip_at(path: &Path) -> Option<Vec<Vec<u8>>> {
    let path = path.to_str().unwrap();
    let out = Command::new("ffmpeg")
        .args([
            "-y",
            "-hide_banner",
            "-loglevel",
            "error",
            "-f",
            "lavfi",
            "-i",
            "testsrc=size=320x240:rate=10",
            "-t",
            "1",
            "-c:v",
            "libx264",
            "-profile:v",
            "baseline",
            "-pix_fmt",
            "yuv420p",
            "-g",
            "10",
            "-keyint_min",
            "10",
            "-bf",
            "0",
            "-f",
            "h264",
            path,
        ])
        .output();
    let Ok(out) = out else {
        eprintln!("skipped: ffmpeg not available");
        return None;
    };
    if !out.status.success() {
        eprintln!(
            "skipped: ffmpeg could not encode h264: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        return None;
    }
    let bytes = std::fs::read(path).expect("read clip");
    // The stock writer never emits AUD NALs.
    let nals: Vec<_> = ringer::media::hevc::annex_b_nals(&bytes)
        .into_iter()
        .filter(|n| n[0] & 0x1f != 9)
        .map(<[u8]>::to_vec)
        .collect();
    if !nals.iter().any(|n| n[0] & 0x1f == 7) || !nals.iter().any(|n| n[0] & 0x1f == 5) {
        eprintln!("skipped: ffmpeg clip has no SPS/IDR");
        return None;
    }
    Some(nals)
}

/// A 16 kHz mono AAC-LC ADTS frame (256 bytes) with `marker` at the start of
/// its raw payload, as `device` writes into the stream buffer.
fn adts_frame(marker: &[u8]) -> (Vec<u8>, Vec<u8>) {
    let mut frame = vec![0u8; 256];
    frame[..7].copy_from_slice(&[0xff, 0xf9, 0x60, 0x40, 0x20, 0x02, 0x00]);
    frame[7..7 + marker.len()].copy_from_slice(marker);
    (frame, marker.to_vec())
}

/// The direct `Device` backend against the fake Protect: the Rust writer fills
/// streams 0 and 1 with H.264 and ADTS AAC (format index 4, as `device`
/// writes), the bridge opens the stream buffer and pushes extended FLV video
/// + audio to the fake media server. No stock rtsp is involved; the bus socket
/// is a dummy that never connects.
#[tokio::test]
async fn direct_streams_reach_fake_protect_media_server() {
    let _ = ringer::protect::tls::ring_provider().install_default();
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("streambuf-e2e");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let clip_path = dir.join("clip.h264");
    let Some(nals) = generate_clip_at(&clip_path) else {
        return;
    };

    let (audio_frame, audio_marker) = adts_frame(&[0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88]);
    let mut writer = streambuf::Writer::create(0, 0, 64 * 1024, 8).expect("create main writer");
    let mut sub_writer = streambuf::Writer::create(0, 1, 64 * 1024, 8).expect("create sub writer");
    let mut pts = 0u64;
    for nal in &nals {
        writer
            .write_nal(nal, pts, streambuf::VideoCodec::H264)
            .unwrap();
        sub_writer
            .write_nal(nal, pts, streambuf::VideoCodec::H264)
            .unwrap();
        pts += 100_000; // microseconds
    }
    let stop = Arc::new(AtomicBool::new(false));
    let stop_w = stop.clone();
    let feed_nals = nals.clone();
    let feed_audio = audio_frame.clone();
    let join = std::thread::spawn(move || {
        let mut writer = writer;
        let mut sub_writer = sub_writer;
        let mut pts = pts;
        let mut n = 0usize;
        while !stop_w.load(Ordering::Relaxed) {
            for nal in &feed_nals {
                if stop_w.load(Ordering::Relaxed) {
                    break;
                }
                let _ = writer.write_nal(nal, pts, streambuf::VideoCodec::H264);
                let _ = sub_writer.write_nal(nal, pts, streambuf::VideoCodec::H264);
                pts += 100_000;
                if n.is_multiple_of(2) {
                    // Device writes audio into each video stream buffer with
                    // format index 4 ('5'), codec '0', as ADTS AAC.
                    let _ = writer.write_audio(&feed_audio, 4, 0);
                    let _ = sub_writer.write_audio(&feed_audio, 4, 0);
                }
                n += 1;
                std::thread::sleep(Duration::from_millis(5));
            }
        }
    });
    let _feed = FeedGuard {
        stop,
        join: Some(join),
    };

    let protect = FakeProtect::bind().await;
    let console = format!("127.0.0.1:{}", protect.port());
    let state = dir.join("state.json");
    let cert = common::fixture("test-camera.pem");
    let bus_sock = dir.join("no-bus.sock");
    let args = <Args as clap::Parser>::try_parse_from([
        "ringer",
        "--mac",
        MAC,
        "--cert",
        cert.to_str().unwrap(),
        "--state",
        state.to_str().unwrap(),
        "--preset",
        "g4doorbell",
        "--name",
        "ringer",
        "--reolink-bus",
        bus_sock.to_str().unwrap(),
    ])
    .unwrap();
    let mut bridge =
        ringer::Bridge::resolve(args, ringer::config::FileSettings::default(), None).unwrap();
    bridge.adopt_port = free_tcp_port().await;
    bridge.discovery_port = free_udp_port().await;
    let (adopt_port, discovery_port) = (bridge.adopt_port, bridge.discovery_port);
    let media = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let media_port = media.local_addr().unwrap().port();

    let protect_side = async {
        let tlv = step("a discovery reply", async {
            loop {
                if let Some(t) = scan(discovery_port, Duration::from_millis(200)).await {
                    return t;
                }
            }
        })
        .await;
        assert_eq!(tlv[&1], [0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x7e], "HWADDR");
        let reply = adopt(adopt_port, &console).await;
        assert_eq!(reply["mac"], MAC);
        let mut c = step("the camera's connection", protect.accept()).await;
        let _ = c.recv("ubnt_avclient_hello").await;
        let _ = c.request("ubnt_avclient_paramAgreement", json!({})).await;

        let dest = format!("tcp://127.0.0.1:{media_port}");
        let reply = c
            .request(
                "ChangeVideoSettings",
                json!({
                    "video": {
                        "video1": {
                            "fps": 10,
                            "avSerializer": {
                                "destinations": [dest],
                                "parameters": {"streamName": "stream-buffer-test"},
                                "type": "extendedFlv"
                            }
                        }
                    }
                }),
            )
            .await;
        assert!(reply["video"]["video1"]["enabled"]
            .as_bool()
            .unwrap_or(false));

        let (mut media_sock, _) = step("the media connection", media.accept())
            .await
            .expect("media accept");
        let mut got = Vec::new();
        let mut buf = [0u8; 4096];
        let deadline = tokio::time::Instant::now() + Duration::from_secs(10);
        while got.len() < 80_000 && tokio::time::Instant::now() < deadline {
            match tokio::time::timeout_at(deadline, media_sock.read(&mut buf)).await {
                Ok(Ok(n)) if n > 0 => got.extend_from_slice(&buf[..n]),
                _ => break,
            }
        }
        assert!(
            got.starts_with(b"FLV"),
            "not extended FLV: {:?}",
            &got[..got.len().min(16)]
        );
        let bodies = flv_bodies(&got, 0x09);
        assert!(
            !bodies.is_empty(),
            "no video tags in {} bytes of FLV",
            got.len()
        );
        assert!(
            bodies
                .iter()
                .any(|b| b.len() >= 2 && b[0] >> 4 == 1 && b[1] == 1),
            "no H.264 keyframe tag ({} video tags)",
            bodies.len()
        );
        let matched = nals
            .iter()
            .filter(|n| matches!(n[0] & 0x1f, 1 | 5))
            .any(|n| bodies.iter().any(|b| b.windows(n.len()).any(|w| w == n)));
        assert!(
            matched,
            "FLV video tags did not contain a written NAL ({} tags, {} bytes)",
            bodies.len(),
            got.len()
        );
        let audio = flv_bodies(&got, 0x08);
        assert!(
            audio
                .iter()
                .any(|b| b.starts_with(&[0xaf, 0x00, 0x14, 0x08])),
            "no AAC sequence header (ASC 16 kHz mono LC) in {} audio tags",
            audio.len()
        );
        assert!(
            audio.iter().any(|b| {
                b.starts_with(&[0xaf, 0x01])
                    && b.windows(audio_marker.len()).any(|w| w == audio_marker)
            }),
            "no raw AAC audio tag with the written stream-buffer payload ({} tags)",
            audio.len()
        );
    };

    tokio::select! {
        r = ringer::start(bridge) => panic!("bridge stopped: {r:?}"),
        _ = protect_side => {}
    }
}
