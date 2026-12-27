//! Protect stops reading while the camera keeps producing video: the bridge's
//! memory must stay bounded, and the session and media streams must notice the
//! dead peer and reconnect.
//!
//! A real bridge child process streams from a stream buffer (the on-camera
//! path, where the reader is a dedicated thread) to a fake media server that
//! accepts the TCP connection and never reads. Its RSS is sampled while the
//! test writer feeds frames much faster than Protect consumes them; then the
//! Protect WebSocket also stops being read and the bridge must reconnect to
//! the same fake Protect.

mod common;

use common::{FakeProtect, FeedGuard};
use ringer::camera::VideoCodec;
use ringer::reolink::streambuf;
use serde_json::json;
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use tokio::io::AsyncReadExt;

struct ChildGuard(Option<Child>);

impl Drop for ChildGuard {
    fn drop(&mut self) {
        if let Some(mut c) = self.0.take() {
            let _ = c.kill();
            let _ = c.wait();
        }
    }
}

fn rss_kb(pid: u32) -> u64 {
    let status = std::fs::read_to_string(format!("/proc/{pid}/status")).unwrap_or_default();
    status
        .lines()
        .find_map(|l| l.strip_prefix("VmRSS:"))
        .and_then(|v| v.split_whitespace().next())
        .and_then(|v| v.parse().ok())
        .unwrap_or(0)
}

fn frame_nals() -> (Vec<u8>, Vec<u8>, Vec<u8>, Vec<u8>) {
    let sps = vec![0x67, 0x42, 0xc0, 0x1e, 0x11, 0x22, 0x33];
    let pps = vec![0x68, 0xce, 0x3c, 0x80];
    let mut idr = vec![0x65];
    idr.resize(6000, 0x11);
    let mut p = vec![0x41];
    p.resize(6000, 0x22);
    (sps, pps, idr, p)
}

fn write_keyframe(w: &mut streambuf::Writer, sps: &[u8], pps: &[u8], idr: &[u8], pts: &mut u64) {
    let _ = w.write_nal(sps, *pts, VideoCodec::H264);
    let _ = w.write_nal(pps, *pts, VideoCodec::H264);
    let _ = w.write_nal(idr, *pts, VideoCodec::H264);
    *pts += 66_666;
}

#[tokio::test]
async fn stalled_protect_keeps_memory_bounded_and_reconnects() {
    let _ = ringer::protect::tls::ring_provider().install_default();
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("stalled-peer");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let state = dir.join("state.json");
    let cert = common::fixture("test-camera.pem");
    let dummy_bus = dir.join("no-bus.sock");

    // A stream buffer on the real camera's channel/stream (video1), fed by a
    // thread that writes slow keyframes until `fast`, then frames much faster
    // than Protect could consume them.
    let (sps, pps, idr, p) = frame_nals();
    let writer = Arc::new(Mutex::new(
        streambuf::Writer::create(0, 0, 64 * 1024, 8).expect("create stream buffer"),
    ));
    let stop = Arc::new(AtomicBool::new(false));
    let fast = Arc::new(AtomicBool::new(false));
    let (stop_w, fast_w) = (stop.clone(), fast.clone());
    let writer_w = writer.clone();
    let (sps_w, pps_w, idr_w, p_w) = (sps.clone(), pps.clone(), idr.clone(), p.clone());
    let join = std::thread::spawn(move || {
        let mut pts = 0u64;
        let mut n = 0u64;
        while !stop_w.load(Ordering::Relaxed) {
            let mut w = writer_w.lock().unwrap();
            if fast_w.load(Ordering::Relaxed) {
                if n.is_multiple_of(30) {
                    write_keyframe(&mut w, &sps_w, &pps_w, &idr_w, &mut pts);
                } else {
                    let _ = w.write_nal(&p_w, pts, VideoCodec::H264);
                    pts += 66_666;
                }
                n += 1;
                drop(w);
                std::thread::sleep(Duration::from_micros(500));
            } else {
                write_keyframe(&mut w, &sps_w, &pps_w, &idr_w, &mut pts);
                drop(w);
                std::thread::sleep(Duration::from_millis(100));
            }
        }
    });
    let feed = FeedGuard {
        stop,
        join: Some(join),
    };

    let protect = FakeProtect::bind().await;
    let console = format!("127.0.0.1:{}", protect.port());
    // Already adopted: connect straight to --host with no token or listener.
    std::fs::write(
        &state,
        json!({"adopted": true, "authToken": "tok", "host": console}).to_string(),
    )
    .unwrap();

    let log_path = dir.join("bridge.log");
    let log = std::fs::File::create(&log_path).unwrap();
    let log2 = log.try_clone().unwrap();
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_ringer"));
    cmd.args([
        "--mac",
        common::MAC,
        "--cert",
        cert.to_str().unwrap(),
        "--state",
        state.to_str().unwrap(),
        "--host",
        &console,
        "--preset",
        "g4doorbell",
        "--name",
        "ringer",
        "--reolink-bus",
        dummy_bus.to_str().unwrap(),
    ])
    .env("RUST_LOG", "ringer=info")
    .stdout(Stdio::from(log))
    .stderr(Stdio::from(log2));
    let child = cmd.spawn().expect("spawn ringer");
    let pid = child.id();
    let _child = ChildGuard(Some(child));

    // Fake Protect connects and asks for video1 to a media server that accepts
    // and never reads.
    let mut c = tokio::time::timeout(Duration::from_secs(15), protect.accept())
        .await
        .expect("bridge did not connect to Protect");
    let _hello = c.recv("ubnt_avclient_hello").await;
    let _ = c.request("ubnt_avclient_paramAgreement", json!({})).await;

    let media = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let media_port = media.local_addr().unwrap().port();
    let dest = format!("tcp://127.0.0.1:{media_port}");
    let _ = c
        .request(
            "ChangeVideoSettings",
            json!({
                "video": {
                    "video1": {
                        "fps": 15,
                        "avSerializer": {
                            "destinations": [dest],
                            "parameters": {"streamName": "stalled"},
                            "type": "extendedFlv"
                        }
                    }
                }
            }),
        )
        .await;
    let (mut stalled_media, _) = tokio::time::timeout(Duration::from_secs(15), media.accept())
        .await
        .expect("bridge did not connect the media stream")
        .unwrap();
    // Keep the socket open but never read from it: its receive window closes
    // and the bridge's media writes stall.
    let mut one = [0u8; 1];
    let _ = &mut one;
    let _ = &mut stalled_media;

    // Let the first frame go through, then measure a quiet baseline.
    tokio::time::sleep(Duration::from_millis(500)).await;
    let before = rss_kb(pid);
    assert!(before > 0, "no RSS for pid {pid}");

    // Feed frames much faster than Protect could consume them: an unbounded
    // channel from the stream-buffer reader would copy every frame while the
    // sink is blocked.
    fast.store(true, Ordering::Relaxed);

    let mut peak = before;
    let started = Instant::now();
    while started.elapsed() < Duration::from_secs(6) {
        tokio::time::sleep(Duration::from_millis(200)).await;
        peak = peak.max(rss_kb(pid));
    }
    let after = rss_kb(pid);
    fast.store(false, Ordering::Relaxed);
    let _feed = feed;
    let grown = after.saturating_sub(before);

    // The Protect WebSocket also stops being read and stops answering
    // pings: the bridge must notice and reconnect.
    c.stall();
    let _stalled_ws = c;
    let reconnect = tokio::time::timeout(Duration::from_secs(40), protect.accept()).await;
    let mut report = format!(
        "bridge RSS before={before} KB, after 6 s stalled={after} KB, peak={peak} KB, grew={grown} KB; \
         reconnect after stall: {}",
        match &reconnect {
            Ok(_) => "connected".to_string(),
            Err(_) => "timed out (40 s)".to_string(),
        }
    );
    let c2 = match reconnect {
        Ok(mut c2) => {
            let hello = c2.recv("ubnt_avclient_hello").await;
            report.push_str(&format!("; hello mac={}", hello["payload"]["mac"]));
            Some(c2)
        }
        Err(_) => None,
    };
    println!("{report}");
    if grown > 4096 || c2.is_none() {
        let log = std::fs::read_to_string(&log_path).unwrap_or_default();
        panic!("{report}\nbridge log tail:\n{}", common::tail(&log, 25));
    }

    // Media follows the new session: ask for video1 again and drain it.
    let mut c2 = c2.unwrap();
    let media2 = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let media2_port = media2.local_addr().unwrap().port();
    let _ = c2
        .request(
            "ChangeVideoSettings",
            json!({
                "video": {
                    "video1": {
                        "fps": 15,
                        "avSerializer": {
                            "destinations": [format!("tcp://127.0.0.1:{media2_port}")],
                            "parameters": {"streamName": "after-reconnect"},
                            "type": "extendedFlv"
                        }
                    }
                }
            }),
        )
        .await;
    let (mut sock, _) = tokio::time::timeout(Duration::from_secs(10), media2.accept())
        .await
        .expect("no media connection after reconnect")
        .unwrap();
    let mut buf = [0u8; 4096];
    let n = tokio::time::timeout(Duration::from_secs(10), sock.read(&mut buf))
        .await
        .expect("no media data after reconnect")
        .unwrap_or(0);
    assert!(
        n > 0 && buf[..n.min(3)].starts_with(b"FLV"),
        "not FLV: {n} bytes"
    );
}
