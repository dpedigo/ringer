//! H.265 from the Reolink stream buffer through `media::streambuf` to a fake
//! media server: UniFi codec-id-8 config tag and key/inter frames.

mod common;

use common::{flv_tags, FeedGuard};
use ringer::camera::VideoCodec;
use ringer::media::sink::Target;
use ringer::media::streambuf as media_streambuf;
use ringer::media::xflv::StreamInfo;
use ringer::reolink::streambuf::Writer;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tokio::io::AsyncReadExt;

#[tokio::test]
async fn stream_buffer_h265_reaches_media_server() {
    // SysV shm keys are global: use a channel away from the camera's 0 and
    // from the other integration tests.
    let channel = 0x2000 + (std::process::id() % 0x1000);
    let mut writer = Writer::create(channel, 0, 64 * 1024, 8).expect("create writer");
    let vps = [0x40u8, 0x01, 0x0c, 0x01, 0xff, 0xff, 0x01, 0x60, 0x00];
    let mut sps = vec![0x42u8, 0x01, 0x01, 0x01, 0x60];
    sps.extend_from_slice(&[0u8; 16]);
    let pps = [0x44u8, 0x01, 0xc1, 0x72, 0xb4, 0x62, 0x40];
    let idr = [0x26u8, 0x01, 0xaf, 0x08, 0x80];
    let trail = [0x02u8, 0x01, 0x9a];

    let stop = Arc::new(AtomicBool::new(false));
    let stop_w = stop.clone();
    let join = std::thread::spawn(move || {
        let mut pts = 0u64;
        while !stop_w.load(Ordering::Relaxed) {
            for nal in [&vps[..], &sps[..], &pps[..]] {
                let _ = writer.write_nal(nal, pts, VideoCodec::H265);
            }
            let _ = writer.write_nal(&idr, pts, VideoCodec::H265);
            pts += 100_000;
            let _ = writer.write_nal(&trail, pts, VideoCodec::H265);
            pts += 100_000;
            std::thread::sleep(Duration::from_millis(5));
        }
    });
    let _feed = FeedGuard {
        stop,
        join: Some(join),
    };

    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let seen_codec = Arc::new(Mutex::new(None::<VideoCodec>));
    let seen = seen_codec.clone();
    let target = Target {
        host: "127.0.0.1".into(),
        port,
        key: "video1".into(),
        info: StreamInfo {
            name: "h265-test".into(),
            stream_id: 0,
            width: 1920,
            height: 1080,
            fps: 15,
            video_bps: 2_000_000,
            audio_bps: 64_000,
        },
        on_codec: Some(Arc::new(move |c| {
            *seen.lock().unwrap() = Some(c);
        })),
        on_objects: None,
        connected: Default::default(),
    };
    let task = tokio::spawn(async move { media_streambuf::stream_once(channel, 0, &target).await });

    let (mut sock, _) = tokio::time::timeout(Duration::from_secs(10), listener.accept())
        .await
        .expect("media server accept")
        .unwrap();
    let mut got = Vec::new();
    let mut buf = [0u8; 4096];
    let deadline = tokio::time::Instant::now() + Duration::from_secs(10);
    let mut ok = false;
    while tokio::time::Instant::now() < deadline {
        let n = match tokio::time::timeout_at(deadline, sock.read(&mut buf)).await {
            Ok(Ok(n)) if n > 0 => n,
            _ => break,
        };
        got.extend_from_slice(&buf[..n]);
        let ts = flv_tags(&got);
        let cfg = ts
            .iter()
            .find(|(k, b)| *k == 0x09 && b.len() >= 2 && b[0] == 0x68 && b[1] == 1);
        let key = ts
            .iter()
            .find(|(k, b)| *k == 0x09 && b.len() >= 5 && b[0] == 0x18 && b[1] == 1);
        let inter = ts
            .iter()
            .find(|(k, b)| *k == 0x09 && b.len() >= 5 && b[0] == 0x28 && b[1] == 1);
        if let (Some((_, cfg)), Some((_, key)), Some((_, inter))) = (cfg, key, inter) {
            assert_eq!(&cfg[..2], &[0x68, 0x01]);
            // Config: u16-prefixed VPS(32), SPS(33), PPS(34).
            let mut pos = 2;
            let mut kinds = Vec::new();
            while pos + 2 <= cfg.len() {
                let len = u16::from_be_bytes([cfg[pos], cfg[pos + 1]]) as usize;
                pos += 2;
                let nal = &cfg[pos..pos + len];
                kinds.push(ringer::media::hevc::nal_type(nal).unwrap());
                pos += len;
            }
            assert_eq!(kinds, vec![32, 33, 34]);
            // Frames: 4-byte length-prefixed NALs, IDR (19) and Trail (1).
            let key_units = ringer::media::hevc::split_length_prefixed(&key[5..], 4);
            assert!(key_units
                .iter()
                .any(|u| { ringer::media::hevc::nal_type(u) == Some(19) }));
            assert!(!key_units
                .iter()
                .any(|u| { ringer::media::hevc::is_parameter_set(u) }));
            let inter_units = ringer::media::hevc::split_length_prefixed(&inter[5..], 4);
            assert!(inter_units
                .iter()
                .any(|u| { ringer::media::hevc::nal_type(u) == Some(1) }));
            ok = true;
            break;
        }
    }
    drop(sock);
    task.abort();
    assert!(
        ok,
        "no H.265 config/key/inter tags in {} bytes of FLV",
        got.len()
    );
    assert_eq!(*seen_codec.lock().unwrap(), Some(VideoCodec::H265));
}
