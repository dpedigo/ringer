//! The bridge gets back to Protect, and its video with it: after Protect went
//! away, and after Protect stopped reading and answering with its connections
//! still open.
//!
//! `Device` streams from a stream buffer to a fake Protect. The bridge's waits
//! (5 s before it reconnects, 20 s of silence until it takes Protect for dead)
//! pass by moving tokio's clock, while the sockets stay real.
//! The bridge is one per process and stream buffers are global, so this file
//! is one test.

mod common;

use common::sandbox::wait_for;
use common::{
    adopt, adts_frame, capture_log, discover, spawn_media_drain, step, Conn, FakeProtect,
    FeedGuard, MediaCounts, MAC, STEP,
};
use ringer::camera::VideoCodec::H264;
use ringer::reolink::streambuf::{access_unit, Writer};
use serde_json::json;
use std::sync::atomic::Ordering::Relaxed;
use std::time::Duration;
use tokio::net::TcpListener;

/// Keyframes and 16 kHz AAC in the main stream, as `device` writes them.
fn feed() -> FeedGuard {
    let sps = [0x67, 0x42, 0xc0, 0x1e, 0x11, 0x22, 0x33];
    let key = access_unit(&[&sps, &[0x68, 0xce, 0x3c, 0x80], &[0x65; 1000]]);
    let audio = adts_frame(&[]);
    let mut writer = Writer::create(0, 0, 64 * 1024, 8).unwrap();
    FeedGuard::spawn(move |stop| {
        let mut pts = 0;
        while !stop.load(Relaxed) {
            writer.write_video(&key, true, pts, H264).unwrap();
            writer.write_audio(&audio, 4, 0).unwrap();
            pts += 66_666;
            std::thread::sleep(Duration::from_millis(20));
        }
    })
}

/// Let `d` pass at once for the bridge's timers.
async fn pass(d: Duration) {
    tokio::time::pause();
    tokio::time::advance(d).await;
    tokio::time::resume();
}

/// Ask for video1 at `port` and wait for a new connection there with
/// keyframes and audio.
async fn start_video(c: &mut Conn, what: &str, port: u16, counts: &MediaCounts) {
    let now = || [&counts.connections, &counts.keyframes, &counts.audio].map(|n| n.load(Relaxed));
    let before = now();
    c.start_video(&format!("tcp://127.0.0.1:{port}"), "reconnect", 15)
        .await;
    wait_for(what, STEP, || {
        let n = now();
        // More than one: the old connection's last can still arrive.
        n[0] > before[0] && n[1] > before[1] + 1 && n[2] > before[2] + 1
    })
    .await;
}

/// The camera's next connection, as the adopted camera it is.
async fn rejoined(protect: &FakeProtect) -> Conn {
    let mut c = step("the reconnect", protect.accept()).await;
    assert_eq!(c.uri, "/camera/1.0/ws", "adopted: without the token");
    assert_eq!(c.headers["adopted"], "true");
    assert_eq!(c.headers["camera-mac"], MAC);
    let hello = c.recv("ubnt_avclient_hello").await;
    assert_eq!(hello["payload"]["mac"], MAC);
    c.request("ubnt_avclient_paramAgreement", json!({})).await;
    c
}

#[tokio::test]
async fn reconnects_and_streams_again() {
    let (log, _guard) = capture_log(tracing::Level::INFO);
    let logged = |from: usize, what: &str| {
        String::from_utf8_lossy(&log.lock().unwrap()[from..]).contains(what)
    };
    let mark = || log.lock().unwrap().len();

    let dir = common::test_dir("reconnect");
    let _feed = feed();
    let protect = FakeProtect::bind().await;
    let (port, console) = (protect.port(), protect.console());
    let bus = dir.join("no-bus.sock");
    let bus = bus.to_str().unwrap();
    let extra = ["--name", "ringer", "--reolink-bus", bus];
    let bridge = common::bridge(&dir, "g4doorbell", &extra).await;
    let (adopt_port, discovery_port) = (bridge.dev.adopt_port, bridge.dev.discovery_port);

    let protect_side = async {
        discover(discovery_port).await;
        adopt(adopt_port, &console).await;
        let mut c = step("the camera's connection", protect.accept()).await;
        c.recv("ubnt_avclient_hello").await;
        c.request("ubnt_avclient_paramAgreement", json!({})).await;
        let media = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let media_port = media.local_addr().unwrap().port();
        let counts = spawn_media_drain(media);
        start_video(&mut c, "the first video", media_port, &counts).await;

        // Protect goes away: the first try to reconnect fails.
        let from = mark();
        c.close().await;
        drop(c);
        drop(protect);
        wait_for("the session's end", STEP, || {
            logged(from, "reconnecting in 5s")
        })
        .await;
        let from = mark();
        pass(Duration::from_secs(5)).await;
        wait_for("a failed reconnect", STEP, || {
            logged(from, "session error: tcp connect")
        })
        .await;

        // And comes back.
        let from = mark();
        let protect = FakeProtect::bind_on(port).await;
        pass(Duration::from_secs(5)).await;
        let mut c = rejoined(&protect).await;
        assert!(logged(from, "connected (secure_transfer)"));
        start_video(&mut c, "video after the reconnect", media_port, &counts).await;

        // Protect lost track of the stream and asks again, though it's running.
        start_video(&mut c, "video asked for again", media_port, &counts).await;

        // Protect stops reading, its media server too, with every connection
        // open.
        let stalled = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let dest = format!("tcp://{}", stalled.local_addr().unwrap());
        c.start_video(&dest, "stalled", 15).await;
        let _unread = step("the stalled media connection", stalled.accept())
            .await
            .unwrap();
        let from = mark();
        c.stall();
        // Silence for less than 20 s is no reason to leave.
        pass(Duration::from_secs(14)).await;
        tokio::time::sleep(Duration::from_millis(200)).await;
        assert!(!logged(from, "reconnecting"), "left too early");
        pass(Duration::from_secs(7)).await;
        wait_for("the silence noticed", STEP, || {
            logged(from, "controller silent; reconnecting")
        })
        .await;
        wait_for("the session's end", STEP, || {
            logged(from, "reconnecting in 5s")
        })
        .await;
        pass(Duration::from_secs(5)).await;
        let mut c = rejoined(&protect).await;
        start_video(&mut c, "video after the silence", media_port, &counts).await;
    };

    tokio::select! {
        r = ringer::start(bridge) => panic!("the bridge stopped: {r:?}"),
        _ = protect_side => {}
    }
}
