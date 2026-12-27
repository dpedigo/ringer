//! SD-card download against the fake Protect: the on-camera backend, with a fake
//! router for its storage module and settings, finds the card's files, which
//! are selected by time range and uploaded to Protect's `camera-multiple`
//! endpoint in the multipart shape `service.js` parses, while the session
//! answers `ListSDRequest` and `ChangeNvrSettings` and advertises the edge
//! recording flags only with a card attached.

use ringer::camera::{Camera, Recording};
use ringer::protect::tls;
use ringer::reolink::bus::fake_router;
use ringer::reolink::sd::{MSG_STG_INFO_GET, MSG_STG_MOUNT_INFO_NOTIFY, STG};
use ringer::reolink::timezone::{TimeZone, MSG_APP_TZ_DST_DEF};
use ringer::reolink::{le, store, Device};
use serde_json::json;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use tokio::io::AsyncWriteExt;
use tokio::net::TcpListener;
use tokio::sync::mpsc;

mod common;

/// The `MSG_APP_TZ_DST_DEF` reply of a camera in UTC-3:45 without DST: the computer the test runs
/// on is hardly in that zone.
fn tz_reply() -> Vec<u8> {
    le::words(&[13500, 0, 1, 3, 2, 0, 2, 0, 0, 10, 5, 0, 2, 0, 0], 60)
}

fn test_tz() -> TimeZone {
    TimeZone::from_bus_payload(&tz_reply()).unwrap()
}

fn local_ms(y: i32, mo: u32, d: u32, h: u32, m: u32, s: u32) -> u64 {
    test_tz().local_to_utc_ms(y, mo, d, h, m, s, false).unwrap()
}

#[tokio::test]
async fn sd_card_storage_and_download() {
    let dir = common::test_dir("sd-e2e");
    let card = dir.join("card");
    let day = card.join("Mp4Record/2026-12-15");
    std::fs::create_dir_all(&day).unwrap();
    let uid_day = card.join("U05ABC12-Doorbell/Mp4Record/2026-12-15");
    std::fs::create_dir_all(&uid_day).unwrap();

    let first = b"FIRST-MP4-DATA";
    let second = b"SECOND-MP4-DATA";
    let later = b"LATER-MP4-DATA";
    let sub = b"SUB-STREAM-DATA";
    let first_name = "RecM00_20261215_120000_120030_0_0_0_0_0.mp4";
    let second_name = "RecM00_20261215_120100_120130_0_0_0_0_0.mp4";
    let later_name = "RecM00_20261215_130000_130030_0_0_0_0_0.mp4";
    let sub_name = "RecS00_20261215_120000_120030_0_0_0_0_0.mp4";
    std::fs::write(day.join(first_name), first).unwrap();
    std::fs::write(uid_day.join(second_name), second).unwrap();
    std::fs::write(day.join(later_name), later).unwrap();
    std::fs::write(day.join(sub_name), sub).unwrap();

    // A TLS upload server standing in for Protect's internal camera HTTPS
    // endpoint (self-signed cert, any client cert, like the fake Protect WS).
    let acceptor = common::tls_acceptor();
    let upload_listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let upload_port = upload_listener.local_addr().unwrap().port();
    let (uploaded, mut uploads) = mpsc::unbounded_channel();
    tokio::spawn(async move {
        loop {
            let (tcp, _) = upload_listener.accept().await.unwrap();
            let mut stream = acceptor.accept(tcp).await.unwrap();
            let req = common::read_http_request(&mut stream).await;
            uploaded.send(req).unwrap();
            let body = b"{\"success\":true}";
            let resp = format!(
                "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                body.len()
            );
            stream.write_all(resp.as_bytes()).await.unwrap();
            stream.write_all(body).await.unwrap();
            stream.flush().await.unwrap();
        }
    });

    // The camera's bus: a mounted card, the timezone and the recording task.
    let sock = dir.join("ROUT");
    let (rec_task_set, mut rec_tasks) = mpsc::unbounded_channel();
    let broadcasts = fake_router::spawn(&sock, move |to, msg, data| {
        let reply = match (to, msg) {
            (STG, MSG_STG_INFO_GET) => (0, stg_reply(true)),
            (store::AUTO, MSG_APP_TZ_DST_DEF) => (0, tz_reply()),
            (store::AUTO, m) if m == store::REC_TASK.set => {
                rec_task_set.send(data.to_vec()).unwrap();
                (0, data.to_vec())
            }
            _ => (-1, Vec::new()),
        };
        std::future::ready(Some(reply))
    });
    let rec_task = vec![0; store::REC_TASK.len];
    broadcasts
        .send(fake_router::broadcast(
            store::AUTO,
            store::REC_TASK.notify,
            rec_task,
        ))
        .unwrap();
    let mut cam = Device::new(sock.to_string_lossy().into_owned());
    cam.set_card_dir(&card);
    let mut mounted = cam.sd_card_watch().unwrap();

    let protect = common::FakeProtect::bind().await;
    let console = protect.console();
    // Named, so it doesn't wait for the camera's name.
    let extra = [
        "--host",
        &console,
        "--token",
        common::TOKEN,
        "--name",
        "ringer",
    ];
    let bridge = common::bridge(&dir, "g4doorbell", &extra).await;

    let protect_side = async {
        // The hello has the card if it's found before the connection is up.
        common::step("the card", mounted.wait_for(Option::is_some))
            .await
            .unwrap();
        let mut c = common::step("the camera's connection", protect.accept()).await;
        let hello = c.recv("ubnt_avclient_hello").await["payload"].clone();
        assert_eq!(hello["features"]["edgeRecording"], true);
        assert_eq!(hello["features"]["hasEdgeRecording"], true);
        assert_eq!(hello["features"]["hotplug"]["sdCardAttached"], true);
        assert_eq!(hello["features"]["hotplug"]["sd"]["attached"], true);
        assert_eq!(hello["features"]["sdmmc"], true);
        assert_eq!(hello["features"]["storage"]["sdSlotCount"], 1);

        let p = c.request("ubnt_avclient_paramAgreement", json!({})).await;
        assert_eq!(p["features"]["edgeRecording"], true);
        assert_eq!(p["features"]["hasEdgeRecording"], true);
        assert_eq!(p["features"]["hotplug"]["sdCardAttached"], true);
        assert_eq!(p["features"]["hotplug"]["sd"]["attached"], true);

        let sd = c.request("ListSDRequest", json!({})).await;
        let slots = sd.as_array().expect("ListSDRequest replies with an array");
        assert_eq!(slots.len(), 1);
        assert_eq!(slots[0]["type"], "SD");
        assert_eq!(slots[0]["slotIdx"], 0);
        assert_eq!(slots[0]["mounts"][0]["recordPartition"], true);
        assert_eq!(slots[0]["mounts"][0]["usedSize"], 512 * 1024 * 1024);
        assert_eq!(
            slots[0]["mounts"][0]["mountPoint"],
            card.to_string_lossy().as_ref()
        );

        let nvr = c.request("ChangeNvrSettings", json!({})).await;
        assert_eq!(nvr["recordStreamNumber"], 0);
        assert_eq!(nvr["recordMode"], "fullTime");
        assert_eq!(nvr["operationMode"], "localRecording");
        assert_eq!(nvr["common"]["operationMode"], "localRecording");
        assert_eq!(nvr["deviceID"], "_UNINITIALIZED_");

        let begin = local_ms(2026, 12, 15, 11, 59, 0);
        let end = local_ms(2026, 12, 15, 12, 5, 0);
        let url = format!("https://127.0.0.1:{upload_port}/internal/camera-multiple/tok123");
        let request = json!({
            "baseUploadUrl": url,
            "timeoutMs": 30_000,
            "beginTimestampMs": begin,
            "endTimestampMs": end,
        });
        let reply = c.request("GetEdgeRecordingFiles", request.clone()).await;
        assert_eq!(reply["count"], 2, "{reply}");

        let mut next_upload = async || common::step("a card upload", uploads.recv()).await.unwrap();
        let uploads = [next_upload().await, next_upload().await];
        assert!(uploads[0]
            .path
            .starts_with("/internal/camera-multiple/tok123?"));
        assert!(
            uploads[0].path.contains(&format!("filename={first_name}")),
            "{}",
            uploads[0].path
        );
        assert!(uploads[0].path.contains("next=true"), "{}", uploads[0].path);
        assert!(
            uploads[0]
                .headers
                .to_lowercase()
                .contains("multipart/form-data"),
            "{}",
            uploads[0].headers
        );
        let body0 = String::from_utf8_lossy(&uploads[0].body);
        assert!(body0.contains("name=\"file\""), "{}", uploads[0].headers);
        assert!(uploads[0].body.windows(first.len()).any(|w| w == first));

        assert!(
            uploads[1].path.contains(&format!("filename={second_name}")),
            "{}",
            uploads[1].path
        );
        assert!(
            uploads[1].path.contains("next=false"),
            "{}",
            uploads[1].path
        );
        assert!(uploads[1].body.windows(second.len()).any(|w| w == second));

        let nvr2 = c
            .request(
                "ChangeNvrSettings",
                json!({"recordStreamNumber": 1, "recordMode": "smartDetect", "deviceID": "cam1"}),
            )
            .await;
        assert_eq!(nvr2["recordStreamNumber"], 1);
        assert_eq!(nvr2["recordMode"], "smartDetect");
        assert_eq!(nvr2["deviceID"], "cam1");

        // In the background, the stream first, then the mode: every hour records
        // on events, not all the time.
        let task = common::step("the recording task", rec_tasks.recv())
            .await
            .unwrap();
        assert_eq!(le::u32_at(&task, 4), 1, "enabled");
        for hour in task[12..].chunks(4).take(7 * 24) {
            assert_eq!(le::u32_at(hour, 0), 0x00cc_0001);
        }
        // The low quality stream's files now.
        let reply = c.request("GetEdgeRecordingFiles", request).await;
        assert_eq!(reply["count"], 1, "{reply}");
        let upload = next_upload().await;
        assert!(upload.path.contains(&format!("filename={sub_name}")));
        assert!(upload.path.contains("next=false"), "{}", upload.path);
        assert!(upload.body.windows(sub.len()).any(|w| w == sub));

        // No matching recordings in the afternoon range: count 0, no upload.
        let begin2 = local_ms(2026, 12, 15, 14, 0, 0);
        let end2 = local_ms(2026, 12, 15, 15, 0, 0);
        let none = c
            .request(
                "GetEdgeRecordingFiles",
                json!({
                    "baseUploadUrl": format!("https://127.0.0.1:{upload_port}/internal/camera-multiple/other"),
                    "timeoutMs": 30_000,
                    "beginTimestampMs": begin2,
                    "endTimestampMs": end2,
                }),
            )
            .await;
        assert_eq!(none["count"], 0, "{none}");
    };

    tokio::select! {
        r = ringer::run(bridge, cam) => panic!("the bridge stopped: {r:?}"),
        _ = protect_side => {}
    }
}

/// Files deleted between the listing and the upload are skipped, and the last
/// one that is left still ends the upload.
#[tokio::test]
async fn upload_skips_deleted_recordings() {
    let _ = tls::ring_provider().install_default();
    let dir = common::test_dir("sd-deleted");
    let files: Vec<Recording> = ["gone1", "first", "gone2", "second", "gone3"]
        .map(|name| Recording {
            name: name.into(),
            path: dir.join(name),
            begin_ms: 0,
            end_ms: 1,
        })
        .into();
    for kept in ["first", "second"] {
        std::fs::write(dir.join(kept), kept).unwrap();
    }
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let base = format!("http://{}/up", listener.local_addr().unwrap());
    let server = tokio::spawn(async move {
        let mut paths = Vec::new();
        for _ in 0..2 {
            let (mut s, _) = listener.accept().await.unwrap();
            paths.push(common::read_http_request(&mut s).await.path);
            s.write_all(b"HTTP/1.1 200 OK\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")
                .await
                .unwrap();
        }
        paths
    });
    let timeout = std::time::Duration::from_secs(10);
    ringer::protect::sd::upload_recordings(&reqwest::Client::new(), &base, &files, timeout)
        .await
        .unwrap();
    let paths = common::step("the two uploads", server).await.unwrap();
    assert_eq!(
        paths,
        [
            "/up?filename=first&next=true",
            "/up?filename=second&next=false"
        ]
    );

    // Any other failure to read the card is an error.
    let mut unreadable = files[1].clone();
    unreadable.path = unreadable.path.join("not-a-directory");
    let r = ringer::protect::sd::upload_recordings(
        &reqwest::Client::new(),
        &base,
        &[unreadable],
        timeout,
    )
    .await;
    assert!(r.is_err(), "{r:?}");
}

/// A 2696-byte `MSG_STG_INFO_GET` reply: a mounted card, or none.
fn stg_reply(mounted: bool) -> Vec<u8> {
    let mut d = vec![0u8; 0xa88];
    if mounted {
        let size = 1024 * 1024 * 1024u64;
        d[0x20..0x28].copy_from_slice(&size.to_le_bytes());
        // Free.
        d[0x28..0x30].copy_from_slice(&(size / 2).to_le_bytes());
        // Count, formatted, mounted.
        for at in [0, 0x30, 0x34] {
            le::put(&mut d, at, 1).unwrap();
        }
    }
    d
}

#[tokio::test]
async fn sd_mount_notify_queries_once_and_updates_flags() {
    let dir = common::test_dir("sd-notify");
    let sock = dir.join("ROUT");
    let queries = Arc::new(AtomicU64::new(0));
    let mounted = Arc::new(AtomicBool::new(false));
    let (asked, card) = (queries.clone(), mounted.clone());
    let broadcasts = fake_router::spawn(&sock, move |to, msg, _| {
        let reply = if (to, msg) == (STG, MSG_STG_INFO_GET) {
            asked.fetch_add(1, Ordering::SeqCst);
            (0, stg_reply(card.load(Ordering::SeqCst)))
        } else {
            (-1, Vec::new())
        };
        std::future::ready(Some(reply))
    });

    let protect = common::FakeProtect::bind().await;
    let console = protect.console();
    let mut extra = vec!["--host", &console, "--token", common::TOKEN];
    extra.extend(["--reolink-bus", sock.to_str().unwrap()]);
    let bridge = common::bridge(&dir, "g5pro", &extra).await;
    let task = tokio::spawn(async move { ringer::start(bridge).await });

    let protect_side = async {
        let mut c = common::step("the camera's connection", protect.accept()).await;
        let hello = c.recv("ubnt_avclient_hello").await;
        assert_eq!(hello["payload"]["features"]["edgeRecording"], false);
        common::step("the initial card query", async {
            while queries.load(Ordering::SeqCst) < 1 {
                tokio::time::sleep(std::time::Duration::from_millis(10)).await;
            }
        })
        .await;
        assert_eq!(queries.load(Ordering::SeqCst), 1);

        // The card is mounted: the firmware broadcasts 21106, the bridge
        // queries 21101 once and tells Protect its feature flags changed.
        mounted.store(true, Ordering::SeqCst);
        let change = le::words(&[1, 1], 8);
        broadcasts
            .send(fake_router::broadcast(
                STG,
                MSG_STG_MOUNT_INFO_NOTIFY,
                change,
            ))
            .unwrap();
        let updated = c.recv("EventFeatureFlagsUpdated").await;
        assert_eq!(updated["payload"]["edgeRecording"], true);
        assert_eq!(updated["payload"]["hasEdgeRecording"], true);
        assert_eq!(updated["payload"]["hotplug"]["sdCardAttached"], true);
        assert_eq!(queries.load(Ordering::SeqCst), 2);

        // No timer poll: longer than 2 s, still 2 queries.
        tokio::time::sleep(std::time::Duration::from_millis(2500)).await;
        assert_eq!(
            queries.load(Ordering::SeqCst),
            2,
            "MSG_STG_INFO_GET must not be polled"
        );

        mounted.store(false, Ordering::SeqCst);
        broadcasts
            .send(fake_router::broadcast(
                STG,
                MSG_STG_MOUNT_INFO_NOTIFY,
                le::words(&[0, 0], 8),
            ))
            .unwrap();
        let removed = c.recv("EventFeatureFlagsUpdated").await;
        assert_eq!(removed["payload"]["edgeRecording"], false);
        assert_eq!(removed["payload"]["hotplug"]["sdCardAttached"], false);
    };

    tokio::select! {
        r = task => panic!("the bridge stopped: {r:?}"),
        _ = protect_side => {}
    }
}

#[tokio::test]
async fn timezone_from_stock_router() {
    common::sandbox::run(
        "timezone_from_stock_router",
        common::sandbox::Opts::default(),
        |ctx| async move {
            let (bus, _rx) = common::sandbox::start_bus(&ctx.bus).await;
            let tz = ringer::reolink::timezone::from_bus(&bus)
                .await
                .expect("MSG_APP_TZ_DST_DEF over the bus");
            assert_eq!(
                tz,
                TimeZone::Fixed {
                    offset: 28800,
                    dst: None
                }
            );
            // STG_ (module 125) lives in recorder, not router; the sandbox
            // router has no module to answer MSG_STG_INFO_GET.
            let stg = bus
                .request(
                    125,
                    21101,
                    Vec::new(),
                    std::time::Duration::from_millis(500),
                )
                .await;
            match stg {
                Ok(ack) => assert_ne!(ack.ret, 0, "router has no STG_ module"),
                Err(e) => println!("MSG_STG_INFO_GET from sandbox router: {e:#}"),
            }
        },
    )
    .await;
}
