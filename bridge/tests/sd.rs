//! SD-card download against the fake Protect: the direct camera's card files
//! are selected by time range and uploaded to Protect's `camera-multiple`
//! endpoint in the multipart shape `service.js` parses, while the session
//! answers `ListSDRequest` and `ChangeNvrSettings` and advertises the edge
//! recording flags only with a card attached.

use ringer::camera::{Camera, Capabilities, Event, Recording, SdCard, TalkSink, VideoSource};
use ringer::protect::tls;
use ringer::reolink::sd::TimeZone;
use ringer::Args;
use serde_json::json;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpListener;
use tokio::sync::mpsc::UnboundedSender;

mod common;

struct FakeCam {
    card: PathBuf,
}

impl Camera for FakeCam {
    fn capabilities(&self) -> Capabilities {
        Capabilities {
            sd_card: true,
            ..Capabilities::default()
        }
    }
    fn start(&self, _events: UnboundedSender<Event>) {}
    fn video(&self, _key: &str) -> VideoSource {
        VideoSource::TestPattern
    }
    async fn snapshot(&self) -> Option<Vec<u8>> {
        None
    }
    async fn reboot(&self) -> anyhow::Result<()> {
        anyhow::bail!("a fake camera doesn't reboot")
    }
    fn talk(&self) -> Option<Box<dyn TalkSink>> {
        None
    }
    fn sd_card(&self) -> Option<SdCard> {
        Some(SdCard {
            mount_point: self.card.to_string_lossy().into_owned(),
            serial: "TESTSERIAL".into(),
            size: 64 * 1024 * 1024 * 1024,
            used: 1024 * 1024,
        })
    }
    async fn recordings(&self, begin_ms: u64, end_ms: u64) -> anyhow::Result<Vec<Recording>> {
        Ok(ringer::reolink::sd::recordings_in(
            &self.card,
            begin_ms,
            end_ms,
            &test_tz(),
            ringer::camera::RecordStream::Main,
        ))
    }
}

/// The camera's default timezone payload: 28800 (POSIX +08:00 = UTC-8), no DST.
fn test_tz() -> TimeZone {
    let words: [i32; 15] = [28800, 0, 1, 3, 2, 0, 2, 0, 0, 10, 5, 0, 2, 0, 0];
    let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
    TimeZone::from_bus_payload(&bytes).unwrap()
}

fn local_ms(y: i32, mo: u32, d: u32, h: u32, m: u32, s: u32) -> u64 {
    test_tz().local_to_utc_ms(y, mo, d, h, m, s, false).unwrap()
}

struct Upload {
    path: String,
    headers: String,
    body: Vec<u8>,
}

async fn read_http_request(stream: &mut (impl AsyncReadExt + Unpin)) -> Upload {
    let mut buf = Vec::new();
    let mut tmp = [0u8; 4096];
    let header_end = loop {
        if let Some(pos) = buf.windows(4).position(|w| w == b"\r\n\r\n") {
            break pos;
        }
        let n = stream.read(&mut tmp).await.unwrap();
        assert!(n > 0, "upload connection closed before headers");
        buf.extend_from_slice(&tmp[..n]);
    };
    let headers = String::from_utf8_lossy(&buf[..header_end]).into_owned();
    let path = headers
        .lines()
        .next()
        .unwrap()
        .split_whitespace()
        .nth(1)
        .unwrap()
        .to_string();
    let len = headers
        .lines()
        .find_map(|l| {
            let (k, v) = l.split_once(':')?;
            k.eq_ignore_ascii_case("content-length")
                .then(|| v.trim().parse::<usize>().ok())
                .flatten()
        })
        .unwrap_or(0);
    let mut body = buf[header_end + 4..].to_vec();
    while body.len() < len {
        let n = stream.read(&mut tmp).await.unwrap();
        assert!(n > 0, "upload connection closed before body");
        body.extend_from_slice(&tmp[..n]);
    }
    body.truncate(len);
    Upload {
        path,
        headers,
        body,
    }
}

#[tokio::test]
async fn sd_card_storage_and_download() {
    let _ = tls::ring_provider().install_default();
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("sd-e2e");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let state = dir.join("state.json");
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
    let pem = std::fs::read(common::fixture("test-protect.pem")).unwrap();
    let (certs, key) = tls::load_identity(&pem).unwrap();
    let cfg = rustls::ServerConfig::builder_with_provider(Arc::new(tls::ring_provider()))
        .with_safe_default_protocol_versions()
        .unwrap()
        .with_client_cert_verifier(Arc::new(common::AnyClient))
        .with_single_cert(certs, key)
        .unwrap();
    let acceptor = tokio_rustls::TlsAcceptor::from(Arc::new(cfg));
    let upload_listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let upload_port = upload_listener.local_addr().unwrap().port();
    let upload_task = tokio::spawn(async move {
        let mut got = Vec::new();
        for _ in 0..2 {
            let (tcp, _) = upload_listener.accept().await.unwrap();
            let mut stream = acceptor.accept(tcp).await.unwrap();
            let req = read_http_request(&mut stream).await;
            got.push(req);
            let body = b"{\"success\":true}";
            let resp = format!(
                "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                body.len()
            );
            stream.write_all(resp.as_bytes()).await.unwrap();
            stream.write_all(body).await.unwrap();
            stream.flush().await.unwrap();
        }
        got
    });

    let protect = common::FakeProtect::bind().await;
    let console = format!("127.0.0.1:{}", protect.port());
    let cam = FakeCam { card: card.clone() };
    let cert = common::fixture("test-camera.pem");
    let args = <Args as clap::Parser>::try_parse_from([
        "ringer",
        "--host",
        &console,
        "--token",
        common::TOKEN,
        "--mac",
        common::MAC,
        "--cert",
        cert.to_str().unwrap(),
        "--state",
        state.to_str().unwrap(),
        "--preset",
        "g4doorbell",
    ])
    .unwrap();
    let bridge =
        ringer::Bridge::resolve(args, ringer::config::FileSettings::default(), None).unwrap();

    let protect_side = async {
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
        assert_eq!(slots[0]["serial"], "TESTSERIAL");
        assert_eq!(slots[0]["mounts"][0]["recordPartition"], true);
        assert_eq!(slots[0]["mounts"][0]["usedSize"], 1024 * 1024);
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
        let nvr2 = c
            .request(
                "ChangeNvrSettings",
                json!({"recordStreamNumber": 1, "recordMode": "smartDetect", "deviceID": "cam1"}),
            )
            .await;
        assert_eq!(nvr2["recordStreamNumber"], 1);
        assert_eq!(nvr2["recordMode"], "smartDetect");
        assert_eq!(nvr2["deviceID"], "cam1");

        let begin = local_ms(2026, 12, 15, 11, 59, 0);
        let end = local_ms(2026, 12, 15, 12, 5, 0);
        let url = format!("https://127.0.0.1:{upload_port}/internal/camera-multiple/tok123");
        let reply = c
            .request(
                "GetEdgeRecordingFiles",
                json!({
                    "baseUploadUrl": url,
                    "timeoutMs": 30_000,
                    "beginTimestampMs": begin,
                    "endTimestampMs": end,
                }),
            )
            .await;
        assert_eq!(reply["count"], 2, "{reply}");

        let uploads = common::step("the two card uploads", upload_task)
            .await
            .unwrap();
        assert_eq!(uploads.len(), 2);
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
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("sd-deleted");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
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
            paths.push(read_http_request(&mut s).await.path);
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

struct ToggleCam {
    sd: Arc<AtomicBool>,
}

impl Camera for ToggleCam {
    fn capabilities(&self) -> Capabilities {
        Capabilities {
            sd_card: self.sd.load(Ordering::SeqCst),
            ..Capabilities::default()
        }
    }
    fn start(&self, _events: UnboundedSender<Event>) {}
    fn video(&self, _key: &str) -> VideoSource {
        VideoSource::TestPattern
    }
    async fn snapshot(&self) -> Option<Vec<u8>> {
        None
    }
    async fn reboot(&self) -> anyhow::Result<()> {
        anyhow::bail!("a fake camera doesn't reboot")
    }
    fn talk(&self) -> Option<Box<dyn TalkSink>> {
        None
    }
    fn sd_card(&self) -> Option<SdCard> {
        self.sd.load(Ordering::SeqCst).then(|| SdCard {
            mount_point: "/mnt/sda".into(),
            serial: "TOGGLE".into(),
            size: 1,
            used: 0,
        })
    }
}

#[tokio::test]
async fn sd_hotplug_sends_feature_flags_update() {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("sd-hotplug");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let state = dir.join("state.json");
    let protect = common::FakeProtect::bind().await;
    let console = format!("127.0.0.1:{}", protect.port());
    let cert = common::fixture("test-camera.pem");
    let args = <Args as clap::Parser>::try_parse_from([
        "ringer",
        "--host",
        &console,
        "--token",
        common::TOKEN,
        "--mac",
        common::MAC,
        "--cert",
        cert.to_str().unwrap(),
        "--state",
        state.to_str().unwrap(),
        "--preset",
        "g5pro",
    ])
    .unwrap();
    let bridge =
        ringer::Bridge::resolve(args, ringer::config::FileSettings::default(), None).unwrap();
    let sd = Arc::new(AtomicBool::new(false));
    let cam = ToggleCam { sd: sd.clone() };
    let protect_side = async {
        let mut c = common::step("the camera's connection", protect.accept()).await;
        let hello = c.recv("ubnt_avclient_hello").await;
        assert_eq!(hello["payload"]["features"]["edgeRecording"], false);
        assert_eq!(
            hello["payload"]["features"]["hotplug"]["sdCardAttached"],
            false
        );

        sd.store(true, Ordering::SeqCst);
        let added = c
            .recv_where("EventFeatureFlagsUpdated", |m| {
                m["functionName"] == "EventFeatureFlagsUpdated"
            })
            .await;
        assert_eq!(added["payload"]["edgeRecording"], true);
        assert_eq!(added["payload"]["hasEdgeRecording"], true);
        assert_eq!(added["payload"]["sdmmc"], true);
        assert_eq!(added["payload"]["hotplug"]["sdCardAttached"], true);
        assert_eq!(added["payload"]["hotplug"]["sd"]["attached"], true);
        assert_eq!(added["payload"]["storage"]["sdSlotCount"], 1);

        sd.store(false, Ordering::SeqCst);
        let removed = c
            .recv_where("EventFeatureFlagsUpdated", |m| {
                m["functionName"] == "EventFeatureFlagsUpdated"
            })
            .await;
        assert_eq!(removed["payload"]["edgeRecording"], false);
        assert_eq!(removed["payload"]["hotplug"]["sdCardAttached"], false);
    };

    tokio::select! {
        r = ringer::run(bridge, cam) => panic!("the bridge stopped: {r:?}"),
        _ = protect_side => {}
    }
}

/// A minimal stand-in for the stock router and `recorder`'s STG_ module:
/// registers module 144, answers `MSG_STG_INFO_GET` (21101) with the current
/// card state, records how many times it was asked, and broadcasts
/// `MSG_STG_MOUNT_INFO_NOTIFY` (21106) on request.
mod fake_router {
    use ringer::reolink::bus::Frame;
    use std::io;
    use std::path::PathBuf;
    use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
    use std::sync::Arc;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};
    use tokio::net::unix::OwnedReadHalf;
    use tokio::net::UnixListener;
    use tokio::sync::mpsc;

    const MAGIC: u32 = 0xa5f32c6d;
    const HEADER: usize = 36;
    const ME: u32 = 144;
    const STG: u32 = 125;
    const MSG_APP_REG: u32 = 2;
    const MSG_APP_HB: u32 = 5;
    const MSG_STG_INFO_GET: u32 = 21101;
    const MSG_STG_MOUNT_INFO_NOTIFY: u32 = 21106;

    #[derive(Default)]
    pub struct State {
        pub queries: AtomicU64,
        pub mounted: AtomicBool,
    }

    fn word(b: &[u8], at: usize) -> u32 {
        u32::from_le_bytes(b[at..at + 4].try_into().unwrap())
    }

    async fn read_frame(r: &mut OwnedReadHalf) -> io::Result<Frame> {
        let mut h = [0u8; HEADER];
        r.read_exact(&mut h).await?;
        let body_len = word(&h, 32) as usize;
        let mut body = vec![0u8; body_len];
        r.read_exact(&mut body).await?;
        let len = (word(&body, 16) as usize).min(body.len().saturating_sub(20));
        Ok(Frame {
            seq: word(&h, 4),
            flag: word(&h, 12),
            from: word(&h, 16),
            to: word(&h, 20),
            is_ack: word(&h, 24) == 1,
            ret: word(&h, 28) as i32,
            msg: word(&body, 0),
            mask: u64::from_le_bytes(body[8..16].try_into().unwrap()),
            data: body[20..20 + len].to_vec(),
        })
    }

    async fn write_frame(w: &mut tokio::net::unix::OwnedWriteHalf, f: &Frame) -> io::Result<()> {
        let body_len = 24 + f.data.len();
        let mut b = Vec::with_capacity(HEADER + body_len);
        for w in [
            MAGIC,
            f.seq,
            0,
            f.flag,
            f.from,
            f.to,
            u32::from(f.is_ack),
            f.ret as u32,
            body_len as u32,
        ] {
            b.extend_from_slice(&w.to_le_bytes());
        }
        b.extend_from_slice(&f.msg.to_le_bytes());
        b.extend_from_slice(&[0; 4]);
        b.extend_from_slice(&f.mask.to_le_bytes());
        b.extend_from_slice(&(f.data.len() as u32).to_le_bytes());
        b.extend_from_slice(&f.data);
        b.resize(HEADER + body_len, 0);
        w.write_all(&b).await
    }

    async fn send_ack(
        w: &mut tokio::net::unix::OwnedWriteHalf,
        req: &Frame,
        ret: i32,
        data: Vec<u8>,
    ) -> io::Result<()> {
        let ack = Frame {
            seq: req.seq,
            flag: 0,
            from: 0,
            to: 0,
            is_ack: true,
            ret,
            msg: req.msg,
            mask: req.mask,
            data,
        };
        write_frame(w, &ack).await
    }

    /// A 2696-byte `MSG_STG_INFO_GET` reply: mounted card or no card.
    fn stg_reply(mounted: bool) -> Vec<u8> {
        let mut d = vec![0u8; 0xa88];
        if !mounted {
            return d;
        }
        let put = |d: &mut Vec<u8>, at: usize, v: u32| {
            d[at..at + 4].copy_from_slice(&v.to_le_bytes());
        };
        put(&mut d, 0, 1); // count
        put(&mut d, 0x30, 1); // formatted
        put(&mut d, 0x34, 1); // mounted
        let size: u64 = 1024 * 1024 * 1024;
        let free: u64 = size / 2;
        d[0x20..0x28].copy_from_slice(&size.to_le_bytes());
        d[0x28..0x30].copy_from_slice(&free.to_le_bytes());
        d
    }

    pub async fn serve(
        listener: UnixListener,
        state: Arc<State>,
        mut broadcasts: mpsc::UnboundedReceiver<(u32, u32)>,
    ) {
        let (s, _) = listener.accept().await.unwrap();
        let (mut r, mut w) = s.into_split();
        let hb = read_frame(&mut r).await.unwrap();
        assert_eq!(hb.msg, MSG_APP_HB);
        send_ack(&mut w, &hb, -1, Vec::new()).await.unwrap();
        let reg = read_frame(&mut r).await.unwrap();
        assert_eq!(reg.msg, MSG_APP_REG);
        assert_eq!(word(&reg.data, 4), ME);
        let n = word(&reg.data, 20) as usize;
        let wanted: Vec<u32> = (0..n).map(|i| word(&reg.data, 24 + i * 24)).collect();
        assert!(wanted.contains(&MSG_STG_MOUNT_INFO_NOTIFY), "{wanted:?}");
        send_ack(&mut w, &reg, 0, Vec::new()).await.unwrap();

        let (frames_tx, mut frames) = mpsc::channel::<io::Result<Frame>>(64);
        let reader = tokio::spawn(async move {
            loop {
                let f = read_frame(&mut r).await;
                let failed = f.is_err();
                if frames_tx.send(f).await.is_err() || failed {
                    return;
                }
            }
        });
        loop {
            tokio::select! {
                f = frames.recv() => {
                    let Some(f) = f else { break };
                    let f = f.unwrap();
                    if f.flag != 2 {
                        continue;
                    }
                    if f.to == STG && f.msg == MSG_STG_INFO_GET {
                        state.queries.fetch_add(1, Ordering::SeqCst);
                        let data = stg_reply(state.mounted.load(Ordering::SeqCst));
                        send_ack(&mut w, &f, 0, data).await.unwrap();
                    } else {
                        send_ack(&mut w, &f, -1, Vec::new()).await.unwrap();
                    }
                }
                Some((mounted, count)) = broadcasts.recv() => {
                    let mut data = Vec::with_capacity(8);
                    data.extend_from_slice(&mounted.to_le_bytes());
                    data.extend_from_slice(&count.to_le_bytes());
                    let f = Frame {
                        seq: u32::MAX,
                        flag: 0,
                        from: STG,
                        to: ME,
                        is_ack: false,
                        ret: 0,
                        msg: MSG_STG_MOUNT_INFO_NOTIFY,
                        mask: u64::MAX,
                        data,
                    };
                    write_frame(&mut w, &f).await.unwrap();
                }
            }
        }
        reader.abort();
    }

    pub fn sock(dir: &std::path::Path) -> PathBuf {
        dir.join("ROUT")
    }
}

#[tokio::test]
async fn sd_mount_notify_queries_once_and_updates_flags() {
    let _ = tls::ring_provider().install_default();
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("sd-notify");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let state_file = dir.join("state.json");
    let sock = fake_router::sock(&dir);
    let listener = tokio::net::UnixListener::bind(&sock).unwrap();
    let state = Arc::new(fake_router::State::default());
    let (bc_tx, bc_rx) = tokio::sync::mpsc::unbounded_channel();
    let router_state = state.clone();
    let router = tokio::spawn(async move {
        fake_router::serve(listener, router_state, bc_rx).await;
    });

    let protect = common::FakeProtect::bind().await;
    let console = format!("127.0.0.1:{}", protect.port());
    let cert = common::fixture("test-camera.pem");
    let args = <Args as clap::Parser>::try_parse_from([
        "ringer",
        "--host",
        &console,
        "--token",
        common::TOKEN,
        "--mac",
        common::MAC,
        "--cert",
        cert.to_str().unwrap(),
        "--state",
        state_file.to_str().unwrap(),
        "--preset",
        "g5pro",
        "--reolink-bus",
        sock.to_str().unwrap(),
    ])
    .unwrap();
    let bridge =
        ringer::Bridge::resolve(args, ringer::config::FileSettings::default(), None).unwrap();
    let task = tokio::spawn(async move { ringer::start(bridge).await });

    let protect_side = async {
        let mut c = common::step("the camera's connection", protect.accept()).await;
        let hello = c.recv("ubnt_avclient_hello").await;
        assert_eq!(hello["payload"]["features"]["edgeRecording"], false);
        common::step("the initial card query", async {
            while state.queries.load(Ordering::SeqCst) < 1 {
                tokio::time::sleep(std::time::Duration::from_millis(10)).await;
            }
        })
        .await;
        assert_eq!(state.queries.load(Ordering::SeqCst), 1);

        // The card is mounted: the firmware broadcasts 21106, the bridge
        // queries 21101 once and tells Protect its feature flags changed.
        state.mounted.store(true, Ordering::SeqCst);
        bc_tx.send((1, 1)).unwrap();
        let updated = c
            .recv_where("EventFeatureFlagsUpdated", |m| {
                m["functionName"] == "EventFeatureFlagsUpdated"
            })
            .await;
        assert_eq!(updated["payload"]["edgeRecording"], true);
        assert_eq!(updated["payload"]["hasEdgeRecording"], true);
        assert_eq!(updated["payload"]["hotplug"]["sdCardAttached"], true);
        assert_eq!(state.queries.load(Ordering::SeqCst), 2);

        // No timer poll: longer than 2 s, still 2 queries.
        tokio::time::sleep(std::time::Duration::from_millis(2500)).await;
        assert_eq!(
            state.queries.load(Ordering::SeqCst),
            2,
            "MSG_STG_INFO_GET must not be polled"
        );
    };

    tokio::select! {
        r = task => panic!("the bridge stopped: {r:?}"),
        _ = protect_side => {}
    }
    router.abort();
}

#[tokio::test]
async fn timezone_from_stock_router() {
    common::sandbox::run(
        "timezone_from_stock_router",
        common::sandbox::Opts::default(),
        |ctx| async move {
            let (bus, _rx) = common::sandbox::start_bus(&ctx.bus).await;
            let tz = ringer::reolink::sd::timezone_from_bus(&bus)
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
