//! The bridge end to end against a fake Protect: discovery, one-click
//! adoption, the session, settings reaching the camera, events reaching
//! Protect, and the reconnect as an adopted camera.
//!
//! The fake Protect is a TLS listener on 127.0.0.1 that asks for the camera's
//! client certificate (Protect pins it), takes the WebSocket upgrade and sends
//! requests in the AVClient envelope. The camera is [`FakeCam`]: it records
//! the settings changes it is asked to apply, and the test fires its events.
//! The bridge is one per process, so this file is one test that walks the
//! whole life.

use ringer::camera::settings::{Change, Image, IrMode};
use ringer::camera::{BBox, Camera, Capabilities, Event, ObjectType, TalkSink};
use ringer::media::sink::Target;
use ringer::protect::tls;
use ringer::Args;
use serde_json::{json, Value};
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tokio::sync::mpsc::{self, UnboundedReceiver, UnboundedSender};

/// A camera that applies settings by recording them, and whose events the
/// test fires.
struct FakeCam {
    applied: UnboundedSender<Change>,
    events: Arc<Mutex<Option<UnboundedSender<Event>>>>,
}

impl Camera for FakeCam {
    fn capabilities(&self) -> Capabilities {
        Capabilities {
            settings: true,
            privacy_masks: Some(4),
            objects: vec![ObjectType::Person, ObjectType::Vehicle, ObjectType::Animal],
            ..Capabilities::default()
        }
    }
    fn start(&self, events: UnboundedSender<Event>) {
        *self.events.lock().unwrap() = Some(events);
    }
    async fn stream(&self, _to: &Target) -> anyhow::Result<()> {
        anyhow::bail!("a fake camera has no video")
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
    async fn apply(&self, change: Change) -> anyhow::Result<()> {
        self.applied.send(change).ok();
        Ok(())
    }
}

mod common;

use common::{adopt, free_tcp_port, free_udp_port, scan, step, FakeProtect, MAC, TOKEN};

async fn applied(rx: &mut UnboundedReceiver<Change>, what: &str) -> Change {
    step(what, rx.recv()).await.expect("applier running")
}

#[tokio::test]
async fn adopt_session_settings_events_and_reconnect() {
    let _ = tls::ring_provider().install_default();
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("protect-e2e");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let state = dir.join("state.json");

    let protect = FakeProtect::bind().await;
    let console = format!("127.0.0.1:{}", protect.port());
    let (applied_tx, mut applied_rx) = mpsc::unbounded_channel();
    let events = Arc::new(Mutex::new(None));
    let cam = FakeCam {
        applied: applied_tx,
        events: events.clone(),
    };
    let cert = common::fixture("test-camera.pem");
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
    ])
    .unwrap();
    let mut bridge =
        ringer::Bridge::resolve(args, ringer::config::FileSettings::default(), None).unwrap();
    bridge.dev.adopt_port = free_tcp_port().await;
    bridge.dev.discovery_port = free_udp_port().await;
    let (adopt_port, discovery_port) = (bridge.dev.adopt_port, bridge.dev.discovery_port);

    let protect_side = async {
        // Discovery: the camera answers Protect's scan as ready to adopt.
        let tlv = step("a discovery reply", async {
            loop {
                if let Some(t) = scan(discovery_port, Duration::from_millis(200)).await {
                    return t;
                }
            }
        })
        .await;
        assert_eq!(tlv[&1], [0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x7e], "HWADDR");
        assert_eq!(tlv[&16], 0xa571u16.to_le_bytes(), "SYSTEM_ID");
        let mut web = vec![0, 1];
        web.extend_from_slice(&adopt_port.to_be_bytes());
        assert_eq!(tlv[&15], web, "WEBUI: the adoption endpoint");

        // Adopt: the console's address and token, then the camera connects.
        let reply = adopt(adopt_port, &console).await;
        assert_eq!(reply["mac"], MAC);
        assert_eq!(reply["token"], TOKEN);
        let mut c = step("the camera's connection", protect.accept()).await;
        assert_eq!(c.uri, format!("/camera/1.0/ws?token={TOKEN}"));
        assert_eq!(c.headers["sec-websocket-protocol"], "secure_transfer");
        assert_eq!(c.headers["camera-mac"], MAC);
        assert_eq!(c.headers["camera-model"], "0xa571");
        assert_eq!(c.headers["adopted"], "false");

        let hello = c.recv("ubnt_avclient_hello").await["payload"].clone();
        assert_eq!(hello["mac"], MAC);
        assert_eq!(hello["adoptionCode"], TOKEN);
        assert_eq!(hello["connectionHost"], "127.0.0.1");
        assert_eq!(hello["connectionSecurePort"], protect.port());
        assert_eq!(hello["sysid"], 0xa571);
        assert_eq!(hello["isDoorbellSeries"], true);
        assert_eq!(hello["features"]["privacyMask"], true);
        assert_eq!(hello["features"]["privacyMasks"]["maxZones"], 4);
        assert_eq!(
            hello["features"]["smartDetect"],
            json!(["person", "vehicle", "animal"])
        );
        assert_eq!(
            hello["features"]["smartDetectTypes"],
            json!(["person", "vehicle", "animal"])
        );

        let p = c.request("ubnt_avclient_paramAgreement", json!({})).await;
        assert_eq!(p["authToken"], TOKEN);
        assert_eq!(p["features"]["isDoorbell"], true);
        assert_eq!(
            p["features"]["smartDetect"],
            json!(["person", "vehicle", "animal"])
        );
        let t = c.request("ubnt_avclient_time", json!({})).await;
        assert!(t["utcTime"].as_u64().is_some());

        // Asked for video: adopted. No stream is started (no `video` key).
        c.request("ChangeVideoSettings", json!({})).await;
        let saved: Value = serde_json::from_slice(&std::fs::read(&state).unwrap()).unwrap();
        assert_eq!(saved["adopted"], true);
        assert_eq!(saved["authToken"], TOKEN);
        assert_eq!(saved["host"], console, "the console's port is kept");
        assert!(
            scan(discovery_port, Duration::from_millis(500))
                .await
                .is_none(),
            "an adopted camera stops answering discovery"
        );

        // Settings: replied to at once, applied to the camera after the burst.
        let isp = c
            .request(
                "ChangeIspSettings",
                json!({"brightness": 70, "irLedMode": "off",
                    "masks": {"color": [0, 128, 128], "1": {"coord": [0, 0, 500, 0, 500, 500, 0, 500]}}}),
            )
            .await;
        assert_eq!(isp["brightness"], 70);
        assert_eq!(isp["irLedMode"], "off");
        c.request("ChangeDeviceSettings", json!({"name": "Front door"}))
            .await;
        let mut got = Vec::new();
        for _ in 0..3 {
            got.push(applied(&mut applied_rx, "Protect's settings applied").await);
        }
        assert!(
            got.contains(&Change::Image(Image {
                brightness: Some(70),
                ir: Some(IrMode::Off),
                ..Image::default()
            })),
            "{got:?}"
        );
        let square = vec![(0.0, 0.0), (500.0, 0.0), (500.0, 500.0), (0.0, 500.0)];
        assert!(got.contains(&Change::PrivacyMasks(vec![square])), "{got:?}");
        assert!(got.contains(&Change::Name("Front door".into())), "{got:?}");

        // Events: the camera's detector and button, as Protect's events.
        let ev = events.lock().unwrap().clone().expect("camera started");
        ev.send(Event::Detect {
            motion: true,
            objects: vec![(ObjectType::Person, true)],
            boxes: vec![],
        })
        .unwrap();
        let m = c.recv("EventSmartMotion").await;
        assert_eq!(m["payload"]["edgeType"], "start");
        let d = c.recv("EventSmartDetect").await;
        assert_eq!(d["payload"]["edgeType"], "enter");
        assert_eq!(d["payload"]["objectTypes"], json!(["person"]));
        ev.send(Event::Ring).unwrap();
        let r = c.recv("MCUEventMessage").await;
        assert_eq!(r["payload"]["eventType"], "EventRingButtonPressed");
        ev.send(Event::Detect {
            motion: false,
            objects: vec![],
            boxes: vec![],
        })
        .unwrap();
        c.recv_where("the person leaving", |m| {
            m["functionName"] == "EventSmartDetect" && m["payload"]["edgeType"] == "leave"
        })
        .await;

        // Real boxes from the camera reach Protect's descriptor coordinates
        // (largest box when a type has several) and the leave snapshot.
        ev.send(Event::Detect {
            motion: false,
            objects: vec![(ObjectType::Person, true)],
            boxes: vec![
                (
                    ObjectType::Person,
                    BBox {
                        x: 0.1,
                        y: 0.2,
                        w: 0.3,
                        h: 0.4,
                    },
                ),
                (
                    ObjectType::Person,
                    BBox {
                        x: 0.5,
                        y: 0.5,
                        w: 0.1,
                        h: 0.1,
                    },
                ),
            ],
        })
        .unwrap();
        c.recv_where("the boxed motion start", |m| {
            m["functionName"] == "EventSmartMotion" && m["payload"]["edgeType"] == "start"
        })
        .await;
        let boxed = c
            .recv_where("the boxed person entering", |m| {
                m["functionName"] == "EventSmartDetect" && m["payload"]["edgeType"] == "enter"
            })
            .await;
        assert_eq!(
            boxed["payload"]["descriptors"][0]["coord"],
            json!([100, 200, 300, 400])
        );
        ev.send(Event::Detect {
            motion: false,
            objects: vec![],
            boxes: vec![],
        })
        .unwrap();
        let boxed_leave = c
            .recv_where("the boxed person leaving", |m| {
                m["functionName"] == "EventSmartDetect" && m["payload"]["edgeType"] == "leave"
            })
            .await;
        assert_eq!(
            boxed_leave["payload"]["smartDetectSnapshots"][0]["coord"],
            json!([100, 200, 300, 400])
        );

        // Protect drops the session: the camera comes back adopted, with no
        // token, known by the same certificate.
        let first_cert = c.cert.clone();
        c.close().await;
        drop(c);
        let mut c = step("the reconnect", protect.accept()).await;
        assert_eq!(c.uri, "/camera/1.0/ws");
        assert_eq!(c.headers["adopted"], "true");
        assert_eq!(c.cert, first_cert, "the pinned certificate");
        let hello = c.recv("ubnt_avclient_hello").await["payload"].clone();
        assert_eq!(hello["adoptionCode"], "");
        let p = c.request("ubnt_avclient_paramAgreement", json!({})).await;
        assert_eq!(p["authToken"], TOKEN, "the token from adoption, kept");
    };

    tokio::select! {
        r = ringer::run(bridge, cam) => panic!("the bridge stopped: {r:?}"),
        _ = protect_side => {}
    }
}
