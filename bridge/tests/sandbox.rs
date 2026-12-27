//! Tests against the stock Reolink firmware (`router`, `rpctool` and
//! `cgiserver.cgi`) under qemu in `firmware/sandbox/sandbox.sh`: the bus
//! config store, events from the bus, AI/motion bit decoding against
//! `cgiserver`, and the on-camera `Device` backend talking to the fake
//! Protect.
//!
//! Each test skips (passes, with a note) without the stock firmware (a `.pak`
//! in `firmware/fw`, which `sandbox.sh` unpacks into `firmware/work`) or
//! podman or docker.

mod common;

use common::api::{self, Client};
use common::sandbox::{next_event, start_bus, wait_for, Opts};
use common::{FakeProtect, MAC, STEP, TOKEN};
use ringer::camera::{Camera, Event, ObjectType};
use ringer::protect::{settings as ps, tls as protect_tls};
use ringer::reolink::bus::Bus;
use ringer::reolink::fields::private_mask::{self, Orientation};
use ringer::reolink::fields::update;
use ringer::reolink::settings::{apply, Applied};
use ringer::reolink::{config, info, le, store, view, Device};
use ringer::Args;
use serde_json::{json, Value};
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// One Protect message, applied as the bridge applies it.
async fn apply_msg(bus: &Bus, func: &str, p: &Value) -> anyhow::Result<Applied> {
    let mut out = Applied::default();
    for ch in ps::changes(func, p, 100, &ObjectType::ALL) {
        let r = apply(bus, &ch).await?;
        out.set.extend(r.set);
        out.failed.extend(r.failed);
    }
    Ok(out)
}

fn protect_msgs() -> Vec<(&'static str, Value)> {
    let left = json!([0, 0, 500, 0, 500, 1000, 0, 1000]);
    vec![
        (
            "ChangeIspSettings",
            json!({"irLedMode":"off","brightness":70,"contrast":40,
            "saturation":60,"sharpness":30,"flip":1,"mirror":1,
            "masks":{"color":[0,128,128],"2":{"update":true,
            "coord":[100,200,400,200,400,600,100,600,100,200]}}}),
        ),
        (
            "ChangeOsdSettings",
            json!({"_1":{"tag":"Front door","enableDate":0,"enableLogo":0},
            "overlayLocation":"topLeft"}),
        ),
        (
            "ChangeSoundLedSettings",
            json!({"ledFaceEnabled":0,"speakerVolume":35,"ringVolume":0}),
        ),
        ("ChangeDeviceSettings", json!({"name":"G4 Doorbell"})),
        (
            "ChangeVideoSettings",
            json!({"audio":{"bitRate":64000,"volume":0},
            "video":{"video1":{"fps":15,"bitRateVbrMax":5_000_000},"video2":{"fps":12}}}),
        ),
        (
            "ChangeSmartMotionSettings",
            json!({"zones":{"1":{"coord":left,"level":80}}}),
        ),
        (
            "ChangeSmartDetectSettings",
            json!({"zones":{"1":{"coord":left,"sensitivity":70,
            "objectTypes":["person"]}},"excludeZones":{}}),
        ),
    ]
}

/// What the stock cgiserver should read after [`protect_msgs`]: the HTTP API's
/// command, its param and the fields.
fn protect_msgs_applied() -> Vec<(&'static str, Value, Value)> {
    let sens: Vec<Value> = (0..4).map(|i| json!({"id":i,"sensitivity":11})).collect();
    // The left half.
    let grid = ("1".repeat(40) + &"0".repeat(40)).repeat(60);
    vec![
        (
            "Isp",
            json!({}),
            json!({"rotation":1,"mirroring":1,"dayNight":"Color"}),
        ),
        ("IrLights", json!({}), json!({"state":"Off"})),
        (
            "Image",
            json!({}),
            json!({"bright":179,"contrast":102,"saturation":153,"sharpen":77}),
        ),
        (
            "Mask",
            json!({}),
            json!({"enable":1,"area":[{
                "block":{"x":100,"y":200,"width":300,"height":400},
                "screen":{"width":1000,"height":1000}}]}),
        ),
        // The OSD channel name is the device name.
        (
            "Osd",
            json!({}),
            json!({"osdChannel":{"enable":1,"name":"G4 Doorbell","pos":"Upper Left"},
                "osdTime":{"enable":0,"pos":"Upper Left"},"watermark":0}),
        ),
        ("DevName", json!({}), json!({"name":"G4 Doorbell"})),
        ("PowerLed", json!({}), json!({"eDoorbellLightState":"Off"})),
        (
            "AudioCfg",
            json!({}),
            json!({"volume":35,"visitorLoudspeaker":0}),
        ),
        (
            "Enc",
            json!({}),
            json!({"audio":0,"mainStream":{"bitRate":5120,"frameRate":15},
                "subStream":{"frameRate":10}}),
        ),
        (
            "MdAlarm",
            json!({"channel":0}),
            json!({"newSens":{"sensDef":11,"sens":sens},"scope":{"table":grid}}),
        ),
        (
            "AiAlarm",
            json!({"channel":0,"ai_type":"people"}),
            json!({"sensitivity":70,"scope":{"area":grid}}),
        ),
    ]
}

/// Every value in `want` is in `got`.
fn assert_has(got: &Value, want: &Value, path: &str) {
    match want {
        Value::Object(m) => {
            for (k, v) in m {
                assert_has(&got[k], v, &format!("{path}.{k}"));
            }
        }
        Value::Array(a) => {
            for (i, v) in a.iter().enumerate() {
                assert_has(&got[i], v, &format!("{path}.{i}"));
            }
        }
        _ => assert_eq!(got, want, "{path}"),
    }
}

/// A tracing writer that keeps the formatted log in memory, for checking what
/// the bridge logs of the bus.
#[derive(Clone)]
struct LogWriter(Arc<Mutex<Vec<u8>>>);

impl std::io::Write for LogWriter {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        self.0.lock().unwrap().extend_from_slice(buf);
        Ok(buf.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

impl<'a> tracing_subscriber::fmt::MakeWriter<'a> for LogWriter {
    type Writer = LogWriter;
    fn make_writer(&'a self) -> Self::Writer {
        self.clone()
    }
}

/// The state of every object type: only `on` detected.
fn only(on: Option<ObjectType>) -> Vec<(ObjectType, bool)> {
    ObjectType::ALL.map(|o| (o, Some(o) == on)).to_vec()
}

/// Protect's settings written to the stock router's config store, and read
/// back by the stock cgiserver and by the bridge.
#[tokio::test]
async fn settings_over_bus() {
    let opts = Opts {
        cgiserver: true,
        ..Default::default()
    };
    common::sandbox::run("settings_over_bus", opts, |ctx| async move {
        let (bus, _rx) = start_bus(&ctx.bus).await;
        let msgs = protect_msgs();
        for (f, p) in &msgs {
            let r = apply_msg(&bus, f, p)
                .await
                .unwrap_or_else(|e| panic!("{f}: {e:#}"));
            println!("bus {f}: set {:?}", r.set);
            assert!(!r.set.is_empty(), "{f}: nothing differed");
            assert!(r.failed.is_empty(), "{f}: REJECTED {:?}", r.failed);
        }
        let api_base = ctx.api.clone().unwrap();
        let mut client = Client::new(&api_base, "admin", "").unwrap();
        for (key, param, want) in protect_msgs_applied() {
            let v = client.get(&format!("Get{key}"), param).await.unwrap();
            println!("cgiserver {key}: {}", v[key]);
            assert_has(&v[key], &want, &format!("cgiserver {key}"));
            let ours = if key == "AiAlarm" { "AiPeople" } else { key };
            let v = view::get(&bus, ours).await.unwrap();
            println!("bridge {ours}: {}", v[ours]);
            assert_has(&v[ours], &want, &format!("bridge {ours}"));
        }
        // Again: everything already matches, so nothing is set.
        for (f, p) in &msgs {
            let r = apply_msg(&bus, f, p).await.unwrap();
            assert!(r.set.is_empty(), "{f} again: {:?}", r.set);
            assert!(r.failed.is_empty(), "{f} again: {:?}", r.failed);
        }

        let mut raw = store::read(&bus, &store::UPDATE).await.unwrap();
        for on in [true, false] {
            update::AUTO_UPGRADE.put(&mut raw, &on).unwrap();
            store::write(&bus, &store::UPDATE, raw.clone())
                .await
                .unwrap();
            let v = client.get("GetAutoUpgrade", json!({})).await.unwrap();
            assert_eq!(v["AutoUpgrade"]["enable"], u32::from(on), "{v}");
        }

        // A mask covers the same part of the picture whichever way the picture
        // is turned, whether or not Protect sends it again.
        let masks = json!({"1":{"coord":[100,200,400,200,400,600,100,600]}});
        for with_masks in [true, false] {
            for (mirror, flip) in [(false, false), (true, false), (false, true), (true, true)] {
                let mut p = json!({"mirror":mirror,"flip":flip});
                if with_masks {
                    p["masks"] = masks.clone();
                }
                let r = apply_msg(&bus, "ChangeIspSettings", &p).await.unwrap();
                assert!(r.failed.is_empty(), "{:?}", r.failed);
                let v = client.get("GetMask", json!({})).await.unwrap();
                assert_eq!(
                    v["Mask"]["area"][0]["block"],
                    json!({"x":100,"y":200,"width":300,"height":400}),
                    "mirror {mirror}, flip {flip}, masks sent {with_masks}"
                );
            }
        }

        // A used mask slot keeps its layer and color, an unused one is
        // cleared.
        let mut raw = store::read(&bus, &store::PRIVATE_MASK).await.unwrap();
        raw[12..16].copy_from_slice(&3u32.to_le_bytes()); // slot 0 layer
        raw[32..36].copy_from_slice(&5u32.to_le_bytes()); // slot 0 color
        raw[36..40].copy_from_slice(&1u32.to_le_bytes()); // slot 1 layer
        raw[56..60].copy_from_slice(&2u32.to_le_bytes()); // slot 1 color
        store::write(&bus, &store::PRIVATE_MASK, raw).await.unwrap();
        let p = json!({"masks":{"1":{"coord":[100,200,200,200,200,250,100,250]}}});
        apply_msg(&bus, "ChangeIspSettings", &p).await.unwrap();
        let raw = store::read(&bus, &store::PRIVATE_MASK).await.unwrap();
        let both = Orientation {
            mirrored: true,
            flipped: true,
        };
        assert_eq!(
            private_mask::load(&raw, both).unwrap(),
            [[100, 200, 100, 50]]
        );
        assert_eq!(le::u32_at(&raw, 12), 3);
        assert_eq!(le::u32_at(&raw, 32), 5);
        assert!(raw[36..60].iter().all(|&b| b == 0));

        // Device identity from DEV_NAME, DEV_INFO, SYS_VERSION and dvr.xml.
        let info = info::device_info(&bus).await.unwrap();
        println!("device info: {info:?}");
        assert_eq!(info.name, "G4 Doorbell");
        assert_eq!(info.model, "Reolink Video Doorbell WiFi");
        assert_eq!(info.hardware_version, "DB_566128M5MP_W");
        assert_eq!(info.firmware_version, "v3.0.0.7106_2609241882");
        assert_eq!(info.cfg_version, "v3.0.0.0");
        assert_eq!(info.build_day, "build 2609241882");
        assert_eq!(info.detail, "S10E1W7T1");
        assert!(!info.serial.is_empty());
        assert_eq!(info.item_no, "D340W");
        assert_eq!(info.channel_count, 1);
        assert_eq!(info.supported_ai, ["person", "vehicle", "animal"]);
        let devinfo = view::get(&bus, "DevInfo").await.unwrap();
        assert_eq!(devinfo["DevInfo"]["serial"], info.serial.as_str());
    })
    .await;
}

/// The bridge sets the camera's Wi-Fi through the router's config store, reads
/// it back through the stock cgiserver's GetWifi, leaves it alone when it
/// already matches, and never writes the key to the bus frame log.
#[tokio::test]
async fn wifi_config_over_bus() {
    common::sandbox::run(
        "wifi_config_over_bus",
        Opts {
            cgiserver: true,
            ..Default::default()
        },
        |ctx| async move {
            let log = Arc::new(Mutex::new(Vec::new()));
            let subscriber = tracing_subscriber::fmt()
                .with_max_level(tracing::Level::TRACE)
                .with_ansi(false)
                .with_writer(LogWriter(log.clone()))
                .finish();
            let _guard = tracing::subscriber::set_default(subscriber);

            let ssid = "BridgeWifiTest";
            let password = "TestPassword123";
            let creds = ringer::reolink::wifi::Credentials::new(ssid.into(), password.into());

            // Start the on-camera backend with the credentials, as the bridge
            // does on boot: it configures the camera once the bus is up.
            let mut cam = Device::new(ctx.bus.clone());
            cam.set_wifi(Some(creds.clone()));
            let bus = cam.bus().clone();
            let (events, _rx) = tokio::sync::mpsc::unbounded_channel();
            cam.start(events);
            wait_for("the bus client to register", STEP, || bus.connected()).await;
            let deadline = tokio::time::Instant::now() + STEP;
            loop {
                if let Ok(raw) = store::read(&bus, &store::WIFI).await {
                    if ringer::reolink::wifi::decode(&raw).unwrap()
                        == (ssid.to_string(), password.to_string())
                    {
                        break;
                    }
                }
                assert!(
                    tokio::time::Instant::now() < deadline,
                    "timed out waiting for the bridge to set the camera's Wi-Fi"
                );
                tokio::time::sleep(Duration::from_millis(50)).await;
            }
            assert!(
                !ringer::reolink::wifi::configure(&bus, &creds)
                    .await
                    .unwrap(),
                "matching Wi-Fi should be left alone"
            );

            // Read it back through the stock HTTP API: cgiserver's GetWifi
            // masks a non-empty key and reports the SSID and freqPolicy.
            let api_base = ctx.api.clone().unwrap();
            let mut client = Client::new(&api_base, "admin", "").unwrap();
            let v = client.get("GetWifi", json!({})).await.unwrap();
            println!("GetWifi: {v}");
            assert_eq!(v["Wifi"]["ssid"], ssid);
            assert_eq!(v["Wifi"]["password"], "***********");
            assert_eq!(v["Wifi"]["freqPolicy"], 1);

            // The frames were logged, with the key redacted.
            let hex_key: String = password.bytes().map(|b| format!("{b:02x}")).collect();
            let deadline = tokio::time::Instant::now() + Duration::from_secs(5);
            loop {
                let text = String::from_utf8_lossy(&log.lock().unwrap()).into_owned();
                if text.contains("msg=2144")
                    && text.contains("msg=2148")
                    && text.contains("2a2a2a2a")
                {
                    break;
                }
                assert!(
                    tokio::time::Instant::now() < deadline,
                    "bus frame log did not capture the Wi-Fi frames: {text}"
                );
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
            let text = String::from_utf8_lossy(&log.lock().unwrap()).into_owned();
            assert!(text.contains("msg=2144"), "SET not logged: {text}");
            assert!(text.contains("msg=2148"), "NOTIFY not logged: {text}");
            assert!(!text.contains(password), "key in bus log: {text}");
            assert!(!text.contains(&hex_key), "key hex in bus log: {text}");
        },
    )
    .await;
}

/// Protect's ring volume switches a paired chime's button rule in the stock
/// router's config store, and the stock cgiserver's GetDingDongCfg reads the
/// struct the way `chime.rs` lays it out.
#[tokio::test]
async fn chime_rules_over_bus() {
    common::sandbox::run(
        "chime_rules_over_bus",
        Opts {
            cgiserver: true,
            ..Default::default()
        },
        |ctx| async move {
            use ringer::reolink::chime;
            let bus = config::connect(&ctx.bus, STEP).await.unwrap();
            assert_eq!(
                chime::set_button(&bus, false).await.unwrap(),
                None,
                "no chime is paired: nothing to change"
            );

            // A paired chime, with a different tune for each rule.
            let mut cfg = store::read(&bus, &chime::CONFIG).await.unwrap();
            let id = 1066941247u32;
            le::put(&mut cfg, 4, id).unwrap();
            for rule in 0..6usize {
                let at = 40 + rule * 8;
                le::put(&mut cfg, at, 1).unwrap();
                le::put(&mut cfg, at + 4, rule as u32 + 1).unwrap();
            }
            store::write(&bus, &chime::CONFIG, cfg).await.unwrap();

            let api_base = ctx.api.clone().unwrap();
            let mut client = Client::new(&api_base, "admin", "").unwrap();
            for on in [false, true] {
                assert!(chime::set_button(&bus, on).await.unwrap().is_some());
                let deadline = tokio::time::Instant::now() + STEP;
                let chime = loop {
                    let v = client.get("GetDingDongCfg", json!({})).await.unwrap();
                    let c = v["DingDongCfg"]["pairedlist"][0].clone();
                    if c["type"]["visitor"]["switch"] == i64::from(on) {
                        println!("GetDingDongCfg: {c}");
                        break c;
                    }
                    assert!(
                        tokio::time::Instant::now() < deadline,
                        "button rule not {on}: {v}"
                    );
                    tokio::time::sleep(Duration::from_millis(100)).await;
                };
                assert_eq!(chime["ringId"], id);
                // The other rules, and the button's tune, are left alone.
                assert_eq!(chime["type"]["visitor"]["musicId"], 1);
                for (event, tune) in [("people", 2), ("md", 4), ("vehicle", 5), ("dogcat", 6)] {
                    let rule = &chime["type"][event];
                    if !rule.is_null() {
                        assert_eq!(rule["switch"], 1, "{event}: {chime}");
                        assert_eq!(rule["musicId"], tune, "{event}: {chime}");
                    }
                }
                assert!(!chime["type"]["people"].is_null(), "{chime}");
            }
        },
    )
    .await;
}

/// `ai.cfg` `detect_type` bit 22 (dog/cat) is set when Protect's smart-detect
/// settings have an animal zone and cleared when they don't, leaving the other
/// bits and the rest of the AI config as read. The stock router stores and
/// round-trips the 24-byte MSG_CFG_AI_SET payload.
#[tokio::test]
async fn store_ai_cfg_animal_detect_type() {
    common::sandbox::run(
        "store_ai_cfg_animal_detect_type",
        Opts::default(),
        |ctx| async move {
            let (bus, _rx) = start_bus(&ctx.bus).await;
            // The six words, detect_type the second.
            let read = || async {
                let raw = store::read(&bus, &store::AI_CFG).await.unwrap();
                raw.chunks(4).map(|w| le::u32_at(w, 0)).collect::<Vec<_>>()
            };
            let before = read().await;
            println!("AI_CFG before: {before:x?}");
            assert_eq!(before[1] & 0x400000, 0, "animal off by default");
            let mut with_animal = before.clone();
            with_animal[1] |= 0x400000;

            let full = json!([0, 0, 1000, 0, 1000, 1000, 0, 1000]);
            let on = json!({
                "zones": {"1": {"coord": full, "sensitivity": 50,
                    "objectTypes": ["animal"]}},
                "excludeZones": {}
            });
            let r = apply_msg(&bus, "ChangeSmartDetectSettings", &on)
                .await
                .unwrap();
            println!("enable animal: set {:?}", r.set);
            assert!(r.failed.is_empty(), "enable animal: {:?}", r.failed);
            assert!(r.set.iter().any(|s| s.contains("detect_type")));
            assert_eq!(read().await, with_animal, "after enable");

            let off = json!({
                "zones": {"1": {"coord": full, "sensitivity": 50,
                    "objectTypes": ["person"]}},
                "excludeZones": {}
            });
            let r = apply_msg(&bus, "ChangeSmartDetectSettings", &off)
                .await
                .unwrap();
            println!("disable animal: set {:?}", r.set);
            assert!(r.failed.is_empty(), "disable animal: {:?}", r.failed);
            assert!(r.set.iter().any(|s| s.contains("detect_type")));
            assert_eq!(read().await, before, "after disable");

            // Applying the same settings again changes nothing.
            let r = apply_msg(&bus, "ChangeSmartDetectSettings", &off)
                .await
                .unwrap();
            assert!(r.set.is_empty(), "second pass set {:?}", r.set);
            assert!(r.failed.is_empty(), "second pass failed {:?}", r.failed);
        },
    )
    .await;
}

/// The bridge's bus client receives motion, person, doorbell and day/night
/// broadcasts from the stock router as `camera::Event`s.
#[tokio::test]
async fn events_from_bus() {
    common::sandbox::run("events_from_bus", Opts::default(), |ctx| async move {
        let (_bus, mut rx) = start_bus(&ctx.bus).await;

        ctx.broadcast_state(8005, 1); // motion on
        assert_eq!(
            next_event(&mut rx).await,
            Event::Detect {
                motion: true,
                objects: only(None),
                boxes: vec![]
            }
        );

        ctx.broadcast_state(8011, 1 << 18); // person
        assert_eq!(
            next_event(&mut rx).await,
            Event::Detect {
                motion: true,
                objects: only(Some(ObjectType::Person)),
                boxes: vec![]
            }
        );

        ctx.broadcast_state(8011, 0); // AI clear
        assert_eq!(
            next_event(&mut rx).await,
            Event::Detect {
                motion: true,
                objects: only(None),
                boxes: vec![]
            }
        );

        ctx.broadcast_state(8005, 0); // motion off
        assert_eq!(
            next_event(&mut rx).await,
            Event::Detect {
                motion: false,
                objects: only(None),
                boxes: vec![]
            }
        );

        ctx.broadcast_state(14016, 1); // doorbell pressed
        assert_eq!(next_event(&mut rx).await, Event::Ring);
        ctx.broadcast_state(14016, 0); // released: no event

        let cbw = |state: u32| {
            let mut d = state.to_le_bytes().to_vec();
            d.extend_from_slice(&1u32.to_le_bytes());
            ctx.broadcast(9103, &d);
        };
        cbw(1); // black & white (night)
        assert_eq!(next_event(&mut rx).await, Event::Night(true));
        cbw(0); // colour (day)
        assert_eq!(next_event(&mut rx).await, Event::Night(false));
    })
    .await;
}

fn alarm_state(v: &Value, key: &str) -> i64 {
    v.get(key)
        .and_then(|x| x.get("alarm_state"))
        .and_then(Value::as_i64)
        .unwrap_or(0)
}

/// The four types the bridge maps from the bus, as `cgiserver`'s
/// `GetAiState` reports them (ignoring face and the `support` flags).
fn cgi_objects(v: &Value) -> Vec<(ObjectType, bool)> {
    [
        ("people", ObjectType::Person),
        ("vehicle", ObjectType::Vehicle),
        ("dog_cat", ObjectType::Animal),
        ("package", ObjectType::Package),
    ]
    .iter()
    .map(|(k, obj)| (*obj, alarm_state(v, k) != 0))
    .collect()
}

/// What cgiserver's raw `GetAiState` alarm states should be after `bit`.
fn raw_matches(v: &Value, bit: Option<u32>) -> bool {
    let on = match bit {
        Some(18) => Some("people"),
        Some(19) => Some("vehicle"),
        Some(20) => Some("face"),
        Some(22) => Some("dog_cat"),
        Some(24) => Some("package"),
        _ => None,
    };
    ["people", "vehicle", "dog_cat", "face", "package"]
        .iter()
        .all(|k| alarm_state(v, k) == i64::from(on == Some(*k)))
}

async fn wait_ai_state(c: &mut Client, what: &str, ok: impl Fn(&Value) -> bool) -> Value {
    let deadline = tokio::time::Instant::now() + Duration::from_secs(10);
    loop {
        let v = c
            .get("GetAiState", json!({ "channel": 0 }))
            .await
            .unwrap_or_else(|e| panic!("GetAiState: {e:#}"));
        if ok(&v) {
            return v;
        }
        if tokio::time::Instant::now() >= deadline {
            panic!("timed out waiting for GetAiState ({what}): {v}");
        }
        tokio::time::sleep(Duration::from_millis(100)).await;
    }
}

async fn wait_md_state(c: &mut Client, on: bool) -> Value {
    let deadline = tokio::time::Instant::now() + Duration::from_secs(10);
    loop {
        let v = c
            .get("GetMdState", json!({ "channel": 0 }))
            .await
            .unwrap_or_else(|e| panic!("GetMdState: {e:#}"));
        if api::parse_md_state(&v) == on {
            return v;
        }
        if tokio::time::Instant::now() >= deadline {
            panic!("timed out waiting for GetMdState {on}: {v}");
        }
        tokio::time::sleep(Duration::from_millis(100)).await;
    }
}

/// Each AI bit the stock firmware uses (none, 18-24), against `cgiserver`'s
/// `GetAiState`, and 8005 against `GetMdState`: the bridge's bus decoding
/// matches the vendor's own reading.
#[tokio::test]
async fn ai_bits_match_cgiserver() {
    common::sandbox::run(
        "ai_bits_match_cgiserver",
        Opts {
            cgiserver: true,
            ..Default::default()
        },
        |ctx| async move {
            let api_base = ctx.api.clone().unwrap();
            let mut client = Client::new(&api_base, "admin", "").unwrap();
            let (_bus, mut rx) = start_bus(&ctx.bus).await;

            for bit in [
                None,
                Some(18),
                Some(19),
                Some(20),
                Some(21),
                Some(22),
                Some(23),
                Some(24),
            ] {
                // Clear first, so each bit is checked from a known state.
                ctx.broadcast_state(8011, 0);
                assert_eq!(
                    next_event(&mut rx).await,
                    Event::Detect {
                        motion: false,
                        objects: only(None),
                        boxes: vec![]
                    }
                );
                wait_ai_state(&mut client, "cleared", |v| raw_matches(v, None)).await;

                let state = bit.map_or(0, |b| 1u32 << b);
                ctx.broadcast_state(8011, state);
                let expected = match bit {
                    Some(18) => only(Some(ObjectType::Person)),
                    Some(19) => only(Some(ObjectType::Vehicle)),
                    Some(22) => only(Some(ObjectType::Animal)),
                    Some(24) => only(Some(ObjectType::Package)),
                    _ => only(None),
                };
                // Bits 20 (face), 21 and 23 aren't bridge types: nonzero state
                // with no known type leaves the previous (cleared) state alone.
                if matches!(bit, Some(20 | 21 | 23)) {
                    let r = tokio::time::timeout(Duration::from_millis(400), rx.recv()).await;
                    assert!(r.is_err(), "bit {bit:?}: bus should ignore it");
                } else {
                    assert_eq!(
                        next_event(&mut rx).await,
                        Event::Detect {
                            motion: false,
                            objects: expected.clone(),
                            boxes: vec![]
                        },
                        "bit {bit:?}"
                    );
                }
                let raw = wait_ai_state(&mut client, &format!("bit {bit:?}"), |v| {
                    raw_matches(v, bit)
                })
                .await;
                assert_eq!(cgi_objects(&raw), expected, "bit {bit:?}: bus vs cgiserver");
            }

            // 8005 motion vs GetMdState.
            ctx.broadcast_state(8011, 0);
            next_event(&mut rx).await;
            wait_ai_state(&mut client, "cleared", |v| raw_matches(v, None)).await;

            ctx.broadcast_state(8005, 1);
            let ev = next_event(&mut rx).await;
            assert_eq!(
                ev,
                Event::Detect {
                    motion: true,
                    objects: only(None),
                    boxes: vec![]
                }
            );
            let md = wait_md_state(&mut client, true).await;
            assert!(api::parse_md_state(&md));

            ctx.broadcast_state(8005, 0);
            let ev = next_event(&mut rx).await;
            assert_eq!(
                ev,
                Event::Detect {
                    motion: false,
                    objects: only(None),
                    boxes: vec![]
                }
            );
            let md = wait_md_state(&mut client, false).await;
            assert!(!api::parse_md_state(&md));
        },
    )
    .await;
}

/// The stock updater driven over the bus, without cgiserver.
///
/// A truncated copy of the stock PAK (valid magic, shorter than the 1832-byte
/// PAK header) passes the bridge's magic check and is rejected by `upgrade`'s
/// upload server with its -1 ack, which the bridge reports. The stock PAK,
/// under its staged name whatever its version, gets through MSG_UPDATE_CHECK_VER and
/// MSG_UPDATE_PREPARE, uploads to the fake download partition
/// (`/dev/mtd12`), and MSG_UPDATE_START is accepted. That is as far as qemu
/// allows: `upgrade` then copies `/mnt/app/update` to `/mnt/tmp/update` and
/// asks the router to reboot; it cannot flash because the sandbox has no real
/// MTD (only the fake `/dev/mtd12` file) and its fake `/proc` has no process
/// table, so its `killall` fails before the updater would run.
#[tokio::test]
async fn firmware_upgrade_over_bus() {
    let Some(pak) = common::emulator::find_stock_pak() else {
        common::skip("no stock .pak in firmware/fw (or REOLINK_PAK)");
        return;
    };
    common::sandbox::run(
        "firmware_upgrade_over_bus",
        Opts {
            upgrade: true,
            ..Default::default()
        },
        |ctx| async move {
            let (bus, _rx) = start_bus(&ctx.bus).await;
            let corrupt = PathBuf::from("/mnt/tmp/DB_566128M5MP_W.corrupt.pak");
            let stock = std::fs::read(&pak).unwrap();
            std::fs::write(&corrupt, &stock[..100]).unwrap();
            let other = PathBuf::from("/mnt/tmp/DB_OTHER.ringer.pak");
            std::fs::write(&other, &stock[..100]).unwrap();
            let err = ringer::reolink::upgrade::stage(&bus, &other)
                .await
                .expect_err("another board's PAK should be refused");
            let msg = format!("{err:#}");
            assert!(
                msg.contains("not named as an image for this camera"),
                "{msg}"
            );
            let err = ringer::reolink::upgrade::stage(&bus, &corrupt)
                .await
                .expect_err("truncated PAK should be rejected by upgrade");
            let msg = format!("{err:#}");
            println!("corrupt rejected: {msg}");
            assert!(msg.contains("upgrade rejected the image"), "{msg}");
            assert!(msg.contains("ack -1"), "{msg}");

            ringer::reolink::upgrade::stage(&bus, &pak)
                .await
                .unwrap_or_else(|e| panic!("stock PAK upgrade: {e:#}"));
            wait_for("/mnt/tmp/update", Duration::from_secs(15), || {
                std::fs::metadata("/mnt/tmp/update")
                    .map(|m| m.len() > 0)
                    .unwrap_or(false)
            })
            .await;
        },
    )
    .await;
}

/// The running bridge owns the router's one plain-client slot (module 144),
/// so `ringer upgrade` goes through the bridge's local control socket and
/// the bridge's own bus connection performs the upgrade. The bridge must still
/// be registered right after the upgrade is accepted (upgrade's reboot request
/// comes a few seconds later, after the test ends).
#[tokio::test]
async fn firmware_upgrade_through_bridge_socket() {
    let Some(pak) = common::emulator::find_stock_pak() else {
        common::skip("no stock .pak in firmware/fw (or REOLINK_PAK)");
        return;
    };
    common::sandbox::run(
        "firmware_upgrade_through_bridge_socket",
        Opts {
            upgrade: true,
            ..Default::default()
        },
        |ctx| async move {
            let _ = protect_tls::ring_provider().install_default();
            let dir = PathBuf::from("/mnt/tmp/upgrade-e2e");
            let _ = std::fs::remove_dir_all(&dir);
            std::fs::create_dir_all(&dir).unwrap();
            let ctl = dir.join("ctl.sock");
            let link = dir.join("DB_566128M5MP_W.7106_2609241883.pak");
            std::os::unix::fs::symlink(&pak, &link).unwrap();
            let state = dir.join("state.json");
            let protect = FakeProtect::bind().await;
            let console = format!("127.0.0.1:{}", protect.port());
            let cert = common::fixture("test-camera.pem");
            let bus_path = ctx.bus.clone();
            let cam = Device::new(bus_path.clone());
            let bus = cam.bus().clone();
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
                "--host",
                &console,
                "--token",
                TOKEN,
                "--reolink-bus",
                &bus_path,
                "--ctl-socket",
                ctl.to_str().unwrap(),
            ])
            .unwrap();
            let mut bridge =
                ringer::Bridge::resolve(args, ringer::config::FileSettings::default(), None)
                    .unwrap();
            bridge.dev.adopt_port = common::free_tcp_port().await;
            bridge.dev.discovery_port = common::free_udp_port().await;

            let protect_side = async {
                let mut c = common::step("the camera's connection", protect.accept()).await;
                let _hello = c.recv("ubnt_avclient_hello").await;
                wait_for("the Reolink bus client to register", STEP, || {
                    bus.connected()
                })
                .await;
                wait_for("the bridge control socket", STEP, || ctl.exists()).await;

                // `upgrade` makes /dev/UPGRADE_PIP before it registers on the
                // router; until then the router answers -10002 (no module).
                let deadline = tokio::time::Instant::now() + STEP;
                loop {
                    let r = ringer::reolink::upgrade::cli(ringer::reolink::upgrade::UpgradeArgs {
                        file: link.clone(),
                        ctl_socket: ctl.to_string_lossy().into_owned(),
                        reolink_bus: bus_path.clone(),
                    })
                    .await;
                    match r {
                        Err(e)
                            if format!("{e:#}").contains("-10002")
                                && tokio::time::Instant::now() < deadline =>
                        {
                            tokio::time::sleep(Duration::from_millis(200)).await
                        }
                        r => break r.unwrap_or_else(|e| panic!("upgrade through bridge: {e:#}")),
                    }
                }
                assert!(bus.connected(), "bridge lost its bus registration");
            };

            tokio::select! {
                r = ringer::run(bridge, cam) => panic!("the bridge stopped: {r:?}"),
                _ = protect_side => {}
            }
        },
    )
    .await;
}

/// The running bridge owns the router's one plain-client slot (module 144),
/// so `ringer store-get` reads the config store through the bridge's
/// local control socket and its own bus connection. The bridge must stay
/// registered throughout and after the call.
#[tokio::test]
async fn store_get_through_bridge_socket() {
    common::sandbox::run(
        "store_get_through_bridge_socket",
        Opts::default(),
        |ctx| async move {
            let _ = protect_tls::ring_provider().install_default();
            let dir = PathBuf::from("/mnt/tmp/store-get-e2e");
            let _ = std::fs::remove_dir_all(&dir);
            std::fs::create_dir_all(&dir).unwrap();
            let ctl = dir.join("ctl.sock");
            let state = dir.join("state.json");
            let protect = FakeProtect::bind().await;
            let console = format!("127.0.0.1:{}", protect.port());
            let cert = common::fixture("test-camera.pem");
            let bus_path = ctx.bus.clone();
            let cam = Device::new(bus_path.clone());
            let bus = cam.bus().clone();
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
                "--host",
                &console,
                "--token",
                TOKEN,
                "--reolink-bus",
                &bus_path,
                "--ctl-socket",
                ctl.to_str().unwrap(),
            ])
            .unwrap();
            let mut bridge =
                ringer::Bridge::resolve(args, ringer::config::FileSettings::default(), None)
                    .unwrap();
            bridge.dev.adopt_port = common::free_tcp_port().await;
            bridge.dev.discovery_port = common::free_udp_port().await;

            let protect_side = async {
                let mut c = common::step("the camera's connection", protect.accept()).await;
                let _hello = c.recv("ubnt_avclient_hello").await;
                wait_for("the Reolink bus client to register", STEP, || {
                    bus.connected()
                })
                .await;
                wait_for("the bridge control socket", STEP, || ctl.exists()).await;

                let mut conn = bus.connection_watch();
                let before = *conn.borrow_and_update();
                let keys = ["Isp", "DevName"];
                let mut direct = Vec::new();
                for key in keys {
                    direct.push(
                        view::get(&bus, key)
                            .await
                            .unwrap_or_else(|e| panic!("direct Get{key}: {e:#}")),
                    );
                }
                let out = tokio::process::Command::new(env!("CARGO_BIN_EXE_ringer"))
                    .args([
                        "store-get",
                        "--bus",
                        &bus_path,
                        "--ctl-socket",
                        &ctl.to_string_lossy(),
                        "Isp",
                        "DevName",
                    ])
                    .env("RUST_LOG", "error")
                    .output()
                    .await
                    .unwrap();
                assert!(out.status.success(), "store-get failed: {out:?}");
                let stdout = String::from_utf8(out.stdout).unwrap();
                let through: Vec<Value> = stdout
                    .lines()
                    .map(str::trim)
                    .filter(|l| l.starts_with('{'))
                    .map(|l| serde_json::from_str(l).unwrap())
                    .collect();
                assert_eq!(through, direct, "socket read differs from direct read");
                // Wait past a heartbeat: a second client taking module 144
                // makes the router drop the bridge, seen at its next heartbeat
                // (10 s) and re-registered ~1 s later.
                tokio::time::sleep(Duration::from_secs(12)).await;
                assert!(bus.connected(), "bridge lost its bus registration");
                assert_eq!(
                    *conn.borrow_and_update(),
                    before,
                    "bridge re-registered during store-get"
                );
            };

            tokio::select! {
                r = ringer::run(bridge, cam) => panic!("the bridge stopped: {r:?}"),
                _ = protect_side => {}
            }
        },
    )
    .await;
}

/// The on-camera `Device` backend on the stock router reports a bus person
/// detection and doorbell press to the fake Protect.
#[tokio::test]
async fn reolink_camera_events_reach_fake_protect() {
    common::sandbox::run(
        "reolink_camera_events_reach_fake_protect",
        Opts::default(),
        |ctx| async move {
            let _ = protect_tls::ring_provider().install_default();
            let dir = PathBuf::from("/mnt/tmp/e2e");
            let _ = std::fs::remove_dir_all(&dir);
            std::fs::create_dir_all(&dir).unwrap();
            let state = dir.join("state.json");
            let protect = FakeProtect::bind().await;
            let console = format!("127.0.0.1:{}", protect.port());
            let cert = common::fixture("test-camera.pem");
            let cam = Device::new(ctx.bus.clone());
            let bus = cam.bus().clone();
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
                "--host",
                &console,
                "--token",
                TOKEN,
            ])
            .unwrap();
            let mut bridge =
                ringer::Bridge::resolve(args, ringer::config::FileSettings::default(), None)
                    .unwrap();
            bridge.dev.adopt_port = common::free_tcp_port().await;
            bridge.dev.discovery_port = common::free_udp_port().await;

            let protect_side = async {
                let mut c = common::step("the camera's connection", protect.accept()).await;
                assert_eq!(c.uri, format!("/camera/1.0/ws?token={TOKEN}"));
                assert_eq!(c.headers["camera-mac"], MAC);
                let hello = c.recv("ubnt_avclient_hello").await["payload"].clone();
                assert_eq!(hello["mac"], MAC);
                assert_eq!(hello["adoptionCode"], TOKEN);

                wait_for("the Reolink bus client to register", STEP, || {
                    bus.connected()
                })
                .await;

                // Person detection from the stock router.
                ctx.broadcast_state(8011, 1 << 18);
                let m = c.recv("EventSmartMotion").await;
                assert_eq!(m["payload"]["edgeType"], "start");
                let d = c.recv("EventSmartDetect").await;
                assert_eq!(d["payload"]["edgeType"], "enter");
                assert_eq!(d["payload"]["objectTypes"], json!(["person"]));

                // Doorbell press from the stock router.
                ctx.broadcast_state(14016, 1);
                let r = c.recv("MCUEventMessage").await;
                assert_eq!(r["payload"]["eventType"], "EventRingButtonPressed");
            };

            tokio::select! {
                r = ringer::run(bridge, cam) => panic!("the bridge stopped: {r:?}"),
                _ = protect_side => {}
            }
        },
    )
    .await;
}
