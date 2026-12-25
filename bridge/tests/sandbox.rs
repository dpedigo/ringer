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
use ringer::camera::{Camera, Event};
use ringer::protect::{settings as ps, tls as protect_tls};
use ringer::reolink::bus::Bus;
use ringer::reolink::settings::{apply, cam_mask_rects, Applied};
use ringer::reolink::{config, store, Device};
use ringer::Args;
use serde_json::{json, Value};
use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// One Protect message, applied as the bridge applies it.
async fn apply_msg(bus: &Bus, func: &str, p: &Value) -> anyhow::Result<Applied> {
    let mut out = Applied::default();
    for ch in ps::changes(func, p, 100) {
        let r = apply(bus, &ch).await?;
        out.set.extend(r.set);
        out.failed.extend(r.failed);
    }
    Ok(out)
}

/// A GetMask area at (x, y), 100x50 on a 1000x1000 screen.
fn area(x: u64, y: u64) -> Value {
    json!({"block":{"x":x,"y":y,"width":100,"height":50},"screen":{"width":1000,"height":1000}})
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

/// Read every setting `settings::apply` touches, as `config::get` returns it.
async fn read_settings(bus: &Bus) -> HashMap<&'static str, Value> {
    let mut got = HashMap::new();
    for (key, param) in [
        ("Isp", json!({})),
        ("IrLights", json!({})),
        ("Image", json!({})),
        ("Osd", json!({})),
        ("DevName", json!({})),
        ("PowerLed", json!({})),
        ("AudioCfg", json!({})),
        ("Enc", json!({})),
        ("MdAlarm", json!({})),
        ("Mask", json!({})),
        ("AiAlarm", json!({"ai_type":"people"})),
    ] {
        let v = config::get(bus, key, &param)
            .await
            .unwrap_or_else(|e| panic!("Get{key}: {e:#}"));
        println!("{key} {v}");
        got.insert(key, v);
    }
    got
}

fn assert_read_back(got: &HashMap<&'static str, Value>) {
    let (isp, ir, image) = (&got["Isp"], &got["IrLights"], &got["Image"]);
    assert_eq!(ir["state"], "Off");
    assert_eq!(
        (isp["rotation"].clone(), isp["mirroring"].clone()),
        (json!(1), json!(1))
    );
    assert_eq!(image["bright"], 179);
    assert_eq!(image["sharpen"], 77);
    assert_eq!(cam_mask_rects(&got["Mask"]), vec![[100, 200, 300, 400]]);
    let osd = &got["Osd"];
    // The OSD channel name is the device name (SetDevName below).
    assert_eq!(osd["osdChannel"]["name"], "G4 Doorbell");
    assert_eq!(osd["osdTime"]["pos"], "Upper Left");
    assert_eq!(osd["osdChannel"]["enable"], 1);
    assert_eq!(osd["osdTime"]["enable"], 0);
    assert_eq!(osd["watermark"], 0);
    assert_eq!(got["DevName"]["name"], "G4 Doorbell");
    assert_eq!(got["PowerLed"]["eDoorbellLightState"], "Off");
    assert_eq!(got["AudioCfg"]["volume"], 35);
    assert_eq!(got["AudioCfg"]["visitorLoudspeaker"], 0);
    let enc = &got["Enc"];
    assert_eq!(enc["mainStream"]["bitRate"], 5120);
    assert_eq!(enc["mainStream"]["frameRate"], 15);
    assert_eq!(enc["subStream"]["frameRate"], 10);
    assert_eq!(enc["audio"], 0);
    let md = &got["MdAlarm"];
    let t = md["scope"]["table"].as_str().unwrap();
    assert_eq!(t.matches('1').count(), 40 * 60);
    assert_eq!(md["newSens"]["sensDef"], 11);
    for (i, s) in md["newSens"]["sens"].as_array().unwrap().iter().enumerate() {
        assert_eq!(s["id"], i, "MdAlarm.newSens.sens[{i}].id");
        assert_eq!(
            s["sensitivity"], 11,
            "MdAlarm.newSens.sens[{i}].sensitivity"
        );
    }
    let ai = &got["AiAlarm"];
    assert_eq!(ai["sensitivity"], 70);
    assert_eq!(
        ai["scope"]["area"].as_str().unwrap().matches('1').count(),
        40 * 60
    );
}

/// A tracing writer that keeps the formatted log in memory, for checking what
/// the bridge's bus logger writes.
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

fn all_false() -> Vec<(&'static str, bool)> {
    vec![
        ("person", false),
        ("vehicle", false),
        ("animal", false),
        ("package", false),
    ]
}

/// Every command mapped in `reolink/store.rs` written to the router and read
/// back, no cgiserver.
#[tokio::test]
async fn store_round_trip() {
    common::sandbox::run("store_round_trip", Opts::default(), |ctx| async move {
        let (bus, _rx) = start_bus(&ctx.bus).await;

        // Apply Protect's changes through the bus Config, as the bridge does on
        // the camera, and read them back.
        let msgs = protect_msgs();
        for (f, p) in &msgs {
            let r = apply_msg(&bus, f, p)
                .await
                .unwrap_or_else(|e| panic!("{f}: {e:#}"));
            println!("bus {f}: set {:?}", r.set);
            assert!(!r.set.is_empty(), "{f}: nothing differed");
            assert!(r.failed.is_empty(), "{f}: REJECTED {:?}", r.failed);
        }
        let got = read_settings(&bus).await;
        assert_read_back(&got);
        // Again: everything already matches, so nothing is set.
        for (f, p) in &msgs {
            let r = apply_msg(&bus, f, p).await.unwrap();
            println!("bus {f} again: set {:?}", r.set);
            assert!(r.set.is_empty(), "{f} again: {:?}", r.set);
            assert!(r.failed.is_empty(), "{f} again: {:?}", r.failed);
        }

        let half = "1".repeat(2400) + &"0".repeat(2400);
        let sets = [
            (
                "Isp",
                json!({"dayNight":"Black&White","mirroring":1,"rotation":1,"antiFlicker":"60HZ"}),
            ),
            ("IrLights", json!({"state":"Off"})),
            (
                "Image",
                json!({"bright":179,"contrast":102,"saturation":153,"hue":128,"sharpen":77}),
            ),
            (
                "Osd",
                json!({"osdChannel":{"enable":1,"pos":"Lower Right"},
                       "osdTime":{"enable":0,"pos":"Bottom Center"},"watermark":0}),
            ),
            ("DevName", json!({"name":"Front Door"})),
            (
                "PowerLed",
                json!({"state":"On","eDoorbellLightState":"KeepOff"}),
            ),
            ("AudioCfg", json!({"volume":35,"visitorLoudspeaker":0})),
            (
                "Enc",
                json!({"audio":0,"mainStream":{"frameRate":15,"bitRate":5120},
                       "subStream":{"frameRate":10,"bitRate":256}}),
            ),
            (
                "MdAlarm",
                json!({
                    "useNewSens":1,
                    "newSens":{
                        "sensDef":11,
                        "sens":[
                            {"id":0,"enable":1,"beginHour":1,"beginMin":2,"endHour":3,
                             "endMin":4,"sensitivity":5,"priority":1},
                            {"id":1,"enable":1,"beginHour":3,"beginMin":4,"endHour":5,
                             "endMin":6,"sensitivity":7,"priority":2},
                            {"id":2,"enable":0,"beginHour":6,"beginMin":7,"endHour":8,
                             "endMin":9,"sensitivity":10,"priority":3},
                            {"id":3,"enable":1,"beginHour":9,"beginMin":10,"endHour":11,
                             "endMin":12,"sensitivity":13,"priority":4}
                        ]
                    },
                    "scope":{"table":half}
                }),
            ),
            (
                "AiAlarm",
                json!({"ai_type":"vehicle","sensitivity":33,"scope":{"area":half}}),
            ),
            ("NetPort", json!({"httpsPort":8443})),
            ("AutoUpgrade", json!({"enable":0})),
            ("Mask", json!({"enable":1,"area":[area(100,200)]})),
        ];
        let mut failed = Vec::new();
        for (key, v) in &sets {
            if let Err(e) = store::set(&bus, key, v).await {
                failed.push(format!("Set{key}: {e:#}"));
                continue;
            }
            let got = store::get(&bus, key, v)
                .await
                .unwrap_or_else(|e| panic!("Get{key}: {e:#}"));
            println!("{key}: {}", got[*key]);
            for p in store::leaf_paths(v) {
                let (want, have) = (store::pick(v, &p), store::pick(&got[*key], &p));
                if want != have {
                    failed.push(format!("{key}.{p}: wrote {want:?}, read {have:?}"));
                }
            }
        }
        assert!(failed.is_empty(), "{failed:#?}");

        // The privacy mask's two non-coordinate words per 24-byte slot are
        // layer and color; an active slot keeps them and an unused one is
        // cleared completely.
        let mut raw = vec![0u8; store::PRIVATE_MASK.len];
        raw[12..16].copy_from_slice(&3u32.to_le_bytes()); // slot 0 layer
        raw[32..36].copy_from_slice(&5u32.to_le_bytes()); // slot 0 color
        raw[36..40].copy_from_slice(&1u32.to_le_bytes()); // slot 1 layer
        raw[56..60].copy_from_slice(&2u32.to_le_bytes()); // slot 1 color
        store::write(&bus, &store::PRIVATE_MASK, raw).await.unwrap();
        store::set(&bus, "Mask", &json!({"enable":1,"area":[area(100,200)]}))
            .await
            .unwrap();
        let raw = store::read(&bus, &store::PRIVATE_MASK).await.unwrap();
        assert_eq!(u32::from_le_bytes(raw[12..16].try_into().unwrap()), 3);
        assert_eq!(u32::from_le_bytes(raw[32..36].try_into().unwrap()), 5);
        assert!(raw[36..60].iter().all(|&b| b == 0));

        // Device identity from DEV_NAME, DEV_INFO, SYS_VERSION and dvr.xml.
        let info = store::device_info(&bus).await.unwrap();
        println!("device info: {info:?}");
        assert_eq!(info.name, "Front Door");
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
        let devinfo = store::get(&bus, "DevInfo", &json!({})).await.unwrap();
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

            // Let the bus logger thread drain, then check the frames were
            // logged with the key redacted.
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
            use ringer::reolink::{chime, le};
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
            let get = |bus: ringer::reolink::bus::Bus| async move {
                store::get(&bus, "AiCfg", &json!({ "channel": 0 }))
                    .await
                    .expect("GetAiCfg")["AiCfg"]
                    .clone()
            };
            let before = get(bus.clone()).await;
            let base = before["detect_type"].as_u64().expect("detect_type") as u32;
            assert_eq!(base & 0x400000, 0, "animal off by default: {before}");
            println!("AiCfg before: {before}");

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
            let after = get(bus.clone()).await;
            let want = base | 0x400000;
            assert_eq!(after["detect_type"], want, "after enable: {after}");
            assert_eq!(want & !0x400000, base, "other detect_type bits kept");
            for k in [
                "smart_track",
                "ai_trace",
                "ai_trace_type",
                "run_pt",
                "bai_info",
            ] {
                assert_eq!(after[k], before[k], "AiCfg.{k} changed: {after}");
            }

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
            let after = get(bus.clone()).await;
            assert_eq!(after["detect_type"], base, "after disable: {after}");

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
                objects: all_false(),
                boxes: vec![]
            }
        );

        ctx.broadcast_state(8011, 1 << 18); // person
        assert_eq!(
            next_event(&mut rx).await,
            Event::Detect {
                motion: true,
                objects: vec![
                    ("person", true),
                    ("vehicle", false),
                    ("animal", false),
                    ("package", false),
                ],
                boxes: vec![]
            }
        );

        ctx.broadcast_state(8011, 0); // AI clear
        assert_eq!(
            next_event(&mut rx).await,
            Event::Detect {
                motion: true,
                objects: all_false(),
                boxes: vec![]
            }
        );

        ctx.broadcast_state(8005, 0); // motion off
        assert_eq!(
            next_event(&mut rx).await,
            Event::Detect {
                motion: false,
                objects: all_false(),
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
fn cgi_objects(v: &Value) -> Vec<(&'static str, bool)> {
    [
        ("people", "person"),
        ("vehicle", "vehicle"),
        ("dog_cat", "animal"),
        ("package", "package"),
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
                        objects: all_false(),
                        boxes: vec![]
                    }
                );
                wait_ai_state(&mut client, "cleared", |v| raw_matches(v, None)).await;

                let state = bit.map_or(0, |b| 1u32 << b);
                ctx.broadcast_state(8011, state);
                let expected = match bit {
                    Some(18) => vec![
                        ("person", true),
                        ("vehicle", false),
                        ("animal", false),
                        ("package", false),
                    ],
                    Some(19) => vec![
                        ("person", false),
                        ("vehicle", true),
                        ("animal", false),
                        ("package", false),
                    ],
                    Some(22) => vec![
                        ("person", false),
                        ("vehicle", false),
                        ("animal", true),
                        ("package", false),
                    ],
                    Some(24) => vec![
                        ("person", false),
                        ("vehicle", false),
                        ("animal", false),
                        ("package", true),
                    ],
                    _ => all_false(),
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
                    objects: all_false(),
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
                    objects: all_false(),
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
    let fw = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .join("firmware/fw");
    let pak = std::fs::read_dir(&fw).ok().and_then(|rd| {
        rd.filter_map(Result::ok)
            .map(|e| e.path())
            .find(|p| p.extension().is_some_and(|x| x == "pak"))
    });
    let Some(pak) = pak else {
        eprintln!("skipped: no firmware/fw/*.pak");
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
    let fw = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .join("firmware/fw");
    let pak = std::fs::read_dir(&fw).ok().and_then(|rd| {
        rd.filter_map(Result::ok)
            .map(|e| e.path())
            .find(|p| p.extension().is_some_and(|x| x == "pak"))
    });
    let Some(pak) = pak else {
        eprintln!("skipped: no firmware/fw/*.pak");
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
            bridge.adopt_port = common::free_tcp_port().await;
            bridge.discovery_port = common::free_udp_port().await;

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
            bridge.adopt_port = common::free_tcp_port().await;
            bridge.discovery_port = common::free_udp_port().await;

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
                        store::get(&bus, key, &json!({}))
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
            bridge.adopt_port = common::free_tcp_port().await;
            bridge.discovery_port = common::free_udp_port().await;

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
