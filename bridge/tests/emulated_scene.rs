//! End-to-end scene tests in the emulated camera (`firmware/qemu/boot.sh`):
//! boot the direct image with `--scene` (the two-frame CC0 person, vehicle,
//! dog, people and package sequences), adopt from a fake Protect, and check
//! what `device`'s 8011 records and Protect `EventSmartDetect` messages carry
//! (and that the vehicle's leave event follows when the detector drops it).
//! The dog scene enables animal detection through Protect's settings over the
//! bus (setting `ai.cfg` `detect_type` bit 22 at runtime) and checks the dog
//! reaches Protect; the package scene checks that package is neither
//! advertised nor reported by this firmware.
//!
//! Fails without what `require_emulator` checks. Ignored by default
//! because each test boots the emulator (~2 minutes).

mod common;

use common::emulator::{
    adopt_and_hello, build_bridge_image, pick_ports, prepare_flash, require_emulator,
    spawn_media_drain, start_video, test_dir, wait_bridge_ready, wait_log, Boot, Emu,
};
use common::{repo_dir, FakeProtect};
use serde_json::{json, Value};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

const BASE_CFG: &str = r#"name = "Emulated Scene Doorbell"
"#;

fn box_close(a: &[u32], b: [u32; 4], tolerance: u32) -> bool {
    a.len() == 4 && a.iter().zip(b).all(|(v, w)| v.abs_diff(w) <= tolerance)
}

fn detect_enter_matches(m: &Value, obj: &str) -> bool {
    m["functionName"] == "EventSmartDetect"
        && m["payload"]["edgeType"] == "enter"
        && m["payload"]["objectTypes"]
            .as_array()
            .is_some_and(|a| a.iter().any(|v| v == obj))
}

fn detect_leave_matches(m: &Value, obj: &str, tracker: u64) -> bool {
    m["functionName"] == "EventSmartDetect"
        && m["payload"]["edgeType"] == "leave"
        && m["payload"]["trackerIDAttrMap"]
            .get(tracker.to_string())
            .is_some_and(|a| a["objectType"] == obj)
}

/// Wait for an object's EventSmartDetect `enter`: the bridge only sends it on
/// a fresh detection, and under qemu the scene detector drops and re-detects
/// the object irregularly (gaps of up to ~30 s).
async fn recv_detect_enter(c: &mut common::Conn, obj: &str, timeout: Duration) -> Value {
    c.recv_where_timeout(&format!("a {obj} EventSmartDetect enter"), timeout, |m| {
        detect_enter_matches(m, obj)
    })
    .await
}

async fn recv_detect_leave(
    c: &mut common::Conn,
    obj: &str,
    tracker: u64,
    timeout: Duration,
) -> Value {
    c.recv_where_timeout(&format!("a {obj} EventSmartDetect leave"), timeout, |m| {
        detect_leave_matches(m, obj, tracker)
    })
    .await
}

fn object_coord(event: &Value, obj: &str) -> [u32; 4] {
    let descs = event["payload"]["descriptors"]
        .as_array()
        .expect("EventSmartDetect descriptors");
    let desc = descs
        .iter()
        .find(|d| d["objectType"] == obj)
        .unwrap_or_else(|| panic!("{obj} descriptor"));
    let coord: Vec<u32> = desc["coord"]
        .as_array()
        .expect("descriptor coord")
        .iter()
        .map(|v| v.as_u64().expect("coord number") as u32)
        .collect();
    assert_eq!(coord.len(), 4, "{obj} coord: {coord:?}");
    coord.try_into().unwrap()
}

/// A bridge `bus <- msg=8011` log line's payload, padded back to the full
/// 1320 bytes: the logger trims trailing zero bytes.
fn ai_line_data(line: &str) -> Option<Vec<u8>> {
    let (_, hex) = line.split_once("data=")?;
    let hex = hex.trim();
    if hex.len() % 2 != 0 {
        return None;
    }
    let mut bytes = Vec::with_capacity(hex.len() / 2);
    for i in (0..hex.len()).step_by(2) {
        bytes.push(u8::from_str_radix(hex.get(i..i + 2)?, 16).ok()?);
    }
    bytes.resize(1320, 0);
    Some(bytes)
}

/// Whether a bridge `bus <- msg=8011` log line has `bit` set in its state
/// word (little-endian at payload offset 4).
fn ai_line_has_state_bit(line: &str, bit: u32) -> bool {
    let Some(bytes) = ai_line_data(line) else {
        return false;
    };
    let state = u32::from_le_bytes(bytes[4..8].try_into().unwrap());
    state & (1 << bit) != 0
}

#[derive(Debug, Clone, Copy)]
struct AiRecord {
    x1: u16,
    y1: u16,
    x2: u16,
    y2: u16,
    score: u16,
    class: u16,
    state: u8,
}

struct AiBuffer {
    width: u16,
    height: u16,
    records: Vec<AiRecord>,
}

impl AiBuffer {
    fn active(&self) -> Vec<&AiRecord> {
        self.records.iter().filter(|r| r.state != 0).collect()
    }

    /// The record's box on Protect's 0..1000 scale (same rounding as
    /// `protect::event_msg`).
    fn protect_box(&self, r: &AiRecord) -> [u32; 4] {
        let w = self.width as f32;
        let h = self.height as f32;
        if w <= 0.0 || h <= 0.0 {
            return [0; 4];
        }
        let xmin = (r.x1.min(r.x2) as f32).clamp(0.0, w);
        let xmax = (r.x1.max(r.x2) as f32).clamp(0.0, w);
        let ymin = (r.y1.min(r.y2) as f32).clamp(0.0, h);
        let ymax = (r.y1.max(r.y2) as f32).clamp(0.0, h);
        let scale = |v: f32| (v.clamp(0.0, 1.0) * 1000.0).round() as u32;
        let x = scale(xmin / w).min(1000);
        let y = scale(ymin / h).min(1000);
        let bw = scale((xmax - xmin) / w).min(1000 - x);
        let bh = scale((ymax - ymin) / h).min(1000 - y);
        [x, y, bw, bh]
    }
}

/// The 256-byte per-type AI buffer at `offset` in a `msg=8011` payload.
fn ai_buffer(line: &str, offset: usize) -> Option<AiBuffer> {
    let data = ai_line_data(line)?;
    let buf = data.get(offset..offset + 256)?;
    let u16_at = |at: usize| u16::from_le_bytes([buf[at], buf[at + 1]]);
    let width = u16_at(0);
    let height = u16_at(2);
    let count = u32::from_le_bytes(buf[24..28].try_into().ok()?) as usize;
    let mut records = Vec::new();
    for i in 0..count.min(16) {
        let r = &buf[28 + i * 14..28 + (i + 1) * 14];
        let g = |at: usize| u16::from_le_bytes([r[at], r[at + 1]]);
        records.push(AiRecord {
            x1: g(0),
            y1: g(2),
            x2: g(4),
            y2: g(6),
            score: g(8),
            class: g(10),
            state: r[12],
        });
    }
    Some(AiBuffer {
        width,
        height,
        records,
    })
}

fn ai_lines(log: &str) -> Vec<&str> {
    log.lines().filter(|l| l.contains("msg=8011")).collect()
}

async fn start_scene(dir: &Path, pak: &Path, scene: &Path) -> (Emu, common::Conn, Value) {
    prepare_flash(dir, pak);
    let ports = pick_ports();
    let emu = Emu::boot(
        dir,
        pak,
        ports,
        Boot {
            net: true,
            scene: Some(scene),
            ..Boot::default()
        },
    );
    wait_bridge_ready(&emu);
    // Connect Protect before waiting for the scene object: the bridge only
    // sends EventSmartDetect `enter` on a fresh detection, so an enter that
    // happened before the session connected would be lost until the object
    // leaves and re-enters.
    let protect = FakeProtect::bind().await;
    let (_mac, c, hello, _agreement) = adopt_and_hello(ports, &protect).await;
    (emu, c, hello)
}

/// `x1, y1, x2, y2` in the 544x416 AI frame of the person in the two pictures
/// of scenes/person.
const FRAME_PERSON: [[u32; 4]; 2] = [[190, 60, 427, 364], [41, 60, 278, 364]];

const FRAME_BOXES_LOG: &str = "/mnt/tmp/ai-boxes.log";
const FRAME_BOXES_SECS: u64 = 60;

/// `obj`'s boxes in what `ringer ai-boxes` printed.
fn frame_boxes(log: &str, obj: &str) -> Vec<Vec<u32>> {
    log.lines()
        .filter_map(|l| l.split_once("AI boxes [")?.1.split_once(']'))
        .flat_map(|(boxes, _)| boxes.split("; "))
        .filter_map(|b| b.strip_prefix(obj)?.trim_start().split(' ').next())
        .map(|b| b.split([',', '-']).filter_map(|v| v.parse().ok()).collect())
        .collect()
}

fn scene_dir(repo: &Path, name: &str) -> PathBuf {
    repo.join("firmware/qemu/scenes").join(name)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
#[ignore = "boots the emulated camera; takes ~2 minutes (run with --ignored)"]
async fn emulated_scene_person_reaches_protect() {
    require_emulator();
    let _ = ringer::protect::tls::ring_provider().install_default();
    let repo = repo_dir();
    let (dir, _cleanup) = test_dir();
    let pak_direct = build_bridge_image(&dir, BASE_CFG);
    let scene = scene_dir(&repo, "person");
    let (emu, mut c, _hello) = start_scene(&dir, &pak_direct, &scene).await;

    let event = recv_detect_enter(&mut c, "person", Duration::from_secs(180)).await;
    let coord = object_coord(&event, "person");

    // The detector's box in the 544x416 AI frame is (190,60)-(427,364) for
    // scenes/person/0.jpg; 1.jpg shifts it 350 px left in the 1280-wide
    // picture, i.e. 350*544/1280 = 148.75 px, to (41,60)-(278,364).
    // On Protect's 0..1000 scale those are [349,144,436,731] and
    // [76,144,436,731]; the emulated tracker allows a few pixels of slack.
    let expected = [[349, 144, 436, 731], [76, 144, 436, 731]];
    assert!(
        expected.iter().any(|&e| box_close(&coord, e, 50)),
        "Protect box {coord:?} is not near the person in either scene frame ({expected:?})"
    );
    println!("emulated scene person box on Protect: {coord:?}");

    // The main stream's frame headers carry the same boxes, and follow the
    // person between the two pictures.
    // Only the lines needed are fetched: with the AI running the emulated
    // camera takes longer to send the whole log than `Emu::ssh` waits.
    emu.ssh_async(&format!(
        "/usr/bin/ringer ai-boxes {FRAME_BOXES_SECS} > {FRAME_BOXES_LOG} 2>&1 < /dev/null &"
    ))
    .await
    .expect("starting ringer ai-boxes");
    let deadline = Instant::now() + Duration::from_secs(FRAME_BOXES_SECS + 90);
    let log = loop {
        tokio::time::sleep(Duration::from_secs(3)).await;
        let log = emu
            .ssh_async(&format!("cat {FRAME_BOXES_LOG}"))
            .await
            .unwrap_or_default();
        if log.contains(" done frames=") {
            break log;
        }
        assert!(Instant::now() < deadline, "ringer ai-boxes: {log:?}");
    };
    println!("{log}");
    let bus = emu
        .ssh_async("grep msg=8011 /mnt/tmp/ringer/current | tail -n 20")
        .await;
    println!("{}", bus.unwrap_or_default());
    let boxes = frame_boxes(&log, "Person");
    for e in FRAME_PERSON {
        assert!(
            boxes.iter().any(|b| box_close(b, e, 25)),
            "no frame header box near {e:?}: {boxes:?}"
        );
    }

    // With the main stream read, they move the person in Protect too.
    let media = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let media_port = media.local_addr().unwrap().port();
    spawn_media_drain(media);
    start_video(&mut c, media_port, "scene-person").await;
    for e in expected {
        let m = c
            .recv_where_timeout(
                &format!("the person moving to {e:?} with the detector's score"),
                Duration::from_secs(120),
                |m| {
                    let d = &m["payload"]["descriptors"][0];
                    let coord: Vec<u32> =
                        serde_json::from_value(d["coord"].clone()).unwrap_or_default();
                    m["functionName"] == "EventSmartDetect"
                        && m["payload"]["edgeType"] == "moving"
                        && d["confidenceLevel"].as_u64().is_some_and(|s| s > 90)
                        && box_close(&coord, e, 50)
                },
            )
            .await;
        println!("moving: {}", m["payload"]["descriptors"][0]);
    }

    emu.stop();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
#[ignore = "boots the emulated camera; takes ~2 minutes (run with --ignored)"]
async fn emulated_scene_vehicle_reaches_protect_and_leaves() {
    require_emulator();
    let _ = ringer::protect::tls::ring_provider().install_default();
    let repo = repo_dir();
    let (dir, _cleanup) = test_dir();
    let pak_direct = build_bridge_image(&dir, BASE_CFG);
    let scene = scene_dir(&repo, "vehicle");
    let (emu, mut c, hello) = start_scene(&dir, &pak_direct, &scene).await;
    let smart = hello["payload"]["features"]["smartDetect"]
        .as_array()
        .expect("hello smartDetect");
    assert!(
        smart.iter().any(|v| v == "vehicle"),
        "doorbell did not advertise vehicle: {smart:?}"
    );

    let event = recv_detect_enter(&mut c, "vehicle", Duration::from_secs(180)).await;
    let coord = object_coord(&event, "vehicle");
    // The vehicle detector's active record in the 544x416 AI frame is
    // (0,150)-(241,271) for scenes/vehicle/0.jpg and (124,151)-(411,272) for
    // 1.jpg (the 400 px left shift in the 1280-wide picture). On Protect's
    // 0..1000 x,y,w,h scale those are [0,361,443,291] and [228,363,528,291].
    let expected = [[0, 361, 443, 291], [228, 363, 528, 291]];
    assert!(
        expected.iter().any(|&e| box_close(&coord, e, 50)),
        "Protect box {coord:?} is not near the vehicle in either scene frame ({expected:?})"
    );
    println!("emulated scene vehicle box on Protect: {coord:?}");

    let desc = event["payload"]["descriptors"]
        .as_array()
        .expect("vehicle descriptors")
        .iter()
        .find(|d| d["objectType"] == "vehicle")
        .expect("vehicle descriptor");
    let tracker = desc["trackerID"].as_u64().expect("vehicle trackerID");
    let leave = recv_detect_leave(&mut c, "vehicle", tracker, Duration::from_secs(180)).await;
    let snap = &leave["payload"]["smartDetectSnapshots"][0];
    assert_eq!(snap["smartDetectSnapshotType"], "vehicle");
    assert_eq!(snap["trackerID"], tracker);
    let leave_coord: Vec<u32> = snap["coord"]
        .as_array()
        .expect("leave snapshot coord")
        .iter()
        .map(|v| v.as_u64().expect("coord number") as u32)
        .collect();
    assert!(
        expected.iter().any(|&e| box_close(&leave_coord, e, 50)),
        "leave snapshot box {leave_coord:?} is not near the vehicle ({expected:?})"
    );
    println!("emulated scene vehicle leave on Protect: {leave_coord:?}");

    emu.stop();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
#[ignore = "boots the emulated camera; takes ~2 minutes (run with --ignored)"]
async fn emulated_scene_dog_reaches_protect_when_animal_enabled() {
    require_emulator();
    let _ = ringer::protect::tls::ring_provider().install_default();
    let repo = repo_dir();
    let (dir, _cleanup) = test_dir();
    let pak_direct = build_bridge_image(&dir, BASE_CFG);
    let scene = scene_dir(&repo, "dog");
    let (emu, mut c, hello) = start_scene(&dir, &pak_direct, &scene).await;
    let smart = hello["payload"]["features"]["smartDetect"]
        .as_array()
        .expect("hello smartDetect");
    assert!(
        smart.iter().any(|v| v == "animal"),
        "doorbell did not advertise animal: {smart:?}"
    );

    // Enable animal detection as Protect does: a ChangeSmartDetectSettings
    // with an animal zone. The bridge sets `ai.cfg` `detect_type` bit 22 over
    // the bus (MSG_CFG_AI_SET 2126 -> router -> 2128 -> device), no reboot.
    let full = json!([0, 0, 1000, 0, 1000, 1000, 0, 1000]);
    let _ = c
        .request(
            "ChangeSmartDetectSettings",
            json!({
                "zones": {"1": {"coord": full, "sensitivity": 50,
                    "objectTypes": ["animal"]}},
                "excludeZones": {}
            }),
        )
        .await;
    let log = wait_log(
        &emu,
        "animal detection enabled over the bus",
        Duration::from_secs(30),
        |l| l.contains("reolink: set AI_CFG detect_type 4980736"),
    );
    println!(
        "{}",
        log.lines()
            .find(|l| l.contains("reolink: set AI_CFG detect_type"))
            .unwrap_or("")
    );

    let event = recv_detect_enter(&mut c, "animal", Duration::from_secs(180)).await;
    let coord = object_coord(&event, "animal");
    // The dog detector's record in the 544x416 AI frame is (0,58)-(254,357)
    // for scenes/dog/1.jpg (clipped at the left edge after the 400 px left
    // shift); in frame 0 the same dog is 400*544/1280 = 170 px further right,
    // around (132,58)-(424,357). On Protect's 0..1000 scale those are
    // [0,139,467,719] and [243,139,537,719].
    let expected = [[0, 139, 467, 719], [243, 139, 537, 719]];
    assert!(
        expected.iter().any(|&e| box_close(&coord, e, 80)),
        "Protect box {coord:?} is not near the dog in either scene frame ({expected:?})"
    );
    println!("emulated scene dog box on Protect: {coord:?}");

    // Also check the 8011 dog/cat state bit (22) and its @528 record.
    let deadline = Instant::now() + Duration::from_secs(10);
    let mut records: Vec<([u32; 4], u16, u16)> = Vec::new();
    loop {
        let log = emu.bridge_log();
        records.clear();
        for line in ai_lines(&log) {
            if !ai_line_has_state_bit(line, 22) {
                continue;
            }
            if let Some(buf) = ai_buffer(line, 528) {
                for r in buf.active() {
                    records.push((buf.protect_box(r), r.score, r.class));
                }
            }
        }
        let near_dog = records
            .iter()
            .any(|(b, _, _)| expected.iter().any(|&e| box_close(b, e, 80)));
        if near_dog || Instant::now() >= deadline {
            break;
        }
        std::thread::sleep(Duration::from_millis(200));
    }
    assert!(
        records
            .iter()
            .any(|(b, _, _)| expected.iter().any(|&e| box_close(b, e, 80))),
        "no 8011 state bit 22 with an active @528 record near the dog: {records:?}"
    );
    assert!(
        records.iter().any(|(b, _, _)| box_close(&coord, *b, 10)),
        "Protect animal box {coord:?} is not one of the 8011 @528 active records {records:?}"
    );
    println!("emulated scene dog 8011 records: {records:?}");

    emu.stop();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
#[ignore = "boots the emulated camera; takes ~2 minutes (run with --ignored)"]
async fn emulated_scene_people_reaches_protect_with_multiple_records() {
    require_emulator();
    let _ = ringer::protect::tls::ring_provider().install_default();
    let repo = repo_dir();
    let (dir, _cleanup) = test_dir();
    let pak_direct = build_bridge_image(&dir, BASE_CFG);
    let scene = scene_dir(&repo, "people");
    let (emu, mut c, hello) = start_scene(&dir, &pak_direct, &scene).await;
    let smart = hello["payload"]["features"]["smartDetect"]
        .as_array()
        .expect("hello smartDetect");
    assert!(
        smart.iter().any(|v| v == "person"),
        "doorbell did not advertise person: {smart:?}"
    );

    let event = recv_detect_enter(&mut c, "person", Duration::from_secs(180)).await;
    let coord = object_coord(&event, "person");

    // The people scene has multiple people in frame; 8011 @16 carries more
    // than one active record. Protect gets one person descriptor (the largest
    // active box).
    let deadline = Instant::now() + Duration::from_secs(10);
    let mut max_active = 0;
    let mut boxes = Vec::new();
    loop {
        let log = emu.bridge_log();
        boxes.clear();
        for line in ai_lines(&log) {
            if !ai_line_has_state_bit(line, 18) {
                continue;
            }
            if let Some(buf) = ai_buffer(line, 16) {
                let active = buf.active();
                max_active = max_active.max(active.len());
                for r in active {
                    boxes.push(buf.protect_box(r));
                }
            }
        }
        if max_active >= 2 || Instant::now() >= deadline {
            break;
        }
        std::thread::sleep(Duration::from_millis(200));
    }
    assert!(
        max_active >= 2,
        "people scene never had two active @16 person records (max {max_active}); 8011 lines: {:?}",
        ai_lines(&emu.bridge_log())
    );
    assert!(
        boxes.iter().any(|&b| box_close(&coord, b, 10)),
        "Protect person box {coord:?} is not one of the 8011 @16 active records {boxes:?}"
    );
    println!("emulated scene people: {max_active} active @16 records, Protect box {coord:?}");

    emu.stop();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
#[ignore = "boots the emulated camera; takes ~2 minutes (run with --ignored)"]
async fn emulated_scene_package_not_advertised_or_detected() {
    require_emulator();
    let _ = ringer::protect::tls::ring_provider().install_default();
    let repo = repo_dir();
    let (dir, _cleanup) = test_dir();
    let pak_direct = build_bridge_image(&dir, BASE_CFG);
    let scene = scene_dir(&repo, "package");
    let (emu, mut c, hello) = start_scene(&dir, &pak_direct, &scene).await;
    let smart = hello["payload"]["features"]["smartDetect"]
        .as_array()
        .expect("hello smartDetect");
    assert!(
        !smart.iter().any(|v| v == "package"),
        "doorbell advertised package even though dvr.xml ai_type=23 lacks bit 64: {smart:?}"
    );

    // The model detects the package as class 6, but dvr.xml ai_type="23"
    // lacks the package bit (64), so device's FUN_00027930 drops type 5 and
    // Protect never gets a package event or an 8011 state bit 24/@1040 record.
    let deadline = Instant::now() + Duration::from_secs(60);
    loop {
        let remain = deadline.saturating_duration_since(Instant::now());
        if remain.is_zero() {
            break;
        }
        if let Ok(m) = tokio::time::timeout(
            remain.min(Duration::from_secs(5)),
            c.recv_where("any EventSmartDetect", |m| {
                m["functionName"] == "EventSmartDetect"
            }),
        )
        .await
        {
            let is_package = m["payload"]["edgeType"] == "packageDetected"
                || m["payload"]["objectTypes"]
                    .as_array()
                    .is_some_and(|a| a.iter().any(|v| v == "package"));
            assert!(
                !is_package,
                "package scene produced a package EventSmartDetect: {m}"
            );
        }
    }
    let log = emu.bridge_log();
    let ai = ai_lines(&log);
    assert!(
        !ai.iter().any(|l| ai_line_has_state_bit(l, 24)),
        "package scene produced an 8011 package state bit: {ai:?}"
    );
    for line in &ai {
        if let Some(buf) = ai_buffer(line, 1040) {
            assert!(
                buf.active().is_empty(),
                "package scene produced active @1040 package records: {:?}",
                buf.active()
            );
        }
    }
    println!(
        "package scene: not advertised; no package EventSmartDetect in 60 s; {} 8011 frame(s), no package bit 24 or @1040 record",
        ai.len()
    );

    emu.stop();
}
