//! Protect's settings messages, as the camera's settings.
//!
//! Protect is the source of truth: it re-sends its settings at every connect,
//! in bursts of partial messages. [`Settings::submit`] takes each message; the
//! applier task ([`Settings::spawn`]) waits for a burst to end, merges it per
//! function, turns it into [`Change`]s ([`changes`]) and hands them to the
//! camera one at a time, so replies to Protect never wait for the camera. Only
//! the keys a message names act. This module also keeps what Protect itself
//! last set, for the replies that must carry it back.

use crate::camera::settings::{
    Change, Corner, DetectZone, Encoding, Image, IrMode, MotionZone, Overlay, Polygon, Sound,
    StreamEncoding,
};
use crate::camera::Camera;
use serde_json::{json, Map, Value};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::Duration;
use tokio::sync::mpsc;

/// Wait this long after the last message before applying: Protect sends a
/// burst of partial messages at connect.
const COALESCE: Duration = Duration::from_millis(500);

/// The speaker volume restored when Protect enables the speaker without
/// naming one, before it has sent any.
const SPEAKER_VOLUME: u8 = 100;

/// The Protect messages that carry settings.
const FUNCS: [&str; 7] = [
    "ChangeIspSettings",
    "ChangeOsdSettings",
    "ChangeSoundLedSettings",
    "ChangeDeviceSettings",
    "ChangeVideoSettings",
    "ChangeSmartMotionSettings",
    "ChangeSmartDetectSettings",
];

/// What Protect itself last set, where a reply must carry it back.
#[derive(Default)]
struct Sent {
    /// ChangeIspSettings fields; they win over the camera's own values (it may
    /// read back another, e.g. irLedMode autoFilterOnly as "off").
    isp: Map<String, Value>,
    /// `audio.volume` from ChangeVideoSettings.
    audio_volume: Option<u64>,
    speaker_volume: Option<u8>,
}

/// What Protect set and the applier that applies it. Clones share it.
#[derive(Clone)]
pub struct Settings(Arc<Inner>);

/// Settings messages queued for the applier before new ones are dropped.
/// Protect re-sends its settings at every connect.
const SETTINGS_QUEUE: usize = 64;

struct Inner {
    sent: Mutex<Sent>,
    /// Sender to the applier; set once [`Settings::spawn`] starts it.
    tx: OnceLock<mpsc::Sender<(String, Value)>>,
}

impl Default for Settings {
    fn default() -> Self {
        Settings(Arc::new(Inner {
            sent: Mutex::new(Sent::default()),
            tx: OnceLock::new(),
        }))
    }
}

impl Settings {
    /// Start the applier for `cam`. Call once, when the camera applies settings.
    /// `objects` are the smart-detect types Protect was told
    /// ([`super::hello::smart_types`]); settings for any other are ignored.
    pub fn spawn<C: Camera>(&self, cam: Arc<C>, objects: Vec<&'static str>) {
        let (tx, rx) = mpsc::channel(SETTINGS_QUEUE);
        if self.0.tx.set(tx).is_err() {
            return;
        }
        tokio::spawn(run(self.clone(), rx, cam, objects));
        tracing::info!("applying Protect's settings to the camera");
    }

    /// Take a Protect message (a no-op without an applier, or for other
    /// functions). Returns at once.
    pub fn submit(&self, func: &str, payload: &Value) {
        let Some(tx) = self.0.tx.get() else { return };
        if !FUNCS.contains(&func) {
            return;
        }
        {
            let mut s = self.0.sent.lock().unwrap();
            match func {
                "ChangeIspSettings" => {
                    if let Some(o) = payload.as_object() {
                        s.isp.extend(o.clone());
                    }
                }
                "ChangeVideoSettings" => {
                    if let Some(a) = payload["audio"]["volume"].as_u64() {
                        s.audio_volume = Some(a);
                    }
                }
                "ChangeSoundLedSettings" => {
                    if let Some(v) = payload["speakerVolume"].as_i64() {
                        s.speaker_volume = Some(v.clamp(0, 100) as u8);
                    }
                }
                _ => {}
            }
        }
        if tx.try_send((func.to_string(), payload.clone())).is_err() {
            tracing::warn!(
                func,
                "settings queue full; dropping change (Protect resends at connect)"
            );
        }
    }

    /// The ChangeIspSettings reply: `base` (the fixed defaults), the camera's
    /// values (`cam`), what Protect last set, then the request's own fields.
    /// Without an applier it is `base` as is.
    pub fn isp_reply(&self, base: Value, cam: &Image, request: &Value) -> Value {
        if self.0.tx.get().is_none() {
            return base;
        }
        merge_isp(base, cam, &self.0.sent.lock().unwrap().isp, request)
    }

    /// The `audio.volume` ChangeVideoSettings reports. Protect reads it once at
    /// adoption as the mic volume, so it stays 100 unless
    /// Protect itself set another.
    pub fn mic_volume(&self) -> u64 {
        if self.0.tx.get().is_none() {
            return 100;
        }
        self.0.sent.lock().unwrap().audio_volume.unwrap_or(100)
    }
}

fn merge_isp(base: Value, cam: &Image, sent: &Map<String, Value>, request: &Value) -> Value {
    let mut out = base;
    if let Some(o) = out.as_object_mut() {
        o.extend(isp_fields(cam));
        o.extend(sent.clone());
        if let Some(r) = request.as_object() {
            o.extend(r.clone());
        }
    }
    out
}

/// `img` as ChangeIspSettings fields.
fn isp_fields(img: &Image) -> Map<String, Value> {
    let mut m = Map::new();
    let levels = [
        ("brightness", img.brightness),
        ("contrast", img.contrast),
        ("saturation", img.saturation),
        ("sharpness", img.sharpness),
    ];
    for (k, v) in levels {
        if let Some(v) = v {
            m.insert(k.into(), json!(v));
        }
    }
    for (k, v) in [("flip", img.flip), ("mirror", img.mirror)] {
        if let Some(v) = v {
            m.insert(k.into(), json!(u8::from(v)));
        }
    }
    if let Some(ir) = img.ir {
        let mode = match ir {
            IrMode::Auto => "auto",
            IrMode::On => "on",
            IrMode::Off => "off",
            IrMode::FilterOnly => "autoFilterOnly",
        };
        m.insert("irLedMode".into(), json!(mode));
    }
    if let Some(v) = img.ir_threshold {
        m.insert("icrCustomValue".into(), json!(v));
    }
    m
}

/// Merge a later message of the same function into a pending one. Partial
/// payloads add keys; ChangeVideoSettings (one stream per message) and
/// ChangeOsdSettings merge nested objects too.
fn merge_payload(func: &str, dst: &mut Value, src: &Value) {
    fn deep(dst: &mut Value, src: &Value) {
        match (dst.as_object_mut(), src.as_object()) {
            (Some(d), Some(s)) => {
                for (k, v) in s {
                    deep(d.entry(k.clone()).or_insert(Value::Null), v);
                }
            }
            _ => *dst = src.clone(),
        }
    }
    let nested = matches!(func, "ChangeVideoSettings" | "ChangeOsdSettings");
    match (dst.as_object_mut(), src.as_object()) {
        (Some(d), Some(s)) => {
            for (k, v) in s {
                if nested {
                    deep(d.entry(k.clone()).or_insert(Value::Null), v);
                } else {
                    d.insert(k.clone(), v.clone());
                }
            }
        }
        _ => *dst = src.clone(),
    }
}

async fn run<C: Camera>(
    settings: Settings,
    mut rx: mpsc::Receiver<(String, Value)>,
    cam: Arc<C>,
    objects: Vec<&'static str>,
) {
    while let Some((func, payload)) = rx.recv().await {
        let mut pending = vec![(func, payload)];
        while let Ok(Some((f, p))) = tokio::time::timeout(COALESCE, rx.recv()).await {
            match pending.iter_mut().find(|(pf, _)| *pf == f) {
                Some((_, pp)) => merge_payload(&f, pp, &p),
                None => pending.push((f, p)),
            }
        }
        let restore = settings
            .0
            .sent
            .lock()
            .unwrap()
            .speaker_volume
            .unwrap_or(SPEAKER_VOLUME);
        for (func, payload) in pending {
            for c in changes_with_objects(&func, &payload, restore, &objects) {
                // Retried with Protect's next message (it re-sends at connect).
                if let Err(e) = cam.apply(c).await {
                    tracing::warn!("{func}: {e:#}");
                }
            }
        }
    }
}

/// The changes one (merged) message asks for. `speaker_restore` is the
/// speaker volume for "speaker on" without a volume.
pub fn changes(func: &str, p: &Value, speaker_restore: u8) -> Vec<Change> {
    match func {
        "ChangeIspSettings" => [
            image(p).map(Change::Image),
            masks(p).map(Change::PrivacyMasks),
        ]
        .into_iter()
        .flatten()
        .collect(),
        "ChangeOsdSettings" => overlay(p).map(Change::Overlay).into_iter().collect(),
        "ChangeSoundLedSettings" => sound(p, speaker_restore)
            .map(Change::Sound)
            .into_iter()
            .collect(),
        "ChangeDeviceSettings" => name(p).map(Change::Name).into_iter().collect(),
        "ChangeVideoSettings" => encoding(p).map(Change::Encoding).into_iter().collect(),
        "ChangeSmartMotionSettings" => motion_zones(p)
            .map(Change::MotionZones)
            .into_iter()
            .collect(),
        "ChangeSmartDetectSettings" => {
            let (zones, exclude) = detect_zones(p);
            vec![Change::DetectZones { zones, exclude }]
        }
        _ => Vec::new(),
    }
}

/// Like [`changes`], with the camera's advertised object types: object types
/// in `ChangeSmartDetectSettings` that the camera wasn't advertised for are
/// dropped, and zones left with none are ignored. A message with no
/// advertised types left produces no change.
pub fn changes_with_objects(
    func: &str,
    p: &Value,
    speaker_restore: u8,
    objects: &[&'static str],
) -> Vec<Change> {
    let mut out = changes(func, p, speaker_restore);
    if func == "ChangeSmartDetectSettings" {
        for c in &mut out {
            if let Change::DetectZones { zones, .. } = c {
                for z in zones.iter_mut() {
                    z.objects.retain(|o| objects.iter().any(|t| *t == o));
                }
                zones.retain(|z| !z.objects.is_empty());
            }
        }
        out.retain(|c| !matches!(c, Change::DetectZones { zones, .. } if zones.is_empty()));
    }
    out
}

/// 0/1 or a bool, as a bool.
fn flag(v: &Value) -> Option<bool> {
    v.as_bool().or_else(|| v.as_i64().map(|n| n != 0))
}

/// A 0..100 level.
fn level(v: &Value) -> Option<u8> {
    v.as_f64().map(|v| v.round().clamp(0.0, 100.0) as u8)
}

/// ChangeIspSettings: the picture, if it names any of it. Protect 7.4's
/// Night Vision sends `irLedMode` `auto`/`manual` plus `irLedLevel` (0 means
/// no LEDs): auto with LEDs is Auto, auto without LEDs is FilterOnly, manual
/// with a nonzero level is Always On, and manual with level 0 is Always Off.
/// `on` and `autoFilterOnly` are accepted too; other modes are Off.
pub fn image(p: &Value) -> Option<Image> {
    let led_level = p["irLedLevel"].as_i64();
    let threshold = p["icrCustomValue"].as_i64().map(|v| v.clamp(0, 10) as u8);
    let img = Image {
        brightness: level(&p["brightness"]),
        contrast: level(&p["contrast"]),
        saturation: level(&p["saturation"]),
        sharpness: level(&p["sharpness"]),
        flip: flag(&p["flip"]),
        mirror: flag(&p["mirror"]),
        ir: p["irLedMode"].as_str().map(|m| match m {
            "auto" if led_level == Some(0) => IrMode::FilterOnly,
            "auto" => IrMode::Auto,
            "on" => IrMode::On,
            "manual" if led_level.unwrap_or(0) > 0 => IrMode::On,
            "manual" => IrMode::Off,
            "autoFilterOnly" => IrMode::FilterOnly,
            _ => IrMode::Off,
        }),
        ir_threshold: threshold,
    };
    (img != Image::default()).then_some(img)
}

/// A zone's polygon: `coord` is x0,y0,x1,y1,... on 0..1000 (y down). Empty
/// when it has fewer than 3 points.
fn polygon(z: &Value) -> Polygon {
    let pts: Polygon = z["coord"]
        .as_array()
        .map(|c| {
            c.as_chunks::<2>()
                .0
                .iter()
                .filter_map(|c| Some((c[0].as_f64()?, c[1].as_f64()?)))
                .collect()
        })
        .unwrap_or_default();
    if pts.len() >= 3 {
        pts
    } else {
        Vec::new()
    }
}

/// The zone objects under `key` ("zones", "excludeZones", "masks"), in
/// zone-id order (non-zone keys such as "color" are not objects with a
/// `coord` and drop out where it matters).
fn zones<'p>(p: &'p Value, key: &str) -> Vec<&'p Value> {
    let mut z: Vec<(i64, &Value)> = p[key]
        .as_object()
        .map(|m| {
            m.iter()
                .filter(|(_, z)| z.is_object())
                .map(|(id, z)| (id.parse().unwrap_or(i64::MAX), z))
                .collect()
        })
        .unwrap_or_default();
    z.sort_by_key(|(id, _)| *id);
    z.into_iter().map(|(_, z)| z).collect()
}

/// ChangeIspSettings `masks`: every mask polygon, in zone-id order. `{"0":
/// null}` is no masks; no `masks` is no change.
pub fn masks(p: &Value) -> Option<Vec<Polygon>> {
    p["masks"].as_object()?;
    Some(
        zones(p, "masks")
            .into_iter()
            .map(polygon)
            .filter(|m| !m.is_empty())
            .collect(),
    )
}

/// ChangeOsdSettings `_1` (video1, the one the camera draws on): enableDate,
/// a tag (the name on; empty = off), enableLogo, overlayLocation.
pub fn overlay(p: &Value) -> Option<Overlay> {
    let s = p["_1"].as_object()?;
    Some(Overlay {
        date: s.get("enableDate").and_then(flag),
        name: s.get("tag").and_then(Value::as_str).map(|t| !t.is_empty()),
        logo: s.get("enableLogo").and_then(flag),
        position: match p["overlayLocation"].as_str() {
            Some("topLeft") => Some(Corner::TopLeft),
            Some("topRight") => Some(Corner::TopRight),
            Some("bottomLeft") => Some(Corner::BottomLeft),
            Some("bottomRight") => Some(Corner::BottomRight),
            _ => None,
        },
    })
}

/// ChangeSoundLedSettings (arrives in parts): ledFaceEnabled; the speaker
/// volume (speakerEnabled 0 -> 0; enabled again without a volume ->
/// `restore`, the last one Protect sent); ringVolume 0 -> no chime.
pub fn sound(p: &Value, restore: u8) -> Option<Sound> {
    let enabled = flag(&p["speakerEnabled"]);
    let speaker_volume = if enabled == Some(false) {
        Some(0)
    } else if let Some(v) = p["speakerVolume"].as_i64() {
        Some(v.clamp(0, 100) as u8)
    } else {
        enabled.map(|_| restore)
    };
    let s = Sound {
        status_light: flag(&p["ledFaceEnabled"]),
        speaker_volume,
        chime: p["ringVolume"].as_i64().map(|v| v > 0),
    };
    (s != Sound::default()).then_some(s)
}

/// ChangeDeviceSettings name (the timezone is not the camera's business).
pub fn name(p: &Value) -> Option<String> {
    p["name"].as_str().map(String::from)
}

/// ChangeVideoSettings: video1 and video2's fps and bitRateVbrMax (null =
/// auto = leave), and `audio.volume` 0 -> no audio in the streams.
pub fn encoding(p: &Value) -> Option<Encoding> {
    let stream = |k: &str| StreamEncoding {
        fps: p["video"][k]["fps"].as_u64().map(|v| v as u32),
        max_bitrate: p["video"][k]["bitRateVbrMax"].as_u64().map(|v| v as u32),
    };
    let e = Encoding {
        high: stream("video1"),
        medium: stream("video2"),
        audio: p["audio"]["volume"].as_i64().map(|v| v > 0),
    };
    (e != Encoding::default()).then_some(e)
}

/// ChangeSmartMotionSettings zones, with their `level`. No zones: no change
/// (`enable` is ignored).
pub fn motion_zones(p: &Value) -> Option<Vec<MotionZone>> {
    let z: Vec<_> = zones(p, "zones")
        .into_iter()
        .map(|z| MotionZone {
            area: polygon(z),
            sensitivity: z["level"].as_f64(),
        })
        .collect();
    z.iter().any(|z| !z.area.is_empty()).then_some(z)
}

/// ChangeSmartDetectSettings zones (with their object types and
/// sensitivity) and exclusion zones.
pub fn detect_zones(p: &Value) -> (Vec<DetectZone>, Vec<Polygon>) {
    let zs = zones(p, "zones")
        .into_iter()
        .map(|z| DetectZone {
            area: polygon(z),
            sensitivity: z["sensitivity"].as_f64(),
            objects: z["objectTypes"]
                .as_array()
                .map(|t| {
                    t.iter()
                        .filter_map(|t| t.as_str().map(String::from))
                        .collect()
                })
                .unwrap_or_default(),
        })
        .collect();
    let ex = zones(p, "excludeZones")
        .into_iter()
        .map(polygon)
        .filter(|z| !z.is_empty())
        .collect();
    (zs, ex)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn payload_merging() {
        let mut d = json!({"ledFaceEnabled":1});
        merge_payload(
            "ChangeSoundLedSettings",
            &mut d,
            &json!({"speakerVolume":9}),
        );
        assert_eq!(d, json!({"ledFaceEnabled":1,"speakerVolume":9}));
        let mut d = json!({"video":{"video1":{"fps":15}}});
        merge_payload(
            "ChangeVideoSettings",
            &mut d,
            &json!({"video":{"video2":{"fps":10}},"audio":{"volume":0}}),
        );
        assert_eq!(
            d,
            json!({"video":{"video1":{"fps":15},"video2":{"fps":10}},"audio":{"volume":0}})
        );
    }

    #[test]
    fn replies_without_an_applier_are_the_defaults() {
        let settings = Settings::default();
        let base = json!({"brightness":50});
        let cam = Image {
            brightness: Some(60),
            ..Image::default()
        };
        assert_eq!(
            settings.isp_reply(base.clone(), &cam, &json!({"brightness":70})),
            base
        );
        assert_eq!(settings.mic_volume(), 100);
    }

    #[test]
    fn isp_reply_keeps_protects_values() {
        // The camera reads "off" for what Protect set as autoFilterOnly.
        let cam = Image {
            ir: Some(IrMode::Off),
            brightness: Some(50),
            ..Image::default()
        };
        let sent = json!({"irLedMode":"autoFilterOnly"});
        let r = merge_isp(
            json!({"irLedMode":"auto","wdr":1}),
            &cam,
            sent.as_object().unwrap(),
            &json!({"flip":1}),
        );
        assert_eq!(r["irLedMode"], "autoFilterOnly");
        assert_eq!(r["brightness"], 50);
        assert_eq!(r["flip"], 1);
        assert_eq!(r["wdr"], 1);
    }

    #[test]
    fn isp_fields_from_the_camera() {
        let img = Image {
            brightness: Some(100),
            flip: Some(true),
            mirror: Some(false),
            ir: Some(IrMode::On),
            ..Image::default()
        };
        assert_eq!(
            Value::Object(isp_fields(&img)),
            json!({"brightness":100,"flip":1,"mirror":0,"irLedMode":"on"})
        );
    }

    #[test]
    fn isp_messages() {
        // Protect's captured message: the picture, and no masks.
        let p = json!({"masks":{"0":null},"aeMode":"auto","irLedMode":"auto","irLedLevel":215,
            "wdr":1,"brightness":50,"contrast":50,"hue":50,"saturation":50,"sharpness":50,
            "denoise":50,"mirror":0,"flip":0});
        let c = changes("ChangeIspSettings", &p, 100);
        assert_eq!(
            c,
            vec![
                Change::Image(Image {
                    brightness: Some(50),
                    contrast: Some(50),
                    saturation: Some(50),
                    sharpness: Some(50),
                    flip: Some(false),
                    mirror: Some(false),
                    ir: Some(IrMode::Auto),
                    ir_threshold: None,
                }),
                Change::PrivacyMasks(vec![]),
            ]
        );
        assert!(changes("ChangeIspSettings", &json!({"wdr":1}), 100).is_empty());
        assert_eq!(
            image(&json!({"irLedMode":"autoFilterOnly"})).unwrap().ir,
            Some(IrMode::FilterOnly)
        );
        assert_eq!(
            image(&json!({"irLedMode":"manual","irLedLevel":215}))
                .unwrap()
                .ir,
            Some(IrMode::On)
        );
        assert_eq!(
            image(&json!({"irLedMode":"manual","irLedLevel":0}))
                .unwrap()
                .ir,
            Some(IrMode::Off)
        );
        assert_eq!(
            image(&json!({"irLedMode":"auto","irLedLevel":0}))
                .unwrap()
                .ir,
            Some(IrMode::FilterOnly)
        );
        assert_eq!(
            image(&json!({"irLedMode":"auto","irLedLevel":215}))
                .unwrap()
                .ir,
            Some(IrMode::Auto)
        );
        assert_eq!(
            image(&json!({"irLedMode":"auto","icrSwitchMode":"sensitivity","icrCustomValue":7}))
                .unwrap()
                .ir_threshold,
            Some(7)
        );
        assert_eq!(
            image(&json!({"irLedMode":"auto","icrSwitchMode":"lux","icrCustomValue":7}))
                .unwrap()
                .ir_threshold,
            Some(7)
        );
    }

    #[test]
    fn masks_in_zone_order() {
        let p = json!({"masks":{"color":[0,128,128],
            "7":{"update":false,"coord":[600,100,900,100,900,300,600,300,600,100]},
            "3":{"update":true,"coord":[100,200,400,250,300,600,100,200]},
            "10":{"coord":[1,2]}}});
        let m = masks(&p).unwrap();
        assert_eq!(m.len(), 2);
        assert_eq!(m[0][0], (100.0, 200.0));
        assert_eq!(m[1][0], (600.0, 100.0));
        assert_eq!(masks(&json!({})), None);
    }

    #[test]
    fn sound_parts() {
        // Parts with no keys of ours.
        assert_eq!(
            sound(&json!({"language":"en","unlockDuration":5}), 100),
            None
        );
        assert_eq!(sound(&json!({}), 100), None);
        let s = sound(
            &json!({"speakerEnabled":0,"speakerVolume":80,"ringVolume":0}),
            100,
        )
        .unwrap();
        assert_eq!((s.speaker_volume, s.chime), (Some(0), Some(false)));
        // Enabled again: the last volume, unless one is named.
        assert_eq!(
            sound(&json!({"speakerEnabled":1}), 80)
                .unwrap()
                .speaker_volume,
            Some(80)
        );
        assert_eq!(
            sound(&json!({"speakerEnabled":1,"speakerVolume":40}), 80)
                .unwrap()
                .speaker_volume,
            Some(40)
        );
        assert_eq!(
            sound(&json!({"ringVolume":100}), 80)
                .unwrap()
                .speaker_volume,
            None
        );
    }

    #[test]
    fn encoding_only_when_named() {
        assert!(encoding(&json!({"audio":{"volume":100}})).is_some());
        // The stream start message names no encoder settings.
        assert!(
            encoding(&json!({"video":{"video2":{"avSerializer":{"type":"extendedFlv"}}}}))
                .is_none()
        );
        let e = encoding(&json!({"video":{"video1":{"fps":15,"bitRateVbrMax":null}}})).unwrap();
        assert_eq!(
            e.high,
            StreamEncoding {
                fps: Some(15),
                max_bitrate: None
            }
        );
    }

    #[test]
    fn zones_need_an_area() {
        assert_eq!(motion_zones(&json!({"zones":{}})), None);
        assert_eq!(
            motion_zones(&json!({"zones":{"1":{"coord":[0,0],"level":50}}})),
            None
        );
        let (z, ex) = detect_zones(
            &json!({"zones":{"1":{"coord":[0,0,9,0,9,9],"sensitivity":50,
            "objectTypes":["person"]}},"excludeZones":{}}),
        );
        assert_eq!(z[0].objects, ["person"]);
        assert!(ex.is_empty());
    }

    #[test]
    fn smart_detect_settings_drop_unadvertised_types() {
        let p = json!({
            "zones":{
                "1":{"coord":[0,0,9,0,9,9],"sensitivity":50,"objectTypes":["person","animal"]},
                "2":{"coord":[0,0,9,0,9,9],"sensitivity":70,"objectTypes":["vehicle"]}},
            "excludeZones":{}});
        let c = changes_with_objects("ChangeSmartDetectSettings", &p, 100, &["person"]);
        match &c[..] {
            [Change::DetectZones { zones, .. }] => {
                assert_eq!(zones.len(), 1);
                assert_eq!(zones[0].objects, ["person"]);
            }
            other => panic!("unexpected changes: {other:?}"),
        }
        let only_unadvertised = json!({
            "zones":{"1":{"coord":[0,0,9,0,9,9],"sensitivity":50,
                "objectTypes":["animal","package"]}},
            "excludeZones":{}});
        assert!(changes_with_objects(
            "ChangeSmartDetectSettings",
            &only_unadvertised,
            100,
            &["person"]
        )
        .is_empty());
    }
}
