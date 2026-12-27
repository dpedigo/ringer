//! Protect's settings ([`Change`]) applied to a Reolink through its
//! config store on the message bus ([`config`]).
//!
//! Each change is applied when it differs from what the camera reports now:
//! a `Get*`, then a `Set*` only for what differs (nothing is set when nothing
//! differs). The mapping functions (`plan_*`) are pure: a change and the
//! camera's current values in, `Set*` steps out. The fixtures in the tests
//! are the stock `cgiserver.cgi`'s own answers (`getall.out` under qemu).
//!
//! The motion table's orientation (row-major from the top left) and the
//! sensitivity direction (a higher camera value is less sensitive) match
//! `cgiserver`'s and `device`'s code. The sandbox tests
//! (`bridge/tests/sandbox.rs`) exercise the `Set*` shapes under qemu.
//!
//! Protect's values win. On the bench camera `Enc`, `Osd`, `PowerLed`,
//! `IrLights`, `Isp`, `Image`, `MdAlarm` and `AiAlarm` visibly apply. Not
//! mapped: `icrSwitchMode`/`icrSensitivity`, Protect's bitrate OSD
//! (`enableStreamerStatsLevel`; Reolink has none), and `MdAlarm`'s four
//! time-window schedule entries (Protect sends zones and sensitivity, no
//! schedule).

use anyhow::Result;
use serde_json::{json, Value};

use super::bus::Bus;
use super::{chime, config};
use crate::camera::settings::{
    Change, Corner, DetectZone, Encoding, Image, IrMode, MotionZone, Overlay, Polygon, Sound,
};
use crate::camera::ObjectType;

/// Reolink's name length limit (GetDevName/GetOsd `maxLen`).
const NAME_MAX: usize = 31;

/// The motion and AI scope grid (GetMdAlarm `scope`, GetAiAlarm `scope`).
const COLS: usize = 80;
const ROWS: usize = 60;

#[derive(Debug, Default)]
pub struct Applied {
    /// Notes of the `Set*` calls that went through.
    pub set: Vec<String>,
    /// The ones the camera refused ("note: error").
    pub failed: Vec<String>,
    /// The picture settings as read from the camera on the way.
    pub image: Option<Image>,
}

impl Applied {
    fn record(&mut self, note: String, r: Result<()>) {
        match r {
            Ok(()) => {
                tracing::info!("reolink: set {note}");
                self.set.push(note);
            }
            Err(e) => self.failed.push(format!("{note}: {e:#}")),
        }
    }
}

/// Read what `change` touches from the camera and set what differs.
pub async fn apply(bus: &Bus, change: &Change) -> Result<Applied> {
    let mut out = Applied::default();
    let steps = match change {
        Change::Image(img) => {
            let cam = CamIsp {
                isp: cfg(bus, "Isp").await?,
                ir: cfg(bus, "IrLights").await?,
                image: cfg(bus, "Image").await?,
            };
            out.image = Some(isp_view(&cam));
            plan_isp(img, &cam)
        }
        Change::PrivacyMasks(m) => plan_mask(m, &cfg(bus, "Mask").await?),
        Change::Overlay(o) => plan_osd(o, &cfg(bus, "Osd").await?),
        Change::Sound(s) => {
            let led = cfg(bus, "PowerLed").await?;
            let audio = cfg(bus, "AudioCfg").await?;
            if let Some(on) = s.chime {
                match chime::set_button(bus, on).await {
                    Ok(Some(note)) => out.record(note, Ok(())),
                    Ok(None) => {}
                    Err(e) => out.record("chime button ring".into(), Err(e)),
                }
            }
            plan_sound(s, &led, &audio)
        }
        Change::Name(n) => plan_name(n, &cfg(bus, "DevName").await?),
        Change::Encoding(e) => plan_enc(e, &cfg(bus, "Enc").await?, &config::ENC_RANGE),
        Change::MotionZones(z) => plan_motion(z, &cfg(bus, "MdAlarm").await?),
        Change::DetectZones { zones, exclude } => {
            let mut steps = Vec::new();
            for w in ai_wants(zones, exclude) {
                let param = json!({ "ai_type": w.ai_type });
                let cam = config::get(bus, "AiAlarm", &param).await?;
                steps.extend(plan_ai(&w, &cam));
            }
            let animal = zones
                .iter()
                .any(|z| z.objects.contains(&ObjectType::Animal));
            let cur = config::detect_type(bus).await?;
            let want = if animal {
                cur | AI_ANIMAL_BIT
            } else {
                cur & !AI_ANIMAL_BIT
            };
            if want != cur {
                let note = format!("AiCfg detect_type {want} (was {cur})");
                out.record(note, config::set_detect_type(bus, want).await);
            }
            steps
        }
    };
    for s in steps {
        let r = config::set(bus, s.key, &s.obj).await;
        out.record(s.note, r);
    }
    Ok(out)
}

async fn cfg(bus: &Bus, key: &str) -> Result<Value> {
    config::get(bus, key, &json!({})).await
}

fn max_of(it: impl Iterator<Item = f64>) -> Option<f64> {
    it.reduce(f64::max)
}

/// One config object to write and what it changes, for the log.
#[derive(Debug, Clone, PartialEq)]
pub struct Step {
    pub key: &'static str,
    pub obj: Value,
    /// "IrLights state Off (was Auto)".
    pub note: String,
}

/// A copy of one of the camera's config objects, changed where it differs.
struct Edit {
    key: &'static str,
    obj: Value,
    notes: Vec<String>,
}

impl Edit {
    fn new(key: &'static str, obj: &Value) -> Self {
        Edit {
            key,
            obj: obj.clone(),
            notes: Vec::new(),
        }
    }

    /// Set `path` (object keys, array indexes) to `new`; true if it differed.
    fn set(&mut self, path: &[&str], new: Value) -> bool {
        let Some(slot) = slot(&mut self.obj, path) else {
            return false;
        };
        if *slot == new {
            return false;
        }
        self.notes.push(format!(
            "{} {} {} (was {})",
            self.key,
            path.join("."),
            show(&new),
            show(slot)
        ));
        *slot = new;
        true
    }

    fn finish(self) -> Option<Step> {
        if self.notes.is_empty() {
            return None;
        }
        Some(Step {
            key: self.key,
            obj: self.obj,
            note: self.notes.join(", "),
        })
    }
}

fn slot<'v>(v: &'v mut Value, path: &[&str]) -> Option<&'v mut Value> {
    let mut cur = v;
    for k in path {
        cur = match cur {
            Value::Array(a) => a.get_mut(k.parse::<usize>().ok()?)?,
            _ => {
                if cur.is_null() {
                    *cur = json!({});
                }
                cur.as_object_mut()?
                    .entry(k.to_string())
                    .or_insert(Value::Null)
            }
        };
    }
    Some(cur)
}

fn show(v: &Value) -> String {
    match v.as_str() {
        // A zone grid (80x60 '0'/'1'): how much of it is on, not 4800 digits
        // (the debug log has the whole request).
        Some(g) if g.len() > 64 && g.bytes().all(|b| b == b'0' || b == b'1') => {
            let on = g.bytes().filter(|b| *b == b'1').count();
            format!("{on}/{} cells", g.len())
        }
        Some(s) => s.to_string(),
        None => v.to_string(),
    }
}

fn flag(v: &Value) -> Option<i64> {
    v.as_bool().map(i64::from).or_else(|| v.as_i64())
}

fn truncate(s: &str, max: usize) -> String {
    s.chars().take(max).collect()
}

/// 0..100 -> Reolink 0..255 (Image bright/contrast/saturation/sharpen).
fn to_cam(v: i64) -> i64 {
    (v.clamp(0, 100) as f64 * 255.0 / 100.0).round() as i64
}

/// Reolink 0..255 -> 0..100.
fn to_level(v: i64) -> u8 {
    (v.clamp(0, 255) as f64 * 100.0 / 255.0).round() as u8
}

/// Protect's night-vision threshold (0..10, 10 the darkest) -> Isp
/// `dayNightThreshold` (100..0 in steps of 10).
fn threshold_to_cam(v: u8) -> i64 {
    i64::from(10 - v.min(10)) * 10
}

/// Isp `dayNightThreshold` -> Protect's 0..10.
fn threshold_from_cam(v: i64) -> u8 {
    (10 - (v / 10).clamp(0, 10)) as u8
}

pub struct CamIsp {
    pub isp: Value,
    pub ir: Value,
    pub image: Value,
}

/// The picture's levels and their Image keys (scales differ: see [`to_cam`]).
fn levels(img: &Image) -> [(Option<u8>, &'static str); 4] {
    [
        (img.brightness, "bright"),
        (img.contrast, "contrast"),
        (img.saturation, "saturation"),
        (img.sharpness, "sharpen"),
    ]
}

/// IrMode -> (IrLights state, Isp dayNight). On is the IR LEDs with the
/// IR-cut filter out (black and white). Off keeps colour with the LEDs off;
/// FilterOnly keeps day/night Auto with the LEDs off. Hue (`ispHue` permit 0)
/// and wdr are left alone.
fn ir_mode_to_cam(mode: IrMode) -> (&'static str, &'static str) {
    match mode {
        IrMode::Auto => ("Auto", "Auto"),
        IrMode::On => ("Auto", "Black&White"),
        IrMode::Off => ("Off", "Color"),
        IrMode::FilterOnly => ("Off", "Auto"),
    }
}

/// The camera's state as an IrMode (the reverse of the above).
fn ir_mode_from_cam(ir: &str, day_night: &str) -> IrMode {
    if day_night == "Black&White" {
        IrMode::On
    } else if ir == "Off" {
        if day_night == "Color" {
            IrMode::Off
        } else {
            IrMode::FilterOnly
        }
    } else {
        IrMode::Auto
    }
}

pub fn isp_view(cam: &CamIsp) -> Image {
    let lvl = |k: &str| cam.image[k].as_i64().map(to_level);
    Image {
        brightness: lvl("bright"),
        contrast: lvl("contrast"),
        saturation: lvl("saturation"),
        sharpness: lvl("sharpen"),
        flip: flag(&cam.isp["rotation"]).map(|v| v != 0),
        mirror: flag(&cam.isp["mirroring"]).map(|v| v != 0),
        ir: match (cam.ir["state"].as_str(), cam.isp["dayNight"].as_str()) {
            (Some(ir), Some(dn)) => Some(ir_mode_from_cam(ir, dn)),
            _ => None,
        },
        ir_threshold: cam.isp["dayNightThreshold"]
            .as_i64()
            .map(threshold_from_cam),
    }
}

/// The picture: ir -> IrLights.state + Isp.dayNight, flip -> Isp.rotation,
/// mirror -> Isp.mirroring, the levels -> Image (0..100 -> 0..255; compared
/// on 0..100, so the camera's 128 equals 50).
pub fn plan_isp(p: &Image, cam: &CamIsp) -> Vec<Step> {
    let mut ir = Edit::new("IrLights", &cam.ir);
    let mut isp = Edit::new("Isp", &cam.isp);
    let mut image = Edit::new("Image", &cam.image);
    if let Some(mode) = p.ir {
        let (state, day_night) = ir_mode_to_cam(mode);
        ir.set(&["state"], json!(state));
        isp.set(&["dayNight"], json!(day_night));
    }
    if let Some(f) = p.flip {
        isp.set(&["rotation"], json!(i64::from(f)));
    }
    if let Some(m) = p.mirror {
        isp.set(&["mirroring"], json!(i64::from(m)));
    }
    if let Some(v) = p.ir_threshold {
        isp.set(&["dayNightThreshold"], json!(threshold_to_cam(v)));
    }
    for (want, ck) in levels(p) {
        let Some(want) = want else { continue };
        if cam.image[ck].as_i64().map(to_level) != Some(want) {
            image.set(&[ck], json!(to_cam(want.into())));
        }
    }
    [ir.finish(), isp.finish(), image.finish()]
        .into_iter()
        .flatten()
        .collect()
}

/// The overlay -> Osd: date -> osdTime.enable, name -> osdChannel.enable,
/// logo -> watermark, position -> both osdTime.pos and osdChannel.pos (the
/// Reolink has one position per overlay and Protect has one for all). The
/// Reolink draws its one device name there (osdChannel.name is DevName),
/// which follows Protect's camera name (`plan_name`). When both the time and
/// name are on they cannot share a corner without overlapping, so the name
/// moves to the centre of the time's row. The watermark/logo has no position; the
/// bitrate/debug overlay has no Reolink equivalent.
pub fn plan_osd(o: &Overlay, cam: &Value) -> Vec<Step> {
    let mut e = Edit::new("Osd", cam);
    if let Some(f) = o.date {
        e.set(&["osdTime", "enable"], json!(u8::from(f)));
    }
    if let Some(f) = o.name {
        e.set(&["osdChannel", "enable"], json!(u8::from(f)));
    }
    if let Some(f) = o.logo {
        e.set(&["watermark"], json!(u8::from(f)));
    }
    let corner = |c: Corner| match c {
        Corner::TopLeft => "Upper Left",
        Corner::TopRight => "Upper Right",
        Corner::BottomLeft => "Lower Left",
        Corner::BottomRight => "Lower Right",
    };
    let date_on = o
        .date
        .or_else(|| cam["osdTime"]["enable"].as_i64().map(|v| v != 0));
    let name_on = o
        .name
        .or_else(|| cam["osdChannel"]["enable"].as_i64().map(|v| v != 0));
    let time_pos = o
        .position
        .map(corner)
        .or_else(|| cam["osdTime"]["pos"].as_str());
    // The name follows the time, and with both on it moves to the centre of
    // the time's row (or a corner of it when the time is at the centre), so
    // the layout depends only on the position and what is shown.
    let name_pos = if date_on == Some(true) && name_on == Some(true) {
        time_pos.map(|t| match t {
            "Lower Left" | "Lower Right" => "Bottom Center",
            "Bottom Center" => "Lower Right",
            "Top Center" => "Upper Right",
            _ => "Top Center",
        })
    } else {
        time_pos
    };
    if let Some(pos) = time_pos {
        e.set(&["osdTime", "pos"], json!(pos));
    }
    if let Some(pos) = name_pos {
        e.set(&["osdChannel", "pos"], json!(pos));
    }
    e.finish().into_iter().collect()
}

/// Sound -> status light: PowerLed.eDoorbellLightState On/Off (state stays);
/// speaker volume -> AudioCfg.volume; chime -> AudioCfg.visitorLoudspeaker
/// (and the paired chimes, `chime::set_button`).
pub fn plan_sound(s: &Sound, led: &Value, audio: &Value) -> Vec<Step> {
    let mut l = Edit::new("PowerLed", led);
    if let Some(on) = s.status_light {
        l.set(
            &["eDoorbellLightState"],
            json!(if on { "On" } else { "Off" }),
        );
    }
    let mut a = Edit::new("AudioCfg", audio);
    if let Some(v) = s.speaker_volume {
        a.set(&["volume"], json!(v));
    }
    if let Some(c) = s.chime {
        a.set(&["visitorLoudspeaker"], json!(i64::from(c)));
    }
    [l.finish(), a.finish()].into_iter().flatten().collect()
}

pub fn plan_name(name: &str, cam: &Value) -> Vec<Step> {
    let mut e = Edit::new("DevName", cam);
    e.set(&["name"], json!(truncate(name, NAME_MAX)));
    e.finish().into_iter().collect()
}

/// The allowed value nearest `want` (the lower on a tie).
fn snap(list: &Value, want: i64) -> Option<i64> {
    list.as_array()?
        .iter()
        .filter_map(Value::as_i64)
        .min_by_key(|v| ((v - want).abs(), *v))
}

/// Encoding -> Enc: high -> mainStream, medium -> subStream; fps -> the
/// nearest allowed frameRate, max bitrate (bps) -> the nearest allowed
/// bitRate (kbps); audio -> Enc.audio. Protect 7.4.114 sends a bitrate only for
/// video1, so the subStream gets its highest. `range` has the allowed lists
/// ([`config::ENC_RANGE`]). Each change restarts the camera's
/// encoder, so only a snapped value that differs is set.
pub fn plan_enc(p: &Encoding, cam: &Value, range: &Value) -> Vec<Step> {
    let mut e = Edit::new("Enc", cam);
    for (v, sk) in [(&p.high, "mainStream"), (&p.medium, "subStream")] {
        if let Some(fps) = v.fps {
            if let Some(f) = snap(&range[sk]["frameRate"], fps.into()) {
                e.set(&[sk, "frameRate"], json!(f));
            }
        }
        let highest = sk == "subStream" && v.fps.is_some();
        let kbps = v
            .max_bitrate
            .map(|bps| (i64::from(bps) + 500) / 1000)
            .or(highest.then_some(i64::from(u32::MAX)));
        if let Some(kbps) = kbps {
            if let Some(b) = snap(&range[sk]["bitRate"], kbps) {
                e.set(&[sk, "bitRate"], json!(b));
            }
        }
    }
    if let Some(a) = p.audio {
        e.set(&["audio"], json!(i64::from(a)));
    }
    e.finish().into_iter().collect()
}

/// Even-odd point in polygon.
fn inside(poly: &[(f64, f64)], x: f64, y: f64) -> bool {
    let mut on = false;
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        let ((xi, yi), (xj, yj)) = (poly[i], poly[j]);
        if (yi > y) != (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi {
            on = !on;
        }
        j = i;
    }
    on
}

/// The 80x60 grid, row-major from the top left: a cell is on when its centre
/// is inside any `on` polygon and no `off` one. Polygons with fewer than 3
/// points cover nothing.
fn rasterize(on: &[&Polygon], off: &[&Polygon]) -> String {
    let on: Vec<_> = on.iter().filter(|p| p.len() >= 3).collect();
    let off: Vec<_> = off.iter().filter(|p| p.len() >= 3).collect();
    (0..ROWS * COLS)
        .map(|i| {
            let x = ((i % COLS) as f64 + 0.5) * 1000.0 / COLS as f64;
            let y = ((i / COLS) as f64 + 0.5) * 1000.0 / ROWS as f64;
            let lit = on.iter().any(|z| inside(z, x, y)) && !off.iter().any(|z| inside(z, x, y));
            if lit {
                '1'
            } else {
                '0'
            }
        })
        .collect()
}

/// Most mask areas Reolink's `SetMask` takes (GetMask `range.maxAreas`).
/// The bridge tells Protect this as `privacyMasks.maxZones`, rectangle-only.
pub const MASK_AREAS: usize = 4;

/// The `screen` our mask blocks are measured in: Protect's 0..1000 zone
/// coordinates as they are. Reolink's web UI sends the size of its drawing
/// area and blocks in the same units (default 1024x768), so `screen` is only
/// the frame the block is a fraction of.
const MASK_SCREEN: i64 = 1000;

/// A mask rectangle on 0..1000: x, y, width, height.
pub type Rect = [i64; 4];

/// The rectangles to set: each mask's bounding box (the camera only takes
/// rectangles: the bridge reports `rectangleOnly`), in order, at most
/// [`MASK_AREAS`].
fn mask_rects(masks: &[Polygon]) -> Vec<Rect> {
    let rects: Vec<Rect> = masks
        .iter()
        .filter(|m| m.len() >= 3)
        .filter_map(|pts| {
            let (mut x0, mut y0, mut x1, mut y1) = (1000.0f64, 1000.0f64, 0.0f64, 0.0f64);
            for &(x, y) in pts {
                let (x, y) = (x.clamp(0.0, 1000.0), y.clamp(0.0, 1000.0));
                (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
            }
            let r =
                [x0.round(), y0.round(), (x1 - x0).round(), (y1 - y0).round()].map(|v| v as i64);
            (r[2] > 0 && r[3] > 0).then_some(r)
        })
        .collect();
    if rects.len() > MASK_AREAS {
        tracing::warn!(
            "reolink: {} privacy masks, the camera takes {MASK_AREAS}; the rest are left off",
            rects.len()
        );
    }
    rects.into_iter().take(MASK_AREAS).collect()
}

/// The camera's mask rectangles (GetMask `Mask`) on 0..1000; none when off.
pub fn cam_mask_rects(cam: &Value) -> Vec<Rect> {
    if cam["enable"].as_i64() != Some(1) {
        return Vec::new();
    }
    cam["area"]
        .as_array()
        .map(|a| {
            a.iter()
                .filter_map(|ar| {
                    let (b, s) = (&ar["block"], &ar["screen"]);
                    let (sw, sh) = (s["width"].as_i64()?, s["height"].as_i64()?);
                    if sw <= 0 || sh <= 0 {
                        return None;
                    }
                    let f = |v: &Value, of: i64| Some(v.as_i64()? * MASK_SCREEN / of);
                    let r = [
                        f(&b["x"], sw)?,
                        f(&b["y"], sh)?,
                        f(&b["width"], sw)?,
                        f(&b["height"], sh)?,
                    ];
                    (r[2] > 0 && r[3] > 0).then_some(r)
                })
                .collect()
        })
        .unwrap_or_default()
}

/// The masks -> SetMask, when the rectangles differ from the camera's. No
/// masks turns masking off.
pub fn plan_mask(masks: &[Polygon], cam: &Value) -> Vec<Step> {
    let want = mask_rects(masks);
    let have = cam_mask_rects(cam);
    // Within a few thousandths: the camera may keep blocks at its own scale.
    let same = want.len() == have.len()
        && want
            .iter()
            .zip(&have)
            .all(|(a, b)| a.iter().zip(b).all(|(x, y)| (x - y).abs() <= 3));
    if same {
        return Vec::new();
    }
    let area: Vec<Value> = want
        .iter()
        .map(|[x, y, w, h]| {
            json!({
                "block": { "x": x, "y": y, "width": w, "height": h },
                "screen": { "width": MASK_SCREEN, "height": MASK_SCREEN },
            })
        })
        .collect();
    vec![Step {
        key: "Mask",
        obj: json!({ "channel": 0, "enable": i64::from(!want.is_empty()), "area": area }),
        note: format!("Mask {} areas {want:?} (was {have:?})", want.len()),
    }]
}

/// Motion sensitivity 0..100 -> MdAlarm newSens 1..50. Reolink reads a higher
/// value as less sensitive: `device` multiplies its pixel-overlap threshold
/// by `sensDef`, so 100 -> 1.
fn md_sens(level: f64) -> i64 {
    (51.0 - (level / 2.0).round()).clamp(1.0, 50.0) as i64
}

/// Motion zones -> MdAlarm.scope.table (a cell is on when its centre is
/// inside a zone; row-major from the top left, as `cgiserver` maps it) and
/// newSens (sensDef and every slot) from the most sensitive zone. No zone
/// with an area: untouched.
pub fn plan_motion(zs: &[MotionZone], cam: &Value) -> Vec<Step> {
    let polys: Vec<_> = zs
        .iter()
        .map(|z| &z.area)
        .filter(|a| a.len() >= 3)
        .collect();
    if polys.is_empty() {
        return Vec::new();
    }
    let mut e = Edit::new("MdAlarm", cam);
    e.set(&["scope", "table"], json!(rasterize(&polys, &[])));
    if let Some(level) = max_of(zs.iter().filter_map(|z| z.sensitivity)) {
        let s = json!(md_sens(level));
        e.set(&["newSens", "sensDef"], s.clone());
        let n = cam["newSens"]["sens"].as_array().map_or(0, Vec::len);
        for i in 0..n {
            e.set(
                &["newSens", "sens", &i.to_string(), "sensitivity"],
                s.clone(),
            );
        }
    }
    e.finish().into_iter().collect()
}

#[derive(Debug, PartialEq)]
pub struct AiWant {
    pub ai_type: &'static str,
    pub area: String,
    pub sensitivity: Option<i64>,
}

/// `ai.cfg` `detect_type` bit for dog/cat (Protect's animal), as `device`'s
/// `FUN_00027930` checks it.
const AI_ANIMAL_BIT: u32 = 1 << 22;

/// Reolink ai_type -> object type. Package is left alone.
const AI_MAP: [(&str, ObjectType); 3] = [
    ("people", ObjectType::Person),
    ("vehicle", ObjectType::Vehicle),
    ("dog_cat", ObjectType::Animal),
];

/// Per AI type: the union of the zones listing its object type minus every
/// exclusion, and the highest of those zones' sensitivity (0..100, same
/// direction). Types no zone lists are left alone.
pub fn ai_wants(zones: &[DetectZone], exclude: &[Polygon]) -> Vec<AiWant> {
    let off: Vec<_> = exclude.iter().collect();
    AI_MAP
        .iter()
        .filter_map(|(ai, obj)| {
            let mine: Vec<_> = zones
                .iter()
                .filter(|z| z.objects.iter().any(|o| o == obj))
                .collect();
            if mine.is_empty() {
                return None;
            }
            let on: Vec<_> = mine.iter().map(|z| &z.area).collect();
            let sensitivity = max_of(mine.iter().filter_map(|z| z.sensitivity))
                .map(|s| s.round().clamp(0.0, 100.0) as i64);
            Some(AiWant {
                ai_type: ai,
                area: rasterize(&on, &off),
                sensitivity,
            })
        })
        .collect()
}

/// SetAiAlarm for one type when its area or sensitivity differs; the other
/// fields (stay_time, target sizes) come from the camera's own.
pub fn plan_ai(w: &AiWant, cam: &Value) -> Vec<Step> {
    let mut e = Edit::new("AiAlarm", cam);
    e.set(&["scope", "area"], json!(w.area));
    if let Some(s) = w.sensitivity {
        e.set(&["sensitivity"], json!(s));
    }
    e.finish().into_iter().collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protect::settings as ps;

    // Protect's payloads, through the Protect side's parser, as the camera
    // gets them.
    fn isp(p: &Value, cam: &CamIsp) -> Vec<Step> {
        plan_isp(&ps::image(p).unwrap_or_default(), cam)
    }
    fn mask(p: &Value, cam: &Value) -> Vec<Step> {
        plan_mask(&ps::masks(p).unwrap_or_default(), cam)
    }
    fn osd(p: &Value, cam: &Value) -> Vec<Step> {
        ps::overlay(p).map_or_else(Vec::new, |o| plan_osd(&o, cam))
    }
    fn sound(p: &Value, led: &Value, audio: &Value, restore: u8) -> Vec<Step> {
        ps::sound(p, restore).map_or_else(Vec::new, |s| plan_sound(&s, led, audio))
    }
    fn name(p: &Value, cam: &Value) -> Vec<Step> {
        ps::name(p).map_or_else(Vec::new, |n| plan_name(&n, cam))
    }
    fn enc(p: &Value, cam: &Value) -> Vec<Step> {
        ps::encoding(p).map_or_else(Vec::new, |e| {
            plan_enc(&e, &cam["value"]["Enc"], &cam["range"]["Enc"][0])
        })
    }
    fn motion(p: &Value, cam: &Value) -> Vec<Step> {
        ps::motion_zones(p).map_or_else(Vec::new, |z| plan_motion(&z, cam))
    }
    fn wants(p: &Value) -> Vec<AiWant> {
        let (z, x) = ps::detect_zones(p);
        ai_wants(&z, &x)
    }
    fn poly(coord: &[f64]) -> Polygon {
        coord.chunks(2).map(|c| (c[0], c[1])).collect()
    }
    // The stock cgiserver.cgi's answers (getall.out) and Protect 7.4.114's
    // own payloads (captured).
    fn cam_isp() -> CamIsp {
        CamIsp {
            isp: json!({"antiFlicker":"Off","backLight":"Off","channel":0,"dayNight":"Auto",
                "mirroring":0,"rotation":0,"gain":{"max":62,"min":1}}),
            ir: json!({"state":"Auto"}),
            image: json!({"bright":128,"channel":0,"contrast":128,"hue":128,
                "saturation":128,"sharpen":128}),
        }
    }

    fn protect_isp() -> Value {
        json!({"masks":{"0":null},"aeMode":"auto","irLedMode":"auto","irLedLevel":215,
            "wdr":1,"brightness":50,"contrast":50,"hue":50,"saturation":50,"sharpness":50,
            "denoise":50,"mirror":0,"flip":0})
    }

    #[test]
    fn masks_become_bounding_rectangles() {
        let off = json!({"area":null,"channel":0,"enable":0});
        // Protect's "no masks" against a camera without any: nothing to do.
        assert!(mask(&protect_isp(), &off).is_empty());
        let p = json!({"masks":{"color":[0,128,128],
            "7":{"update":false,"coord":[600,100,900,100,900,300,600,300,600,100]},
            "3":{"update":true,"coord":[100,200,400,250,300,600,100,200]}}});
        let s = mask(&p, &off);
        assert_eq!(s.len(), 1);
        let m = &s[0].obj;
        assert_eq!(m["enable"], 1);
        // In zone-id order; a polygon becomes its bounding box.
        assert_eq!(
            m["area"][0],
            json!({"block":{"x":100,"y":200,"width":300,"height":400},
                "screen":{"width":1000,"height":1000}})
        );
        assert_eq!(
            m["area"][1]["block"],
            json!({"x":600,"y":100,"width":300,"height":200})
        );
        // The camera already has them (at its own scale): nothing to do.
        let cam = json!({"channel":0,"enable":1,"area":[
            {"block":{"x":64,"y":96,"width":192,"height":192},"screen":{"width":640,"height":480}},
            {"block":{"x":384,"y":48,"width":192,"height":96},"screen":{"width":640,"height":480}}]});
        assert!(mask(&p, &cam).is_empty());
        // Protect removed them: masking goes off.
        let s = mask(&protect_isp(), &cam);
        assert_eq!(s[0].obj["enable"], 0);
        assert_eq!(s[0].obj["area"], json!([]));
    }

    #[test]
    fn at_most_four_masks() {
        let mut z = serde_json::Map::new();
        for i in 1..=6 {
            let x = i * 100;
            z.insert(i.to_string(), json!({"coord":[x,0,x+50,0,x+50,50,x,50]}));
        }
        let s = mask(&json!({ "masks": z }), &json!({"enable":0}));
        assert_eq!(s[0].obj["area"].as_array().unwrap().len(), MASK_AREAS);
    }

    fn param<'a>(s: &'a Step, key: &str, field: &str) -> &'a Value {
        assert_eq!(s.key, key);
        &s.obj[field]
    }

    #[test]
    fn isp_equal_is_a_no_op() {
        assert!(isp(&protect_isp(), &cam_isp()).is_empty());
        assert!(isp(&json!({}), &cam_isp()).is_empty());
    }

    #[test]
    fn isp_modes() {
        for (mode, ir, dn) in [
            ("auto", None, None),
            ("on", None, Some("Black&White")),
            ("off", Some("Off"), Some("Color")),
            ("autoFilterOnly", Some("Off"), None),
        ] {
            let steps = isp(&json!({ "irLedMode": mode }), &cam_isp());
            let find = |c| steps.iter().find(|s| s.key == c);
            assert_eq!(
                find("IrLights").map(|s| param(s, "IrLights", "state").clone()),
                ir.map(|v| json!(v)),
                "{mode}"
            );
            assert_eq!(
                find("Isp").map(|s| param(s, "Isp", "dayNight").clone()),
                dn.map(|v| json!(v)),
                "{mode}"
            );
        }
        let off = isp(&json!({"irLedMode":"off"}), &cam_isp());
        assert_eq!(off[0].note, "IrLights state Off (was Auto)");
        assert_eq!(show(&json!("10".repeat(40))), "40/80 cells");
    }

    #[test]
    fn isp_flip_mirror_and_image() {
        let p = json!({"flip":1,"mirror":true,"brightness":70,"contrast":50,"sharpness":0});
        let steps = isp(&p, &cam_isp());
        let keys: Vec<_> = steps.iter().map(|s| s.key).collect();
        assert_eq!(keys, ["Isp", "Image"]);
        assert_eq!(param(&steps[0], "Isp", "rotation"), &json!(1));
        assert_eq!(param(&steps[0], "Isp", "mirroring"), &json!(1));
        // The rest of the object rides along.
        assert_eq!(param(&steps[0], "Isp", "antiFlicker"), &json!("Off"));
        assert_eq!(param(&steps[1], "Image", "bright"), &json!(179));
        assert_eq!(param(&steps[1], "Image", "contrast"), &json!(128));
        assert_eq!(param(&steps[1], "Image", "sharpen"), &json!(0));
    }

    #[test]
    fn custom_night_threshold_maps_to_day_night_threshold() {
        let steps = isp(
            &json!({"icrSwitchMode":"sensitivity","icrCustomValue":7}),
            &cam_isp(),
        );
        let isp_step = steps.iter().find(|s| s.key == "Isp").unwrap();
        assert_eq!(param(isp_step, "Isp", "dayNightThreshold"), &json!(30));
    }

    #[test]
    fn night_threshold_round_trips() {
        for v in 0..=10 {
            assert_eq!(threshold_from_cam(threshold_to_cam(v)), v);
        }
    }

    #[test]
    fn image_scale_round_trips() {
        for v in 0..=100 {
            assert_eq!(i64::from(to_level(to_cam(v))), v);
        }
        assert_eq!(to_cam(50), 128);
        assert_eq!(to_level(128), 50);
        assert_eq!(to_cam(100), 255);
    }

    #[test]
    fn isp_view_reverses() {
        let mut cam = cam_isp();
        cam.ir = json!({"state":"Off"});
        cam.image["bright"] = json!(255);
        cam.isp["rotation"] = json!(1);
        let v = isp_view(&cam);
        assert_eq!(v.ir, Some(IrMode::FilterOnly));
        assert_eq!(v.brightness, Some(100));
        assert_eq!(v.contrast, Some(50));
        assert_eq!(v.flip, Some(true));
        assert_eq!(v.mirror, Some(false));
        cam.isp["dayNight"] = json!("Color");
        assert_eq!(isp_view(&cam).ir, Some(IrMode::Off));
        cam.isp["dayNight"] = json!("Black&White");
        assert_eq!(isp_view(&cam).ir, Some(IrMode::On));
    }

    fn cam_osd() -> Value {
        json!({"bgcolor":0,"channel":0,"osdChannel":{"enable":1,"name":"Camera1","pos":"Lower Right"},
            "osdTime":{"enable":1,"pos":"Top Center"},"watermark":1})
    }

    #[test]
    fn osd_from_protect() {
        let p = json!({"_1":{"tag":"","enableDate":0,"enableLogo":1,"enableStreamerStatsLevel":0},
            "_2":{"tag":"x","enableDate":1},"datetimeFormat":"%Y-%m-%d  %r","overlayLocation":"topLeft"});
        let steps = osd(&p, &cam_osd());
        assert_eq!(steps.len(), 1);
        let o = &steps[0].obj;
        assert_eq!(o["osdTime"], json!({"enable":0,"pos":"Upper Left"}));
        assert_eq!(
            o["osdChannel"],
            json!({"enable":0,"name":"Camera1","pos":"Upper Left"})
        );
        assert_eq!(o["watermark"], 1);
        // A tag turns the name on; the name itself stays the device's, and
        // it goes beside the time (Top Center).
        let mut cam = cam_osd();
        cam["osdChannel"]["enable"] = json!(0);
        let steps = osd(&json!({"_1":{"tag":"Front"}}), &cam);
        assert_eq!(
            steps[0].obj["osdChannel"],
            json!({"enable":1,"name":"Camera1","pos":"Upper Right"})
        );
        // Equal is a no-op when the name and time are separated.
        let p = json!({"_1":{"tag":"Camera1","enableDate":1,"enableLogo":true},
            "overlayLocation":"bottomRight"});
        let mut cam = cam_osd();
        cam["osdTime"]["pos"] = json!("Lower Right");
        cam["osdChannel"]["pos"] = json!("Bottom Center");
        assert!(osd(&p, &cam).is_empty());
        // Both on in one corner: the name moves to the center.
        cam["osdChannel"]["pos"] = json!("Lower Right");
        let steps = osd(&p, &cam);
        assert_eq!(steps[0].obj["osdTime"]["pos"], "Lower Right");
        assert_eq!(steps[0].obj["osdChannel"]["pos"], "Bottom Center");
        // The date off: the name goes back to the chosen corner.
        cam["osdChannel"]["pos"] = json!("Bottom Center");
        let p = json!({"_1":{"tag":"Camera1","enableDate":0},"overlayLocation":"bottomRight"});
        let steps = osd(&p, &cam);
        assert_eq!(steps[0].obj["osdChannel"]["pos"], "Lower Right");
    }

    #[test]
    fn sound_and_led_parts() {
        let led = json!({"channel":0,"eDoorbellLightState":"On","state":"On"});
        let audio = json!({"visitorLoudspeaker":1,"volume":100});
        // The real captured message.
        let p = json!({"ledFaceEnabled":1,"ledFaceAlwaysOnWhenManaged":1,"speakerEnabled":1,
            "systemSoundsEnabled":0,"speakerVolume":100,"welcomeType":"text","ringVolume":100});
        assert!(sound(&p, &led, &audio, 100).is_empty());

        let steps = sound(&json!({"ledFaceEnabled":0}), &led, &audio, 100);
        assert_eq!(steps.len(), 1);
        assert_eq!(steps[0].key, "PowerLed");
        assert_eq!(param(&steps[0], "PowerLed", "eDoorbellLightState"), "Off");
        assert_eq!(param(&steps[0], "PowerLed", "state"), "On");

        let steps = sound(
            &json!({"speakerEnabled":0,"speakerVolume":80,"ringVolume":0}),
            &led,
            &audio,
            100,
        );
        assert_eq!(steps[0].key, "AudioCfg");
        assert_eq!(param(&steps[0], "AudioCfg", "volume"), 0);
        assert_eq!(param(&steps[0], "AudioCfg", "visitorLoudspeaker"), 0);
        let steps = sound(&json!({"speakerVolume":35}), &led, &audio, 100);
        assert_eq!(param(&steps[0], "AudioCfg", "volume"), 35);
    }

    #[test]
    fn speaker_enabled_restores_the_last_volume() {
        let led = json!({"eDoorbellLightState":"On"});
        let muted = json!({"visitorLoudspeaker":1,"volume":0});
        let steps = sound(&json!({"speakerEnabled":1}), &led, &muted, 80);
        assert_eq!(param(&steps[0], "AudioCfg", "volume"), 80);
        // An explicit volume wins; nothing named leaves it alone.
        let steps = sound(
            &json!({"speakerEnabled":1,"speakerVolume":40}),
            &led,
            &muted,
            80,
        );
        assert_eq!(param(&steps[0], "AudioCfg", "volume"), 40);
        assert!(sound(&json!({"ringVolume":100}), &led, &muted, 80).is_empty());
    }

    #[test]
    fn device_name() {
        let cam = json!({"name":"Reolink Video Doorbell WiFi"});
        let s = name(&json!({"name":"G4 Doorbell"}), &cam);
        assert_eq!(s[0].obj, json!({"name":"G4 Doorbell"}));
        assert!(name(&json!({"timezone":"America/Denver"}), &cam).is_empty());
        assert!(name(&json!({"name":"Reolink Video Doorbell WiFi"}), &cam).is_empty());
        let s = name(&json!({"name":"b".repeat(50)}), &cam);
        assert_eq!(s[0].obj["name"], "b".repeat(31));
    }

    fn cam_enc() -> Value {
        json!({"value":{"Enc":{"audio":1,"channel":0,
            "mainStream":{"bitRate":4096,"frameRate":20,"gop":2,"height":1920,"width":2560},
            "subStream":{"bitRate":256,"frameRate":10,"gop":4,"height":480,"width":640}}},
          "range":{"Enc":[{"mainStream":{"bitRate":[1024,1536,2048,3072,4096,5120,6144],
              "frameRate":[20,18,16,15,12,10,8,6,4,2]},
            "subStream":{"bitRate":[64,128,160,192,256,384,512],"frameRate":[15,10,7,4]}}]}})
    }

    #[test]
    fn enc_snaps_to_allowed_values() {
        let p = json!({"video":{"video1":{"fps":15,"bitRateVbrMax":5_000_000},
            "video2":{"fps":12,"bitRateVbrMax":300_000},"video3":{"fps":5,"bitRateVbrMax":1}}});
        let s = enc(&p, &cam_enc());
        assert_eq!(s.len(), 1);
        let e = &s[0].obj;
        assert_eq!(e["mainStream"]["bitRate"], 5120);
        assert_eq!(e["mainStream"]["frameRate"], 15);
        assert_eq!(e["subStream"]["frameRate"], 10);
        assert_eq!(e["subStream"]["bitRate"], 256);
        assert_eq!(e["audio"], 1);
        // Snapped to what it has already: no SetEnc.
        let p = json!({"video":{"video1":{"fps":21,"bitRateVbrMax":4_000_000},
            "video2":{"fps":9,"bitRateVbrMax":256_000}}});
        assert!(enc(&p, &cam_enc()).is_empty());
        let p = json!({"video":{"video1":{"fps":20},"video2":{"fps":10}}});
        let e = &enc(&p, &cam_enc())[0].obj;
        assert_eq!(e["mainStream"]["bitRate"], 4096);
        assert_eq!(e["subStream"]["bitRate"], 512, "Protect doesn't choose it");
    }

    #[test]
    fn enc_audio_volume() {
        let s = enc(&json!({"audio":{"bitRate":64000,"volume":0}}), &cam_enc());
        assert_eq!(s[0].obj["audio"], 0);
        assert!(enc(&json!({"audio":{"bitRate":64000,"volume":100}}), &cam_enc()).is_empty());
    }

    #[test]
    fn snap_ties_go_low() {
        assert_eq!(snap(&json!([15, 10, 7, 4]), 12), Some(10));
        assert_eq!(snap(&json!([15, 10, 7, 4]), 13), Some(15));
        assert_eq!(snap(&json!([15, 10]), 12), Some(10)); // 2 and 3 apart
        assert_eq!(snap(&json!([10, 14]), 12), Some(10)); // tie
        assert_eq!(snap(&json!("x"), 12), None);
    }

    #[test]
    fn full_frame_and_half_zones() {
        let full = poly(&[0., 0., 1000., 0., 1000., 1000., 0., 1000.]);
        let t = rasterize(&[&full], &[]);
        assert_eq!(t.len(), 4800);
        assert_eq!(t.matches('1').count(), 4800);

        let left = poly(&[0., 0., 500., 0., 500., 1000., 0., 1000.]);
        let t = rasterize(&[&left], &[]);
        assert_eq!(t.matches('1').count(), 40 * 60);
        for row in t.as_bytes().chunks(80) {
            assert!(row[..40].iter().all(|c| *c == b'1'));
            assert!(row[40..].iter().all(|c| *c == b'0'));
        }
        // Subtract a top strip.
        let top = poly(&[0., 0., 1000., 0., 1000., 100., 0., 100.]);
        let t = rasterize(&[&full], &[&top]);
        assert_eq!(t.matches('0').count(), 80 * 6); // rows 0..=5 centre < 100
    }

    fn cam_md() -> Value {
        json!({"channel":0,"newSens":{"sens":[{"id":0,"sensitivity":10},{"id":1,"sensitivity":10}],
            "sensDef":10},"scope":{"cols":80,"rows":60,"table":"0".repeat(4800)},"useNewSens":1})
    }

    #[test]
    fn motion_zone_and_sensitivity() {
        assert_eq!(md_sens(50.0), 26);
        assert_eq!(md_sens(100.0), 1);
        assert_eq!(md_sens(0.0), 50);
        // The captured message: full frame, level 50.
        let p = json!({"enable":false,"zones":{"1":{"coord":[0,0,1000,0,1000,1000,0,1000],
            "level":50,"triggerLight":true}}});
        let s = motion(&p, &cam_md());
        assert_eq!(s.len(), 1);
        let m = &s[0].obj;
        assert_eq!(m["scope"]["table"].as_str().unwrap(), "1".repeat(4800));
        assert_eq!(m["newSens"]["sensDef"], 26);
        assert_eq!(m["newSens"]["sens"][1]["sensitivity"], 26);
        assert_eq!(m["useNewSens"], 1);
        // Already there: nothing to set.
        let mut cam = cam_md();
        cam["scope"]["table"] = json!("1".repeat(4800));
        cam["newSens"] = json!({"sens":[{"id":0,"sensitivity":26}],"sensDef":26});
        assert!(motion(&p, &cam).is_empty());
        // No zones: motion untouched.
        assert!(motion(&json!({"zones":{}}), &cam_md()).is_empty());
    }

    #[test]
    fn smart_detect_wants() {
        // The captured message: one full-frame zone for person, vehicle, animal.
        let p = json!({"zones":{"1":{"coord":[0,0,1000,0,1000,1000,0,1000],"sensitivity":50,
            "objectTypes":["person","vehicle","animal"]}},"excludeZones":{}});
        let w = wants(&p);
        let types: Vec<_> = w.iter().map(|w| w.ai_type).collect();
        assert_eq!(types, ["people", "vehicle", "dog_cat"]);
        assert!(w.iter().all(|w| w.area == "1".repeat(4800)));
        assert!(w.iter().all(|w| w.sensitivity == Some(50)));

        let cam = json!({"ai_type":"people","channel":0,"max_target_height":0.0,
            "scope":{"area":"1".repeat(4800),"cols":80,"rows":60},"sensitivity":60,"stay_time":3});
        let s = plan_ai(&w[0], &cam);
        assert_eq!(s[0].key, "AiAlarm");
        assert_eq!(s[0].obj["sensitivity"], 50);
        assert_eq!(s[0].obj["stay_time"], 3);
        let mut same = cam.clone();
        same["sensitivity"] = json!(50);
        assert!(plan_ai(&w[0], &same).is_empty());
    }

    #[test]
    fn smart_detect_zones_by_type_and_exclusion() {
        let p = json!({
            "zones":{
                "1":{"coord":[0,0,500,0,500,1000,0,1000],"sensitivity":30,"objectTypes":["person"]},
                "2":{"coord":[500,0,1000,0,1000,1000,500,1000],"sensitivity":80,"objectTypes":["person","animal"]}},
            "excludeZones":{"1":{"coord":[0,0,1000,0,1000,500,0,500]}}});
        let w = wants(&p);
        assert_eq!(w.len(), 2); // no vehicle zone: left alone
        assert_eq!(w[0].ai_type, "people");
        assert_eq!(w[0].sensitivity, Some(80));
        assert_eq!(w[0].area.matches('1').count(), 80 * 30); // lower half only
        assert_eq!(w[1].ai_type, "dog_cat");
        assert_eq!(w[1].sensitivity, Some(80));
        assert!(w[0].area.starts_with(&"0".repeat(80 * 30)));
    }
}
