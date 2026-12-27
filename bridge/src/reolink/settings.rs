//! Protect's settings ([`Change`]) applied to a Reolink through its
//! config store on the message bus (`store.rs`).
//!
//! Each change reads the structs it touches, changes the fields that differ
//! and writes back the structs that changed. The mapping functions (`plan_*`)
//! are pure: a change and the camera's structs in, the changed structs out.
//!
//! Protect's values win. On the bench camera the encoder, overlay, status
//! light, IR lights, picture, motion and AI settings visibly apply. Not
//! mapped: `icrSwitchMode`/`icrSensitivity`, Protect's bitrate OSD
//! (`enableStreamerStatsLevel`; Reolink has none), and the motion config's
//! four time-window schedule entries (Protect sends zones and sensitivity, no
//! schedule).

use anyhow::Result;

use super::bus::Bus;
use super::chime;
use super::config::{self, EncRange};
use super::fields::private_mask::Orientation;
use super::fields::*;
use super::store::{self, Family};
use crate::camera::settings::{
    Change, Corner, DetectZone, Encoding, Image, IrMode, MotionZone, Overlay, Polygon, Sound,
};
use crate::camera::ObjectType;

#[derive(Debug, Default)]
pub(super) struct Applied {
    /// The ones the camera refused ("note: error").
    pub failed: Vec<String>,
    /// The picture settings as read from the camera on the way.
    pub image: Option<Image>,
}

impl Applied {
    fn record(&mut self, note: String, r: Result<()>) {
        match r {
            // "ISP_ADVANCE irLights Off (was Auto)"
            Ok(()) => tracing::info!("reolink: set {note}"),
            Err(e) => self.failed.push(format!("{note}: {e:#}")),
        }
    }
}

/// One of the camera's config structs and what was changed in it.
struct Edit {
    family: &'static Family,
    data: Vec<u8>,
    notes: Vec<String>,
}

impl Edit {
    fn new(family: &'static Family, data: Vec<u8>) -> Self {
        Edit {
            family,
            data,
            notes: Vec::new(),
        }
    }

    async fn read(bus: &Bus, family: &'static Family) -> Result<Self> {
        Ok(Edit::new(family, store::read(bus, family).await?))
    }

    /// Write it back if anything changed; false if the camera refused it.
    async fn write(self, bus: &Bus, out: &mut Applied) -> bool {
        if self.notes.is_empty() {
            return true;
        }
        let note = format!("{} {}", self.family.name, self.notes.join(", "));
        let r = store::write(bus, self.family, self.data).await;
        let ok = r.is_ok();
        out.record(note, r.map(drop));
        ok
    }

    /// Set `field` to `new`; true if it differed.
    fn set<T: Stored>(&mut self, field: &Field<T>, new: T) -> Result<bool> {
        let was = field.get(&self.data)?;
        if was == new {
            return Ok(false);
        }
        field.put(&mut self.data, &new)?;
        self.notes.push(format!("{} {new} (was {was})", field.name));
        Ok(true)
    }
}

/// Read what `change` touches from the camera and set what differs.
pub(super) async fn apply(bus: &Bus, change: &Change) -> Result<Applied> {
    config::wait_connected(bus).await?;
    let mut out = Applied::default();
    let mut edits = Vec::new();
    match change {
        Change::Image(img) => {
            let mut base = Edit::read(bus, &store::ISP_BASE).await?;
            let mut advance = Edit::read(bus, &store::ISP_ADVANCE).await?;
            out.image = Some(image_view(&base.data, &advance.data)?);
            let was = Orientation::of(&base.data)?;
            plan_image(img, &mut base, &mut advance)?;
            let now = Orientation::of(&base.data)?;
            advance.write(bus, &mut out).await;
            if base.write(bus, &mut out).await && now != was {
                let mut e = Edit::read(bus, &store::PRIVATE_MASK).await?;
                turn_masks(was, now, &mut e)?;
                edits.push(e);
            }
        }
        Change::PrivacyMasks(m) => {
            let turned = Orientation::of(&store::read(bus, &store::ISP_BASE).await?)?;
            let mut e = Edit::read(bus, &store::PRIVATE_MASK).await?;
            plan_masks(m, turned, &mut e)?;
            edits.push(e);
        }
        Change::Overlay(o) => {
            let mut e = Edit::read(bus, &store::OSD).await?;
            plan_overlay(o, &mut e)?;
            edits.push(e);
        }
        Change::Sound(s) => {
            let mut led = Edit::read(bus, &store::POWER_LED).await?;
            let mut audio = Edit::read(bus, &store::AUDIO_CUSTOM).await?;
            if let Some(on) = s.chime {
                match chime::set_button(bus, on).await {
                    Ok(Some(note)) => out.record(note, Ok(())),
                    Ok(None) => {}
                    Err(e) => out.record("chime button ring".into(), Err(e)),
                }
            }
            plan_sound(s, &mut led, &mut audio)?;
            edits.extend([led, audio]);
        }
        Change::Name(n) => {
            let mut device = Edit::read(bus, &store::DEV_NAME).await?;
            let mut overlay = Edit::read(bus, &store::OSD).await?;
            device.set(&dev_name::NAME, Name::new(n))?;
            overlay.set(&osd::NAME, Name::new(n))?;
            edits.extend([device, overlay]);
        }
        Change::Encoding(p) => {
            let mut e = Edit::read(bus, &store::ENC).await?;
            plan_encoding(p, &mut e)?;
            edits.push(e);
        }
        Change::MotionZones(z) => {
            let mut e = Edit::read(bus, &store::MD).await?;
            plan_motion(z, &mut e)?;
            edits.push(e);
        }
        Change::DetectZones { zones, exclude } => {
            let mut types = Edit::read(bus, &store::AI_CFG).await?;
            plan_detect_type(zones, &mut types)?;
            edits.push(types);
            for w in ai_wants(zones, exclude) {
                let mut e = Edit::read(bus, w.family).await?;
                e.set(&ai_alarm::AREA, w.area)?;
                if let Some(s) = w.sensitivity {
                    e.set(&ai_alarm::SENSITIVITY, s)?;
                }
                edits.push(e);
            }
        }
    }
    for e in edits {
        e.write(bus, &mut out).await;
    }
    Ok(out)
}

fn max_of(it: impl Iterator<Item = f64>) -> Option<f64> {
    it.reduce(f64::max)
}

/// 0..100 -> Reolink 0..255 (bright/contrast/saturation/sharpen).
fn to_cam(v: u8) -> u32 {
    (f64::from(v.min(100)) * 255.0 / 100.0).round() as u32
}

/// Reolink 0..255 -> 0..100.
fn to_level(v: u32) -> u8 {
    (f64::from(v.min(255)) * 100.0 / 255.0).round() as u8
}

/// Protect's night-vision threshold (0..10, 10 the darkest) -> Reolink's
/// (100..0 in steps of 10).
fn threshold_to_cam(v: u8) -> u32 {
    u32::from(10 - v.min(10)) * 10
}

fn threshold_from_cam(v: u32) -> u8 {
    10 - (v / 10).min(10) as u8
}

/// On is the IR LEDs with the IR-cut filter out (black and white). Off keeps
/// colour with the LEDs off; FilterOnly keeps day/night Auto with the LEDs
/// off. Hue (`ispHue` permit 0) and wdr are left alone.
fn ir_mode_to_cam(mode: IrMode) -> (IrLights, DayNight) {
    match mode {
        IrMode::Auto => (IrLights::AUTO, DayNight::AUTO),
        IrMode::On => (IrLights::AUTO, DayNight::BLACK_WHITE),
        IrMode::Off => (IrLights::OFF, DayNight::COLOR),
        IrMode::FilterOnly => (IrLights::OFF, DayNight::AUTO),
    }
}

/// The camera's state as an IrMode (the reverse of the above).
fn ir_mode_from_cam(ir: IrLights, day_night: DayNight) -> IrMode {
    match (ir, day_night) {
        (_, DayNight::BLACK_WHITE) => IrMode::On,
        (IrLights::OFF, DayNight::COLOR) => IrMode::Off,
        (IrLights::OFF, _) => IrMode::FilterOnly,
        _ => IrMode::Auto,
    }
}

/// The picture settings in ISP_BASE and ISP_ADVANCE.
fn image_view(base: &[u8], advance: &[u8]) -> Result<Image> {
    let level = |f: Field<u32>| anyhow::Ok(Some(to_level(f.get(base)?)));
    Ok(Image {
        brightness: level(isp_base::BRIGHT)?,
        contrast: level(isp_base::CONTRAST)?,
        saturation: level(isp_base::SATURATION)?,
        sharpness: level(isp_base::SHARPEN)?,
        flip: Some(isp_base::ROTATION.get(base)?),
        mirror: Some(isp_base::MIRRORING.get(base)?),
        ir: Some(ir_mode_from_cam(
            isp_advance::IR_LIGHTS.get(advance)?,
            isp_advance::DAY_NIGHT.get(advance)?,
        )),
        ir_threshold: Some(threshold_from_cam(
            isp_advance::DAY_NIGHT_THRESHOLD.get(advance)?,
        )),
    })
}

/// The levels are compared on 0..100, so the camera's 128 equals 50.
fn plan_image(p: &Image, base: &mut Edit, advance: &mut Edit) -> Result<()> {
    if let Some(mode) = p.ir {
        let (ir, day_night) = ir_mode_to_cam(mode);
        advance.set(&isp_advance::IR_LIGHTS, ir)?;
        advance.set(&isp_advance::DAY_NIGHT, day_night)?;
    }
    if let Some(v) = p.ir_threshold {
        advance.set(&isp_advance::DAY_NIGHT_THRESHOLD, threshold_to_cam(v))?;
    }
    if let Some(f) = p.flip {
        base.set(&isp_base::ROTATION, f)?;
    }
    if let Some(m) = p.mirror {
        base.set(&isp_base::MIRRORING, m)?;
    }
    for (want, field) in [
        (p.brightness, isp_base::BRIGHT),
        (p.contrast, isp_base::CONTRAST),
        (p.saturation, isp_base::SATURATION),
        (p.sharpness, isp_base::SHARPEN),
    ] {
        let Some(want) = want else { continue };
        if to_level(field.get(&base.data)?) != want {
            base.set(&field, to_cam(want))?;
        }
    }
    Ok(())
}

/// The camera has a position each for the time and the name, Protect one for
/// all. The name drawn is the device's, which follows Protect's camera name.
/// With both shown the name goes beside the time, so they don't overlap: the
/// layout depends only on the position and what is shown. The logo has no
/// position; the bitrate/debug overlay has no Reolink equivalent.
fn plan_overlay(o: &Overlay, e: &mut Edit) -> Result<()> {
    if let Some(on) = o.date {
        e.set(&osd::TIME_ON, on)?;
    }
    if let Some(name) = &o.name {
        e.set(&osd::NAME_ON, !name.is_empty())?;
    }
    if let Some(on) = o.logo {
        e.set(&osd::WATERMARK, on)?;
    }
    let time = match o.position {
        Some(Corner::TopLeft) => OsdPos::TOP_LEFT,
        Some(Corner::TopRight) => OsdPos::TOP_RIGHT,
        Some(Corner::BottomLeft) => OsdPos::BOTTOM_LEFT,
        Some(Corner::BottomRight) => OsdPos::BOTTOM_RIGHT,
        None => osd::TIME_POS.get(&e.data)?,
    };
    let both = osd::TIME_ON.get(&e.data)? && osd::NAME_ON.get(&e.data)?;
    e.set(&osd::TIME_POS, time)?;
    e.set(&osd::NAME_POS, if both { time.beside() } else { time })?;
    Ok(())
}

/// The chime is the doorbell's own ring here; `chime::set_button` does the
/// paired ones.
fn plan_sound(s: &Sound, led: &mut Edit, audio: &mut Edit) -> Result<()> {
    if let Some(on) = s.status_light {
        let light = if on {
            DoorbellLight::ON
        } else {
            DoorbellLight::OFF
        };
        led.set(&power_led::DOORBELL_LIGHT, light)?;
    }
    if let Some(v) = s.speaker_volume {
        audio.set(&audio_custom::VOLUME, v.into())?;
    }
    if let Some(on) = s.chime {
        audio.set(&audio_custom::VISITOR_LOUDSPEAKER, on)?;
    }
    Ok(())
}

/// The allowed value nearest `want` (the lower on a tie).
fn snap(allowed: &[u32], want: u32) -> Option<u32> {
    allowed
        .iter()
        .copied()
        .min_by_key(|v| (v.abs_diff(want), *v))
}

/// High is the main stream, medium the sub stream, which low shares. Protect
/// 7.4.114 sends a bitrate only for video1, so the sub stream gets its highest.
/// Each change restarts the camera's encoder, so only a snapped value that
/// differs is set.
fn plan_encoding(p: &Encoding, e: &mut Edit) -> Result<()> {
    let sub_bitrate = p
        .medium
        .max_bitrate
        .or(p.medium.fps.is_some().then_some(u32::MAX));
    for (fps, bps, stream, range) in [
        (p.high.fps, p.high.max_bitrate, enc::MAIN, EncRange::MAIN),
        (p.medium.fps, sub_bitrate, enc::SUB, EncRange::SUB),
    ] {
        if let Some(v) = fps.and_then(|v| snap(range.frame_rates, v)) {
            e.set(&stream.frame_rate, v)?;
        }
        // To the nearest kbps.
        let kbps = bps.map(|v| v / 1000 + u32::from(v % 1000 >= 500));
        if let Some(v) = kbps.and_then(|v| snap(range.bit_rates, v)) {
            e.set(&stream.bit_rate, v)?;
        }
    }
    if let Some(on) = p.audio {
        // The main stream's decides, as in the stock HTTP API.
        if e.set(&enc::MAIN.audio, on)? {
            e.set(&enc::SUB.audio, on)?;
        }
    }
    Ok(())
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

/// A cell is on when its centre is inside any `on` polygon and no `off` one.
/// Polygons with fewer than 3 points cover nothing.
fn rasterize(on: &[&Polygon], off: &[Polygon]) -> Grid {
    let covers = |p: &Polygon, x, y| p.len() >= 3 && inside(p, x, y);
    Grid::new(|col, row| {
        let x = (col as f64 + 0.5) * 1000.0 / Grid::COLS as f64;
        let y = (row as f64 + 0.5) * 1000.0 / Grid::ROWS as f64;
        on.iter().any(|p| covers(p, x, y)) && !off.iter().any(|p| covers(p, x, y))
    })
}

/// The rectangles to set: each mask's bounding box (the camera only takes
/// rectangles: the bridge reports `rectangleOnly`), in order, at most
/// [`private_mask::AREAS`].
fn mask_rects(masks: &[Polygon]) -> Vec<private_mask::Rect> {
    let mut rects: Vec<_> = masks
        .iter()
        .filter(|m| m.len() >= 3)
        .filter_map(|pts| {
            let (mut x0, mut y0, mut x1, mut y1) = (1000, 1000, 0, 0);
            for &(x, y) in pts {
                let [x, y] = [x, y].map(|v| v.clamp(0.0, 1000.0).round() as u32);
                (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
            }
            (x1 > x0 && y1 > y0).then(|| [x0, y0, x1 - x0, y1 - y0])
        })
        .collect();
    if rects.len() > private_mask::AREAS {
        tracing::warn!(
            "reolink: {} privacy masks, the camera takes {}; the rest are left off",
            rects.len(),
            private_mask::AREAS
        );
        rects.truncate(private_mask::AREAS);
    }
    rects
}

fn plan_masks(masks: &[Polygon], turned: Orientation, e: &mut Edit) -> Result<()> {
    let want = mask_rects(masks);
    let have = private_mask::load(&e.data, turned)?;
    // Within a few thousandths: the camera may keep them at its own scale.
    let same = want.len() == have.len()
        && want
            .iter()
            .flatten()
            .zip(have.iter().flatten())
            .all(|(a, b)| a.abs_diff(*b) <= 3);
    if !same {
        private_mask::store(&mut e.data, &want, turned)?;
        e.notes.push(format!("areas {want:?} (was {have:?})"));
    }
    Ok(())
}

/// Protect's masks are on the picture as shown, so they stay where they are
/// in it when the picture turns, also if Protect doesn't send them again.
fn turn_masks(was: Orientation, now: Orientation, e: &mut Edit) -> Result<()> {
    let areas = private_mask::load(&e.data, was)?;
    if !areas.is_empty() {
        private_mask::store(&mut e.data, &areas, now)?;
        e.notes.push(format!("areas {areas:?} (picture turned)"));
    }
    Ok(())
}

/// Motion sensitivity 0..100 -> Reolink's 50..1.
fn md_sens(level: f64) -> MdSens {
    MdSens((51.0 - (level / 2.0).round()).clamp(1.0, 50.0) as u32)
}

/// The area is every zone's, the sensitivity (the default and every schedule
/// entry) the most sensitive zone's. No zone with an area: untouched.
fn plan_motion(zs: &[MotionZone], e: &mut Edit) -> Result<()> {
    let polys: Vec<_> = zs
        .iter()
        .map(|z| &z.area)
        .filter(|a| a.len() >= 3)
        .collect();
    if polys.is_empty() {
        return Ok(());
    }
    e.set(&md::AREA, rasterize(&polys, &[]))?;
    if let Some(level) = max_of(zs.iter().filter_map(|z| z.sensitivity)) {
        for field in [md::SENS_DEFAULT].iter().chain(&md::SENS) {
            e.set(field, md_sens(level))?;
        }
    }
    Ok(())
}

struct AiWant {
    family: &'static Family,
    area: Grid,
    sensitivity: Option<u32>,
}

/// `detect_type` bit for dog/cat (Protect's animal), as `device`'s
/// `FUN_00027930` checks it.
const AI_ANIMAL_BIT: u32 = 1 << 22;

fn plan_detect_type(zones: &[DetectZone], e: &mut Edit) -> Result<()> {
    let animal = zones
        .iter()
        .any(|z| z.objects.contains(&ObjectType::Animal));
    let others = ai_cfg::DETECT_TYPE.get(&e.data)? & !AI_ANIMAL_BIT;
    let want = others | if animal { AI_ANIMAL_BIT } else { 0 };
    e.set(&ai_cfg::DETECT_TYPE, want)?;
    Ok(())
}

/// Package is left alone.
const AI_FAMILIES: [(&Family, ObjectType); 3] = [
    (&store::AI_PEOPLE, ObjectType::Person),
    (&store::AI_VEHICLE, ObjectType::Vehicle),
    (&store::AI_DOG_CAT, ObjectType::Animal),
];

/// Per AI type: the union of the zones listing its object type minus every
/// exclusion, and the highest of those zones' sensitivity (0..100, same
/// direction). Types no zone lists are left alone.
fn ai_wants(zones: &[DetectZone], exclude: &[Polygon]) -> Vec<AiWant> {
    AI_FAMILIES
        .iter()
        .filter_map(|(family, object)| {
            let mine: Vec<_> = zones
                .iter()
                .filter(|z| z.objects.contains(object))
                .collect();
            if mine.is_empty() {
                return None;
            }
            let on: Vec<_> = mine.iter().map(|z| &z.area).collect();
            Some(AiWant {
                family,
                area: rasterize(&on, exclude),
                sensitivity: max_of(mine.iter().filter_map(|z| z.sensitivity))
                    .map(|s| s.round().clamp(0.0, 100.0) as u32),
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protect::settings as ps;
    use serde_json::{json, Value};

    // Protect's payloads (7.4.114's own, captured), through the Protect side's
    // parser, as the camera gets them.

    const UPRIGHT: Orientation = Orientation {
        mirrored: false,
        flipped: false,
    };

    fn blank(family: &'static Family) -> Edit {
        Edit::new(family, vec![0; family.len])
    }

    /// The same struct with nothing changed in it yet.
    fn again(e: &Edit) -> Edit {
        Edit::new(e.family, e.data.clone())
    }

    fn cam<T: Stored>(e: &mut Edit, field: &Field<T>, v: T) {
        field.put(&mut e.data, &v).unwrap();
    }

    fn get<T: Stored>(e: &Edit, field: &Field<T>) -> T {
        field.get(&e.data).unwrap()
    }

    /// ISP_BASE and ISP_ADVANCE as the camera ships: levels in the middle,
    /// everything else Auto or off.
    fn cam_image() -> (Edit, Edit) {
        let mut base = blank(&store::ISP_BASE);
        for f in [
            isp_base::BRIGHT,
            isp_base::CONTRAST,
            isp_base::SATURATION,
            isp_base::SHARPEN,
        ] {
            cam(&mut base, &f, 128);
        }
        (base, blank(&store::ISP_ADVANCE))
    }

    fn image(p: &Value) -> (Edit, Edit) {
        let (mut base, mut advance) = cam_image();
        plan_image(&ps::image(p).unwrap_or_default(), &mut base, &mut advance).unwrap();
        (base, advance)
    }

    fn masks(p: &Value, e: &Edit) -> Edit {
        let mut e = again(e);
        plan_masks(&ps::masks(p).unwrap_or_default(), UPRIGHT, &mut e).unwrap();
        e
    }

    fn overlay(p: &Value, e: &Edit) -> Edit {
        let mut e = again(e);
        plan_overlay(&ps::overlay(p).unwrap(), &mut e).unwrap();
        e
    }

    fn encoding(p: &Value, e: &Edit) -> Edit {
        let mut e = again(e);
        plan_encoding(&ps::encoding(p).unwrap(), &mut e).unwrap();
        e
    }

    fn motion(p: &Value, e: &Edit) -> Edit {
        let mut e = again(e);
        plan_motion(&ps::motion_zones(p).unwrap_or_default(), &mut e).unwrap();
        e
    }

    fn poly(coord: &[f64]) -> Polygon {
        coord.chunks(2).map(|c| (c[0], c[1])).collect()
    }

    fn protect_isp() -> Value {
        json!({"masks":{"0":null},"aeMode":"auto","irLedMode":"auto","irLedLevel":215,
            "wdr":1,"brightness":50,"contrast":50,"hue":50,"saturation":50,"sharpness":50,
            "denoise":50,"mirror":0,"flip":0})
    }

    #[test]
    fn masks_become_bounding_rectangles() {
        let off = blank(&store::PRIVATE_MASK);
        // Protect's "no masks" against a camera without any: nothing to do.
        assert!(masks(&protect_isp(), &off).notes.is_empty());
        let p = json!({"masks":{"color":[0,128,128],
            "7":{"update":false,"coord":[600,100,900,100,900,300,600,300,600,100]},
            "3":{"update":true,"coord":[100,200,400,250,300,600,100,200]}}});
        let on = masks(&p, &off);
        // In zone-id order; a polygon becomes its bounding box.
        let rects = [[100, 200, 300, 400], [600, 100, 300, 200]];
        assert_eq!(private_mask::load(&on.data, UPRIGHT).unwrap(), rects);
        assert_eq!(
            on.notes,
            ["areas [[100, 200, 300, 400], [600, 100, 300, 200]] (was [])"]
        );
        // The camera already has them, to a few thousandths: nothing to do.
        assert!(masks(&p, &on).notes.is_empty());
        let mut near = again(&on);
        private_mask::store(&mut near.data, &[[102, 199, 300, 400], rects[1]], UPRIGHT).unwrap();
        assert!(masks(&p, &near).notes.is_empty());
        // Protect removed them: masking goes off.
        let none = masks(&protect_isp(), &on);
        assert_eq!(none.notes.len(), 1);
        assert!(private_mask::load(&none.data, UPRIGHT).unwrap().is_empty());
    }

    /// A mask stays on the same part of the picture whichever way it turns,
    /// whether or not Protect sends it again.
    #[test]
    fn masks_turn_with_the_picture() {
        let ways = [(false, false), (true, false), (false, true), (true, true)]
            .map(|(mirrored, flipped)| Orientation { mirrored, flipped });
        let shown = [[100, 200, 300, 400]];
        let sent = [poly(&[100., 200., 400., 200., 400., 600., 100., 600.])];
        for was in ways {
            for now in ways {
                let mut e = blank(&store::PRIVATE_MASK);
                turn_masks(was, now, &mut e).unwrap();
                assert!(e.notes.is_empty(), "no masks: nothing to do");
                plan_masks(&sent, was, &mut e).unwrap();
                assert_eq!(private_mask::load(&e.data, was).unwrap(), shown);
                let mut turned = again(&e);
                turn_masks(was, now, &mut turned).unwrap();
                assert_eq!(turned.notes.len(), 1);
                assert_eq!(private_mask::load(&turned.data, now).unwrap(), shown);
                plan_masks(&sent, now, &mut e).unwrap();
                assert_eq!(private_mask::load(&e.data, now).unwrap(), shown);
            }
        }
    }

    #[test]
    fn masks_to_the_edge_stay_in_the_picture() {
        let m = poly(&[500.5, 0., 1000., 0., 1000., 999.5, 500.5, 999.5]);
        assert_eq!(mask_rects(&[m]), [[501, 0, 499, 1000]]);
    }

    #[test]
    fn at_most_four_masks() {
        let mut z = serde_json::Map::new();
        for i in 1..=6 {
            let x = i * 100;
            z.insert(i.to_string(), json!({"coord":[x,0,x+50,0,x+50,50,x,50]}));
        }
        let e = masks(&json!({ "masks": z }), &blank(&store::PRIVATE_MASK));
        assert_eq!(private_mask::load(&e.data, UPRIGHT).unwrap().len(), 4);
    }

    #[test]
    fn image_equal_is_a_no_op() {
        for p in [protect_isp(), json!({})] {
            let (base, advance) = image(&p);
            assert!(base.notes.is_empty(), "{:?}", base.notes);
            // The threshold isn't in it.
            assert!(advance.notes.is_empty(), "{:?}", advance.notes);
        }
    }

    #[test]
    fn ir_modes() {
        for (mode, ir, day_night) in [
            ("auto", IrLights::AUTO, DayNight::AUTO),
            ("on", IrLights::AUTO, DayNight::BLACK_WHITE),
            ("off", IrLights::OFF, DayNight::COLOR),
            ("autoFilterOnly", IrLights::OFF, DayNight::AUTO),
        ] {
            let (base, e) = image(&json!({ "irLedMode": mode }));
            assert!(base.notes.is_empty());
            assert_eq!(get(&e, &isp_advance::IR_LIGHTS), ir, "{mode}");
            assert_eq!(get(&e, &isp_advance::DAY_NIGHT), day_night, "{mode}");
            assert_eq!(
                ir_mode_to_cam(ir_mode_from_cam(ir, day_night)),
                (ir, day_night)
            );
        }
        let (_, e) = image(&json!({"irLedMode":"off"}));
        assert_eq!(
            e.notes,
            ["irLights Off (was Auto)", "dayNight Color (was Auto)"]
        );
    }

    #[test]
    fn image_flip_mirror_and_levels() {
        let p = json!({"flip":1,"mirror":true,"brightness":70,"contrast":50,"sharpness":0});
        let (base, advance) = image(&p);
        assert!(advance.notes.is_empty());
        assert!(get(&base, &isp_base::ROTATION));
        assert!(get(&base, &isp_base::MIRRORING));
        assert_eq!(get(&base, &isp_base::BRIGHT), 179);
        assert_eq!(get(&base, &isp_base::CONTRAST), 128);
        assert_eq!(get(&base, &isp_base::SHARPEN), 0);
        assert_eq!(base.notes.len(), 4);
        let v = image_view(&base.data, &advance.data).unwrap();
        assert_eq!(v.brightness, Some(70));
        assert_eq!(v.contrast, Some(50));
        assert_eq!((v.flip, v.mirror), (Some(true), Some(true)));
        assert_eq!(v.ir, Some(IrMode::Auto));
        assert_eq!(v.ir_threshold, Some(10));
    }

    #[test]
    fn custom_night_threshold() {
        let (_, e) = image(&json!({"icrSwitchMode":"sensitivity","icrCustomValue":7}));
        assert_eq!(get(&e, &isp_advance::DAY_NIGHT_THRESHOLD), 30);
        for v in 0..=10 {
            assert_eq!(threshold_from_cam(threshold_to_cam(v)), v);
        }
    }

    #[test]
    fn image_scale_round_trips() {
        for v in 0..=100 {
            assert_eq!(to_level(to_cam(v)), v);
        }
        assert_eq!(to_cam(50), 128);
        assert_eq!(to_level(128), 50);
        assert_eq!(to_cam(100), 255);
    }

    fn cam_osd() -> Edit {
        let mut e = blank(&store::OSD);
        cam(&mut e, &osd::NAME_ON, true);
        cam(&mut e, &osd::NAME, Name::new("Camera1"));
        cam(&mut e, &osd::NAME_POS, OsdPos::BOTTOM_RIGHT);
        cam(&mut e, &osd::TIME_ON, true);
        cam(&mut e, &osd::TIME_POS, OsdPos::TOP_CENTER);
        cam(&mut e, &osd::WATERMARK, true);
        e
    }

    #[test]
    fn overlay_from_protect() {
        let p = json!({"_1":{"tag":"","enableDate":0,"enableLogo":1,"enableStreamerStatsLevel":0},
            "_2":{"tag":"x","enableDate":1},"datetimeFormat":"%Y-%m-%d  %r","overlayLocation":"topLeft"});
        let e = overlay(&p, &cam_osd());
        assert!(!get(&e, &osd::TIME_ON) && !get(&e, &osd::NAME_ON));
        assert!(get(&e, &osd::WATERMARK));
        assert_eq!(get(&e, &osd::TIME_POS), OsdPos::TOP_LEFT);
        assert_eq!(get(&e, &osd::NAME_POS), OsdPos::TOP_LEFT);
        // A tag turns the name on; the name itself stays the device's, and
        // it goes beside the time (Top Center).
        let mut c = cam_osd();
        cam(&mut c, &osd::NAME_ON, false);
        let e = overlay(&json!({"_1":{"tag":"Front"}}), &c);
        assert!(get(&e, &osd::NAME_ON));
        assert_eq!(get(&e, &osd::NAME), Name::new("Camera1"));
        assert_eq!(get(&e, &osd::NAME_POS), OsdPos::TOP_RIGHT);
        // Both on in one corner: the name moves to the center.
        let p = json!({"_1":{"tag":"Camera1","enableDate":1,"enableLogo":true},
            "overlayLocation":"bottomRight"});
        let e = overlay(&p, &cam_osd());
        assert_eq!(get(&e, &osd::TIME_POS), OsdPos::BOTTOM_RIGHT);
        assert_eq!(get(&e, &osd::NAME_POS), OsdPos::BOTTOM_CENTER);
        assert!(overlay(&p, &e).notes.is_empty());
        // The date off: the name goes back to the chosen corner.
        let p = json!({"_1":{"tag":"Camera1","enableDate":0},"overlayLocation":"bottomRight"});
        let e = overlay(&p, &e);
        assert_eq!(get(&e, &osd::NAME_POS), OsdPos::BOTTOM_RIGHT);
    }

    /// The status light, the speaker's volume and whether the doorbell rings
    /// after `p`, and how many of them changed.
    fn sound(p: &Value, volume: u32, restore: u8) -> (DoorbellLight, u32, bool, usize) {
        let (mut led, mut audio) = (blank(&store::POWER_LED), blank(&store::AUDIO_CUSTOM));
        cam(&mut led, &power_led::DOORBELL_LIGHT, DoorbellLight::ON);
        cam(&mut audio, &audio_custom::VOLUME, volume);
        cam(&mut audio, &audio_custom::VISITOR_LOUDSPEAKER, true);
        plan_sound(&ps::sound(p, restore).unwrap(), &mut led, &mut audio).unwrap();
        (
            get(&led, &power_led::DOORBELL_LIGHT),
            get(&audio, &audio_custom::VOLUME),
            get(&audio, &audio_custom::VISITOR_LOUDSPEAKER),
            led.notes.len() + audio.notes.len(),
        )
    }

    #[test]
    fn sound_and_led_parts() {
        const ON: DoorbellLight = DoorbellLight::ON;
        let p = json!({"ledFaceEnabled":1,"ledFaceAlwaysOnWhenManaged":1,"speakerEnabled":1,
            "systemSoundsEnabled":0,"speakerVolume":100,"welcomeType":"text","ringVolume":100});
        assert_eq!(sound(&p, 100, 100), (ON, 100, true, 0));
        let p = json!({"ledFaceEnabled":0});
        assert_eq!(sound(&p, 100, 100), (DoorbellLight::OFF, 100, true, 1));
        let p = json!({"speakerEnabled":0,"speakerVolume":80,"ringVolume":0});
        assert_eq!(sound(&p, 100, 100), (ON, 0, false, 2));
        let p = json!({"speakerVolume":35});
        assert_eq!(sound(&p, 100, 100), (ON, 35, true, 1));
    }

    #[test]
    fn speaker_enabled_restores_the_last_volume() {
        let volume = |p| sound(&p, 0, 80).1;
        assert_eq!(volume(json!({"speakerEnabled":1})), 80);
        // An explicit volume wins; nothing named leaves it alone.
        assert_eq!(volume(json!({"speakerEnabled":1,"speakerVolume":40})), 40);
        assert_eq!(volume(json!({"ringVolume":100})), 0);
    }

    fn cam_enc() -> Edit {
        let mut e = blank(&store::ENC);
        for (s, fps, kbps) in [(enc::MAIN, 20, 4096), (enc::SUB, 10, 256)] {
            cam(&mut e, &s.frame_rate, fps);
            cam(&mut e, &s.bit_rate, kbps);
            cam(&mut e, &s.audio, true);
        }
        e
    }

    #[test]
    fn encoding_snaps_to_allowed_values() {
        let p = json!({"video":{"video1":{"fps":15,"bitRateVbrMax":5_000_000},
            "video2":{"fps":12,"bitRateVbrMax":300_000},"video3":{"fps":5,"bitRateVbrMax":1}}});
        let e = encoding(&p, &cam_enc());
        assert_eq!(get(&e, &enc::MAIN.bit_rate), 5120);
        assert_eq!(get(&e, &enc::MAIN.frame_rate), 15);
        assert_eq!(get(&e, &enc::SUB.frame_rate), 10);
        assert_eq!(get(&e, &enc::SUB.bit_rate), 256);
        assert_eq!(e.notes.len(), 2);
        // Snapped to what it has already: nothing to set.
        let p = json!({"video":{"video1":{"fps":21,"bitRateVbrMax":4_000_000},
            "video2":{"fps":9,"bitRateVbrMax":256_000}}});
        assert!(encoding(&p, &cam_enc()).notes.is_empty());
        let p = json!({"video":{"video1":{"fps":20},"video2":{"fps":10}}});
        let e = encoding(&p, &cam_enc());
        assert_eq!(get(&e, &enc::MAIN.bit_rate), 4096);
        assert_eq!(
            get(&e, &enc::SUB.bit_rate),
            512,
            "Protect doesn't choose it"
        );
    }

    #[test]
    fn encoding_audio() {
        let p = json!({"audio":{"bitRate":64000,"volume":0}});
        let e = encoding(&p, &cam_enc());
        assert!(!get(&e, &enc::MAIN.audio) && !get(&e, &enc::SUB.audio));
        let p = json!({"audio":{"bitRate":64000,"volume":100}});
        assert!(encoding(&p, &cam_enc()).notes.is_empty());
    }

    #[test]
    fn snap_ties_go_low() {
        assert_eq!(snap(&[15, 10, 7, 4], 12), Some(10));
        assert_eq!(snap(&[15, 10, 7, 4], 13), Some(15));
        assert_eq!(snap(&[10, 14], 12), Some(10)); // tie
        assert_eq!(snap(&[], 12), None);
    }

    #[test]
    fn full_frame_and_half_zones() {
        let full = poly(&[0., 0., 1000., 0., 1000., 1000., 0., 1000.]);
        assert_eq!(rasterize(&[&full], &[]), Grid::new(|_, _| true));
        let left = poly(&[0., 0., 500., 0., 500., 1000., 0., 1000.]);
        assert_eq!(rasterize(&[&left], &[]), Grid::new(|c, _| c < 40));
        // Subtract a top strip: rows 0..=5 have their centre above 100.
        let top = poly(&[0., 0., 1000., 0., 1000., 100., 0., 100.]);
        assert_eq!(rasterize(&[&full], &[top]), Grid::new(|_, r| r > 5));
    }

    #[test]
    fn motion_zone_and_sensitivity() {
        assert_eq!(md_sens(50.0), MdSens(26));
        assert_eq!(md_sens(100.0), MdSens(1));
        assert_eq!(md_sens(0.0), MdSens(50));
        // The captured message: full frame, level 50.
        let p = json!({"enable":false,"zones":{"1":{"coord":[0,0,1000,0,1000,1000,0,1000],
            "level":50,"triggerLight":true}}});
        let e = motion(&p, &blank(&store::MD));
        assert_eq!(get(&e, &md::AREA).on(), 4800);
        for f in [md::SENS_DEFAULT].iter().chain(&md::SENS) {
            assert_eq!(get(&e, f), MdSens(26));
        }
        assert_eq!(e.notes[0], "area 4800/4800 cells (was 0/4800 cells)");
        // Already there: nothing to set.
        assert!(motion(&p, &e).notes.is_empty());
        // No zones: motion untouched.
        assert!(motion(&json!({"zones":{}}), &e).notes.is_empty());
    }

    fn wants(p: &Value) -> Vec<(&'static str, Grid, Option<u32>)> {
        let (zones, exclude) = ps::detect_zones(p);
        ai_wants(&zones, &exclude)
            .into_iter()
            .map(|w| (w.family.name, w.area, w.sensitivity))
            .collect()
    }

    #[test]
    fn smart_detect_wants() {
        // The captured message: one full-frame zone for person, vehicle, animal.
        let p = json!({"zones":{"1":{"coord":[0,0,1000,0,1000,1000,0,1000],"sensitivity":50,
            "objectTypes":["person","vehicle","animal"]}},"excludeZones":{}});
        let full = || Grid::new(|_, _| true);
        assert_eq!(
            wants(&p),
            ["AI_PEOPLE", "AI_VEHICLE", "AI_DOG_CAT"].map(|f| (f, full(), Some(50)))
        );
    }

    #[test]
    fn smart_detect_zones_by_type_and_exclusion() {
        let p = json!({
            "zones":{
                "1":{"coord":[0,0,500,0,500,1000,0,1000],"sensitivity":30,"objectTypes":["person"]},
                "2":{"coord":[500,0,1000,0,1000,1000,500,1000],"sensitivity":80,"objectTypes":["person","animal"]}},
            "excludeZones":{"1":{"coord":[0,0,1000,0,1000,500,0,500]}}});
        assert_eq!(
            wants(&p),
            [
                // No vehicle zone: left alone.
                ("AI_PEOPLE", Grid::new(|_, r| r >= 30), Some(80)),
                ("AI_DOG_CAT", Grid::new(|c, r| c >= 40 && r >= 30), Some(80)),
            ]
        );
    }

    #[test]
    fn the_animal_bit_leaves_the_others() {
        let zone = |types: Value| {
            let p = json!({"zones":{"1":{"coord":[0,0,1000,0,1000,1000],"objectTypes":types}}});
            ps::detect_zones(&p).0
        };
        let mut e = blank(&store::AI_CFG);
        cam(&mut e, &ai_cfg::DETECT_TYPE, 0xc0000);
        plan_detect_type(&zone(json!(["animal"])), &mut e).unwrap();
        assert_eq!(e.notes, ["detect_type 4980736 (was 786432)"]);
        plan_detect_type(&zone(json!(["person"])), &mut e).unwrap();
        assert_eq!(get(&e, &ai_cfg::DETECT_TYPE), 0xc0000);
    }
}
