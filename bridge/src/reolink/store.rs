//! The camera's configuration over the message bus, in place of the HTTP
//! API's `Get*`/`Set*`.
//!
//! `router`'s config store (`CONF`) owns the settings as binary structs, one
//! per family: `MSG_CFG_<X>_GET` returns it, `MSG_CFG_<X>_SET` takes the whole
//! struct back, and the store pushes `MSG_CFG_<X>_NOTIFY` to every module
//! registered for it (at registration and after each change). Requests go to
//! module 1 (`AUTO`), which routes by message id, as `cgiserver` does.
//!
//! [`get`] and [`set`] speak the HTTP API's JSON (`GetIsp` -> `{"Isp": {..}}`,
//! `SetIsp` with the same object) for the fields mapped in [`CMDS`], so a
//! caller written against the HTTP API can switch over unchanged. Unmapped
//! bytes are kept as the camera has them. Offsets and encodings are measured
//! against the stock `cgiserver` under qemu (`firmware/re/bus.py fieldmap`).
//!
//! The bridge calls this through [`super::config`] when `reolink_bus`
//! is set: Protect's settings, the HTTPS port move, automatic
//! firmware updates and reboot go over the bus.

use anyhow::{bail, ensure, Context, Result};
use serde_json::{json, Map, Value};
use std::collections::HashMap;
use std::time::Duration;

use super::bus::Bus;
use super::le;

/// Module 1: the router delivers a request to whichever module owns the
/// message.
pub const AUTO: u32 = 1;
/// `ROTE`, the router's control module (reboot).
const ROTE: u32 = 52;
/// `MSG_POWER_RESET`: reboot. 140 bytes, `{u32 1, u32 1, zeros}` as
/// `cgiserver` sends it; the router then tells every module to exit.
const MSG_POWER_RESET: u32 = 1002;
const TIMEOUT: Duration = Duration::from_secs(8);

#[derive(Debug)]
pub struct Family {
    pub name: &'static str,
    pub notify: u32,
    pub set: u32,
    /// None: no GET message; the current value only comes as a NOTIFY.
    pub get: Option<u32>,
    pub len: usize,
}

macro_rules! fam {
    ($id:ident, $name:literal, $notify:literal, $set:literal, $get:expr, $len:literal) => {
        pub const $id: Family = Family {
            name: $name,
            notify: $notify,
            set: $set,
            get: $get,
            len: $len,
        };
    };
}

fam!(UPDATE, "UPDATE", 2012, 2011, None, 12);
fam!(REC, "REC", 2066, 2064, None, 40);
fam!(REC_TASK, "REC_TASK", 2065, 2063, None, 688);
fam!(SERV_BASIC, "SERV_BASIC", 2032, 2031, None, 724);
fam!(PRIVATE_MASK, "PRIVATE_MASK", 2082, 2081, Some(2084), 108);
fam!(OSD, "OSD", 2102, 2101, Some(2104), 88);
fam!(MD, "MD", 2122, 2121, Some(2125), 15740);
// The AI config (`ai.cfg`): smart_track @0, detect_type @4, ai_trace @8,
// ai_trace_type @12, run_pt @16, bai_info @20. `router`'s 2126 handler writes
// `/mnt/para/ai.cfg` and pushes 2128 to modules registered for it (`device`'s
// AI module copies all 24 bytes into its channel context). No GET message:
// read from the last notify. The default `detect_type` is person|vehicle
// (0xc0000), so animal (bit 22) is off until set.
fam!(AI_CFG, "AI_CFG", 2128, 2126, None, 24);
// Written to CONF directly, which pushes them to `device`: `cgiserver`'s
// SetIsp also sends a 9002 threshold message that fails (-13) without
// `device`.
fam!(ISP_ADVANCE, "ISP_ADVANCE", 2182, 2181, Some(2187), 420);
fam!(ISP_BASE, "ISP_BASE", 2184, 2183, Some(2188), 32);
fam!(ENC, "ENC", 2223, 2221, Some(2222), 268);
fam!(AUDIO_CUSTOM, "AUDIO_CUSTOM", 2275, 2274, None, 32);
fam!(DEV_NAME, "DEV_NAME", 2325, 2324, None, 32);
// Read-only device identity families (no SET message).
fam!(DEV_INFO, "DEV_INFO", 2326, 0, Some(2327), 32);
fam!(SYS_VERSION, "SYS_VERSION", 2328, 0, Some(2329), 384);
fam!(POWER_LED, "POWER_LED", 2331, 2330, Some(2332), 8);
fam!(AI_PEOPLE, "AI_PEOPLE", 2431, 2432, Some(2433), 15536);
fam!(AI_FACE, "AI_FACE", 2436, 2437, Some(2438), 15536);
fam!(AI_VEHICLE, "AI_VEHICLE", 2441, 2442, Some(2443), 15536);
fam!(AI_DOG_CAT, "AI_DOG_CAT", 2446, 2447, Some(2448), 15536);
fam!(AI_PACKAGE, "AI_PACKAGE", 2456, 2457, Some(2458), 15536);

/// The camera's Wi-Fi config (`link.cfg`): 804 bytes, pushed as NOTIFY at
/// registration and after each SET. `MSG_CFG_WIFI_DEF_GET` returns the
/// default, not the current struct, so there is no GET here; `wifi.rs` has
/// the layout and only changes the station SSID/key.
pub const WIFI: Family = Family {
    name: "WIFI",
    notify: super::wifi::MSG_CFG_WIFI_NOTIFY,
    set: super::wifi::MSG_CFG_WIFI_SET,
    get: None,
    len: super::wifi::CONFIG_LEN,
};

pub const FAMILIES: [&Family; 22] = [
    &UPDATE,
    &REC,
    &REC_TASK,
    &SERV_BASIC,
    &PRIVATE_MASK,
    &OSD,
    &MD,
    &AI_CFG,
    &ISP_ADVANCE,
    &ISP_BASE,
    &ENC,
    &AUDIO_CUSTOM,
    &DEV_NAME,
    &DEV_INFO,
    &SYS_VERSION,
    &POWER_LED,
    &AI_PEOPLE,
    &AI_FACE,
    &AI_VEHICLE,
    &AI_DOG_CAT,
    &AI_PACKAGE,
    &WIFI,
];

/// The NOTIFY ids to register for (the bus registration's message list).
pub fn notifies() -> impl Iterator<Item = u32> {
    FAMILIES.iter().map(|f| f.notify)
}

#[derive(Debug, Clone, Copy)]
pub enum Kind {
    U32,
    /// Stored one lower than the API value (MdAlarm `sensDef`).
    U32Minus1,
    /// The same u32 at a second offset too (Enc `audio`).
    U32Twice(usize),
    /// Names for u32 values.
    Enum(&'static [(&'static str, u32)]),
    /// NUL-terminated, at most `n - 1` bytes.
    Str(usize),
    /// An 80x60 grid as the API's '0'/'1' string (row-major from the top
    /// left), stored column by column, one byte per cell, columns 100 bytes
    /// apart (`cgiserver` and `device` both index rows top-down, columns
    /// left-right).
    Grid,
    /// An OSD position: two u32 words, each holding a low/high u16 flag
    /// pair (left/right and top/bottom; both set = center).
    Pos,
    /// The entry's fixed index in a JSON array (read-only; never stored).
    Index(usize),
}

pub struct Field {
    pub path: &'static str,
    pub fam: &'static Family,
    pub off: usize,
    pub kind: Kind,
}

pub struct Cmd {
    /// The object key, as in `GetIsp` -> `Isp`.
    pub key: &'static str,
    pub fields: &'static [Field],
}

const ON_OFF: &[(&str, u32)] = &[("Off", 0), ("On", 1)];
const GRID_COLS: usize = 80;
const GRID_ROWS: usize = 60;
const GRID_STRIDE: usize = 100;

macro_rules! f {
    ($path:literal, $fam:expr, $off:expr, $kind:expr) => {
        Field {
            path: $path,
            fam: &$fam,
            off: $off,
            kind: $kind,
        }
    };
}

pub const CMDS: &[Cmd] = &[
    Cmd {
        key: "Isp",
        fields: &[
            f!("mirroring", ISP_BASE, 24, Kind::U32),
            f!("rotation", ISP_BASE, 28, Kind::U32),
            f!(
                "antiFlicker",
                ISP_ADVANCE,
                4,
                Kind::Enum(&[("Other", 0), ("50HZ", 1), ("60HZ", 2), ("Off", 3)])
            ),
            f!(
                "dayNight",
                ISP_ADVANCE,
                244,
                Kind::Enum(&[("Auto", 0), ("Color", 1), ("Black&White", 2)])
            ),
            f!("dayNightThreshold", ISP_ADVANCE, 276, Kind::U32),
        ],
    },
    Cmd {
        key: "IrLights",
        fields: &[f!(
            "state",
            ISP_ADVANCE,
            292,
            Kind::Enum(&[("Auto", 0), ("Off", 1)])
        )],
    },
    Cmd {
        key: "Image",
        fields: &[
            f!("bright", ISP_BASE, 4, Kind::U32),
            f!("contrast", ISP_BASE, 8, Kind::U32),
            f!("saturation", ISP_BASE, 12, Kind::U32),
            f!("hue", ISP_BASE, 16, Kind::U32),
            f!("sharpen", ISP_BASE, 20, Kind::U32),
        ],
    },
    Cmd {
        key: "Osd",
        fields: &[
            f!("osdChannel.enable", OSD, 8, Kind::U32),
            f!("osdTime.enable", OSD, 12, Kind::U32),
            f!("osdChannel.name", OSD, 20, Kind::Str(32)),
            f!("osdChannel.pos", OSD, 60, Kind::Pos),
            f!("osdTime.pos", OSD, 68, Kind::Pos),
            f!("watermark", OSD, 80, Kind::U32),
        ],
    },
    Cmd {
        key: "DevName",
        // `cgiserver`'s SetDevName writes the OSD's name too; the read
        // takes the OSD's, the field listed last.
        fields: &[
            f!("name", DEV_NAME, 0, Kind::Str(32)),
            f!("name", OSD, 20, Kind::Str(32)),
        ],
    },
    Cmd {
        key: "PowerLed",
        fields: &[
            f!("state", POWER_LED, 0, Kind::Enum(ON_OFF)),
            f!(
                "eDoorbellLightState",
                POWER_LED,
                4,
                Kind::Enum(&[("Off", 0), ("On", 1), ("KeepOff", 2), ("KeepOn", 3)])
            ),
        ],
    },
    Cmd {
        key: "AudioCfg",
        fields: &[
            f!("volume", AUDIO_CUSTOM, 8, Kind::U32),
            f!("visitorLoudspeaker", AUDIO_CUSTOM, 28, Kind::U32),
        ],
    },
    Cmd {
        key: "Enc",
        fields: &[
            f!("mainStream.frameRate", ENC, 12, Kind::U32),
            f!("mainStream.bitRate", ENC, 16, Kind::U32),
            f!("subStream.frameRate", ENC, 56, Kind::U32),
            f!("subStream.bitRate", ENC, 60, Kind::U32),
            f!("audio", ENC, 36, Kind::U32Twice(80)),
        ],
    },
    Cmd {
        key: "MdAlarm",
        fields: &[
            f!("useNewSens", MD, 104, Kind::U32),
            f!("newSens.sensDef", MD, 108, Kind::U32Minus1),
            f!("newSens.sens.0.id", MD, 0, Kind::Index(0)),
            f!("newSens.sens.0.enable", MD, 112, Kind::U32),
            f!("newSens.sens.0.beginHour", MD, 116, Kind::U32),
            f!("newSens.sens.0.beginMin", MD, 120, Kind::U32),
            f!("newSens.sens.0.endHour", MD, 124, Kind::U32),
            f!("newSens.sens.0.endMin", MD, 128, Kind::U32),
            f!("newSens.sens.0.sensitivity", MD, 132, Kind::U32Minus1),
            f!("newSens.sens.0.priority", MD, 208, Kind::U32),
            f!("newSens.sens.1.id", MD, 0, Kind::Index(1)),
            f!("newSens.sens.1.enable", MD, 136, Kind::U32),
            f!("newSens.sens.1.beginHour", MD, 140, Kind::U32),
            f!("newSens.sens.1.beginMin", MD, 144, Kind::U32),
            f!("newSens.sens.1.endHour", MD, 148, Kind::U32),
            f!("newSens.sens.1.endMin", MD, 152, Kind::U32),
            f!("newSens.sens.1.sensitivity", MD, 156, Kind::U32Minus1),
            f!("newSens.sens.1.priority", MD, 212, Kind::U32),
            f!("newSens.sens.2.id", MD, 0, Kind::Index(2)),
            f!("newSens.sens.2.enable", MD, 160, Kind::U32),
            f!("newSens.sens.2.beginHour", MD, 164, Kind::U32),
            f!("newSens.sens.2.beginMin", MD, 168, Kind::U32),
            f!("newSens.sens.2.endHour", MD, 172, Kind::U32),
            f!("newSens.sens.2.endMin", MD, 176, Kind::U32),
            f!("newSens.sens.2.sensitivity", MD, 180, Kind::U32Minus1),
            f!("newSens.sens.2.priority", MD, 216, Kind::U32),
            f!("newSens.sens.3.id", MD, 0, Kind::Index(3)),
            f!("newSens.sens.3.enable", MD, 184, Kind::U32),
            f!("newSens.sens.3.beginHour", MD, 188, Kind::U32),
            f!("newSens.sens.3.beginMin", MD, 192, Kind::U32),
            f!("newSens.sens.3.endHour", MD, 196, Kind::U32),
            f!("newSens.sens.3.endMin", MD, 200, Kind::U32),
            f!("newSens.sens.3.sensitivity", MD, 204, Kind::U32Minus1),
            f!("newSens.sens.3.priority", MD, 220, Kind::U32),
            f!("scope.table", MD, 236, Kind::Grid),
        ],
    },
    Cmd {
        key: "NetPort",
        fields: &[f!("httpsPort", SERV_BASIC, 40, Kind::U32)],
    },
    Cmd {
        key: "AutoUpgrade",
        fields: &[f!("enable", UPDATE, 4, Kind::U32)],
    },
    Cmd {
        key: "AiCfg",
        fields: &[
            f!("smart_track", AI_CFG, 0, Kind::U32),
            f!("detect_type", AI_CFG, 4, Kind::U32),
            f!("ai_trace", AI_CFG, 8, Kind::U32),
            f!("ai_trace_type", AI_CFG, 12, Kind::U32),
            f!("run_pt", AI_CFG, 16, Kind::U32),
            f!("bai_info", AI_CFG, 20, Kind::U32),
        ],
    },
];

/// AiAlarm, per `ai_type` (`{channel, ai_type}` as in the HTTP API).
pub fn ai_family(ai_type: &str) -> Option<&'static Family> {
    Some(match ai_type {
        "people" => &AI_PEOPLE,
        "face" => &AI_FACE,
        "vehicle" => &AI_VEHICLE,
        "dog_cat" => &AI_DOG_CAT,
        "package" => &AI_PACKAGE,
        _ => return None,
    })
}

const AI_FIELDS: [(&str, usize, Kind); 2] = [
    ("sensitivity", 4, Kind::U32),
    ("scope.area", 36, Kind::Grid),
];

pub fn decode(kind: Kind, b: &[u8], off: usize) -> Result<Value> {
    Ok(match kind {
        Kind::U32 | Kind::U32Twice(_) => json!(le::get(b, off)?),
        Kind::U32Minus1 => json!(le::get(b, off)? + 1),
        Kind::Enum(names) => {
            let v = le::get(b, off)?;
            names
                .iter()
                .find(|(_, n)| *n == v)
                .map_or_else(|| json!(v), |(s, _)| json!(s))
        }
        Kind::Str(n) => {
            let s = b
                .get(off..off + n)
                .context("field past the end of the struct")?;
            json!(le::cstr(s, 0, n))
        }
        Kind::Grid => {
            ensure!(
                b.len() >= off + (GRID_COLS - 1) * GRID_STRIDE + GRID_ROWS,
                "grid past the end"
            );
            let mut g = String::with_capacity(GRID_COLS * GRID_ROWS);
            for r in 0..GRID_ROWS {
                for c in 0..GRID_COLS {
                    g.push(if b[off + c * GRID_STRIDE + r] != 0 {
                        '1'
                    } else {
                        '0'
                    });
                }
            }
            json!(g)
        }
        Kind::Pos => {
            let h = le::get(b, off)?;
            let v = le::get(b, off + 4)?;
            let flags = (h & 0xffff != 0, h >> 16 != 0, v & 0xffff != 0, v >> 16 != 0);
            json!(match flags {
                (true, false, true, false) => "Upper Left",
                (true, true, true, false) => "Top Center",
                (false, true, true, false) => "Upper Right",
                (true, false, false, true) => "Lower Left",
                (true, true, false, true) => "Bottom Center",
                (false, true, false, true) => "Lower Right",
                _ => return Ok(Value::Null),
            })
        }
        Kind::Index(i) => json!(i),
    })
}

pub fn encode(kind: Kind, b: &mut [u8], off: usize, v: &Value) -> Result<()> {
    let num = || {
        v.as_u64()
            .and_then(|n| u32::try_from(n).ok())
            .context("expected a number")
    };
    match kind {
        Kind::U32 => le::put(b, off, num()?)?,
        Kind::U32Twice(second) => {
            le::put(b, off, num()?)?;
            le::put(b, second, num()?)?;
        }
        Kind::U32Minus1 => le::put(b, off, num()?.checked_sub(1).context("must be at least 1")?)?,
        Kind::Enum(names) => {
            let n = match v.as_str() {
                Some(s) => names.iter().find(|(k, _)| *k == s).map(|(_, n)| *n),
                None => num().ok(),
            };
            le::put(b, off, n.with_context(|| format!("unknown value {v}"))?)?;
        }
        Kind::Str(n) => {
            let s = v.as_str().context("expected a string")?.as_bytes();
            ensure!(s.len() < n, "longer than {} bytes", n - 1);
            let dst = b
                .get_mut(off..off + n)
                .context("field past the end of the struct")?;
            dst.fill(0);
            dst[..s.len()].copy_from_slice(s);
        }
        Kind::Grid => {
            let g = v.as_str().context("expected a grid string")?.as_bytes();
            ensure!(
                g.len() == GRID_COLS * GRID_ROWS,
                "grid must be {} cells",
                GRID_COLS * GRID_ROWS
            );
            ensure!(
                b.len() >= off + (GRID_COLS - 1) * GRID_STRIDE + GRID_ROWS,
                "grid past the end"
            );
            for r in 0..GRID_ROWS {
                for c in 0..GRID_COLS {
                    b[off + c * GRID_STRIDE + r] = u8::from(g[r * GRID_COLS + c] == b'1');
                }
            }
        }
        Kind::Pos => {
            let s = v.as_str().context("expected a position string")?;
            let (left, right, top, bottom) = match s {
                "Upper Left" | "Top Left" => (true, false, true, false),
                "Top Center" => (true, true, true, false),
                "Upper Right" | "Top Right" => (false, true, true, false),
                "Lower Left" | "Bottom Left" => (true, false, false, true),
                "Bottom Center" => (true, true, false, true),
                "Lower Right" | "Bottom Right" => (false, true, false, true),
                _ => bail!("unknown OSD position {s:?}"),
            };
            let h = u32::from(left) | u32::from(right) << 16;
            let ver = u32::from(top) | u32::from(bottom) << 16;
            le::put(b, off, h)?;
            le::put(b, off + 4, ver)?;
        }
        Kind::Index(i) => {
            let n = v
                .as_u64()
                .and_then(|n| usize::try_from(n).ok())
                .context("expected an index")?;
            ensure!(n == i, "id must be {i}");
        }
    }
    Ok(())
}

/// PRIVATE_MASK: `{u32 channel, u32 enable, u32 count=4}`, then 4 24-byte
/// slots. A slot is `{u32 layer, u32 x, u32 y, u32 width, u32 height,
/// u32 color}` (router's `cfg_private_mask_t`): the four rectangle words are
/// each `{u16 screen, u16 value}` (x mirrored: screen - x - width), `layer`
/// is not used by `device`, and `color` indexes the 9-entry palette used by
/// `Na_video_mask_active` (0..8, 0 = black). Active slots keep their layer and
/// color (`cgiserver`'s SetMask sends garbage there from an `ISP_ADVANCE`
/// template); unused slots are cleared completely so `device` doesn't treat
/// stale trailing words as an active mask.
const MASK_ENABLE: usize = 4;
const MASK_SLOTS: usize = 4;
const MASK_SLOT0: usize = 12;
const MASK_SLOT: usize = 24;
const MASK_COORD: usize = 4;
const MASK_SLOT_WORDS: usize = 6;

fn mask_decode(b: &[u8]) -> Result<Value> {
    let half = |off| -> Result<(u32, u32)> {
        let w = le::get(b, off)?;
        Ok((w & 0xffff, w >> 16))
    };
    let mut area = Vec::new();
    for k in 0..MASK_SLOTS {
        let o = MASK_SLOT0 + k * MASK_SLOT + MASK_COORD;
        let ((sw, xm), (sh, y), (_, w), (_, h)) =
            (half(o)?, half(o + 4)?, half(o + 8)?, half(o + 12)?);
        if sw == 0 || sh == 0 || w == 0 || h == 0 {
            continue;
        }
        area.push(json!({
            "block": { "x": sw.saturating_sub(xm + w), "y": y, "width": w, "height": h },
            "screen": { "width": sw, "height": sh },
        }));
    }
    Ok(json!({ "channel": 0, "enable": le::get(b, MASK_ENABLE)?, "area": area }))
}

fn mask_encode(b: &mut [u8], v: &Value) -> Result<()> {
    if let Some(e) = v.get("enable") {
        le::put(b, MASK_ENABLE, e.as_u64().context("enable")? as u32)?;
    }
    let Some(areas) = v.get("area") else {
        return Ok(());
    };
    let areas = areas.as_array().map(Vec::as_slice).unwrap_or_default();
    ensure!(areas.len() <= MASK_SLOTS, "at most {MASK_SLOTS} mask areas");
    for k in 0..MASK_SLOTS {
        let slot = MASK_SLOT0 + k * MASK_SLOT;
        let o = slot + MASK_COORD;
        let Some(a) = areas.get(k) else {
            for i in 0..MASK_SLOT_WORDS {
                le::put(b, slot + 4 * i, 0)?;
            }
            continue;
        };
        let n = |v: &Value| {
            v.as_u64()
                .and_then(|n| u16::try_from(n).ok())
                .context("mask coordinate")
        };
        let (bl, sc) = (&a["block"], &a["screen"]);
        let (sw, sh) = (n(&sc["width"])?, n(&sc["height"])?);
        let (x, y, w, h) = (
            n(&bl["x"])?,
            n(&bl["y"])?,
            n(&bl["width"])?,
            n(&bl["height"])?,
        );
        let xm = sw
            .checked_sub(x + w)
            .context("mask wider than its screen")?;
        let pack = |s: u16, v: u16| u32::from(s) | u32::from(v) << 16;
        le::put(b, o, pack(sw, xm))?;
        le::put(b, o + 4, pack(sh, y))?;
        le::put(b, o + 8, pack(sw, w))?;
        le::put(b, o + 12, pack(sh, h))?;
    }
    Ok(())
}

/// A family's current struct: GET where there is one, else the last NOTIFY.
pub async fn read(bus: &Bus, f: &Family) -> Result<Vec<u8>> {
    let data = match f.get {
        Some(get) => {
            let a = bus
                .request(AUTO, get, 0u32.to_le_bytes().to_vec(), TIMEOUT)
                .await?;
            ensure!(a.ret == 0, "bus: {} GET failed ({})", f.name, a.ret);
            a.data
        }
        None => bus
            .last_notify(f.notify)
            .with_context(|| format!("bus: no {} NOTIFY seen yet", f.name))?,
    };
    ensure!(
        data.len() == f.len,
        "bus: {} is {} bytes, expected {}",
        f.name,
        data.len(),
        f.len
    );
    Ok(data)
}

/// Store a family's struct; returns what the store kept.
pub async fn write(bus: &Bus, f: &Family, data: Vec<u8>) -> Result<Vec<u8>> {
    ensure!(
        data.len() == f.len,
        "bus: {} must be {} bytes",
        f.name,
        f.len
    );
    let a = bus.request(AUTO, f.set, data, TIMEOUT).await?;
    ensure!(a.ret == 0, "bus: {} SET failed ({})", f.name, a.ret);
    if !a.data.is_empty() {
        bus.notified(f.notify, &a.data);
    }
    Ok(a.data)
}

/// Change a family's struct, writing it only if `change` changed it.
pub async fn edit(
    bus: &Bus,
    f: &Family,
    change: impl FnOnce(&mut Vec<u8>) -> Result<()>,
) -> Result<()> {
    let was = read(bus, f).await?;
    let mut data = was.clone();
    change(&mut data)?;
    if data != was {
        write(bus, f, data).await?;
    }
    Ok(())
}

fn cmd(key: &str) -> Option<&'static Cmd> {
    CMDS.iter().find(|c| c.key == key)
}

fn fields(key: &str, param: &Value) -> Result<Vec<(&'static str, &'static Family, usize, Kind)>> {
    if key == "AiAlarm" {
        let t = param["ai_type"].as_str().context("AiAlarm needs ai_type")?;
        let f = ai_family(t).with_context(|| format!("unknown ai_type {t}"))?;
        return Ok(AI_FIELDS.iter().map(|&(p, o, k)| (p, f, o, k)).collect());
    }
    let c = cmd(key).with_context(|| format!("{key} isn't mapped to the bus"))?;
    Ok(c.fields
        .iter()
        .map(|x| (x.path, x.fam, x.off, x.kind))
        .collect())
}

fn put(obj: &mut Map<String, Value>, path: &str, v: Value) {
    let keys: Vec<&str> = path.split('.').collect();
    let first = keys[0];
    if keys.len() == 1 {
        obj.insert(first.to_string(), v);
        return;
    }
    let next_idx = keys[1].parse::<usize>().is_ok();
    let child = obj.entry(first.to_string()).or_insert(Value::Null);
    if child.is_null() {
        *child = if next_idx { json!([]) } else { json!({}) };
    }
    fill(child, &keys[1..], v);
}

fn fill(cur: &mut Value, keys: &[&str], v: Value) {
    let k = keys[0];
    if keys.len() == 1 {
        match cur {
            Value::Array(a) => {
                let i: usize = k.parse().expect("array index");
                if a.len() <= i {
                    a.resize(i + 1, Value::Null);
                }
                a[i] = v;
            }
            _ => {
                if !cur.is_object() {
                    *cur = json!({});
                }
                cur.as_object_mut().unwrap().insert(k.to_string(), v);
            }
        }
        return;
    }
    let next_idx = keys[1].parse::<usize>().is_ok();
    match cur {
        Value::Array(a) => {
            let i: usize = k.parse().expect("array index");
            if a.len() <= i {
                a.resize(i + 1, Value::Null);
            }
            if a[i].is_null() {
                a[i] = if next_idx { json!([]) } else { json!({}) };
            }
            fill(&mut a[i], &keys[1..], v);
        }
        _ => {
            if !cur.is_object() {
                *cur = json!({});
            }
            let ent = cur
                .as_object_mut()
                .unwrap()
                .entry(k.to_string())
                .or_insert(Value::Null);
            if ent.is_null() {
                *ent = if next_idx { json!([]) } else { json!({}) };
            }
            fill(ent, &keys[1..], v);
        }
    }
}

/// The value at a dotted `path` in `v`, if there is one and it isn't null.
pub fn pick<'v>(v: &'v Value, path: &str) -> Option<&'v Value> {
    path.split('.')
        .try_fold(v, |cur, k| match cur {
            Value::Array(a) => k.parse::<usize>().ok().and_then(|i| a.get(i)),
            _ => cur.get(k),
        })
        .filter(|v| !v.is_null())
}

/// Device identity from the bus: `DEV_NAME` (2325), `DEV_INFO` (2326/2327)
/// and `SYS_VERSION` (2328/2329), plus `dvr.xml` for the display model and
/// AI type mask (the two fields `cgiserver`'s `GetDevInfo`/`GetAbility` take
/// from `sc_get_*` rather than from a notify).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DeviceInfo {
    pub name: String,
    pub model: String,
    pub hardware_version: String,
    pub firmware_version: String,
    pub cfg_version: String,
    pub build_day: String,
    pub detail: String,
    pub serial: String,
    pub item_no: String,
    pub channel_count: u32,
    pub audio_num: u32,
    pub disk_num: u32,
    pub b485: u32,
    pub io_input_num: u32,
    pub io_output_num: u32,
    pub framework_version: u32,
    pub supported_ai: Vec<&'static str>,
}

impl DeviceInfo {
    pub fn to_json(&self) -> Value {
        json!({
            "name": self.name,
            "model": self.model,
            "hardVer": self.hardware_version,
            "firmVer": self.firmware_version,
            "cfgVer": self.cfg_version,
            "buildDay": self.build_day,
            "detail": self.detail,
            "serial": self.serial,
            "itemNo": self.item_no,
            "channelNum": self.channel_count,
            "audioNum": self.audio_num,
            "diskNum": self.disk_num,
            "B485": self.b485,
            "IOInputNum": self.io_input_num,
            "IOOutputNum": self.io_output_num,
            "frameworkVer": self.framework_version,
            "supportedAi": self.supported_ai,
        })
    }
}

const DVR_XML: &str = "/mnt/app/dvr.xml";

fn dvr_attr(xml: &str, key: &str) -> Option<String> {
    let pat = format!("{key}=\"");
    for (i, _) in xml.match_indices(&pat) {
        if i == 0 || xml.as_bytes()[i - 1].is_ascii_whitespace() {
            let start = i + pat.len();
            let end = xml[start..].find('"')? + start;
            return Some(xml[start..end].to_string());
        }
    }
    None
}

/// `dvr.xml`'s `ai_type` bits that set `GetAbility`'s supported-AI flags.
fn ai_types(mask: u32) -> Vec<&'static str> {
    let mut out = Vec::new();
    for (bit, name) in [
        (2, "person"),
        (4, "vehicle"),
        (8, "face"),
        (16, "animal"),
        (64, "package"),
    ] {
        if mask & bit != 0 {
            out.push(name);
        }
    }
    out
}

fn dvr_ai_types(xml: &str) -> Vec<&'static str> {
    dvr_attr(xml, "ai_type")
        .and_then(|s| {
            let s = s.trim();
            match s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
                Some(h) => u32::from_str_radix(h, 16).ok(),
                None => s.parse().ok(),
            }
        })
        .map(ai_types)
        .unwrap_or_default()
}

/// The camera's supported AI types from `dvr.xml`, without the bus.
pub fn dvr_supported_ai() -> Vec<&'static str> {
    dvr_ai_types(&std::fs::read_to_string(DVR_XML).unwrap_or_default())
}

fn dvr_doorbell(xml: &str) -> bool {
    dvr_attr(xml, "support_doorbell").as_deref() == Some("1")
}

/// The camera's board (`dvr.xml` `board_type`, e.g. `DB_566128M5MP_W`): the
/// prefix of its firmware file names.
pub fn dvr_board() -> Option<String> {
    dvr_attr(&std::fs::read_to_string(DVR_XML).ok()?, "board_type")
}

/// Whether the camera's `dvr.xml` says it is a doorbell (the bench
/// DB_566128M5MP_W doorbell has `support_doorbell="1"`).
pub fn dvr_is_doorbell() -> bool {
    dvr_doorbell(&std::fs::read_to_string(DVR_XML).unwrap_or_default())
}

async fn read_or_notify(bus: &Bus, f: &Family) -> Result<Vec<u8>> {
    match read(bus, f).await {
        Ok(v) => Ok(v),
        Err(e) => bus
            .last_notify(f.notify)
            .filter(|v| v.len() == f.len)
            .ok_or(e),
    }
}

/// The camera's own name (`DEV_NAME`), trimmed. Empty if the camera has none.
pub async fn device_name(bus: &Bus) -> Result<String> {
    let name = read_or_notify(bus, &DEV_NAME).await?;
    Ok(le::cstr(&name, 0, 32).trim().to_string())
}

pub async fn device_info(bus: &Bus) -> Result<DeviceInfo> {
    let name = read_or_notify(bus, &DEV_NAME).await?;
    let info = read_or_notify(bus, &DEV_INFO).await?;
    let ver = read_or_notify(bus, &SYS_VERSION).await?;
    let dvr = std::fs::read_to_string(DVR_XML).unwrap_or_default();
    let model = dvr_attr(&dvr, "display_type_info").unwrap_or_default();
    let supported_ai = dvr_ai_types(&dvr);
    Ok(DeviceInfo {
        name: le::cstr(&name, 0, 32),
        model,
        hardware_version: le::cstr(&ver, 0x00, 32),
        build_day: le::cstr(&ver, 0x40, 32),
        detail: le::cstr(&ver, 0x60, 32),
        serial: le::cstr(&ver, 0x80, 32),
        firmware_version: le::cstr(&ver, 0xe0, 32),
        cfg_version: le::cstr(&ver, 0x140, 32),
        item_no: le::cstr(&ver, 0x160, 32),
        channel_count: u32::from(info[0]),
        audio_num: u32::from(info[2]),
        b485: u32::from(info[3]),
        io_input_num: u32::from(info[5]),
        io_output_num: u32::from(info[6]),
        disk_num: u32::from(info[9]),
        framework_version: le::get(&info, 0x14)?,
        supported_ai,
    })
}

/// The API object `key` from its structs (`get("Isp", ...)` is `GetIsp`'s
/// value). `param` is the HTTP API's `Get*` param (AiAlarm needs `ai_type`).
pub async fn get(bus: &Bus, key: &str, param: &Value) -> Result<Value> {
    if key == "Mask" {
        return Ok(json!({ key: mask_decode(&read(bus, &PRIVATE_MASK).await?)? }));
    }
    if key == "DevInfo" {
        let d = device_info(bus).await?;
        return Ok(json!({ key: d.to_json() }));
    }
    let mut obj = Map::new();
    let mut structs: HashMap<u32, Vec<u8>> = HashMap::new();
    for (path, f, off, kind) in fields(key, param)? {
        if let std::collections::hash_map::Entry::Vacant(e) = structs.entry(f.set) {
            e.insert(read(bus, f).await?);
        }
        put(&mut obj, path, decode(kind, &structs[&f.set], off)?);
    }
    if key == "AiAlarm" {
        obj.insert("ai_type".into(), param["ai_type"].clone());
    }
    obj.insert("channel".into(), json!(0));
    Ok(json!({ key: obj }))
}

/// `Set<key>` with the HTTP API's object: read each family it touches,
/// write the fields given, store it. Fields not mapped are an error, so
/// nothing is silently dropped.
pub async fn set(bus: &Bus, key: &str, v: &Value) -> Result<()> {
    if key == "DevInfo" {
        bail!("DevInfo is read-only");
    }
    if key == "Mask" {
        let mut b = read(bus, &PRIVATE_MASK).await?;
        mask_encode(&mut b, v)?;
        write(bus, &PRIVATE_MASK, b).await?;
        return Ok(());
    }
    let fs = fields(key, v)?;
    let known: Vec<&str> = fs.iter().map(|x| x.0).collect();
    for p in leaf_paths(v) {
        if !known.contains(&p.as_str()) && !["channel", "ai_type"].contains(&p.as_str()) {
            bail!("{key}.{p} isn't mapped to the bus");
        }
    }
    let mut structs: Vec<(&'static Family, Vec<u8>)> = Vec::new();
    for (path, f, off, kind) in fs {
        let Some(val) = pick(v, path) else { continue };
        let i = match structs.iter().position(|(g, _)| g.set == f.set) {
            Some(i) => i,
            None => {
                structs.push((f, read(bus, f).await?));
                structs.len() - 1
            }
        };
        encode(kind, &mut structs[i].1, off, val).with_context(|| format!("{key}.{path}"))?;
    }
    for (f, b) in structs {
        write(bus, f, b).await?;
    }
    Ok(())
}

/// Dotted paths of a JSON object's leaves (a grid string is one leaf).
pub fn leaf_paths(v: &Value) -> Vec<String> {
    let mut out = Vec::new();
    fn walk(v: &Value, pre: &str, out: &mut Vec<String>) {
        match v {
            Value::Object(m) => {
                for (k, x) in m {
                    let p = if pre.is_empty() {
                        k.clone()
                    } else {
                        format!("{pre}.{k}")
                    };
                    walk(x, &p, out);
                }
            }
            Value::Array(a) => {
                for (i, x) in a.iter().enumerate() {
                    let p = if pre.is_empty() {
                        i.to_string()
                    } else {
                        format!("{pre}.{i}")
                    };
                    walk(x, &p, out);
                }
            }
            _ => out.push(pre.to_string()),
        }
    }
    walk(v, "", &mut out);
    out
}

/// Reboot the camera (`MSG_POWER_RESET` to the router, as `cgiserver` does).
pub fn reboot(bus: &Bus) -> Result<()> {
    let mut d = vec![0u8; 140];
    d[0] = 1;
    d[4] = 1;
    bus.post(ROTE, MSG_POWER_RESET, d)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(s: &str) -> Vec<u8> {
        let s: String = s.split_whitespace().collect();
        (0..s.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
            .collect()
    }

    // cgiserver's MSG_CFG_PRIVATE_MASK_SET for four 100x50 areas at
    // (100k, 100k + 10), captured under qemu (firmware/re/bus.py capture).
    const MASK4: &str = "00000000 01000000 04000000 00000000 e8038403 e8030a00 e8036400 e8033200
        00000000 01000000 e8032003 e8036e00 e8036400 e8033200 7d000000 00000000 e803bc02 e803d200
        e8036400 e8033200 00000000 ff000000 e8035802 e8033601 e8036400 e8033200 00000000";

    fn area(x: u64, y: u64) -> Value {
        json!({"block":{"x":x,"y":y,"width":100,"height":50},"screen":{"width":1000,"height":1000}})
    }

    #[test]
    fn masks_match_cgiserver() {
        let want = hex(MASK4);
        assert_eq!(want.len(), PRIVATE_MASK.len);
        let areas: Vec<Value> = (0..4).map(|i| area(100 * i, 100 * i + 10)).collect();
        // Same areas: coordinates are rewritten and the layer/color words
        // (slot +0 and +20) stay as the camera has them.
        let mut b = want.clone();
        mask_encode(&mut b, &json!({"enable": 1, "area": areas})).unwrap();
        assert_eq!(b, want);
        let v = mask_decode(&want).unwrap();
        assert_eq!(v["enable"], 1);
        assert_eq!(v["area"].as_array().unwrap().len(), 4);
        assert_eq!(v["area"][1], area(100, 110));
        // Fewer areas: unused slots are cleared completely (layer, coords,
        // color), so device doesn't treat stale trailing words as active.
        mask_encode(&mut b, &json!({"area": [area(0, 0)]})).unwrap();
        assert_eq!(
            mask_decode(&b).unwrap()["area"].as_array().unwrap().len(),
            1
        );
        for k in 1..MASK_SLOTS {
            let slot = MASK_SLOT0 + k * MASK_SLOT;
            assert!(b[slot..slot + MASK_SLOT].iter().all(|&x| x == 0));
        }
        // An active slot keeps its own layer and color index.
        let mut b = vec![0u8; PRIVATE_MASK.len];
        le::put(&mut b, MASK_SLOT0, 3).unwrap();
        le::put(&mut b, MASK_SLOT0 + 20, 5).unwrap();
        mask_encode(&mut b, &json!({"area": [area(0, 0)]})).unwrap();
        assert_eq!(le::get(&b, MASK_SLOT0).unwrap(), 3);
        assert_eq!(le::get(&b, MASK_SLOT0 + 20).unwrap(), 5);
    }

    #[test]
    fn grids_are_column_major() {
        // Captured: MD cell (row r, col c) at 236 + 100c + r.
        let mut b = vec![0u8; MD.len];
        let mut g = vec![b'0'; 4800];
        g[0] = b'1'; // (0,0)
        g[1] = b'1'; // (0,1)
        g[80] = b'1'; // (1,0)
        g[4799] = b'1'; // (59,79)
        let g = String::from_utf8(g).unwrap();
        encode(Kind::Grid, &mut b, 236, &json!(g)).unwrap();
        let ones: Vec<usize> = (0..b.len()).filter(|&i| b[i] == 1).collect();
        assert_eq!(ones, vec![236, 237, 336, 8195]);
        assert_eq!(decode(Kind::Grid, &b, 236).unwrap(), json!(g));
    }

    #[test]
    fn scalar_kinds() {
        let mut b = vec![0u8; 420];
        let dn = Kind::Enum(&[("Auto", 0), ("Color", 1), ("Black&White", 2)]);
        encode(dn, &mut b, 244, &json!("Black&White")).unwrap();
        assert_eq!(b[244], 2);
        assert_eq!(decode(dn, &b, 244).unwrap(), "Black&White");
        assert!(encode(dn, &mut b, 244, &json!("Dusk")).is_err());
        encode(Kind::U32Minus1, &mut b, 108, &json!(10)).unwrap();
        assert_eq!(b[108], 9);
        assert_eq!(decode(Kind::U32Minus1, &b, 108).unwrap(), 10);
        encode(Kind::U32Twice(80), &mut b, 36, &json!(1)).unwrap();
        assert_eq!((b[36], b[80]), (1, 1));
        encode(Kind::Str(32), &mut b, 0, &json!("Front Door")).unwrap();
        assert_eq!(&b[..11], b"Front Door\0");
        assert_eq!(decode(Kind::Str(32), &b, 0).unwrap(), "Front Door");
        assert!(encode(Kind::Str(32), &mut b, 0, &json!("x".repeat(32))).is_err());
        for (pos, h, v) in [
            ("Upper Left", 1, 1),
            ("Top Center", 0x10001, 1),
            ("Upper Right", 0x10000, 1),
            ("Lower Left", 1, 0x10000),
            ("Bottom Center", 0x10001, 0x10000),
            ("Lower Right", 0x10000, 0x10000),
        ] {
            encode(Kind::Pos, &mut b, 60, &json!(pos)).unwrap();
            assert_eq!(
                (le::get(&b, 60).unwrap(), le::get(&b, 64).unwrap()),
                (h, v),
                "{pos}"
            );
            assert_eq!(decode(Kind::Pos, &b, 60).unwrap(), json!(pos));
        }
        assert!(encode(Kind::Pos, &mut b, 60, &json!("Middle")).is_err());
        encode(Kind::Index(2), &mut b, 0, &json!(2)).unwrap();
        assert_eq!(decode(Kind::Index(2), &b, 0).unwrap(), json!(2));
        assert!(encode(Kind::Index(2), &mut b, 0, &json!(1)).is_err());
    }

    #[test]
    fn md_schedule_fields_and_ai_types() {
        let fs = fields("MdAlarm", &json!({})).unwrap();
        let at = |p: &str| {
            let f = fs.iter().find(|x| x.0 == p).unwrap();
            (f.2, f.3)
        };
        assert_eq!(at("useNewSens").0, 104);
        assert_eq!(at("newSens.sens.0.enable").0, 112);
        assert_eq!(at("newSens.sens.0.sensitivity").0, 132);
        assert_eq!(at("newSens.sens.0.priority").0, 208);
        assert_eq!(at("newSens.sens.1.sensitivity").0, 156);
        assert_eq!(at("newSens.sens.3.priority").0, 220);
        assert!(matches!(
            at("newSens.sens.3.sensitivity").1,
            Kind::U32Minus1
        ));
        assert!(matches!(at("newSens.sens.0.id").1, Kind::Index(0)));
        assert_eq!(ai_types(23), vec!["person", "vehicle", "animal"]);
        assert_eq!(ai_types(8 | 64), vec!["face", "package"]);
        assert_eq!(
            dvr_attr(
                "<dvr display_type_info=\"Doorbell\" ai_type=\"23\">",
                "ai_type"
            ),
            Some("23".into())
        );
        assert_eq!(
            dvr_ai_types("<dvr display_type_info=\"Doorbell\" ai_type=\"23\">"),
            vec!["person", "vehicle", "animal"]
        );
        assert_eq!(
            dvr_ai_types("<dvr ai_type=\"0x48\">"),
            vec!["face", "package"]
        );
        assert!(dvr_ai_types("<dvr>").is_empty());
        assert!(dvr_doorbell(
            "<dvr board_type=\"DB_566128M5MP_W\" support_doorbell=\"1\" type=\"IPC\">"
        ));
        assert!(!dvr_doorbell("<dvr support_doorbell=\"0\">"));
        assert!(!dvr_doorbell("<dvr type=\"IPC\">"));
    }

    #[test]
    fn unmapped_fields_are_refused() {
        assert!(fields("Isp", &json!({})).is_ok());
        assert!(fields("Nope", &json!({})).is_err());
        assert!(fields("AiAlarm", &json!({"ai_type":"people"})).is_ok());
        assert!(fields("AiAlarm", &json!({"ai_type":"unicorn"})).is_err());
        assert_eq!(
            leaf_paths(&json!({"a":1,"b":{"c":2,"d":"x"}})),
            vec!["a".to_string(), "b.c".into(), "b.d".into()]
        );
    }
}
