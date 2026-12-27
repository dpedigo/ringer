//! The fields of the camera's config structs (`store.rs`) the bridge reads
//! and writes. Every other byte is written back as the camera has it.
//!
//! Offsets and encodings are measured against the stock `cgiserver` under
//! qemu (`firmware/re/bus.py fieldmap`). Values are shown with the stock HTTP
//! API's names.

use anyhow::{ensure, Context, Result};
use std::fmt;
use std::marker::PhantomData;

use super::le;

/// A value as a config struct stores it.
pub trait Stored: Sized + PartialEq + fmt::Display {
    fn load(b: &[u8], off: usize) -> Result<Self>;
    fn store(&self, b: &mut [u8], off: usize) -> Result<()>;
}

pub struct Field<T> {
    /// For the log.
    pub name: &'static str,
    off: usize,
    value: PhantomData<T>,
}

impl<T: Stored> Field<T> {
    const fn at(off: usize, name: &'static str) -> Self {
        Field {
            name,
            off,
            value: PhantomData,
        }
    }

    pub fn get(&self, b: &[u8]) -> Result<T> {
        T::load(b, self.off).with_context(|| self.name)
    }

    pub fn put(&self, b: &mut [u8], v: &T) -> Result<()> {
        v.store(b, self.off).with_context(|| self.name)
    }
}

pub mod update {
    use super::*;
    pub const AUTO_UPGRADE: Field<bool> = Field::at(4, "enable");
}

pub mod isp_base {
    use super::*;
    // The levels are 0..255.
    pub const BRIGHT: Field<u32> = Field::at(4, "bright");
    pub const CONTRAST: Field<u32> = Field::at(8, "contrast");
    pub const SATURATION: Field<u32> = Field::at(12, "saturation");
    // 16: hue.
    pub const SHARPEN: Field<u32> = Field::at(20, "sharpen");
    pub const MIRRORING: Field<bool> = Field::at(24, "mirroring");
    pub const ROTATION: Field<bool> = Field::at(28, "rotation");
}

pub mod isp_advance {
    use super::*;
    // 4: antiFlicker (0 Other, 1 50HZ, 2 60HZ, 3 Off).
    pub const DAY_NIGHT: Field<DayNight> = Field::at(244, "dayNight");
    /// 0..100.
    pub const DAY_NIGHT_THRESHOLD: Field<u32> = Field::at(276, "dayNightThreshold");
    pub const IR_LIGHTS: Field<IrLights> = Field::at(292, "irLights");
}

pub mod osd {
    use super::*;
    pub const NAME_ON: Field<bool> = Field::at(8, "osdChannel.enable");
    pub const TIME_ON: Field<bool> = Field::at(12, "osdTime.enable");
    /// `cgiserver`'s SetDevName writes the device's name here too, and
    /// GetDevName reads this one.
    pub const NAME: Field<Name> = Field::at(20, "osdChannel.name");
    pub const NAME_POS: Field<OsdPos> = Field::at(60, "osdChannel.pos");
    pub const TIME_POS: Field<OsdPos> = Field::at(68, "osdTime.pos");
    pub const WATERMARK: Field<bool> = Field::at(80, "watermark");
}

pub mod dev_name {
    use super::*;
    pub const NAME: Field<Name> = Field::at(0, "name");
}

pub mod power_led {
    use super::*;
    // 0: state (0 Off, 1 On).
    pub const DOORBELL_LIGHT: Field<DoorbellLight> = Field::at(4, "eDoorbellLightState");
}

pub mod audio_custom {
    use super::*;
    /// 0..100.
    pub const VOLUME: Field<u32> = Field::at(8, "volume");
    /// Whether the doorbell itself rings.
    pub const VISITOR_LOUDSPEAKER: Field<bool> = Field::at(28, "visitorLoudspeaker");
}

pub mod enc {
    use super::*;
    pub struct Stream {
        pub frame_rate: Field<u32>,
        /// kbps.
        pub bit_rate: Field<u32>,
        pub audio: Field<bool>,
    }
    pub const MAIN: Stream = Stream {
        frame_rate: Field::at(12, "mainStream.frameRate"),
        bit_rate: Field::at(16, "mainStream.bitRate"),
        audio: Field::at(36, "mainStream.audio"),
    };
    pub const SUB: Stream = Stream {
        frame_rate: Field::at(56, "subStream.frameRate"),
        bit_rate: Field::at(60, "subStream.bitRate"),
        audio: Field::at(80, "subStream.audio"),
    };
}

pub mod md {
    use super::*;
    // 104: useNewSens. The four schedule entries are 24 bytes each from 112:
    // enable, beginHour, beginMin, endHour, endMin, sensitivity; their
    // priorities are u32s from 208.
    pub const SENS_DEFAULT: Field<MdSens> = Field::at(108, "sensDef");
    pub const SENS: [Field<MdSens>; 4] = [
        Field::at(132, "sens.0"),
        Field::at(156, "sens.1"),
        Field::at(180, "sens.2"),
        Field::at(204, "sens.3"),
    ];
    pub const AREA: Field<Grid> = Field::at(236, "area");
}

/// The AI config (`ai.cfg`): smart_track @0, detect_type @4, ai_trace @8,
/// ai_trace_type @12, run_pt @16, bai_info @20.
pub mod ai_cfg {
    use super::*;
    /// Bits; the camera's default is person and vehicle (0xc0000), so animal
    /// (bit 22) is off until set.
    pub const DETECT_TYPE: Field<u32> = Field::at(4, "detect_type");
}

/// One layout for every AI type's family.
pub mod ai_alarm {
    use super::*;
    /// 0..100.
    pub const SENSITIVITY: Field<u32> = Field::at(4, "sensitivity");
    pub const AREA: Field<Grid> = Field::at(36, "area");
}

impl Stored for u32 {
    fn load(b: &[u8], off: usize) -> Result<Self> {
        le::get(b, off)
    }
    fn store(&self, b: &mut [u8], off: usize) -> Result<()> {
        le::put(b, off, *self)
    }
}

impl Stored for bool {
    fn load(b: &[u8], off: usize) -> Result<Self> {
        Ok(le::get(b, off)? != 0)
    }
    fn store(&self, b: &mut [u8], off: usize) -> Result<()> {
        le::put(b, off, u32::from(*self))
    }
}

/// A u32 with named values; the camera may hold one without a name.
macro_rules! named {
    ($type:ident { $($id:ident = $n:literal $name:literal),+ $(,)? }) => {
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        pub struct $type(u32);

        impl $type {
            $(pub const $id: Self = Self($n);)+
        }

        impl fmt::Display for $type {
            fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
                match self.0 {
                    $($n => f.write_str($name),)+
                    n => write!(f, "{n}"),
                }
            }
        }

        impl Stored for $type {
            fn load(b: &[u8], off: usize) -> Result<Self> {
                Ok(Self(le::get(b, off)?))
            }
            fn store(&self, b: &mut [u8], off: usize) -> Result<()> {
                le::put(b, off, self.0)
            }
        }
    };
}

named!(DayNight { AUTO = 0 "Auto", COLOR = 1 "Color", BLACK_WHITE = 2 "Black&White" });
named!(IrLights { AUTO = 0 "Auto", OFF = 1 "Off" });
named!(DoorbellLight {
    OFF = 0 "Off",
    ON = 1 "On",
    KEEP_OFF = 2 "KeepOff",
    KEEP_ON = 3 "KeepOn",
});

/// Motion sensitivity, 1..50, stored one lower. `device` multiplies its
/// pixel-overlap threshold by it, so a higher value is less sensitive.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MdSens(pub u32);

impl fmt::Display for MdSens {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        self.0.fmt(f)
    }
}

impl Stored for MdSens {
    fn load(b: &[u8], off: usize) -> Result<Self> {
        Ok(Self(le::get(b, off)?.saturating_add(1)))
    }
    fn store(&self, b: &mut [u8], off: usize) -> Result<()> {
        le::put(b, off, self.0.checked_sub(1).context("must be at least 1")?)
    }
}

/// A name of up to 31 bytes, NUL-terminated.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Name(String);

impl Name {
    const LEN: usize = 32;

    /// `s`, cut to what fits.
    pub fn new(s: &str) -> Self {
        Name(s[..s.floor_char_boundary(Self::LEN - 1)].to_string())
    }
}

impl fmt::Display for Name {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl Stored for Name {
    fn load(b: &[u8], off: usize) -> Result<Self> {
        ensure!(b.len() >= off + Self::LEN, "past the end");
        Ok(Name(le::cstr(b, off, Self::LEN)))
    }
    fn store(&self, b: &mut [u8], off: usize) -> Result<()> {
        let dst = b.get_mut(off..off + Self::LEN).context("past the end")?;
        dst.fill(0);
        dst[..self.0.len()].copy_from_slice(self.0.as_bytes());
        Ok(())
    }
}

/// Where an overlay is: two words, each a low/high u16 flag pair (left/right,
/// top/bottom). Left and right together are the center.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OsdPos {
    left: bool,
    right: bool,
    top: bool,
    bottom: bool,
}

impl OsdPos {
    pub const TOP_LEFT: Self = Self::new(true, false, true);
    pub const TOP_CENTER: Self = Self::new(true, true, true);
    pub const TOP_RIGHT: Self = Self::new(false, true, true);
    pub const BOTTOM_LEFT: Self = Self::new(true, false, false);
    pub const BOTTOM_CENTER: Self = Self::new(true, true, false);
    pub const BOTTOM_RIGHT: Self = Self::new(false, true, false);

    const fn new(left: bool, right: bool, top: bool) -> Self {
        OsdPos {
            left,
            right,
            top,
            bottom: !top,
        }
    }

    /// Another position in the same row: the center, or the right corner from
    /// the center.
    pub fn beside(self) -> Self {
        OsdPos {
            left: !(self.left && self.right),
            right: true,
            ..self
        }
    }
}

impl fmt::Display for OsdPos {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str(match *self {
            Self::TOP_LEFT => "Upper Left",
            Self::TOP_CENTER => "Top Center",
            Self::TOP_RIGHT => "Upper Right",
            Self::BOTTOM_LEFT => "Lower Left",
            Self::BOTTOM_CENTER => "Bottom Center",
            Self::BOTTOM_RIGHT => "Lower Right",
            _ => "unknown",
        })
    }
}

impl Stored for OsdPos {
    fn load(b: &[u8], off: usize) -> Result<Self> {
        let pair = |off| -> Result<(bool, bool)> {
            let w = le::get(b, off)?;
            Ok((w & 0xffff != 0, w >> 16 != 0))
        };
        let ((left, right), (top, bottom)) = (pair(off)?, pair(off + 4)?);
        Ok(OsdPos {
            left,
            right,
            top,
            bottom,
        })
    }
    fn store(&self, b: &mut [u8], off: usize) -> Result<()> {
        let pair = |low, high| u32::from(low) | u32::from(high) << 16;
        le::put(b, off, pair(self.left, self.right))?;
        le::put(b, off + 4, pair(self.top, self.bottom))
    }
}

/// The motion and AI areas: 80x60 cells, here row by row from the top left.
/// Stored column by column, one byte per cell, columns 100 bytes apart
/// (`cgiserver` and `device` both index rows top-down, columns left-right).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Grid(Vec<bool>);

impl Grid {
    pub const COLS: usize = 80;
    pub const ROWS: usize = 60;
    const STRIDE: usize = 100;
    const STORED: usize = (Self::COLS - 1) * Self::STRIDE + Self::ROWS;

    /// `cell(column, row)` for every cell.
    pub fn new(cell: impl Fn(usize, usize) -> bool) -> Self {
        Grid(
            (0..Self::ROWS * Self::COLS)
                .map(|i| cell(i % Self::COLS, i / Self::COLS))
                .collect(),
        )
    }

    pub fn on(&self) -> usize {
        self.0.iter().filter(|c| **c).count()
    }

    /// The HTTP API's '0'/'1' string.
    pub fn digits(&self) -> String {
        self.0.iter().map(|c| if *c { '1' } else { '0' }).collect()
    }
}

/// How much of it is on, not 4800 digits (the debug log has the whole frame).
impl fmt::Display for Grid {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        write!(f, "{}/{} cells", self.on(), self.0.len())
    }
}

impl Stored for Grid {
    fn load(b: &[u8], off: usize) -> Result<Self> {
        let b = b.get(off..off + Self::STORED).context("past the end")?;
        Ok(Grid::new(|c, r| b[c * Self::STRIDE + r] != 0))
    }
    fn store(&self, b: &mut [u8], off: usize) -> Result<()> {
        let b = b.get_mut(off..off + Self::STORED).context("past the end")?;
        for (i, on) in self.0.iter().enumerate() {
            b[i % Self::COLS * Self::STRIDE + i / Self::COLS] = u8::from(*on);
        }
        Ok(())
    }
}

/// PRIVATE_MASK: `{u32 channel, u32 enable, u32 count=4}`, then 4 24-byte
/// slots. A slot is `{u32 layer, u32 x, u32 y, u32 width, u32 height,
/// u32 color}` (router's `cfg_private_mask_t`): the four rectangle words are
/// each `{u16 screen, u16 value}` (x from the right: screen - x - width),
/// `screen` being the size the rectangle is measured in. They are on the
/// picture before ISP_BASE's mirroring and rotation: `device` turns them with
/// the picture (`Na_video_mask_active`), and `cgiserver` turns them back in
/// GetMask and SetMask. (The motion and AI areas are as shown.) `layer` is not
/// used by `device`, and `color` indexes the 9-entry palette used by
/// `Na_video_mask_active` (0..8, 0 = black).
///
/// Open: masks on a mirrored or rotated picture are checked against
/// `cgiserver` and `device`'s code, not seen on the camera.
pub mod private_mask {
    use super::*;

    /// Most areas the camera takes.
    pub const AREAS: usize = 4;
    /// The `screen` the bridge writes: Protect's 0..1000 zone coordinates.
    pub const SCREEN: u32 = 1000;
    const FIRST: usize = 12;
    const SLOT: usize = 24;

    /// x, y, width, height, in thousandths of the picture.
    pub type Rect = [u32; 4];

    /// How the camera turns the picture (ISP_BASE).
    #[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
    pub struct Orientation {
        pub mirrored: bool,
        pub flipped: bool,
    }

    impl Orientation {
        pub fn of(isp_base: &[u8]) -> Result<Self> {
            Ok(Orientation {
                mirrored: isp_base::MIRRORING.get(isp_base)?,
                flipped: isp_base::ROTATION.get(isp_base)?,
            })
        }

        /// From the picture as shown to the one before turning, or back.
        fn turn(self, [x, y, w, h]: Rect) -> Rect {
            [
                if self.mirrored { SCREEN - x - w } else { x },
                if self.flipped { SCREEN - y - h } else { y },
                w,
                h,
            ]
        }
    }

    const ENABLE: Field<bool> = Field::at(4, "enable");

    /// The masked areas of the picture as shown; none while masking is off.
    pub fn load(b: &[u8], turned: Orientation) -> Result<Vec<Rect>> {
        let mut areas = Vec::new();
        if !ENABLE.get(b)? {
            return Ok(areas);
        }
        for slot in (0..AREAS).map(|i| FIRST + i * SLOT) {
            let half = |word: usize| -> Result<(u32, u32)> {
                let w = le::get(b, slot + 4 * word)?;
                Ok((w & 0xffff, w >> 16))
            };
            let ((sw, mirrored), (sh, y), (_, w), (_, h)) =
                (half(1)?, half(2)?, half(3)?, half(4)?);
            if sw == 0 || sh == 0 {
                continue;
            }
            let x = sw.saturating_sub(mirrored + w);
            let [x, y, w, h] = [(x, sw), (y, sh), (w, sw), (h, sh)].map(|(v, of)| v * SCREEN / of);
            if w > 0 && h > 0 && x + w <= SCREEN && y + h <= SCREEN {
                areas.push(turned.turn([x, y, w, h]));
            }
        }
        Ok(areas)
    }

    /// Mask `areas` of the picture as shown (none: masking off). A used slot keeps its layer and
    /// color (`cgiserver`'s SetMask sends garbage there); an unused one is
    /// cleared completely, so `device` doesn't take stale words for a mask.
    pub fn store(b: &mut [u8], areas: &[Rect], turned: Orientation) -> Result<()> {
        ensure!(areas.len() <= AREAS, "at most {AREAS} mask areas");
        ENABLE.put(b, &!areas.is_empty())?;
        for i in 0..AREAS {
            let slot = FIRST + i * SLOT;
            let Some(&[x, y, w, h]) = areas.get(i) else {
                b.get_mut(slot..slot + SLOT)
                    .context("past the end")?
                    .fill(0);
                continue;
            };
            ensure!(
                x + w <= SCREEN && y + h <= SCREEN,
                "mask outside the picture"
            );
            let [x, y, w, h] = turned.turn([x, y, w, h]);
            for (word, v) in [SCREEN - x - w, y, w, h].into_iter().enumerate() {
                le::put(b, slot + 4 + 4 * word, SCREEN | v << 16)?;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::super::store;
    use super::*;

    fn round_trip<T: Stored + fmt::Debug>(v: T, bytes: &[u8]) {
        let mut b = vec![0u8; bytes.len()];
        v.store(&mut b, 0).unwrap();
        assert_eq!(b, bytes, "{v}");
        assert_eq!(T::load(&b, 0).unwrap(), v);
        assert!(v.store(&mut b, 1).is_err(), "{v} past the end");
        assert!(T::load(&b, 1).is_err(), "{v} past the end");
    }

    #[test]
    fn encodings() {
        round_trip(0x0102_0304u32, &[4, 3, 2, 1]);
        round_trip(true, &[1, 0, 0, 0]);
        round_trip(DayNight::BLACK_WHITE, &[2, 0, 0, 0]);
        round_trip(MdSens(10), &[9, 0, 0, 0]);
        assert!(MdSens(0).store(&mut [0; 4], 0).is_err());
        let mut name = [0u8; 32];
        name[..10].copy_from_slice(b"Front Door");
        round_trip(Name::new("Front Door"), &name);
        assert_eq!(DayNight::BLACK_WHITE.to_string(), "Black&White");
        assert_eq!(DayNight(7).to_string(), "7");
    }

    #[test]
    fn names_are_cut_to_what_fits() {
        assert_eq!(Name::new(&"b".repeat(50)).0, "b".repeat(31));
        assert_eq!(Name::new(&"é".repeat(20)).0, "é".repeat(15));
    }

    #[test]
    fn osd_positions() {
        for (pos, h, v, name) in [
            (OsdPos::TOP_LEFT, 1, 1, "Upper Left"),
            (OsdPos::TOP_CENTER, 0x10001, 1, "Top Center"),
            (OsdPos::TOP_RIGHT, 0x10000, 1, "Upper Right"),
            (OsdPos::BOTTOM_LEFT, 1, 0x10000, "Lower Left"),
            (OsdPos::BOTTOM_CENTER, 0x10001, 0x10000, "Bottom Center"),
            (OsdPos::BOTTOM_RIGHT, 0x10000, 0x10000, "Lower Right"),
        ] {
            round_trip(pos, &le::words(&[h, v], 8));
            assert_eq!(pos.to_string(), name);
        }
        assert_eq!(OsdPos::TOP_LEFT.beside(), OsdPos::TOP_CENTER);
        assert_eq!(OsdPos::TOP_CENTER.beside(), OsdPos::TOP_RIGHT);
        assert_eq!(OsdPos::BOTTOM_RIGHT.beside(), OsdPos::BOTTOM_CENTER);
    }

    #[test]
    fn grids_are_column_major() {
        // Captured: MD cell (row r, col c) at 236 + 100c + r.
        let mut b = vec![0u8; store::MD.len];
        let g = Grid::new(|c, r| matches!((c, r), (0, 0) | (1, 0) | (0, 1) | (79, 59)));
        md::AREA.put(&mut b, &g).unwrap();
        let ones: Vec<usize> = (0..b.len()).filter(|&i| b[i] == 1).collect();
        assert_eq!(ones, [236, 237, 336, 8195]);
        assert_eq!(md::AREA.get(&b).unwrap(), g);
        assert_eq!(g.to_string(), "4/4800 cells");
        assert_eq!(g.digits().find('1'), Some(0));
        assert_eq!(g.digits().rfind('1'), Some(4799));
    }

    // cgiserver's MSG_CFG_PRIVATE_MASK_SET for four 100x50 areas at
    // (100k, 100k + 10), captured under qemu (firmware/re/bus.py capture).
    const MASK4: [u32; 27] = [
        0, 1, 4, //
        0, 0x038403e8, 0x000a03e8, 0x006403e8, 0x003203e8, 0, //
        1, 0x032003e8, 0x006e03e8, 0x006403e8, 0x003203e8, 0x7d, //
        0, 0x02bc03e8, 0x00d203e8, 0x006403e8, 0x003203e8, 0, //
        0xff, 0x025803e8, 0x013603e8, 0x006403e8, 0x003203e8, 0,
    ];

    #[test]
    fn masks_match_cgiserver() {
        let upright = private_mask::Orientation::default();
        let want = le::words(&MASK4, store::PRIVATE_MASK.len);
        let areas: Vec<_> = (0..4).map(|i| [100 * i, 100 * i + 10, 100, 50]).collect();
        assert_eq!(private_mask::load(&want, upright).unwrap(), areas);
        // Same areas: the layer and color words stay as the camera has them.
        let mut b = want.clone();
        private_mask::store(&mut b, &areas, upright).unwrap();
        assert_eq!(b, want);
        // Fewer: the unused slots are cleared completely.
        private_mask::store(&mut b, &areas[..1], upright).unwrap();
        assert_eq!(b[..36], want[..36]);
        assert!(b[36..].iter().all(|x| *x == 0));
        assert_eq!(private_mask::load(&b, upright).unwrap(), areas[..1]);
        private_mask::store(&mut b, &[], upright).unwrap();
        assert!(private_mask::load(&b, upright).unwrap().is_empty());
        assert!(private_mask::store(&mut b, &[[950, 0, 100, 50]], upright).is_err());
        assert!(private_mask::store(&mut b, &[[0; 4]; 5], upright).is_err());
    }

    /// What `cgiserver`'s SetMask stores for one area, each way the picture
    /// can be turned.
    #[test]
    fn masks_are_stored_unturned() {
        let shown = [100, 200, 300, 400];
        for (mirrored, flipped, stored) in [
            (false, false, shown),
            (true, false, [600, 200, 300, 400]),
            (false, true, [100, 400, 300, 400]),
            (true, true, [600, 400, 300, 400]),
        ] {
            let turned = private_mask::Orientation { mirrored, flipped };
            let mut b = vec![0u8; store::PRIVATE_MASK.len];
            private_mask::store(&mut b, &[shown], turned).unwrap();
            assert_eq!(private_mask::load(&b, turned).unwrap(), [shown]);
            let raw = private_mask::load(&b, Default::default()).unwrap();
            assert_eq!(raw, [stored], "{turned:?}");
        }
    }

    #[test]
    fn masks_at_another_scale() {
        let upright = private_mask::Orientation::default();
        let mut b = le::words(&[0, 1, 4], store::PRIVATE_MASK.len);
        // (64, 96) 192x192 on 640x480.
        for (word, screen, v) in [
            (1, 640, 640 - 64 - 192),
            (2, 480, 96),
            (3, 640, 192),
            (4, 480, 192),
        ] {
            le::put(&mut b, 12 + 4 * word, screen | v << 16).unwrap();
        }
        assert_eq!(
            private_mask::load(&b, upright).unwrap(),
            [[100, 200, 300, 400]]
        );
    }
}
