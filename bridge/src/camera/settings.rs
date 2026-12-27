//! Settings Protect sets on a camera, in the camera's terms rather than
//! Protect's messages. Protect sends them in parts: a field that is `None` was
//! not named and stays as the camera has it.

use super::ObjectType;

/// A point on the frame, 0..1000 each way from the top left (y down).
pub type Point = (f64, f64);

/// A closed polygon; fewer than 3 points covers nothing.
pub type Polygon = Vec<Point>;

/// What the camera does for the dark.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IrMode {
    /// IR LEDs and night (black and white) as the light falls.
    Auto,
    /// IR LEDs on and night forced.
    On,
    /// No IR LEDs, always colour.
    Off,
    /// No IR LEDs, but the IR-cut filter still switches at night (black and
    /// white).
    FilterOnly,
}

/// The picture. Levels are 0..100 (50 is neutral).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Image {
    pub brightness: Option<u8>,
    pub contrast: Option<u8>,
    pub saturation: Option<u8>,
    pub sharpness: Option<u8>,
    /// Upside down.
    pub flip: Option<bool>,
    /// Left-right.
    pub mirror: Option<bool>,
    pub ir: Option<IrMode>,
    /// Protect's Custom night-vision threshold (`icrCustomValue`, 0..10;
    /// 10 = under 1 lux, 0 = 30 lux).
    pub ir_threshold: Option<u8>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Corner {
    TopLeft,
    TopRight,
    BottomLeft,
    BottomRight,
}

/// What the camera draws on its picture.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Overlay {
    pub date: Option<bool>,
    /// strftime, e.g. "%Y-%m-%d  %r".
    pub date_format: Option<String>,
    /// The text to show, which is the camera's name; empty = none.
    pub name: Option<String>,
    pub logo: Option<bool>,
    /// Where the date goes.
    pub position: Option<Corner>,
}

/// Sounds and the status light.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Sound {
    /// The light on the camera's face.
    pub status_light: Option<bool>,
    /// Talk volume, 0..100; 0 is off.
    pub speaker_volume: Option<u8>,
    /// Whether a press rings: the doorbell's own speaker and its chimes.
    pub chime: Option<bool>,
}

/// One stream's encoder.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct StreamEncoding {
    pub fps: Option<u32>,
    /// Bits per second.
    pub max_bitrate: Option<u32>,
    /// Seconds between keyframes.
    pub idr_secs: Option<u32>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Encoding {
    /// Protect's high-quality stream (video1).
    pub high: StreamEncoding,
    /// Its medium one (video2).
    pub medium: StreamEncoding,
    /// Its low one (video3).
    pub low: StreamEncoding,
    /// Sound in the streams.
    pub audio: Option<bool>,
}

/// Where motion counts, and how readily (0..100, higher = more sensitive).
#[derive(Debug, Clone, PartialEq)]
pub struct MotionZone {
    pub area: Polygon,
    pub sensitivity: Option<f64>,
}

/// Where smart detections of some object types count.
#[derive(Debug, Clone, PartialEq)]
pub struct DetectZone {
    pub area: Polygon,
    /// 0..100, higher = more sensitive.
    pub sensitivity: Option<f64>,
    pub objects: Vec<ObjectType>,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Change {
    Image(Image),
    /// The whole set, in Protect's order; empty = no masks.
    PrivacyMasks(Vec<Polygon>),
    Overlay(Overlay),
    Sound(Sound),
    Name(String),
    Encoding(Encoding),
    /// The whole set; never empty.
    MotionZones(Vec<MotionZone>),
    /// The whole set: an object type no zone lists is left as it is.
    DetectZones {
        zones: Vec<DetectZone>,
        exclude: Vec<Polygon>,
    },
}
