//! What the bridge needs from a camera, whatever the camera is.
//!
//! The Protect side (`protect`) speaks to Protect and to a [`Camera`]; a
//! backend (`reolink::Device`, `generic`) implements
//! [`Camera`] for one kind of camera. Nothing in this interface is Protect's
//! wire format or a camera's own API: a backend never parses Protect's JSON,
//! and the Protect side never calls a camera's API.

pub mod settings;

use crate::media::sink::Target;
use anyhow::Result;
use settings::{Change, Image};
use std::future::Future;
use std::path::PathBuf;
use tokio::sync::mpsc::UnboundedSender;

/// A detected object's bounding box in the frame, normalised to 0..1:
/// `(x, y)` is the top-left corner, `w` and `h` the size.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BBox {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
}

impl BBox {
    /// The box between two opposite corners `[x1, y1, x2, y2]`, in the pixels
    /// of a `w` x `h` frame and cut to it; None if nothing is left.
    pub fn from_corners([x1, y1, x2, y2]: [u16; 4], w: u16, h: u16) -> Option<BBox> {
        let (left, right) = (x1.min(x2).min(w), x1.max(x2).min(w));
        let (top, bottom) = (y1.min(y2).min(h), y1.max(y2).min(h));
        let of = |v: u16, max: u16| f32::from(v) / f32::from(max);
        (right > left && bottom > top).then(|| BBox {
            x: of(left, w),
            y: of(top, h),
            w: of(right - left, w),
            h: of(bottom - top, h),
        })
    }

    pub fn area(&self) -> f32 {
        self.w * self.h
    }
}

/// The object types Protect has detections for.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum ObjectType {
    Person,
    Vehicle,
    Animal,
    Package,
}

impl ObjectType {
    pub const ALL: [ObjectType; 4] = [Self::Person, Self::Vehicle, Self::Animal, Self::Package];

    /// Protect's name for it.
    pub fn name(self) -> &'static str {
        match self {
            Self::Person => "person",
            Self::Vehicle => "vehicle",
            Self::Animal => "animal",
            Self::Package => "package",
        }
    }

    pub fn from_name(name: &str) -> Option<ObjectType> {
        Self::ALL.into_iter().find(|t| t.name() == name)
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum VideoCodec {
    #[default]
    H264,
    H265,
}

impl VideoCodec {
    /// Protect's name for it.
    pub fn name(self) -> &'static str {
        match self {
            Self::H264 => "h264",
            Self::H265 => "h265",
        }
    }

    pub fn from_name(name: &str) -> Option<VideoCodec> {
        [Self::H264, Self::H265]
            .into_iter()
            .find(|c| c.name() == name)
    }
}

/// An object in one picture of the main stream.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tracked {
    pub object: ObjectType,
    pub bbox: BBox,
    /// The detector's confidence, 0..100.
    pub score: u32,
}

/// What the camera's detector and buttons report. Send it as it changes;
/// the Protect side turns it into Protect's events (tracks, motion spans,
/// the parked-vehicle filter, rings) in `protect::live`.
#[derive(Debug, Clone, PartialEq)]
pub enum Event {
    /// The detector's whole state: motion, each object type on or off, and
    /// the boxes of the detected objects when the camera reports them
    /// (normalised 0..1; empty means the Protect side uses a fixed box).
    /// Send `Detect { motion: false, objects: vec![], boxes: vec![] }` when
    /// the detector can no longer be heard, so nothing stays open in Protect.
    Detect {
        motion: bool,
        objects: Vec<(ObjectType, bool)>,
        boxes: Vec<(ObjectType, BBox)>,
    },
    /// Every object in the newest picture, sent while the main stream is
    /// read, several times a second. It moves and extends the detections
    /// that [`Event::Detect`] starts, and never starts one.
    Track(Vec<Tracked>),
    /// The doorbell button was pressed (a rising edge, once per press).
    Ring,
    /// The camera switched between day and night (true = night), or said
    /// which it is.
    Night(bool),
}

/// What one of the camera's encoders makes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Encoder {
    pub width: u32,
    pub height: u32,
    /// The most it can be set to, bits per second.
    pub max_bitrate: u32,
}

/// What the camera can do beyond what every camera does.
#[derive(Debug, Clone, Default)]
pub struct Capabilities {
    /// The camera applies Protect's settings ([`Camera::apply`]).
    pub settings: bool,
    /// Privacy masks the camera can draw: how many rectangles. None = none.
    pub privacy_masks: Option<u32>,
    /// Object types the camera's detector can report. The Protect side
    /// advertises these (`protect::hello::smart_types`) and ignores events
    /// and settings for any other type.
    pub objects: Vec<ObjectType>,
    /// The codec the main stream (`video1`) carries at hello time.
    /// Protect is told H.265 is available only when this is H.265.
    pub main_codec: VideoCodec,
    /// The encoder of the main stream (`video1`); None = a test pattern's.
    pub main: Option<Encoder>,
    /// The encoder of the second stream (`video2` and `video3`).
    pub sub: Option<Encoder>,
    /// An SD card with the camera's recordings is attached (direct backend).
    /// Protect is told `hasEdgeRecording` and `hotplug.sdCardAttached` only
    /// then, and asks for storage details and downloads.
    pub sd_card: bool,
}

/// An SD card mounted in the camera, as Protect's storage sync expects it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SdCard {
    /// Mount point on the camera (`/mnt/sda`).
    pub mount_point: String,
    /// Card serial (or another stable identifier).
    pub serial: String,
    /// Total size in bytes.
    pub size: u64,
    /// Used size in bytes, as of the last change the camera reported (on a
    /// Reolink not each recording: `reolink::sd::MSG_STG_STAT_NOTIFY`).
    pub used: u64,
}

/// What Protect's Internal Storage Manage sets for recording.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RecordMode {
    Off,
    FullTime,
    SmartDetect,
}

/// Which of the camera's streams recordings come from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RecordStream {
    #[default]
    Main,
    Sub,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RecordingSettings {
    pub mode: Option<RecordMode>,
    pub stream: Option<RecordStream>,
}

/// One recording file on the camera's card that overlaps a requested range.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Recording {
    /// File name, also the zip entry name Protect gives the user.
    pub name: String,
    pub path: PathBuf,
    /// Recording start, Unix milliseconds.
    pub begin_ms: u64,
    /// Recording end, Unix milliseconds.
    pub end_ms: u64,
}

/// On-screen text for one stream.
#[derive(Clone, PartialEq, Debug, Default)]
pub struct Osd {
    pub tag: String,
    /// The strftime format to show the date in, e.g. "%Y-%m-%d  %r"; None = no
    /// date.
    pub date: Option<String>,
}

/// One talk session's audio, from the first datagram to [`TalkSink::end`].
pub trait TalkSink: Send {
    /// AAC access units from one datagram.
    fn aac(&mut self, units: Vec<Au>) -> std::io::Result<()>;
    /// One Opus packet (the RTP path, header already stripped).
    fn opus(&mut self, packet: &[u8]) -> std::io::Result<()>;
    /// The session is over (idle). Returns where the audio went, for the log.
    fn end(self: Box<Self>) -> std::io::Result<String>;
}

pub trait Camera: Send + Sync + 'static {
    fn capabilities(&self) -> Capabilities;

    /// Start the camera's background work (event sources, snapshots, keeping
    /// its own firmware updates off, ...). Called once; events go to `events`.
    fn start(&self, events: UnboundedSender<Event>);

    /// The camera's own name (on the Reolink, `DEV_NAME` over the bus), if it
    /// has one and answers in time. Default: none.
    fn camera_name(&self) -> impl Future<Output = Option<String>> + Send {
        async { None }
    }

    /// Start the camera's local control socket (e.g. for `ringer upgrade`
    /// to run through the bridge's own bus connection). No-op by default.
    fn serve_control(&self, _path: &str) {}

    /// Send stream `to.key` (`video1` high, `video2`, `video3` low) with its
    /// audio until it fails; it's then called again. Cancelled when Protect
    /// stops the stream and, unless [`Capabilities::settings`], to start over
    /// with new encoder settings or on-screen text.
    fn stream(&self, to: &Target) -> impl Future<Output = Result<()>> + Send;

    /// The codec stream `key` carries, if that's known before it's sent.
    fn codec(&self, _key: &str) -> Option<VideoCodec> {
        None
    }

    /// A full-size JPEG of `video1` now, if the camera can give one.
    fn snapshot(&self) -> impl Future<Output = Option<Vec<u8>>> + Send;

    /// A JPEG of `video1` now, preferably around `width` x `height` (the
    /// camera may return a different size; the Protect side crops and scales
    /// it). Default: the full-size [`Camera::snapshot`].
    fn snapshot_sized(
        &self,
        _width: u32,
        _height: u32,
    ) -> impl Future<Output = Option<Vec<u8>>> + Send {
        self.snapshot()
    }

    /// Restart the camera. An error means it can't: the session reconnects as
    /// if it had.
    fn reboot(&self) -> impl Future<Output = Result<()>> + Send;

    /// The speaker for a talk session that has just started, or None if the
    /// camera has none to play it on (the session's audio is dropped).
    fn talk(&self) -> Option<Box<dyn TalkSink>>;

    /// Apply one of Protect's settings changes, setting only what differs
    /// from the camera's own. Called one at a time from a background task,
    /// and only when [`Capabilities::settings`]. An error is logged; Protect
    /// sends its settings again at its next connect.
    fn apply(&self, _change: Change) -> impl Future<Output = Result<()>> + Send {
        async { Ok(()) }
    }

    /// The picture settings as the camera last read them (for Protect's
    /// ChangeIspSettings reply). Default: none known.
    fn image(&self) -> Image {
        Image::default()
    }

    fn sd_card(&self) -> Option<SdCard> {
        None
    }

    /// A watch for the SD card state, changed whenever [`Camera::sd_card`]
    /// changes. Default: none, for a camera whose card never changes.
    fn sd_card_watch(&self) -> Option<tokio::sync::watch::Receiver<Option<SdCard>>> {
        None
    }

    /// Apply Protect's Internal Storage recording mode and stream selection.
    /// Default: nothing.
    fn set_recording(
        &self,
        _settings: RecordingSettings,
    ) -> impl Future<Output = Result<()>> + Send {
        async { Ok(()) }
    }

    fn unmount_sd(&self) -> impl Future<Output = Result<()>> + Send {
        async { Ok(()) }
    }

    fn format_sd(&self) -> impl Future<Output = Result<()>> + Send {
        async { Ok(()) }
    }

    /// Recordings on the card overlapping `[begin_ms, end_ms]` (Unix
    /// milliseconds). Default: none. The Protect side answers
    /// `GetEdgeRecordingFiles` with the count and uploads each file.
    fn recordings(
        &self,
        _begin_ms: u64,
        _end_ms: u64,
    ) -> impl Future<Output = Result<Vec<Recording>>> + Send {
        async { Ok(Vec::new()) }
    }
}

/// One AAC access unit and the stream parameters it came with.
#[derive(Clone, Debug)]
pub struct Au {
    pub obj: u8,
    pub rate_idx: usize,
    pub channels: u8,
    pub data: Vec<u8>,
}

impl Au {
    /// The ADTS frame at the start of `d`, and the rest.
    pub fn split_adts(d: &[u8]) -> Option<(Au, &[u8])> {
        if d.len() < 7 || d[0] != 0xFF || d[1] & 0xF0 != 0xF0 {
            return None;
        }
        let hl = if d[1] & 1 == 0 { 9 } else { 7 }; // CRC present
        let len = ((d[3] as usize & 3) << 11) | ((d[4] as usize) << 3) | (d[5] as usize >> 5);
        if len < hl || len > d.len() {
            return None;
        }
        let au = Au {
            obj: (d[2] >> 6) + 1,
            rate_idx: ((d[2] >> 2) & 15) as usize,
            channels: ((d[2] & 1) << 2) | (d[3] >> 6),
            data: d[hl..len].to_vec(),
        };
        Some((au, &d[len..]))
    }

    /// The AudioSpecificConfig: object type 5, rate index 4, channels 4 bits.
    pub fn asc(&self) -> [u8; 2] {
        ((self.obj as u16) << 11 | (self.rate_idx as u16) << 7 | (self.channels as u16) << 3)
            .to_be_bytes()
    }
}

/// ADTS header for one raw AAC frame of `len` bytes.
#[cfg(test)]
pub fn adts_header(obj: u8, rate_idx: usize, channels: u8, len: usize) -> [u8; 7] {
    let full = len + 7;
    let profile = obj.saturating_sub(1) & 3; // object type - 1
    [
        0xFF,
        0xF1,
        (profile << 6) | ((rate_idx as u8 & 15) << 2) | (channels >> 2),
        ((channels & 3) << 6) | ((full >> 11) as u8 & 0x03),
        (full >> 3) as u8,
        (((full & 7) as u8) << 5) | 0x1F,
        0xFC,
    ]
}
