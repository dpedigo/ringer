//! Protect's view of the video streams: the three channels, the encoder and
//! OSD settings it pushes (ChangeVideoSettings / ChangeOsdSettings), the
//! reply describing them, and the streams we push to its media server.

use crate::camera::{Capabilities, Encoder, Event, VideoSource};
use crate::media::{sink, streambuf, testpattern, xflv};
use serde_json::{json, Value};
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tokio::sync::mpsc::UnboundedSender;
use tokio::task::JoinHandle;

/// The three channels a UniFi camera offers.
#[derive(Clone, Copy)]
pub struct Profile {
    pub key: &'static str,
    pub width: u32,
    pub height: u32,
    /// streamId in the ChangeVideoSettings descriptor.
    pub stream_id: u32,
    /// streamOrdinal / sourceId, and channelId in the FLV metadata.
    pub ordinal: u32,
    /// Highest and default bitrate (bps). Protect 7.4.114 keeps the one it has
    /// saved, cut to this, and offers up to this.
    pub bitrate: u32,
    /// Default IDR interval (Protect's own default).
    pub idr_secs: u32,
}

const PROFILES: [Profile; 3] = [
    Profile {
        key: "video1",
        width: 1920,
        height: 1080,
        stream_id: 1,
        ordinal: 0,
        bitrate: 2_800_000,
        idr_secs: 5,
    },
    Profile {
        key: "video2",
        width: 1280,
        height: 720,
        stream_id: 2,
        ordinal: 1,
        bitrate: 1_200_000,
        idr_secs: 2,
    },
    Profile {
        key: "video3",
        width: 640,
        height: 360,
        stream_id: 4,
        ordinal: 2,
        bitrate: 300_000,
        idr_secs: 1,
    },
];

/// The profile for a stream key (unknown keys get the smallest).
pub fn profile(key: &str) -> &'static Profile {
    PROFILES
        .iter()
        .find(|p| p.key == key)
        .unwrap_or(&PROFILES[2])
}

/// What a stream's encoder runs with.
#[derive(Clone, PartialEq, Debug)]
pub struct Enc {
    pub fps: u32,
    /// Bits per second (Protect's bitRateVbrMax; null there = auto = our default).
    pub bitrate: u32,
    /// Keyframe interval in seconds (Protect's nMultiplier: High 5, Medium 2, Low 1).
    pub idr_secs: u32,
}

/// Defaults per stream (see `PROFILES`); the IDR interval matches Protect's
/// own defaults so a fresh connection doesn't restart streams to match them.
pub fn default_enc(key: &str) -> Enc {
    Enc::of(profile(key))
}

impl Enc {
    fn of(p: &Profile) -> Enc {
        Enc {
            fps: 15,
            bitrate: p.bitrate,
            idr_secs: p.idr_secs,
        }
    }
}

/// The Protect-side video state: each stream's encoder and OSD settings.
/// Clones share it.
#[derive(Clone, Default)]
pub struct Video(Arc<Inner>);

#[derive(Default)]
struct Inner {
    /// Encoder settings per stream key; absent = [`default_enc`].
    enc: Mutex<HashMap<String, Enc>>,
    /// On-screen text per stream key; absent = none.
    osd: Mutex<HashMap<String, Osd>>,
    /// The video codec each stream actually carries ("h264"/"h265").
    codecs: Mutex<HashMap<String, &'static str>>,
    /// The codec Protect last asked for per stream in ChangeVideoSettings.
    requested_codecs: Mutex<HashMap<String, &'static str>>,
    /// The camera's main and second encoders, in place of the [`PROFILES`]'.
    encoders: [Option<Encoder>; 2],
    /// Where the objects in the main stream's pictures go ([`Event::Track`]).
    events: Option<UnboundedSender<Event>>,
}

fn requested_codec(v: &Value) -> Option<&'static str> {
    let s = v["type"].as_str().or_else(|| v["codec"].as_str())?;
    match s {
        "h264" => Some("h264"),
        "h265" => Some("h265"),
        _ => None,
    }
}

impl Video {
    /// The streams of a camera with `caps`; sends the objects in their pictures
    /// to `events`.
    pub fn new(events: UnboundedSender<Event>, caps: &Capabilities) -> Self {
        Video(Arc::new(Inner {
            events: Some(events),
            encoders: [caps.main, caps.sub],
            ..Inner::default()
        }))
    }

    /// Stream `key` as the camera encodes it.
    fn profile(&self, key: &str) -> Profile {
        let mut p = *profile(key);
        if let Some(e) = self.0.encoders[usize::from(p.ordinal > 0)] {
            (p.width, p.height, p.bitrate) = (e.width, e.height, e.max_bitrate);
        }
        p
    }

    /// The video codec stream `key` carries (default h264 until a source says
    /// otherwise).
    pub fn codec(&self, key: &str) -> &'static str {
        self.0
            .codecs
            .lock()
            .unwrap()
            .get(key)
            .copied()
            .unwrap_or("h264")
    }

    /// Record the video codec a stream source reported. If Protect asked for
    /// a different codec, warn: the reply always reports the actual codec.
    pub fn set_codec(&self, key: &str, codec: &'static str) {
        {
            let mut m = self.0.codecs.lock().unwrap();
            if m.get(key).copied().unwrap_or("h264") != codec {
                tracing::info!(key, codec, "video codec");
                m.insert(key.to_string(), codec);
            }
        }
        let requested = self.0.requested_codecs.lock().unwrap().get(key).copied();
        if let Some(requested) = requested.filter(|r| *r != codec) {
            tracing::warn!(
                key,
                requested,
                actual = codec,
                "Protect asked for a video codec the source does not carry; replying with the actual codec"
            );
        }
    }

    /// The encoder settings for stream `key` (defaults if unset).
    pub fn enc(&self, key: &str) -> Enc {
        self.0
            .enc
            .lock()
            .unwrap()
            .get(key)
            .cloned()
            .unwrap_or_else(|| Enc::of(&self.profile(key)))
    }

    /// Apply the fields Protect set in one stream's ChangeVideoSettings entry.
    /// Returns true if anything changed.
    pub fn apply_video_settings(&self, key: &str, v: &Value) -> bool {
        if let Some(requested) = requested_codec(v) {
            self.0
                .requested_codecs
                .lock()
                .unwrap()
                .insert(key.to_string(), requested);
            let actual = self.0.codecs.lock().unwrap().get(key).copied();
            if let Some(actual) = actual.filter(|a| *a != requested) {
                tracing::warn!(
                    key,
                    requested,
                    actual,
                    "Protect asked for a video codec the source does not carry; replying with the actual codec"
                );
            }
        }
        let mut e = self.enc(key);
        let before = e.clone();
        if let Some(fps) = v["fps"].as_u64().filter(|f| (1..=30).contains(f)) {
            e.fps = fps as u32;
        }
        if let Some(b) = v["bitRateVbrMax"].as_u64().filter(|b| *b >= 32_000) {
            e.bitrate = b as u32;
        }
        if let Some(n) = v["nMultiplier"].as_u64().filter(|n| (1..=10).contains(n)) {
            e.idr_secs = n as u32;
        }
        if e == before {
            return false;
        }
        tracing::info!(key, ?before, after = ?e, "encoder settings changed");
        self.0.enc.lock().unwrap().insert(key.to_string(), e);
        true
    }

    /// The on-screen text for stream `key` (none if unset).
    pub fn osd(&self, key: &str) -> Osd {
        self.0
            .osd
            .lock()
            .unwrap()
            .get(key)
            .cloned()
            .unwrap_or_default()
    }

    /// Apply ChangeOsdSettings. Protect sends one entry per stream (`_1`.. for
    /// video1..) plus a shared datetimeFormat. Returns the streams that changed.
    pub fn apply_osd_settings(&self, p: &Value) -> Vec<String> {
        let fmt = p["datetimeFormat"]
            .as_str()
            .unwrap_or("%Y-%m-%d %H:%M:%S")
            .to_string();
        let mut changed = Vec::new();
        for (slot, key) in [("_1", "video1"), ("_2", "video2"), ("_3", "video3")] {
            let s = &p[slot];
            if s.is_null() {
                continue;
            }
            let new = Osd {
                tag: s["tag"].as_str().unwrap_or("").to_string(),
                date: s["enableDate"].as_u64().unwrap_or(0) == 1
                    || s["enableDate"].as_bool() == Some(true),
                fmt: fmt.clone(),
            };
            let mut m = self.0.osd.lock().unwrap();
            // Restart only when what's drawn changes (e.g. the date format alone
            // doesn't matter while the date is off).
            let old_text = m.get(key).and_then(testpattern::osd_text);
            let new_text = testpattern::osd_text(&new);
            m.insert(key.to_string(), new);
            if old_text != new_text {
                tracing::info!(key, text = ?new_text, "OSD changed");
                changed.push(key.to_string());
            }
        }
        changed
    }

    /// One video stream descriptor, reporting the encoder settings and the
    /// actual source codec, and where we stream (not running → /dev/null).
    fn vstream(&self, key: &str, running: Option<&Running>) -> Value {
        let p = self.profile(key);
        let e = self.enc(key);
        let codec = self.codec(key);
        let (dests, params) = match running {
            Some(Running {
                dests,
                name: Some(stream_name),
                ..
            }) => (
                json!(dests),
                json!({
                    "audioId": Value::Null, "streamName": stream_name,
                    "suppressAudio": Value::Null, "suppressVideo": Value::Null,
                    "videoId": Value::Null,
                }),
            ),
            _ => (json!(["file:///dev/null"]), Value::Null),
        };
        json!({
            "M": 1, "N": 30,
            "avSerializer": {
                "destinations": dests,
                "parameters": params,
                "type": "extendedFlv",
            },
            // The bitrate we really encode at.
            "bitRateCbrAvg": e.bitrate / 2, "bitRateVbrMax": e.bitrate, "bitRateVbrMin": 48000,
            "description": format!("{key} video track"), "enabled": true,
            "fps": e.fps, "gopModel": 0, "height": p.height, "horizontalFlip": false,
            "isCbr": false, "maxFps": 30, "minClientAdaptiveBitRate": 0,
            "minMotionAdaptiveBitRate": 0, "nMultiplier": e.idr_secs, "name": key,
            "sourceId": p.ordinal, "streamId": p.stream_id, "streamOrdinal": p.ordinal, "type": codec,
            "codec": codec,
            "validBitrateRangeMax": p.bitrate, "validBitrateRangeMin": 32000,
            "validFpsValues": [1,2,3,4,5,6,8,9,10,12,15,16,18,20,24,25,30],
            "verticalFlip": false, "width": p.width,
        })
    }

    /// Full ChangeVideoSettings response for the streams we're running (keyed
    /// video1/2/3), from keshavdv/unifi-cam-proxy's base.py (MIT,
    /// THIRD_PARTY_NOTICES.md).
    pub fn video_payload(&self, streams: &HashMap<String, Running>, mic_volume: u64) -> Value {
        json!({
            "audio": {
                "bitRate": 64000, "channels": 1, "description": "audio track",
                "enableTemporalNoiseShaping": false, "enabled": true, "mode": 0,
                // At adoption Protect reads audio.volume from this reply as the mic
                // volume, and sets isMicEnabled = volume > 0 once (the UI can't turn
                // a disabled mic on later). A volume of 0 here leaves the mic off for
                // good, so it is 100 unless Protect set another (Settings::mic_volume).
                "quality": 0, "sampleRate": 48000, "type": "aac",
                "volume": mic_volume,
            },
            "firmwarePath": "/lib/firmware/",
            "video": {
                "enableHrd": false, "hdrMode": 0, "lowDelay": false,
                "videoMode": "default",
                "videoCodec": self.codec("video1"),
                "mjpg": {
                    "avSerializer": {
                        "destinations": ["file:///tmp/snap.jpeg", "file:///tmp/snap_av.jpg"],
                        "parameters": {
                            "audioId": 1000, "enableTimestampsOverlapAvoidance": false,
                            "suppressAudio": true, "suppressVideo": false, "videoId": 1001,
                        },
                        "type": "mjpg",
                    },
                    "bitRateCbrAvg": 500000, "bitRateVbrMax": 500000,
                    "bitRateVbrMin": Value::Null, "description": "JPEG pictures",
                    "enabled": true, "fps": 5, "height": 720, "isCbr": false,
                    "maxFps": 5, "minClientAdaptiveBitRate": 0,
                    "minMotionAdaptiveBitRate": 0, "nMultiplier": Value::Null,
                    "name": "mjpg", "quality": 80, "sourceId": 3, "streamId": 8,
                    "streamOrdinal": 3, "type": "mjpg", "validBitrateRangeMax": 6000000,
                    "validBitrateRangeMin": 32000, "width": 1280,
                },
                "video1": self.vstream("video1", streams.get("video1")),
                "video2": self.vstream("video2", streams.get("video2")),
                "video3": self.vstream("video3", streams.get("video3")),
                "vinFps": 30,
            },
        })
    }
}

/// The onMetaData Protect is told for stream `p` encoded with `e`.
fn stream_info(p: &Profile, name: &str, e: &Enc) -> xflv::StreamInfo {
    xflv::StreamInfo {
        name: name.to_string(),
        stream_id: p.ordinal,
        width: p.width,
        height: p.height,
        fps: e.fps,
        video_bps: e.bitrate,
        audio_bps: 64_000,
    }
}

/// On-screen text for one stream.
#[derive(Clone, PartialEq, Debug, Default)]
pub struct Osd {
    pub tag: String,
    pub date: bool,
    /// strftime format Protect sends (datetimeFormat), e.g. "%Y-%m-%d  %r".
    pub fmt: String,
}

/// A video stream we're pushing to Protect. Dropping it stops the stream.
pub struct Running {
    handle: JoinHandle<()>,
    /// The video state, for encoder and OSD settings while streaming.
    video: Video,
    src: VideoSource,
    /// The camera's MAC, naming the test pattern's scratch files.
    mac: String,
    dests: Vec<String>,
    name: Option<String>,
    host: String,
    port: u16,
    /// The media server has the stream ([`sink::Target::connected`]).
    connected: Arc<AtomicBool>,
}

impl Running {
    /// Start pushing stream `key` from `src` to the first TCP destination in
    /// `dests`. None if none of them is one.
    pub fn start(
        video: Video,
        src: VideoSource,
        mac: &str,
        key: &str,
        dests: Vec<String>,
        name: Option<String>,
    ) -> Option<Running> {
        let (host, port) = dests.iter().find_map(|d| parse_dest(d))?;
        // The direct backend's stream buffer header already knows its encoder.
        if let VideoSource::StreamBuffer { channel, stream } = &src {
            if let Ok(c) = crate::reolink::streambuf::probe_encoder(*channel, *stream) {
                video.set_codec(key, c.name());
            }
        }
        let mut r = Running {
            handle: tokio::spawn(async {}),
            video,
            src,
            mac: mac.to_string(),
            dests,
            name,
            host,
            port,
            connected: Arc::default(),
        };
        r.spawn(key);
        Some(r)
    }

    /// Whether Protect's request to send the stream to `dests` as `name` needs
    /// a new connection. It does when this one is already open: Protect (7.4.114)
    /// asks again after it dropped its entry for a stream
    /// (`ensureCameraStreams: clearing stale _inStreams`, seconds after the
    /// camera reconnects), then waits for a new connection, asking every 10 s,
    /// and shows no video until it gets one. One still connecting will do.
    pub fn needs_restart(&self, dests: &[String], name: Option<&str>) -> bool {
        self.connected.load(Ordering::Relaxed)
            || self.dests != dests
            || self.name.as_deref() != name
    }

    /// (Re)start the task that keeps pushing the stream (Protect asks for
    /// retryInterval=1). Aborting it drops the ffmpeg child, which kills it.
    fn spawn(&mut self, key: &str) {
        self.handle.abort();
        // The aborted task clears its own flag when it's dropped, maybe later.
        self.connected = Arc::default();
        let connected = self.connected.clone();
        let (video, src, mac, key) = (
            self.video.clone(),
            self.src.clone(),
            self.mac.clone(),
            key.to_string(),
        );
        let (host, port, name) = (
            self.host.clone(),
            self.port,
            self.name.clone().unwrap_or_default(),
        );
        self.handle = tokio::spawn(async move {
            loop {
                // One read of the settings per attempt, so the metadata
                // matches what is encoded.
                let e = video.enc(&key);
                let target = sink::Target {
                    host: host.clone(),
                    port,
                    key: key.clone(),
                    info: stream_info(&video.profile(&key), &name, &e),
                    on_codec: Some({
                        let video = video.clone();
                        let key = key.clone();
                        std::sync::Arc::new(move |codec| video.set_codec(&key, codec))
                    }),
                    on_objects: video.0.events.clone().map(|tx| {
                        std::sync::Arc::new(move |o| {
                            let _ = tx.send(Event::Track(o));
                        }) as std::sync::Arc<dyn Fn(_) + Send + Sync>
                    }),
                    connected: connected.clone(),
                };
                let r = match &src {
                    // In-process, no ffmpeg: the on-device path.
                    VideoSource::StreamBuffer { channel, stream } => {
                        streambuf::stream_once(*channel, *stream, &target).await
                    }
                    VideoSource::TestPattern => {
                        testpattern::stream_once(&target, &mac, &e, &video.osd(&key)).await
                    }
                };
                if let Err(e) = r {
                    tracing::warn!(key, "stream ended: {e:#}");
                }
                tokio::time::sleep(Duration::from_secs(1)).await;
            }
        });
    }
}

impl Drop for Running {
    fn drop(&mut self) {
        self.handle.abort();
    }
}

/// Parse a UniFi stream destination like
/// "tcp://192.168.1.1:7550?retryInterval=1&connectTimeout=5" into host:port.
pub fn parse_dest(url: &str) -> Option<(String, u16)> {
    let u = url::Url::parse(url).ok().filter(|u| u.scheme() == "tcp")?;
    let host = u.host_str()?.trim_matches(['[', ']']);
    Some((host.to_string(), u.port()?))
}

/// What a ChangeVideoSettings entry asks of one stream.
pub enum VideoCmd {
    /// Encoder settings only (no avSerializer): keep streaming.
    Settings,
    /// Destinations `[]` or file:///dev/null.
    Stop,
    Start {
        dests: Vec<String>,
        name: Option<String>,
    },
}

pub fn video_cmd(v: &Value) -> VideoCmd {
    let av = &v["avSerializer"];
    let Some(list) = av["destinations"].as_array() else {
        return VideoCmd::Settings;
    };
    let dests: Vec<String> = list
        .iter()
        .filter_map(|x| x.as_str().map(String::from))
        .collect();
    if dests.is_empty() || dests.iter().any(|d| d.contains("/dev/null")) {
        return VideoCmd::Stop;
    }
    VideoCmd::Start {
        dests,
        name: av["parameters"]["streamName"].as_str().map(String::from),
    }
}

/// Restart a running stream (new encoder settings or OSD) to the same
/// destination and stream name. Not for the stream buffer: copied video
/// ignores both.
pub fn restart_stream(key: &str, streams: &mut HashMap<String, Running>) {
    let Some(r) = streams.get_mut(key) else {
        return;
    };
    if r.src != VideoSource::TestPattern {
        return;
    }
    tracing::info!(key, "restarting video stream with new settings");
    r.spawn(key);
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The test pattern pushed to a media server: the bootstrap, then video
    /// from ffmpeg. Needs ffmpeg.
    #[tokio::test]
    async fn test_pattern_reaches_the_media_server() {
        use tokio::io::AsyncReadExt;
        let l = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let dest = format!("tcp://127.0.0.1:{}", l.local_addr().unwrap().port());
        let video = Video::default();
        video.apply_video_settings("video3", &json!({"fps": 10}));
        let dests = vec![dest];
        let r = Running::start(
            video,
            VideoSource::TestPattern,
            "AABBCCDDEE0F",
            "video3",
            dests.clone(),
            Some("test".into()),
        )
        .unwrap();
        assert!(!r.needs_restart(&dests, Some("test")), "still connecting");
        assert!(r.needs_restart(&dests, Some("other")));
        let (mut c, _) = tokio::time::timeout(Duration::from_secs(10), l.accept())
            .await
            .unwrap()
            .unwrap();
        let mut got = Vec::new();
        let mut buf = [0u8; 4096];
        let deadline = tokio::time::Instant::now() + Duration::from_secs(10);
        while got.len() < 20_000 && tokio::time::Instant::now() < deadline {
            match tokio::time::timeout_at(deadline, c.read(&mut buf)).await {
                Ok(Ok(n)) if n > 0 => got.extend_from_slice(&buf[..n]),
                _ => break,
            }
        }
        assert!(r.needs_restart(&dests, Some("test")), "asked again");
        drop(r);
        assert_eq!(&got[..3], b"FLV");
        // onMetaData carries the stream's settings: fps 10 as an AMF double.
        let ten = 10f64.to_be_bytes();
        assert!(
            got.windows(8).any(|w| w == ten),
            "no fps 10 in the metadata"
        );
        assert!(
            got.len() >= 20_000,
            "only {} bytes from the test pattern",
            got.len()
        );
    }

    #[test]
    fn protect_is_told_what_the_camera_encodes() {
        let caps = Capabilities {
            main: Some(Encoder {
                width: 2560,
                height: 1920,
                max_bitrate: 6_144_000,
            }),
            sub: Some(Encoder {
                width: 640,
                height: 480,
                max_bitrate: 512_000,
            }),
            ..Capabilities::default()
        };
        let video = Video::new(tokio::sync::mpsc::unbounded_channel().0, &caps);
        // Turned down, it can be turned up again.
        video.apply_video_settings("video1", &json!({"bitRateVbrMax": 2_800_000}));
        let p = video.video_payload(&HashMap::new(), 100);
        let told = |k: &str| {
            ["width", "height", "bitRateVbrMax", "validBitrateRangeMax"]
                .map(|f| p["video"][k][f].as_u64().unwrap())
        };
        assert_eq!(told("video1"), [2560, 1920, 2_800_000, 6_144_000]);
        assert_eq!(told("video2"), [640, 480, 512_000, 512_000]);
        assert_eq!(told("video3"), [640, 480, 512_000, 512_000]);
    }

    #[test]
    fn parse_dest_reads_host_and_port() {
        let d = parse_dest("tcp://192.168.1.1:7550?retryInterval=1&connectTimeout=5");
        assert_eq!(d, Some(("192.168.1.1".into(), 7550)));
        assert_eq!(
            parse_dest("tcp://[fd00::1]:7550"),
            Some(("fd00::1".into(), 7550))
        );
        assert_eq!(parse_dest("file:///dev/null"), None);
    }

    #[test]
    fn video_settings_null_means_unchanged() {
        let video = Video::default();
        let v = json!({ "fps": 10, "bitRateVbrMax": null, "nMultiplier": 2 });
        assert!(video.apply_video_settings("videoT", &v));
        let e = video.enc("videoT");
        assert_eq!(
            (e.fps, e.bitrate, e.idr_secs),
            (10, default_enc("videoT").bitrate, 2)
        );
        assert!(!video.apply_video_settings("videoT", &v));
    }
}
