//! Protect's view of the video streams: the three channels, the encoder
//! settings it pushes (ChangeVideoSettings), the reply describing them, and the
//! streams we push to its media server.

use super::settings::stream_encoding;
use crate::camera::{Camera, Capabilities, Encoder, VideoCodec};
use crate::media::{sink, xflv};
use serde_json::{json, Value};
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;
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
fn profile(key: &str) -> &'static Profile {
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

impl Enc {
    /// The defaults of a stream with profile `p`; the IDR interval matches
    /// Protect's own, so a fresh connection doesn't restart streams to match it.
    fn of(p: &Profile) -> Enc {
        Enc {
            fps: 15,
            bitrate: p.bitrate,
            idr_secs: p.idr_secs,
        }
    }
}

/// The Protect-side video state: each stream's encoder settings and codec.
/// Clones share it.
#[derive(Clone, Default)]
pub struct Video(Arc<Inner>);

#[derive(Default)]
struct Inner {
    /// By stream key.
    streams: Mutex<HashMap<String, Stream>>,
    /// The camera's main and second encoders, in place of the [`PROFILES`]'.
    encoders: [Option<Encoder>; 2],
}

#[derive(Default)]
struct Stream {
    /// None = its profile's ([`Enc::of`]).
    enc: Option<Enc>,
    /// The video codec it actually carries.
    codec: Option<VideoCodec>,
    /// The codec Protect last asked for in ChangeVideoSettings.
    requested: Option<VideoCodec>,
}

/// The reply always reports the actual codec: warn when Protect asked for
/// another.
fn check_codec(key: &str, requested: Option<VideoCodec>, actual: Option<VideoCodec>) {
    if let (Some(requested), Some(actual)) = (requested, actual) {
        if requested != actual {
            tracing::warn!(
                key,
                requested = requested.name(),
                actual = actual.name(),
                "Protect asked for a video codec the source does not carry; replying with the actual codec"
            );
        }
    }
}

fn requested_codec(v: &Value) -> Option<VideoCodec> {
    VideoCodec::from_name(v["type"].as_str().or_else(|| v["codec"].as_str())?)
}

impl Video {
    /// The streams of a camera with `caps`.
    pub fn new(caps: &Capabilities) -> Self {
        Video(Arc::new(Inner {
            encoders: [caps.main, caps.sub],
            ..Inner::default()
        }))
    }

    fn with<T>(&self, key: &str, f: impl FnOnce(&mut Stream) -> T) -> T {
        f(self
            .0
            .streams
            .lock()
            .unwrap()
            .entry(key.to_string())
            .or_default())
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
    pub fn codec(&self, key: &str) -> VideoCodec {
        self.with(key, |s| s.codec).unwrap_or_default()
    }

    /// Record the video codec a stream source reported.
    pub fn set_codec(&self, key: &str, codec: VideoCodec) {
        let requested = self.with(key, |s| {
            if s.codec.unwrap_or_default() != codec {
                tracing::info!(key, codec = codec.name(), "video codec");
                s.codec = Some(codec);
            }
            s.requested
        });
        check_codec(key, requested, Some(codec));
    }

    pub fn enc(&self, key: &str) -> Enc {
        self.with(key, |s| s.enc.clone())
            .unwrap_or_else(|| Enc::of(&self.profile(key)))
    }

    /// Keep what Protect set in one stream's ChangeVideoSettings entry, to
    /// report it back and for the streams started from now on.
    pub fn set_encoding(&self, key: &str, v: &Value) {
        if let Some(requested) = requested_codec(v) {
            let actual = self.with(key, |s| {
                s.requested = Some(requested);
                s.codec
            });
            check_codec(key, Some(requested), actual);
        }
        let mut e = self.enc(key);
        let before = e.clone();
        let new = stream_encoding(v);
        e.fps = new.fps.unwrap_or(e.fps);
        e.bitrate = new.max_bitrate.unwrap_or(e.bitrate);
        e.idr_secs = new.idr_secs.unwrap_or(e.idr_secs);
        if e != before {
            tracing::info!(key, ?before, after = ?e, "encoder settings changed");
            self.with(key, |s| s.enc = Some(e));
        }
    }

    /// One video stream descriptor, reporting the encoder settings and the
    /// actual source codec, and where we stream (not running → /dev/null).
    fn vstream(&self, key: &str, running: Option<&Running>) -> Value {
        let p = self.profile(key);
        let e = self.enc(key);
        let codec = self.codec(key).name();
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
                // Protect reads this once at adoption as the mic volume and
                // sets isMicEnabled = volume > 0; the UI can't turn a disabled
                // mic on later (Settings::mic_volume).
                "quality": 0, "sampleRate": 48000, "type": "aac",
                "volume": mic_volume,
            },
            "firmwarePath": "/lib/firmware/",
            "video": {
                "enableHrd": false, "hdrMode": 0, "lowDelay": false,
                "videoMode": "default",
                "videoCodec": self.codec("video1").name(),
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

/// A video stream we're pushing to Protect. Dropping it stops the stream.
pub struct Running {
    handle: JoinHandle<()>,
    dests: Vec<String>,
    name: Option<String>,
    /// The media server has the stream ([`sink::Target::connected`]).
    connected: Arc<AtomicBool>,
}

impl Running {
    /// Start pushing `cam`'s stream `key` to the first TCP destination in
    /// `dests`, and keep doing so (Protect asks for retryInterval=1). None if
    /// none of them is one.
    pub fn start<C: Camera>(
        video: Video,
        cam: Arc<C>,
        key: &str,
        dests: Vec<String>,
        name: Option<String>,
    ) -> Option<Running> {
        let (host, port) = dests.iter().find_map(|d| parse_dest(d))?;
        if let Some(c) = cam.codec(key) {
            video.set_codec(key, c);
        }
        let connected = Arc::<AtomicBool>::default();
        let task = push(
            video,
            cam,
            key.to_string(),
            (host, port),
            name.clone().unwrap_or_default(),
            connected.clone(),
        );
        Some(Running {
            handle: tokio::spawn(task),
            dests,
            name,
            connected,
        })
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
}

/// Push stream `key` to `dest` as `name`, for good.
async fn push<C: Camera>(
    video: Video,
    cam: Arc<C>,
    key: String,
    (host, port): (String, u16),
    name: String,
    connected: Arc<AtomicBool>,
) {
    loop {
        // One read of the settings per attempt, so the metadata matches what
        // is encoded.
        let e = video.enc(&key);
        let target = sink::Target {
            host: host.clone(),
            port,
            key: key.clone(),
            info: stream_info(&video.profile(&key), &name, &e),
            idr_secs: e.idr_secs,
            on_codec: Some({
                let (video, key) = (video.clone(), key.clone());
                Arc::new(move |codec| video.set_codec(&key, codec))
            }),
            connected: connected.clone(),
        };
        if let Err(e) = cam.stream(&target).await {
            tracing::warn!(key, "stream ended: {e:#}");
        }
        tokio::time::sleep(Duration::from_secs(1)).await;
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

#[cfg(test)]
mod tests {
    use super::super::settings::changes;
    use super::*;

    /// The test pattern pushed to a media server: the bootstrap, then video
    /// from ffmpeg. Needs ffmpeg.
    #[tokio::test]
    async fn test_pattern_reaches_the_media_server() {
        use tokio::io::AsyncReadExt;
        let l = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let dest = format!("tcp://127.0.0.1:{}", l.local_addr().unwrap().port());
        let video = Video::default();
        // As a session does.
        let cam = Arc::new(crate::generic::Generic::new("AABBCCDDEE0F"));
        let set_fps = async |fps: u32| {
            let entry = json!({ "fps": fps });
            video.set_encoding("video3", &entry);
            let msg = json!({"video": {"video3": entry}});
            for c in changes("ChangeVideoSettings", &msg, 100, &[]) {
                cam.apply(c).await.unwrap();
            }
        };
        set_fps(10).await;
        let dests = vec![dest];
        let r = Running::start(
            video.clone(),
            cam.clone(),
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
        set_fps(12).await;
        let (mut c, _) = tokio::time::timeout(Duration::from_secs(10), l.accept())
            .await
            .unwrap()
            .unwrap();
        let mut again = vec![0u8; 400];
        c.read_exact(&mut again).await.unwrap();
        drop(r);
        let twelve = 12f64.to_be_bytes();
        assert!(
            again.windows(8).any(|w| w == twelve),
            "no fps 12 in the new metadata"
        );
        assert_eq!(&got[..3], b"FLV");
        // Video, its AAC, and the same sound as Opus (not only silence).
        let tags = xflv::tags(&got[13..]);
        let has = |kind, body: &[u8]| tags.iter().any(|(k, b)| *k == kind && b.starts_with(body));
        assert!(has(9, &[0x17, 0]) && has(9, &[0x17, 1]), "no video");
        assert!(has(8, &[0xAF, 0]) && has(8, &[0xAF, 1]), "no AAC");
        let sound = |b: &[u8]| b[0] != 0xcf && b != xflv::OPUS_SILENCE;
        assert!(tags.iter().any(|(k, b)| *k == 10 && sound(b)), "no Opus");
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
        let video = Video::new(&caps);
        // Turned down, it can be turned up again.
        video.set_encoding("video1", &json!({"bitRateVbrMax": 2_800_000}));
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
        video.set_encoding("videoT", &v);
        let e = video.enc("videoT");
        assert_eq!(
            (e.fps, e.bitrate, e.idr_secs),
            (10, profile("videoT").bitrate, 2)
        );
    }
}
