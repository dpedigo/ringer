//! A camera with no API of its own: a test pattern for video, no speaker, and
//! no events but the ones fired by hand (`--control-port`). It applies
//! Protect's encoder settings and overlay, by starting ffmpeg again. What the
//! bridge runs as for testing, without --reolink-bus.

use crate::camera::settings::{Change, Encoding, Overlay};
use crate::camera::{Camera, Capabilities, Event, ObjectType, TalkSink};
use crate::media::{sink::Target, testpattern};
use anyhow::Result;
use tokio::sync::{mpsc::UnboundedSender, watch};

pub struct Generic {
    /// Names the test pattern's scratch files.
    mac: String,
    set: watch::Sender<Set>,
}

/// What Protect has set.
#[derive(Default)]
struct Set {
    encoding: Encoding,
    overlay: Overlay,
}

/// `new`, where it names something.
fn update<T>(old: &mut Option<T>, new: Option<T>) {
    if new.is_some() {
        *old = new;
    }
}

impl Set {
    fn apply(&mut self, change: Change) {
        match change {
            Change::Encoding(e) => {
                let old = &mut self.encoding;
                for (old, new) in [
                    (&mut old.high, e.high),
                    (&mut old.medium, e.medium),
                    (&mut old.low, e.low),
                ] {
                    update(&mut old.fps, new.fps);
                    update(&mut old.max_bitrate, new.max_bitrate);
                    update(&mut old.idr_secs, new.idr_secs);
                }
            }
            Change::Overlay(o) => {
                update(&mut self.overlay.date, o.date);
                update(&mut self.overlay.date_format, o.date_format);
                update(&mut self.overlay.name, o.name);
            }
            _ => {}
        }
    }

    /// Whether `to` has the encoder settings set for its stream.
    fn encodes(&self, to: &Target) -> bool {
        let e = match to.key.as_str() {
            "video1" => &self.encoding.high,
            "video2" => &self.encoding.medium,
            _ => &self.encoding.low,
        };
        e.fps.is_none_or(|v| v == to.info.fps)
            && e.max_bitrate.is_none_or(|v| v == to.info.video_bps)
            && e.idr_secs.is_none_or(|v| v == to.idr_secs)
    }
}

impl Generic {
    pub fn new(mac: &str) -> Self {
        Generic {
            mac: mac.to_string(),
            set: watch::Sender::default(),
        }
    }
}

impl Camera for Generic {
    fn capabilities(&self) -> Capabilities {
        Capabilities {
            objects: ObjectType::ALL.to_vec(),
            ..Capabilities::default()
        }
    }

    fn start(&self, _events: UnboundedSender<Event>) {}

    async fn stream(&self, to: &Target) -> Result<()> {
        let mut set = self.set.subscribe();
        let text = |s: &Set| testpattern::overlay_text(&s.overlay);
        let overlay = text(&set.borrow_and_update());
        // Only what is set from now on counts: `to` may already have settings
        // that are still on their way here.
        let changed = async {
            while set.changed().await.is_ok() {
                let s = set.borrow_and_update();
                if text(&s) != overlay || !s.encodes(to) {
                    return;
                }
            }
        };
        tokio::select! {
            r = testpattern::stream_once(to, &self.mac, overlay.as_deref()) => r,
            () = changed => {
                tracing::info!(key = to.key, "restarting video stream with new settings");
                Ok(())
            }
        }
    }

    async fn apply(&self, change: Change) -> Result<()> {
        self.set.send_modify(|s| s.apply(change));
        Ok(())
    }

    /// The last frame the video1 stream wrote, however old: it's a test
    /// pattern. None only before video1 has ever streamed for this MAC.
    async fn snapshot(&self) -> Option<Vec<u8>> {
        tokio::fs::read(testpattern::snapshot_path(&self.mac))
            .await
            .ok()
    }

    async fn reboot(&self) -> Result<()> {
        anyhow::bail!("no camera to reboot")
    }

    fn talk(&self) -> Option<Box<dyn TalkSink>> {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::settings::StreamEncoding;
    use crate::media::xflv::StreamInfo;
    use std::time::Duration;

    /// Settings that differ from the stream's when it starts don't end it; a
    /// change to others does. Needs ffmpeg.
    #[tokio::test]
    async fn only_a_change_restarts_the_stream() {
        let media = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let to = Target {
            host: "127.0.0.1".into(),
            port: media.local_addr().unwrap().port(),
            key: "video3".into(),
            info: StreamInfo {
                name: "test".into(),
                stream_id: 2,
                width: 640,
                height: 360,
                fps: 12,
                video_bps: 300_000,
                audio_bps: 64_000,
            },
            idr_secs: 1,
            on_codec: None,
            connected: Default::default(),
        };
        let cam = Generic::new("AABBCCDDEE1F");
        let set_fps = async |fps| {
            let low = StreamEncoding {
                fps: Some(fps),
                ..StreamEncoding::default()
            };
            let e = Encoding {
                low,
                ..Encoding::default()
            };
            cam.apply(Change::Encoding(e)).await.unwrap();
        };
        set_fps(10).await;
        let mut stream = std::pin::pin!(cam.stream(&to));
        let mut ends = async |ms| {
            let wait = Duration::from_millis(ms);
            tokio::time::timeout(wait, stream.as_mut()).await.is_ok()
        };
        assert!(!ends(500).await, "set before it started");
        set_fps(12).await;
        assert!(!ends(500).await, "what it has");
        set_fps(15).await;
        assert!(ends(5000).await, "new settings");
    }
}
