//! A camera with no API of its own: a test pattern for video, no speaker, and
//! no events but the ones fired by hand (`--control-port`). What the
//! bridge runs as for testing, without --reolink-bus.

use crate::camera::{Camera, Capabilities, Event, TalkSink, VideoSource};
use crate::media::testpattern;
use anyhow::Result;
use std::path::PathBuf;
use tokio::sync::mpsc::UnboundedSender;

pub struct Generic {
    /// Where the video1 test pattern writes its newest frame.
    snapshot: PathBuf,
}

impl Generic {
    pub fn new(mac: &str) -> Self {
        Generic {
            snapshot: testpattern::snapshot_path(mac),
        }
    }
}

impl Camera for Generic {
    fn capabilities(&self) -> Capabilities {
        Capabilities {
            objects: vec!["person", "vehicle", "animal", "package"],
            ..Capabilities::default()
        }
    }

    fn start(&self, _events: UnboundedSender<Event>) {}

    fn video(&self, _key: &str) -> VideoSource {
        VideoSource::TestPattern
    }

    /// The last frame the video1 stream wrote, however old: it's a test
    /// pattern. None only before video1 has ever streamed for this MAC.
    async fn snapshot(&self) -> Option<Vec<u8>> {
        tokio::fs::read(&self.snapshot).await.ok()
    }

    async fn reboot(&self) -> Result<()> {
        anyhow::bail!("no camera to reboot")
    }

    fn talk(&self) -> Option<Box<dyn TalkSink>> {
        None
    }
}
