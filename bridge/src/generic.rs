//! A camera with no API of its own: a test pattern for video, no speaker, and
//! no events but the ones fired by hand (`--control-port`). What the
//! bridge runs as for testing, without --reolink-bus.

use crate::camera::{Camera, Capabilities, Event, ObjectType, TalkSink};
use crate::media::{sink::Target, testpattern};
use anyhow::Result;
use tokio::sync::mpsc::UnboundedSender;

pub struct Generic {
    /// Names the test pattern's scratch files.
    mac: String,
}

impl Generic {
    pub fn new(mac: &str) -> Self {
        Generic {
            mac: mac.to_string(),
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
        testpattern::stream_once(to, &self.mac).await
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
