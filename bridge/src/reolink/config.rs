//! Waiting for the message bus and trying again, and what the camera's config
//! store doesn't say or must be kept at.

use std::future::Future;
use std::time::Duration;

use anyhow::{bail, Result};
use tokio::sync::mpsc;

use super::bus::Bus;
use super::fields::update::AUTO_UPGRADE;
use super::store;
use crate::camera::Encoder;

/// How long a bus config call waits for the bus to register.
pub const BUS_WAIT: Duration = Duration::from_secs(5);

pub async fn wait_connected(bus: &Bus) -> Result<()> {
    wait_connected_for(bus, BUS_WAIT).await
}

/// `f`'s result, once the bus is up and `f` succeeds: tried again after 5 s,
/// doubling up to 5 minutes. `what` is for the log.
pub async fn retry<T, F: Future<Output = Result<T>>>(
    bus: &Bus,
    what: &str,
    f: impl Fn() -> F,
) -> T {
    let mut wait = Duration::from_secs(5);
    loop {
        let r = match wait_connected(bus).await {
            Ok(()) => f().await,
            Err(e) => Err(e),
        };
        match r {
            Ok(v) => return v,
            Err(e) => tracing::warn!("could not {what}, trying again: {e:#}"),
        }
        tokio::time::sleep(wait).await;
        wait = (wait * 2).min(Duration::from_secs(300));
    }
}

pub async fn wait_connected_for(bus: &Bus, limit: Duration) -> Result<()> {
    // Subscribed before the check: the bus sets `connected` before it bumps
    // the generation, so a registration in between still wakes us.
    let mut conn = bus.connection_watch();
    let up = tokio::time::timeout(limit, async {
        while !bus.connected() {
            if conn.changed().await.is_err() {
                return false;
            }
        }
        true
    })
    .await;
    if up != Ok(true) {
        bail!("reolink bus not connected (waited {}s)", limit.as_secs());
    }
    Ok(())
}

/// A bus connection of our own, for a command line run without a bridge.
pub async fn connect(path: &str, limit: Duration) -> Result<Bus> {
    let (tx, _rx) = mpsc::unbounded_channel();
    let bus = Bus::default();
    tokio::spawn(bus.clone().run(path.to_string(), tx));
    wait_connected_for(&bus, limit).await?;
    Ok(bus)
}

/// A stream's size and the frame and bit rates (kbps) it can have, from the
/// `range` block of the stock `cgiserver`'s `GetEnc` (action 1) answer under
/// qemu. The bus store has no range.
pub struct EncRange {
    width: u32,
    height: u32,
    pub bit_rates: &'static [u32],
    pub frame_rates: &'static [u32],
}

impl EncRange {
    pub const MAIN: Self = EncRange {
        width: 2560,
        height: 1920,
        bit_rates: &[1024, 1536, 2048, 3072, 4096, 5120, 6144],
        frame_rates: &[20, 18, 16, 15, 12, 10, 8, 6, 4, 2],
    };
    pub const SUB: Self = EncRange {
        width: 640,
        height: 480,
        bit_rates: &[64, 128, 160, 192, 256, 384, 512],
        frame_rates: &[15, 10, 7, 4],
    };

    /// As Protect is told of it.
    pub fn encoder(&self) -> Encoder {
        Encoder {
            width: self.width,
            height: self.height,
            max_bitrate: self.bit_rates.iter().max().unwrap_or(&0) * 1000,
        }
    }
}

/// Turn the camera's automatic firmware updates off: a Reolink update would
/// replace the image the bridge runs from. Returns whether it was on.
async fn disable_auto_upgrade(bus: &Bus) -> Result<bool> {
    store::edit(bus, &store::UPDATE, |b| AUTO_UPGRADE.put(b, &false)).await
}

/// Keep the camera's automatic firmware updates off.
pub async fn hold_firmware(bus: Bus) {
    let what = "turn automatic firmware updates off";
    if retry(&bus, what, || disable_auto_upgrade(&bus)).await {
        tracing::info!("turned the camera's automatic firmware updates off");
    } else {
        tracing::debug!("the camera's automatic firmware updates are off");
    }
}
