//! Where Protect's settings are read from and written to on a Reolink: the
//! camera's config store over the message bus (`store.rs`).

use std::future::Future;
use std::sync::LazyLock;
use std::time::Duration;

use anyhow::{bail, Context, Result};
use serde_json::{json, Value};

use tokio::sync::mpsc;

use super::bus::Bus;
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

/// The size and the allowed `bitRate` and `frameRate` per stream, from the
/// `range` block of the stock `cgiserver`'s `GetEnc` (action 1) answer under
/// qemu. The bus store has no range.
pub static ENC_RANGE: LazyLock<Value> = LazyLock::new(|| {
    json!({
        "mainStream": {
            "width": 2560, "height": 1920,
            "bitRate": [1024, 1536, 2048, 3072, 4096, 5120, 6144],
            "frameRate": [20, 18, 16, 15, 12, 10, 8, 6, 4, 2]
        },
        "subStream": {
            "width": 640, "height": 480,
            "bitRate": [64, 128, 160, 192, 256, 384, 512],
            "frameRate": [15, 10, 7, 4]
        }
    })
});

/// [`ENC_RANGE`]'s `stream`, as Protect is told of it.
pub fn encoder(stream: &str) -> Option<Encoder> {
    let r = &ENC_RANGE[stream];
    let n = |v: &Value| v.as_u64().and_then(|v| u32::try_from(v).ok());
    Some(Encoder {
        width: n(&r["width"])?,
        height: n(&r["height"])?,
        max_bitrate: r["bitRate"].as_array()?.iter().filter_map(n).max()? * 1000,
    })
}

/// The config object `key` (`store::get`), once the bus is up. `param` picks
/// one where there are several (`ai_type`).
pub async fn get(bus: &Bus, key: &str, param: &Value) -> Result<Value> {
    wait_connected(bus).await?;
    let mut v = store::get(bus, key, param).await?;
    Ok(v[key].take())
}

/// Write the fields in `obj` to the config object `key`, once the bus is up.
pub async fn set(bus: &Bus, key: &str, obj: &Value) -> Result<()> {
    wait_connected(bus).await?;
    store::set(bus, key, obj).await
}

/// Turn the camera's automatic firmware updates off: a Reolink update would
/// replace the image the bridge runs from. Returns whether it was on.
async fn disable_auto_upgrade(bus: &Bus) -> Result<bool> {
    let v = get(bus, "AutoUpgrade", &json!({})).await?;
    if v["enable"].as_i64() == Some(0) {
        return Ok(false);
    }
    set(bus, "AutoUpgrade", &json!({ "enable": 0 })).await?;
    Ok(true)
}

pub async fn detect_type(bus: &Bus) -> Result<u32> {
    let v = get(bus, "AiCfg", &json!({})).await?;
    let bits = v["detect_type"]
        .as_u64()
        .context("reolink: AiCfg without detect_type")?;
    u32::try_from(bits).context("reolink: detect_type out of range")
}

/// The other fields stay as read.
pub async fn set_detect_type(bus: &Bus, bits: u32) -> Result<()> {
    set(bus, "AiCfg", &json!({ "detect_type": bits })).await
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
