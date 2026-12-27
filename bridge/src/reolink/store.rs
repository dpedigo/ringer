//! The camera's configuration over the message bus.
//!
//! `router`'s config store (`CONF`) owns the settings as binary structs, one
//! per family: `MSG_CFG_<X>_GET` returns it, `MSG_CFG_<X>_SET` takes the whole
//! struct back, and the store pushes `MSG_CFG_<X>_NOTIFY` to every module
//! registered for it (at registration and after each change). Requests go to
//! module 1 (`AUTO`), which routes by message id, as `cgiserver` does.
//!
//! `fields.rs` has what is in them.

use anyhow::{ensure, Context, Result};
use std::time::Duration;

use super::bus::Bus;
use super::le;

/// Module 1: the router delivers a request to whichever module owns the
/// message.
pub const AUTO: u32 = 1;
/// `ROTE`, the router's control module (reboot).
const ROTE: u32 = 52;
/// `MSG_POWER_RESET`: reboot. 140 bytes, `{u32 1, u32 1, zeros}` as
/// `cgiserver` sends it; the router then tells every module to exit.
const MSG_POWER_RESET: u32 = 1002;
const TIMEOUT: Duration = Duration::from_secs(8);

#[derive(Debug)]
pub struct Family {
    pub name: &'static str,
    pub notify: u32,
    pub set: u32,
    /// None: no GET message; the current value only comes as a NOTIFY.
    pub get: Option<u32>,
    pub len: usize,
}

macro_rules! fam {
    ($id:ident, $name:literal, $notify:literal, $set:literal, $get:expr, $len:literal) => {
        pub const $id: Family = Family {
            name: $name,
            notify: $notify,
            set: $set,
            get: $get,
            len: $len,
        };
    };
}

fam!(UPDATE, "UPDATE", 2012, 2011, None, 12);
fam!(REC, "REC", 2066, 2064, None, 40);
fam!(REC_TASK, "REC_TASK", 2065, 2063, None, 688);
fam!(PRIVATE_MASK, "PRIVATE_MASK", 2082, 2081, Some(2084), 108);
fam!(OSD, "OSD", 2102, 2101, Some(2104), 88);
fam!(MD, "MD", 2122, 2121, Some(2125), 15740);
// `router`'s 2126 handler writes `/mnt/para/ai.cfg` and pushes 2128 to
// modules registered for it (`device`'s AI module copies all 24 bytes into its
// channel context).
fam!(AI_CFG, "AI_CFG", 2128, 2126, None, 24);
// Written to CONF directly, which pushes them to `device`: `cgiserver`'s
// SetIsp also sends a 9002 threshold message that fails (-13) without
// `device`.
fam!(ISP_ADVANCE, "ISP_ADVANCE", 2182, 2181, Some(2187), 420);
fam!(ISP_BASE, "ISP_BASE", 2184, 2183, Some(2188), 32);
fam!(ENC, "ENC", 2223, 2221, Some(2222), 268);
fam!(AUDIO_CUSTOM, "AUDIO_CUSTOM", 2275, 2274, None, 32);
fam!(DEV_NAME, "DEV_NAME", 2325, 2324, None, 32);
// Read-only device identity families (no SET message).
fam!(DEV_INFO, "DEV_INFO", 2326, 0, Some(2327), 32);
fam!(SYS_VERSION, "SYS_VERSION", 2328, 0, Some(2329), 384);
fam!(POWER_LED, "POWER_LED", 2331, 2330, Some(2332), 8);
fam!(AI_PEOPLE, "AI_PEOPLE", 2431, 2432, Some(2433), 15536);
fam!(AI_FACE, "AI_FACE", 2436, 2437, Some(2438), 15536);
fam!(AI_VEHICLE, "AI_VEHICLE", 2441, 2442, Some(2443), 15536);
fam!(AI_DOG_CAT, "AI_DOG_CAT", 2446, 2447, Some(2448), 15536);
fam!(AI_PACKAGE, "AI_PACKAGE", 2456, 2457, Some(2458), 15536);

/// The camera's Wi-Fi config (`link.cfg`): 804 bytes, pushed as NOTIFY at
/// registration and after each SET. `MSG_CFG_WIFI_DEF_GET` returns the
/// default, not the current struct, so there is no GET here; `wifi.rs` has
/// the layout and only changes the station SSID/key.
pub const WIFI: Family = Family {
    name: "WIFI",
    notify: super::wifi::MSG_CFG_WIFI_NOTIFY,
    set: super::wifi::MSG_CFG_WIFI_SET,
    get: None,
    len: super::wifi::CONFIG_LEN,
};

pub const FAMILIES: [&Family; 21] = [
    &UPDATE,
    &REC,
    &REC_TASK,
    &PRIVATE_MASK,
    &OSD,
    &MD,
    &AI_CFG,
    &ISP_ADVANCE,
    &ISP_BASE,
    &ENC,
    &AUDIO_CUSTOM,
    &DEV_NAME,
    &DEV_INFO,
    &SYS_VERSION,
    &POWER_LED,
    &AI_PEOPLE,
    &AI_FACE,
    &AI_VEHICLE,
    &AI_DOG_CAT,
    &AI_PACKAGE,
    &WIFI,
];

/// The NOTIFY ids to register for (the bus registration's message list).
pub fn notifies() -> impl Iterator<Item = u32> {
    FAMILIES.iter().map(|f| f.notify)
}

/// A family's current struct: GET where there is one, else the last NOTIFY.
pub async fn read(bus: &Bus, f: &Family) -> Result<Vec<u8>> {
    let data = match f.get {
        Some(get) => {
            let a = bus
                .request(AUTO, get, 0u32.to_le_bytes().to_vec(), TIMEOUT)
                .await?;
            ensure!(a.ret == 0, "bus: {} GET failed ({})", f.name, a.ret);
            a.data
        }
        None => bus
            .last_notify(f.notify)
            .with_context(|| format!("bus: no {} NOTIFY seen yet", f.name))?,
    };
    ensure!(
        data.len() == f.len,
        "bus: {} is {} bytes, expected {}",
        f.name,
        data.len(),
        f.len
    );
    Ok(data)
}

/// Store a family's struct; returns what the store kept.
pub async fn write(bus: &Bus, f: &Family, data: Vec<u8>) -> Result<Vec<u8>> {
    ensure!(
        data.len() == f.len,
        "bus: {} must be {} bytes",
        f.name,
        f.len
    );
    let a = bus.request(AUTO, f.set, data, TIMEOUT).await?;
    ensure!(a.ret == 0, "bus: {} SET failed ({})", f.name, a.ret);
    if !a.data.is_empty() {
        bus.notified(f.notify, &a.data);
    }
    Ok(a.data)
}

/// Change a family's struct, writing it only if `change` changed it. Returns
/// whether it did.
pub async fn edit(
    bus: &Bus,
    f: &Family,
    change: impl FnOnce(&mut Vec<u8>) -> Result<()>,
) -> Result<bool> {
    let was = read(bus, f).await?;
    let mut data = was.clone();
    change(&mut data)?;
    let changed = data != was;
    if changed {
        write(bus, f, data).await?;
    }
    Ok(changed)
}

/// Reboot the camera (`MSG_POWER_RESET` to the router, as `cgiserver` does).
pub fn reboot(bus: &Bus) -> Result<()> {
    bus.post(ROTE, MSG_POWER_RESET, le::words(&[1, 1], 140))
}
