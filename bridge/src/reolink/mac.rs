//! The camera's MAC, read from sysfs once `device` has set it up.
//!
//! On the bench DB_566128M5MP_W init starts the bridge before `device` has
//! brought up the network: wlan0 doesn't exist until `device` runs `wifi.sh`,
//! which loads the Wi-Fi driver for the USB chip it finds (`0bda:c812`, the
//! 8812, or `0cf3:1022`), and eth0 still has its driver's placeholder
//! address (`00:55:7b:…`) until `device` sets the configured one with
//! `ifconfig eth0 hw ether` (sysfs `addr_assign_type` 3, "set"). wlan0's
//! address comes from the chip (`addr_assign_type` 0). `device` runs
//! `wifi.sh LOAD` at the start of its network setup whatever the Wi-Fi
//! settings (only if the script exists; function 0x35c8c), so wlan0 appears
//! on an unconfigured camera too. Reading either too
//! early gives a MAC Protect doesn't know, so the bridge waits: wlan0 on a
//! camera with a Wi-Fi chip, else eth0 once `device` has set it. The emulator
//! has no Wi-Fi chip and `device` sets its eth0 the same way.
//!
//! The caller pins the result in the state file: this runs only on a
//! camera's first start.

use anyhow::{bail, Result};
use std::path::Path;
use std::time::{Duration, Instant};

/// USB `vendor:product` of the Wi-Fi chips `wifi.sh` loads a driver for.
const WIFI_CHIPS: [&str; 2] = ["0bda:c812", "0cf3:1022"];
/// `addr_assign_type` for an address set from userspace.
const NET_ADDR_SET: &str = "3";
const POLL: Duration = Duration::from_millis(500);

/// An interface's address, upper-case without colons; None if missing or
/// all zeros.
pub fn interface_mac(sys: &Path, iface: &str) -> Option<String> {
    let s = std::fs::read_to_string(sys.join("class/net").join(iface).join("address")).ok()?;
    let mac: String = s
        .trim()
        .chars()
        .filter(|&c| c != ':')
        .collect::<String>()
        .to_ascii_uppercase();
    (!mac.is_empty() && mac.bytes().any(|b| b != b'0')).then_some(mac)
}

fn assign_type(sys: &Path, iface: &str) -> Option<String> {
    let p = sys.join("class/net").join(iface).join("addr_assign_type");
    Some(std::fs::read_to_string(p).ok()?.trim().to_string())
}

fn wifi_chip(sys: &Path) -> bool {
    let Ok(rd) = std::fs::read_dir(sys.join("bus/usb/devices")) else {
        return false;
    };
    rd.filter_map(Result::ok).any(|e| {
        let id = |f: &str| std::fs::read_to_string(e.path().join(f)).unwrap_or_default();
        let usb = format!("{}:{}", id("idVendor").trim(), id("idProduct").trim());
        WIFI_CHIPS.contains(&usb.as_str())
    })
}

/// One look: wlan0 if it has an address; eth0 if `device` has set it and
/// there's no Wi-Fi chip to wait for.
fn try_read(sys: &Path) -> Option<(&'static str, String)> {
    if let Some(m) = interface_mac(sys, "wlan0") {
        return Some(("wlan0", m));
    }
    if assign_type(sys, "eth0").as_deref() == Some(NET_ADDR_SET) && !wifi_chip(sys) {
        return interface_mac(sys, "eth0").map(|m| ("eth0", m));
    }
    None
}

/// Blocks: it runs before the bridge starts anything else.
pub fn wait_camera_mac(sys: &Path, timeout: Duration) -> Result<String> {
    let start = Instant::now();
    let mut logged = false;
    loop {
        if let Some((iface, mac)) = try_read(sys) {
            tracing::info!(
                iface,
                mac,
                waited_ms = start.elapsed().as_millis() as u64,
                "camera MAC"
            );
            return Ok(mac);
        }
        if !logged {
            logged = true;
            tracing::info!(
                wifi_chip = wifi_chip(sys),
                eth0 = interface_mac(sys, "eth0").as_deref().unwrap_or("-"),
                eth0_assign_type = assign_type(sys, "eth0").as_deref().unwrap_or("-"),
                "waiting for device to set up the network before reading the MAC"
            );
        }
        if start.elapsed() >= timeout {
            bail!(
                "no camera MAC after {} s: wlan0 {}, eth0 {} (addr_assign_type {}), Wi-Fi chip {}",
                timeout.as_secs(),
                interface_mac(sys, "wlan0").as_deref().unwrap_or("missing"),
                interface_mac(sys, "eth0").as_deref().unwrap_or("missing"),
                assign_type(sys, "eth0").as_deref().unwrap_or("-"),
                if wifi_chip(sys) { "present" } else { "absent" },
            );
        }
        std::thread::sleep(POLL);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn sys(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("ringer-mac-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(d.join("bus/usb/devices")).unwrap();
        d
    }
    fn iface(sys: &Path, name: &str, addr: &str, assign: &str) {
        let d = sys.join("class/net").join(name);
        std::fs::create_dir_all(&d).unwrap();
        std::fs::write(d.join("address"), format!("{addr}\n")).unwrap();
        std::fs::write(d.join("addr_assign_type"), format!("{assign}\n")).unwrap();
    }
    fn usb(sys: &Path, id: &str) {
        let (v, p) = id.split_once(':').unwrap();
        let d = sys.join("bus/usb/devices/1-1");
        std::fs::create_dir_all(&d).unwrap();
        std::fs::write(d.join("idVendor"), v).unwrap();
        std::fs::write(d.join("idProduct"), p).unwrap();
    }

    #[test]
    fn placeholder_eth0_is_never_read() {
        let s = sys("placeholder");
        iface(&s, "eth0", "00:55:7b:b5:7d:f7", "0");
        assert_eq!(try_read(&s), None);
        let e = wait_camera_mac(&s, Duration::ZERO).unwrap_err().to_string();
        assert!(e.contains("addr_assign_type 0"), "{e}");
    }

    #[test]
    fn wifi_camera_waits_for_wlan0_even_once_eth0_is_set() {
        let s = sys("wifi");
        usb(&s, "0bda:c812");
        iface(&s, "eth0", "02:00:00:00:00:11", "3");
        assert_eq!(try_read(&s), None);
        iface(&s, "wlan0", "02:00:00:00:00:a1", "0");
        assert_eq!(try_read(&s), Some(("wlan0", "0200000000A1".into())));
    }

    #[test]
    fn wired_camera_uses_eth0_once_device_set_it() {
        let s = sys("wired");
        usb(&s, "1d6b:0002");
        iface(&s, "eth0", "02:00:00:00:00:1e", "3");
        assert_eq!(try_read(&s), Some(("eth0", "02000000001E".into())));
    }

    #[test]
    fn zero_address_is_no_address() {
        let s = sys("zero");
        iface(&s, "wlan0", "00:00:00:00:00:00", "0");
        assert_eq!(interface_mac(&s, "wlan0"), None);
    }
}
