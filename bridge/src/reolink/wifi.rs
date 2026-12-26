//! The camera's Wi-Fi configuration over the message bus.
//!
//! `router` keeps one 804-byte `cfg_wifi_t` in its config store and pushes it
//! to every module registered for `MSG_CFG_WIFI_NOTIFY` (2148), at
//! registration and after each change. There is no GET for the current value:
//! `MSG_CFG_WIFI_DEF_GET` (2153) returns the factory default.
//! `MSG_CFG_WIFI_SET` (2144) takes the whole struct back; the router
//! validates, saves and notifies.
//!
//! Only the station SSID and key are written here; every other byte is kept
//! as the camera has it. Both keys in the struct (the station's and the
//! access point's) are plain text. The full layout, and what `device` does
//! with a change, are in `firmware/re/FIRMWARE.md`, "Wi-Fi".

use anyhow::{ensure, Context, Result};
use std::fmt;

use super::bus::Bus;
use super::{config, store};

pub const MSG_CFG_WIFI_SET: u32 = 2144;
pub const MSG_CFG_WIFI_NOTIFY: u32 = 2148;
const MSG_CFG_WIFI_DEF_GET: u32 = 2153;
/// `device` network module's test request: SSID[128], key[128], ... (not
/// used by the bridge, but redacted in the frame log like the config store).
const MSG_NETWORK_WIFITEST: u32 = 10011;
/// `device`'s `on_wifi_cmdset`: SSID[128], key[128], country[32].
const MSG_NETWORK_WIFI_CMDSET: u32 = 10017;

pub const CONFIG_LEN: usize = 804;
pub const SSID_OFF: usize = 8;
pub const PASSWORD_OFF: usize = 0x88;
/// The camera's own access point key (`ap.key`), also plain text.
const AP_KEY_OFF: usize = 0x220;
const FIELD_LEN: usize = 128;

/// The SSID and key to put on the camera. `Debug` hides the key so it cannot
/// end up in a log line or error by accident.
#[derive(Clone)]
pub struct Credentials {
    pub ssid: String,
    password: String,
}

impl Credentials {
    pub fn new(ssid: String, password: String) -> Self {
        Credentials { ssid, password }
    }

    /// The limits the router's config validation applies (SSID 1..31 bytes,
    /// key empty or 8..63 bytes), plus no NUL bytes (the fields are C
    /// strings). Errors never include the key.
    pub fn validate(&self) -> Result<()> {
        let ssid = self.ssid.as_bytes();
        ensure!(!ssid.is_empty(), "wifi_ssid is empty");
        ensure!(ssid.len() < 32, "wifi_ssid is longer than 31 bytes");
        ensure!(!ssid.contains(&0), "wifi_ssid contains a NUL byte");
        let key = self.password.as_bytes();
        ensure!(
            key.is_empty() || (8..64).contains(&key.len()),
            "wifi_password must be empty (open network) or 8..63 bytes"
        );
        ensure!(!key.contains(&0), "wifi_password contains a NUL byte");
        Ok(())
    }
}

impl fmt::Debug for Credentials {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Credentials")
            .field("ssid", &self.ssid)
            .field("password", &"***")
            .finish()
    }
}

fn field(data: &[u8], off: usize) -> Result<&[u8]> {
    data.get(off..off + FIELD_LEN)
        .context("Wi-Fi config shorter than its fields")
}

fn field_str(data: &[u8], off: usize) -> Result<&[u8]> {
    let b = field(data, off)?;
    let end = b.iter().position(|&c| c == 0).unwrap_or(b.len());
    Ok(&b[..end])
}

fn put_field(data: &mut [u8], off: usize, s: &str) -> Result<()> {
    let dst = data
        .get_mut(off..off + FIELD_LEN)
        .context("Wi-Fi config shorter than its fields")?;
    ensure!(s.len() < FIELD_LEN, "field too long");
    dst.fill(0);
    dst[..s.len()].copy_from_slice(s.as_bytes());
    Ok(())
}

pub fn decode(data: &[u8]) -> Result<(String, String)> {
    let ssid = field_str(data, SSID_OFF)?;
    let key = field_str(data, PASSWORD_OFF)?;
    Ok((
        String::from_utf8_lossy(ssid).into_owned(),
        String::from_utf8_lossy(key).into_owned(),
    ))
}

pub fn matches(data: &[u8], creds: &Credentials) -> Result<bool> {
    Ok(field_str(data, SSID_OFF)? == creds.ssid.as_bytes()
        && field_str(data, PASSWORD_OFF)? == creds.password.as_bytes())
}

/// Write `creds`' SSID and key into a config struct, leaving everything else
/// (freqPolicy, country, AP config, station IP settings) as read.
pub fn encode(data: &mut [u8], creds: &Credentials) -> Result<()> {
    creds.validate()?;
    put_field(data, SSID_OFF, &creds.ssid)?;
    put_field(data, PASSWORD_OFF, &creds.password)
}

/// Overwrite the key fields with `*` for the frame logger, the whole field so
/// the key's length doesn't show either. The bus carries the plain keys in
/// `MSG_CFG_WIFI_SET` (request and ack), `MSG_CFG_WIFI_NOTIFY`, and possibly
/// `MSG_CFG_WIFI_DEF_GET`; test/cmdset frames have the key at +0x80.
pub fn redact_log(msg: u32, data: &mut [u8]) {
    let redact = |data: &mut [u8], off: usize| {
        if let Some(field) = data.get_mut(off..off + FIELD_LEN) {
            field.fill(b'*');
        }
    };
    match msg {
        MSG_CFG_WIFI_SET | MSG_CFG_WIFI_NOTIFY | MSG_CFG_WIFI_DEF_GET => {
            redact(data, PASSWORD_OFF);
            redact(data, AP_KEY_OFF);
        }
        MSG_NETWORK_WIFITEST | MSG_NETWORK_WIFI_CMDSET => redact(data, 0x80),
        _ => {}
    }
}

/// Read the camera's current Wi-Fi config and set `creds` only if the SSID or
/// key differs. Returns whether a SET was sent.
pub async fn configure(bus: &Bus, creds: &Credentials) -> Result<bool> {
    creds.validate()?;
    let mut data = store::read(bus, &store::WIFI).await?;
    if matches(&data, creds)? {
        return Ok(false);
    }
    encode(&mut data, creds)?;
    store::write(bus, &store::WIFI, data).await?;
    Ok(true)
}

/// Apply the config-file Wi-Fi credentials. Invalid ones are logged (without
/// the key) and leave the camera alone.
pub async fn apply_on_start(bus: Bus, creds: Credentials) {
    if let Err(e) = creds.validate() {
        tracing::error!("camera Wi-Fi config: {e}");
        return;
    }
    let what = "configure the camera's Wi-Fi";
    if config::retry(&bus, what, || configure(&bus, &creds)).await {
        tracing::info!(ssid = %creds.ssid, "set the camera's Wi-Fi");
    } else {
        tracing::debug!(ssid = %creds.ssid, "camera Wi-Fi already matches");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base() -> Vec<u8> {
        let mut b = vec![0u8; CONFIG_LEN];
        b[0..4].copy_from_slice(&3u32.to_le_bytes()); // wifimode
        b[4..8].copy_from_slice(&4u32.to_le_bytes()); // freq_policy
        b[0x108..0x10a].copy_from_slice(b"US"); // country
        b[0x2a0..0x2a4].copy_from_slice(&7u32.to_le_bytes()); // AP auth_mode
        b[0x2c4..0x2c9].copy_from_slice(b"mac!!");
        b
    }

    #[test]
    fn encodes_and_decodes_station_fields_only() {
        let mut b = base();
        let before = b.clone();
        let c = Credentials::new("TestSSID".into(), "TestPassword123".into());
        encode(&mut b, &c).unwrap();
        assert_eq!(&b[8..16], b"TestSSID");
        assert_eq!(&b[0x88..0x88 + 15], b"TestPassword123");
        assert!(b[16..0x88].iter().all(|&x| x == 0));
        assert!(b[0x88 + 15..0x108].iter().all(|&x| x == 0));
        assert_eq!(
            decode(&b).unwrap(),
            ("TestSSID".into(), "TestPassword123".into())
        );
        assert!(matches(&b, &c).unwrap());
        assert_eq!(&b[0..8], &before[0..8]);
        assert_eq!(&b[0x108..], &before[0x108..]);
        let other = Credentials::new("OtherSSID".into(), "TestPassword123".into());
        assert!(!matches(&b, &other).unwrap());
        let other = Credentials::new("TestSSID".into(), "OtherPassword".into());
        assert!(!matches(&b, &other).unwrap());
    }

    #[test]
    fn open_network_and_validation() {
        let mut b = base();
        let open = Credentials::new("Open".into(), String::new());
        encode(&mut b, &open).unwrap();
        assert_eq!(decode(&b).unwrap(), ("Open".into(), String::new()));
        assert!(matches(&b, &open).unwrap());
        assert_eq!(b[0x88], 0);

        let long = "p".repeat(63);
        let too_long = "p".repeat(64);
        let cases: [(&str, &str, bool); 8] = [
            ("", "password1", false),
            (&"s".repeat(31), "password1", true),
            (&"s".repeat(32), "password1", false),
            ("ssid", "short", false),
            ("ssid", "1234567", false),
            ("ssid", "12345678", true),
            ("ssid", &long, true),
            ("ssid", &too_long, false),
        ];
        for (ssid, pw, ok) in cases {
            let c = Credentials::new(ssid.to_string(), pw.to_string());
            assert_eq!(
                c.validate().is_ok(),
                ok,
                "ssid {ssid:?}, key len {}",
                pw.len()
            );
            if !ok {
                let e = format!("{} {c:?}", c.validate().unwrap_err());
                assert!(!e.contains(pw), "error leaked key: {e}");
            }
        }
        assert!(Credentials::new("ssid".into(), "pass\0word".into())
            .validate()
            .is_err());
        assert!(Credentials::new("ss\0id".into(), "password1".into())
            .validate()
            .is_err());
        let c = Credentials::new("ssid".into(), "secretpass".into());
        assert!(!format!("{c:?}").contains("secretpass"));
    }

    #[test]
    fn redacts_the_key_in_frames() {
        let mut b = base();
        let c = Credentials::new("TestSSID".into(), "TestPassword123".into());
        encode(&mut b, &c).unwrap();
        let orig = b.clone();
        for msg in [MSG_CFG_WIFI_SET, MSG_CFG_WIFI_NOTIFY, MSG_CFG_WIFI_DEF_GET] {
            let mut f = orig.clone();
            redact_log(msg, &mut f);
            assert_eq!(&f[8..16], b"TestSSID", "SSID stays readable");
            assert!(
                f[0x88..0x108].iter().all(|&x| x == b'*'),
                "key redacted, length hidden"
            );
            assert!(f[0x220..0x2a0].iter().all(|&x| x == b'*'), "AP key");
            assert_eq!(&f[..0x88], &orig[..0x88]);
            assert_eq!(&f[0x108..0x220], &orig[0x108..0x220]);
            assert_eq!(&f[0x2a0..], &orig[0x2a0..]);
        }
        // The test/cmdset frames put the key at +0x80.
        for msg in [MSG_NETWORK_WIFITEST, MSG_NETWORK_WIFI_CMDSET] {
            let mut f = vec![0u8; 0x130];
            f[0x80..0x80 + 15].copy_from_slice(b"TestPassword123");
            redact_log(msg, &mut f);
            assert!(f[0x80..0x100].iter().all(|&x| x == b'*'));
            assert_eq!(f[0x100], 0);
        }
        let mut f = orig.clone();
        redact_log(8011, &mut f);
        assert_eq!(f, orig);
        let mut short = vec![1, 2, 3];
        redact_log(MSG_CFG_WIFI_SET, &mut short);
        assert_eq!(short, vec![1, 2, 3]);
    }
}
