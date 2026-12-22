//! Who the camera says it is: the hello, and the feature flags in the hello
//! and paramAgreement. Protect re-reads the flags on every connect;
//! `EventFeatureFlagsUpdated` changes them without one.
//!
//! Protect recognises the model by sysid, platform, `firmwareBuild` and the
//! `camera-model` header, not by the model name, so changing an adopted
//! camera's model needs a new adoption (new MAC, certificate and token). The
//! name and discovery hostname can carry the camera's own `DEV_NAME`; no camera
//! serial is sent.
//!
//! Package detection isn't advertised on the bench doorbell: its `dvr.xml`
//! `ai_type="23"` lacks the package bit (64). Its model does find a package box
//! (class 6), but `device`'s package branch needs status byte `[0xfc]` to be 2
//! or 3 and it stays 0, so the firmware never reports one.

use super::adopt;
use crate::camera::Capabilities;
use crate::sysinfo;
use anyhow::{Context, Result};
use serde_json::{json, Value};

/// The camera as Protect knows it: identity, where it connects, and what it
/// presents as. One per connection (the address and firmware can change).
#[derive(Clone, Debug)]
pub struct Device {
    /// 12 hex digits, no separators.
    pub mac: String,
    pub name: String,
    pub model: String,
    /// Hex system id of the model ("0xa571").
    pub sysid: String,
    pub platform: String,
    pub fw_version: String,
    pub fw_build: String,
    pub doorbell: bool,
    /// The console, `host` or `host:port` ([`console_addr`]); None until
    /// adoption supplies it.
    pub host: Option<String>,
    /// Adoption token, until adopted.
    pub token: Option<String>,
    /// The address we report; None = the one we connect from.
    pub ip: Option<String>,
    /// UDP port for talk audio; None = the one Protect proposes.
    pub talkback_port: Option<u16>,
    /// Where the adoption endpoint listens ([`adopt::ADOPT_PORT`]).
    pub adopt_port: u16,
    /// Where discovery listens ([`adopt::DISCOVERY_PORT`]).
    pub discovery_port: u16,
}

impl Device {
    /// What discovery and the adoption endpoint advertise.
    pub fn identity(&self) -> Result<adopt::Identity> {
        Ok(adopt::Identity {
            mac: self.mac.to_uppercase(),
            ip: self
                .ip
                .as_deref()
                .map(|ip| {
                    ip.parse()
                        .with_context(|| format!("--ip {ip} is not an IPv4 address"))
                })
                .transpose()?,
            name: self.name.clone(),
            model: self.model.clone(),
            platform: self.platform.clone(),
            fw_version: self.fw_version.clone(),
            sysid: sysid_u32(&self.sysid) as u16,
            adopt_port: self.adopt_port,
        })
    }
}

/// The port Protect takes cameras on.
pub const CONSOLE_PORT: u16 = 7442;

/// A console address, "host", "host:port", "v6" or "[v6]:port", as the host
/// name (no brackets) and the port ([`CONSOLE_PORT`] when none is given).
pub fn console_addr(addr: &str) -> (String, u16) {
    let split = match addr.rsplit_once(':') {
        // One colon, or a bracketed v6 address: the last part is the port.
        Some((h, p)) if !h.is_empty() && (!h.contains(':') || h.ends_with(']')) => {
            p.parse().ok().map(|p| (h, p))
        }
        _ => None,
    };
    let (host, port) = split.unwrap_or((addr, CONSOLE_PORT));
    (host.trim_matches(['[', ']']).to_string(), port)
}

/// Parse "0xa598" (or "42392") into a u32.
pub fn sysid_u32(s: &str) -> u32 {
    match s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        Some(hex) => u32::from_str_radix(hex, 16).unwrap_or(0),
        None => s.parse().unwrap_or(0),
    }
}

/// "AABBCCDDEE01" -> "aa:bb:cc:dd:ee:01"
fn hwaddr(mac: &str) -> String {
    mac.as_bytes()
        .chunks(2)
        .map(|c| String::from_utf8_lossy(c).to_lowercase())
        .collect::<Vec<_>>()
        .join(":")
}

/// The smart-detect types Protect is told, and so the only ones events and
/// settings carry: the camera's object types, with `package` only on a
/// doorbell (Protect's package detection is a doorbell feature).
pub fn smart_types(doorbell: bool, caps: &Capabilities) -> Vec<&'static str> {
    caps.objects
        .iter()
        .copied()
        .filter(|o| doorbell || *o != "package")
        .collect()
}

/// Camera features as the hello / paramAgreement carry them. Protect maps the
/// raw keys to featureFlags (7.4.114 service.js): speaker -> hasSpeaker,
/// doorbell -> isDoorbell, mic -> hasMic, chimeControl -> hasChime,
/// lcdScreen -> hasLcdScreen, ledStatus -> hasLedStatus, sdmmc -> hasSdCard,
/// truedaynight -> hasInfrared, privacyMask -> hasPrivacyMask, ...
/// Note: `hasSpeaker`-style keys are ignored; only the raw keys count.
pub fn feature_flags(a: &Device, caps: &Capabilities) -> Value {
    let smart = smart_types(a.doorbell, caps);
    let masks = caps.privacy_masks.is_some();
    // Listing h265 makes Protect offer to switch the camera to H.265, which
    // the bridge can't do, so it's listed only when the source already is.
    let video_codecs: &[&str] = if caps.main_codec == "h265" {
        &["h264", "h265"]
    } else {
        &["h264"]
    };
    let mut f = json!({
        "mic": true,           // ds rejects 1 ("expected a boolean")
        "speaker": true,       // two-way talk (ChangeTalkbackSettings -> UDP to us)
        "adjustableSpeakerVolume": true,
        "doorbell": a.doorbell,
        "chimeControl": false, // no known way to drive a UniFi chime
        "lcdScreen": false,    // Reolink doorbells have no screen
        "ledStatus": true,
        "truedaynight": true,
        "privacyMask": masks,
        "sdmmc": caps.sd_card,
        // Raw keys service.js reads: hasEdgeRecording = Boolean(r.edgeRecording).
        "edgeRecording": caps.sd_card,
        "hasEdgeRecording": caps.sd_card,
        "aec": [],
        "videoMode": ["default"],
        "motionDetect": ["enhanced"],
        "smartDetect": smart,
        "smartDetectTypes": smart,
        "smartDetectAudioTypes": [],
        "hasSmartDetect": true,
        "videoCodecs": video_codecs,
        // Opus too: Protect's live view plays Opus (we send it, see media/xflv.rs).
        "audioCodecs": ["aac", "opus"],
        "audioStyle": ["nature"],
        "hasWdr": true,
        "hasMotionZones": true,
        "isPtz": false,
        "isDoorbell": a.doorbell,
        // ds (7.4) fails to deserialize featureFlags without this struct
        // ("expected struct HotplugConfig"); shape from real cameras in the DB.
        "hotplug": {
            "audio": null, "video": null, "standaloneAdoption": false,
            "sdCardAttached": caps.sd_card,
            // service.js derives sdCardAttached from hotplug.sd.attached (or
            // hotplug["sd.0"].attached); the normalized key alone is ignored.
            "sd": { "attached": caps.sd_card },
            "extender": {
                "isAttached": false, "hasFlash": false, "flashRange": null, "hasIR": false,
                "hasRadar": false, "radarRangeMax": null, "radarRangeMin": null, "hasBuzzer": false,
            },
        },
        "maxScaleDownLevel": 2,
        "downScaleResolutions": [[3840, 2160], [2688, 1512], [1920, 1080]],
    });
    if let Some(n) = caps.privacy_masks {
        f["privacyMasks"] = json!({ "maxZones": n, "rectangleOnly": true });
    }
    if caps.sd_card {
        f["storage"] = json!({ "sdSlotCount": 1, "ssdSlotCount": 0 });
    }
    f
}

pub fn hello_payload(a: &Device, caps: &Capabilities) -> Value {
    let (host, port) = match &a.host {
        Some(h) => {
            let (h, p) = console_addr(h);
            (Some(h), p)
        }
        None => (None, CONSOLE_PORT),
    };
    // Adoption hello with a full camera identity. Protect >= 3.x no longer
    // takes the model from `model`; it keys recognition on sysid + platform +
    // firmwareBuild (and the camera-model WSS header), which is what makes it
    // actually pull video.
    json!({
        "adoptionCode": a.token.clone().unwrap_or_default(),
        "connectionHost": host,
        "connectionSecurePort": port,
        "fwVersion": a.fw_version,
        "hwrev": 19,
        "idleTime": 191.96,
        "ip": a.ip,
        "mac": a.mac,
        "model": a.model,
        "name": a.name,
        "protocolVersion": 67,
        "rebootTimeoutSec": 30,
        "semver": format!("v{}", a.fw_version),
        "totalLoad": sysinfo::load_1m(),
        "upgradeTimeoutSec": 150,
        "uptime": sysinfo::uptime_s() as u64,
        "features": feature_flags(a, caps),
        // Identity block for model recognition.
        "sysid": sysid_u32(&a.sysid),
        "platform": a.platform,
        "firmwareBuild": a.fw_build,
        "hwaddr": hwaddr(&a.mac),
        "lensmodel": a.model,
        "cameraName": a.name,
        "isGen5s": true,
        "isDoorbellSeries": a.doorbell,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn device(doorbell: bool) -> Device {
        Device {
            mac: "AABBCCDDEEFF".into(),
            name: "cam".into(),
            model: "UVC G4 Doorbell".into(),
            sysid: "0xa571".into(),
            platform: "s5l".into(),
            fw_version: "5.5.51".into(),
            fw_build: "68d06d8.261110.615".into(),
            doorbell,
            host: None,
            token: None,
            ip: None,
            talkback_port: None,
            adopt_port: 443,
            discovery_port: 10001,
        }
    }

    #[test]
    fn console_address_forms() {
        let a = |s: &str| console_addr(s);
        assert_eq!(a("10.0.0.1"), ("10.0.0.1".into(), 7442));
        assert_eq!(a("10.0.0.1:7443"), ("10.0.0.1".into(), 7443));
        assert_eq!(a("console.local"), ("console.local".into(), 7442));
        assert_eq!(a("fd00::1"), ("fd00::1".into(), 7442));
        assert_eq!(a("[fd00::1]"), ("fd00::1".into(), 7442));
        assert_eq!(a("[fd00::1]:7443"), ("fd00::1".into(), 7443));
    }

    #[test]
    fn smart_detect_types_are_the_cameras() {
        let caps = Capabilities {
            objects: vec!["person", "package"],
            ..Capabilities::default()
        };
        for (doorbell, want) in [
            (true, json!(["person", "package"])),
            (false, json!(["person"])),
        ] {
            let a = device(doorbell);
            let f = feature_flags(&a, &caps);
            assert_eq!(f["smartDetect"], want);
            assert_eq!(f["smartDetectTypes"], want);
            let h = hello_payload(&a, &caps);
            assert_eq!(h["features"]["smartDetect"], want);
        }
        let none = feature_flags(&device(true), &Capabilities::default());
        assert_eq!(none["smartDetect"], json!([]));
        assert_eq!(none["smartDetectTypes"], json!([]));
    }

    #[test]
    fn sd_flags_only_when_card_attached() {
        let d = device(false);
        let no = feature_flags(&d, &Capabilities::default());
        assert_eq!(no["edgeRecording"], false);
        assert_eq!(no["hasEdgeRecording"], false);
        assert_eq!(no["sdmmc"], false);
        assert_eq!(no["hotplug"]["sdCardAttached"], false);
        assert_eq!(no["hotplug"]["sd"]["attached"], false);
        assert!(no.get("storage").is_none());

        let caps = Capabilities {
            sd_card: true,
            ..Capabilities::default()
        };
        let yes = feature_flags(&d, &caps);
        assert_eq!(yes["edgeRecording"], true);
        assert_eq!(yes["hasEdgeRecording"], true);
        assert_eq!(yes["sdmmc"], true);
        assert_eq!(yes["hotplug"]["sdCardAttached"], true);
        assert_eq!(yes["hotplug"]["sd"]["attached"], true);
        assert_eq!(yes["storage"]["sdSlotCount"], 1);
    }
}
