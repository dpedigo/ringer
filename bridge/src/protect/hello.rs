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
use crate::camera::{Capabilities, ObjectType, VideoCodec};
use crate::sysinfo;
use serde_json::{json, Value};
use std::net::Ipv4Addr;

/// A UniFi camera model to present as. The values are from Protect 7.4.114's
/// service.js; the G4 Doorbell's firmware is a real one's, as Protect's
/// database lists it.
#[derive(Debug)]
pub struct Model {
    pub name: &'static str,
    pub sysid: u16,
    pub platform: &'static str,
    pub fw_version: &'static str,
    pub fw_build: &'static str,
    pub doorbell: bool,
}

pub static G5_PRO: Model = Model {
    name: "UVC G5 Pro",
    sysid: 0xa598,
    platform: "sav837gw",
    fw_version: "5.5.51",
    fw_build: "5.5.51",
    doorbell: false,
};

pub static G4_DOORBELL: Model = Model {
    name: "UVC G4 Doorbell",
    sysid: 0xa571,
    platform: "s5l",
    fw_version: "5.5.51",
    fw_build: "68d06d8.261110.615",
    doorbell: true,
};

impl Model {
    pub fn sysid_hex(&self) -> String {
        format!("0x{:04x}", self.sysid)
    }
}

/// The camera as Protect knows it: identity, where it connects, and what it
/// presents as. One per connection (the address and firmware can change).
#[derive(Clone, Debug)]
pub struct Device {
    /// 12 upper-case hex digits, no separators.
    pub mac: String,
    pub name: String,
    pub model: &'static Model,
    /// The model's, until Protect has "updated" the camera.
    pub fw_version: String,
    pub fw_build: String,
    /// The console, `host` or `host:port` ([`console_addr`]); None until
    /// adoption supplies it.
    pub host: Option<String>,
    /// Adoption token, until adopted.
    pub token: Option<String>,
    /// The address we report; None = the one we connect from.
    pub ip: Option<Ipv4Addr>,
    /// UDP port for talk audio; None = the one Protect proposes.
    pub talkback_port: Option<u16>,
    /// Where the adoption endpoint listens. Protect only ever calls
    /// [`adopt::ADOPT_PORT`], so this is no option; a test's fake Protect sets
    /// another.
    pub adopt_port: u16,
    /// Where discovery listens; as `adopt_port`, for tests.
    pub discovery_port: u16,
}

impl Device {
    pub fn new(mac: &str, name: &str, model: &'static Model) -> Device {
        Device {
            mac: mac.to_string(),
            name: name.to_string(),
            model,
            fw_version: model.fw_version.to_string(),
            fw_build: model.fw_build.to_string(),
            host: None,
            token: None,
            ip: None,
            talkback_port: None,
            adopt_port: adopt::ADOPT_PORT,
            discovery_port: adopt::DISCOVERY_PORT,
        }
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
pub fn smart_types(doorbell: bool, caps: &Capabilities) -> Vec<ObjectType> {
    caps.objects
        .iter()
        .copied()
        .filter(|o| doorbell || *o != ObjectType::Package)
        .collect()
}

/// Camera features as the hello / paramAgreement carry them. Protect maps the
/// raw keys to featureFlags (7.4.114 service.js): speaker -> hasSpeaker,
/// doorbell -> isDoorbell, mic -> hasMic, chimeControl -> hasChime,
/// lcdScreen -> hasLcdScreen, ledStatus -> hasLedStatus, sdmmc -> hasSdCard,
/// truedaynight -> hasInfrared, privacyMask -> hasPrivacyMask, ...
/// Note: `hasSpeaker`-style keys are ignored; only the raw keys count.
pub fn feature_flags(dev: &Device, caps: &Capabilities) -> Value {
    let smart: Vec<_> = smart_types(dev.model.doorbell, caps)
        .into_iter()
        .map(ObjectType::name)
        .collect();
    let masks = caps.privacy_masks.is_some();
    // Listing h265 makes Protect offer to switch the camera to H.265, which
    // the bridge can't do, so it's listed only when the source already is.
    let video_codecs: &[&str] = if caps.main_codec == VideoCodec::H265 {
        &["h264", "h265"]
    } else {
        &["h264"]
    };
    let mut f = json!({
        "mic": true,           // ds rejects 1 ("expected a boolean")
        "speaker": true,       // two-way talk (ChangeTalkbackSettings -> UDP to us)
        "adjustableSpeakerVolume": true,
        "doorbell": dev.model.doorbell,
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
        "isDoorbell": dev.model.doorbell,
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

pub fn hello_payload(dev: &Device, caps: &Capabilities) -> Value {
    let (host, port) = match &dev.host {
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
        "adoptionCode": dev.token.clone().unwrap_or_default(),
        "connectionHost": host,
        "connectionSecurePort": port,
        "fwVersion": dev.fw_version,
        "hwrev": 19,
        "idleTime": 191.96,
        "ip": dev.ip,
        "mac": dev.mac,
        "model": dev.model.name,
        "name": dev.name,
        "protocolVersion": 67,
        "rebootTimeoutSec": 30,
        "semver": format!("v{}", dev.fw_version),
        "totalLoad": sysinfo::load_1m(),
        "upgradeTimeoutSec": 150,
        "uptime": sysinfo::uptime_s() as u64,
        "features": feature_flags(dev, caps),
        // Identity block for model recognition.
        "sysid": dev.model.sysid,
        "platform": dev.model.platform,
        "firmwareBuild": dev.fw_build,
        "hwaddr": hwaddr(&dev.mac),
        "lensmodel": dev.model.name,
        "cameraName": dev.name,
        "isGen5s": true,
        "isDoorbellSeries": dev.model.doorbell,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn device(model: &'static Model) -> Device {
        Device::new("AABBCCDDEEFF", "cam", model)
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
            objects: vec![ObjectType::Person, ObjectType::Package],
            ..Capabilities::default()
        };
        for (model, want) in [
            (&G4_DOORBELL, json!(["person", "package"])),
            (&G5_PRO, json!(["person"])),
        ] {
            let a = device(model);
            let f = feature_flags(&a, &caps);
            assert_eq!(f["smartDetect"], want);
            assert_eq!(f["smartDetectTypes"], want);
            let h = hello_payload(&a, &caps);
            assert_eq!(h["features"]["smartDetect"], want);
        }
        let none = feature_flags(&device(&G4_DOORBELL), &Capabilities::default());
        assert_eq!(none["smartDetect"], json!([]));
        assert_eq!(none["smartDetectTypes"], json!([]));
    }

    #[test]
    fn sd_flags_only_when_card_attached() {
        let d = device(&G5_PRO);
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
