//! What the camera is: its name, model, versions and supported AI, from the
//! message bus and `dvr.xml`.

use anyhow::Result;
use serde_json::{json, Value};

use super::bus::Bus;
use super::fields::dev_name;
use super::le;
use super::store::{read, Family, DEV_INFO, DEV_NAME, SYS_VERSION};

/// Device identity from the bus: `DEV_NAME` (2325), `DEV_INFO` (2326/2327)
/// and `SYS_VERSION` (2328/2329), plus `dvr.xml` for the display model and
/// AI type mask (the two fields `cgiserver`'s `GetDevInfo`/`GetAbility` take
/// from `sc_get_*` rather than from a notify).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DeviceInfo {
    pub name: String,
    pub model: String,
    pub hardware_version: String,
    pub firmware_version: String,
    pub cfg_version: String,
    pub build_day: String,
    pub detail: String,
    pub serial: String,
    pub item_no: String,
    pub channel_count: u32,
    pub audio_num: u32,
    pub disk_num: u32,
    pub b485: u32,
    pub io_input_num: u32,
    pub io_output_num: u32,
    pub framework_version: u32,
    pub supported_ai: Vec<&'static str>,
}

impl DeviceInfo {
    pub fn to_json(&self) -> Value {
        json!({
            "name": self.name,
            "model": self.model,
            "hardVer": self.hardware_version,
            "firmVer": self.firmware_version,
            "cfgVer": self.cfg_version,
            "buildDay": self.build_day,
            "detail": self.detail,
            "serial": self.serial,
            "itemNo": self.item_no,
            "channelNum": self.channel_count,
            "audioNum": self.audio_num,
            "diskNum": self.disk_num,
            "B485": self.b485,
            "IOInputNum": self.io_input_num,
            "IOOutputNum": self.io_output_num,
            "frameworkVer": self.framework_version,
            "supportedAi": self.supported_ai,
        })
    }
}

/// `dvr.xml`, or nothing if it can't be read.
fn dvr_xml() -> String {
    std::fs::read_to_string("/mnt/app/dvr.xml").unwrap_or_default()
}

fn dvr_attr(xml: &str, key: &str) -> Option<String> {
    let pat = format!("{key}=\"");
    for (i, _) in xml.match_indices(&pat) {
        if i == 0 || xml.as_bytes()[i - 1].is_ascii_whitespace() {
            let start = i + pat.len();
            let end = xml[start..].find('"')? + start;
            return Some(xml[start..end].to_string());
        }
    }
    None
}

/// `dvr.xml`'s `ai_type` bits that set `GetAbility`'s supported-AI flags.
fn ai_types(mask: u32) -> Vec<&'static str> {
    let mut out = Vec::new();
    for (bit, name) in [
        (2, "person"),
        (4, "vehicle"),
        (8, "face"),
        (16, "animal"),
        (64, "package"),
    ] {
        if mask & bit != 0 {
            out.push(name);
        }
    }
    out
}

fn dvr_ai_types(xml: &str) -> Vec<&'static str> {
    dvr_attr(xml, "ai_type")
        .and_then(|s| {
            let s = s.trim();
            match s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
                Some(h) => u32::from_str_radix(h, 16).ok(),
                None => s.parse().ok(),
            }
        })
        .map(ai_types)
        .unwrap_or_default()
}

/// The camera's supported AI types from `dvr.xml`, without the bus.
pub fn dvr_supported_ai() -> Vec<&'static str> {
    dvr_ai_types(&dvr_xml())
}

fn dvr_doorbell(xml: &str) -> bool {
    dvr_attr(xml, "support_doorbell").as_deref() == Some("1")
}

/// The camera's board (`dvr.xml` `board_type`, e.g. `DB_566128M5MP_W`): the
/// prefix of its firmware file names.
pub fn dvr_board() -> Option<String> {
    dvr_attr(&dvr_xml(), "board_type")
}

/// Whether the camera's `dvr.xml` says it is a doorbell (the bench
/// DB_566128M5MP_W doorbell has `support_doorbell="1"`).
pub fn dvr_is_doorbell() -> bool {
    dvr_doorbell(&dvr_xml())
}

async fn read_or_notify(bus: &Bus, f: &Family) -> Result<Vec<u8>> {
    match read(bus, f).await {
        Ok(v) => Ok(v),
        Err(e) => bus
            .last_notify(f.notify)
            .filter(|v| v.len() == f.len)
            .ok_or(e),
    }
}

/// The camera's own name (`DEV_NAME`), trimmed. Empty if the camera has none.
pub async fn device_name(bus: &Bus) -> Result<String> {
    let name = dev_name::NAME.get(&read(bus, &DEV_NAME).await?)?;
    Ok(name.to_string().trim().to_string())
}

pub async fn device_info(bus: &Bus) -> Result<DeviceInfo> {
    let name = dev_name::NAME.get(&read(bus, &DEV_NAME).await?)?;
    let info = read_or_notify(bus, &DEV_INFO).await?;
    let ver = read_or_notify(bus, &SYS_VERSION).await?;
    let dvr = dvr_xml();
    let model = dvr_attr(&dvr, "display_type_info").unwrap_or_default();
    let supported_ai = dvr_ai_types(&dvr);
    Ok(DeviceInfo {
        name: name.to_string(),
        model,
        hardware_version: le::cstr(&ver, 0x00, 32),
        build_day: le::cstr(&ver, 0x40, 32),
        detail: le::cstr(&ver, 0x60, 32),
        serial: le::cstr(&ver, 0x80, 32),
        firmware_version: le::cstr(&ver, 0xe0, 32),
        cfg_version: le::cstr(&ver, 0x140, 32),
        item_no: le::cstr(&ver, 0x160, 32),
        channel_count: u32::from(info[0]),
        audio_num: u32::from(info[2]),
        b485: u32::from(info[3]),
        io_input_num: u32::from(info[5]),
        io_output_num: u32::from(info[6]),
        disk_num: u32::from(info[9]),
        framework_version: le::get(&info, 0x14)?,
        supported_ai,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dvr_xml_attributes() {
        assert_eq!(ai_types(23), ["person", "vehicle", "animal"]);
        assert_eq!(ai_types(8 | 64), ["face", "package"]);
        assert_eq!(
            dvr_ai_types("<dvr display_type_info=\"Doorbell\" ai_type=\"23\">"),
            ["person", "vehicle", "animal"]
        );
        assert_eq!(dvr_ai_types("<dvr ai_type=\"0x48\">"), ["face", "package"]);
        assert!(dvr_ai_types("<dvr>").is_empty());
        let xml = "<dvr board_type=\"DB_566128M5MP_W\" support_doorbell=\"1\" type=\"IPC\">";
        assert_eq!(dvr_attr(xml, "type").as_deref(), Some("IPC"));
        assert!(dvr_doorbell(xml));
        assert!(!dvr_doorbell("<dvr support_doorbell=\"0\">"));
        assert!(!dvr_doorbell("<dvr type=\"IPC\">"));
    }
}
