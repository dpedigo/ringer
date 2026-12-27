//! The camera's config as JSON, for `ringer store-get` and the tests: the
//! fields the bridge uses, named as in the stock HTTP API's `Get*` answers.

use anyhow::{bail, Result};
use serde_json::{json, Value};

use super::bus::Bus;
use super::fields::*;
use super::info;
use super::store::{self, read, Family};

/// The object `key`: `GetIsp`'s `{"Isp": {..}}` for "Isp".
pub async fn get(bus: &Bus, key: &str) -> Result<Value> {
    let v = match key {
        "Isp" => {
            let base = read(bus, &store::ISP_BASE).await?;
            let advance = read(bus, &store::ISP_ADVANCE).await?;
            json!({
                "mirroring": u32::from(isp_base::MIRRORING.get(&base)?),
                "rotation": u32::from(isp_base::ROTATION.get(&base)?),
                "dayNight": isp_advance::DAY_NIGHT.get(&advance)?.to_string(),
                "dayNightThreshold": isp_advance::DAY_NIGHT_THRESHOLD.get(&advance)?,
            })
        }
        "IrLights" => {
            let b = read(bus, &store::ISP_ADVANCE).await?;
            json!({ "state": isp_advance::IR_LIGHTS.get(&b)?.to_string() })
        }
        "Image" => {
            let b = read(bus, &store::ISP_BASE).await?;
            json!({
                "bright": isp_base::BRIGHT.get(&b)?,
                "contrast": isp_base::CONTRAST.get(&b)?,
                "saturation": isp_base::SATURATION.get(&b)?,
                "sharpen": isp_base::SHARPEN.get(&b)?,
            })
        }
        "Osd" => {
            let b = read(bus, &store::OSD).await?;
            json!({
                "osdChannel": {
                    "enable": u32::from(osd::NAME_ON.get(&b)?),
                    "name": osd::NAME.get(&b)?.to_string(),
                    "pos": osd::NAME_POS.get(&b)?.to_string(),
                },
                "osdTime": {
                    "enable": u32::from(osd::TIME_ON.get(&b)?),
                    "pos": osd::TIME_POS.get(&b)?.to_string(),
                },
                "watermark": u32::from(osd::WATERMARK.get(&b)?),
            })
        }
        "DevName" => {
            let b = read(bus, &store::OSD).await?;
            json!({ "name": osd::NAME.get(&b)?.to_string() })
        }
        "DevInfo" => info::device_info(bus).await?.to_json(),
        "PowerLed" => {
            let b = read(bus, &store::POWER_LED).await?;
            json!({ "eDoorbellLightState": power_led::DOORBELL_LIGHT.get(&b)?.to_string() })
        }
        "AudioCfg" => {
            let b = read(bus, &store::AUDIO_CUSTOM).await?;
            json!({
                "volume": audio_custom::VOLUME.get(&b)?,
                "visitorLoudspeaker": u32::from(audio_custom::VISITOR_LOUDSPEAKER.get(&b)?),
            })
        }
        "Enc" => {
            let b = read(bus, &store::ENC).await?;
            let stream = |s: enc::Stream| -> Result<Value> {
                Ok(json!({
                    "frameRate": s.frame_rate.get(&b)?,
                    "bitRate": s.bit_rate.get(&b)?,
                }))
            };
            json!({
                "audio": u32::from(enc::MAIN.audio.get(&b)?),
                "mainStream": stream(enc::MAIN)?,
                "subStream": stream(enc::SUB)?,
            })
        }
        "Mask" => {
            let turned = private_mask::Orientation::of(&read(bus, &store::ISP_BASE).await?)?;
            let areas = private_mask::load(&read(bus, &store::PRIVATE_MASK).await?, turned)?;
            let area = |&[x, y, width, height]: &private_mask::Rect| {
                json!({
                    "block": { "x": x, "y": y, "width": width, "height": height },
                    "screen": { "width": private_mask::SCREEN, "height": private_mask::SCREEN },
                })
            };
            json!({
                "enable": u32::from(!areas.is_empty()),
                "area": areas.iter().map(area).collect::<Vec<_>>(),
            })
        }
        "MdAlarm" => {
            let b = read(bus, &store::MD).await?;
            let mut sens = Vec::new();
            for (id, f) in md::SENS.iter().enumerate() {
                sens.push(json!({ "id": id, "sensitivity": f.get(&b)?.0 }));
            }
            json!({
                "newSens": { "sensDef": md::SENS_DEFAULT.get(&b)?.0, "sens": sens },
                "scope": { "table": md::AREA.get(&b)?.digits() },
            })
        }
        "AiPeople" => ai_alarm(bus, &store::AI_PEOPLE).await?,
        "AiVehicle" => ai_alarm(bus, &store::AI_VEHICLE).await?,
        "AiDogCat" => ai_alarm(bus, &store::AI_DOG_CAT).await?,
        "AiCfg" => {
            let b = read(bus, &store::AI_CFG).await?;
            json!({ "detect_type": ai_cfg::DETECT_TYPE.get(&b)? })
        }
        "AutoUpgrade" => {
            let b = read(bus, &store::UPDATE).await?;
            json!({ "enable": u32::from(update::AUTO_UPGRADE.get(&b)?) })
        }
        _ => bail!("no config object {key}"),
    };
    Ok(json!({ key: v }))
}

/// `GetAiAlarm`'s object for one AI type.
async fn ai_alarm(bus: &Bus, f: &Family) -> Result<Value> {
    let b = read(bus, f).await?;
    Ok(json!({
        "sensitivity": ai_alarm::SENSITIVITY.get(&b)?,
        "scope": { "area": ai_alarm::AREA.get(&b)?.digits() },
    }))
}
