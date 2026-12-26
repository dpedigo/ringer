//! SD-card storage and download messages from Protect 7.4.114's `service.js`.
//!
//! - `ListSDRequest` replies with an array of storage slots (top-level array,
//!   not an object): `{health, mounts: [{mountPoint, recordPartition, size,
//!   usedSize}], serial, size, sdRecordingSupported, type, slotIdx,
//!   hotPlugCapable}`. Protect computes mounted/unmounted from `mounts`.
//! - `ChangeNvrSettings` replies with `recordStreamNumber` (0 HQ, 1 LQ, 2 AQ),
//!   `recordMode` (`off` | `fullTime` | `smartDetect`), `operationMode` and
//!   `common.operationMode` (`localBuffer` | `localRecording`), and
//!   `deviceID` (`_UNINITIALIZED_` for a standalone camera).
//! - `GetEdgeRecordingFiles` gets `{baseUploadUrl, timeoutMs,
//!   beginTimestampMs, endTimestampMs}`; reply `{count}`. For count > 0 the
//!   camera POSTs each file as multipart/form-data with one part named
//!   `file` to `<baseUploadUrl>?filename=<name>&next=<true|false>`, using
//!   `next=true` on all but the last. The last upload consumes Protect's
//!   token and finalizes its `ZipArchive`; Protect then serves the zip to the
//!   user. The file bytes are stored as-is (Reolink records MP4), so no
//!   conversion is needed.
//!
//! `ChangeNvrSettings`'s record mode goes to Reolink's `REC_TASK` and its
//! stream picks the files to upload: HQ/AQ the main `RecM...` files, LQ the sub
//! `RecS...` ones (the recorder writes both). Protect syncs these settings with
//! `{}`; the bridge answers with the ones it last set, kept in its state file.
//! Recordings still being written (`_000000_` end time) are skipped, so a file
//! renamed mid-upload doesn't leave Protect waiting. `UnmountSDRequest` lazily
//! unmounts `/mnt/sda` (a reboot or reinsertion mounts it again); Protect's
//! format button sends `InitSDRequest`.
//!
//! Not supported: gap backfill ("recording continuity"). On Protect 7.4.114 it
//! needs the console's `featureFlags.isRecordingContinuitySupported` (an
//! Ubiquiti-internal opt-in) and the NVR's `isGapRecoveryEnabled`, besides
//! `hasEdgeRecording` or `hasLocalBufferRecording` on the camera.

use crate::camera::{Camera, RecordMode, RecordStream, Recording, RecordingSettings, SdCard};
use anyhow::{bail, Context, Result};
use serde_json::{json, Value};
use std::sync::Arc;
use std::time::Duration;

/// How long Protect gives the uploads when `GetEdgeRecordingFiles` names no
/// `timeoutMs`.
const UPLOAD_TIMEOUT: Duration = Duration::from_secs(30 * 60);

/// Protect's SD-card requests other than `ChangeNvrSettings` (which the
/// session keeps, since it updates the state file). The camera work runs in
/// a task of its own so the session keeps answering Protect; `reply` sends
/// the answer when Protect expects one. False when `func` isn't one of them.
pub fn handle<C: Camera>(
    cam: &Arc<C>,
    http: &reqwest::Client,
    func: &str,
    p: &Value,
    reply: impl FnOnce(Value) + Send + 'static,
) -> bool {
    let cam = cam.clone();
    match func {
        "ListSDRequest" => reply(match cam.sd_card() {
            Some(card) => storage_slots(&card),
            None => json!([]),
        }),
        "UnmountSDRequest" => {
            reply(json!({}));
            tokio::spawn(async move {
                if let Err(e) = cam.unmount_sd().await {
                    tracing::warn!(err = %e, "unmounting SD card failed");
                }
            });
        }
        "InitSDRequest" | "FormatSDRequest" => {
            reply(json!({}));
            tokio::spawn(async move {
                if let Err(e) = cam.format_sd().await {
                    tracing::warn!(err = %e, "formatting SD card failed");
                }
            });
        }
        "GetEdgeRecordingFiles" => {
            let begin = p["beginTimestampMs"].as_u64().unwrap_or(0);
            let end = p["endTimestampMs"].as_u64().unwrap_or(0);
            let base = p["baseUploadUrl"].as_str().map(String::from);
            let timeout = p["timeoutMs"]
                .as_u64()
                .map_or(UPLOAD_TIMEOUT, Duration::from_millis);
            let http = http.clone();
            tokio::spawn(async move {
                let files = cam.recordings(begin, end).await.unwrap_or_else(|e| {
                    tracing::warn!(err = %e, "reading SD card recordings failed");
                    Vec::new()
                });
                tracing::info!(begin, end, count = files.len(), "GetEdgeRecordingFiles");
                reply(json!({ "count": files.len() }));
                if files.is_empty() {
                    return;
                }
                let Some(base) = base else {
                    tracing::warn!("GetEdgeRecordingFiles without baseUploadUrl");
                    return;
                };
                if let Err(e) = upload_recordings(&http, &base, &files, timeout).await {
                    tracing::warn!(err = %e, "SD card upload failed");
                }
            });
        }
        _ => return false,
    }
    true
}

/// `ListSDRequest` reply for one mounted card.
pub fn storage_slots(card: &SdCard) -> Value {
    json!([{
        "health": 99,
        "mounts": [{
            "mountPoint": card.mount_point,
            "recordPartition": true,
            "size": card.size,
            "usedSize": card.used,
        }],
        "serial": card.serial,
        "size": card.size,
        "sdRecordingSupported": true,
        "type": "SD",
        "slotIdx": 0,
        "hotPlugCapable": true,
    }])
}

/// The recording settings the bridge remembers between `ChangeNvrSettings`.
pub const NVR_KEYS: [&str; 2] = ["recordStreamNumber", "recordMode"];

/// `ChangeNvrSettings` reply. Protect sends `{}` for the initial settings
/// sync: each value it doesn't name comes from `saved` (the last reply's
/// [`NVR_KEYS`]), then from the camera's recording defaults.
pub fn change_nvr_settings_reply(req: &Value, saved: &Value) -> Value {
    let pick = |k: &str| req.get(k).filter(|v| !v.is_null()).or(saved.get(k));
    let stream = pick("recordStreamNumber")
        .and_then(Value::as_u64)
        .filter(|n| *n <= 2)
        .unwrap_or(0);
    let mode = pick("recordMode")
        .and_then(Value::as_str)
        .filter(|m| matches!(*m, "off" | "fullTime" | "smartDetect"))
        .unwrap_or("fullTime");
    let device_id = req
        .get("deviceID")
        .and_then(Value::as_str)
        .unwrap_or("_UNINITIALIZED_");
    json!({
        "recordStreamNumber": stream,
        "recordMode": mode,
        "operationMode": "localRecording",
        "common": { "operationMode": "localRecording" },
        "deviceID": device_id,
    })
}

/// The [`NVR_KEYS`] of a `ChangeNvrSettings` reply, to remember.
pub fn saved_nvr(reply: &Value) -> Value {
    NVR_KEYS
        .iter()
        .map(|k| (k.to_string(), reply[k].clone()))
        .collect::<serde_json::Map<_, _>>()
        .into()
}

/// The typed recording settings in a `ChangeNvrSettings` request.
pub fn nvr_settings(req: &Value) -> RecordingSettings {
    let mode = req["recordMode"].as_str().and_then(|m| match m {
        "off" => Some(RecordMode::Off),
        "fullTime" => Some(RecordMode::FullTime),
        "smartDetect" => Some(RecordMode::SmartDetect),
        _ => None,
    });
    // recordStreamNumber: 0 HQ and 2 AQ are the main stream, 1 LQ the sub.
    let stream = req["recordStreamNumber"].as_u64().and_then(|n| match n {
        0 | 2 => Some(RecordStream::Main),
        1 => Some(RecordStream::Sub),
        _ => None,
    });
    RecordingSettings { mode, stream }
}

/// Upload the selected recordings to Protect's `baseUploadUrl`, one
/// multipart POST per file, marking all but the last `next=true`. Each file
/// is streamed from the card into its multipart part, never read whole. A
/// file the recorder has deleted since the listing is skipped.
pub async fn upload_recordings(
    client: &reqwest::Client,
    base_url: &str,
    files: &[Recording],
    timeout: Duration,
) -> Result<()> {
    let base = url::Url::parse(base_url).context("GetEdgeRecordingFiles: bad baseUploadUrl")?;
    let deadline = tokio::time::Instant::now() + timeout;
    let mut files = files.iter();
    let mut current = open_next(&mut files).await?;
    while let Some((rec, file)) = current {
        // Opened ahead: `next` must be false on the last file there is.
        let following = open_next(&mut files).await?;
        let last = following.is_none();
        let mut url = base.clone();
        url.query_pairs_mut()
            .append_pair("filename", &rec.name)
            .append_pair("next", if last { "false" } else { "true" });
        let len = file
            .metadata()
            .await
            .with_context(|| format!("stat recording {}", rec.path.display()))?
            .len();
        let part = reqwest::multipart::Part::stream_with_length(file, len)
            .file_name(rec.name.clone())
            .mime_str("video/mp4")?;
        let form = reqwest::multipart::Form::new().part("file", part);
        let remaining = deadline.saturating_duration_since(tokio::time::Instant::now());
        if remaining.is_zero() {
            bail!("SD card upload timed out before {}", rec.name);
        }
        tracing::info!(
            method = "POST",
            url = %url,
            filename = %rec.name,
            next = !last,
            bytes = len,
            "sd upload ->"
        );
        let resp = client
            .post(url)
            .multipart(form)
            .timeout(remaining)
            .send()
            .await
            .with_context(|| format!("uploading recording {}", rec.name))?;
        let status = resp.status();
        let body = resp.text().await.unwrap_or_default();
        tracing::info!(%status, body = %body, "sd upload <-");
        if !status.is_success() {
            bail!("uploading {} failed: {status} {body}", rec.name);
        }
        current = following;
    }
    Ok(())
}

/// The next recording that still exists, opened.
async fn open_next<'a>(
    files: &mut std::slice::Iter<'a, Recording>,
) -> Result<Option<(&'a Recording, tokio::fs::File)>> {
    for rec in files {
        match tokio::fs::File::open(&rec.path).await {
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                tracing::warn!(path = %rec.path.display(), "recording deleted; skipped");
            }
            f => {
                let f = f.with_context(|| format!("opening recording {}", rec.path.display()))?;
                return Ok(Some((rec, f)));
            }
        }
    }
    Ok(None)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn storage_slot_shape() {
        let card = SdCard {
            mount_point: "/mnt/sda".into(),
            serial: "SN123".into(),
            size: 1000,
            used: 250,
        };
        let v = storage_slots(&card);
        assert!(v.is_array());
        assert_eq!(v[0]["serial"], "SN123");
        assert_eq!(v[0]["mounts"][0]["mountPoint"], "/mnt/sda");
        assert_eq!(v[0]["mounts"][0]["recordPartition"], true);
        assert_eq!(v[0]["mounts"][0]["usedSize"], 250);
        assert_eq!(v[0]["type"], "SD");
    }

    #[test]
    fn nvr_settings_parse_mode_and_stream() {
        assert_eq!(
            nvr_settings(&json!({"recordMode":"smartDetect","recordStreamNumber":1})),
            RecordingSettings {
                mode: Some(RecordMode::SmartDetect),
                stream: Some(RecordStream::Sub)
            }
        );
        assert_eq!(
            nvr_settings(&json!({"recordMode":"off","recordStreamNumber":9})),
            RecordingSettings {
                mode: Some(RecordMode::Off),
                stream: None
            }
        );
        assert_eq!(nvr_settings(&json!({})), RecordingSettings::default());
    }

    #[test]
    fn nvr_settings_reply_defaults_and_echo() {
        let d = change_nvr_settings_reply(&json!({}), &Value::Null);
        assert_eq!(d["recordStreamNumber"], 0);
        assert_eq!(d["recordMode"], "fullTime");
        assert_eq!(d["operationMode"], "localRecording");
        assert_eq!(d["common"]["operationMode"], "localRecording");
        assert_eq!(d["deviceID"], "_UNINITIALIZED_");
        let e = change_nvr_settings_reply(
            &json!({
                "recordStreamNumber": 1, "recordMode": "smartDetect", "deviceID": "mac1"
            }),
            &Value::Null,
        );
        assert_eq!(e["recordStreamNumber"], 1);
        assert_eq!(e["recordMode"], "smartDetect");
        assert_eq!(e["deviceID"], "mac1");
        // Protect's `{}` sync gets what was set before, not the defaults.
        let saved = saved_nvr(&e);
        assert_eq!(
            saved,
            json!({"recordStreamNumber": 1, "recordMode": "smartDetect"})
        );
        let s = change_nvr_settings_reply(&json!({}), &saved);
        assert_eq!(s["recordStreamNumber"], 1);
        assert_eq!(s["recordMode"], "smartDetect");
        let m = change_nvr_settings_reply(&json!({"recordMode": "off"}), &saved);
        assert_eq!(m["recordStreamNumber"], 1);
        assert_eq!(m["recordMode"], "off");
    }
}
