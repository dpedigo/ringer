//! One connection to Protect: the requests it drives us with.
//!
//! Replies need real payloads: `{}` for `NetworkStatus`, `ChangeVideoSettings`
//! or `ChangeIspSettings` makes Protect close the session. Unanswered snapshot
//! requests make it cycle the session; when the camera has no frame
//! (`device` down) the `GetRequest` is acked and nothing is uploaded, and
//! Protect reconnects about 80 s later. Protect 7.4.114 never sends
//! `GetSystemStats`, so it isn't answered.

use super::hello::{feature_flags, hello_payload, Device};
use super::msg::{envelope, frame, loggable};
use super::state::State;
use super::video::{self, Running, VideoCmd};
use super::ws::{self, Ctrl};
use super::{adopt, events, sd, settings, snapshot, talkback};
use crate::camera::{Camera, Capabilities, RecordingSettings, SdCard};
use crate::clock::now_ms;
use crate::sysinfo;
use anyhow::Result;
use futures_util::StreamExt;
use serde_json::{json, Value};
use std::collections::HashMap;
use std::net::Ipv4Addr;
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tokio::sync::{mpsc, watch, Semaphore};
use tokio::task::JoinHandle;
use tokio::time::Instant;
use tokio_tungstenite::tungstenite::Message;

/// What every session shares: the camera, its identity, where its events go,
/// and its Protect-side settings, video and talkback state.
pub struct Shared<C> {
    pub cam: Arc<C>,
    /// Client key + certificate (PEM).
    pub pem: Vec<u8>,
    /// Uploads snapshots, with the camera's client identity.
    pub http: reqwest::Client,
    pub events: events::Events,
    pub settings: settings::Settings,
    pub video: video::Video,
    pub talkback: talkback::Talkback,
    /// Limits concurrent snapshot uploads so stalled uploads can't pile up.
    pub snapshots: Arc<Semaphore>,
}

/// One session: connect, adopt or rejoin, and serve the controller until it
/// drops us.
pub async fn session<C: Camera>(
    shared: &Shared<C>,
    dev: &Device,
    state: &mut State,
    listener: &mut Option<adopt::Listener>,
) -> Result<()> {
    let host = dev.host.as_deref().unwrap_or_default();
    let model = dev.model.sysid_hex();
    tracing::info!(host, mac = %dev.mac, %model, "connecting");
    tracing::info!(adopted = state.adopted, fw = %dev.fw_version, "state");
    let (ws, ip) = ws::connect(dev, state.adopted, &shared.pem).await?;
    // From here on, the address we report is the one we connected from.
    let dev = Device {
        ip: Some(ip),
        ..dev.clone()
    };
    let cam = &shared.cam;
    // The recording stream Protect chose before a restart, until it says
    // again.
    let stream = sd::nvr_settings(&state.nvr).stream;
    if let Err(e) = cam
        .set_recording(RecordingSettings { mode: None, stream })
        .await
    {
        tracing::warn!(err = %e, "restoring the recording stream failed");
    }
    // Subscribe before reading capabilities so a change in between isn't missed.
    let sd_watch = cam.sd_card_watch();
    let caps = cam.capabilities();

    let (sink, mut read) = ws.split();
    let (ctrl_tx, ctrl_rx) = mpsc::channel(ws::CONTROL_QUEUE);
    let (evt_tx, evt_rx) = mpsc::channel(ws::EVENT_QUEUE);
    let ctrl = Ctrl(ctrl_tx);
    let session_tx = events::SessionTx::new(evt_tx, ctrl.clone());
    ctrl.message("ubnt_avclient_hello", hello_payload(&dev, &caps))?;

    let last_rx = Arc::new(Mutex::new(Instant::now()));
    let mut tasks = Tasks {
        events: &shared.events,
        writer: tokio::spawn(ws::write_loop(sink, ctrl_rx, evt_rx, last_rx.clone())),
        flags: tokio::spawn(report_sd_card(
            cam.clone(),
            sd_watch,
            caps.sd_card,
            dev.clone(),
            ctrl.clone(),
        )),
    };
    // Events (the camera's, the control endpoint's) go to this session.
    shared.events.set_session(Some(session_tx.clone()));

    let mut session = Session {
        shared,
        dev,
        ip,
        caps,
        state,
        listener,
        ctrl,
        streams: HashMap::new(),
    };
    loop {
        let incoming = tokio::select! {
            _ = &mut tasks.writer => {
                tracing::warn!("controller connection lost");
                break;
            }
            incoming = read.next() => incoming,
        };
        let Some(incoming) = incoming else { break };
        *last_rx.lock().unwrap() = Instant::now();
        let bytes = match incoming {
            Ok(Message::Text(t)) => t.into(),
            Ok(Message::Binary(b)) => b,
            Ok(Message::Ping(p)) => {
                tracing::debug!("<- ping");
                session.ctrl.send(Message::Pong(p))?;
                continue;
            }
            Ok(Message::Pong(_)) => {
                tracing::debug!("<- pong");
                continue;
            }
            Ok(Message::Close(c)) => {
                tracing::warn!(?c, "controller closed connection");
                break;
            }
            Ok(_) => continue,
            Err(e) => {
                tracing::warn!(err = %e, "controller connection error");
                break;
            }
        };
        match serde_json::from_slice(&bytes) {
            Ok(msg) => {
                let req = Request::new(msg, session.ctrl.clone());
                tracing::info!(func = req.func, "<- {}", loggable(&bytes));
                session.serve(req).await?;
            }
            Err(e) => {
                let raw = String::from_utf8_lossy(&bytes);
                tracing::warn!(len = bytes.len(), err = %e, "<- non-JSON: {raw:?}");
            }
        }
    }
    let dropped = session_tx.dropped();
    if dropped > 0 {
        tracing::warn!(dropped, "dropped camera events for a stalled controller");
    }
    Ok(())
}

/// A session's tasks. Dropping it, on every exit path from [`session`], stops
/// them and the session's events.
struct Tasks<'a> {
    events: &'a events::Events,
    writer: JoinHandle<()>,
    flags: JoinHandle<()>,
}

impl Drop for Tasks<'_> {
    fn drop(&mut self) {
        self.events.set_session(None);
        self.writer.abort();
        self.flags.abort();
    }
}

/// Tell Protect when the SD card is inserted or removed: it changes the
/// advertised feature flags.
async fn report_sd_card<C: Camera>(
    cam: Arc<C>,
    mut changed: Option<watch::Receiver<Option<SdCard>>>,
    mut reported: bool,
    dev: Device,
    ctrl: Ctrl,
) {
    loop {
        match &mut changed {
            Some(watch) => {
                if watch.changed().await.is_err() {
                    return;
                }
            }
            None => tokio::time::sleep(Duration::from_secs(2)).await,
        }
        let now = cam.sd_card().is_some();
        if now == reported {
            continue;
        }
        reported = now;
        let flags = feature_flags(&dev, &cam.capabilities());
        if ctrl.message("EventFeatureFlagsUpdated", flags).is_err() {
            return;
        }
    }
}

/// A request from Protect, and the way to answer it.
struct Request {
    func: String,
    id: u64,
    response_expected: bool,
    /// Always an object.
    payload: Value,
    ctrl: Ctrl,
}

impl Request {
    fn new(mut msg: Value, ctrl: Ctrl) -> Request {
        Request {
            func: msg["functionName"].as_str().unwrap_or("?").to_string(),
            id: msg["messageId"].as_u64().unwrap_or(0),
            response_expected: msg["responseExpected"].as_bool().unwrap_or(false),
            payload: msg
                .get_mut("payload")
                .map(Value::take)
                .filter(Value::is_object)
                .unwrap_or_else(|| json!({})),
            ctrl,
        }
    }

    /// Reply whether or not Protect says it expects one.
    fn reply(&self, payload: Value) -> Result<()> {
        self.ctrl
            .send(frame(&envelope(&self.func, self.id, payload)))
    }

    /// Reply if Protect expects one.
    fn answer(&self, payload: Value) -> Result<()> {
        match self.response_expected {
            true => self.reply(payload),
            false => Ok(()),
        }
    }

    fn ack(&self) -> Result<()> {
        self.answer(json!({}))
    }
}

struct Session<'a, C> {
    shared: &'a Shared<C>,
    dev: Device,
    /// The address we connected from.
    ip: Ipv4Addr,
    /// As the hello had them.
    caps: Capabilities,
    state: &'a mut State,
    listener: &'a mut Option<adopt::Listener>,
    ctrl: Ctrl,
    /// Running video pipelines, keyed by stream (video1/2/3).
    streams: HashMap<String, Running>,
}

impl<C: Camera> Session<'_, C> {
    /// Act on a request and answer it.
    ///
    /// Protect 7.4.114 also sends a G4 Doorbell these, which get only the echo
    /// or ack of the last arm (none has visibly broken anything):
    /// - `PutRequest` `soundStates` (`{uri, hash, timeoutMs}`, the ringtone
    ///   `.../internal/files/ringtones/Default.ogg`): could play the chime on a
    ///   ring; Protect may expect a reply or upload.
    /// - `CustomSoundsOperation`: custom ringtones and quick replies.
    /// - `ChangeAudioEventsSettings` (`enableAlrm*`: smoke, CO, siren, baby cry,
    ///   bark, glass break, ...): audio detections; the Reolink has none on the bus.
    /// - `GetACVoltage`: the G4 Doorbell's supply voltage; no reading here.
    /// - `ChangeBrightnessSettings`, `ChangeInterfaceSettings`,
    ///   `SendWeatherUpdate`: the G4 Doorbell's screen; the Reolink has none.
    /// - `AudioAgentChangeTuning` (`{tuningStyle: "nature"}`): unknown.
    /// - `ChangeClarityZones` (`{autoMode, zones}`): higher-quality regions;
    ///   would need an encoder ROI in the Reolink firmware.
    /// - `SmartMotionTest` (`{lingerTestStopSec}`): live boxes in the zone editor.
    /// - `UpdateFaceDBRequest`: known faces; the Reolink models don't recognise
    ///   faces.
    /// - `EnableLogging` (`{uri: "wss://<console>/camera/1.0/ws"}`): unexplored.
    /// - `StopService` `{service: "ssh"}`: the image keeps SSH for maintenance.
    /// - `UpdateUsernamePassword` (`{username: "ubnt", hashedPassword: "$6$..."}`,
    ///   SHA-512 crypt), the SSH login on UniFi devices. Open: keep the hash in
    ///   `/mnt/para/ringer/` (mode 600) and have dropbear accept it beside
    ///   the image's key, so the doorbell follows Protect's device password (a
    ///   new password login on the LAN). It can't become Reolink's `admin`
    ///   password, which needs the plaintext.
    async fn serve(&mut self, mut req: Request) -> Result<()> {
        let Shared {
            cam,
            http,
            events,
            settings,
            snapshots,
            ..
        } = self.shared;
        // Protect's settings go to the camera in the background: the reply
        // doesn't wait for it.
        settings.submit(&req.func, &req.payload);
        match req.func.as_str() {
            "ubnt_avclient_hello" => Ok(()), // the answer to ours
            "ubnt_avclient_paramAgreement" => self.param_agreement(&req),
            "ubnt_avclient_time" => req.reply(json!({ "utcTime": now_ms() })),
            "NetworkStatus" => req.reply(sysinfo::network_status(self.ip)),
            "ChangeIspSettings" => {
                req.reply(settings.isp_reply(isp_payload(), &cam.image(), &req.payload))
            }
            "ResetIspSettings" => req.reply(isp_payload()),
            "ChangeVideoSettings" => self.change_video(&req),
            "ChangeOsdSettings" => {
                // Redraw: only the test pattern can show it (copied stream-buffer
                // video can't be drawn on; a Reolink would use its own OSD API).
                for key in self.shared.video.apply_osd_settings(&req.payload) {
                    video::restart_stream(&key, &mut self.streams);
                }
                echo(&req)
            }
            "ChangeTalkbackSettings" => {
                self.change_talkback(&mut req.payload);
                echo(&req)
            }
            "ChangeNvrSettings" => self.change_nvr(&req),
            "GetRequest" => {
                snapshot::serve(cam, http, events, snapshots, &req.payload);
                req.ack()
            }
            "ListSDRequest" => req.answer(match cam.sd_card() {
                Some(card) => sd::storage_slots(&card),
                None => json!([]),
            }),
            "UnmountSDRequest" => {
                sd::unmount(cam.clone());
                req.ack()
            }
            "InitSDRequest" | "FormatSDRequest" => {
                sd::format(cam.clone());
                req.ack()
            }
            "GetEdgeRecordingFiles" => {
                let payload = req.payload.take();
                sd::send_recordings(cam.clone(), http.clone(), payload, move |count| {
                    let _ = req.answer(count);
                });
                Ok(())
            }
            "UpdateFirmwareRequest" => self.fake_update(&req),
            "Reboot" => self.reboot(&req).await,
            f if f.starts_with("Change") => echo(&req),
            _ => req.ack(),
        }
    }

    fn param_agreement(&mut self, req: &Request) -> Result<()> {
        // Protect stores this as the camera's authToken (= the adoption token).
        if self.state.auth_token.is_none() {
            if let Some(token) = self.dev.token.clone().filter(|t| !t.is_empty()) {
                self.state.auth_token = Some(token);
                self.state.save();
            }
        }
        let auth = self.state.auth_token.as_deref().unwrap_or_default();
        let features = feature_flags(&self.dev, &self.caps);
        req.reply(json!({ "authToken": auth, "features": features }))
    }

    /// Incremental: Protect sends one stream per message. Acts only on the
    /// streams it names and leaves the others running.
    fn change_video(&mut self, req: &Request) -> Result<()> {
        if !self.state.adopted {
            self.state.adopted = true; // only an adopted camera is asked for video
            self.state.save();
            tracing::info!("marked adopted; later connections go without the token");
            // Stop answering discovery and close the adoption port.
            if self.listener.take().is_some() {
                tracing::info!("adoption endpoint and discovery stopped");
            }
        }
        let video = &self.shared.video;
        for (key, v) in req.payload["video"].as_object().into_iter().flatten() {
            let changed = video.apply_video_settings(key, v);
            match video::video_cmd(v) {
                // Restart a running stream so the encoder picks it up.
                VideoCmd::Settings if changed => video::restart_stream(key, &mut self.streams),
                VideoCmd::Settings => {}
                VideoCmd::Stop => {
                    if self.streams.remove(key).is_some() {
                        tracing::info!(key, "stopping video stream");
                    }
                }
                VideoCmd::Start { dests, name } => self.start_stream(key, dests, name),
            }
        }
        let mic_volume = self.shared.settings.mic_volume();
        req.answer(video.video_payload(&self.streams, mic_volume))
    }

    fn start_stream(&mut self, key: &str, dests: Vec<String>, name: Option<String>) {
        if let Some(running) = self.streams.get(key) {
            if !running.needs_restart(&dests, name.as_deref()) {
                return;
            }
            // Closed before the new one starts: both have the same name.
            self.streams.remove(key);
            tracing::info!(key, "Protect asked for the stream again; reconnecting it");
        }
        let source = self.shared.cam.video(key);
        let video = self.shared.video.clone();
        if let Some(r) = Running::start(video, source, &self.dev.mac, key, dests, name) {
            self.streams.insert(key.to_string(), r);
        }
    }

    /// Listen for two-way talk on the port in `p`, or our own, which the
    /// reply then tells Protect.
    fn change_talkback(&self, p: &mut Value) {
        if let Some(port) = self.dev.talkback_port {
            p["bindPort"] = json!(port);
        }
        let rate = p["samplingRate"].as_u64().unwrap_or(22050) as u32;
        let ch = p["channels"].as_u64().unwrap_or(1) as u8;
        let talkback = &self.shared.talkback;
        talkback.set_format(rate, ch);
        if let Some(port) = p["bindPort"].as_u64() {
            talkback.ensure_listener(port as u16, self.shared.cam.clone());
        }
        tracing::info!(fmt = ?p["typeFmt"], input = ?p["typeIn"], rate, "talkback settings");
    }

    fn change_nvr(&mut self, req: &Request) -> Result<()> {
        let answer = sd::change_nvr_settings_reply(&req.payload, &self.state.nvr);
        let nvr = sd::saved_nvr(&answer);
        if nvr != self.state.nvr {
            self.state.nvr = nvr;
            self.state.save();
        }
        req.answer(answer)?;
        let settings = sd::nvr_settings(&req.payload);
        let cam = self.shared.cam.clone();
        tokio::spawn(async move {
            if let Err(e) = cam.set_recording(settings).await {
                tracing::warn!(err = %e, "applying recording settings failed");
            }
        });
        Ok(())
    }

    /// NEVER download or flash anything. Pretend to update: ack, report
    /// downloading/updating, "reboot", and come back with the offered version
    /// so Protect stops asking.
    fn fake_update(&mut self, req: &Request) -> Result<()> {
        let ver = offered_fw_version(&req.payload);
        tracing::warn!(
            ?ver,
            "Protect offered a firmware update; faking it (nothing downloaded)"
        );
        req.ack()?;
        if ver.is_none() {
            return Ok(());
        }
        self.state.fw_version = ver;
        self.state.save();
        let ctrl = self.ctrl.clone();
        tokio::spawn(async move {
            for st in ["FW_DOWNLOADING", "FW_UPDATING"] {
                let _ = ctrl.message("EventUpdateFirmwareStatus", json!({ "status": st }));
                tokio::time::sleep(Duration::from_secs(5)).await;
            }
            tracing::info!("faked firmware update done; reconnecting as rebooted");
            let _ = ctrl.send(Message::Close(None));
        });
        Ok(())
    }

    /// Restart in Protect: reboot the camera (the bridge comes back with it),
    /// or reconnect as if rebooted.
    async fn reboot(&self, req: &Request) -> Result<()> {
        req.ack()?;
        tracing::warn!("Protect asked for a reboot");
        if let Err(e) = self.shared.cam.reboot().await {
            tracing::warn!("reboot: {e:#}; reconnecting instead");
        }
        let _ = self.ctrl.send(Message::Close(None));
        Ok(())
    }
}

/// A Change*Settings reply carries the settings the camera now has (Protect
/// stores e.g. the ChangeTalkbackSettings reply as the camera's
/// talkbackSettings).
fn echo(req: &Request) -> Result<()> {
    req.answer(req.payload.clone())
}

/// The x.y.z version in an UpdateFirmwareRequest (from the uri or fwPath).
fn offered_fw_version(payload: &Value) -> Option<String> {
    let is_ver = |p: &str| {
        let parts: Vec<&str> = p.split('.').collect();
        parts.len() == 3
            && parts
                .iter()
                .all(|n| !n.is_empty() && n.chars().all(|c| c.is_ascii_digit()))
    };
    for key in ["uri", "fwPath"] {
        if let Some(s) = payload[key].as_str() {
            for part in s.split(['/', '-']) {
                let part = part.trim_end_matches(".bin");
                if is_ver(part) {
                    return Some(part.to_string());
                }
            }
        }
    }
    None
}

/// ISP settings payload, from keshavdv/unifi-cam-proxy's
/// `process_change_isp_settings` (MIT, THIRD_PARTY_NOTICES.md).
fn isp_payload() -> Value {
    json!({
        "aeMode": "auto", "aeTargetPercent": 50, "aggressiveAntiFlicker": 0,
        "brightness": 50, "contrast": 50, "criticalTmpOfProtect": 40,
        "dZoomCenterX": 50, "dZoomCenterY": 50, "dZoomScale": 0, "dZoomStreamId": 4,
        "darkAreaCompensateLevel": 0, "denoise": 50, "enable3dnr": 1,
        "enableExternalIr": 0, "enableMicroTmpProtect": 1, "enablePauseMotion": 0,
        "flip": 0, "focusMode": "ztrig", "focusPosition": 0,
        "forceFilterIrSwitchEvents": 0, "hue": 50, "icrLightSensorNightThd": 0,
        "icrSensitivity": 0, "irLedLevel": 215, "irLedMode": "auto",
        "irOnStsBrightness": 0, "irOnStsContrast": 0, "irOnStsDenoise": 0,
        "irOnStsHue": 0, "irOnStsSaturation": 0, "irOnStsSharpness": 0,
        "irOnStsWdr": 0, "irOnValBrightness": 50, "irOnValContrast": 50,
        "irOnValDenoise": 50, "irOnValHue": 50, "irOnValSaturation": 50,
        "irOnValSharpness": 50, "irOnValWdr": 1, "lensDistortionCorrection": 1,
        "masks": Value::Null, "mirror": 0, "queryIrLedStatus": 0, "saturation": 50,
        "sharpness": 50, "touchFocusX": 1001, "touchFocusY": 1001, "wdr": 1,
        "zoomPosition": 0,
    })
}

#[cfg(test)]
mod tests {
    #[test]
    fn firmware_version_from_update_request() {
        let p = serde_json::json!({
            "uri": "https://192.168.1.1:7444/internal/update/sav837gw/uvc/firmware/4.74.106/AABBCCDDEE01",
            "fwPath": "/srv/unifi-protect/downloads/1ffe-sav837gw-4.74.106-362b35ed.bin",
        });
        assert_eq!(super::offered_fw_version(&p).as_deref(), Some("4.74.106"));
    }
}
