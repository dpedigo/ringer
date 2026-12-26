//! One connection to Protect: the WebSocket, the requests it drives us with,
//! and what the camera remembers between connections.
//!
//! Replies need real payloads: `{}` for `NetworkStatus`, `ChangeVideoSettings`
//! or `ChangeIspSettings` makes Protect close the session. Unanswered snapshot
//! requests make it cycle the session; when the camera has no frame
//! (`device` down) the `GetRequest` is acked and nothing is uploaded, and
//! Protect reconnects about 80 s later. Protect 7.4.114 never sends
//! `GetSystemStats`, so it isn't answered.
//!
//! The bridge pings Protect every 5 s and reconnects after 20 s without
//! anything from it. Protect answers every ping, pings the camera about every
//! 15 s, and sends something at least every 10 s during a session.

use super::adopt;
use super::events;
use super::hello::{console_addr, feature_flags, hello_payload, sysid_u32, Device};
use super::msg::loggable;
use super::msg::{envelope, frame};
use super::sd;
use super::settings;
use super::snapshot;
use super::talkback;
use super::tls::build_tls;
use super::video::{self, Running, VideoCmd};
use crate::camera::{Camera, RecordingSettings};
use crate::clock::now_ms;
use crate::sysinfo;
use anyhow::{Context, Result};
use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use std::collections::HashMap;
use std::net::Ipv4Addr;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::Duration;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;
use tokio::sync::{mpsc, oneshot};
use tokio_tungstenite::tungstenite::Message;

/// How long one WebSocket write may block before the controller is taken as
/// stalled.
const WS_WRITE_TIMEOUT: Duration = Duration::from_secs(15);
/// How often to ping Protect when nothing else is sent.
const WS_PING_INTERVAL: Duration = Duration::from_secs(5);
/// No message or pong from Protect for this long: the session is dead.
const WS_SILENCE_TIMEOUT: Duration = Duration::from_secs(20);
/// Bounded outbound queues: control messages (replies, pongs, close) are kept
/// unless the queue overflows; camera events are dropped when their queue is
/// full so a controller that stops reading can't grow memory.
const CONTROL_QUEUE: usize = 256;
const EVENT_QUEUE: usize = 64;
/// How long a snapshot upload to Protect may take.
const SNAPSHOT_TIMEOUT: Duration = Duration::from_secs(10);

/// Outbound control messages (the ones that must not be dropped while there
/// is room): replies, pongs and Close.
#[derive(Clone)]
struct Ctrl(mpsc::Sender<Message>);

impl Ctrl {
    fn send(&self, m: Message) -> Result<()> {
        self.0
            .try_send(m)
            .map_err(|_| anyhow::anyhow!("controller write queue full or closed"))
    }
}

/// What a camera remembers across restarts.
#[derive(Default, Clone, Debug)]
pub struct State {
    /// The token we answered paramAgreement with at adoption; Protect stores it
    /// as the camera's authToken.
    pub auth_token: Option<String>,
    /// Set once Protect has treated us as adopted (sent ChangeVideoSettings).
    pub adopted: bool,
    /// Firmware version from a faked update (see UpdateFirmwareRequest).
    pub fw_version: Option<String>,
    /// Console address learned at adoption (when --host isn't given).
    pub host: Option<String>,
    /// Protect's recording settings (`sd::NVR_KEYS`): it sends `{}` when it
    /// syncs them, so the bridge keeps what it last asked for.
    pub nvr: Value,
    /// The MAC the camera first ran with: its identity in Protect, used on
    /// every later start (`resolve_mac`).
    pub mac: Option<String>,
    path: String,
}

impl State {
    pub fn load(path: &str) -> State {
        let Ok(text) = std::fs::read_to_string(path) else {
            return State {
                path: path.to_string(),
                ..State::default()
            };
        };
        let v: Value = serde_json::from_str(&text).unwrap_or(Value::Null);
        State {
            auth_token: v["authToken"].as_str().map(String::from),
            adopted: v["adopted"].as_bool().unwrap_or(false),
            fw_version: v["fwVersion"].as_str().map(String::from),
            host: v["host"].as_str().map(String::from),
            nvr: v["nvr"].clone(),
            mac: v["mac"].as_str().map(String::from),
            path: path.to_string(),
        }
    }

    pub fn save(&self) {
        let v = json!({
            "authToken": self.auth_token, "adopted": self.adopted, "fwVersion": self.fw_version,
            "host": self.host, "nvr": self.nvr, "mac": self.mac,
        });
        // Atomic: the file holds the camera's identity (MAC, adoption).
        let text = serde_json::to_string_pretty(&v).unwrap();
        let path = std::path::Path::new(&self.path);
        if let Err(e) = crate::fsutil::write_private_atomic(path, text.as_bytes()) {
            tracing::warn!(path = %self.path, "saving state failed: {e}");
        }
    }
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

/// Upload a JPEG to a controller snapshot URI (multipart, field "payload").
async fn upload_snapshot(
    client: &reqwest::Client,
    uri: &str,
    jpeg: Vec<u8>,
    form_fields: &Value,
) -> Result<()> {
    let part = reqwest::multipart::Part::bytes(jpeg)
        .file_name("snap.jpg")
        .mime_str("image/jpeg")?;
    let mut form = reqwest::multipart::Form::new().part("payload", part);
    if let Some(obj) = form_fields.as_object() {
        for (k, v) in obj {
            if let Some(s) = v.as_str() {
                form = form.text(k.clone(), s.to_string());
            }
        }
    }
    client
        .post(uri)
        .multipart(form)
        .timeout(SNAPSHOT_TIMEOUT)
        .send()
        .await?
        .error_for_status()?;
    Ok(())
}

/// Decide how to answer an inbound controller request (the ones session()
/// doesn't handle itself).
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
fn handle<C: Camera>(
    cam: &C,
    settings: &settings::Settings,
    func: &str,
    id: u64,
    response_expected: bool,
    msg: &Value,
) -> Option<Value> {
    match func {
        "ubnt_avclient_time" => Some(envelope(
            "ubnt_avclient_time",
            id,
            json!({ "utcTime": now_ms() }),
        )),
        // ubnt_avclient_paramAgreement is handled in session() (needs token+features).
        // NetworkStatus and Reboot are handled in session() (need our address,
        // close the session).
        // ChangeVideoSettings is handled in session() (it starts the streams).
        "ChangeIspSettings" => Some(envelope(
            func,
            id,
            settings.isp_reply(isp_payload(), &cam.image(), &msg["payload"]),
        )),
        "ResetIspSettings" => Some(envelope(func, id, isp_payload())),
        "ubnt_avclient_hello" => None, // controller's hello-ack; nothing to send
        _ => {
            // Unknown request. A Change*Settings reply carries the settings the
            // camera now has (Protect stores e.g. the ChangeTalkbackSettings reply
            // as the camera's talkbackSettings), so echo the payload; else ack.
            if response_expected {
                let payload = if func.starts_with("Change") {
                    msg.get("payload").cloned().unwrap_or(json!({}))
                } else {
                    json!({})
                };
                Some(envelope(func, id, payload))
            } else {
                None
            }
        }
    }
}

/// Open the camera WebSocket the way a real UniFi camera does, including
/// `Sec-WebSocket-Protocol: secure_transfer`. Protect's device service (ds)
/// classifies the connection by that subprotocol; without it the connection is
/// "unknown" and ds passes events on unparsed, so Protect drops them. ds doesn't
/// echo the subprotocol back, and tungstenite's client handshake rejects that,
/// so we do the HTTP upgrade ourselves and hand tungstenite the open stream.
async fn connect_ws(
    args: &Device,
    state: &State,
    pem: &[u8],
) -> Result<(
    tokio_tungstenite::WebSocketStream<tokio_rustls::client::TlsStream<TcpStream>>,
    Ipv4Addr,
)> {
    let (host, port) = console_addr(args.host.as_deref().context("no console address")?);
    let tcp = tokio::time::timeout(
        Duration::from_secs(5),
        TcpStream::connect((host.as_str(), port)),
    )
    .await
    .with_context(|| format!("tcp connect {host}:{port} timed out"))?
    .with_context(|| format!("tcp connect {host}:{port}"))?;
    crate::net::tune_protect_socket(&tcp);
    // The address the console sees us at, unless --ip says otherwise.
    let local = match tcp.local_addr()?.ip() {
        std::net::IpAddr::V4(v4) => v4,
        std::net::IpAddr::V6(v6) => v6.to_ipv4_mapped().unwrap_or(Ipv4Addr::UNSPECIFIED),
    };
    let ip = match &args.ip {
        Some(ip) => ip.parse().unwrap_or(local),
        None => local,
    };
    let tls = tokio_rustls::TlsConnector::from(std::sync::Arc::new(build_tls(pem)?));
    let server_name = rustls::pki_types::ServerName::try_from(host.clone())
        .context("invalid host for TLS SNI")?;
    let mut stream = tokio::time::timeout(Duration::from_secs(5), tls.connect(server_name, tcp))
        .await
        .context("tls handshake timed out")?
        .context("tls handshake")?;

    let mac = args.mac.to_uppercase();
    let device_id = uuid::Uuid::new_v5(
        &uuid::Uuid::NAMESPACE_DNS,
        format!("ringer-device-{mac}").as_bytes(),
    );
    let guid = uuid::Uuid::new_v5(
        &uuid::Uuid::NAMESPACE_DNS,
        format!("ringer-guid-{mac}").as_bytes(),
    );
    let key = tokio_tungstenite::tungstenite::handshake::client::generate_key();
    // Header set as a real camera sends it (ds.log), plus the adoption token.
    // camera-model (sysid in hex) is needed or Protect never pulls video.
    let req = format!(
        "GET /camera/1.0/ws{query} HTTP/1.1\r\n\
         Host: {hostport}\r\n\
         Connection: Upgrade\r\n\
         Upgrade: websocket\r\n\
         Sec-WebSocket-Version: 13\r\n\
         Sec-WebSocket-Key: {key}\r\n\
         Sec-WebSocket-Protocol: secure_transfer\r\n\
         Origin: http://ws_camera_proto_secure_transfer\r\n\
         Pragma: no-cache\r\n\
         Cache-Control: no-cache\r\n\
         adopted: {adopted}\r\n\
         camera-mac: {mac}\r\n\
         camera-model: 0x{sysid:04x}\r\n\
         camera-ip: {ip}\r\n\
         camera-firmware: {fw}\r\n\
         device-id: {device_id}\r\n\
         x-guid: {guid}\r\n\
         \r\n",
        // An adopted camera connects without a token: Protect knows it by its
        // certificate fingerprint (ds.log, real G3 Instant).
        query = match (&args.token, state.adopted) {
            (Some(t), false) => format!("?token={t}"),
            _ => String::new(),
        },
        hostport = match host.contains(':') {
            true => format!("[{host}]:{port}"),
            false => format!("{host}:{port}"),
        },
        adopted = state.adopted,
        sysid = sysid_u32(&args.sysid),
        fw = args.fw_version,
    );
    stream.write_all(req.as_bytes()).await?;

    // Read the response head one byte at a time so no frame bytes are consumed.
    let mut head = Vec::new();
    let mut b = [0u8; 1];
    while !head.ends_with(b"\r\n\r\n") {
        if stream.read(&mut b).await? == 0 {
            anyhow::bail!("connection closed during websocket handshake");
        }
        head.push(b[0]);
        anyhow::ensure!(
            head.len() < 16 * 1024,
            "websocket handshake response too large"
        );
    }
    let head = String::from_utf8_lossy(&head);
    let status = head.lines().next().unwrap_or("").to_string();
    if !status.contains(" 101 ") {
        anyhow::bail!("websocket upgrade refused: {status} (403 = bad/expired token)");
    }
    tracing::info!(%status, %ip, "connected (secure_transfer)");
    let ws = tokio_tungstenite::WebSocketStream::from_raw_socket(
        stream,
        tokio_tungstenite::tungstenite::protocol::Role::Client,
        Some(ws_config()),
    )
    .await;
    Ok((ws, ip))
}

/// Largest message taken from Protect. Its longest seen (7.4.114) is ~3 KB;
/// tungstenite's own limit, 64 MB, is more than the camera has free.
const MAX_WS_MESSAGE: usize = 1024 * 1024;

fn ws_config() -> tokio_tungstenite::tungstenite::protocol::WebSocketConfig {
    tokio_tungstenite::tungstenite::protocol::WebSocketConfig::default()
        // Allocated up front; the default is 128 KB.
        .read_buffer_size(4096)
        .max_message_size(Some(MAX_WS_MESSAGE))
        .max_frame_size(Some(MAX_WS_MESSAGE))
}

/// Clears the session's event sender and aborts its writer task on every
/// exit path from [`session`], including errors.
struct SessionCleanup<'a> {
    events: &'a events::Events,
    writer: tokio::task::JoinHandle<()>,
    flags: tokio::task::JoinHandle<()>,
}

impl Drop for SessionCleanup<'_> {
    fn drop(&mut self) {
        self.events.set_session(None);
        self.writer.abort();
        self.flags.abort();
    }
}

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
    pub snapshots: Arc<tokio::sync::Semaphore>,
}

/// One session: connect, adopt or rejoin, and serve the controller until it
/// drops us.
pub async fn session<C: Camera>(
    shared: &Shared<C>,
    dev: &Device,
    state: &mut State,
    listener: &mut Option<adopt::Listener>,
) -> Result<()> {
    let Shared {
        cam,
        pem,
        http,
        events,
        settings,
        video,
        talkback,
        snapshots,
    } = shared;
    let host = dev.host.as_deref().unwrap_or_default();
    tracing::info!(host, mac = %dev.mac, model = %dev.sysid, "connecting");
    tracing::info!(adopted = state.adopted, fw = %dev.fw_version, "state");
    let (ws, ip) = connect_ws(dev, state, pem).await?;
    // From here on, the address we report is the one we connected from.
    let args = &Device {
        ip: Some(ip.to_string()),
        ..dev.clone()
    };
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
    let mut sd_watch = cam.sd_card_watch();
    let caps = cam.capabilities();

    let (mut write, mut read) = ws.split();
    // All outbound frames go through bounded queues so a controller that stops
    // reading can't grow memory: control messages on one, camera events on
    // another (events are dropped when full). The read loop and the event
    // tasks send; this writer task owns the sink.
    let (ctrl_tx, mut ctrl_rx) = mpsc::channel::<Message>(CONTROL_QUEUE);
    let (evt_tx, mut evt_rx) = mpsc::channel::<Message>(EVENT_QUEUE);
    let ctrl = Ctrl(ctrl_tx);
    let session_tx = events::SessionTx::new(evt_tx, ctrl.0.clone());
    let last_rx = Arc::new(AtomicU64::new(now_ms()));
    let last_rx_w = last_rx.clone();
    let (died_tx, mut died_rx) = oneshot::channel::<()>();
    let mut ping = tokio::time::interval_at(
        tokio::time::Instant::now() + WS_PING_INTERVAL,
        WS_PING_INTERVAL,
    );
    ping.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
    let writer = tokio::spawn(async move {
        loop {
            let m = tokio::select! {
                biased;
                _ = ping.tick() => {
                    let now = now_ms();
                    let last = last_rx_w.load(Ordering::Relaxed);
                    if now.saturating_sub(last) >= WS_SILENCE_TIMEOUT.as_millis() as u64 {
                        tracing::warn!(
                            silent_ms = now.saturating_sub(last),
                            "controller silent; reconnecting"
                        );
                        break;
                    }
                    Message::Ping(Default::default())
                }
                Some(m) = ctrl_rx.recv() => m,
                Some(m) = evt_rx.recv() => m,
                else => break,
            };
            // Everything we send Protect, as everything it sends is logged
            // on receipt ("<-").
            match &m {
                Message::Binary(b) => tracing::info!("-> {}", loggable(b)),
                Message::Text(t) => tracing::info!("-> {}", loggable(t.as_bytes())),
                Message::Close(_) => tracing::info!("-> close"),
                Message::Ping(_) => tracing::debug!("-> ping"),
                Message::Pong(_) => tracing::debug!("-> pong"),
                _ => {}
            }
            match tokio::time::timeout(WS_WRITE_TIMEOUT, write.send(m)).await {
                Ok(Ok(())) => {}
                Ok(Err(e)) => {
                    tracing::warn!(err = %e, "controller write failed");
                    break;
                }
                Err(_) => {
                    tracing::warn!("controller write timed out");
                    break;
                }
            }
        }
        let _ = died_tx.send(());
    });

    tracing::info!("-> ubnt_avclient_hello (adoption)");
    let hello = envelope("ubnt_avclient_hello", 0, hello_payload(args, &caps));
    ctrl.send(frame(&hello))?;

    // Events (control endpoint, test timer) go to this session.
    events.set_session(Some(session_tx.clone()));
    // The SD card can be inserted or removed while the session runs. The
    // camera's card state is refreshed over the bus; tell Protect when the
    // advertised feature flags change.
    let flags_cam = cam.clone();
    let flags_tx = ctrl.clone();
    let flags_args = (*args).clone();
    let mut flags_sd = caps.sd_card;
    let flags = tokio::spawn(async move {
        loop {
            if let Some(watch) = sd_watch.as_mut() {
                if watch.changed().await.is_err() {
                    break;
                }
            } else {
                tokio::time::sleep(Duration::from_secs(2)).await;
            }
            let now = flags_cam.sd_card().is_some();
            if now == flags_sd {
                continue;
            }
            flags_sd = now;
            let caps = flags_cam.capabilities();
            let m = envelope(
                "EventFeatureFlagsUpdated",
                0,
                feature_flags(&flags_args, &caps),
            );
            tracing::info!(sd_card = now, "-> EventFeatureFlagsUpdated");
            if flags_tx.send(frame(&m)).is_err() {
                break;
            }
        }
    });
    let _cleanup = SessionCleanup {
        events,
        writer,
        flags,
    };

    // Running video pipelines, keyed by stream (video1/2/3).
    let mut streams: HashMap<String, Running> = HashMap::new();

    // Read loop: answer the controller; handle snapshot uploads out of band.
    loop {
        let incoming = tokio::select! {
            _ = &mut died_rx => {
                tracing::warn!("controller connection lost");
                break;
            }
            incoming = read.next() => incoming,
        };
        let Some(incoming) = incoming else { break };
        last_rx.store(now_ms(), Ordering::Relaxed);
        let incoming = match incoming {
            Ok(m) => m,
            Err(e) => {
                tracing::warn!(err = %e, "controller connection error");
                break;
            }
        };
        let bytes: tokio_tungstenite::tungstenite::Bytes = match incoming {
            Message::Text(t) => t.into(),
            Message::Binary(b) => b,
            Message::Ping(p) => {
                tracing::debug!("<- ping");
                ctrl.send(Message::Pong(p))?;
                continue;
            }
            Message::Pong(_) => {
                tracing::debug!("<- pong");
                continue;
            }
            Message::Close(c) => {
                tracing::warn!(?c, "controller closed connection");
                break;
            }
            _ => continue,
        };
        let raw = String::from_utf8_lossy(&bytes);
        let mut msg: Value = match serde_json::from_slice(&bytes) {
            Ok(v) => v,
            Err(e) => {
                tracing::warn!(len = bytes.len(), err = %e, "<- non-JSON: {:?}", raw);
                continue;
            }
        };
        let func_owned = msg
            .get("functionName")
            .and_then(|v| v.as_str())
            .unwrap_or("?")
            .to_string();
        let func = func_owned.as_str();
        let id = msg["messageId"].as_u64().unwrap_or(0);
        let response_expected = msg["responseExpected"].as_bool().unwrap_or(false);
        let reply = |payload: Value| ctrl.send(frame(&envelope(func, id, payload)));
        tracing::info!(func, "<- {}", loggable(&bytes));

        // Protect's settings to the camera, in the background: the reply
        // below doesn't wait for it.
        settings.submit(func, &msg["payload"]);

        if func == "ChangeOsdSettings" {
            // Redraw: only the test pattern can show it (copied stream-buffer
            // video can't be drawn on; a Reolink would use its own OSD API).
            for key in video.apply_osd_settings(&msg["payload"]) {
                video::restart_stream(&key, &mut streams);
            }
        }

        if func == "ChangeTalkbackSettings" {
            // Audio for two-way talk will arrive on this UDP port; the reply
            // (an echo, in handle()) tells Protect we listen there.
            if let Some(port) = args.talkback_port {
                msg["payload"]["bindPort"] = json!(port);
            }
            let p = &msg["payload"];
            let rate = p["samplingRate"].as_u64().unwrap_or(22050) as u32;
            let ch = p["channels"].as_u64().unwrap_or(1) as u8;
            talkback.set_format(rate, ch);
            if let Some(port) = p["bindPort"].as_u64() {
                talkback.ensure_listener(port as u16, cam.clone());
            }
            tracing::info!(fmt = ?p["typeFmt"], input = ?p["typeIn"], rate, "talkback settings");
        }

        // SD-card requests answer from a task of their own.
        let sd_reply = {
            let (ctrl, func) = (ctrl.clone(), func.to_string());
            move |payload| {
                if response_expected {
                    let _ = ctrl.send(frame(&envelope(&func, id, payload)));
                }
            }
        };
        if sd::handle(cam, http, func, &msg["payload"], sd_reply) {
            continue;
        }

        if func == "ubnt_avclient_paramAgreement" {
            // Protect stores this as the camera's authToken (= the adoption token).
            let auth = state
                .auth_token
                .clone()
                .or_else(|| args.token.clone())
                .unwrap_or_default();
            if state.auth_token.is_none() && !auth.is_empty() {
                state.auth_token = Some(auth.clone());
                state.save();
            }
            reply(json!({ "authToken": auth, "features": feature_flags(args, &caps) }))?;
        } else if func == "GetRequest" {
            // Snapshot request: upload the JPEG to the given URI, then ack.
            let p = &msg["payload"];
            if let Some(uri) = p.get("uri").and_then(|v| v.as_str()) {
                let (client, uri, fields) = (
                    http.clone(),
                    uri.to_string(),
                    p.get("formFields").cloned().unwrap_or(json!({})),
                );
                let what = p
                    .get("what")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_string();
                let cam = cam.clone();
                let filename = p.get("filename").and_then(|v| v.as_str()).unwrap_or("");
                let thumbnail = snapshot::of_detection(&what)
                    .then(|| events.thumbnail(filename))
                    .flatten();
                let last_box = thumbnail
                    .as_ref()
                    .map_or_else(|| events.last_box(), |t| Some(t.coord));
                let kept = thumbnail.and_then(|t| t.jpeg);
                match snapshots.clone().try_acquire_owned() {
                    Ok(permit) => {
                        tokio::spawn(async move {
                            let _permit = permit;
                            let frame = match (kept, snapshot::source_size(&what, last_box)) {
                                (Some(jpeg), _) => Some(jpeg),
                                (None, Some((w, h))) => {
                                    cam.snapshot_sized(w, h).await.map(Arc::new)
                                }
                                (None, None) => cam.snapshot().await.map(Arc::new),
                            };
                            let Some(frame) = frame else {
                                tracing::info!(%what, "no frame for the snapshot; not sent");
                                return;
                            };
                            let jpeg = snapshot::snapshot_for(&what, frame, last_box).await;
                            match upload_snapshot(&client, &uri, jpeg, &fields).await {
                                Ok(_) => tracing::info!(%what, "uploaded snapshot"),
                                Err(e) => tracing::warn!(%what, err = %e, "snapshot upload failed"),
                            }
                        });
                    }
                    Err(_) => {
                        tracing::warn!(%what, "snapshot request dropped: uploads already in flight")
                    }
                }
            }
            if response_expected {
                reply(json!({}))?;
            }
        } else if func == "UpdateFirmwareRequest" {
            // NEVER download or flash anything. Pretend to update: ack, report
            // downloading/updating, "reboot", and come back with the offered
            // version so Protect stops asking.
            let p = &msg["payload"];
            let ver = offered_fw_version(p);
            tracing::warn!(
                ?ver,
                "Protect offered a firmware update; faking it (nothing downloaded)"
            );
            if response_expected {
                reply(json!({}))?;
            }
            if let Some(v) = ver {
                state.fw_version = Some(v);
                state.save();
                let ctrl2 = ctrl.clone();
                tokio::spawn(async move {
                    for st in ["FW_DOWNLOADING", "FW_UPDATING"] {
                        let m = envelope("EventUpdateFirmwareStatus", 0, json!({ "status": st }));
                        let _ = ctrl2.send(frame(&m));
                        tokio::time::sleep(Duration::from_secs(5)).await;
                    }
                    tracing::info!("faked firmware update done; reconnecting as rebooted");
                    let _ = ctrl2.send(Message::Close(None));
                });
            }
        } else if func == "ChangeVideoSettings" {
            if !state.adopted {
                state.adopted = true; // only an adopted camera is asked for video
                state.save();
                tracing::info!("marked adopted; later connections go without the token");
                // Stop answering discovery and free the adoption port (443 is
                // the Reolink web server's on the camera).
                if listener.take().is_some() {
                    tracing::info!("adoption endpoint and discovery stopped");
                }
            }
            // Incremental: the controller sends one stream per message. Act only
            // on the streams this message names; leave the others running.
            if let Some(cfg) = msg
                .get("payload")
                .and_then(|p| p.get("video"))
                .and_then(|v| v.as_object())
            {
                for (key, v) in cfg {
                    let changed = video.apply_video_settings(key, v);
                    match video::video_cmd(v) {
                        // Restart a running stream so the encoder picks it up.
                        VideoCmd::Settings if changed => video::restart_stream(key, &mut streams),
                        VideoCmd::Settings => {}
                        VideoCmd::Stop => {
                            if streams.remove(key).is_some() {
                                tracing::info!(key, "stopping video stream");
                            }
                        }
                        VideoCmd::Start { dests, name }
                            if streams
                                .get(key)
                                .is_some_and(|r| !r.needs_restart(&dests, name.as_deref())) => {}
                        VideoCmd::Start { dests, name } => {
                            // Closed first: both have the same name.
                            if streams.remove(key).is_some() {
                                tracing::info!(
                                    key,
                                    "Protect asked for the stream again; reconnecting it"
                                );
                            }
                            if let Some(r) = Running::start(
                                video.clone(),
                                cam.video(key),
                                &args.mac,
                                key,
                                dests,
                                name,
                            ) {
                                streams.insert(key.clone(), r);
                            }
                        }
                    }
                }
            }
            if response_expected {
                reply(video.video_payload(&streams, settings.mic_volume()))?;
            }
        } else if func == "ChangeNvrSettings" {
            let req = &msg["payload"];
            let answer = sd::change_nvr_settings_reply(req, &state.nvr);
            let nvr = sd::saved_nvr(&answer);
            if nvr != state.nvr {
                state.nvr = nvr;
                state.save();
            }
            if response_expected {
                reply(answer)?;
            }
            let settings = sd::nvr_settings(req);
            let cam = cam.clone();
            tokio::spawn(async move {
                if let Err(e) = cam.set_recording(settings).await {
                    tracing::warn!(err = %e, "applying recording settings failed");
                }
            });
        } else if func == "NetworkStatus" {
            reply(sysinfo::network_status(ip))?;
        } else if func == "Reboot" {
            // Restart in Protect: reboot the camera (the bridge comes back with
            // it), or reconnect as if rebooted.
            if response_expected {
                reply(json!({}))?;
            }
            tracing::warn!("Protect asked for a reboot");
            if let Err(e) = cam.reboot().await {
                tracing::warn!("reboot: {e:#}; reconnecting instead");
            }
            let _ = ctrl.send(Message::Close(None));
        } else if let Some(r) = handle(&**cam, settings, func, id, response_expected, &msg) {
            ctrl.send(frame(&r))?;
        }
    }
    let dropped = session_tx.dropped();
    if dropped > 0 {
        tracing::warn!(dropped, "dropped camera events for a stalled controller");
    }
    drop(streams); // stops them
    Ok(())
}

/// Start the discovery and adoption endpoint. Retries the bind while 443 is
/// still in use (a bridge that is restarting, its old process not yet gone).
pub async fn start_listener(dev: &Device, pem: &[u8]) -> Result<adopt::Listener> {
    let mut tries = 0;
    loop {
        match adopt::Listener::start(dev.identity()?, dev.discovery_port, pem).await {
            Err(e)
                if tries < 15
                    && e.chain().any(|c| {
                        c.downcast_ref::<std::io::Error>()
                            .is_some_and(|io| io.kind() == std::io::ErrorKind::AddrInUse)
                    }) =>
            {
                tries += 1;
                tracing::warn!("{e:#}; retrying in 2 s");
                tokio::time::sleep(Duration::from_secs(2)).await;
            }
            r => return r,
        }
    }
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

    #[tokio::test]
    async fn oversized_messages_are_refused() {
        use super::{ws_config, MAX_WS_MESSAGE};
        use futures_util::{SinkExt, StreamExt};
        use tokio_tungstenite::{
            tungstenite::{protocol::Role, Message},
            WebSocketStream,
        };
        for (len, fits) in [(MAX_WS_MESSAGE, true), (MAX_WS_MESSAGE + 1, false)] {
            let (a, b) = tokio::io::duplex(64 * 1024);
            let mut protect = WebSocketStream::from_raw_socket(a, Role::Server, None).await;
            let mut camera =
                WebSocketStream::from_raw_socket(b, Role::Client, Some(ws_config())).await;
            let send = tokio::spawn(async move {
                let _ = protect.send(Message::Binary(vec![0; len].into())).await;
            });
            assert_eq!(camera.next().await.unwrap().is_ok(), fits, "{len} bytes");
            drop(camera);
            send.await.unwrap();
        }
    }
}
