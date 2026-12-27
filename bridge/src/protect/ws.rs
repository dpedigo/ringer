//! The WebSocket to Protect: the connection, and the task that writes to it.
//!
//! The bridge pings Protect every 5 s and reconnects after 20 s without
//! anything from it. Protect answers every ping, pings the camera about every
//! 15 s, and sends something at least every 10 s during a session.

use super::hello::{console_addr, Device};
use super::msg::{envelope, frame, loggable};
use super::tls::build_tls;
use anyhow::{Context, Result};
use futures_util::stream::SplitSink;
use futures_util::SinkExt;
use serde_json::Value;
use std::net::Ipv4Addr;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tokio::io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt};
use tokio::net::TcpStream;
use tokio::sync::mpsc;
use tokio::time::Instant;
use tokio_tungstenite::tungstenite::protocol::{Role, WebSocketConfig};
use tokio_tungstenite::tungstenite::Message;
use tokio_tungstenite::WebSocketStream;

pub type Ws = WebSocketStream<tokio_rustls::client::TlsStream<TcpStream>>;

/// How long one WebSocket write may block before the controller is taken as
/// stalled.
const WS_WRITE_TIMEOUT: Duration = Duration::from_secs(15);
/// How often to ping Protect when nothing else is sent.
const WS_PING_INTERVAL: Duration = Duration::from_secs(5);
/// No message or pong from Protect for this long: the session is dead.
const WS_SILENCE_TIMEOUT: Duration = Duration::from_secs(20);
/// Outbound queue lengths ([`SessionTx`]).
pub const CONTROL_QUEUE: usize = 256;
pub const EVENT_QUEUE: usize = 64;

/// Replies and Close: kept while there is room.
#[derive(Clone)]
pub struct Ctrl(pub(super) mpsc::Sender<Message>);

impl Ctrl {
    pub fn send(&self, m: Message) -> Result<()> {
        self.0
            .try_send(m)
            .map_err(|_| anyhow::anyhow!("controller write queue full or closed"))
    }

    /// Queue a message that isn't a reply.
    pub fn message(&self, func: &str, payload: Value) -> Result<()> {
        self.send(frame(&envelope(func, 0, payload)))
    }
}

/// The live session's outbound queue. Control messages (replies,
/// close) are kept; camera events have their own bounded queue and are
/// dropped (with a counter) when it fills, so a controller that stops reading
/// can't grow the bridge's memory.
#[derive(Clone)]
pub struct SessionTx {
    events: mpsc::Sender<Message>,
    control: Ctrl,
    dropped: Arc<AtomicU64>,
}

impl SessionTx {
    pub fn new(events: mpsc::Sender<Message>, control: Ctrl) -> Self {
        SessionTx {
            events,
            control,
            dropped: Arc::new(AtomicU64::new(0)),
        }
    }

    /// Queue a camera event; false if the session is gone. When the queue is
    /// full the event is dropped and counted.
    pub fn send_event(&self, m: Message) -> bool {
        match self.events.try_send(m) {
            Ok(()) => true,
            Err(mpsc::error::TrySendError::Full(_)) => {
                let n = self.dropped.fetch_add(1, Ordering::Relaxed) + 1;
                if n == 1 || n.is_multiple_of(100) {
                    tracing::warn!(
                        dropped = n,
                        "controller not reading: dropping camera events"
                    );
                }
                true
            }
            Err(mpsc::error::TrySendError::Closed(_)) => false,
        }
    }

    /// Queue a clean WebSocket close.
    pub fn close(&self) -> Result<()> {
        self.control.send(Message::Close(None))
    }

    pub fn dropped(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }

    #[cfg(test)]
    pub fn test_pair(capacity: usize) -> (Self, mpsc::Receiver<Message>) {
        let (tx, rx) = mpsc::channel(capacity);
        (SessionTx::new(tx.clone(), Ctrl(tx)), rx)
    }
}

/// Open the camera WebSocket the way a real UniFi camera does, including
/// `Sec-WebSocket-Protocol: secure_transfer`. Protect's device service (ds)
/// classifies the connection by that subprotocol; without it the connection is
/// "unknown" and ds passes events on unparsed, so Protect drops them. ds doesn't
/// echo the subprotocol back, and tungstenite's client handshake rejects that,
/// so we do the HTTP upgrade ourselves and hand tungstenite the open stream.
pub async fn connect(dev: &Device, adopted: bool, pem: &[u8]) -> Result<(Ws, Ipv4Addr)> {
    let (host, port) = console_addr(dev.host.as_deref().context("no console address")?);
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
    let ip = dev.ip.unwrap_or(local);
    let tls = tokio_rustls::TlsConnector::from(Arc::new(build_tls(pem)?));
    let server_name = rustls::pki_types::ServerName::try_from(host.clone())
        .context("invalid host for TLS SNI")?;
    let mut stream = tokio::time::timeout(Duration::from_secs(5), tls.connect(server_name, tcp))
        .await
        .context("tls handshake timed out")?
        .context("tls handshake")?;

    let mac = &dev.mac;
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
         camera-model: {model}\r\n\
         camera-ip: {ip}\r\n\
         camera-firmware: {fw}\r\n\
         device-id: {device_id}\r\n\
         x-guid: {guid}\r\n\
         \r\n",
        // An adopted camera connects without a token: Protect knows it by its
        // certificate fingerprint (ds.log, real G3 Instant).
        query = match (&dev.token, adopted) {
            (Some(t), false) => format!("?token={t}"),
            _ => String::new(),
        },
        hostport = match host.contains(':') {
            true => format!("[{host}]:{port}"),
            false => format!("{host}:{port}"),
        },
        model = dev.model.sysid_hex(),
        fw = dev.fw_version,
    );
    let status = upgrade(&mut stream, &req).await?;
    tracing::info!(%status, %ip, "connected (secure_transfer)");
    let ws = WebSocketStream::from_raw_socket(stream, Role::Client, Some(ws_config())).await;
    Ok((ws, ip))
}

/// How long Protect may take to answer the upgrade. One that is starting can
/// accept TLS and then say nothing.
const UPGRADE_TIMEOUT: Duration = Duration::from_secs(10);

/// Send the upgrade request and read the answer; its status line if Protect
/// took it.
async fn upgrade(stream: &mut (impl AsyncRead + AsyncWrite + Unpin), req: &str) -> Result<String> {
    let head = tokio::time::timeout(UPGRADE_TIMEOUT, async {
        stream.write_all(req.as_bytes()).await?;
        // Read the response head one byte at a time so no frame bytes are consumed.
        let mut head = Vec::new();
        while !head.ends_with(b"\r\n\r\n") {
            let mut b = [0u8; 1];
            if stream.read(&mut b).await? == 0 {
                anyhow::bail!("connection closed during websocket handshake");
            }
            head.push(b[0]);
            anyhow::ensure!(
                head.len() < 16 * 1024,
                "websocket handshake response too large"
            );
        }
        Ok(head)
    })
    .await
    .context("websocket upgrade timed out")??;
    let head = String::from_utf8_lossy(&head);
    let status = head.lines().next().unwrap_or("").to_string();
    if !status.contains(" 101 ") {
        anyhow::bail!("websocket upgrade refused: {status} (403 = bad/expired token)");
    }
    Ok(status)
}

/// Largest message taken from Protect. Its longest seen (7.4.114) is ~3 KB;
/// tungstenite's own limit, 64 MB, is more than the camera has free.
const MAX_WS_MESSAGE: usize = 1024 * 1024;

fn ws_config() -> WebSocketConfig {
    WebSocketConfig::default()
        // Allocated up front; the default is 128 KB.
        .read_buffer_size(4096)
        .max_message_size(Some(MAX_WS_MESSAGE))
        .max_frame_size(Some(MAX_WS_MESSAGE))
}

/// Write what the queues hold to Protect, and ping it, until the connection
/// fails or Protect has been silent for [`WS_SILENCE_TIMEOUT`]. `last_rx` is
/// when it last sent something.
pub async fn write_loop(
    mut sink: SplitSink<Ws, Message>,
    mut control: mpsc::Receiver<Message>,
    mut events: mpsc::Receiver<Message>,
    last_rx: Arc<Mutex<Instant>>,
) {
    let mut ping = tokio::time::interval_at(Instant::now() + WS_PING_INTERVAL, WS_PING_INTERVAL);
    ping.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
    loop {
        let m = tokio::select! {
            biased;
            _ = ping.tick() => {
                let silent = last_rx.lock().unwrap().elapsed();
                if silent >= WS_SILENCE_TIMEOUT {
                    tracing::warn!(
                        silent_ms = silent.as_millis() as u64,
                        "controller silent; reconnecting"
                    );
                    return;
                }
                Message::Ping(Default::default())
            }
            Some(m) = control.recv() => m,
            Some(m) = events.recv() => m,
            else => return,
        };
        match &m {
            Message::Binary(b) => tracing::info!("-> {}", loggable(b)),
            Message::Close(_) => tracing::info!("-> close"),
            Message::Ping(_) => tracing::debug!("-> ping"),
            _ => {}
        }
        match tokio::time::timeout(WS_WRITE_TIMEOUT, sink.send(m)).await {
            Ok(Ok(())) => {}
            Ok(Err(e)) => {
                tracing::warn!(err = %e, "controller write failed");
                return;
            }
            Err(_) => {
                tracing::warn!("controller write timed out");
                return;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test(start_paused = true)]
    async fn upgrade_answers() {
        for (answer, taken) in [
            ("HTTP/1.1 101 Switching Protocols\r\n\r\n", true),
            ("HTTP/1.1 403 Forbidden\r\n\r\n", false),
            ("HTTP/1.1 101 Switch", false),
        ] {
            let (mut protect, mut camera) = tokio::io::duplex(1024);
            protect.write_all(answer.as_bytes()).await.unwrap();
            protect.shutdown().await.unwrap();
            let r = upgrade(&mut camera, "GET / HTTP/1.1\r\n\r\n").await;
            assert_eq!(r.is_ok(), taken, "{answer:?}: {r:?}");
        }
        let (_silent, mut camera) = tokio::io::duplex(1024);
        let r = upgrade(&mut camera, "GET / HTTP/1.1\r\n\r\n").await;
        assert!(r.unwrap_err().to_string().contains("timed out"));
    }

    #[tokio::test]
    async fn oversized_messages_are_refused() {
        use futures_util::StreamExt;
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
