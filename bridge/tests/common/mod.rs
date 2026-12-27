//! Shared helpers for the integration tests: the fake Protect (TLS listener,
//! WebSocket connection, discovery/adoption helpers) and the fake camera.

#![allow(dead_code)]

use futures_util::{SinkExt, StreamExt};
use ringer::camera::settings::Change;
use ringer::camera::{Camera, Capabilities, Event, TalkSink};
use ringer::media::sink::Target;
use ringer::protect::tls;
use rustls::client::danger::HandshakeSignatureValid;
use rustls::pki_types::{CertificateDer, UnixTime};
use rustls::server::danger::{ClientCertVerified, ClientCertVerifier};
use rustls::{DigitallySignedStruct, DistinguishedName, SignatureScheme};
use serde_json::{json, Value};
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tokio::io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt};
use tokio::net::{TcpListener, UdpSocket};
use tokio::sync::{mpsc, oneshot};
use tokio_tungstenite::tungstenite::handshake::server::{Request, Response};
use tokio_tungstenite::tungstenite::Message;

pub mod api;
pub mod emulator;

/// Say that a test can't run here for lack of `why`; the caller returns, and
/// the test passes. With `RINGER_TEST_STRICT` set it fails.
pub fn skip(why: &str) {
    assert!(
        std::env::var_os("RINGER_TEST_STRICT").is_none(),
        "can't run: {why}"
    );
    eprintln!("skipped: {why}");
}

/// What a tag has besides its body: header, PreviousTagSize, extended-FLV block.
pub const FLV_TAG_OVERHEAD: usize = 11 + 4 + 16;

/// Whether a video tag's body is an H.264 keyframe.
pub fn is_keyframe(body: &[u8]) -> bool {
    body.len() >= 2 && body[0] >> 4 == 1 && body[1] == 1
}

/// The tags of an extended-FLV byte stream (type, body), starting at the FLV
/// header or at a tag; a cut-off last one is left out.
pub fn flv_tags(mut b: &[u8]) -> Vec<(u8, &[u8])> {
    if b.starts_with(b"FLV") {
        b = b.get(13..).unwrap_or_default(); // FLV header + PreviousTagSize0
    }
    let mut out = Vec::new();
    while b.len() >= 11 {
        let size = u32::from_be_bytes([0, b[1], b[2], b[3]]) as usize;
        let end = size + FLV_TAG_OVERHEAD;
        if b.len() < end {
            break;
        }
        out.push((b[0], &b[11..11 + size]));
        b = &b[end..];
    }
    out
}

/// The bodies of the tags of type `want`.
pub fn flv_bodies(data: &[u8], want: u8) -> Vec<&[u8]> {
    let tags = flv_tags(data).into_iter();
    tags.filter(|t| t.0 == want).map(|t| t.1).collect()
}

/// A 16 kHz mono AAC-LC ADTS frame (256 bytes) with `marker` at the start of
/// its raw payload, as `device` writes into the stream buffer.
pub fn adts_frame(marker: &[u8]) -> Vec<u8> {
    let mut frame = vec![0u8; 256];
    frame[..7].copy_from_slice(&[0xff, 0xf9, 0x60, 0x40, 0x20, 0x02, 0x00]);
    frame[7..7 + marker.len()].copy_from_slice(marker);
    frame
}

/// What [`spawn_media_drain`] received.
#[derive(Default)]
pub struct MediaCounts {
    pub video: AtomicU64,
    pub keyframes: AtomicU64,
    pub audio: AtomicU64,
    pub bytes: AtomicU64,
    pub connections: AtomicU64,
}

/// Accept stream connections and count complete extended-FLV video/keyframe
/// and audio tags, across reconnects.
pub fn spawn_media_drain(listener: TcpListener) -> Arc<MediaCounts> {
    let counts = Arc::new(MediaCounts::default());
    let c2 = counts.clone();
    tokio::spawn(async move {
        loop {
            let Ok((mut sock, _)) = listener.accept().await else {
                break;
            };
            let c = c2.clone();
            c.connections.fetch_add(1, Ordering::Relaxed);
            tokio::spawn(async move {
                let mut buf = [0u8; 16384];
                let mut pending = Vec::new();
                let mut started = false;
                loop {
                    let n = match sock.read(&mut buf).await {
                        Ok(0) | Err(_) => break,
                        Ok(n) => n,
                    };
                    c.bytes.fetch_add(n as u64, Ordering::Relaxed);
                    pending.extend_from_slice(&buf[..n]);
                    if !started {
                        if pending.len() < 13 {
                            continue;
                        }
                        assert_eq!(&pending[..3], b"FLV", "media stream is not FLV");
                        pending.drain(..13);
                        started = true;
                    }
                    let mut used = 0;
                    for (kind, body) in flv_tags(&pending) {
                        used += body.len() + FLV_TAG_OVERHEAD;
                        if kind == 9 {
                            c.video.fetch_add(1, Ordering::Relaxed);
                            if is_keyframe(body) {
                                c.keyframes.fetch_add(1, Ordering::Relaxed);
                            }
                        } else if kind == 8 {
                            c.audio.fetch_add(1, Ordering::Relaxed);
                        }
                    }
                    pending.drain(..used);
                }
            });
        }
    });
    counts
}

/// A thread feeding a stream buffer, stopped on drop.
pub struct FeedGuard {
    stop: Arc<AtomicBool>,
    join: Option<std::thread::JoinHandle<()>>,
}

impl FeedGuard {
    /// `feed` runs until its flag is set.
    pub fn spawn(feed: impl FnOnce(&AtomicBool) + Send + 'static) -> FeedGuard {
        let stop = Arc::new(AtomicBool::new(false));
        let stopped = stop.clone();
        let join = Some(std::thread::spawn(move || feed(&stopped)));
        FeedGuard { stop, join }
    }
}

impl Drop for FeedGuard {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}

/// The repository root (the bridge's parent directory).
pub fn repo_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .to_path_buf()
}

/// Where `tool` is on PATH.
pub fn which(tool: &str) -> Option<PathBuf> {
    let path = std::env::var_os("PATH")?;
    std::env::split_paths(&path)
        .map(|d| d.join(tool))
        .find(|p| p.is_file())
}

pub fn on_path(tool: &str) -> bool {
    which(tool).is_some()
}

/// Whether there is an engine for the firmware scripts' containers.
pub fn has_container_engine() -> bool {
    on_path("podman") || on_path("docker")
}

/// The last `n` lines of `s`, in order, for a failure message.
pub fn tail(s: &str, n: usize) -> String {
    let lines: Vec<&str> = s.lines().collect();
    lines[lines.len().saturating_sub(n)..].join("\n")
}

pub const MAC: &str = "AABBCCDDEE7E";
pub const TOKEN: &str = "fake-protect-adoption-token";
/// How long any one step may take: most take milliseconds, but not in an
/// emulated camera.
pub const STEP: Duration = Duration::from_secs(30);

pub fn fixture(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures")
        .join(name)
}

pub async fn step<F: std::future::Future>(what: &str, f: F) -> F::Output {
    tokio::time::timeout(STEP, f)
        .await
        .unwrap_or_else(|_| panic!("timed out: {what}"))
}

/// Accepts any client certificate, as Protect does before it pins one; the
/// handshake signature is still checked.
#[derive(Debug)]
struct AnyClient;

impl ClientCertVerifier for AnyClient {
    fn root_hint_subjects(&self) -> &[DistinguishedName] {
        &[]
    }
    fn verify_client_cert(
        &self,
        _end: &CertificateDer,
        _inter: &[CertificateDer],
        _now: UnixTime,
    ) -> Result<ClientCertVerified, rustls::Error> {
        Ok(ClientCertVerified::assertion())
    }
    fn verify_tls12_signature(
        &self,
        m: &[u8],
        c: &CertificateDer,
        d: &DigitallySignedStruct,
    ) -> Result<HandshakeSignatureValid, rustls::Error> {
        let algs = tls::ring_provider().signature_verification_algorithms;
        rustls::crypto::verify_tls12_signature(m, c, d, &algs)
    }
    fn verify_tls13_signature(
        &self,
        m: &[u8],
        c: &CertificateDer,
        d: &DigitallySignedStruct,
    ) -> Result<HandshakeSignatureValid, rustls::Error> {
        let algs = tls::ring_provider().signature_verification_algorithms;
        rustls::crypto::verify_tls13_signature(m, c, d, &algs)
    }
    fn supported_verify_schemes(&self) -> Vec<SignatureScheme> {
        tls::ring_provider()
            .signature_verification_algorithms
            .supported_schemes()
    }
}

/// Protect's side of TLS, which asks for the camera's certificate.
pub fn tls_acceptor() -> tokio_rustls::TlsAcceptor {
    let pem = std::fs::read(fixture("test-protect.pem")).unwrap();
    let (certs, key) = tls::load_identity(&pem).unwrap();
    let cfg = rustls::ServerConfig::builder_with_provider(Arc::new(tls::ring_provider()))
        .with_safe_default_protocol_versions()
        .unwrap()
        .with_client_cert_verifier(Arc::new(AnyClient))
        .with_single_cert(certs, key)
        .unwrap();
    Arc::new(cfg).into()
}

/// An HTTP request from the camera.
pub struct Upload {
    pub path: String,
    pub headers: String,
    pub body: Vec<u8>,
}

pub async fn read_http_request(stream: &mut (impl AsyncRead + AsyncWrite + Unpin)) -> Upload {
    let mut buf = Vec::new();
    let mut tmp = [0u8; 4096];
    let header_end = loop {
        if let Some(pos) = buf.windows(4).position(|w| w == b"\r\n\r\n") {
            break pos;
        }
        assert!(buf.len() < 64 * 1024, "request head too large");
        let n = stream.read(&mut tmp).await.unwrap();
        assert!(n > 0, "connection closed before the end of the headers");
        buf.extend_from_slice(&tmp[..n]);
    };
    let headers = String::from_utf8_lossy(&buf[..header_end]).into_owned();
    let path = headers.split_whitespace().nth(1).unwrap().to_string();
    let header = |name: &str| {
        let lines = headers.lines().filter_map(|l| l.split_once(':'));
        let mut values = lines.filter(|(k, _)| k.eq_ignore_ascii_case(name));
        values.next().map(|(_, v)| v.trim())
    };
    let len = header("content-length").map_or(0, |v| v.parse().unwrap());
    if header("expect").is_some_and(|v| v.eq_ignore_ascii_case("100-continue")) {
        let go = b"HTTP/1.1 100 Continue\r\n\r\n";
        stream.write_all(go).await.unwrap();
    }
    let mut body = buf[header_end + 4..].to_vec();
    while body.len() < len {
        let n = stream.read(&mut tmp).await.unwrap();
        assert!(n > 0, "connection closed before the end of the body");
        body.extend_from_slice(&tmp[..n]);
    }
    body.truncate(len);
    Upload {
        path,
        headers,
        body,
    }
}

/// A tracing writer that keeps the formatted log in memory, for checking what
/// the bridge logs.
#[derive(Clone)]
struct LogWriter(Arc<Mutex<Vec<u8>>>);

impl std::io::Write for LogWriter {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        self.0.lock().unwrap().extend_from_slice(buf);
        Ok(buf.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

impl<'a> tracing_subscriber::fmt::MakeWriter<'a> for LogWriter {
    type Writer = LogWriter;
    fn make_writer(&'a self) -> Self::Writer {
        self.clone()
    }
}

/// Keep the log of this thread, from `level` up, until the guard is dropped.
pub fn capture_log(
    level: tracing::Level,
) -> (Arc<Mutex<Vec<u8>>>, tracing::subscriber::DefaultGuard) {
    let log = Arc::new(Mutex::new(Vec::new()));
    let subscriber = tracing_subscriber::fmt()
        .with_max_level(level)
        .with_ansi(false)
        .with_writer(LogWriter(log.clone()))
        .finish();
    (log, tracing::subscriber::set_default(subscriber))
}

/// `dir`, made empty.
pub fn fresh_dir(dir: PathBuf) -> PathBuf {
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

/// An empty directory for the test `name`.
pub fn test_dir(name: &str) -> PathBuf {
    fresh_dir(PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(name))
}

/// A camera without a camera: it has `caps`, records the settings it is asked
/// to apply, and the test fires its events.
#[derive(Default)]
pub struct FakeCam {
    pub caps: Capabilities,
    pub applied: Option<mpsc::UnboundedSender<Change>>,
    /// Where its events go, once started.
    pub events: Arc<Mutex<Option<mpsc::UnboundedSender<Event>>>>,
}

impl Camera for FakeCam {
    fn capabilities(&self) -> Capabilities {
        self.caps.clone()
    }
    fn start(&self, events: mpsc::UnboundedSender<Event>) {
        *self.events.lock().unwrap() = Some(events);
    }
    async fn stream(&self, _to: &Target) -> anyhow::Result<()> {
        anyhow::bail!("a fake camera has no video")
    }
    async fn snapshot(&self) -> Option<Vec<u8>> {
        None
    }
    async fn reboot(&self) -> anyhow::Result<()> {
        anyhow::bail!("a fake camera doesn't reboot")
    }
    fn talk(&self) -> Option<Box<dyn TalkSink>> {
        None
    }
    async fn apply(&self, change: Change) -> anyhow::Result<()> {
        if let Some(applied) = &self.applied {
            applied.send(change).ok();
        }
        Ok(())
    }
}

/// The bridge with its state in `dir`, listening on free ports; `extra` are
/// more arguments.
pub async fn bridge(dir: &Path, preset: &str, extra: &[&str]) -> ringer::Bridge {
    let (cert, state) = (fixture("test-camera.pem"), dir.join("state.json"));
    let mut args = vec!["ringer", "--mac", MAC, "--preset", preset];
    args.extend(["--cert", cert.to_str().unwrap()]);
    args.extend(["--state", state.to_str().unwrap()]);
    args.extend(extra);
    let args = <ringer::Args as clap::Parser>::try_parse_from(args).unwrap();
    let mut bridge =
        ringer::Bridge::resolve(args, ringer::config::FileSettings::default(), None).unwrap();
    bridge.dev.adopt_port = free_tcp_port().await;
    bridge.dev.discovery_port = free_udp_port().await;
    bridge
}

/// Protect's camera port.
pub struct FakeProtect {
    tcp: TcpListener,
    tls: tokio_rustls::TlsAcceptor,
}

impl FakeProtect {
    pub async fn bind() -> FakeProtect {
        FakeProtect::bind_on(0).await
    }

    /// Bind to a chosen port (0 for a free one); used to come back on the same
    /// port after going away.
    pub async fn bind_on(port: u16) -> FakeProtect {
        let _ = tls::ring_provider().install_default();
        FakeProtect {
            tcp: TcpListener::bind(("127.0.0.1", port)).await.unwrap(),
            tls: tls_acceptor(),
        }
    }

    pub fn port(&self) -> u16 {
        self.tcp.local_addr().unwrap().port()
    }

    /// Its address, as `--host` and Adopt take it.
    pub fn console(&self) -> String {
        format!("127.0.0.1:{}", self.port())
    }

    /// The camera's next connection, upgraded.
    pub async fn accept(&self) -> Conn {
        let (tcp, _) = self.tcp.accept().await.unwrap();
        let tls = self.tls.accept(tcp).await.expect("TLS with the camera");
        let cert = tls.get_ref().1.peer_certificates().expect("a client cert")[0].to_vec();
        let seen = Arc::new(Mutex::new((String::new(), HashMap::new())));
        let s = seen.clone();
        let ws = tokio_tungstenite::accept_hdr_async(tls, move |req: &Request, resp: Response| {
            let headers = req
                .headers()
                .iter()
                .map(|(k, v)| (k.to_string(), v.to_str().unwrap_or("").to_string()))
                .collect();
            *s.lock().unwrap() = (req.uri().to_string(), headers);
            Ok(resp)
        })
        .await
        .expect("WebSocket upgrade");
        let (uri, headers) = std::mem::take(&mut *seen.lock().unwrap());
        let (out_tx, mut out_rx) = mpsc::unbounded_channel::<Message>();
        let (in_tx, in_rx) = mpsc::unbounded_channel::<Message>();
        let (stall_tx, mut stall_rx) = oneshot::channel::<()>();
        // Pump the connection like Protect's ds: answer pings even while the
        // test is busy elsewhere, and forward data messages to Conn. A test
        // that blocks its thread (ssh, sleeps) needs a multi-thread runtime,
        // or the bridge takes the silence for a dead Protect after 20 s.
        tokio::spawn(async move {
            let (mut sink, mut stream) = ws.split();
            loop {
                tokio::select! {
                    _ = &mut stall_rx => {
                        // Simulate a peer that stopped reading and answering
                        // pings, while the TCP connection stays open.
                        std::future::pending::<()>().await;
                    }
                    out = out_rx.recv() => match out {
                        Some(m) => {
                            if sink.send(m).await.is_err() {
                                break;
                            }
                        }
                        None => {
                            let _ = sink.send(Message::Close(None)).await;
                            let _ = sink.close().await;
                            break;
                        }
                    },
                    msg = stream.next() => match msg {
                        Some(Ok(Message::Ping(p))) => {
                            if sink.send(Message::Pong(p)).await.is_err() {
                                break;
                            }
                        }
                        Some(Ok(Message::Pong(_))) => {}
                        Some(Ok(m)) => {
                            if in_tx.send(m).is_err() {
                                break;
                            }
                        }
                        Some(Err(_)) | None => break,
                    },
                }
            }
        });
        Conn {
            uri,
            headers,
            cert,
            backlog: Vec::new(),
            next_id: 1000,
            incoming: in_rx,
            outgoing: out_tx,
            stall: Some(stall_tx),
        }
    }
}

/// One camera connection, as Protect sees it.
pub struct Conn {
    pub uri: String,
    pub headers: HashMap<String, String>,
    /// The client certificate (DER).
    pub cert: Vec<u8>,
    /// Messages read while waiting for another.
    backlog: Vec<Value>,
    next_id: u64,
    incoming: mpsc::UnboundedReceiver<Message>,
    outgoing: mpsc::UnboundedSender<Message>,
    stall: Option<oneshot::Sender<()>>,
}

impl Conn {
    /// Forget messages received while waiting for something else.
    pub fn clear_backlog(&mut self) {
        self.backlog.clear();
    }

    /// Close the connection (WebSocket Close, then TCP on drop).
    pub async fn close(&mut self) {
        let _ = self.outgoing.send(Message::Close(None));
        tokio::time::sleep(Duration::from_millis(50)).await;
    }

    /// Stop reading from this connection and stop answering pings, keeping
    /// the TCP socket open (Protect stalled, not gone).
    pub fn stall(&mut self) {
        if let Some(tx) = self.stall.take() {
            let _ = tx.send(());
        }
    }

    /// The next message from the camera that `want` takes, the ones before
    /// it kept for later.
    pub async fn recv_where(&mut self, what: &str, want: impl Fn(&Value) -> bool) -> Value {
        self.recv_where_timeout(what, STEP, want).await
    }

    /// Like [`Conn::recv_where`], with an explicit timeout.
    pub async fn recv_where_timeout(
        &mut self,
        what: &str,
        timeout: Duration,
        want: impl Fn(&Value) -> bool,
    ) -> Value {
        if let Some(i) = self.backlog.iter().position(&want) {
            return self.backlog.remove(i);
        }
        tokio::time::timeout(timeout, async {
            loop {
                let m = match self.incoming.recv().await {
                    Some(Message::Binary(b)) => serde_json::from_slice(&b).unwrap(),
                    Some(Message::Text(t)) => serde_json::from_str(&t).unwrap(),
                    Some(_) => continue,
                    None => panic!("waiting for {what}: connection ended"),
                };
                if want(&m) {
                    return m;
                }
                self.backlog.push(m);
            }
        })
        .await
        .unwrap_or_else(|_| panic!("timed out: {what}"))
    }

    pub async fn recv(&mut self, func: &str) -> Value {
        self.recv_where(func, |m| m["functionName"] == func).await
    }

    /// Send a request as Protect does; returns its messageId.
    pub async fn send(&mut self, func: &str, payload: Value) -> u64 {
        self.next_id += 1;
        let m = json!({
            "from": "UniFiVideo", "to": "ubnt_avclient", "functionName": func,
            "messageId": self.next_id, "inResponseTo": 0, "responseExpected": true,
            "timeStamp": "2026-12-15T00:00:00.000Z", "payload": payload,
        });
        self.outgoing
            .send(Message::Binary(m.to_string().into()))
            .unwrap();
        self.next_id
    }

    /// Send a request and wait for the camera's reply; returns its payload.
    pub async fn request(&mut self, func: &str, payload: Value) -> Value {
        let id = self.send(func, payload).await;
        let what = format!("the reply to {func}");
        let r = self
            .recv_where(&what, |m| {
                m["functionName"] == func && m["inResponseTo"].as_u64() == Some(id)
            })
            .await;
        r["payload"].clone()
    }

    /// Ask for video1 at `dest`.
    pub async fn start_video(&mut self, dest: &str, name: &str, fps: u32) {
        let serializer = json!({
            "destinations": [dest],
            "parameters": {"streamName": name},
            "type": "extendedFlv"
        });
        let video1 = json!({"fps": fps, "bitRateVbrMax": 5_000_000, "avSerializer": serializer});
        let settings = json!({
            "audio": {"bitRate": 64000, "volume": 100},
            "video": {"video1": video1}
        });
        let reply = self.request("ChangeVideoSettings", settings).await;
        assert_eq!(reply["video"]["video1"]["enabled"], true, "{reply}");
    }
}

/// A port free right now (the bridge binds it a moment later).
pub async fn free_tcp_port() -> u16 {
    let l = TcpListener::bind("127.0.0.1:0").await.unwrap();
    l.local_addr().unwrap().port()
}

pub async fn free_udp_port() -> u16 {
    let s = UdpSocket::bind("127.0.0.1:0").await.unwrap();
    s.local_addr().unwrap().port()
}

/// Protect's discovery scan to `port`; the reply's TLVs by id, or None if
/// nothing answers within `wait`.
pub async fn scan(port: u16, wait: Duration) -> Option<HashMap<u8, Vec<u8>>> {
    let s = UdpSocket::bind("127.0.0.1:0").await.unwrap();
    s.send_to(&[1, 0, 0, 0], ("127.0.0.1", port)).await.ok()?;
    let mut buf = [0u8; 1500];
    let n = match tokio::time::timeout(wait, s.recv(&mut buf)).await {
        Ok(Ok(n)) => n,
        _ => return None,
    };
    let mut p = &buf[4..n];
    let mut out = HashMap::new();
    while p.len() >= 3 {
        let len = u16::from_be_bytes([p[1], p[2]]) as usize;
        out.insert(p[0], p[3..3 + len].to_vec());
        p = &p[3 + len..];
    }
    Some(out)
}

/// The first answer to Protect's discovery scan.
pub async fn discover(port: u16) -> HashMap<u8, Vec<u8>> {
    step("a discovery reply", async {
        loop {
            if let Some(t) = scan(port, Duration::from_millis(200)).await {
                return t;
            }
        }
    })
    .await
}

/// Protect's Adopt: POST /api/1.2/manage to the camera's adoption endpoint.
pub async fn adopt(adopt_port: u16, console: &str) -> Value {
    let pem = std::fs::read(fixture("test-protect.pem")).unwrap();
    let http = reqwest::Client::builder()
        .use_preconfigured_tls(tls::build_tls(&pem).unwrap())
        .build()
        .unwrap();
    let r = http
        .post(format!("https://127.0.0.1:{adopt_port}/api/1.2/manage"))
        .body(json!({"mgmt": {"token": TOKEN, "hosts": [console], "protocol": "wss"}}).to_string())
        .header("Content-Type", "application/json")
        .send()
        .await
        .expect("POST /api/1.2/manage");
    assert_eq!(r.status(), 200);
    serde_json::from_slice(&r.bytes().await.unwrap()).unwrap()
}

pub mod sandbox;

/// Split length-prefixed NAL units, stopping cleanly on a truncated tail.
pub fn split_length_prefixed(payload: &[u8], length_size: usize) -> Vec<&[u8]> {
    let mut out = Vec::new();
    if length_size == 0 || length_size > 4 {
        return out;
    }
    let mut pos = 0;
    while pos + length_size <= payload.len() {
        let len = payload[pos..pos + length_size]
            .iter()
            .fold(0usize, |a, b| (a << 8) | *b as usize);
        pos += length_size;
        if len == 0 || pos + len > payload.len() {
            break;
        }
        out.push(&payload[pos..pos + len]);
        pos += len;
    }
    out
}
