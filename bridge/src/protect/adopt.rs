//! One-click adoption, as a real UniFi camera does it:
//!   - Discovery: Protect broadcasts `01 00 00 00` to UDP 10001; we answer with
//!     our identity as TLVs, and Protect lists us as "Ready to adopt".
//!   - Adoption: when the user clicks Adopt, Protect POSTs `/api/1.2/manage`
//!     (HTTPS) with `{mgmt: {token, hosts: ["<console>:7442"]}}`. That token
//!     and console address are what a manual `--token` / `--host` give.
//!
//! Protect 7.4.114 lists the bench camera from this answer and adopts it
//! through these endpoints. Runs only until the camera is adopted; dropping
//! the [`Listener`] stops both servers.
//!
//! Protect sends the Adopt request to HTTPS 443 whatever port discovery
//! advertises, and accepts any certificate there; the bridge uses the camera's
//! own. The console address from `hosts` is saved in the state file, so
//! `--host` is needed only to adopt with a token.

use super::hello::{console_addr, CONSOLE_PORT};
use anyhow::{Context, Result};
use serde_json::{json, Value};
use std::net::{Ipv4Addr, SocketAddr};
use std::sync::Arc;
use std::time::Instant;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{TcpListener, UdpSocket};
use tokio::sync::mpsc;
use tokio::task::JoinHandle;

pub const DISCOVERY_PORT: u16 = 10001;
/// Protect sends the adoption request to 443 whatever port discovery
/// advertises (tested: an endpoint on 8443 was never called).
pub const ADOPT_PORT: u16 = 443;
/// UniFi devices also listen for discovery on this multicast group.
const DISCOVERY_GROUP: Ipv4Addr = Ipv4Addr::new(233, 89, 188, 1);
const MAX_HEAD: usize = 16 * 1024;
const MAX_BODY: usize = 64 * 1024;

/// What we tell Protect about ourselves in discovery and adoption replies.
#[derive(Clone, Debug)]
pub struct Identity {
    /// 12 upper-case hex digits, no separators.
    pub mac: String,
    /// The address to advertise; None: our address toward whoever asks.
    pub ip: Option<Ipv4Addr>,
    pub name: String,
    pub model: String,
    pub platform: String,
    pub fw_version: String,
    pub sysid: u16,
    /// Where the adoption endpoint listens: [`ADOPT_PORT`], except in tests.
    pub adopt_port: u16,
}

impl Identity {
    fn mac_bytes(&self) -> Result<[u8; 6]> {
        anyhow::ensure!(self.mac.len() == 12, "MAC must be 12 hex digits");
        let mut out = [0u8; 6];
        for (i, b) in out.iter_mut().enumerate() {
            *b = u8::from_str_radix(&self.mac[2 * i..2 * i + 2], 16).context("MAC is not hex")?;
        }
        Ok(out)
    }

    fn sysid_hex(&self) -> String {
        format!("0x{:04x}", self.sysid)
    }
}

/// The console's answer to Adopt: what the camera connects with.
#[derive(Clone, Debug, PartialEq)]
pub struct Adoption {
    pub token: String,
    /// Console address, with the port only when it isn't
    /// [`CONSOLE_PORT`] (`hello::console_addr` reads it).
    pub host: String,
}

/// The running discovery responder and adoption endpoint. Dropping it stops
/// both.
pub struct Listener {
    rx: mpsc::Receiver<Adoption>,
    tasks: [JoinHandle<()>; 2],
}

impl Drop for Listener {
    fn drop(&mut self) {
        for t in &self.tasks {
            t.abort();
        }
    }
}

impl Listener {
    /// Bind UDP `discovery_port` ([`DISCOVERY_PORT`]) and the adoption port,
    /// and start answering.
    pub async fn start(id: Identity, discovery_port: u16, pem: &[u8]) -> Result<Listener> {
        id.mac_bytes()?;
        let udp = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, discovery_port))
            .await
            .with_context(|| format!("binding discovery UDP {discovery_port}"))?;
        udp.set_broadcast(true).ok();
        if let Err(e) = udp.join_multicast_v4(DISCOVERY_GROUP, Ipv4Addr::UNSPECIFIED) {
            tracing::debug!("discovery multicast join failed (broadcast still works): {e}");
        }
        let port = id.adopt_port;
        let tcp = TcpListener::bind((Ipv4Addr::UNSPECIFIED, port))
            .await
            .with_context(|| {
                format!(
                    "binding the adoption port TCP {port} (needs root or \
                     CAP_NET_BIND_SERVICE; or adopt with --host and --token)"
                )
            })?;
        let acceptor = tokio_rustls::TlsAcceptor::from(Arc::new(server_tls(pem)?));
        let (tx, rx) = mpsc::channel(4);
        let started = Instant::now();
        let disc = tokio::spawn(discovery(udp, discovery_port, id.clone(), started));
        let http = tokio::spawn(serve(tcp, acceptor, id, tx));
        Ok(Listener {
            rx,
            tasks: [disc, http],
        })
    }

    pub async fn next(&mut self) -> Result<Adoption> {
        self.rx.recv().await.context("adoption listener stopped")
    }

    /// A newer Adopt, if one came in since the last call.
    pub fn latest(&mut self) -> Option<Adoption> {
        let mut last = None;
        while let Ok(a) = self.rx.try_recv() {
            last = Some(a);
        }
        last
    }
}

/// TLS identity for the adoption endpoint: the camera's own key + certificate.
fn server_tls(pem: &[u8]) -> Result<rustls::ServerConfig> {
    let (certs, key) = super::tls::load_identity(pem)?;
    rustls::ServerConfig::builder_with_provider(Arc::new(super::tls::ring_provider()))
        .with_safe_default_protocol_versions()
        .context("rustls protocol versions")?
        .with_no_client_auth()
        .with_single_cert(certs, key)
        .context("adoption endpoint certificate")
}

async fn discovery(sock: UdpSocket, port: u16, id: Identity, started: Instant) {
    tracing::info!(port, "discovery: answering Protect's scans");
    let mut buf = [0u8; 1500];
    loop {
        let (n, from) = match sock.recv_from(&mut buf).await {
            Ok(r) => r,
            Err(e) => {
                tracing::warn!("discovery recv: {e}");
                continue;
            }
        };
        if !is_scan(&buf[..n]) {
            continue;
        }
        let uptime = started.elapsed().as_secs() as u32;
        let ip = id
            .ip
            .or_else(|| crate::sysinfo::local_ip_toward(from.ip()))
            .unwrap_or(Ipv4Addr::UNSPECIFIED);
        match discovery_reply(&id, ip, uptime) {
            Ok(reply) => {
                tracing::debug!(%from, "discovery: scan answered");
                if let Err(e) = sock.send_to(&reply, from).await {
                    tracing::warn!(%from, "discovery send: {e}");
                }
            }
            Err(e) => tracing::warn!("discovery reply: {e:#}"),
        }
    }
}

/// A discovery scan: version 1, command 0 (info), no payload.
fn is_scan(pkt: &[u8]) -> bool {
    pkt.starts_with(&[1, 0, 0, 0])
}

fn tlv(out: &mut Vec<u8>, id: u8, data: &[u8]) {
    out.push(id);
    out.extend_from_slice(&(data.len() as u16).to_be_bytes());
    out.extend_from_slice(data);
}

/// The answer to a scan: header (version 1, command 0, payload length) then
/// TLVs (1-byte id, 2-byte big-endian length, value).
fn discovery_reply(id: &Identity, ip: Ipv4Addr, uptime_s: u32) -> Result<Vec<u8>> {
    let mac = id.mac_bytes()?;
    let mut p = Vec::with_capacity(160);
    let mut mac_ip = mac.to_vec();
    mac_ip.extend_from_slice(&ip.octets());
    tlv(&mut p, 47, &mac_ip); // PRIMARY_ADDRESS: MAC + IPv4
    tlv(&mut p, 1, &mac); // HWADDR
    tlv(&mut p, 11, id.name.as_bytes()); // HOSTNAME
    tlv(&mut p, 12, id.platform.as_bytes()); // PLATFORM
    tlv(&mut p, 14, &[1]); // WMODE: wired
    tlv(&mut p, 13, b""); // ESSID
    tlv(&mut p, 3, id.fw_version.as_bytes()); // FWVERSION
    tlv(&mut p, 32, id.mac.as_bytes()); // DEVICE_ID: the MAC as text
    tlv(&mut p, 10, &uptime_s.to_be_bytes()); // UPTIME
    let mut web = 1u16.to_be_bytes().to_vec(); // WEBUI: HTTPS (1), port
    web.extend_from_slice(&id.adopt_port.to_be_bytes());
    tlv(&mut p, 15, &web);
    tlv(&mut p, 16, &id.sysid.to_le_bytes()); // SYSTEM_ID, little-endian
    tlv(&mut p, 44, &[1]); // DEVICE_DEFAULT_CREDENTIALS: not adopted
    let mut out = vec![1, 0];
    out.extend_from_slice(&(p.len() as u16).to_be_bytes());
    out.extend_from_slice(&p);
    Ok(out)
}

async fn serve(
    tcp: TcpListener,
    acceptor: tokio_rustls::TlsAcceptor,
    id: Identity,
    tx: mpsc::Sender<Adoption>,
) {
    tracing::info!(
        port = id.adopt_port,
        "adoption endpoint: waiting for Adopt in Protect"
    );
    let id = Arc::new(id);
    loop {
        let (sock, peer) = match tcp.accept().await {
            Ok(c) => c,
            Err(e) => {
                tracing::warn!("adoption accept: {e}");
                continue;
            }
        };
        // Report the address Protect reached us at, unless one is configured.
        let local = match sock.local_addr().map(|a| a.ip()) {
            Ok(std::net::IpAddr::V4(v4)) => Some(v4),
            _ => None,
        };
        let id = Arc::new(Identity {
            ip: id.ip.or(local),
            ..(*id).clone()
        });
        let (acceptor, tx) = (acceptor.clone(), tx.clone());
        tokio::spawn(async move {
            let r = async {
                let mut tls = acceptor.accept(sock).await.context("TLS")?;
                connection(&mut tls, peer, &id, &tx).await
            };
            if let Err(e) = r.await {
                tracing::debug!(%peer, "adoption connection: {e:#}");
            }
        });
    }
}

/// One request per connection (we answer with `Connection: close`).
async fn connection<S: AsyncReadExt + AsyncWriteExt + Unpin>(
    s: &mut S,
    peer: SocketAddr,
    id: &Identity,
    tx: &mpsc::Sender<Adoption>,
) -> Result<()> {
    let (method, path, body) = read_request(s).await?;
    tracing::info!(%peer, %method, %path, body = %super::msg::loggable(&body), "adoption endpoint <-");
    let (status, reply, adoption) = route(&method, &path, &body, id);
    if let Some(a) = adoption {
        tracing::info!(host = %a.host, "adopted by Protect: connecting");
        tx.send(a).await.ok();
    }
    let body = reply.map(|v| v.to_string()).unwrap_or_default();
    tracing::info!(%peer, status, body = %super::msg::loggable(body.as_bytes()), "adoption endpoint ->");
    let mut head = format!(
        "HTTP/1.1 {status}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\
         Connection: close\r\n",
        body.len()
    );
    if path == "/api/1.2/login" {
        head.push_str("Set-Cookie: TOKEN=ringer; Path=/; HttpOnly\r\n");
    }
    head.push_str("\r\n");
    s.write_all(head.as_bytes()).await?;
    s.write_all(body.as_bytes()).await?;
    s.shutdown().await.ok();
    Ok(())
}

/// Method, path and body of one HTTP/1.1 request (Content-Length bodies only).
async fn read_request<S: AsyncReadExt + Unpin>(s: &mut S) -> Result<(String, String, Vec<u8>)> {
    let mut buf = Vec::with_capacity(1024);
    let end = loop {
        if let Some(i) = buf.windows(4).position(|w| w == b"\r\n\r\n") {
            break i + 4;
        }
        anyhow::ensure!(buf.len() < MAX_HEAD, "request head too large");
        let mut chunk = [0u8; 1024];
        let n = s.read(&mut chunk).await?;
        anyhow::ensure!(n > 0, "connection closed before the request head ended");
        buf.extend_from_slice(&chunk[..n]);
    };
    let head = std::str::from_utf8(&buf[..end]).context("request head is not UTF-8")?;
    let mut lines = head.split("\r\n");
    let mut first = lines.next().unwrap_or("").split(' ');
    let method = first.next().unwrap_or("").to_string();
    let path = first.next().unwrap_or("").to_string();
    let len = lines
        .filter_map(|l| l.split_once(':'))
        .find(|(k, _)| k.trim().eq_ignore_ascii_case("content-length"))
        .map(|(_, v)| v.trim().parse::<usize>())
        .transpose()
        .context("bad Content-Length")?
        .unwrap_or(0);
    anyhow::ensure!(len <= MAX_BODY, "request body too large");
    let mut body = buf[end..].to_vec();
    while body.len() < len {
        let mut chunk = vec![0u8; len - body.len()];
        let n = s.read(&mut chunk).await?;
        anyhow::ensure!(n > 0, "connection closed mid-body");
        body.extend_from_slice(&chunk[..n]);
    }
    body.truncate(len);
    Ok((method, path, body))
}

/// The reply to one request, and the adoption it carries, if any.
fn route(
    method: &str,
    path: &str,
    body: &[u8],
    id: &Identity,
) -> (&'static str, Option<Value>, Option<Adoption>) {
    let path = path.split('?').next().unwrap_or("");
    match (method, path) {
        ("POST" | "PUT", "/api/1.2/manage") => match parse_manage(body) {
            Some((a, hostport)) => {
                let reply = json!({
                    "mac": id.mac,
                    "model": id.model,
                    "firmwareVersion": id.fw_version,
                    "sysid": id.sysid_hex(),
                    "token": a.token,
                    "hosts": [hostport],
                    "services": { "https": id.adopt_port, "wss": CONSOLE_PORT },
                });
                ("200 OK", Some(reply), Some(a))
            }
            None => (
                "400 Bad Request",
                Some(json!({ "error": "missing mgmt.token or mgmt.hosts" })),
                None,
            ),
        },
        ("POST", "/api/1.2/login") => (
            "200 OK",
            Some(json!({ "status": "ok", "uniqueId": id.mac })),
            None,
        ),
        ("GET", p) if !p.starts_with("/api/1.2/snapshot") => (
            "200 OK",
            Some(json!({
                "status": "ok",
                "mac": id.mac,
                "host": id.ip.unwrap_or(Ipv4Addr::UNSPECIFIED).to_string(),
                "model": id.model,
                "firmwareVersion": id.fw_version,
                "sysid": id.sysid_hex(),
            })),
            None,
        ),
        ("DELETE", _) => ("204 No Content", None, None),
        _ => ("404 Not Found", Some(json!({ "error": "Not Found" })), None),
    }
}

/// `{mgmt: {token, hosts: ["host:port", ...]}}` -> the adoption, and the
/// first host as given (echoed back in the reply).
fn parse_manage(body: &[u8]) -> Option<(Adoption, String)> {
    let v: Value = serde_json::from_slice(body).ok()?;
    let mgmt = &v["mgmt"];
    let token = mgmt["token"].as_str().filter(|t| !t.is_empty())?;
    let hostport = mgmt["hosts"].as_array()?.first()?.as_str()?;
    // "host:port", "host", or "[v6]:port"; the port is kept only when it
    // isn't Protect's own.
    let (host, port) = console_addr(hostport);
    let host = match (port, host.contains(':')) {
        (CONSOLE_PORT, _) => host,
        (p, true) => format!("[{host}]:{p}"),
        (p, false) => format!("{host}:{p}"),
    };
    Some((
        Adoption {
            token: token.to_string(),
            host,
        },
        hostport.to_string(),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn id() -> Identity {
        Identity {
            mac: "AABBCCDDEE02".into(),
            ip: None,
            name: "ringer".into(),
            model: "UVC G4 Doorbell".into(),
            platform: "s5l".into(),
            fw_version: "5.5.51".into(),
            sysid: 0xa571,
            adopt_port: ADOPT_PORT,
        }
    }

    /// TLV ids in order, with their values.
    fn tlvs(mut p: &[u8]) -> Vec<(u8, Vec<u8>)> {
        let mut out = Vec::new();
        while p.len() >= 3 {
            let len = u16::from_be_bytes([p[1], p[2]]) as usize;
            out.push((p[0], p[3..3 + len].to_vec()));
            p = &p[3 + len..];
        }
        out
    }

    #[test]
    fn discovery_reply_layout() {
        assert!(is_scan(&[1, 0, 0, 0]));
        assert!(!is_scan(&[2, 0, 0, 0]));
        let r = discovery_reply(&id(), Ipv4Addr::new(192, 168, 1, 20), 3600).unwrap();
        assert_eq!(&r[..2], &[1, 0]);
        assert_eq!(u16::from_be_bytes([r[2], r[3]]) as usize, r.len() - 4);
        let f = tlvs(&r[4..]);
        let get = |id: u8| f.iter().find(|(i, _)| *i == id).map(|(_, v)| v.clone());
        assert_eq!(f[0].0, 47, "PRIMARY_ADDRESS first");
        assert_eq!(
            get(47).unwrap(),
            vec![0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x02, 192, 168, 1, 20]
        );
        assert_eq!(get(1).unwrap(), vec![0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x02]);
        assert_eq!(get(12).unwrap(), b"s5l");
        assert_eq!(get(10).unwrap(), 3600u32.to_be_bytes());
        assert_eq!(get(15).unwrap(), vec![0, 1, 1, 0xbb]); // HTTPS, 443
        assert_eq!(get(16).unwrap(), vec![0x71, 0xa5]); // sysid little-endian
        assert_eq!(get(44).unwrap(), vec![1]);
    }

    #[test]
    fn manage_post_adopts() {
        let body = br#"{"mgmt":{"token":"tok123","hosts":["192.168.1.1:7442"],"protocol":"wss"}}"#;
        let (status, reply, a) = route("POST", "/api/1.2/manage", body, &id());
        assert_eq!(status, "200 OK");
        assert_eq!(
            a,
            Some(Adoption {
                token: "tok123".into(),
                host: "192.168.1.1".into()
            })
        );
        let reply = reply.unwrap();
        assert_eq!(reply["sysid"], "0xa571");
        assert_eq!(reply["hosts"][0], "192.168.1.1:7442");
        assert_eq!(reply["token"], "tok123");

        let (status, _, a) = route("POST", "/api/1.2/manage", br#"{"mgmt":{}}"#, &id());
        assert_eq!((status, a), ("400 Bad Request", None));
        assert_eq!(route("GET", "/nope", b"", &id()).0, "200 OK");
        assert_eq!(route("POST", "/nope", b"", &id()).0, "404 Not Found");
    }

    #[test]
    fn manage_host_forms() {
        let h = |s: &str| {
            let b = format!(r#"{{"mgmt":{{"token":"t","hosts":["{s}"]}}}}"#);
            parse_manage(b.as_bytes()).unwrap().0.host
        };
        assert_eq!(h("10.0.0.1:7442"), "10.0.0.1");
        assert_eq!(h("console.local"), "console.local");
        assert_eq!(h("[fd00::1]:7442"), "fd00::1");
        // Another port than Protect's is kept, for the session to use.
        assert_eq!(h("127.0.0.1:40001"), "127.0.0.1:40001");
        assert_eq!(h("[fd00::1]:40001"), "[fd00::1]:40001");
    }

    #[tokio::test]
    async fn reads_a_request_split_across_reads() {
        let (mut a, mut b) = tokio::io::duplex(64);
        tokio::spawn(async move {
            a.write_all(b"POST /api/1.2/manage HTTP/1.1\r\nContent-Length: 5\r\n")
                .await
                .unwrap();
            a.write_all(b"\r\nhel").await.unwrap();
            a.write_all(b"lo").await.unwrap();
        });
        let (m, p, body) = read_request(&mut b).await.unwrap();
        assert_eq!(
            (m.as_str(), p.as_str(), body.as_slice()),
            ("POST", "/api/1.2/manage", &b"hello"[..])
        );
    }
}
