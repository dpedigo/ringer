//! The bridge's local Unix control socket: `ringer upgrade` and
//! `ringer store-get` send requests to the running bridge over this
//! socket, so the bridge uses its own bus connection instead of a second
//! client registering as module 144.
//!
//! The protocol is line-based: one request line, then reply lines.
//! - `upgrade <absolute path>`: `progress <sent> <total> <percent>` lines,
//!   then `ok` or `error <message>`.
//! - `store-get <key>`: one JSON object line, or `error <message>`.

use anyhow::{bail, Context, Result};
use serde_json::{json, Value};
use std::path::Path;
use tokio::io::{AsyncBufReadExt, AsyncWrite, AsyncWriteExt, BufReader};
use tokio::net::{UnixListener, UnixStream};
use tokio::sync::mpsc;

use super::bus::Bus;
use super::config::{self, wait_connected};
use super::store;
use super::upgrade;

pub const DEFAULT_CTL_SOCKET: &str = "/mnt/tmp/ringer/ctl.sock";

/// `ringer store-get [--bus /dev/ROUT] [--ctl-socket ...] KEY...`: read
/// the camera's bus config store (`store::get`) and print each object as JSON.
#[derive(clap::Args, Debug)]
pub struct StoreGetArgs {
    /// The camera's internal message bus socket (used only if no bridge is
    /// listening on --ctl-socket)
    #[arg(long, default_value = "/dev/ROUT")]
    pub bus: String,
    /// The running bridge's local control socket
    #[arg(long, default_value = DEFAULT_CTL_SOCKET)]
    pub ctl_socket: String,
    #[arg(required = true)]
    pub keys: Vec<String>,
}

/// Read `keys` through a running bridge's control socket if one answers,
/// otherwise over our own bus connection.
pub async fn store_get(args: StoreGetArgs) -> Result<Vec<Value>> {
    let mut direct = None;
    let mut values = Vec::with_capacity(args.keys.len());
    for key in &args.keys {
        if let Some(v) = get_via_ctl(&args.ctl_socket, key).await? {
            values.push(v);
            continue;
        }
        if direct.is_none() {
            direct = Some(config::connect(&args.bus, config::BUS_WAIT).await?);
        }
        let bus = direct.as_ref().unwrap();
        values.push(store::get(bus, key, &json!({})).await?);
    }
    Ok(values)
}

async fn get_via_ctl(socket: &str, key: &str) -> Result<Option<Value>> {
    let Some(mut s) = connect_if_running(socket).await? else {
        return Ok(None);
    };
    let request = format!("store-get {key}\n");
    s.write_all(request.as_bytes())
        .await
        .context("sending the store-get request")?;
    s.shutdown().await.context("closing the control request")?;
    let mut r = BufReader::new(s);
    let mut line = String::new();
    let n = r
        .read_line(&mut line)
        .await
        .context("reading the control socket")?;
    if n == 0 {
        bail!("control socket {socket} closed without a result");
    }
    let text = line.trim_end_matches(['\r', '\n']);
    if let Some(msg) = text.strip_prefix("error ") {
        bail!("{msg}");
    }
    let v = serde_json::from_str(text)
        .with_context(|| format!("control socket {socket} returned invalid JSON: {text}"))?;
    Ok(Some(v))
}

pub async fn connect_if_running(socket: &str) -> Result<Option<UnixStream>> {
    match UnixStream::connect(socket).await {
        Ok(s) => Ok(Some(s)),
        Err(e)
            if matches!(
                e.kind(),
                std::io::ErrorKind::NotFound | std::io::ErrorKind::ConnectionRefused
            ) =>
        {
            Ok(None)
        }
        Err(e) => Err(e).with_context(|| format!("connecting to control socket {socket}")),
    }
}

async fn send_line<W: AsyncWrite + Unpin>(w: &mut W, line: &str) -> std::io::Result<()> {
    w.write_all(line.as_bytes()).await?;
    w.write_all(b"\n").await
}

pub async fn serve_ctl(path: &str, bus: Bus) -> Result<()> {
    let p = Path::new(path);
    if let Some(parent) = p.parent() {
        if !parent.as_os_str().is_empty() {
            tokio::fs::create_dir_all(parent)
                .await
                .with_context(|| format!("creating {}", parent.display()))?;
        }
    }
    match tokio::fs::remove_file(p).await {
        Ok(()) => {}
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
        Err(e) => return Err(e).with_context(|| format!("removing stale {path}")),
    }
    let listener =
        UnixListener::bind(p).with_context(|| format!("binding control socket {path}"))?;
    tracing::info!(path, "control socket ready");
    loop {
        let (stream, _) = listener.accept().await.context("control socket accept")?;
        let bus = bus.clone();
        tokio::spawn(async move {
            if let Err(e) = handle_ctl(stream, bus).await {
                tracing::warn!("control socket: {e:#}");
            }
        });
    }
}

async fn handle_ctl(stream: UnixStream, bus: Bus) -> Result<()> {
    let (r, mut w) = stream.into_split();
    let mut reader = BufReader::new(r);
    let mut line = String::new();
    if reader.read_line(&mut line).await? == 0 {
        return Ok(());
    }
    let line = line.trim_end_matches(['\r', '\n']);
    if let Some(rest) = line.strip_prefix("store-get ") {
        let key = rest.trim();
        if key.is_empty() {
            let _ = send_line(&mut w, "error expected: store-get <key>").await;
            return Ok(());
        }
        let res = async {
            wait_connected(&bus).await?;
            store::get(&bus, key, &json!({})).await
        }
        .await;
        match res {
            Ok(v) => match serde_json::to_string(&v) {
                Ok(s) => {
                    let _ = send_line(&mut w, &s).await;
                }
                Err(e) => {
                    let _ = send_line(&mut w, &format!("error {e:#}")).await;
                }
            },
            Err(e) => {
                let msg = format!("{e:#}").replace(['\n', '\r'], " ");
                let _ = send_line(&mut w, &format!("error {msg}")).await;
            }
        }
        return Ok(());
    }
    let Some(rest) = line.strip_prefix("upgrade ") else {
        let _ = send_line(&mut w, "error expected: upgrade <path> or store-get <key>").await;
        return Ok(());
    };
    let path = std::path::PathBuf::from(rest);
    if !path.is_absolute() || rest.is_empty() {
        let _ = send_line(&mut w, "error path must be absolute").await;
        return Ok(());
    }
    if let Err(e) = upgrade::wait_connected(&bus).await {
        let _ = send_line(&mut w, &format!("error {e:#}")).await;
        return Ok(());
    }
    let (tx, mut rx) = mpsc::unbounded_channel::<(u64, u64, u32)>();
    let writer = tokio::spawn(async move {
        while let Some((sent, total, percent)) = rx.recv().await {
            if send_line(&mut w, &format!("progress {sent} {total} {percent}"))
                .await
                .is_err()
            {
                break;
            }
        }
        w
    });
    let res = upgrade::stage_progress(&bus, &path, move |sent, total, percent| {
        let _ = tx.send((sent, total, percent));
    })
    .await;
    let mut w = writer.await.context("control socket writer")?;
    match res {
        Ok(()) => {
            let _ = send_line(&mut w, "ok").await;
        }
        Err(e) => {
            let msg = format!("{e:#}").replace(['\n', '\r'], " ");
            let _ = send_line(&mut w, &format!("error {msg}")).await;
        }
    }
    Ok(())
}
