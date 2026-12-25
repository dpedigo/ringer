//! The bridge's local Unix control socket: `ringer upgrade`,
//! `ringer store-get` and `ringer chime` send requests to the running bridge
//! over this socket, so the bridge uses its own bus connection instead of a
//! second client registering as module 144.
//!
//! The protocol is line-based: one request line, then reply lines.
//! - `upgrade <absolute path>`: `progress <sent> <total> <percent>` lines,
//!   then `ok` or `error <message>`.
//! - `store-get <key>`: one JSON object line, or `error <message>`.
//! - `chime <JSON array of arguments>`: `out <text>` lines, then `ok` or
//!   `error <message>`.

use anyhow::{anyhow, bail, ensure, Context, Result};
use serde_json::{json, Value};
use std::future::Future;
use std::path::Path;
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::net::{unix::OwnedWriteHalf, UnixListener, UnixStream};
use tokio::sync::mpsc;

use super::bus::Bus;
use super::chime;
use super::config::{self, wait_connected};
use super::store;
use super::upgrade;

pub const DEFAULT_CTL_SOCKET: &str = "/mnt/tmp/ringer/ctl.sock";

// How a command reaches the camera (not a doc comment: clap would show it as
// the command's help).
#[derive(clap::Args, Debug)]
pub struct BridgeArgs {
    /// The camera's internal message bus socket (used only if no bridge is
    /// listening on --ctl-socket)
    #[arg(long, default_value = "/dev/ROUT")]
    pub bus: String,
    /// The running bridge's local control socket
    #[arg(long, default_value = DEFAULT_CTL_SOCKET)]
    pub ctl_socket: String,
}

/// `ringer store-get [--bus /dev/ROUT] [--ctl-socket ...] KEY...`: read
/// the camera's bus config store (`store::get`) and print each object as JSON.
#[derive(clap::Args, Debug)]
pub struct StoreGetArgs {
    #[command(flatten)]
    pub bridge: BridgeArgs,
    #[arg(required = true)]
    pub keys: Vec<String>,
}

/// Read `keys` through a running bridge's control socket if one answers,
/// otherwise over our own bus connection.
pub async fn store_get(args: StoreGetArgs) -> Result<Vec<Value>> {
    let mut direct = None;
    let mut values = Vec::with_capacity(args.keys.len());
    for key in &args.keys {
        if let Some(v) = get_via_ctl(&args.bridge.ctl_socket, key).await? {
            values.push(v);
            continue;
        }
        if direct.is_none() {
            direct = Some(config::connect(&args.bridge.bus, config::BUS_WAIT).await?);
        }
        let bus = direct.as_ref().unwrap();
        values.push(store::get(bus, key, &json!({})).await?);
    }
    Ok(values)
}

async fn get_via_ctl(socket: &str, key: &str) -> Result<Option<Value>> {
    let Some(text) = request(socket, &format!("store-get {key}"), |l| Some(l.to_string())).await?
    else {
        return Ok(None);
    };
    let v = serde_json::from_str(&text)
        .with_context(|| format!("control socket {socket} returned invalid JSON: {text}"))?;
    Ok(Some(v))
}

/// Send one request line to a running bridge and pass each reply line to
/// `on_line` until it returns a result; an `error` line is passed on too, then
/// fails the request. Ok(None) if no bridge is listening, so the caller can
/// use the bus.
pub async fn request<T>(
    socket: &str,
    line: &str,
    mut on_line: impl FnMut(&str) -> Option<T>,
) -> Result<Option<T>> {
    let Some(mut s) = connect_if_running(socket).await? else {
        return Ok(None);
    };
    s.write_all(format!("{line}\n").as_bytes())
        .await
        .context("sending the control request")?;
    s.shutdown().await.context("closing the control request")?;
    let mut lines = BufReader::new(s).lines();
    while let Some(text) = lines
        .next_line()
        .await
        .context("reading the control socket")?
    {
        let done = on_line(&text);
        if let Some(msg) = text.strip_prefix("error ") {
            bail!("{msg}");
        }
        if done.is_some() {
            return Ok(done);
        }
    }
    bail!("control socket {socket} closed without a result")
}

async fn connect_if_running(socket: &str) -> Result<Option<UnixStream>> {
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

async fn send_line(w: &mut OwnedWriteHalf, line: &str) -> std::io::Result<()> {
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
    let res = match line.split_once(' ') {
        Some(("store-get", key)) => store_get_request(&bus, key.trim()).await,
        Some(("chime", args)) => chime_request(&bus, args, &mut w).await,
        Some(("upgrade", path)) => upgrade_request(&bus, Path::new(path), &mut w).await,
        _ => Err(anyhow!(
            "expected: upgrade <path>, store-get <key> or chime <args>"
        )),
    };
    let last =
        res.unwrap_or_else(|e| format!("error {}", format!("{e:#}").replace(['\n', '\r'], " ")));
    let _ = send_line(&mut w, &last).await;
    Ok(())
}

// Each request returns its last reply line.

async fn store_get_request(bus: &Bus, key: &str) -> Result<String> {
    ensure!(!key.is_empty(), "expected: store-get <key>");
    wait_connected(bus).await?;
    Ok(store::get(bus, key, &json!({})).await?.to_string())
}

async fn chime_request(bus: &Bus, args: &str, w: &mut OwnedWriteHalf) -> Result<String> {
    let cmd = chime::ChimeCommand::from_line(args)?;
    relay(w, |tx| async move {
        chime::execute(bus, &cmd, |l| {
            let _ = tx.send(format!("out {l}"));
        })
        .await
    })
    .await
}

async fn upgrade_request(bus: &Bus, path: &Path, w: &mut OwnedWriteHalf) -> Result<String> {
    ensure!(path.is_absolute(), "path must be absolute");
    upgrade::wait_connected(bus).await?;
    relay(w, |tx| async move {
        upgrade::stage_progress(bus, path, |sent, total, percent| {
            let _ = tx.send(format!("progress {sent} {total} {percent}"));
        })
        .await
    })
    .await
}

/// Run a request, sending on the reply lines it produces. It runs to the end
/// even if the client goes away: pairing mode must be left again, and an
/// upgrade finished.
async fn relay<F: Future<Output = Result<()>>>(
    w: &mut OwnedWriteHalf,
    run: impl FnOnce(mpsc::UnboundedSender<String>) -> F,
) -> Result<String> {
    let (tx, mut rx) = mpsc::unbounded_channel::<String>();
    let send = async {
        while let Some(l) = rx.recv().await {
            let _ = send_line(w, &l).await;
        }
    };
    tokio::join!(run(tx), send).0?;
    Ok("ok".into())
}
