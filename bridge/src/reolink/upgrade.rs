//! Reolink firmware update through the stock `upgrade` process: what
//! `cgiserver.cgi`'s `UpgradePrepare` + multipart upload do. The `.pak`
//! container is described in `firmware/pakfs.sh`.
//!
//! The bus carries the control messages to `AUTO` (1), which routes them to
//! `upgrade`'s local-update module (`UPDT`, 129):
//!
//! - `MSG_UPDATE_CHECK_VER` (23002), 132 bytes `{u32 channel, char ver[128]}`:
//!   the `.pak` file name. `upgrade` answers a u32: 3 unless the name is
//!   `<board>.<anything>.pak` (`dvr.xml`'s `board_type`, case matters), 0 if
//!   the part between the dots is the installed version (`7106_2609241882`),
//!   else 2 = proceed, older or newer alike (sandbox; `upgrade`'s handler at
//!   0x1fb28 only adds an `.aipak` case). It is only a name
//!   check, so the bridge stages every image as [`staged_name`], which no
//!   installed version matches, after checking the file's own name for the
//!   board itself ([`check_board`]): nothing later stops another model's
//!   image. `upgrade` answers ret -10002 for the
//!   first seconds after it starts.
//! - `MSG_UPDATE_PREPARE` (23001), no payload: checks `/mnt/tmp` and
//!   `/mnt/app/update`, tells other modules to exit and sets the next-restart
//!   info. Ack ret 0.
//! - `MSG_UPDATE_START` (23003), 3716 bytes: u32 2 at offset 0xc, u32 1 at
//!   offset 0x10, a zeroed 3688-byte image-info block at 0x14, and
//!   `restoreCfg` (0 here) at offset 0xe7c. Ack ret 0 and a u32 0 mean
//!   accepted.
//!
//! The image itself does not travel over the bus. After `MSG_UPDATE_PREPARE`
//! succeeds, `cgiserver` connects to the stock `upgrade` process's Unix socket
//! `/dev/UPGRADE_PIP`, sends the file name (the server answers a 4-byte byte
//! count), then streams the `.pak` bytes; the server acks each read with its
//! byte count (or -1 on an invalid/short pak or write failure) and writes
//! them through its flash-block writer to `/dev/mtd12`, the `download`
//! partition. The bridge does the same, streaming the file in chunks. There
//! is no progress message on the bus: a failure shows only as that -1 and in
//! `upgrade`'s output. After START, `upgrade` kills the other app processes,
//! the bridge included, writes flash and reboots.
//!
//! On the camera the running bridge already holds the router's one plain-client
//! module slot (144), so `ringer upgrade` normally sends the request over
//! the bridge's local control socket (`super::ctl`), and the bridge does the
//! upgrade on its own bus connection. Only when no bridge answers there does
//! the subcommand open its own bus connection.

use anyhow::{bail, Context, Result};
use std::path::{Path, PathBuf};
use std::time::Duration;
use tokio::io::{AsyncBufReadExt, AsyncReadExt, AsyncWriteExt, BufReader};
use tokio::net::UnixStream;

use super::bus::Bus;
use super::ctl::{connect_if_running, DEFAULT_CTL_SOCKET};
use super::store::AUTO;

const MSG_UPDATE_PREPARE: u32 = 23001;
const MSG_UPDATE_CHECK_VER: u32 = 23002;
const MSG_UPDATE_START: u32 = 23003;
/// `upgrade`'s upload server socket (`bcs_rcv_update_img.cpp`).
pub const UPGRADE_PIPE: &str = "/dev/UPGRADE_PIP";
/// PAK header magic (`pakler.PAK_MAGIC`), little-endian in the file.
pub const PAK_MAGIC: u32 = 0x32725913;
/// `upgrade`'s registered payload length for `MSG_UPDATE_START`.
const UPDATE_START_LEN: usize = 3716;
const TIMEOUT: Duration = Duration::from_secs(10);
const BUS_WAIT: Duration = Duration::from_secs(10);
/// Server read/ack chunk; the bridge streams 64 KiB at a time.
const CHUNK: usize = 64 * 1024;

/// `ringer upgrade <file.pak>`: stage a PAK and start the stock updater.
#[derive(clap::Args, Debug)]
pub struct UpgradeArgs {
    /// The .pak firmware image to flash
    pub file: PathBuf,
    /// The running bridge's local control socket
    #[arg(long, default_value = DEFAULT_CTL_SOCKET)]
    pub ctl_socket: String,
    /// The camera's internal message bus socket (used only if no bridge is
    /// listening on --ctl-socket)
    #[arg(long, default_value = "/dev/ROUT")]
    pub reolink_bus: String,
}

fn absolute(path: &Path) -> Result<PathBuf> {
    let abs = if path.is_absolute() {
        path.to_path_buf()
    } else {
        std::env::current_dir()?.join(path)
    };
    anyhow::ensure!(
        !abs.to_string_lossy().contains(['\n', '\r']),
        "firmware path contains a newline"
    );
    Ok(abs)
}

pub async fn cli(args: UpgradeArgs) -> Result<()> {
    check_pak_magic(&args.file)?;
    let path = absolute(&args.file)?;
    if try_ctl(&args.ctl_socket, &path).await? {
        return Ok(());
    }
    let bus = super::config::connect(&args.reolink_bus, BUS_WAIT).await?;
    stage(&bus, &path).await?;
    Ok(())
}

/// Ask a running bridge to do the upgrade over its control socket. Returns
/// Ok(false) if no bridge is listening there, so the caller can use the bus.
async fn try_ctl(socket: &str, path: &Path) -> Result<bool> {
    let Some(mut s) = connect_if_running(socket).await? else {
        return Ok(false);
    };
    let request = format!("upgrade {}\n", path.display());
    s.write_all(request.as_bytes())
        .await
        .context("sending the upgrade request")?;
    s.shutdown().await.context("closing the control request")?;
    let mut r = BufReader::new(s);
    let mut line = String::new();
    loop {
        line.clear();
        let n = r
            .read_line(&mut line)
            .await
            .context("reading the control socket")?;
        if n == 0 {
            bail!("control socket {socket} closed without a result");
        }
        let text = line.trim_end_matches(['\r', '\n']);
        println!("{text}");
        if text == "ok" {
            return Ok(true);
        }
        if let Some(msg) = text.strip_prefix("error ") {
            bail!("{msg}");
        }
    }
}

/// Wait for the bus; longer than a config call, as `upgrade` from the
/// command line connects a fresh client.
pub(super) async fn wait_connected(bus: &Bus) -> Result<()> {
    super::config::wait_connected_for(bus, BUS_WAIT).await
}

/// Refuse anything that isn't a PAK before connecting to the bus or touching
/// the camera.
pub fn check_pak_magic(path: &Path) -> Result<u32> {
    let mut f = std::fs::File::open(path)
        .with_context(|| format!("opening firmware {}", path.display()))?;
    let mut b = [0u8; 4];
    std::io::Read::read_exact(&mut f, &mut b)
        .with_context(|| format!("reading the PAK magic of {}", path.display()))?;
    let magic = u32::from_le_bytes(b);
    if magic != PAK_MAGIC {
        bail!(
            "{} is not a Reolink PAK: magic {magic:#010x}, expected {PAK_MAGIC:#010x}",
            path.display()
        );
    }
    Ok(magic)
}

/// Refuse an image for another model: its file name must start with this
/// camera's board, as Reolink's and build.sh's do.
pub fn check_board(path: &Path, board: &str) -> Result<()> {
    let name = path.file_name().unwrap_or_default().to_string_lossy();
    if name.split('.').next() != Some(board) {
        bail!(
            "{name} is not named as an image for this camera ({board}.<version>.pak); \
             another model's firmware can leave it unable to boot"
        );
    }
    Ok(())
}

/// The name every image for `board` is staged under: `<board>.ringer.pak`.
fn staged_name(board: &str) -> String {
    format!("{board}.ringer.pak")
}

/// Stage `path` and start the stock `upgrade` process. Returns after
/// `upgrade` has accepted `MSG_UPDATE_START`; the camera then reboots to run
/// `/mnt/tmp/update`.
pub async fn stage(bus: &Bus, path: &Path) -> Result<()> {
    let mut logged = false;
    stage_progress(bus, path, |sent, total, percent| {
        if sent == 0 && !logged {
            logged = true;
            tracing::info!(
                file = %path.display(),
                size = total,
                "uploading firmware to upgrade"
            );
        } else if percent > 0 {
            tracing::info!(sent, total, percent, "firmware upload");
        }
    })
    .await
}

pub async fn stage_progress<F>(bus: &Bus, path: &Path, mut progress: F) -> Result<()>
where
    F: FnMut(u64, u64, u32),
{
    check_pak_magic(path)?;
    let board = super::store::dvr_board().context("no board_type in /mnt/app/dvr.xml")?;
    check_board(path, &board)?;
    let meta = tokio::fs::metadata(path)
        .await
        .with_context(|| format!("reading firmware metadata {}", path.display()))?;
    let total = meta.len();

    let staged = staged_name(&board);
    let file_name = staged.as_str();
    tracing::info!(file = %path.display(), staged = file_name, "staging firmware");
    // 1. MSG_UPDATE_CHECK_VER: 132 bytes, u32 channel + 128-byte version/name.
    let mut check = vec![0u8; 132];
    let name_bytes = file_name.as_bytes();
    let n = name_bytes.len().min(127);
    check[4..4 + n].copy_from_slice(&name_bytes[..n]);
    let ack = bus
        .request(AUTO, MSG_UPDATE_CHECK_VER, check, TIMEOUT)
        .await
        .context("MSG_UPDATE_CHECK_VER")?;
    ensure_ack(&ack, "MSG_UPDATE_CHECK_VER")?;
    let code = u32::from_le_bytes(
        ack.data
            .get(..4)
            .context("MSG_UPDATE_CHECK_VER: short answer")?
            .try_into()
            .unwrap(),
    );
    match code {
        2 => {}
        0 => bail!("upgrade: {file_name} is the installed version"),
        other => bail!("upgrade: version check failed (code {other})"),
    }

    // 2. MSG_UPDATE_PREPARE: no payload.
    let ack = bus
        .request(AUTO, MSG_UPDATE_PREPARE, Vec::new(), TIMEOUT)
        .await
        .context("MSG_UPDATE_PREPARE")?;
    ensure_ack(&ack, "MSG_UPDATE_PREPARE")?;

    // 3. The file goes over upgrade's Unix socket, not the bus.
    progress(0, total, 0);
    upload(path, file_name, total, &mut progress).await?;

    // 4. MSG_UPDATE_START: 3716 bytes as cgiserver builds it.
    let mut start = vec![0u8; UPDATE_START_LEN];
    start[0xc..0x10].copy_from_slice(&2u32.to_le_bytes());
    start[0x10..0x14].copy_from_slice(&1u32.to_le_bytes());
    let ack = bus
        .request(AUTO, MSG_UPDATE_START, start, TIMEOUT)
        .await
        .context("MSG_UPDATE_START")?;
    ensure_ack(&ack, "MSG_UPDATE_START")?;
    if let Some(b) = ack.data.get(..4) {
        let code = u32::from_le_bytes(b.try_into().unwrap());
        if code != 0 {
            bail!("upgrade: start failed (code {code})");
        }
    }
    tracing::info!("upgrade started; the camera will reboot");
    Ok(())
}

fn ensure_ack(ack: &super::bus::Ack, what: &str) -> Result<()> {
    if ack.ret != 0 {
        bail!("upgrade: {what} failed (ret {})", ack.ret);
    }
    Ok(())
}

async fn read_i32(s: &mut UnixStream) -> Result<i32> {
    let mut b = [0u8; 4];
    s.read_exact(&mut b)
        .await
        .context("reading upgrade's ack")?;
    Ok(i32::from_le_bytes(b))
}

/// Send the file name, then the `.pak` bytes, waiting for the server's 4-byte
/// byte-count acks. A negative ack is `upgrade` rejecting the image.
async fn upload<F: FnMut(u64, u64, u32)>(
    path: &Path,
    file_name: &str,
    total: u64,
    progress: &mut F,
) -> Result<()> {
    let mut s = UnixStream::connect(UPGRADE_PIPE)
        .await
        .with_context(|| format!("connecting to {UPGRADE_PIPE} (is `upgrade` running?)"))?;
    s.write_all(file_name.as_bytes())
        .await
        .context("sending the file name to upgrade")?;
    let ack = read_i32(&mut s).await?;
    if ack < 0 || ack as usize != file_name.len() {
        bail!("upgrade rejected the file name (ack {ack})");
    }

    let mut f = tokio::fs::File::open(path)
        .await
        .with_context(|| format!("opening firmware {}", path.display()))?;
    let mut buf = vec![0u8; CHUNK];
    let mut sent = 0u64;
    let mut last_decile = 0u64;
    loop {
        let n = f
            .read(&mut buf)
            .await
            .with_context(|| format!("reading firmware {}", path.display()))?;
        if n == 0 {
            break;
        }
        s.write_all(&buf[..n])
            .await
            .context("uploading to upgrade")?;
        let mut acked = 0usize;
        while acked < n {
            let a = read_i32(&mut s).await?;
            if a <= 0 || a as usize > n - acked {
                bail!("upgrade rejected the image (ack {a})");
            }
            acked += a as usize;
        }
        sent += n as u64;
        if let Some(decile) = (sent * 10).checked_div(total) {
            if decile > last_decile {
                last_decile = decile;
                progress(sent, total, decile as u32 * 10);
            }
        }
    }
    // Close the write side so upgrade sees EOF and finalizes the PAK header.
    s.shutdown()
        .await
        .context("closing upgrade's upload socket")?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn refuses_another_boards_image() {
        let board = "DB_566128M5MP_W";
        for ok in [
            "DB_566128M5MP_W.ringer.pak",
            "DB_566128M5MP_W.7106_2609241882.Reolink-Video-Doorbell-WiFi.pak",
        ] {
            check_board(&Path::new("/mnt/sda/ringer").join(ok), board).unwrap();
        }
        for bad in [
            "DB_566128M5MP_P.ringer.pak",
            "DB_566128M5MP_W2.ringer.pak",
            "db_566128m5mp_w.ringer.pak",
            "firmware.pak",
        ] {
            let e = check_board(Path::new(bad), board).unwrap_err().to_string();
            assert!(e.contains(bad) && e.contains(board), "{e}");
        }
    }

    #[test]
    fn refuses_non_pak_magic() {
        let p = std::env::temp_dir().join(format!("not-a-pak-{}", std::process::id()));
        std::fs::write(&p, b"NOPE and some more bytes").unwrap();
        let e = check_pak_magic(&p).unwrap_err().to_string();
        let _ = std::fs::remove_file(&p);
        assert!(e.contains("not a Reolink PAK"), "{e}");
        assert!(e.contains("0x32725913"), "{e}");
    }
}
