//! Boot-time soft recovery from the SD card.
//!
//! The card is FAT32 or exfat, mounted at `/mnt/sda`. Recovery files live in
//! `/mnt/sda/ringer/recover/`:
//! - `ringer.toml`: optional config override, copied atomically to
//!   `/mnt/para/ringer/ringer.toml` (mode 0600) before the config is
//!   chosen.
//! - `cert.pem`: optional client certificate, copied atomically to
//!   `/mnt/para/ringer/cert.pem` (mode 0600).
//! - `*.pak` / `*.paks`: one Reolink firmware image, its name starting with
//!   the camera's board (`upgrade::check_board`).
//!
//! Config and certificate sources move to `done/`. The first PAK (sorted by
//! name) moves to `done/` before flashing, so a reboot cannot apply it twice;
//! once the camera's bus is connected the bridge waits up to 20 s for
//! `/dev/UPGRADE_PIP` and stages it over the `Device`'s own bus (3 tries, 2 s
//! apart). Accepted means the camera will reboot; failed moves it to
//! `failed/`. Every step goes to the bridge log and to the timestamped
//! `/mnt/para/ringer/recover.log`, which survives that reboot.
//!
//! This is independent of the stock Reolink SD-upgrade scanner, which looks in
//! `/mnt/sda/upgrade/` for `*.paks` / `*.aipaks`.

use super::bus::Bus;
use super::paths::Paths;
use super::{config, sd, upgrade};
use crate::fsutil::write_private_atomic;
use std::ffi::CString;
use std::fs::{self, OpenOptions};
use std::io::Write as _;
use std::os::unix::ffi::OsStrExt as _;
use std::os::unix::fs::FileTypeExt as _;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const MOUNT_WAIT: Duration = Duration::from_secs(20);
const MOUNT_POLL: Duration = Duration::from_millis(500);
const PIPE_WAIT: Duration = Duration::from_secs(20);
const BUS_WAIT: Duration = Duration::from_secs(20);
const STAGE_TRIES: usize = 3;
const STAGE_RETRY: Duration = Duration::from_secs(2);
const RESTORE_NAMES: [&str; 2] = ["ringer.toml", "cert.pem"];

/// A recovery PAK already moved out of `recover/`, waiting for the Device's
/// bus so it can be staged in the background.
#[derive(Debug, Clone)]
pub struct PendingUpgrade {
    pub name: String,
    /// Its path in `done/`.
    pub path: PathBuf,
    pub failed_dir: PathBuf,
    pub upgrade_pipe: PathBuf,
    pub log_path: PathBuf,
}

/// Recovery's log: every line goes to the bridge log at info and, timestamped,
/// to `recover.log` on para (which survives the reboot a flash causes).
#[derive(Clone, Debug)]
pub struct RecoverLog {
    path: PathBuf,
}

impl RecoverLog {
    pub fn new(paths: &Paths) -> Self {
        RecoverLog {
            path: paths.recover_log.clone(),
        }
    }

    pub fn log(&self, msg: &str) {
        tracing::info!("ringer-recover: {msg}");
        if let Some(dir) = self.path.parent() {
            let _ = fs::create_dir_all(dir);
        }
        let line = format!("{} ringer-recover: {msg}\n", local_timestamp());
        if let Ok(mut f) = OpenOptions::new()
            .create(true)
            .append(true)
            .open(&self.path)
        {
            let _ = f.write_all(line.as_bytes());
            let _ = f.sync_all();
        }
    }
}

#[allow(deprecated)] // libc deprecates time_t on musl, but localtime_r takes it
fn local_timestamp() -> String {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs() as libc::time_t)
        .unwrap_or(0);
    let mut tm: libc::tm = unsafe { std::mem::zeroed() };
    let ok = unsafe { !libc::localtime_r(&secs, &mut tm).is_null() };
    if ok {
        format!(
            "{:04}-{:02}-{:02}T{:02}:{:02}:{:02}",
            tm.tm_year + 1900,
            tm.tm_mon + 1,
            tm.tm_mday,
            tm.tm_hour,
            tm.tm_min,
            tm.tm_sec
        )
    } else {
        format!("{secs}")
    }
}

/// Card-detect GPIO reads 0 when a card is present; missing or unreadable
/// means no card.
pub fn card_present(paths: &Paths) -> bool {
    fs::read_to_string(&paths.sd_gpio)
        .map(|s| s.trim() == "0")
        .unwrap_or(false)
}

fn mounted_card(paths: &Paths) -> Option<PathBuf> {
    if paths.is_camera_root() {
        sd::card_mount().map(|(mount, _)| PathBuf::from(mount))
    } else {
        // In a test root the layout's /mnt/sda directory stands for the mount.
        paths.sd_mount.is_dir().then(|| paths.sd_mount.clone())
    }
}

fn mount_one(dev: &Path, target: &Path, fstype: &str) -> bool {
    let Ok(src) = CString::new(dev.as_os_str().as_bytes()) else {
        return false;
    };
    let Ok(dst) = CString::new(target.as_os_str().as_bytes()) else {
        return false;
    };
    let Ok(fs) = CString::new(fstype) else {
        return false;
    };
    let r = unsafe {
        libc::mount(
            src.as_ptr(),
            dst.as_ptr(),
            fs.as_ptr(),
            libc::MS_DIRSYNC,
            std::ptr::null(),
        )
    };
    r == 0
}

/// Try the two card block devices on `/mnt/sda`, vfat then exfat, as the old
/// script mounted with `-o dirsync` when autosd had not mounted it.
fn try_mount_card(paths: &Paths) -> bool {
    if !paths.is_camera_root() {
        return false;
    }
    let _ = fs::create_dir_all(&paths.sd_mount);
    for dev in [&paths.hd_sda1, &paths.mmcblk1p1] {
        let is_block = fs::metadata(dev)
            .map(|m| m.file_type().is_block_device())
            .unwrap_or(false);
        if !is_block {
            continue;
        }
        for fstype in ["vfat", "exfat"] {
            if mount_one(dev, &paths.sd_mount, fstype) {
                return true;
            }
        }
    }
    false
}

async fn wait_for_mount(paths: &Paths, limit: Duration) -> Option<PathBuf> {
    let deadline = Instant::now() + limit;
    loop {
        if let Some(mount) = mounted_card(paths) {
            return Some(mount);
        }
        if try_mount_card(paths) {
            if let Some(mount) = mounted_card(paths) {
                return Some(mount);
            }
        }
        let now = Instant::now();
        if now >= deadline {
            return None;
        }
        tokio::time::sleep(MOUNT_POLL.min(deadline - now)).await;
    }
}

/// Rename over an existing file (one older `done/` or `failed/` copy kept).
fn move_overwrite(src: &Path, dest: &Path) -> std::io::Result<()> {
    if let Some(dir) = dest.parent() {
        let _ = fs::create_dir_all(dir);
    }
    match fs::rename(src, dest) {
        Ok(()) => Ok(()),
        Err(first) => {
            // Some card filesystems refuse rename over an existing file.
            let _ = fs::remove_file(dest);
            fs::rename(src, dest).map_err(|_| first)
        }
    }
}

fn sync_fs() {
    unsafe { libc::sync() };
}

/// Copy `ringer.toml` and `cert.pem` from `<mount>/ringer/recover/`
/// to para, then move the sources to `done/`.
pub fn restore_files(paths: &Paths, mount: &Path, log: &RecoverLog) {
    let root = mount.join("ringer");
    let recover = root.join("recover");
    let done = root.join("done");
    let _ = fs::create_dir_all(&done);
    let _ = fs::create_dir_all(root.join("failed"));
    let _ = fs::create_dir_all(&paths.para_dir);
    for name in RESTORE_NAMES {
        let src = recover.join(name);
        if !src.is_file() {
            continue;
        }
        let dest = paths.para_dir.join(name);
        match fs::read(&src).and_then(|data| write_private_atomic(&dest, &data)) {
            Ok(()) => {
                let _ = move_overwrite(&src, &done.join(name));
                log.log(&format!("restored {name}"));
            }
            Err(e) => log.log(&format!("failed to restore {name}: {e}")),
        }
    }
    sync_fs();
}

/// Move the first `*.pak` / `*.paks` (sorted by name) from `recover/` to
/// `done/`, overwriting an older copy there, and return it for flashing.
pub fn take_pak(paths: &Paths, mount: &Path, log: &RecoverLog) -> Option<PendingUpgrade> {
    let root = mount.join("ringer");
    let recover = root.join("recover");
    let done = root.join("done");
    let failed = root.join("failed");
    let _ = fs::create_dir_all(&done);
    let _ = fs::create_dir_all(&failed);
    let entries = fs::read_dir(&recover).ok()?;
    let mut names: Vec<String> = entries
        .flatten()
        .filter_map(|e| {
            let name = e.file_name().into_string().ok()?;
            let is_pak = name.ends_with(".pak") || name.ends_with(".paks");
            (is_pak && e.path().is_file()).then_some(name)
        })
        .collect();
    names.sort();
    let name = names.into_iter().next()?;
    let src = recover.join(&name);
    let used = done.join(&name);
    if move_overwrite(&src, &used).is_err() {
        log.log(&format!("cannot move {name} out of recover/; skipping"));
        return None;
    }
    sync_fs();
    log.log(&format!("flashing {name}"));
    Some(PendingUpgrade {
        name,
        path: used,
        failed_dir: failed,
        upgrade_pipe: paths.upgrade_pipe.clone(),
        log_path: log.path.clone(),
    })
}

/// Process `<mount>/ringer/recover/`: restore config/cert and take the
/// first PAK to `done/`. No recover directory means nothing to do.
pub fn recover_card_files(paths: &Paths, mount: &Path, log: &RecoverLog) -> Option<PendingUpgrade> {
    let root = mount.join("ringer");
    if !root.join("recover").is_dir() {
        return None;
    }
    restore_files(paths, mount, log);
    take_pak(paths, mount, log)
}

/// Camera startup recovery before the config is chosen: check the card
/// detect GPIO, wait up to 20 s for the card to mount (mounting it ourselves
/// if needed), then restore files and take the recovery PAK. `None` means no
/// card, no mount, no recover directory or no PAK.
pub async fn recover_before_config(paths: &Paths) -> Option<PendingUpgrade> {
    if !card_present(paths) {
        return None;
    }
    let log = RecoverLog::new(paths);
    let Some(mount) = wait_for_mount(paths, MOUNT_WAIT).await else {
        log.log("/mnt/sda not mounted; skipping");
        return None;
    };
    recover_card_files(paths, &mount, &log)
}

async fn wait_for_pipe(path: &Path, limit: Duration) -> bool {
    let deadline = Instant::now() + limit;
    loop {
        if path.exists() {
            return true;
        }
        let now = Instant::now();
        if now >= deadline {
            return false;
        }
        tokio::time::sleep(MOUNT_POLL.min(deadline - now)).await;
    }
}

fn fail_pending(pending: &PendingUpgrade, log: &RecoverLog) {
    let dest = pending.failed_dir.join(&pending.name);
    let _ = move_overwrite(&pending.path, &dest);
    log.log(&format!(
        "upgrade failed for {}; moved it to failed/",
        pending.name
    ));
    sync_fs();
}

/// Background firmware recovery over the Device's own bus: wait for the bus,
/// wait up to 20 s for `/dev/UPGRADE_PIP`, then stage the PAK up to 3 times
/// (2 s apart). An accepted upgrade logs that the camera will reboot; a
/// failed one moves the PAK to `failed/`.
pub async fn flash_pending(bus: Bus, pending: PendingUpgrade) {
    let log = RecoverLog {
        path: pending.log_path.clone(),
    };
    // The bridge starts before device; the bus client reconnects on its own,
    // so wait as long as that takes rather than failing a good image.
    while let Err(e) = config::wait_connected_for(&bus, BUS_WAIT).await {
        log.log(&format!("waiting for the bus: {e:#}"));
    }
    if !wait_for_pipe(&pending.upgrade_pipe, PIPE_WAIT).await {
        log.log(&format!("{} not ready", pending.upgrade_pipe.display()));
        fail_pending(&pending, &log);
        return;
    }
    let mut accepted = false;
    for attempt in 1..=STAGE_TRIES {
        let log_cb = log.clone();
        let name = pending.name.clone();
        let res = upgrade::stage_progress(&bus, &pending.path, move |sent, total, percent| {
            if sent == 0 {
                log_cb.log(&format!("uploading {name} ({total} bytes)"));
            } else if percent > 0 {
                log_cb.log(&format!("uploading {name}: {sent}/{total} ({percent}%)"));
            }
        })
        .await;
        match res {
            Ok(()) => {
                accepted = true;
                break;
            }
            Err(e) => {
                log.log(&format!(
                    "upgrade attempt {attempt} failed for {}: {e:#}",
                    pending.name
                ));
                if attempt < STAGE_TRIES {
                    tokio::time::sleep(STAGE_RETRY).await;
                }
            }
        }
    }
    if accepted {
        log.log(&format!(
            "upgrade accepted for {}; the camera will reboot",
            pending.name
        ));
        sync_fs();
    } else {
        fail_pending(&pending, &log);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::fs::PermissionsExt as _;

    fn temp(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "ringer-recover-{}-{}-{}",
            name,
            std::process::id(),
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn card_detect_gpio() {
        let root = temp("gpio");
        let paths = Paths::rooted(&root);
        assert!(!card_present(&paths));
        fs::create_dir_all(paths.sd_gpio.parent().unwrap()).unwrap();
        fs::write(&paths.sd_gpio, "1\n").unwrap();
        assert!(!card_present(&paths));
        fs::write(&paths.sd_gpio, "0\n").unwrap();
        assert!(card_present(&paths));
        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn restores_config_and_cert_and_moves_pak_before_flashing() {
        let root = temp("restore");
        let paths = Paths::rooted(&root);
        let root_card = paths.sd_mount.join("ringer");
        let recover = root_card.join("recover");
        let done = root_card.join("done");
        let failed = root_card.join("failed");
        fs::create_dir_all(&recover).unwrap();
        fs::create_dir_all(&done).unwrap();
        fs::write(recover.join("ringer.toml"), "name = \"restored\"\n").unwrap();
        fs::write(recover.join("cert.pem"), "CERT").unwrap();
        fs::write(recover.join("a.paks"), "PAK-A").unwrap();
        fs::write(recover.join("b.pak"), "PAK-B").unwrap();
        fs::write(recover.join("notes.txt"), "ignore").unwrap();
        // Older copies in done/ must be overwritten.
        fs::write(done.join("cert.pem"), "OLD CERT").unwrap();
        fs::write(done.join("a.paks"), "OLD PAK").unwrap();

        let log = RecoverLog::new(&paths);
        let pending = recover_card_files(&paths, &paths.sd_mount, &log).expect("pak pending");

        assert_eq!(pending.name, "a.paks");
        assert_eq!(pending.path, done.join("a.paks"));
        assert_eq!(pending.failed_dir, failed);
        assert_eq!(pending.upgrade_pipe, paths.upgrade_pipe);
        assert_eq!(fs::read_to_string(&pending.path).unwrap(), "PAK-A");
        assert!(!recover.join("a.paks").exists());
        assert_eq!(fs::read_to_string(recover.join("b.pak")).unwrap(), "PAK-B");
        assert!(recover.join("notes.txt").exists());

        assert_eq!(
            fs::read_to_string(&paths.para_config).unwrap(),
            "name = \"restored\"\n"
        );
        assert_eq!(fs::read_to_string(&paths.para_cert).unwrap(), "CERT");
        let mode = fs::metadata(&paths.para_cert).unwrap().permissions().mode() & 0o777;
        assert_eq!(mode, 0o600);
        assert!(!recover.join("ringer.toml").exists());
        assert!(!recover.join("cert.pem").exists());
        assert_eq!(
            fs::read_to_string(done.join("ringer.toml")).unwrap(),
            "name = \"restored\"\n"
        );
        assert_eq!(fs::read_to_string(done.join("cert.pem")).unwrap(), "CERT");
        assert!(done.join("ringer.toml").is_file());
        assert!(!paths.para_config.with_file_name("ringer.toml.tmp").exists());
        assert!(!paths.para_cert.with_file_name("cert.pem.tmp").exists());

        // recover.log has timestamped lines for every step.
        let text = fs::read_to_string(&paths.recover_log).unwrap();
        for needle in [
            "ringer-recover: restored ringer.toml",
            "ringer-recover: restored cert.pem",
            "ringer-recover: flashing a.paks",
        ] {
            assert!(text.contains(needle), "{needle} missing from:\n{text}");
        }
        for line in text.lines() {
            assert!(
                line.len() >= 19 && &line[4..5] == "-" && &line[10..11] == "T",
                "bad timestamp line: {line}"
            );
        }

        fail_pending(&pending, &log);
        assert!(!done.join("a.paks").exists());
        assert_eq!(fs::read_to_string(failed.join("a.paks")).unwrap(), "PAK-A");

        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn no_recover_dir_does_nothing() {
        let root = temp("empty");
        let paths = Paths::rooted(&root);
        fs::create_dir_all(&paths.sd_mount).unwrap();
        let log = RecoverLog::new(&paths);
        assert!(recover_card_files(&paths, &paths.sd_mount, &log).is_none());
        assert!(!paths.sd_mount.join("ringer/done").exists());
        assert!(!paths.para_dir.exists());
        let _ = fs::remove_dir_all(&root);
    }

    #[tokio::test]
    async fn early_recovery_uses_card_detect_and_mount() {
        let root = temp("early");
        let paths = Paths::rooted(&root);
        fs::create_dir_all(paths.sd_gpio.parent().unwrap()).unwrap();
        fs::write(&paths.sd_gpio, "0\n").unwrap();
        fs::create_dir_all(&paths.sd_mount).unwrap();
        let recover = paths.sd_mount.join("ringer/recover");
        fs::create_dir_all(&recover).unwrap();
        fs::write(recover.join("cert.pem"), "CERT").unwrap();
        let pending = recover_before_config(&paths).await;
        assert!(pending.is_none());
        assert_eq!(fs::read_to_string(&paths.para_cert).unwrap(), "CERT");
        let _ = fs::remove_dir_all(&root);
    }
}
