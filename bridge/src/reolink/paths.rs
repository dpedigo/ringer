//! The camera's on-disk layout, in one place.
//!
//! On the camera (`/dev/ROUT` exists) the bridge runs with no arguments from
//! BusyBox init, so these are its defaults: the message bus, the config and
//! certificate restored from the SD card or built into the image, the state
//! file, the RAM log and control socket, and the SD recovery layout.
//! [`Paths::camera`] is the real camera; [`Paths::rooted`] puts the same
//! layout under another directory for tests.

use std::ffi::OsString;
use std::path::{Path, PathBuf};

/// The camera's layout under `root` (`/` on the camera).
#[derive(Debug, Clone)]
pub struct Paths {
    root: PathBuf,
    /// `/dev/ROUT`: the internal message bus.
    pub bus: PathBuf,
    /// `/dev/UPGRADE_PIP`: the stock `upgrade` process's upload socket.
    pub upgrade_pipe: PathBuf,
    /// `/dev/hd/sda1`, `/dev/mmcblk1p1`: block devices recovery tries to mount.
    pub hd_sda1: PathBuf,
    pub mmcblk1p1: PathBuf,
    /// `/sys/class/gpio/gpio171/value`: SD card detect (0 = present).
    pub sd_gpio: PathBuf,
    /// The config and optional certificate built into the image.
    pub etc_config: PathBuf,
    pub etc_cert: PathBuf,
    /// `/mnt/para/ringer`: state, certificate, restored config and
    /// recovery log; survives reboots and updates.
    pub para_dir: PathBuf,
    pub para_config: PathBuf,
    pub para_cert: PathBuf,
    pub state: PathBuf,
    pub recover_log: PathBuf,
    /// The RAM log.
    pub log_current: PathBuf,
    pub log_previous: PathBuf,
    /// Written at each start, to throttle BusyBox init's immediate respawn.
    pub started: PathBuf,
    pub ctl_socket: PathBuf,
    /// `/mnt/sda`: the SD card mount point.
    pub sd_mount: PathBuf,
}

impl Paths {
    pub fn camera() -> Self {
        Self::rooted("/")
    }

    pub fn rooted(root: impl AsRef<Path>) -> Self {
        let root = root.as_ref().to_path_buf();
        let at = |rel: &str| root.join(rel);
        Paths {
            bus: at("dev/ROUT"),
            upgrade_pipe: at("dev/UPGRADE_PIP"),
            hd_sda1: at("dev/hd/sda1"),
            mmcblk1p1: at("dev/mmcblk1p1"),
            sd_gpio: at("sys/class/gpio/gpio171/value"),
            etc_config: at("etc/ringer/ringer.toml"),
            etc_cert: at("etc/ringer/cert.pem"),
            para_dir: at("mnt/para/ringer"),
            para_config: at("mnt/para/ringer/ringer.toml"),
            para_cert: at("mnt/para/ringer/cert.pem"),
            state: at("mnt/para/ringer/state.json"),
            recover_log: at("mnt/para/ringer/recover.log"),
            log_current: at("mnt/tmp/ringer/current"),
            log_previous: at("mnt/tmp/ringer/previous"),
            started: at("mnt/tmp/ringer/started"),
            ctl_socket: at("mnt/tmp/ringer/ctl.sock"),
            sd_mount: at("mnt/sda"),
            root,
        }
    }

    pub fn is_camera_root(&self) -> bool {
        self.root == Path::new("/")
    }

    /// Camera mode: `/dev/ROUT` exists.
    pub fn on_camera(&self) -> bool {
        self.bus.exists()
    }

    /// The default config: one restored from the SD card to para, else the
    /// one built into the image, else none.
    pub fn config(&self) -> Option<PathBuf> {
        if self.para_config.is_file() {
            Some(self.para_config.clone())
        } else if self.etc_config.is_file() {
            Some(self.etc_config.clone())
        } else {
            None
        }
    }

    /// Copy the image's certificate (`build.sh --cert`) to para when para has
    /// none, so the identity stays with the adoption and later images need
    /// not carry it. A failure leaves [`Paths::cert`] on the image's copy.
    pub fn keep_image_cert(&self) {
        if self.para_cert.exists() || !self.etc_cert.is_file() {
            return;
        }
        let r = std::fs::read(&self.etc_cert)
            .and_then(|pem| crate::fsutil::write_private_atomic(&self.para_cert, &pem));
        match r {
            Ok(()) => tracing::info!(
                from = %self.etc_cert.display(),
                to = %self.para_cert.display(),
                "kept the image's certificate on para"
            ),
            Err(e) => tracing::warn!("keeping the image's certificate on para: {e}"),
        }
    }

    /// The default certificate: para's if it exists, else the image's if it
    /// exists, else para's path for `load_or_create_cert` to create.
    pub fn cert(&self) -> PathBuf {
        if self.para_cert.is_file() {
            self.para_cert.clone()
        } else if self.etc_cert.is_file() {
            self.etc_cert.clone()
        } else {
            self.para_cert.clone()
        }
    }

    /// Camera-mode defaults passed to the parser before the config file and
    /// the command line, so both override them.
    pub fn default_flags(&self) -> Vec<OsString> {
        let flag = |name: &str, value: &Path| {
            OsString::from(format!("--{name}={}", value.to_string_lossy()))
        };
        vec![
            flag("reolink-bus", &self.bus),
            flag("state", &self.state),
            flag("cert", &self.cert()),
            flag("ctl-socket", &self.ctl_socket),
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temp(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "ringer-paths-{}-{}-{}",
            name,
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn camera_layout_and_rooted_layout() {
        let cam = Paths::camera();
        assert_eq!(cam.bus, PathBuf::from("/dev/ROUT"));
        assert_eq!(
            cam.para_config,
            PathBuf::from("/mnt/para/ringer/ringer.toml")
        );
        assert_eq!(cam.ctl_socket, PathBuf::from("/mnt/tmp/ringer/ctl.sock"));
        assert_eq!(cam.state, PathBuf::from("/mnt/para/ringer/state.json"));
        assert_eq!(cam.log_current, PathBuf::from("/mnt/tmp/ringer/current"));
        assert_eq!(cam.log_previous, PathBuf::from("/mnt/tmp/ringer/previous"));
        assert!(cam.is_camera_root());

        let root = temp("layout");
        let p = Paths::rooted(&root);
        assert_eq!(p.bus, root.join("dev/ROUT"));
        assert_eq!(p.sd_gpio, root.join("sys/class/gpio/gpio171/value"));
        assert_eq!(p.para_cert, root.join("mnt/para/ringer/cert.pem"));
        assert!(!p.is_camera_root());
        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn config_and_cert_prefer_para_then_etc() {
        let root = temp("select");
        let p = Paths::rooted(&root);
        assert_eq!(p.config(), None);
        assert_eq!(p.cert(), p.para_cert);

        std::fs::create_dir_all(p.etc_config.parent().unwrap()).unwrap();
        std::fs::write(&p.etc_config, "x").unwrap();
        std::fs::write(&p.etc_cert, "cert").unwrap();
        assert_eq!(p.config(), Some(p.etc_config.clone()));
        assert_eq!(p.cert(), p.etc_cert);
        p.keep_image_cert();
        assert_eq!(std::fs::read(&p.para_cert).unwrap(), b"cert");
        assert_eq!(p.cert(), p.para_cert);

        std::fs::create_dir_all(&p.para_dir).unwrap();
        std::fs::write(&p.para_config, "x").unwrap();
        std::fs::write(&p.para_cert, "cert").unwrap();
        assert_eq!(p.config(), Some(p.para_config.clone()));
        assert_eq!(p.cert(), p.para_cert);

        let flags: Vec<String> = p
            .default_flags()
            .into_iter()
            .map(|f| f.to_string_lossy().into_owned())
            .collect();
        assert!(flags.contains(&format!("--reolink-bus={}", p.bus.display())));
        assert!(flags.contains(&format!("--state={}", p.state.display())));
        assert!(flags.contains(&format!("--cert={}", p.para_cert.display())));
        assert!(flags.contains(&format!("--ctl-socket={}", p.ctl_socket.display())));
        let _ = std::fs::remove_dir_all(&root);
    }
}
