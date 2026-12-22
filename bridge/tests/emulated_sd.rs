//! End-to-end tests of the SD card paths in the emulated camera
//! (`firmware/qemu/boot.sh --sd`): recovery from `/ringer/recover/` on the
//! card, and an update with `firmware/install.py` over SSH. Both install a
//! second image and check that the camera reboots into it, which takes the
//! emulator's watchdog reset and U-Boot writing the staged update.
//!
//! Skips (passes with `skipped: ...`) unless the emulated tests can run and
//! sfdisk, dosfstools and mtools are present. Ignored by default: each builds
//! two images and boots the emulator three times (~10 minutes).

mod common;

use common::emulator::{
    build_image, key_paths, make_sd_card, pick_ports, prepare_flash, run_checked, sd_put, test_dir,
    unavailable, Boot, Emu,
};
use common::{on_path, repo_dir, tail, which};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::{Duration, Instant};

/// From staging an update to the camera running it: the watchdog reset
/// (~4 minutes), U-Boot writing the partitions and the boot after.
const REINSTALL: Duration = Duration::from_secs(900);

fn sd_unavailable() -> Option<String> {
    if let Some(why) = unavailable(&["firmware/install.py"]) {
        return Some(why);
    }
    for tool in ["sfdisk", "mkfs.fat", "mcopy", "mmd"] {
        if !on_path(tool) {
            return Some(format!("{tool} not found on PATH (the SD card)"));
        }
    }
    None
}

/// An image whose built-in config names it, so the running one can be told.
fn image(dir: &Path, name: &str, file: &str) -> PathBuf {
    let (_key, pubkey) = key_paths();
    let cfg = dir.join(format!("{name}.toml"));
    std::fs::write(&cfg, format!("name = \"{name}\"\n")).unwrap();
    let pak = dir.join(file);
    build_image(dir, &pubkey, &cfg, &pak);
    pak
}

/// Wait until the camera runs the image named `name`.
fn wait_running(emu: &Emu, name: &str) {
    let want = format!("name = \"{name}\"");
    let deadline = Instant::now() + REINSTALL;
    loop {
        if let Some(cfg) = emu.ssh("cat /etc/ringer/ringer.toml") {
            if cfg.contains(&want) {
                return;
            }
        }
        if Instant::now() >= deadline {
            panic!(
                "the camera didn't come up running {name}; console tail:\n{}",
                tail(&emu.console_log(), 40)
            );
        }
        std::thread::sleep(Duration::from_secs(5));
    }
}

fn sh(emu: &Emu, cmd: &str) -> String {
    emu.ssh(cmd)
        .unwrap_or_else(|| panic!("running `{cmd}` over SSH"))
}

/// A file's size on the card, once the card is mounted (after a reboot it
/// comes up after SSH). From the directory entry: reading 40 MB through the
/// emulated SD host outlasts an SSH command's timeout.
fn card_size(emu: &Emu, path: &str) -> u64 {
    let deadline = Instant::now() + Duration::from_secs(120);
    while emu.ssh("grep -q ' /mnt/sda ' /proc/mounts").is_none() {
        assert!(Instant::now() < deadline, "the card wasn't mounted");
        std::thread::sleep(Duration::from_secs(2));
    }
    let ls = sh(emu, &format!("ls -ln {path}"));
    ls.split_whitespace()
        .nth(4)
        .and_then(|n| n.parse().ok())
        .unwrap_or_else(|| panic!("no size for {path} in: {ls}"))
}

fn read(emu: &Emu, path: &str) -> String {
    sh(emu, &format!("cat {path}"))
}

#[test]
#[ignore = "builds two images and boots the emulated camera three times; ~10 minutes"]
fn recovery_from_the_sd_card() {
    if let Some(why) = sd_unavailable() {
        eprintln!("skipped: {why}");
        return;
    }
    let (dir, _cleanup) = test_dir();
    let first = image(&dir, "Image A", "a.pak");
    let second = image(&dir, "Image B", "DB_566128M5MP_W.b.pak");
    prepare_flash(&dir, &first);

    // The config the card restores to para, over either image's own.
    let card = dir.join("sd.img");
    make_sd_card(&card);
    let restored = dir.join("restored.toml");
    std::fs::write(&restored, "name = \"Restored\"\n").unwrap();
    sd_put(&card, &restored, "/ringer/recover/ringer.toml");
    sd_put(&card, &second, "/ringer/recover/DB_566128M5MP_W.b.pak");

    let emu = Emu::boot(
        &dir,
        &first,
        pick_ports(),
        Boot {
            sd: Some(&card),
            ..Boot::default()
        },
    );
    wait_running(&emu, "Image B");
    assert!(
        emu.console_log().contains("begin update imgs"),
        "U-Boot didn't install the update"
    );

    assert_eq!(
        read(&emu, "/mnt/para/ringer/ringer.toml"),
        "name = \"Restored\"\n"
    );
    assert_eq!(
        card_size(&emu, "/mnt/sda/ringer/done/DB_566128M5MP_W.b.pak"),
        std::fs::metadata(&second).unwrap().len(),
        "done/ doesn't hold the image"
    );
    assert_eq!(
        read(&emu, "/mnt/sda/ringer/done/ringer.toml"),
        "name = \"Restored\"\n"
    );
    let left = sh(&emu, "ls -A /mnt/sda/ringer/recover /mnt/sda/ringer/failed");
    assert!(
        !left.contains("ringer.toml") && !left.contains(".pak"),
        "files left in recover/ or failed/:\n{left}"
    );
    let log = read(&emu, "/mnt/para/ringer/recover.log");
    for line in [
        "restored ringer.toml",
        "flashing DB_566128M5MP_W.b.pak",
        "upgrade accepted for DB_566128M5MP_W.b.pak",
    ] {
        assert!(log.contains(line), "recover.log has no '{line}':\n{log}");
    }
    emu.stop();
}

#[test]
#[ignore = "builds two images and boots the emulated camera three times; ~10 minutes"]
fn update_with_install_py() {
    if let Some(why) = sd_unavailable() {
        eprintln!("skipped: {why}");
        return;
    }
    let (dir, _cleanup) = test_dir();
    let first = image(&dir, "Image A", "a.pak");
    // install.py installs a *.ringer.pak as it is, without building.
    let second = image(&dir, "Image B", "DB_566128M5MP_W.ringer.pak");
    prepare_flash(&dir, &first);

    // boot.sh makes the empty card.
    let card = dir.join("sd.img");
    let ports = pick_ports();
    let emu = Emu::boot(
        &dir,
        &first,
        ports,
        Boot {
            sd: Some(&card),
            ..Boot::default()
        },
    );
    emu.wait_ssh(Duration::from_secs(180));

    // install.py's ssh and scp, kept away from the user's known_hosts: each
    // run's camera has a new host key on a reused port.
    let bin = dir.join("bin");
    std::fs::create_dir_all(&bin).unwrap();
    for tool in ["ssh", "scp"] {
        let real = which(tool).unwrap_or_else(|| panic!("{tool} not on PATH"));
        let wrapper = bin.join(tool);
        std::fs::write(
            &wrapper,
            format!(
                "#!/bin/sh\nexec {} -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR \"$@\"\n",
                real.display()
            ),
        )
        .unwrap();
        use std::os::unix::fs::PermissionsExt as _;
        std::fs::set_permissions(&wrapper, std::fs::Permissions::from_mode(0o755)).unwrap();
    }
    let path = format!("{}:{}", bin.display(), std::env::var("PATH").unwrap());
    run_checked(
        "firmware/install.py",
        Command::new(repo_dir().join("firmware/install.py"))
            .env("PATH", path)
            .arg("127.0.0.1")
            .arg(&second)
            .args(["--ssh-port", &ports.ssh.to_string()])
            .args(["--https-port", &ports.adopt.to_string()])
            .args(["--bc-port", &ports.bc.to_string()]),
    );

    // install.py returns once the camera answers with a new boot id.
    wait_running(&emu, "Image B");
    assert!(
        emu.console_log().contains("begin update imgs"),
        "U-Boot didn't install the update"
    );
    assert_eq!(
        card_size(&emu, "/mnt/sda/ringer/DB_566128M5MP_W.ringer.pak"),
        std::fs::metadata(&second).unwrap().len(),
        "the image on the card isn't the one sent"
    );
    emu.stop();
}
