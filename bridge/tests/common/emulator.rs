//! The emulated camera for the end-to-end tests (`emulated.rs`,
//! `emulated_scene.rs`): building the direct image, preparing the flash,
//! booting `firmware/qemu/boot.sh`, and reaching the guest over SSH.

use super::{adopt, has_container_engine, on_path, repo_dir, tail, Conn, FakeProtect};
use serde_json::{json, Value};
use std::fs::File;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};
use tokio::io::AsyncReadExt;

#[derive(Clone, Copy)]
pub struct Ports {
    pub ssh: u16,
    pub adopt: u16,
    pub bc: u16,
    pub talkback: u16,
}

/// Three free TCP host ports and one free UDP port for one emulator boot.
/// qemu binds them only after boot.sh has repacked the image, so they come
/// from below Linux's ephemeral range (32768 up): a port 0 bind would hand
/// out one that a parallel test's outgoing ssh can take in the meantime.
/// A process-wide counter, seeded from the pid, keeps parallel tests apart.
pub fn pick_ports() -> Ports {
    use std::sync::atomic::{AtomicU32, Ordering};
    const LOW: u32 = 20000;
    const SPAN: u32 = 12000;
    static NEXT: AtomicU32 = AtomicU32::new(0);
    let seed = std::process::id() * 97 % SPAN;
    let free = |udp: bool| -> u16 {
        for _ in 0..SPAN {
            let port = (LOW + (seed + NEXT.fetch_add(1, Ordering::Relaxed)) % SPAN) as u16;
            let ok = if udp {
                std::net::UdpSocket::bind(("127.0.0.1", port)).is_ok()
            } else {
                std::net::TcpListener::bind(("127.0.0.1", port)).is_ok()
            };
            if ok {
                return port;
            }
        }
        panic!("no free port in {LOW}..{}", LOW + SPAN);
    };
    Ports {
        ssh: free(false),
        adopt: free(false),
        bc: free(false),
        talkback: free(true),
    }
}

pub fn find_stock_pak() -> Option<PathBuf> {
    if let Some(p) = std::env::var_os("REOLINK_PAK") {
        let p = PathBuf::from(p);
        return p.is_file().then_some(p);
    }
    let dir = repo_dir().join("firmware/fw");
    let mut paks: Vec<PathBuf> = std::fs::read_dir(dir)
        .ok()?
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|x| x == "pak"))
        .collect();
    paks.sort();
    paks.into_iter().next()
}

/// Fail the test when the emulated tests can't run here. They only run when
/// asked for (`--ignored`), so skipping would pass for a run that never was.
pub fn require_emulator() {
    assert!(
        find_stock_pak().is_some(),
        "no stock firmware .pak in firmware/fw (or REOLINK_PAK)"
    );
    assert!(has_container_engine(), "neither podman nor docker on PATH");
    for tool in ["ssh", "ssh-keygen"] {
        assert!(on_path(tool), "{tool} not found on PATH");
    }
}

/// A command that runs in the emulator's container, with the directories of
/// `paths` mounted.
fn in_container(paths: &[&Path]) -> Command {
    let mut cmd = Command::new(repo_dir().join("firmware/container.sh"));
    for p in paths {
        cmd.arg("-p").arg(p);
    }
    cmd
}

/// The test SSH key pair (made on first use), as (private, public).
pub fn key_paths() -> (PathBuf, PathBuf) {
    let dir = repo_dir().join("firmware/work/qemu/ssh");
    let key = dir.join("id_ed25519");
    let pubkey = dir.join("id_ed25519.pub");
    if !key.is_file() || !pubkey.is_file() {
        std::fs::create_dir_all(&dir).unwrap();
        let out = Command::new("ssh-keygen")
            .args(["-q", "-t", "ed25519", "-N", "", "-C", "ringer-qemu", "-f"])
            .arg(&key)
            .output()
            .expect("ssh-keygen");
        assert!(out.status.success(), "ssh-keygen failed: {out:?}");
    }
    (key, pubkey)
}

pub fn run_checked(what: &str, cmd: &mut Command) {
    let out = cmd
        .output()
        .unwrap_or_else(|e| panic!("running {what}: {e}"));
    if !out.status.success() {
        panic!(
            "{what} failed ({})\nstdout:\n{}\nstderr:\n{}",
            out.status,
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
    }
}

/// Build the direct image from the stock `.pak` with `cfg`, letting in
/// `pubkey` over SSH, into `pak`.
pub fn build_image(dir: &Path, pubkey: &Path, cfg: &Path, pak: &Path) {
    let stock = find_stock_pak().unwrap();
    let mut cmd = Command::new(repo_dir().join("firmware/image/build.sh"));
    cmd.env("IMAGE_WORK", dir.join("image-work"))
        .arg("--ssh")
        .arg(pubkey)
        .arg("--config")
        .arg(cfg)
        .arg(&stock)
        .arg(pak);
    run_checked("firmware/image/build.sh", &mut cmd);
}

/// An empty SD card image, as `boot.sh --sd` makes one (mtools reaches it
/// as `img@@1M`).
pub fn make_sd_card(img: &Path) {
    run_checked(
        "firmware/qemu/boot.sh --make-sd",
        Command::new(repo_dir().join("firmware/qemu/boot.sh"))
            .arg("--make-sd")
            .arg(img),
    );
}

/// Copy `src` onto the card as `dest` (an absolute path on the card, its
/// directories made as needed). Only while no emulator has the card.
pub fn sd_put(img: &Path, src: &Path, dest: &str) {
    let fs = format!("{}@@1M", img.display());
    let parent = Path::new(dest).parent().unwrap();
    let mut dir = PathBuf::from("/");
    for part in parent.components().skip(1) {
        dir.push(part);
        // Fails when the directory is there already.
        let _ = in_container(&[img])
            .arg("mmd")
            .args(["-i", &fs])
            .arg(format!("::{}", dir.display()))
            .output();
    }
    run_checked(
        "mcopy",
        in_container(&[img, src])
            .arg("mcopy")
            .args(["-o", "-i", &fs])
            .arg(src)
            .arg(format!("::{dest}")),
    );
}

/// The pid boot.sh wrote to `pidfile`.
fn read_pid(pidfile: &Path) -> Option<i32> {
    std::fs::read_to_string(pidfile).ok()?.trim().parse().ok()
}

/// `f` with an exclusive lock, if no one else has it. It lasts as long as the
/// returned file, or the process.
fn try_lock(f: File) -> Option<File> {
    f.try_lock().is_ok().then_some(f)
}

/// How long to wait for something the camera does in a second or two: an
/// emulated one has little CPU to spare.
pub const SLOW: Duration = Duration::from_secs(60);

/// CPU threads an emulator slot takes: up to three used, and some left over.
const SLOT_CPUS: f64 = 5.0;
/// CPU threads an emulator uses, about.
const EMULATOR_CPUS: f64 = 2.5;

/// How many CPU threads nothing used over the last second; None without a
/// /proc/stat.
fn idle_cpus() -> Option<f64> {
    let read = || {
        let stat = std::fs::read_to_string("/proc/stat").ok()?;
        let t: Vec<f64> = stat
            .lines()
            .next()?
            .split_whitespace()
            .skip(1)
            .take(8) // the rest is counted in these
            .map_while(|v| v.parse().ok())
            .collect();
        Some((t.get(3)? + t.get(4)?, t.iter().sum::<f64>()))
    };
    let (idle, total) = read()?;
    std::thread::sleep(Duration::from_secs(1));
    let (idle2, total2) = read()?;
    let cpus = std::thread::available_parallelism().ok()?.get() as f64;
    Some((idle2 - idle) / (total2 - total).max(1.0) * cpus)
}

/// Wait for one of this machine's emulator slots, shared by every test process.
/// One short of CPU misses the tests' timeouts, so there are as many as fit
/// next to what else is running, and always one. `REOLINK_EMU_JOBS` sets how
/// many there are.
fn emulator_slot() -> File {
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    let (jobs, fixed) = match std::env::var("REOLINK_EMU_JOBS") {
        Ok(v) => (v.parse().expect("REOLINK_EMU_JOBS is a number"), true),
        Err(_) => ((threads as f64 / SLOT_CPUS) as usize, false),
    };
    let uid = unsafe { libc::getuid() };
    let slot = |n: usize| {
        let path = std::env::temp_dir().join(format!("ringer-emu-slot-{uid}-{n}"));
        File::create(&path).unwrap_or_else(|e| panic!("creating {}: {e}", path.display()))
    };
    let mut told = false;
    loop {
        let fit = match idle_cpus() {
            Some(idle) if !fixed => {
                let running = (0..jobs).filter(|&n| try_lock(slot(n)).is_none()).count();
                let free = idle + running as f64 * EMULATOR_CPUS;
                jobs.min((free / SLOT_CPUS) as usize)
            }
            _ => jobs,
        };
        if let Some(f) = (0..fit.max(1)).find_map(|n| try_lock(slot(n))) {
            return f;
        }
        if !told {
            eprintln!(
                "waiting for another emulator test to end, or for free CPUs \
                 (REOLINK_EMU_JOBS=<n> runs n at a time regardless)"
            );
            told = true;
        }
        std::thread::sleep(Duration::from_millis(500));
    }
}

/// Kept runs of tests that failed, besides the ones running.
const KEEP_RUNS: usize = 3;

/// Remove all but the newest [`KEEP_RUNS`] directories of tests that are over
/// (~600 MB each), and stop any emulator one left running.
fn clean_old_runs() {
    let Ok(entries) = std::fs::read_dir(std::env::temp_dir()) else {
        return;
    };
    let mut old: Vec<(SystemTime, PathBuf, File)> = entries
        .filter_map(Result::ok)
        .filter(|e| e.file_name().to_string_lossy().starts_with("rp-emu-"))
        .filter_map(|e| {
            use std::os::unix::fs::MetadataExt as _;
            let meta = e.metadata().ok()?;
            if !meta.is_dir() || meta.uid() != unsafe { libc::getuid() } {
                return None;
            }
            // A running test has its directory locked.
            let lock = try_lock(File::open(e.path()).ok()?)?;
            Some((meta.modified().ok()?, e.path(), lock))
        })
        .collect();
    old.sort_by_key(|(modified, ..)| std::cmp::Reverse(*modified));
    for (i, (_, dir, _lock)) in old.iter().enumerate() {
        if let Some(pid) = read_pid(&dir.join("qemu.pid")) {
            let args = std::fs::read(format!("/proc/{pid}/cmdline")).unwrap_or_default();
            if String::from_utf8_lossy(&args).contains(&*dir.to_string_lossy()) {
                unsafe { libc::kill(pid, libc::SIGTERM) };
            }
        }
        if i >= KEEP_RUNS {
            let _ = std::fs::remove_dir_all(dir);
        }
    }
}

/// Wait for an emulator slot and make a temporary directory for one test, both
/// held until the guard drops; the directory is then removed if the test passed.
/// Short path: qemu's serial/monitor Unix sockets must be under 108 bytes.
pub fn test_dir() -> (PathBuf, RunGuard) {
    let slot = emulator_slot();
    clean_old_runs();
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_nanos());
    let dir = std::env::temp_dir().join(format!("rp-emu-{}-{nanos}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    // Another test's `clean_old_runs` can have it for a moment.
    let lock = File::open(&dir).unwrap();
    lock.lock().unwrap();
    let guard = RunGuard {
        dir: dir.clone(),
        lock,
        slot,
    };
    (dir, guard)
}

/// Build the direct image (build.sh builds the ARMv7 bridge too) with `cfg`
/// as `ringer.toml`, returning `dir/direct.pak`.
pub fn build_bridge_image(dir: &Path, cfg: &str) -> PathBuf {
    let (_key, pubkey) = key_paths();
    let cfg_path = dir.join("ringer.toml");
    std::fs::write(&cfg_path, cfg).unwrap();
    let pak = dir.join("direct.pak");
    build_image(dir, &pubkey, &cfg_path, &pak);
    pak
}

fn ssh_cmd(key: &Path, port: u16, cmd: &str) -> Option<String> {
    // `timeout`: qemu's host forward accepts TCP before the guest's
    // dropbear listens, so ssh would otherwise wait for a banner for a
    // long time and never retry.
    let control = std::env::temp_dir().join(format!("ringer-ssh-{port}"));
    let out = Command::new("timeout")
        .args([
            "20",
            "ssh",
            "-i",
            key.to_str().unwrap(),
            "-o",
            "StrictHostKeyChecking=no",
            "-o",
            "UserKnownHostsFile=/dev/null",
            "-o",
            "LogLevel=ERROR",
            "-o",
            "BatchMode=yes",
            "-o",
            "ConnectTimeout=2",
            // One connection for all of a test's commands: a login takes the
            // busy guest seconds, and the tests poll its log.
            "-o",
            "ControlMaster=auto",
            "-o",
            "ControlPersist=yes",
            "-o",
            &format!("ControlPath={}", control.display()),
            // Gives up a connection from before the camera reset.
            "-o",
            "ServerAliveInterval=5",
            "-p",
            &port.to_string(),
            "root@127.0.0.1",
            cmd,
        ])
        // The connection outlives the command, and would keep a pipe open.
        .stderr(Stdio::null())
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    Some(String::from_utf8_lossy(&out.stdout).into_owned())
}

#[derive(Default)]
pub struct Boot<'a> {
    /// A blank para (first boot), syncing once the router has formatted it.
    pub fresh: bool,
    /// Host networking (SSH and the bridge's ports forwarded).
    pub net: bool,
    /// Run this command in the guest after this many seconds.
    pub run_cmd: Option<(u64, &'a str)>,
    /// Capture the guest's audio output to this WAV file.
    pub audio_wav: Option<&'a Path>,
    /// The bridge's log filter (`RUST_LOG`).
    pub log_filter: Option<&'a str>,
    /// Feed this scene directory to the camera's sensor.
    pub scene: Option<&'a Path>,
    /// Put this card image (see [`make_sd_card`]) in the SD slot.
    pub sd: Option<&'a Path>,
}

/// A copy of `pak` for the emulator with `/mnt/tmp/serial_open` touched
/// before router starts. Router's `__wrap_printf` prints dots instead of its
/// log lines without it (the console log is unreadable). Emulator-only, like
/// boot.sh's root shell/key changes; the image `pak` is left alone.
fn emulator_pak(dir: &Path, pak: &Path) -> PathBuf {
    let out = dir.join("emulator-boot.pak");
    if out.is_file() {
        return out;
    }
    let repo = repo_dir();
    let work = dir.join("emulator-pak");
    let _ = std::fs::remove_dir_all(&work);
    run_checked(
        "pakfs unpack (emulator)",
        Command::new(repo.join("firmware/pakfs.sh"))
            .arg("unpack")
            .arg(pak)
            .arg(&work),
    );
    let trees = std::fs::read_dir(work.join("rootfs_tree")).unwrap();
    let tree = trees
        .filter_map(Result::ok)
        .map(|e| e.path().join("rootfs"))
        .find(|p| p.is_dir())
        .expect("rootfs tree in the emulator pak");
    let start = tree.join("etc/init.d/start_app");
    let text = std::fs::read_to_string(&start).unwrap();
    let old = "\n./router &\n";
    assert!(text.contains(old), "start_app has no ./router & line");
    std::fs::write(
        &start,
        text.replacen(old, "\ntouch /mnt/tmp/serial_open\n./router &\n", 1),
    )
    .unwrap();
    run_checked(
        "pakfs repack (emulator)",
        Command::new(repo.join("firmware/pakfs.sh"))
            .arg("repack")
            .arg(pak)
            .arg(&work)
            .arg(&out),
    );
    let _ = std::fs::remove_dir_all(&work);
    out
}

/// The emulator process and its boot.sh wrapper.
pub struct Emu {
    child: Child,
    pidfile: PathBuf,
    log: PathBuf,
    key: PathBuf,
    ssh_port: u16,
}

impl Emu {
    pub fn boot(dir: &Path, pak: &Path, ports: Ports, opts: Boot) -> Emu {
        let repo = repo_dir();
        let flash = dir.join("flash.bin");
        let run = dir.join("run");
        let pidfile = dir.join("qemu.pid");
        std::fs::create_dir_all(dir).unwrap();
        // This also makes the emulator's container the first time, which
        // outlasts any test's boot timeout.
        let pak = emulator_pak(dir, pak);
        let file = std::fs::File::create(dir.join("boot.log")).unwrap();
        let err = file.try_clone().unwrap();
        let mut cmd = Command::new(repo.join("firmware/qemu/boot.sh"));
        cmd.env("QEMU_FLASH", &flash)
            .env("QEMU_RUN_DIR", &run)
            .env("QEMU_PIDFILE", &pidfile)
            .env("QEMU_SSH_PORT", ports.ssh.to_string())
            .env("QEMU_ADOPT_PORT", ports.adopt.to_string())
            .env("QEMU_BC_PORT", ports.bc.to_string())
            .env("QEMU_TALKBACK_PORT", ports.talkback.to_string());
        if let Some(wav) = opts.audio_wav {
            cmd.env("QEMU_AUDIO_WAV", wav);
        }
        if let Some(f) = opts.log_filter {
            cmd.env("RINGER_RUST_LOG", f);
        }
        if opts.fresh {
            cmd.arg("--fresh");
            cmd.env("QEMU_FRESH_SYNC", "1");
        }
        if opts.net {
            cmd.arg("--net");
        }
        if let Some(scene) = opts.scene {
            cmd.arg("--scene").arg(scene);
        }
        if let Some(sd) = opts.sd {
            cmd.arg("--sd").arg(sd);
        }
        cmd.arg(&pak);
        if let Some((secs, command)) = opts.run_cmd {
            cmd.arg(secs.to_string()).arg(command);
        }
        cmd.stdin(Stdio::null())
            .stdout(Stdio::from(file))
            .stderr(Stdio::from(err));
        let child = cmd.spawn().expect("starting boot.sh");
        Emu {
            child,
            pidfile,
            log: run.join("console.log"),
            key: repo.join("firmware/work/qemu/ssh/id_ed25519"),
            ssh_port: ports.ssh,
        }
    }

    pub fn ssh(&self, cmd: &str) -> Option<String> {
        ssh_cmd(&self.key, self.ssh_port, cmd)
    }

    /// Like [`Emu::ssh`], without blocking the async runtime while the host
    /// ssh client runs.
    pub async fn ssh_async(&self, cmd: &str) -> Option<String> {
        let key = self.key.clone();
        let port = self.ssh_port;
        let cmd = cmd.to_string();
        tokio::task::spawn_blocking(move || ssh_cmd(&key, port, &cmd))
            .await
            .ok()
            .flatten()
    }

    pub fn wait_ssh(&self, timeout: Duration) {
        let deadline = Instant::now() + timeout;
        loop {
            if let Some(out) = self.ssh("echo ready") {
                if out.contains("ready") {
                    return;
                }
            }
            if Instant::now() >= deadline {
                panic!("timed out waiting for SSH in the emulator");
            }
            std::thread::sleep(Duration::from_millis(300));
        }
    }

    /// The bridge's log; None when the camera doesn't answer.
    fn try_bridge_log(&self) -> Option<String> {
        // The bridge keeps its current log plus the one before it; include
        // the old file first so markers survive a rotation.
        self.ssh("cat /mnt/tmp/ringer/previous /mnt/tmp/ringer/current 2>/dev/null; true")
    }

    /// The bridge's log, empty when the camera doesn't answer for a minute
    /// (one unanswered try would make a test count too few lines).
    pub fn bridge_log(&self) -> String {
        let deadline = Instant::now() + SLOW;
        loop {
            if let Some(log) = self.try_bridge_log() {
                return log;
            }
            if Instant::now() >= deadline {
                eprintln!("the emulator doesn't answer SSH: no bridge log");
                return String::new();
            }
            std::thread::sleep(Duration::from_millis(500));
        }
    }

    /// Keep the bridge's logs, and what its threads were doing, next to the
    /// console log.
    fn save_bridge_state(&self) {
        const STATE: &str = "date; uptime; \
            for t in /proc/$(pidof ringer)/task/*; do \
            cat $t/stat; cat $t/wchan; echo; done; \
            cat /mnt/tmp/ringer/previous /mnt/tmp/ringer/current 2>/dev/null; true";
        let Some(out) = self.ssh(STATE) else {
            eprintln!("the emulator doesn't answer SSH: bridge log not kept");
            return;
        };
        let path = self.log.with_file_name("bridge.log");
        match std::fs::write(&path, out) {
            Ok(()) => eprintln!("bridge log kept in {}", path.display()),
            Err(e) => eprintln!("bridge log not kept: {e}"),
        }
    }

    pub fn console_log(&self) -> String {
        let bytes = std::fs::read(&self.log).unwrap_or_default();
        String::from_utf8_lossy(&bytes).into_owned()
    }

    pub fn stop(mut self) {
        if let Some(pid) = read_pid(&self.pidfile) {
            unsafe {
                libc::kill(pid, libc::SIGTERM);
            }
            let deadline = Instant::now() + Duration::from_secs(5);
            while Path::new(&format!("/proc/{pid}")).exists() && Instant::now() < deadline {
                std::thread::sleep(Duration::from_millis(100));
            }
            if Path::new(&format!("/proc/{pid}")).exists() {
                unsafe {
                    libc::kill(pid, libc::SIGKILL);
                }
            }
        }
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

/// A test's directory and emulator slot (see [`test_dir`]). A failed test keeps
/// its directory for the logs, as does `REOLINK_EMU_KEEP`.
pub struct RunGuard {
    dir: PathBuf,
    /// Marks the directory as in use (`clean_old_runs`).
    lock: File,
    slot: File,
}

impl Drop for RunGuard {
    fn drop(&mut self) {
        if !std::thread::panicking() && std::env::var_os("REOLINK_EMU_KEEP").is_none() {
            let _ = std::fs::remove_dir_all(&self.dir);
        }
    }
}

impl Drop for Emu {
    fn drop(&mut self) {
        // The bridge logs to the camera's RAM, gone once the emulator stops.
        if std::thread::panicking() {
            self.save_bridge_state();
        }
        if let Some(pid) = read_pid(&self.pidfile) {
            unsafe {
                libc::kill(pid, libc::SIGTERM);
            }
        }
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

pub fn wait_log(emu: &Emu, what: &str, timeout: Duration, pred: impl Fn(&str) -> bool) -> String {
    let deadline = Instant::now() + timeout;
    loop {
        let log = emu.try_bridge_log().unwrap_or_default();
        if pred(&log) {
            return log;
        }
        if Instant::now() >= deadline {
            panic!(
                "timed out waiting for {what} in the bridge log; tail:\n{}",
                tail(&log, 40)
            );
        }
        std::thread::sleep(Duration::from_millis(500));
    }
}

/// Wait for SSH, the bus registration and the adoption endpoint, and check
/// that the bridge registered for the camera's event sources.
pub fn wait_bridge_ready(emu: &Emu) -> String {
    emu.wait_ssh(Duration::from_secs(180));
    let log = wait_log(
        emu,
        "bus registration and adoption endpoint",
        Duration::from_secs(90),
        |l| l.contains("bus: registered") && l.contains("adoption endpoint: waiting for Adopt"),
    );
    assert!(
        log.contains("registered for motion, AI, doorbell, day/night"),
        "bridge did not register on the bus"
    );
    log
}

/// Adopt the booted camera from `protect`, complete the hello and
/// paramAgreement, returning the MAC, connection, hello and agreement reply.
pub async fn adopt_and_hello(ports: Ports, protect: &FakeProtect) -> (String, Conn, Value, Value) {
    let console = format!("10.0.2.2:{}", protect.port());
    let reply = adopt(ports.adopt, &console).await;
    let mac = reply["mac"]
        .as_str()
        .expect("adoption reply MAC")
        .to_string();
    assert_eq!(mac.len(), 12, "camera MAC: {mac}");
    let mut c = tokio::time::timeout(SLOW, protect.accept())
        .await
        .expect("timed out waiting for the bridge's Protect connection");
    let hello = c.recv("ubnt_avclient_hello").await;
    assert_eq!(hello["payload"]["mac"], mac);
    let agreement = c.request("ubnt_avclient_paramAgreement", json!({})).await;
    (mac, c, hello, agreement)
}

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
pub fn spawn_media_drain(listener: tokio::net::TcpListener) -> Arc<MediaCounts> {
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
                    let mut off = 0;
                    while pending.len() >= off + 11 {
                        let kind = pending[off];
                        let size = u32::from_be_bytes([
                            0,
                            pending[off + 1],
                            pending[off + 2],
                            pending[off + 3],
                        ]) as usize;
                        let body_end = off + 11 + size;
                        let end = body_end + 4 + 16;
                        if pending.len() < end {
                            break;
                        }
                        let body = &pending[off + 11..body_end];
                        if kind == 9 {
                            c.video.fetch_add(1, Ordering::Relaxed);
                            if body.len() >= 2 && body[0] >> 4 == 1 && body[1] == 1 {
                                c.keyframes.fetch_add(1, Ordering::Relaxed);
                            }
                        } else if kind == 8 {
                            c.audio.fetch_add(1, Ordering::Relaxed);
                        }
                        off = end;
                    }
                    if off > 0 {
                        pending.drain(..off);
                    }
                }
            });
        }
    });
    counts
}

/// Start video1 to `media` from Protect's ChangeVideoSettings.
pub async fn start_video(c: &mut Conn, media_port: u16, name: &str) {
    let dest = format!("tcp://10.0.2.2:{media_port}");
    let reply = c
        .request(
            "ChangeVideoSettings",
            json!({
                "audio": {"bitRate": 64000, "volume": 100},
                "video": {
                    "video1": {
                        "fps": 15,
                        "bitRateVbrMax": 5_000_000,
                        "avSerializer": {
                            "destinations": [dest],
                            "parameters": {"streamName": name},
                            "type": "extendedFlv"
                        }
                    }
                }
            }),
        )
        .await;
    assert!(reply["video"]["video1"]["enabled"]
        .as_bool()
        .unwrap_or(false));
}

pub fn sp_populated(flash: &Path) -> bool {
    let Ok(mut f) = std::fs::File::open(flash) else {
        return false;
    };
    use std::io::{Read, Seek, SeekFrom};
    if f.seek(SeekFrom::Start(0x0440_0000)).is_err() {
        return false;
    }
    let mut buf = [0u8; 4096];
    let n = f.read(&mut buf).unwrap_or(0);
    buf[..n].windows(16).any(|w| w == b"<StaticParameter")
}

/// The flash must have a factory `sp` (from a first boot after `--fresh`)
/// before `device` starts. Prepare it when missing. A fresh boot has no
/// network yet (its para is blank until the router formats it), so SSH is not
/// available: boot.sh injects a serial-side helper that syncs once the
/// router has created para's config files and prints FRESH_SYNC_DONE.
pub fn prepare_flash(dir: &Path, pak: &Path) {
    let flash = dir.join("flash.bin");
    if sp_populated(&flash) {
        return;
    }
    let fresh = Boot {
        fresh: true,
        ..Boot::default()
    };
    let emu = Emu::boot(dir, pak, pick_ports(), fresh);
    let deadline = Instant::now() + Duration::from_secs(120);
    loop {
        if emu.console_log().contains("FRESH_SYNC_DONE") {
            break;
        }
        if Instant::now() >= deadline {
            panic!(
                "fresh boot did not create/sync para; console tail:\n{}",
                tail(&emu.console_log(), 30)
            );
        }
        std::thread::sleep(Duration::from_millis(300));
    }
    let deadline = Instant::now() + Duration::from_secs(15);
    while !sp_populated(&flash) && Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(200));
    }
    emu.stop();
    assert!(
        sp_populated(&flash),
        "fresh boot did not write the factory sp partition"
    );
}
