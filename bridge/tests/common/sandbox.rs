//! Run an integration test body against the stock Reolink firmware under qemu
//! in the bwrap sandbox (`firmware/sandbox/sandbox.sh`): `router` on
//! `/dev/ROUT`, and optionally `cgiserver.cgi` behind `fcgi.py` over HTTP.
//!
//! Outside the sandbox, [`run`] finds the extracted firmware, re-runs the test
//! binary inside `sandbox.sh` for the named test, and skips (passing) when the
//! firmware or the sandbox tools are missing. Inside, it starts the stock
//! processes, waits for them to answer, and kills them when the body ends.

use super::{fixture, on_path, repo_dir};
use ringer::reolink::bus;
use serde_json::{json, Value};
use std::fs::File;
use std::future::Future;
use std::net::TcpListener;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::Mutex;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

/// Set on the re-run inside the sandbox.
const MARKER: &str = "REOLINK_SANDBOX_INSIDE";
/// Override the firmware work directory (for checking the skip path).
const WORK_ENV: &str = "REOLINK_SANDBOX_WORK";
const ROUTER_READY: Duration = Duration::from_secs(30);
const CGI_READY: Duration = Duration::from_secs(60);
const EVENT_TIMEOUT: Duration = Duration::from_secs(10);

/// Serialises the sandbox runs: the FastCGI socket (`127.0.0.1:9527`) and the
/// qemu processes are shared by all tests in the binary.
static OUTSIDE: Mutex<()> = Mutex::new(());

#[derive(Clone, Copy, Default)]
pub struct Opts {
    /// Start the stock HTTP API (`cgiserver.cgi`) and serve it over HTTP.
    pub cgiserver: bool,
    /// Start the stock `upgrade` process too (with the fake MTD shim, so it
    /// can initialize without real flash and listen on `/dev/UPGRADE_PIP`).
    pub upgrade: bool,
}

pub struct Ctx {
    /// The stock router's socket (`/dev/ROUT`).
    pub bus: String,
    /// The stock HTTP API's base URL, with `cgiserver: true`.
    pub api: Option<String>,
    arm_sh: PathBuf,
}

impl Ctx {
    /// Broadcast a message with the stock `rpctool`, as `device` would.
    /// Message 8011 gets the zero padding to 1320 bytes that `cgiserver`
    /// requires.
    pub fn broadcast(&self, msg: u32, data: &[u8]) {
        let mut data = data.to_vec();
        if msg == 8011 && data.len() < 1320 {
            data.resize(1320, 0);
        }
        let hex: String = data.iter().map(|b| format!("{b:02x}")).collect();
        let out = Command::new(&self.arm_sh)
            .arg("./rpctool")
            .args(["-b", "-c", &msg.to_string(), "-m", &hex])
            .current_dir("/mnt/app")
            .output()
            .unwrap_or_else(|e| panic!("running rpctool: {e}"));
        if !out.status.success() {
            panic!(
                "rpctool {msg} failed ({}): {}",
                out.status,
                String::from_utf8_lossy(&out.stderr)
            );
        }
    }

    /// Broadcast `{u32 channel 0, u32 state}` (8005 motion, 8011 AI, 14016
    /// doorbell).
    pub fn broadcast_state(&self, msg: u32, state: u32) {
        let mut d = Vec::with_capacity(8);
        d.extend_from_slice(&0u32.to_le_bytes());
        d.extend_from_slice(&state.to_le_bytes());
        self.broadcast(msg, &d);
    }
}

pub async fn wait_for(what: &str, timeout: Duration, mut ok: impl FnMut() -> bool) {
    let deadline = tokio::time::Instant::now() + timeout;
    loop {
        if ok() {
            return;
        }
        if tokio::time::Instant::now() >= deadline {
            panic!("timed out waiting for {what}");
        }
        tokio::time::sleep(Duration::from_millis(50)).await;
    }
}

pub async fn next_event(
    rx: &mut tokio::sync::mpsc::UnboundedReceiver<ringer::camera::Event>,
) -> ringer::camera::Event {
    tokio::time::timeout(EVENT_TIMEOUT, rx.recv())
        .await
        .expect("timed out waiting for a bus event")
        .expect("bus event channel closed")
}

/// Run `body` against the stock firmware in the sandbox. Outside, skips
/// (passes) if the extracted firmware or `bwrap`/`qemu-arm` are missing;
/// otherwise re-runs this test binary inside `sandbox.sh` for `test_name`.
pub async fn run<F, Fut>(test_name: &str, opts: Opts, body: F)
where
    F: FnOnce(Ctx) -> Fut,
    Fut: Future<Output = ()>,
{
    if std::env::var_os(MARKER).is_none() {
        run_outside(test_name, opts);
        return;
    }
    run_inside(opts, body).await;
}

fn work_dir() -> PathBuf {
    match std::env::var_os(WORK_ENV) {
        Some(p) => PathBuf::from(p),
        None => repo_dir().join("firmware/work"),
    }
}

fn first_dir(base: &Path, leaf: &str) -> Option<PathBuf> {
    let mut found: Vec<PathBuf> = std::fs::read_dir(base)
        .ok()?
        .filter_map(Result::ok)
        .map(|e| e.path().join(leaf))
        .filter(|p| p.is_dir())
        .collect();
    found.sort();
    found.into_iter().next()
}

/// Why the sandbox can't run here, or None if it can.
fn unavailable(opts: Opts) -> Option<String> {
    // sandbox.sh unpacks the stock .pak when the firmware isn't extracted.
    let work = work_dir();
    if first_dir(&work.join("rootfs_tree"), "rootfs").is_none()
        || first_dir(&work.join("app_tree"), "app").is_none()
    {
        if super::emulator::find_stock_pak().is_none() {
            return Some(format!(
                "no extracted firmware under {} and no stock .pak in firmware/fw (or REOLINK_PAK)",
                work.display()
            ));
        }
        for tool in ["uv", "fakeroot"] {
            if !on_path(tool) {
                return Some(format!("{tool} not found on PATH (unpacking the firmware)"));
            }
        }
    }
    for tool in ["bwrap", "qemu-arm"] {
        if !on_path(tool) {
            return Some(format!("{tool} not found on PATH"));
        }
    }
    if opts.cgiserver && !on_path("python3") {
        return Some("python3 not found on PATH".into());
    }
    if opts.upgrade {
        for tool in ["clang", "ld.lld", "truncate"] {
            if !on_path(tool) {
                return Some(format!(
                    "{tool} not found on PATH (needed for the fake MTD shim)"
                ));
            }
        }
    }
    let sandbox = repo_dir().join("firmware/sandbox");
    for f in ["sandbox.sh", "arm.sh", "fcgi.py", "mtdshim.c"] {
        if !sandbox.join(f).is_file() {
            return Some(format!("firmware/sandbox/{f} not found"));
        }
    }
    None
}

struct TempDir(PathBuf);

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn run_outside(test_name: &str, opts: Opts) {
    if let Some(why) = unavailable(opts) {
        eprintln!("skipped: {why}");
        return;
    }
    let _lock = OUTSIDE.lock().unwrap_or_else(|e| e.into_inner());
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_nanos());
    let state = TempDir(std::env::temp_dir().join(format!(
        "reolink-sandbox-{test_name}-{}-{nanos}",
        std::process::id()
    )));
    std::fs::create_dir_all(&state.0).unwrap();
    let exe = std::env::current_exe().unwrap();
    let sandbox_sh = repo_dir().join("firmware/sandbox/sandbox.sh");
    let mut cmd = Command::new(&sandbox_sh);
    cmd.arg(&exe)
        .args(["--exact", test_name, "--nocapture"])
        .env(MARKER, "1")
        .env("BUS_STATE", &state.0);
    if opts.upgrade {
        cmd.env("FAKE_MTD", "1");
    }
    let out = cmd
        .output()
        .unwrap_or_else(|e| panic!("running {}: {e}", sandbox_sh.display()));
    if !out.stdout.is_empty() {
        print!("{}", String::from_utf8_lossy(&out.stdout));
    }
    if !out.stderr.is_empty() {
        eprint!("{}", String::from_utf8_lossy(&out.stderr));
    }
    assert!(
        out.status.success(),
        "sandboxed test {test_name} failed: {}",
        out.status
    );
}

/// A child process killed (even on panic) when dropped.
struct ChildGuard {
    name: &'static str,
    child: Child,
    log: PathBuf,
}

impl ChildGuard {
    fn spawn(name: &'static str, mut cmd: Command, log: PathBuf) -> ChildGuard {
        let file = File::create(&log).unwrap_or_else(|e| panic!("{name} log: {e}"));
        let err = file.try_clone().unwrap();
        let child = cmd
            .stdin(Stdio::null())
            .stdout(Stdio::from(file))
            .stderr(Stdio::from(err))
            .spawn()
            .unwrap_or_else(|e| panic!("starting {name}: {e}"));
        ChildGuard { name, child, log }
    }

    fn exited(&mut self) -> Option<std::process::ExitStatus> {
        self.child.try_wait().ok().flatten()
    }

    fn log_tail(&self) -> String {
        let s = std::fs::read_to_string(&self.log).unwrap_or_default();
        let lines: Vec<&str> = s.lines().collect();
        lines[lines.len().saturating_sub(40)..].join("\n")
    }
}

impl Drop for ChildGuard {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

fn log_path(name: &str) -> PathBuf {
    PathBuf::from("/mnt/tmp").join(format!("{name}.out"))
}

fn spawn_arm(arm_sh: &Path, bin: &str, name: &'static str, preload: bool) -> ChildGuard {
    let mut cmd = Command::new(arm_sh);
    cmd.arg(bin).current_dir("/mnt/app");
    if preload {
        cmd.env("GUEST_LD_PRELOAD", "/mnt/tmp/mtdshim.so");
    }
    ChildGuard::spawn(name, cmd, log_path(name))
}

fn spawn_python(fcgi: &Path, args: &[&str], name: &'static str, preload: bool) -> ChildGuard {
    let mut cmd = Command::new("python3");
    cmd.arg(fcgi).args(args).current_dir("/mnt/app");
    if preload {
        cmd.env("GUEST_LD_PRELOAD", "/mnt/tmp/mtdshim.so");
    }
    ChildGuard::spawn(name, cmd, log_path(name))
}

async fn wait_router(router: &mut ChildGuard) {
    let deadline = tokio::time::Instant::now() + ROUTER_READY;
    loop {
        if let Some(status) = router.exited() {
            panic!("router exited early ({status}):\n{}", router.log_tail());
        }
        if tokio::net::UnixStream::connect("/dev/ROUT").await.is_ok() {
            return;
        }
        if tokio::time::Instant::now() >= deadline {
            panic!("timed out waiting for /dev/ROUT:\n{}", router.log_tail());
        }
        tokio::time::sleep(Duration::from_millis(50)).await;
    }
}

async fn wait_upgrade(upgrade: &mut ChildGuard) {
    let deadline = tokio::time::Instant::now() + Duration::from_secs(60);
    loop {
        if let Some(status) = upgrade.exited() {
            panic!("upgrade exited early ({status}):\n{}", upgrade.log_tail());
        }
        if Path::new("/dev/UPGRADE_PIP").exists() {
            return;
        }
        if tokio::time::Instant::now() >= deadline {
            panic!(
                "timed out waiting for /dev/UPGRADE_PIP:\n{}",
                upgrade.log_tail()
            );
        }
        tokio::time::sleep(Duration::from_millis(50)).await;
    }
}

async fn wait_cgi_http(port: u16, cgi: &mut ChildGuard, http: &mut ChildGuard) -> String {
    let base = format!("http://127.0.0.1:{port}");
    let url = format!("{base}/cgi-bin/api.cgi?cmd=Login");
    let body = json!([{
        "cmd": "Login", "action": 0,
        "param": {"User": {"userName": "admin", "password": ""}}
    }])
    .to_string();
    let client = reqwest::Client::builder()
        .timeout(Duration::from_secs(3))
        .build()
        .unwrap();
    let deadline = tokio::time::Instant::now() + CGI_READY;
    loop {
        if let Some(status) = cgi.exited() {
            panic!(
                "cgiserver exited early ({status}):\n{}\n{}",
                cgi.log_tail(),
                http.log_tail()
            );
        }
        if let Some(status) = http.exited() {
            panic!(
                "fcgi http exited early ({status}):\n{}\n{}",
                cgi.log_tail(),
                http.log_tail()
            );
        }
        if let Ok(r) = client
            .post(&url)
            .header("Content-Type", "application/json")
            .body(body.clone())
            .send()
            .await
        {
            if r.status().is_success() {
                let bytes = r.bytes().await.unwrap_or_default();
                if let Ok(v) = serde_json::from_slice::<Value>(&bytes) {
                    if v[0]["code"].as_i64() == Some(0) {
                        return base;
                    }
                }
            }
        }
        if tokio::time::Instant::now() >= deadline {
            panic!(
                "timed out waiting for the stock HTTP API:\n{}\n{}",
                cgi.log_tail(),
                http.log_tail()
            );
        }
        tokio::time::sleep(Duration::from_millis(100)).await;
    }
}

async fn run_inside<F, Fut>(opts: Opts, body: F)
where
    F: FnOnce(Ctx) -> Fut,
    Fut: Future<Output = ()>,
{
    let _ = ringer::protect::tls::ring_provider().install_default();
    let sandbox_dir = repo_dir().join("firmware/sandbox");
    let arm_sh = sandbox_dir.join("arm.sh");
    let fcgi = sandbox_dir.join("fcgi.py");

    let mut router = spawn_arm(&arm_sh, "./router", "router", false);
    wait_router(&mut router).await;

    let mut children = vec![router];
    let mut api = None;
    if opts.cgiserver {
        let mut cgi = spawn_python(
            &fcgi,
            &["serve", arm_sh.to_str().unwrap()],
            "cgiserver",
            opts.upgrade,
        );
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        drop(listener);
        let mut http = spawn_python(&fcgi, &["http", &port.to_string()], "fcgi-http", false);
        api = Some(wait_cgi_http(port, &mut cgi, &mut http).await);
        children.push(cgi);
        children.push(http);
    }
    if opts.upgrade {
        let mut upgrade = spawn_arm(&arm_sh, "./upgrade", "upgrade", true);
        wait_upgrade(&mut upgrade).await;
        children.push(upgrade);
    }

    let ctx = Ctx {
        bus: "/dev/ROUT".into(),
        api,
        arm_sh,
    };
    body(ctx).await;
    drop(children);
}

/// A helper for tests that start the bridge's bus client and wait for it to
/// register.
pub async fn start_bus(
    path: &str,
) -> (
    bus::Bus,
    tokio::sync::mpsc::UnboundedReceiver<ringer::camera::Event>,
) {
    let (tx, rx) = tokio::sync::mpsc::unbounded_channel();
    let bus = bus::Bus::default();
    tokio::spawn(bus.clone().run(path.to_string(), tx));
    wait_for("the bus client to register", EVENT_TIMEOUT, || {
        bus.connected()
    })
    .await;
    (bus, rx)
}

/// The `test-camera.pem` fixture path, for tests that need a client identity.
pub fn test_camera_cert() -> PathBuf {
    fixture("test-camera.pem")
}
