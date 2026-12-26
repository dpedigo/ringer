#![recursion_limit = "512"]
//! ringer: presents a camera to UniFi Protect as a native UniFi camera.
//!
//! `protect` speaks to Protect, and to a camera through the `camera::Camera`
//! interface; `media` carries video and audio toward Protect. A backend
//! implements `Camera`: `reolink::Device` (on-camera bus) for a Reolink,
//! `generic` for a test pattern. This file is the bridge's options and the
//! wiring; `main.rs` is the process around it (logging, config file,
//! environment), and tests drive the bridge through [`start`].
//!
//! On the camera (`/dev/ROUT` exists) BusyBox init starts the bridge with no
//! arguments. `main.rs` then uses the camera layout from `reolink::paths` as
//! defaults: the bus `/dev/ROUT`, the config restored to
//! `/mnt/para/ringer/ringer.toml` else the image's
//! `/etc/ringer/ringer.toml`, state and certificate in
//! `/mnt/para/ringer/`, and the control socket
//! `/mnt/tmp/ringer/ctl.sock`. It logs to the RAM file
//! `/mnt/tmp/ringer/current` (rotated to `previous` at 1 MiB), throttles
//! respawns to one start per 10 s, and recovers config, certificate and a
//! firmware PAK from the SD card before choosing the config.

use anyhow::{Context, Result};
use clap::Parser;
use std::path::Path;
use std::sync::Arc;
use std::time::{Duration, Instant};
use tokio::sync::mpsc;

pub mod camera;
pub mod clock;
pub mod config;
pub mod control;
mod fsutil;
pub mod generic;
pub mod log;
pub mod media;
pub mod net;
pub mod protect;
pub mod reolink;
pub mod sysinfo;

use camera::Camera;
use generic::Generic;
use protect::{adopt, events, hello, session, tls};
use reolink::{store, Device};

/// The name Protect sees when neither --name nor the camera supplies one.
const DEFAULT_NAME: &str = "Ringer";

/// The command line: the bridge's run options, or one of the management
/// subcommands.
#[derive(Parser, Debug)]
#[command(
    about = "Present a camera to UniFi Protect as a native UniFi camera",
    args_override_self = true,
    args_conflicts_with_subcommands = true
)]
pub struct Cli {
    #[command(flatten)]
    pub args: Args,
    #[command(subcommand)]
    pub command: Option<Command>,
}

/// Management subcommands that talk to a camera instead of running the bridge.
#[derive(clap::Subcommand, Debug)]
pub enum Command {
    /// Stage a Reolink .pak firmware image and start the stock upgrade process
    Upgrade(reolink::upgrade::UpgradeArgs),
    /// Read the camera's bus config store and print each object as JSON
    #[command(name = "store-get")]
    StoreGet(reolink::ctl::StoreGetArgs),
    #[command(name = "ai-boxes")]
    AiBoxes(reolink::aiboxes::AiBoxesArgs),
    Chime(reolink::chime::ChimeArgs),
}

#[derive(Parser, Debug, Clone)]
#[command(args_override_self = true)]
pub struct Args {
    /// TOML config file. Keys are the long flag names below (`reolink_bus` or
    /// `reolink-bus`). Flags given here override it; relative paths in it are
    /// relative to the file. With /dev/ROUT (on the camera):
    /// /mnt/para/ringer/ringer.toml if it exists (restored from the
    /// SD card), else /etc/ringer/ringer.toml if it exists, else
    /// none.
    #[arg(long)]
    pub config: Option<String>,
    /// Protect console IP/host, with :port if it isn't 7442. Optional: without
    /// it (and without --token), the camera waits to be adopted from Protect's
    /// device list, which supplies the console's address (saved in the state
    /// file).
    #[arg(short = 'H', long)]
    pub host: Option<String>,
    /// Adoption token from https://{host}/proxy/protect/api/cameras/manage-payload,
    /// instead of adopting from Protect's device list. Needed only for the first
    /// adoption: later connections go without it, as an adopted camera does.
    #[arg(short = 't', long)]
    pub token: Option<String>,
    /// State file (adoption auth token, firmware version Protect "installed").
    /// With /dev/ROUT (on the camera): /mnt/para/ringer/state.json.
    /// Otherwise default: ringer-<MAC>.json next to the --config file,
    /// else in the current directory.
    #[arg(long)]
    pub state: Option<String>,
    /// Camera MAC, 12 hex digits with no separators, e.g. AABBCCDDEEFF.
    /// Default with --reolink-bus: the one pinned in the state file, else the
    /// camera's (wlan0's, else eth0's), read at first start and pinned. For
    /// testing, required with the test pattern: give each test
    /// camera its own made-up MAC.
    #[arg(short = 'm', long)]
    pub mac: Option<String>,
    /// PEM file with the client private key + certificate, the camera's
    /// identity (Protect pins it at adoption). With /dev/ROUT (on the camera):
    /// /mnt/para/ringer/cert.pem if it exists, else
    /// /etc/ringer/cert.pem if it exists (images built for an already
    /// adopted camera), else /mnt/para/ringer/cert.pem (made at first
    /// start). Otherwise default: ringer-<MAC>.pem next to the --config
    /// file, else in the current directory. Made on first start if it doesn't
    /// exist; once the camera is adopted a missing certificate is an error
    /// instead (a new one means removing the camera from Protect and adopting
    /// it again).
    #[arg(short = 'c', long)]
    pub cert: Option<String>,
    /// IPv4 address reported to Protect. Default: this machine's address on
    /// the route to the console.
    #[arg(short = 'i', long)]
    pub ip: Option<String>,
    /// Model to present as: g5pro (UVC G5 Pro camera) or g4doorbell (UVC G4
    /// Doorbell: ring button, speaker for two-way talk, package detection).
    /// Sets the model, sysid, platform and firmware below. Default:
    /// g4doorbell if the camera's /mnt/app/dvr.xml has support_doorbell="1" (with
    /// --reolink-bus), else g5pro.
    #[arg(long)]
    pub preset: Option<String>,
    /// Camera name in discovery and the hello. Default: the camera's own
    /// DEV_NAME (with --reolink-bus; Reolink's app and renaming the camera in
    /// Protect set it), else Ringer.
    #[arg(long)]
    pub name: Option<String>,
    /// Local control endpoint (127.0.0.1:<port>): /ring, /event/<type>.
    #[arg(long)]
    pub control_port: Option<u16>,
    /// UDP port for two-way talk. Default: the port Protect proposes (7004).
    /// Give each bridge on one host its own; Protect sends audio to the
    /// port in our ChangeTalkbackSettings reply.
    #[arg(long)]
    pub talkback_port: Option<u16>,
    /// The camera's internal message bus socket. With /dev/ROUT (on the
    /// camera) the default is /dev/ROUT. Selects the direct (on-camera)
    /// backend: motion, AI, doorbell and day/night events come from the bus,
    /// talk plays on the speaker, snapshots come from device, video and audio
    /// come from its shared-memory stream buffers, and Protect's settings,
    /// automatic firmware updates and Restart go over the bus. Without it, the
    /// bridge streams a test pattern.
    #[arg(long)]
    pub reolink_bus: Option<String>,
    /// Local Unix control socket, for `ringer upgrade` to run through
    /// this bridge's bus connection. Requires --reolink-bus. With /dev/ROUT
    /// (on the camera): /mnt/tmp/ringer/ctl.sock, also the subcommand's
    /// default.
    #[arg(long)]
    pub ctl_socket: Option<String>,
    /// Seconds a vehicle may stay detected without a break before it's taken
    /// as parked: its track ends and it isn't reported again until the camera
    /// stops detecting it. 0 = never. Applies to detections from
    /// --reolink-bus.
    #[arg(long, default_value_t = 60)]
    pub stationary_secs: u64,
    /// Opus encoder complexity (0-10) for live-view audio.
    /// 0 is ~3x cheaper than 9 and sounds nearly the same on a doorbell mic.
    #[arg(long, default_value_t = 0, value_parser = clap::value_parser!(i32).range(0..=10))]
    pub opus_complexity: i32,
    /// Log filter, target=level directives as for RUST_LOG, e.g.
    /// "ringer=trace,rustls=debug". Overrides RUST_LOG; default:
    /// RUST_LOG, else "ringer=debug,info".
    #[arg(long)]
    pub log: Option<String>,
}

struct Preset {
    model: &'static str,
    sysid: &'static str,
    platform: &'static str,
    fw_version: &'static str,
    fw_build: &'static str,
    doorbell: bool,
}

/// Resolve the preset, or choose it from the camera.
/// Values: sysid/platform from Protect 7.4.114's service.js; G4 Doorbell
/// firmware from a real G4 Doorbell as Protect's database lists it.
fn resolve_preset(a: &Args) -> Result<Preset> {
    let preset = match &a.preset {
        Some(p) => {
            tracing::info!(preset = %p, "preset: --preset");
            p.clone()
        }
        None => {
            let (p, why) = if a.reolink_bus.is_some() && store::dvr_is_doorbell() {
                (
                    "g4doorbell",
                    "the camera's /mnt/app/dvr.xml has support_doorbell=\"1\"",
                )
            } else if a.reolink_bus.is_some() {
                (
                    "g5pro",
                    "the camera's /mnt/app/dvr.xml has no support_doorbell=\"1\"",
                )
            } else {
                ("g5pro", "test pattern (no --reolink-bus)")
            };
            tracing::info!(preset = p, why, "preset chosen");
            p.to_string()
        }
    };
    let (model, sysid, platform, fw, build, doorbell) = match preset.as_str() {
        "g5pro" => (
            "UVC G5 Pro",
            "0xa598",
            "sav837gw",
            "5.5.51",
            "5.5.51",
            false,
        ),
        "g4doorbell" => (
            "UVC G4 Doorbell",
            "0xa571",
            "s5l",
            "5.5.51",
            "68d06d8.261110.615",
            true,
        ),
        other => anyhow::bail!("unknown --preset {other} (g5pro, g4doorbell)"),
    };
    Ok(Preset {
        model,
        sysid,
        platform,
        fw_version: fw,
        fw_build: build,
        doorbell,
    })
}

/// Options resolved once for the running bridge: identity, paths, and the
/// camera backend to use.
#[derive(Debug, Clone)]
pub struct Bridge {
    pub mac: String,
    pub host: Option<String>,
    pub token: Option<String>,
    pub ip: Option<String>,
    pub name: String,
    pub model: String,
    pub sysid: String,
    pub platform: String,
    pub fw_version: String,
    pub fw_build: String,
    pub doorbell: bool,
    pub state_path: String,
    pub cert_path: String,
    pub control_port: Option<u16>,
    pub talkback_port: Option<u16>,
    pub reolink_bus: Option<String>,
    pub ctl_socket: Option<String>,
    pub stationary_secs: u64,
    pub opus_complexity: i32,
    pub wifi: Option<reolink::wifi::Credentials>,
    pub pending_upgrade: Option<reolink::recovery::PendingUpgrade>,
    /// Where the adoption endpoint listens. Protect only ever calls 443, so
    /// this is not a flag; a test's fake Protect sets another.
    pub adopt_port: u16,
    /// Where discovery listens; as `adopt_port`, for tests.
    pub discovery_port: u16,
    name_from_camera: bool,
}

impl Bridge {
    /// Resolve the command-line/config options, config file settings and
    /// recovery state into the plain values the bridge runs with.
    pub fn resolve(
        args: Args,
        file: config::FileSettings,
        pending_upgrade: Option<reolink::recovery::PendingUpgrade>,
    ) -> Result<Bridge> {
        let pinned = args
            .state
            .as_deref()
            .and_then(|p| session::State::load(p).mac);
        let mac = resolve_mac(&args, pinned.as_deref())?;
        let preset = resolve_preset(&args)?;
        let (name, name_from_camera) = match args.name {
            Some(n) => (n, false),
            None => (DEFAULT_NAME.to_string(), true),
        };
        let state_path = args
            .state
            .unwrap_or_else(|| default_path(&mac, file.dir.as_deref(), "json"));
        // On a camera, pin the MAC with the adoption it belongs to: later
        // starts use it without reading the network.
        let mut state = session::State::load(&state_path);
        if args.reolink_bus.is_some() && state.mac.as_deref() != Some(mac.as_str()) {
            state.mac = Some(mac.clone());
            state.save();
            tracing::info!(mac, path = %state_path, "pinned the MAC in the state file");
        }
        let cert_path = args
            .cert
            .unwrap_or_else(|| default_path(&mac, file.dir.as_deref(), "pem"));
        let wifi = match (file.wifi_ssid, file.wifi_password) {
            (Some(ssid), Some(password)) => Some(reolink::wifi::Credentials::new(ssid, password)),
            (None, None) => None,
            _ => {
                tracing::warn!(
                    "config: wifi_ssid and wifi_password must both be set; leaving the camera's Wi-Fi alone"
                );
                None
            }
        };
        Ok(Bridge {
            mac,
            host: args.host,
            token: args.token,
            ip: args.ip,
            name,
            model: preset.model.to_string(),
            sysid: preset.sysid.to_string(),
            platform: preset.platform.to_string(),
            fw_version: preset.fw_version.to_string(),
            fw_build: preset.fw_build.to_string(),
            doorbell: preset.doorbell,
            state_path,
            cert_path,
            control_port: args.control_port,
            talkback_port: args.talkback_port,
            reolink_bus: args.reolink_bus,
            ctl_socket: args.ctl_socket,
            stationary_secs: args.stationary_secs,
            opus_complexity: args.opus_complexity,
            wifi,
            pending_upgrade,
            adopt_port: adopt::ADOPT_PORT,
            discovery_port: adopt::DISCOVERY_PORT,
            name_from_camera,
        })
    }
}

fn device(b: &Bridge) -> hello::Device {
    hello::Device {
        mac: b.mac.clone(),
        name: b.name.clone(),
        model: b.model.clone(),
        sysid: b.sysid.clone(),
        platform: b.platform.clone(),
        fw_version: b.fw_version.clone(),
        fw_build: b.fw_build.clone(),
        doorbell: b.doorbell,
        host: b.host.clone(),
        token: b.token.clone(),
        ip: b.ip.clone(),
        talkback_port: b.talkback_port,
        adopt_port: b.adopt_port,
        discovery_port: b.discovery_port,
    }
}

/// A per-MAC default file next to the config file (or in the current
/// directory).
fn default_path(mac: &str, config_dir: Option<&std::path::Path>, ext: &str) -> String {
    let name = format!("ringer-{}.{ext}", mac.to_uppercase());
    match config_dir {
        Some(dir) => dir.join(name).to_string_lossy().into_owned(),
        None => name,
    }
}

/// How long the first start on a camera waits for `device` to set up the
/// network before it can read the MAC (`reolink::mac`); init restarts the
/// bridge after a failure.
const CAMERA_MAC_WAIT: Duration = Duration::from_secs(180);

/// Resolve the camera's MAC, its identity in Protect, to 12 upper-case hex
/// digits: `--mac` if given, else the one pinned in the state file, else on
/// the camera wlan0's (eth0's without Wi-Fi) once `device` has set it up.
/// Wi-Fi first so plugging in Ethernet doesn't change the identity. Without
/// --reolink-bus --mac is required.
fn resolve_mac(a: &Args, pinned: Option<&str>) -> Result<String> {
    let raw = match (&a.mac, pinned) {
        (Some(m), _) => m.clone(),
        (None, Some(p)) => p.to_string(),
        (None, None) if a.reolink_bus.is_none() => {
            anyhow::bail!("--mac is required without --reolink-bus")
        }
        (None, None) => {
            reolink::mac::wait_camera_mac(std::path::Path::new("/sys"), CAMERA_MAC_WAIT)?
        }
    };
    let mac = raw.trim().replace(':', "").to_ascii_uppercase();
    anyhow::ensure!(
        mac.len() == 12 && mac.bytes().all(|b| b.is_ascii_hexdigit()),
        "--mac must be 12 hex digits, got {raw:?}"
    );
    if let Some(p) = pinned.filter(|p| !p.eq_ignore_ascii_case(&mac)) {
        tracing::warn!(
            pinned = p,
            mac,
            "--mac differs from the MAC pinned in the state file; pinning --mac"
        );
    }
    Ok(mac)
}

/// Read the client certificate, or make it on the camera's first start. If
/// the state file says the camera is already adopted, a missing certificate
/// is refused: Protect pinned the old one, and a new one means removing the
/// camera from Protect and adopting again.
fn load_or_create_cert(cert_path: &str, state_path: &str) -> Result<Vec<u8>> {
    match std::fs::read(cert_path) {
        Ok(pem) => Ok(pem),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
            if session::State::load(state_path).adopted {
                anyhow::bail!(
                    "certificate {cert_path} is missing, but {state_path} says the camera is adopted: \
                     Protect pinned the old certificate, and a new one means removing the camera \
                     from Protect and adopting it again (delete {state_path} to do that)"
                );
            }
            let pem = tls::generate_client_cert()?;
            fsutil::write_private_atomic(Path::new(cert_path), pem.as_bytes())
                .with_context(|| format!("writing cert {cert_path}"))?;
            tracing::info!(path = %cert_path, "created client certificate");
            Ok(pem.into_bytes())
        }
        Err(e) => Err(e).with_context(|| format!("reading cert {cert_path}")),
    }
}

/// Run the bridge with `bridge` until stopped: pick the backend (on-camera
/// Reolink with `--reolink-bus`, else the generic test-pattern one) and
/// [`run`] it. Expects a rustls crypto provider installed
/// (`tls::ring_provider`).
pub async fn start(mut bridge: Bridge) -> Result<()> {
    if bridge.ctl_socket.is_some() && bridge.reolink_bus.is_none() {
        anyhow::bail!(
            "--ctl-socket requires --reolink-bus: the control socket runs through the bridge's bus connection"
        );
    }
    if let Some(bus_path) = bridge.reolink_bus.clone() {
        tracing::info!(bus = %bus_path, "backend: the Reolink, over its message bus");
        let mut cam = Device::new(bus_path);
        cam.set_wifi(bridge.wifi.clone());
        if let Some(pending) = bridge.pending_upgrade.take() {
            cam.set_pending_upgrade(pending);
        }
        return run(bridge, cam).await;
    }
    tracing::info!("backend: test pattern (no reolink_bus)");
    let cam = Generic::new(&bridge.mac);
    run(bridge, cam).await
}

/// Present `cam` to Protect until stopped (or Ctrl-C / SIGTERM). One per
/// process: clock::START, msg's message ids and the media modules' state are
/// process-wide.
pub async fn run<C: Camera>(mut bridge: Bridge, cam: C) -> Result<()> {
    clock::START.get_or_init(Instant::now);
    media::audio::set_complexity(bridge.opus_complexity);
    let cam = Arc::new(cam);
    let state_path = bridge.state_path.clone();
    let pem = load_or_create_cert(&bridge.cert_path, &state_path)?;
    // HTTPS client for snapshot uploads, with the camera's client identity.
    let http = reqwest::Client::builder()
        .use_preconfigured_tls(tls::build_tls(&pem)?)
        .connect_timeout(Duration::from_secs(5))
        .timeout(Duration::from_secs(15))
        .tcp_keepalive(Some(Duration::from_secs(2)))
        .tcp_keepalive_interval(Some(Duration::from_secs(1)))
        .tcp_keepalive_retries(Some(3))
        .build()?;

    let caps = cam.capabilities();
    let stationary =
        (bridge.stationary_secs > 0).then(|| Duration::from_secs(bridge.stationary_secs));
    let objects = hello::smart_types(bridge.doorbell, &caps);
    let events = events::Events::new(bridge.doorbell, objects.clone());
    let settings = protect::settings::Settings::default();
    let talkback = protect::talkback::Talkback::default();
    // Unbounded but can't build up: `run` never awaits anything but the next
    // event, and dropping one (a ring, a detector state) would be wrong.
    let (tx, rx) = mpsc::unbounded_channel();
    tokio::spawn(events.clone().run(rx, stationary));
    let video = protect::video::Video::new(tx.clone(), &caps);
    cam.start(tx);
    tokio::spawn(protect::snapshot::keep_pictures(
        cam.clone(),
        events.clone(),
    ));
    if let Some(path) = &bridge.ctl_socket {
        cam.serve_control(path);
    }
    if caps.settings {
        settings.spawn(cam.clone(), objects);
    }

    // The name is needed before discovery and the hello are built; ask the
    // camera only when --name wasn't given. Fall back to Ringer when the
    // camera has no name (or for the test pattern).
    if bridge.name_from_camera {
        if bridge.reolink_bus.is_some() {
            let from_cam = cam.camera_name().await;
            match from_cam
                .map(|n| n.trim().to_string())
                .filter(|n| !n.is_empty())
            {
                Some(n) => {
                    tracing::info!(name = %n, "name: camera DEV_NAME");
                    bridge.name = n;
                }
                None => {
                    tracing::info!(
                        name = DEFAULT_NAME,
                        source = "camera DEV_NAME empty or unavailable",
                        "name chosen"
                    );
                }
            }
        } else {
            tracing::info!(
                name = DEFAULT_NAME,
                source = "test pattern (no --reolink-bus)",
                "name chosen"
            );
        }
    } else {
        tracing::info!(name = %bridge.name, "name: --name");
    }

    // Events fired by hand, for testing.
    if let Some(port) = bridge.control_port {
        tokio::spawn(control::serve(port, events.clone()));
    }

    let base_dev = device(&bridge);
    // Reconnect loop: the controller cycles the session; just rejoin. The
    // state file is re-read each time (a faked firmware update changes it).
    let shared = session::Shared {
        cam,
        pem,
        http,
        events: events.clone(),
        settings,
        video,
        talkback,
        snapshots: Arc::new(tokio::sync::Semaphore::new(4)),
    };
    let run = async move {
        // Discovery + adoption endpoint, while not adopted and no --token.
        let mut listener: Option<adopt::Listener> = None;
        let mut adoption: Option<adopt::Adoption> = None;
        loop {
            let mut state = session::State::load(&state_path);
            let mut dev = base_dev.clone();
            if let Some(v) = &state.fw_version {
                dev.fw_version = v.clone();
                dev.fw_build = v.clone();
            }
            if dev.host.is_none() {
                dev.host = state.host.clone();
            }
            if state.adopted {
                listener = None; // adopted: stop answering discovery
            } else if dev.token.is_none() {
                let l = match &mut listener {
                    Some(l) => l,
                    None => listener.insert(session::start_listener(&dev, &shared.pem).await?),
                };
                // A newer Adopt replaces the one we're retrying with.
                if let Some(a) = l.latest() {
                    adoption = Some(a);
                }
                if adoption.is_none() {
                    tracing::info!(
                        "not adopted: find the camera in Protect's device list and click Adopt"
                    );
                    adoption = Some(l.next().await?);
                }
                let a = adoption.clone().context("adoption")?;
                if base_dev.host.is_none() && state.host.as_deref() != Some(a.host.as_str()) {
                    state.host = Some(a.host.clone());
                    state.save();
                }
                if base_dev.host.is_none() {
                    dev.host = Some(a.host);
                }
                dev.token = Some(a.token);
            }
            anyhow::ensure!(
                dev.host.is_some(),
                "no console address: pass --host, or remove the state file and adopt again"
            );
            let r = session::session(&shared, &dev, &mut state, &mut listener).await;
            match r {
                Ok(_) => tracing::info!("session ended; reconnecting in 5s"),
                Err(e) => tracing::warn!("session error: {e:#}; reconnecting in 5s"),
            }
            tokio::time::sleep(Duration::from_secs(5)).await;
        }
    };
    // Ctrl-C / SIGTERM: close the Protect session cleanly (no "connection
    // reset without closing handshake" in ds), then exit; ffmpeg children are
    // killed on drop.
    let mut term = tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())?;
    tokio::select! {
        r = run => r,
        _ = tokio::signal::ctrl_c() => { events.close_session().await; Ok(()) }
        _ = term.recv() => { events.close_session().await; Ok(()) }
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn cli_parses_run_and_subcommands() {
        use clap::Parser;
        let run =
            super::Cli::try_parse_from(["ringer", "-m", "AABBCCDDEE09", "-c", "c.pem"]).unwrap();
        assert!(run.command.is_none());
        let get = super::Cli::try_parse_from(["ringer", "store-get", "Isp"]).unwrap();
        match get.command {
            Some(super::Command::StoreGet(a)) => assert_eq!(a.keys, ["Isp"]),
            other => panic!("expected store-get, got {other:?}"),
        }
        let up = super::Cli::try_parse_from(["ringer", "upgrade", "fw.pak"]).unwrap();
        match up.command {
            Some(super::Command::Upgrade(a)) => {
                assert_eq!(a.file, std::path::PathBuf::from("fw.pak"))
            }
            other => panic!("expected upgrade, got {other:?}"),
        }
        assert!(
            super::Cli::try_parse_from(["ringer", "-m", "AABBCCDDEE09", "store-get", "Isp"])
                .is_err()
        );
    }

    #[tokio::test]
    async fn start_rejects_options_without_bus() {
        use clap::Parser;
        let state = std::env::temp_dir().join(format!("ringer-nobus-{}.json", std::process::id()));
        let state = state.to_str().unwrap();
        let base = [
            "ringer",
            "-m",
            "AABBCCDDEE09",
            "-c",
            "c.pem",
            "--state",
            state,
        ];
        let args = super::Args::try_parse_from(base.iter().chain(&[
            "--reolink-bus",
            "/dev/ROUT",
            "--ctl-socket",
            "/tmp/ctl.sock",
        ]))
        .unwrap();
        let mut bridge = super::Bridge::resolve(args, Default::default(), None).unwrap();
        bridge.reolink_bus = None;
        let e = super::start(bridge).await.unwrap_err().to_string();
        assert!(e.contains("--ctl-socket requires --reolink-bus"), "{e}");
        let _ = std::fs::remove_file(state);
    }

    #[test]
    fn mac_required_without_bus_and_validated() {
        use clap::Parser;
        let a = super::Args::try_parse_from(["ringer", "-c", "c.pem"]).unwrap();
        let e = super::resolve_mac(&a, None).unwrap_err().to_string();
        assert!(e.contains("--mac is required without --reolink-bus"), "{e}");

        let a = super::Args::try_parse_from(["ringer", "-m", "aabbccddeef"]).unwrap();
        let e = super::resolve_mac(&a, None).unwrap_err().to_string();
        assert!(e.contains("12 hex digits"), "{e}");

        let a = super::Args::try_parse_from(["ringer", "-m", "aa:bb:cc:dd:ee:ff"]).unwrap();
        assert_eq!(super::resolve_mac(&a, None).unwrap(), "AABBCCDDEEFF");

        // A pinned MAC wins over reading the camera; --mac wins over both.
        let a = super::Args::try_parse_from(["ringer", "--reolink-bus", "/dev/ROUT"]).unwrap();
        assert_eq!(
            super::resolve_mac(&a, Some("0200000000a1")).unwrap(),
            "0200000000A1"
        );
        let a = super::Args::try_parse_from(["ringer", "-m", "aabbccddeeff"]).unwrap();
        assert_eq!(
            super::resolve_mac(&a, Some("0200000000A1")).unwrap(),
            "AABBCCDDEEFF"
        );

        let a = super::Args::try_parse_from(["ringer", "-m", "aabbccddeeff"]).unwrap();
        assert_eq!(super::resolve_mac(&a, None).unwrap(), "AABBCCDDEEFF");
    }

    #[test]
    fn cert_is_created_on_first_start_and_refused_once_adopted() {
        let dir = std::env::temp_dir().join(format!(
            "ringer-cert-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let cert = dir.join("ringer-AABBCCDDEEFF.pem");
        let state = dir.join("state.json");
        let (c, s) = (cert.to_str().unwrap(), state.to_str().unwrap());

        // No cert file and no adopted state: a new one is made and usable.
        let pem = super::load_or_create_cert(c, s).unwrap();
        assert_eq!(std::fs::read(&cert).unwrap(), pem);
        assert!(pem.starts_with(b"-----BEGIN PRIVATE KEY-----"));
        assert!(String::from_utf8_lossy(&pem).contains("-----BEGIN CERTIFICATE-----"));
        crate::protect::tls::build_tls(&pem).unwrap();
        use std::os::unix::fs::PermissionsExt as _;
        let mode = std::fs::metadata(&cert).unwrap().permissions().mode() & 0o777;
        assert_eq!(mode, 0o600, "private key is mode 0600");

        // Existing cert is reused, not regenerated.
        assert_eq!(super::load_or_create_cert(c, s).unwrap(), pem);

        // Adopted with the cert gone: refuse to replace the pinned identity.
        std::fs::remove_file(&cert).unwrap();
        std::fs::write(&state, r#"{"adopted":true}"#).unwrap();
        let e = super::load_or_create_cert(c, s).unwrap_err().to_string();
        assert!(e.contains("pinned"), "{e}");
        assert!(e.contains("adopting it again"), "{e}");
        assert!(!cert.exists());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
