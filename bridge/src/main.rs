//! ringer's process entry: logging, the camera startup defaults and
//! recovery, the config file, and the environment around [`ringer::start`].
//!
//! On the camera (`/dev/ROUT` exists) BusyBox init runs `/usr/bin/ringer`
//! with no arguments. The bridge resolves the camera layout defaults before
//! parsing the config, logs to the RAM file, throttles init's immediate
//! respawns to one start per 10 s, and restores config/certificate and takes
//! a recovery PAK from the SD card before choosing the config. Off the camera
//! it logs to stdout and takes everything from the flags.

use anyhow::{Context, Result};
use clap::Parser as _;
use ringer::reolink::paths::Paths;
use ringer::reolink::startup::{wait_restart_interval, RESTART_INTERVAL};
use ringer::{config, protect::tls, Bridge, Cli, Command};
use std::ffi::OsString;
use std::time::Duration;
use tracing_subscriber::{filter::Targets, reload, Registry};

// One A9 core on the device: a single-threaded runtime, no worker pool.
#[tokio::main(flavor = "current_thread")]
async fn main() -> Result<()> {
    let _ = tls::ring_provider().install_default();
    let argv: Vec<OsString> = std::env::args_os().collect();
    let paths = Paths::camera();
    // Parse once without the config file to route subcommands and choose the
    // log sink; the run re-parses with the config file and camera defaults.
    let cli = Cli::try_parse_from(argv.clone()).unwrap_or_else(|e| e.exit());
    let camera_mode = cli.command.is_none() && paths.on_camera();
    // RUST_LOG takes target=level directives, e.g. "ringer=trace,rustls=debug".
    let initial: Targets = std::env::var("RUST_LOG")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or_else(|| "ringer=debug,info".parse().expect("default log filter"));
    use tracing_subscriber::layer::SubscriberExt as _;
    use tracing_subscriber::util::SubscriberInitExt as _;
    // On the camera the log goes to a file in RAM; off it, and for the
    // subcommands, to stdout.
    let writer = if camera_mode {
        match ringer::log::BoundedLog::file(
            &paths.log_current,
            &paths.log_previous,
            ringer::log::LOG_FILE_BYTES,
        ) {
            Ok(w) => w,
            Err(e) => {
                eprintln!(
                    "ringer: cannot open log {}: {e}; logging to stdout",
                    paths.log_current.display()
                );
                ringer::log::BoundedLog::stdout()
            }
        }
    } else {
        ringer::log::BoundedLog::stdout()
    };
    let (filter, reload_handle) = reload::Layer::new(initial);
    tracing_subscriber::registry()
        .with(filter)
        .with(
            tracing_subscriber::fmt::layer()
                .with_writer(writer.clone())
                .with_ansi(!camera_mode),
        )
        .init();

    let r = run(cli, argv, paths, camera_mode, reload_handle).await;
    if let (Err(e), true) = (&r, camera_mode) {
        // Nobody sees stderr there.
        tracing::error!("ringer stopped: {e:#}");
        writer.drain(Duration::from_secs(2));
    }
    match r.map_err(|e| e.downcast::<clap::Error>()) {
        Err(Ok(e)) => e.exit(),
        Err(Err(e)) => Err(e),
        Ok(()) => Ok(()),
    }
}

async fn run(
    cli: Cli,
    mut argv: Vec<OsString>,
    paths: Paths,
    camera_mode: bool,
    log_filter: reload::Handle<Targets, Registry>,
) -> Result<()> {
    if let Some(command) = cli.command {
        match command {
            Command::StoreGet(args) => {
                for v in ringer::reolink::ctl::store_get(args).await? {
                    println!("{}", serde_json::to_string(&v)?);
                }
                return Ok(());
            }
            Command::AiBoxes(args) => return ringer::reolink::aiboxes::cli(args),
            Command::Chime(args) => return ringer::reolink::chime::cli(args).await,
            Command::Upgrade(args) => return ringer::reolink::upgrade::cli(args).await,
        }
    }

    let mut pending_upgrade = None;
    let mut defaults = Vec::new();
    if camera_mode {
        // BusyBox init respawns immediately: keep failed starts ~10 s apart.
        wait_restart_interval(&paths, RESTART_INTERVAL).await;
        // Restore config/cert and take the recovery PAK before choosing the
        // config, so a bad config can be replaced.
        pending_upgrade = ringer::reolink::recovery::recover_before_config(&paths).await;
        paths.keep_image_cert();
        // The camera's config default is resolved before the full parse: the
        // config file can set other options (and paths relative to itself).
        if cli.args.config.is_none() {
            if let Some(cfg) = paths.config() {
                argv.push(format!("--config={}", cfg.to_string_lossy()).into());
            }
        }
        defaults = paths.default_flags();
    }
    let (cli, file) = config::parse_with_defaults::<Cli>(argv, defaults)?;
    let args = cli.args;
    if let Some(log) = &args.log {
        let filter: Targets = log
            .parse()
            .with_context(|| format!("parsing log filter {log:?}"))?;
        log_filter
            .reload(filter)
            .map_err(|e| anyhow::anyhow!("applying log filter {log:?}: {e}"))?;
    }
    let bridge = Bridge::resolve(args, file, pending_upgrade)?;
    ringer::start(bridge).await
}
