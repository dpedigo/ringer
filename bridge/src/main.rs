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

// One A9 core on the device: a single-threaded runtime, no worker pool.
#[tokio::main(flavor = "current_thread")]
async fn main() -> Result<()> {
    let _ = tls::ring_provider().install_default();
    let mut argv: Vec<std::ffi::OsString> = std::env::args_os().collect();
    let paths = Paths::camera();
    // Parse once without the config file to route subcommands and choose the
    // log sink; the run re-parses with the config file and camera defaults.
    let cli = Cli::try_parse_from(argv.clone()).unwrap_or_else(|e| e.exit());
    let camera_mode = cli.command.is_none() && paths.on_camera();
    // RUST_LOG takes target=level directives, e.g. "ringer=trace,rustls=debug".
    let initial: tracing_subscriber::filter::Targets = std::env::var("RUST_LOG")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or_else(|| "ringer=debug,info".parse().expect("default log filter"));
    use tracing_subscriber::layer::SubscriberExt as _;
    use tracing_subscriber::util::SubscriberInitExt as _;
    // Write log lines on their own thread, so formatting/writing a 15 KB hex
    // frame or a slow sink never stalls the bus task. The queue is bounded by
    // bytes and drops lines (with a counter) when the sink falls behind,
    // instead of blocking the runtime or growing memory without limit. On the
    // camera the sink is the RAM log file; off the camera and for the
    // upgrade/store-get subcommands it is stdout.
    let file_log = camera_mode;
    let writer = if file_log {
        match ringer::log::BoundedLog::file(
            &paths.log_current,
            &paths.log_previous,
            ringer::log::LOG_FILE_BYTES,
            ringer::log::DEFAULT_QUEUE_BYTES,
        ) {
            Ok(w) => w,
            Err(e) => {
                eprintln!(
                    "ringer: cannot open log {}: {e}; logging to stdout",
                    paths.log_current.display()
                );
                ringer::log::BoundedLog::stdout(ringer::log::DEFAULT_QUEUE_BYTES)
            }
        }
    } else {
        ringer::log::BoundedLog::stdout(ringer::log::DEFAULT_QUEUE_BYTES)
    };
    let (filter, reload_handle) = tracing_subscriber::reload::Layer::new(initial);
    tracing_subscriber::registry()
        .with(filter)
        .with(
            tracing_subscriber::fmt::layer()
                .with_writer(writer)
                .with_ansi(!file_log),
        )
        .init();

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
    if camera_mode {
        // BusyBox init respawns immediately: keep failed starts ~10 s apart.
        wait_restart_interval(&paths, RESTART_INTERVAL).await;
        // Restore config/cert and take the recovery PAK before choosing the
        // config, so a bad config can be replaced.
        pending_upgrade = ringer::reolink::recovery::recover_before_config(&paths).await;
        paths.keep_image_cert();
    }
    // The camera's config default is resolved before config::parse: the config
    // file can set other options (and paths relative to itself).
    if camera_mode && !config::has_config(&argv) {
        if let Some(cfg) = paths.config() {
            argv.push(std::ffi::OsString::from(format!(
                "--config={}",
                cfg.to_string_lossy()
            )));
        }
    }
    let defaults = if camera_mode {
        paths.default_flags()
    } else {
        Vec::new()
    };
    let (cli, file) = config::parse_with_defaults::<Cli>(argv, defaults)?;
    let args = cli.args;
    if let Some(log) = &args.log {
        let filter: tracing_subscriber::filter::Targets = log
            .parse()
            .with_context(|| format!("parsing log filter {log:?}"))?;
        reload_handle
            .reload(filter)
            .map_err(|e| anyhow::anyhow!("applying log filter {log:?}: {e}"))?;
    }
    let bridge = Bridge::resolve(args, file, pending_upgrade)?;
    ringer::start(bridge).await
}
