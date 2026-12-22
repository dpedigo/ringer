//! The ffmpeg invocations the test pattern uses.

use std::path::PathBuf;
use tokio::process::Command;

/// Per-camera scratch file in the temp dir: ringer-<MAC><suffix>.
pub fn tmp_path(mac: &str, suffix: &str) -> PathBuf {
    std::env::temp_dir().join(format!("ringer-{}{suffix}", mac.to_uppercase()))
}

/// ffmpeg with the options every invocation here uses; killed when dropped.
pub fn ffmpeg() -> Command {
    let mut c = Command::new("ffmpeg");
    c.args(["-nostdin", "-loglevel", "error"])
        .kill_on_drop(true);
    c
}
