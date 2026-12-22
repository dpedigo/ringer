//! BusyBox init restarts a respawn entry immediately, with no backoff. On the
//! camera a failed start (no wlan0/eth0 yet, or `/mnt/para` not writable yet
//! on a reset camera) must retry about every 10 s, not spin: the marker in
//! RAM remembers when the bridge last started.

use super::paths::Paths;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

pub const RESTART_INTERVAL: Duration = Duration::from_secs(10);

pub async fn wait_restart_interval(paths: &Paths, interval: Duration) {
    if let Ok(meta) = std::fs::metadata(&paths.started) {
        if let Ok(modified) = meta.modified() {
            let elapsed = SystemTime::now()
                .duration_since(modified)
                .unwrap_or(Duration::ZERO);
            if elapsed < interval {
                let wait = interval - elapsed;
                tracing::info!(
                    elapsed_ms = elapsed.as_millis() as u64,
                    wait_ms = wait.as_millis() as u64,
                    "started less than {} s ago; waiting before retrying",
                    interval.as_secs()
                );
                tokio::time::sleep(wait).await;
            }
        }
    }
    if let Some(dir) = paths.started.parent() {
        let _ = std::fs::create_dir_all(dir);
    }
    let stamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    if let Err(e) = std::fs::write(&paths.started, format!("{stamp}\n")) {
        tracing::warn!(
            path = %paths.started.display(),
            err = %e,
            "could not write the start marker"
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    fn temp(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "ringer-startup-{}-{}-{}",
            name,
            std::process::id(),
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    use std::path::PathBuf;

    #[tokio::test]
    async fn missing_marker_starts_at_once_and_writes_it() {
        let root = temp("missing");
        let paths = Paths::rooted(&root);
        let t = Instant::now();
        wait_restart_interval(&paths, Duration::from_secs(5)).await;
        assert!(t.elapsed() < Duration::from_secs(1));
        assert!(paths.started.is_file());
        let _ = std::fs::remove_dir_all(&root);
    }

    #[tokio::test]
    async fn recent_marker_waits_the_rest_of_the_interval() {
        let root = temp("recent");
        let paths = Paths::rooted(&root);
        std::fs::create_dir_all(paths.started.parent().unwrap()).unwrap();
        std::fs::write(&paths.started, "old\n").unwrap();
        let t = Instant::now();
        wait_restart_interval(&paths, Duration::from_millis(150)).await;
        assert!(
            t.elapsed() >= Duration::from_millis(100),
            "{:?}",
            t.elapsed()
        );
        let stamp = std::fs::read_to_string(&paths.started).unwrap();
        assert!(stamp.trim().parse::<u64>().is_ok(), "{stamp:?}");
        let _ = std::fs::remove_dir_all(&root);
    }
}
