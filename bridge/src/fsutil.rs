//! Writing the files the camera's identity depends on.

use std::fs::{self, OpenOptions};
use std::io::{self, Write as _};
use std::os::unix::fs::OpenOptionsExt as _;
use std::path::Path;

/// Write a file atomically (`<path>.tmp`, synced, then renamed), mode 0600,
/// making its directory if needed: on a reset camera para is blank until the
/// router formats it, after the bridge starts.
pub fn write_private_atomic(path: &Path, data: &[u8]) -> io::Result<()> {
    if let Some(dir) = path.parent() {
        fs::create_dir_all(dir)?;
    }
    let mut tmp = path.as_os_str().to_owned();
    tmp.push(".tmp");
    let _ = fs::remove_file(&tmp);
    let write = || {
        let mut f = OpenOptions::new()
            .write(true)
            .create_new(true)
            .mode(0o600)
            .open(&tmp)?;
        f.write_all(data)?;
        f.sync_all()?;
        fs::rename(&tmp, path)
    };
    write().inspect_err(|_| {
        let _ = fs::remove_file(&tmp);
    })
}

#[cfg(test)]
pub use test_dir::TestDir;

#[cfg(test)]
mod test_dir {
    use std::path::{Path, PathBuf};

    /// A test's own directory in the temp dir, removed when dropped.
    pub struct TestDir(PathBuf);

    impl TestDir {
        /// `name` is unique among the tests.
        pub fn new(name: &str) -> TestDir {
            let dir = std::env::temp_dir().join(format!("ringer-{name}-{}", std::process::id()));
            let _ = std::fs::remove_dir_all(&dir);
            std::fs::create_dir_all(&dir).unwrap();
            TestDir(dir)
        }
    }

    impl std::ops::Deref for TestDir {
        type Target = Path;
        fn deref(&self) -> &Path {
            &self.0
        }
    }

    impl AsRef<Path> for TestDir {
        fn as_ref(&self) -> &Path {
            self
        }
    }

    impl Drop for TestDir {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }
}
