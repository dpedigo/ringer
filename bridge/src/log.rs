//! Non-blocking, byte-bounded log writer for stdout or the camera's RAM log
//! file.
//!
//! A log sink that falls behind (or a flood of large protocol frames) must
//! neither block the async runtime nor grow memory without limit: lines are
//! queued on a writer thread up to a fixed byte budget, then dropped and
//! counted. The file is rotated at 1 MiB, one older file kept.

use std::collections::VecDeque;
use std::fs::{self, File, OpenOptions};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex};

/// Lowercase hex, for payloads in the log.
pub fn hex(data: &[u8]) -> String {
    const DIGITS: &[u8; 16] = b"0123456789abcdef";
    let mut s = String::with_capacity(data.len() * 2);
    for &b in data {
        s.push(DIGITS[(b >> 4) as usize] as char);
        s.push(DIGITS[(b & 0x0f) as usize] as char);
    }
    s
}

/// Largest single formatted log line kept (a 32 KiB bus frame in hex plus
/// fields fits comfortably).
const MAX_LINE: usize = 256 * 1024;
pub const DEFAULT_QUEUE_BYTES: usize = 1024 * 1024;
/// Size at which the camera's RAM log rotates to `previous`.
pub const LOG_FILE_BYTES: u64 = 1024 * 1024;

struct State {
    lines: VecDeque<Vec<u8>>,
    bytes: usize,
}

struct Inner {
    queue: Mutex<State>,
    ready: Condvar,
    dropped: AtomicUsize,
}

enum Target {
    Stdout,
    File(FileTarget),
}

struct FileTarget {
    current: PathBuf,
    previous: PathBuf,
    file: File,
    size: u64,
    limit: u64,
}

impl FileTarget {
    fn open(current: &Path, previous: &Path, limit: u64) -> io::Result<FileTarget> {
        if let Some(dir) = current.parent() {
            if !dir.as_os_str().is_empty() {
                fs::create_dir_all(dir)?;
            }
        }
        let file = OpenOptions::new().create(true).append(true).open(current)?;
        let size = file.metadata().map(|m| m.len()).unwrap_or(0);
        Ok(FileTarget {
            current: current.to_path_buf(),
            previous: previous.to_path_buf(),
            file,
            size,
            limit,
        })
    }

    fn write_all(&mut self, line: &[u8]) {
        if self.file.write_all(line).is_err() {
            return;
        }
        self.size += line.len() as u64;
        if self.limit > 0 && self.size >= self.limit {
            self.rotate();
        }
    }

    fn rotate(&mut self) {
        if fs::rename(&self.current, &self.previous).is_err() {
            return;
        }
        if let Ok(file) = OpenOptions::new()
            .write(true)
            .create(true)
            .truncate(true)
            .open(&self.current)
        {
            self.file = file;
            self.size = 0;
        }
    }
}

impl Target {
    fn write_all(&mut self, line: &[u8]) {
        match self {
            Target::Stdout => {
                let _ = io::stdout().write_all(line);
            }
            Target::File(f) => f.write_all(line),
        }
    }
}

/// A `tracing_subscriber` `MakeWriter` that formats each event into one line
/// buffer and queues it for a writer thread, never blocking the caller.
#[derive(Clone)]
pub struct BoundedLog {
    inner: Arc<Inner>,
    max_bytes: usize,
}

impl BoundedLog {
    fn spawn(target: Target, max_bytes: usize) -> BoundedLog {
        let inner = Arc::new(Inner {
            queue: Mutex::new(State {
                lines: VecDeque::new(),
                bytes: 0,
            }),
            ready: Condvar::new(),
            dropped: AtomicUsize::new(0),
        });
        let log = BoundedLog {
            inner: inner.clone(),
            max_bytes,
        };
        std::thread::Builder::new()
            .name("log-writer".into())
            .spawn(move || {
                let mut target = target;
                loop {
                    let line = {
                        let mut st = inner.queue.lock().unwrap();
                        while st.lines.is_empty() {
                            st = inner.ready.wait(st).unwrap();
                        }
                        let line = st.lines.pop_front().unwrap();
                        st.bytes -= line.len();
                        line
                    };
                    target.write_all(&line);
                    let n = inner.dropped.swap(0, Ordering::Relaxed);
                    if n > 0 {
                        let msg = format!("ringer: log queue full; dropped {n} lines\n");
                        target.write_all(msg.as_bytes());
                    }
                }
            })
            .expect("spawn log writer thread");
        log
    }

    pub fn stdout(max_bytes: usize) -> BoundedLog {
        BoundedLog::spawn(Target::Stdout, max_bytes)
    }

    /// Write to `current`, rotating it to `previous` (one older file kept)
    /// when it passes `file_limit` bytes. Creates `current`'s directory.
    pub fn file(
        current: impl AsRef<Path>,
        previous: impl AsRef<Path>,
        file_limit: u64,
        max_bytes: usize,
    ) -> io::Result<BoundedLog> {
        let target = FileTarget::open(current.as_ref(), previous.as_ref(), file_limit)?;
        Ok(BoundedLog::spawn(Target::File(target), max_bytes))
    }

    fn push(&self, line: Vec<u8>) {
        let mut st = self.inner.queue.lock().unwrap();
        if st.bytes + line.len() > self.max_bytes {
            self.inner.dropped.fetch_add(1, Ordering::Relaxed);
            return;
        }
        st.bytes += line.len();
        st.lines.push_back(line);
        self.inner.ready.notify_one();
    }
}

impl<'a> tracing_subscriber::fmt::MakeWriter<'a> for BoundedLog {
    type Writer = LineWriter;

    fn make_writer(&'a self) -> Self::Writer {
        LineWriter {
            log: self.clone(),
            buf: Vec::new(),
            oversize: false,
        }
    }
}

pub struct LineWriter {
    log: BoundedLog,
    buf: Vec<u8>,
    oversize: bool,
}

impl Write for LineWriter {
    fn write(&mut self, b: &[u8]) -> io::Result<usize> {
        if self.buf.len() + b.len() > MAX_LINE {
            self.oversize = true;
        } else if !self.oversize {
            self.buf.extend_from_slice(b);
        }
        Ok(b.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

impl Drop for LineWriter {
    fn drop(&mut self) {
        if self.oversize {
            self.log.inner.dropped.fetch_add(1, Ordering::Relaxed);
        } else if !self.buf.is_empty() {
            self.log.push(std::mem::take(&mut self.buf));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, Instant};

    fn wait_for(what: &str, mut ok: impl FnMut() -> bool) {
        let deadline = Instant::now() + Duration::from_secs(3);
        while Instant::now() < deadline {
            if ok() {
                return;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        panic!("timed out waiting for {what}");
    }

    #[test]
    fn file_log_rotates_to_one_previous_file() {
        let dir = std::env::temp_dir().join(format!(
            "ringer-log-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let current = dir.join("ringer/current");
        let previous = dir.join("ringer/previous");
        // Creates the missing directory.
        let log = BoundedLog::file(&current, &previous, 1000, 1 << 20).unwrap();

        log.push(vec![b'a'; 600]);
        wait_for("first write", || {
            fs::metadata(&current)
                .map(|m| m.len() == 600)
                .unwrap_or(false)
        });

        // Passing the limit rotates the full current file to previous.
        log.push(vec![b'b'; 600]);
        wait_for("first rotation", || previous.is_file());
        wait_for("new current file", || {
            fs::metadata(&current)
                .map(|m| m.len() == 0)
                .unwrap_or(false)
        });
        let old = fs::read(&previous).unwrap();
        assert_eq!(old.len(), 1200);
        assert_eq!(old[0], b'a');
        assert_eq!(old[1199], b'b');

        // A second rotation overwrites the one older file, not a third one.
        log.push(vec![b'c'; 600]);
        wait_for("second current write", || {
            fs::metadata(&current)
                .map(|m| m.len() == 600)
                .unwrap_or(false)
        });
        log.push(vec![b'd'; 600]);
        wait_for("second rotation", || {
            fs::read(&previous)
                .map(|b| b.len() == 1200 && b[0] == b'c' && b[1199] == b'd')
                .unwrap_or(false)
        });
        assert!(current.is_file());
        assert!(!dir.join("ringer/@old").exists());
        let names: Vec<String> = fs::read_dir(current.parent().unwrap())
            .unwrap()
            .flatten()
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .collect();
        assert_eq!(names.len(), 2, "{names:?}");
        let _ = fs::remove_dir_all(&dir);
    }
}
