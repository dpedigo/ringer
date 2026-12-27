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
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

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
/// The most waiting for the writer thread.
const QUEUE_BYTES: usize = 1024 * 1024;
/// Size at which the camera's RAM log rotates to `previous`.
pub const LOG_FILE_BYTES: u64 = 1024 * 1024;

struct State {
    lines: VecDeque<Vec<u8>>,
    bytes: usize,
    dropped: usize,
    /// The writer thread is writing a line.
    writing: bool,
}

struct Inner {
    queue: Mutex<State>,
    ready: Condvar,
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
            fs::create_dir_all(dir)?;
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
        if self.size >= self.limit {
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

/// A `tracing_subscriber` `MakeWriter` that queues each event's line for a
/// writer thread, never blocking the caller. `fmt`'s layer formats an event
/// first and writes it in one call.
#[derive(Clone)]
pub struct BoundedLog(Arc<Inner>);

impl BoundedLog {
    fn spawn(mut target: Target) -> BoundedLog {
        let inner = Arc::new(Inner {
            queue: Mutex::new(State {
                lines: VecDeque::new(),
                bytes: 0,
                dropped: 0,
                writing: false,
            }),
            ready: Condvar::new(),
        });
        let log = BoundedLog(inner.clone());
        std::thread::Builder::new()
            .name("log-writer".into())
            .spawn(move || loop {
                let line = {
                    let mut st = inner.queue.lock().unwrap();
                    st.writing = false;
                    while st.lines.is_empty() {
                        st = inner.ready.wait(st).unwrap();
                    }
                    let line = st.lines.pop_front().unwrap();
                    st.bytes -= line.len();
                    st.writing = true;
                    line
                };
                target.write_all(&line);
                let n = std::mem::take(&mut inner.queue.lock().unwrap().dropped);
                if n > 0 {
                    let msg = format!("ringer: log queue full; dropped {n} lines\n");
                    target.write_all(msg.as_bytes());
                }
            })
            .expect("spawn log writer thread");
        log
    }

    pub fn stdout() -> BoundedLog {
        BoundedLog::spawn(Target::Stdout)
    }

    /// Write to `current`, rotating it to `previous` (one older file kept)
    /// when it passes `file_limit` bytes. Creates `current`'s directory.
    pub fn file(
        current: impl AsRef<Path>,
        previous: impl AsRef<Path>,
        file_limit: u64,
    ) -> io::Result<BoundedLog> {
        let target = FileTarget::open(current.as_ref(), previous.as_ref(), file_limit)?;
        Ok(BoundedLog::spawn(Target::File(target)))
    }

    /// Wait until everything queued is written, before the process ends; not
    /// for longer than `limit`.
    pub fn drain(&self, limit: Duration) {
        let deadline = Instant::now() + limit;
        while Instant::now() < deadline {
            let st = self.0.queue.lock().unwrap();
            if st.lines.is_empty() && !st.writing {
                return;
            }
            drop(st);
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    fn push(&self, line: Vec<u8>) {
        let mut st = self.0.queue.lock().unwrap();
        if line.len() > MAX_LINE || st.bytes + line.len() > QUEUE_BYTES {
            st.dropped += 1;
            return;
        }
        st.bytes += line.len();
        st.lines.push_back(line);
        self.0.ready.notify_one();
    }
}

impl<'a> tracing_subscriber::fmt::MakeWriter<'a> for BoundedLog {
    type Writer = &'a BoundedLog;

    fn make_writer(&'a self) -> Self::Writer {
        self
    }
}

impl Write for &BoundedLog {
    fn write(&mut self, b: &[u8]) -> io::Result<usize> {
        self.push(b.to_vec());
        Ok(b.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
        let dir = crate::fsutil::TestDir::new("log");
        let current = dir.join("ringer/current");
        let previous = dir.join("ringer/previous");
        // Creates the missing directory.
        let log = BoundedLog::file(&current, &previous, 1000).unwrap();

        log.push(vec![b'a'; 600]);
        log.drain(Duration::from_secs(3));
        assert_eq!(fs::metadata(&current).unwrap().len(), 600);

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
        wait_for("new current file again", || current.is_file());
        assert!(!dir.join("ringer/@old").exists());
        let names: Vec<String> = fs::read_dir(current.parent().unwrap())
            .unwrap()
            .flatten()
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .collect();
        assert_eq!(names.len(), 2, "{names:?}");
    }
}
