//! The TCP push to Protect's media server, shared by the cameras' streams:
//! connect, bootstrap, write muxer output, notice the server closing, and log
//! progress every 10 s.

use crate::camera::{Osd, VideoCodec};
use anyhow::{Context, Result};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};
use tokio::io::{AsyncReadExt, AsyncWrite, AsyncWriteExt};
use tokio::net::tcp::{OwnedReadHalf, OwnedWriteHalf};
use tokio::net::TcpStream;

use super::xflv;

/// How long connecting to Protect's media server may take.
const CONNECT_TIMEOUT: Duration = Duration::from_secs(5);
/// How long one media write may block before the peer is taken as stalled.
const WRITE_TIMEOUT: Duration = Duration::from_secs(15);

async fn write_all_timeout<W: AsyncWrite + Unpin>(
    wr: &mut W,
    out: &[u8],
    timeout: Duration,
) -> Result<()> {
    match tokio::time::timeout(timeout, wr.write_all(out)).await {
        Ok(r) => r.context("media server closed (write)"),
        Err(_) => anyhow::bail!(
            "media server stalled (write timed out after {} s)",
            timeout.as_secs()
        ),
    }
}

/// Where one stream goes: Protect's media server at `host:port`, as stream
/// `key` (video1..3), announced with `info`.
pub struct Target {
    pub host: String,
    pub port: u16,
    pub key: String,
    pub info: xflv::StreamInfo,
    /// Keyframe interval in seconds.
    pub idr_secs: u32,
    pub osd: Osd,
    /// Called once the source knows which video codec it carries.
    pub on_codec: Option<std::sync::Arc<dyn Fn(VideoCodec) + Send + Sync>>,
    /// Whether the media server has the stream: set while a [`Sink`] is open.
    pub connected: Arc<AtomicBool>,
}

impl Target {
    /// Tell Protect's video state which codec this source carries.
    pub fn set_codec(&self, codec: VideoCodec) {
        if let Some(f) = &self.on_codec {
            f(codec);
        }
    }
}

pub struct Sink {
    rd: OwnedReadHalf,
    wr: OwnedWriteHalf,
    key: String,
    started: Instant,
    last_report: Instant,
    sent: u64,
    from_server: u64,
    cbuf: [u8; 256],
    connected: Arc<AtomicBool>,
}

impl Drop for Sink {
    fn drop(&mut self) {
        self.connected.store(false, Ordering::Relaxed);
    }
}

impl Sink {
    pub async fn connect(t: &Target, mux: &xflv::Muxer) -> Result<Self> {
        let sock = tokio::time::timeout(
            CONNECT_TIMEOUT,
            TcpStream::connect((t.host.as_str(), t.port)),
        )
        .await
        .context("connecting to media server timed out")?
        .context("connecting to media server")?;
        sock.set_nodelay(true).ok();
        crate::net::tune_protect_socket(&sock);
        let (rd, wr) = sock.into_split();
        let now = Instant::now();
        let mut sink = Sink {
            rd,
            wr,
            key: t.key.clone(),
            started: now,
            last_report: now,
            sent: 0,
            from_server: 0,
            cbuf: [0; 256],
            connected: t.connected.clone(),
        };
        sink.write(&mux.bootstrap(&t.info)).await?;
        sink.connected.store(true, Ordering::Relaxed);
        Ok(sink)
    }

    /// Write muxer output (empty is a no-op).
    pub async fn write(&mut self, out: &[u8]) -> Result<()> {
        if !out.is_empty() {
            write_all_timeout(&mut self.wr, out, WRITE_TIMEOUT).await?;
            self.sent += out.len() as u64;
        }
        Ok(())
    }

    /// Write `out` and empty it, keeping its buffer for the next frame.
    pub async fn send(&mut self, out: &mut Vec<u8>) -> Result<()> {
        self.write(out).await?;
        out.clear();
        Ok(())
    }

    /// Wait for the server to send something. Protect sends nothing useful on
    /// this socket, so this only returns to report that it closed (Err).
    pub async fn watch_server(&mut self, mux: &xflv::Muxer) -> Result<()> {
        loop {
            let n = self.rd.read(&mut self.cbuf).await.unwrap_or(0);
            if n == 0 {
                anyhow::bail!(
                    "media server closed after {:.1}s ({} B sent, {} tags, {} keyframes)",
                    self.started.elapsed().as_secs_f32(),
                    self.sent,
                    mux.stats.tags,
                    mux.stats.keyframes
                );
            }
            self.from_server += n as u64;
            tracing::debug!(
                key = self.key,
                n,
                "<- media server: {:02x?}",
                &self.cbuf[..n.min(32)]
            );
        }
    }

    /// Log progress, at most every 10 s.
    pub fn report(&mut self, mux: &xflv::Muxer) {
        if self.last_report.elapsed() < Duration::from_secs(10) {
            return;
        }
        self.last_report = Instant::now();
        tracing::info!(
            key = self.key,
            secs = self.started.elapsed().as_secs(),
            sent = self.sent,
            tags = mux.stats.tags,
            keyframes = mux.stats.keyframes,
            opus = mux.stats.opus,
            opus_real = mux.stats.opus_real,
            from_server = self.from_server,
            "streaming"
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn write_timeout_detects_a_stalled_peer() {
        // A duplex with no reader: 64 bytes fill its 16-byte buffer and block.
        let (mut a, _b) = tokio::io::duplex(16);
        let started = Instant::now();
        let err = write_all_timeout(&mut a, &[0u8; 64], Duration::from_millis(50))
            .await
            .unwrap_err();
        assert!(err.to_string().contains("stalled"), "{err:#}");
        assert!(started.elapsed() < Duration::from_secs(2));
    }
}
