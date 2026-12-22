//! Two-way talk, as Protect sends it.
//!
//! Protect sends `ChangeTalkbackSettings` (e.g. typeFmt aac, typeIn serverudp,
//! 22050 Hz mono, bindPort 7004) and stores the camera's reply as its talkback
//! settings. When someone presses Talk, audio arrives as UDP datagrams on that
//! port: no start/stop message, the datagrams ARE the session (so on the
//! bench with Protect 7.4.114's web UI and phone app). A session starts at the
//! first datagram and ends after [`IDLE_END`] without one. Both containers are
//! unwrapped here: the camera's speaker ([`Camera::talk`]) gets AAC as access
//! units and RTP (the Opus path, `typeIn serverudp-rtp`) as Opus packets; a
//! camera without one drops the session's audio.
//!
//! Protect's first `ChangeTalkbackSettings` after connecting asks for ADTS AAC
//! at 22.05 kHz on UDP 7004; when someone talks, the web UI and the phone app
//! both switch it to Opus over RTP at 24 kHz.

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use tokio::net::UdpSocket;

use crate::camera::{Au, Camera, TalkSink};
use crate::media::audio::AAC_RATES;

/// Two-way talk's state: the format Protect announced and the ports being
/// listened on. Clones share it.
#[derive(Clone)]
pub struct Talkback(Arc<Inner>);

struct Inner {
    /// Sample rate / channels Protect last announced (for raw AAC -> ADTS).
    format: Mutex<(u32, u8)>,
    ports: Mutex<Vec<u16>>,
}

impl Default for Talkback {
    fn default() -> Self {
        Talkback(Arc::new(Inner {
            format: Mutex::new((22050, 1)),
            ports: Mutex::new(Vec::new()),
        }))
    }
}

const IDLE_END: Duration = Duration::from_secs(3);

impl Talkback {
    pub fn set_format(&self, rate: u32, channels: u8) {
        if let Ok(mut f) = self.0.format.lock() {
            *f = (rate, channels.max(1));
        }
    }

    /// Start listening on `port` (once per port).
    pub fn ensure_listener<C: Camera>(&self, port: u16, camera: Arc<C>) {
        {
            let mut ports = self.0.ports.lock().unwrap();
            if ports.contains(&port) {
                return;
            }
            ports.push(port);
        }
        let talkback = self.clone();
        tokio::spawn(async move {
            if let Err(e) = listen(talkback.clone(), port, camera).await {
                tracing::warn!(port, "talkback listener failed: {e:#}");
                talkback.0.ports.lock().unwrap().retain(|p| *p != port);
            }
        });
    }

    /// The announced raw-AAC format as (rate index, channels), or None if
    /// the rate isn't one AAC has.
    fn raw_format(&self) -> Option<(usize, u8)> {
        let (rate, channels) = *self.0.format.lock().unwrap();
        AAC_RATES
            .iter()
            .position(|r| *r == rate)
            .map(|i| (i, channels))
    }

    /// A datagram as access units: its ADTS frames, or the one raw AAC frame
    /// (rate/channels from the announced format). Not for RTP. False if some
    /// of it was unusable (truncated or corrupt ADTS, or an unknown rate);
    /// the access units before that are still returned.
    fn units(&self, kind: Kind, mut d: &[u8]) -> (Vec<Au>, bool) {
        let mut out = Vec::new();
        if kind == Kind::RawAac {
            let Some((rate_idx, channels)) = self.raw_format() else {
                return (out, false);
            };
            out.push(Au {
                obj: 2,
                rate_idx,
                channels,
                data: d.to_vec(),
            });
            return (out, true);
        }
        while !d.is_empty() {
            let Some((au, rest)) = split_adts(d) else {
                return (out, false);
            };
            out.push(au);
            d = rest;
        }
        (out, true)
    }
}

#[derive(PartialEq, Clone, Copy, Debug)]
enum Kind {
    Adts,
    RawAac,
    Rtp,
}

fn classify(d: &[u8]) -> Kind {
    if d.len() >= 2 && d[0] == 0xFF && d[1] & 0xF0 == 0xF0 {
        Kind::Adts
    } else if d.len() >= 12 && d[0] >> 6 == 2 {
        Kind::Rtp // RTP version 2
    } else {
        Kind::RawAac
    }
}

fn hex(d: &[u8]) -> String {
    use std::fmt::Write as _;
    let mut s = String::with_capacity(d.len() * 2);
    for b in d {
        let _ = write!(s, "{b:02x}");
    }
    s
}

/// Next ADTS frame at the start of `d`, and the rest.
pub fn split_adts(d: &[u8]) -> Option<(Au, &[u8])> {
    if d.len() < 7 || d[0] != 0xFF || d[1] & 0xF0 != 0xF0 {
        return None;
    }
    let hl = if d[1] & 1 == 0 { 9 } else { 7 }; // CRC present
    let len = ((d[3] as usize & 3) << 11) | ((d[4] as usize) << 3) | (d[5] as usize >> 5);
    if len < hl || len > d.len() {
        return None;
    }
    let au = Au {
        obj: (d[2] >> 6) + 1,
        rate_idx: ((d[2] >> 2) & 15) as usize,
        channels: ((d[2] & 1) << 2) | (d[3] >> 6),
        data: d[hl..len].to_vec(),
    };
    Some((au, &d[len..]))
}

/// The Opus payload of an RTP version-2 datagram (RFC 3550): skip the fixed
/// header, CSRC list, header extension and padding.
fn rtp_payload(d: &[u8]) -> Option<&[u8]> {
    if d.len() < 12 || d[0] >> 6 != 2 {
        return None;
    }
    let mut off = 12 + 4 * (d[0] & 0x0f) as usize;
    if d[0] & 0x10 != 0 {
        if d.len() < off + 4 {
            return None;
        }
        let words = u16::from_be_bytes([d[off + 2], d[off + 3]]) as usize;
        off += 4 + 4 * words;
    }
    if off >= d.len() {
        return None;
    }
    let mut end = d.len();
    if d[0] & 0x20 != 0 {
        let pad = *d.last()? as usize;
        if pad == 0 || pad > end - off {
            return None;
        }
        end -= pad;
    }
    Some(&d[off..end])
}

struct Session {
    kind: Kind,
    /// None: the camera has no speaker, and the audio is dropped.
    sink: Option<Box<dyn TalkSink>>,
    started: Instant,
    last: Instant,
    datagrams: u64,
    bytes: u64,
    /// Datagrams that were all or partly unusable (malformed RTP, truncated
    /// or corrupt ADTS, raw AAC at an unknown rate): what was usable went on.
    bad_datagrams: u64,
    from: std::net::SocketAddr,
}

impl Session {
    /// A datagram `d` from `from` with no session open: start one.
    fn start<C: Camera>(
        camera: &C,
        talkback: &Talkback,
        from: std::net::SocketAddr,
        d: &[u8],
    ) -> Self {
        let kind = classify(d);
        let first = hex(&d[..d.len().min(16)]);
        let sink = camera.talk();
        if sink.is_some() {
            tracing::info!(%from, ?kind, %first, "TALKBACK: audio arriving, session started");
        } else {
            tracing::warn!(%from, ?kind, %first, "TALKBACK: audio arriving, no speaker: dropping it");
        }
        if kind == Kind::RawAac && talkback.raw_format().is_none() {
            let (rate, _) = *talkback.0.format.lock().unwrap();
            tracing::warn!(
                rate,
                "TALKBACK: raw AAC at a rate AAC doesn't have: none of it can play"
            );
        }
        Self {
            kind,
            sink,
            started: Instant::now(),
            last: Instant::now(),
            datagrams: 0,
            bytes: 0,
            bad_datagrams: 0,
            from,
        }
    }

    fn put(&mut self, talkback: &Talkback, d: &[u8]) -> std::io::Result<()> {
        tracing::debug!(len = d.len(), data = %hex(d), "TALKBACK: datagram");
        let ok = match (&mut self.sink, self.kind) {
            (None, _) => true,
            (Some(sink), Kind::Rtp) => match rtp_payload(d) {
                Some(packet) => sink.opus(packet).map(|()| true)?,
                None => false,
            },
            (Some(sink), kind) => {
                let (units, ok) = talkback.units(kind, d);
                if !units.is_empty() {
                    sink.aac(units)?;
                }
                ok
            }
        };
        if !ok {
            self.bad_datagrams += 1;
        }
        self.last = Instant::now();
        self.datagrams += 1;
        self.bytes += d.len() as u64;
        Ok(())
    }

    /// Idle too long: close the sink and log.
    fn end(self) -> std::io::Result<()> {
        let target = match self.sink {
            Some(sink) => sink.end()?,
            None => "dropped (no speaker)".to_string(),
        };
        tracing::info!(
            %target, kind = ?self.kind, datagrams = self.datagrams, bytes = self.bytes,
            bad_datagrams = self.bad_datagrams,
            secs = format!("{:.1}", (self.last - self.started).as_secs_f32()),
            "TALKBACK: session ended (idle)"
        );
        Ok(())
    }
}

async fn listen<C: Camera>(talkback: Talkback, port: u16, camera: Arc<C>) -> anyhow::Result<()> {
    let sock = UdpSocket::bind(("0.0.0.0", port)).await?;
    tracing::info!(port, "TALKBACK: listening on udp");
    let mut buf = vec![0u8; 65536];
    let mut cur: Option<Session> = None;
    loop {
        let recv = tokio::time::timeout(Duration::from_millis(500), sock.recv_from(&mut buf)).await;
        if cur.as_ref().is_some_and(|s| s.last.elapsed() >= IDLE_END) {
            if let Some(s) = cur.take() {
                s.end()?;
            }
        }
        let Ok(res) = recv else { continue };
        let (n, from) = res?;
        let d = &buf[..n];
        if cur.as_ref().is_some_and(|s| s.from != from) {
            continue; // another sender during a session
        }
        let s = match &mut cur {
            Some(s) => s,
            None => cur.insert(Session::start(&*camera, &talkback, from, d)),
        };
        s.put(&talkback, d)?;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::adts_header;

    #[test]
    fn rtp_payload_skips_headers_and_padding() {
        // v2, CSRC count 1, extension flag, 20 bytes payload, 3 bytes padding.
        let mut d = vec![0xB1u8, 111, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1];
        d.extend_from_slice(&[0xaa; 4]); // CSRC
        d.extend_from_slice(&[0, 0, 0, 1, 0x11, 0x22, 0x33, 0x44]); // extension (1 word)
        d.extend_from_slice(&[0x55; 20]);
        d.extend_from_slice(&[0, 0, 3]);
        assert_eq!(rtp_payload(&d), Some(&[0x55; 20][..]));
        // Version 1 is not RTP v2.
        d[0] = 0x41;
        assert!(rtp_payload(&d).is_none());
    }

    #[test]
    fn adts_header_fields() {
        // 22050 Hz (index 7), mono, 100-byte frame -> 107 total.
        let h = adts_header(2, 7, 1, 100);
        assert_eq!(&h[..2], &[0xFF, 0xF1]);
        assert_eq!((h[2] >> 2) & 0x0F, 7);
        let len = ((h[3] as usize & 3) << 11) | ((h[4] as usize) << 3) | (h[5] as usize >> 5);
        assert_eq!(len, 107);
    }

    #[test]
    fn adts_split_round_trip() {
        let mut d = Vec::new();
        for n in [10usize, 20] {
            d.extend_from_slice(&adts_header(2, 7, 1, n));
            d.extend(std::iter::repeat_n(0xAB, n));
        }
        let (a, rest) = split_adts(&d).unwrap();
        assert_eq!((a.obj, a.rate_idx, a.channels, a.data.len()), (2, 7, 1, 10));
        let (b, rest) = split_adts(rest).unwrap();
        assert_eq!(b.data.len(), 20);
        assert!(rest.is_empty());
        assert!(split_adts(&d[..12]).is_none()); // truncated
    }

    #[test]
    fn truncated_adts_is_counted() {
        let mut d = Vec::new();
        for n in [10usize, 20] {
            d.extend_from_slice(&adts_header(2, 7, 1, n));
            d.extend(std::iter::repeat_n(0xAB, n));
        }
        let talkback = Talkback::default();
        let (u, ok) = talkback.units(Kind::Adts, &d);
        assert_eq!((u.len(), ok), (2, true));
        let (u, ok) = talkback.units(Kind::Adts, &d[..d.len() - 1]);
        assert_eq!((u.len(), ok), (1, false), "the good frame still goes on");
    }
}
