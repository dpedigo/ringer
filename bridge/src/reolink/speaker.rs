//! Talk on the doorbell's speaker: AAC from Protect is decoded, resampled to
//! 16 kHz, IMA ADPCM-encoded, and fed to `device`'s audio module (105) over
//! the bus, paced to its jitter buffer.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use opus_rs::OpusDecoder;
use tokio::sync::mpsc;

use super::adpcm::{self, Encoder, Frame, Resampler};
use super::bus::Bus;
use crate::camera::{Au, TalkSink};
use crate::media::audio::{AacMono, AAC_RATES};

/// What the talk listener hands the speaker: AAC access units or one Opus
/// packet.
enum Input {
    Units(Vec<Au>),
    Opus(Vec<u8>),
}

/// A talk session playing on the speaker. Dropping it (at [`TalkSink::end`])
/// ends the session's task, which drains and closes the speaker.
pub struct Speaker(mpsc::UnboundedSender<Input>);

impl Speaker {
    pub fn start(bus: Bus) -> Self {
        let (tx, rx) = mpsc::unbounded_channel();
        tokio::spawn(bus_session(bus, rx));
        Speaker(tx)
    }
}

impl TalkSink for Speaker {
    fn aac(&mut self, units: Vec<Au>) -> std::io::Result<()> {
        let _ = self.0.send(Input::Units(units));
        Ok(())
    }

    fn opus(&mut self, packet: &[u8]) -> std::io::Result<()> {
        let _ = self.0.send(Input::Opus(packet.to_vec()));
        Ok(())
    }

    fn end(self: Box<Self>) -> std::io::Result<String> {
        Ok("(speaker)".into())
    }
}

/// `device`'s audio module. One talker at a time: OPEN fails (-1) while
/// another holds the speaker, or while the system-config flag in message 2322
/// is set.
const AUDO: u32 = 105;
const MSG_TALK_OPEN: u32 = 6002;
const MSG_TALK_CLOSE: u32 = 6003;
const MSG_TALK_FEED: u32 = 6004;
const OPEN_TIMEOUT: Duration = Duration::from_secs(8);
/// `device` acks a FEED at once, but its bus task can be busy with a snapshot
/// for over a second under emulation; don't mistake that for a lost handle.
const FEED_TIMEOUT: Duration = Duration::from_secs(8);
/// Re-OPEN spacing after a FEED failed (the doorbell closed our handle) and
/// after an OPEN failed (another talker holds the speaker, ret -1).
const REOPEN_AFTER_DROP: Duration = Duration::from_secs(1);
const REOPEN_AFTER_FAIL: Duration = Duration::from_secs(2);
/// A doorbell press closes our handle and `device` drops talk for 5.3 s
/// after it, acking feeds with 0 meanwhile: open again once that's over.
const REOPEN_AFTER_PRESS: Duration = Duration::from_millis(5500);
/// Local frames kept (~1.3 s); older ones are dropped so a network burst
/// can't add latency. Each frame carries its own decoder state, so a drop
/// only costs that 64 ms.
const MAX_QUEUE: usize = 20;
/// The device starts playing at 15 queued frames and flushes everything at 40.
const DEVICE_START: u32 = 15;
const DEVICE_TARGET: u32 = 16;
/// Ticks (64 ms; frames arrive about one per tick, so 3 rides out jitter) without a new frame before a short queue is padded with
/// silence up to [`DEVICE_START`]: the device would never start playing it.
const PAD_GRACE_TICKS: u32 = 3;

/// Our model of the device's jitter buffer: it plays one frame per 64 ms once
/// 15 are queued, and re-arms that prebuffer when empty. The FEED ack doesn't
/// pace, so we do. We keep it at [`DEVICE_TARGET`] frames, well under the 40
/// that flush it. Pure, so it tests without a clock: call [`Pacer::tick`]
/// every 64 ms.
#[derive(Default, Debug)]
struct Pacer {
    queued: u32,
    playing: bool,
}

impl Pacer {
    fn tick(&mut self) {
        if self.playing {
            self.queued = self.queued.saturating_sub(1);
            if self.queued == 0 {
                self.playing = false;
            }
        }
    }

    /// Frames to send now with `avail` waiting: top up to the target, a few
    /// per tick while playing, the whole prebuffer at once before it starts.
    fn budget(&self, avail: usize) -> usize {
        let room = DEVICE_TARGET.saturating_sub(self.queued) as usize;
        let cap = if self.playing {
            3
        } else {
            DEVICE_TARGET as usize
        };
        avail.min(room).min(cap)
    }

    /// Silence frames to send so a short utterance plays: the device holds
    /// 1..15 frames without playing them, and nothing more is coming (our
    /// queue is empty and `quiet_ticks` passed without a new frame).
    fn padding(&self, queue_empty: bool, quiet_ticks: u32) -> usize {
        if queue_empty
            && !self.playing
            && (1..DEVICE_START).contains(&self.queued)
            && quiet_ticks >= PAD_GRACE_TICKS
        {
            (DEVICE_START - self.queued) as usize
        } else {
            0
        }
    }

    fn sent(&mut self) {
        self.queued += 1;
        if self.queued >= DEVICE_START {
            self.playing = true;
        }
    }

    /// The device lost our queue (handle closed).
    fn reset(&mut self) {
        *self = Self::default();
    }
}

/// Queue `f`, dropping the oldest frame past `max`. True if one was dropped.
fn push_bounded(q: &mut VecDeque<Box<Frame>>, f: Box<Frame>, max: usize) -> bool {
    q.push_back(f);
    if q.len() > max {
        q.pop_front();
        true
    } else {
        false
    }
}

/// What happened in one talk session, logged once when it ends.
#[derive(Default, Debug)]
struct Stats {
    frames: u64,
    /// Frames the device accepted (including padding).
    fed: u64,
    /// Silence frames among those.
    padded: u64,
    /// Frames dropped from the local queue (a burst).
    dropped: u64,
    feed_fails: u64,
    opens: u64,
    open_fails: u64,
    decode_errors: u64,
}

/// AAC / Opus -> 16 kHz ADPCM frames. Everything is reused between
/// datagrams.
struct Talker {
    dec: Option<((usize, u8), AacMono)>, // (rate index, channels), decoder
    opus: Option<Box<OpusDecoder>>,
    opus_pcm: Vec<f32>,
    rs: Resampler,
    mono: Vec<i16>,
    pcm: Vec<i16>,
    enc: Encoder,
    queue: VecDeque<Box<Frame>>,
}

impl Talker {
    fn new() -> Self {
        Self {
            dec: None,
            opus: None,
            opus_pcm: vec![0.0; adpcm::OUT_RATE as usize * 120 / 1000], // Opus's max packet
            rs: Resampler::new(adpcm::OUT_RATE),
            mono: Vec::with_capacity(2048),
            pcm: Vec::with_capacity(4096),
            enc: Encoder::default(),
            queue: VecDeque::new(),
        }
    }

    fn push_au(&mut self, au: &Au, stats: &mut Stats) {
        let Some(&rate) = AAC_RATES.get(au.rate_idx) else {
            stats.decode_errors += 1;
            return;
        };
        let key = (au.rate_idx, au.channels);
        if self.dec.as_ref().is_none_or(|(k, _)| *k != key) {
            // AudioSpecificConfig: object type 5, rate index 4, channels 4 bits.
            let asc = (((au.obj as u16) << 11)
                | ((au.rate_idx as u16) << 7)
                | ((au.channels as u16) << 3))
                .to_be_bytes();
            self.dec = AacMono::new(&asc, rate, au.channels).map(|d| (key, d));
        }
        let Some((_, dec)) = self.dec.as_mut() else {
            stats.decode_errors += 1;
            return;
        };
        self.mono.clear();
        if !dec.decode_mono(&au.data, &mut self.mono) {
            stats.decode_errors += 1;
            return;
        }
        self.push_pcm(rate, stats);
    }

    fn push_pcm(&mut self, rate: u32, stats: &mut Stats) {
        self.rs.set_rate(rate);
        self.rs.push(&self.mono, &mut self.pcm);
        let mut used = 0;
        while self.pcm.len() - used >= adpcm::BLOCK_SAMPLES {
            let mut f = Box::new([0u8; adpcm::FRAME_LEN]);
            self.enc
                .encode_block(&self.pcm[used..used + adpcm::BLOCK_SAMPLES], &mut f);
            used += adpcm::BLOCK_SAMPLES;
            stats.frames += 1;
            if push_bounded(&mut self.queue, f, MAX_QUEUE) {
                stats.dropped += 1;
            }
        }
        self.pcm.drain(..used);
    }

    /// One Opus packet (Protect's `serverudp-rtp` path, RTP header stripped).
    fn push_opus(&mut self, packet: &[u8], stats: &mut Stats) {
        // Decoded straight at the speaker's rate, so the resampler passes it through.
        if self.opus.is_none() {
            self.opus = OpusDecoder::new(adpcm::OUT_RATE as i32, 1)
                .ok()
                .map(Box::new);
        }
        let decoded = match self.opus.as_mut() {
            Some(dec) => dec.decode(packet, self.opus_pcm.len(), &mut self.opus_pcm),
            None => Err("no decoder"),
        };
        let n = match decoded {
            Ok(n) if n > 0 => n,
            _ => {
                stats.decode_errors += 1;
                return;
            }
        };
        self.mono.clear();
        self.mono.extend(
            self.opus_pcm[..n]
                .iter()
                .map(|&v| (v.clamp(-1.0, 1.0) * 32767.0) as i16),
        );
        self.push_pcm(adpcm::OUT_RATE, stats);
    }

    /// A frame of silence, run through the encoder so its state stays
    /// continuous with the real frames before it.
    fn silence(&mut self) -> Box<Frame> {
        let mut f = Box::new([0u8; adpcm::FRAME_LEN]);
        self.enc.encode_block(&[0i16; adpcm::BLOCK_SAMPLES], &mut f);
        f
    }
}

struct Link {
    bus: Bus,
    handle: Option<u32>,
    /// [`Bus::doorbell_presses`] just before the handle was opened.
    presses: u64,
    next_open: Instant,
    open_failing: bool, // logged the current failure already
}

impl Link {
    fn new(bus: Bus, next_open: Instant) -> Self {
        Self {
            bus,
            handle: None,
            presses: 0,
            next_open,
            open_failing: false,
        }
    }

    async fn open(&mut self, stats: &mut Stats) {
        self.next_open = Instant::now() + REOPEN_AFTER_FAIL;
        // Before the request: a press while OPEN is in flight must count.
        let presses = self.bus.doorbell_presses();
        let r = self
            .bus
            .request(AUDO, MSG_TALK_OPEN, vec![0; 8], OPEN_TIMEOUT)
            .await;
        match r {
            Ok(a) if a.ret >= 0 && a.data.len() >= 4 => {
                let h = u32::from_le_bytes([a.data[0], a.data[1], a.data[2], a.data[3]]);
                tracing::info!(handle = h, ret = a.ret, "TALKBACK: speaker opened");
                self.handle = Some(h);
                self.presses = presses;
                stats.opens += 1;
                self.open_failing = false;
            }
            other => {
                stats.open_fails += 1;
                let why = match &other {
                    Ok(a) => format!("ret {} data {:02x?}", a.ret, a.data),
                    Err(e) => format!("{e:#}"),
                };
                if self.open_failing {
                    tracing::debug!("TALKBACK: speaker open failed again: {why}");
                } else {
                    self.open_failing = true;
                    tracing::warn!("TALKBACK: speaker open failed (will retry): {why}");
                }
            }
        }
    }

    /// Has the doorbell been pressed since we opened? Then `device` closed our
    /// handle without a word (its feeds still ack 0): drop it and open again
    /// after the press's mute. True if that just happened.
    fn check_press(&mut self) -> bool {
        if self.handle.is_none() || self.bus.doorbell_presses() == self.presses {
            return false;
        }
        tracing::info!("TALKBACK: doorbell pressed; the camera closed talk, reopening");
        self.handle = None;
        self.next_open = Instant::now() + REOPEN_AFTER_PRESS;
        true
    }

    /// FEED one frame; false if the handle is no longer good.
    async fn feed(&mut self, h: u32, f: &Frame, stats: &mut Stats) -> bool {
        let feed = adpcm::feed_payload(h, f);
        let r = self
            .bus
            .request(AUDO, MSG_TALK_FEED, feed, FEED_TIMEOUT)
            .await;
        match r {
            Ok(a) if a.ret == 0 => {
                stats.fed += 1;
                tracing::debug!(handle = h, "TALKBACK: frame accepted");
                true
            }
            other => {
                stats.feed_fails += 1;
                let why = match &other {
                    Ok(a) => format!("ret {}", a.ret),
                    Err(e) => format!("{e:#}"),
                };
                tracing::warn!(handle = h, "TALKBACK: feed failed ({why}), reopening");
                // A timeout may have left the handle open on the device; close
                // it before reopening so a v1 talk session isn't refused.
                let _ = self
                    .bus
                    .post(AUDO, MSG_TALK_CLOSE, h.to_le_bytes().to_vec());
                self.handle = None;
                self.next_open = Instant::now() + REOPEN_AFTER_DROP;
                false
            }
        }
    }
}

/// Feed `f` and tell the pacer; false (pacer reset) if the handle was lost.
async fn feed_frame(
    link: &mut Link,
    pacer: &mut Pacer,
    stats: &mut Stats,
    h: u32,
    f: &Frame,
) -> bool {
    if link.feed(h, f, stats).await {
        pacer.sent();
        true
    } else {
        pacer.reset();
        false
    }
}

/// Send `n` silence frames (see [`Pacer::padding`]).
async fn pad(n: usize, talker: &mut Talker, link: &mut Link, pacer: &mut Pacer, stats: &mut Stats) {
    let Some(h) = link.handle else { return };
    if n > 0 {
        tracing::info!(
            frames = n,
            "TALKBACK: padding a short utterance with silence"
        );
    }
    for _ in 0..n {
        let f = talker.silence();
        if !feed_frame(link, pacer, stats, h, &f).await {
            return;
        }
        stats.padded += 1;
    }
}

/// One talk session on the speaker: receives the access units, and every
/// 64 ms sends the device what its jitter buffer needs ([`Pacer`]). Ends when
/// the listener drops its sender (idle).
async fn bus_session(bus: Bus, mut rx: mpsc::UnboundedReceiver<Input>) {
    let started = Instant::now();
    let mut talker = Talker::new();
    let mut pacer = Pacer::default();
    let mut link = Link::new(bus, started);
    let mut stats = Stats::default();
    let mut quiet = 0u32; // ticks since the last new frame
                          // Anchored at the session start; Delay so a stalled tick (an OPEN waiting
                          // on the device) doesn't turn into a burst afterwards.
    let mut tick = tokio::time::interval(Duration::from_millis(adpcm::FRAME_MS));
    tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
    loop {
        tokio::select! {
            input = rx.recv() => match input {
                Some(input) => {
                    let made = stats.frames;
                    match input {
                        Input::Units(units) => {
                            for au in &units {
                                talker.push_au(au, &mut stats);
                            }
                        }
                        Input::Opus(packet) => talker.push_opus(&packet, &mut stats),
                    }
                    if stats.frames != made {
                        quiet = 0;
                    }
                }
                None => break,
            },
            _ = tick.tick() => {
                quiet = quiet.saturating_add(1);
                pacer.tick();
                if link.check_press() {
                    pacer.reset();
                }
                if link.handle.is_none()
                    && !talker.queue.is_empty()
                    && Instant::now() >= link.next_open
                {
                    pacer.reset();
                    link.open(&mut stats).await;
                }
                if let Some(h) = link.handle {
                    for _ in 0..pacer.budget(talker.queue.len()) {
                        let Some(f) = talker.queue.pop_front() else { break };
                        if !feed_frame(&mut link, &mut pacer, &mut stats, h, &f).await {
                            break;
                        }
                    }
                }
                // The utterance (or what followed an underrun) is too short
                // for the device to start: top it up with silence.
                let n = pacer.padding(talker.queue.is_empty(), quiet);
                pad(n, &mut talker, &mut link, &mut pacer, &mut stats).await;
            }
        }
    }
    if let Some(h) = link.handle {
        // Normally the idle wait already drained the device; if not, make the
        // tail play (pad it to the start threshold) and let it finish.
        let real = pacer.queued as u64;
        let n = pacer.padding(true, PAD_GRACE_TICKS);
        pad(n, &mut talker, &mut link, &mut pacer, &mut stats).await;
        if real > 0 {
            tokio::time::sleep(Duration::from_millis(adpcm::FRAME_MS * (real + 1))).await;
        }
        match link
            .bus
            .post(AUDO, MSG_TALK_CLOSE, h.to_le_bytes().to_vec())
        {
            Ok(()) => tracing::debug!(handle = h, "TALKBACK: speaker closed"),
            Err(e) => tracing::warn!("TALKBACK: speaker close failed: {e:#}"),
        }
    }
    tracing::info!(
        secs = format!("{:.1}", started.elapsed().as_secs_f32()),
        left = talker.queue.len(),
        ?stats,
        "TALKBACK: speaker session ended"
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The whole speaker path without a camera: AAC datagrams in, through the
    /// real bus client, to a fake router and audio module. Checks the OPEN,
    /// FEED and CLOSE messages, real-time pacing, and the reopen after a
    /// doorbell press. Takes ~10 s.
    #[tokio::test]
    async fn speaker_end_to_end_over_a_fake_bus() {
        use crate::reolink::bus::fake_router::{serve, Seen};
        let _test_lock = crate::reolink::bus::TEST_BUS_LOCK.lock().await;
        use std::sync::{Arc, Mutex};
        let aac = std::fs::read(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/tests/fixtures/talk-22050.aac"
        ))
        .unwrap();
        let mut aus = Vec::new();
        let mut rest = &aac[..];
        while let Some((au, r)) = crate::protect::talkback::split_adts(rest) {
            assert_eq!(au.rate_idx, 7); // 22050 Hz
            aus.push(au);
            rest = r;
        }
        assert!(aus.len() > 30, "{} ADTS frames", aus.len());

        let path = std::env::temp_dir().join(format!("ringer-bus-{}", std::process::id()));
        let _ = std::fs::remove_file(&path);
        let seen = Arc::new(Mutex::new(Seen::default()));
        let (press, press_rx) = mpsc::unbounded_channel();
        tokio::spawn(serve(path.clone(), seen.clone(), press_rx));
        tokio::time::sleep(Duration::from_millis(50)).await;
        let (events, _rx) = mpsc::unbounded_channel();
        let bus = Bus::default();
        tokio::spawn(bus.clone().run(path.to_string_lossy().into_owned(), events));
        while !bus.connected() {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }

        let (tx, rx) = mpsc::unbounded_channel();
        let session = tokio::spawn(bus_session(bus, rx));
        // Real time: 1024 samples per AAC frame at 22050 Hz.
        let send_all = |tx: mpsc::UnboundedSender<Input>, aus: Vec<Au>| async move {
            for a in aus {
                tx.send(Input::Units(vec![a])).unwrap();
                tokio::time::sleep(Duration::from_micros(46_440)).await;
            }
        };
        send_all(tx.clone(), aus.clone()).await;
        tokio::time::sleep(Duration::from_millis(1500)).await;
        let first = seen.lock().unwrap().feeds.len();
        let pressed = Instant::now();
        press.send(()).unwrap();
        tokio::time::sleep(Duration::from_millis(200)).await;
        send_all(tx.clone(), aus.clone()).await;
        tokio::time::sleep(Duration::from_millis(6000)).await;
        drop(tx);
        session.await.unwrap();
        tokio::time::sleep(Duration::from_millis(100)).await;

        let seen = seen.lock().unwrap();
        // 1.5 s of audio = 23 blocks of 1024 samples at 16 kHz.
        assert!((20..=24).contains(&first), "first session fed {first}");
        assert_eq!(seen.opens, vec![vec![0; 8], vec![0; 8]]);
        assert_eq!(seen.closes, vec![0u32.to_le_bytes().to_vec()]);
        for (_, f) in &seen.feeds {
            assert_eq!(f.len(), 4508);
            assert_eq!(&f[..4], &[0; 4]); // handle
            assert_eq!(&f[4..8], b"01wb");
            assert_eq!(&f[4504..], &528u32.to_le_bytes());
        }
        // Never more than the device's target ahead of real time.
        let t0 = seen.feeds[0].0;
        for (i, (t, _)) in seen.feeds[..first].iter().enumerate() {
            let due = Duration::from_millis(64) * (i as u32).saturating_sub(DEVICE_TARGET);
            assert!(
                t.duration_since(t0) + Duration::from_millis(70) >= due,
                "feed {i} early"
            );
        }
        // After the press, nothing until the camera's mute is over.
        let after: Vec<_> = seen.feeds[first..].iter().map(|(t, _)| *t).collect();
        assert!(!after.is_empty(), "no feeds after the press");
        assert!(after
            .iter()
            .all(|t| t.duration_since(pressed) >= REOPEN_AFTER_PRESS));
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn opus_becomes_adpcm_frames() {
        use opus_rs::{Application, OpusEncoder};
        let sr = 16_000u32;
        let pcm: Vec<i16> = (0..sr)
            .map(|n| {
                ((2.0 * std::f32::consts::PI * 440.0 * n as f32 / sr as f32).sin() * 12000.0) as i16
            })
            .collect();
        let mut enc = OpusEncoder::new(sr as i32, 1, Application::Voip).unwrap();
        enc.bitrate_bps = 24_000;
        let mut packet = vec![0u8; 512];
        let mut talker = Talker::new();
        let mut stats = Stats::default();
        for chunk in pcm.chunks(320) {
            let n = enc.encode_i16(chunk, 320, &mut packet).unwrap();
            talker.push_opus(&packet[..n], &mut stats);
        }
        assert_eq!(stats.decode_errors, 0);
        assert!(!talker.queue.is_empty(), "no ADPCM frames made");
    }

    #[test]
    fn pacer_pads_a_short_utterance() {
        let mut p = Pacer::default();
        assert_eq!(p.padding(true, 99), 0); // nothing queued at the device
        for _ in 0..10 {
            p.sent();
        }
        assert!(!p.playing);
        assert_eq!(p.padding(true, 0), 0); // still within the grace
        assert_eq!(p.padding(false, 99), 0); // more frames waiting locally
        assert_eq!(p.padding(true, PAD_GRACE_TICKS), 5);
        for _ in 0..5 {
            p.sent();
        }
        assert!(p.playing);
        assert_eq!(p.padding(true, 99), 0); // playing: nothing more
                                            // Plays out, runs dry, and re-arms; a short follow-up needs padding again.
        for _ in 0..15 {
            p.tick();
        }
        assert!(!p.playing);
        p.sent();
        assert_eq!(p.padding(true, PAD_GRACE_TICKS), 14);
    }

    #[test]
    fn pacer_prebuffers_then_streams() {
        // Source delivers one frame per tick, as Protect does.
        let mut p = Pacer::default();
        let mut sent = 0;
        let mut started_at = None;
        for t in 0..100u32 {
            p.tick();
            let n = p.budget(1);
            for _ in 0..n {
                p.sent();
                sent += 1;
            }
            if p.playing && started_at.is_none() {
                started_at = Some(t);
            }
            assert!(p.queued <= DEVICE_TARGET);
        }
        assert_eq!(started_at, Some(14)); // 15th frame starts playback
        assert_eq!(sent, 100);
        assert!(p.playing);
    }

    #[test]
    fn pacer_burst_is_bounded_and_underrun_rearms() {
        let mut p = Pacer::default();
        // A burst of 30 waiting frames: send the prebuffer, no more.
        assert_eq!(p.budget(30), DEVICE_TARGET as usize);
        for _ in 0..16 {
            p.sent();
        }
        assert!(p.playing);
        assert_eq!(p.budget(30), 0); // at target
        p.tick();
        assert_eq!(p.budget(30), 1); // one slot freed
                                     // Nothing sent for a second: the device ran dry and re-arms.
        for _ in 0..20 {
            p.tick();
        }
        assert!(!p.playing);
        assert_eq!(p.queued, 0);
    }

    #[test]
    fn queue_drops_oldest() {
        let mut q = VecDeque::new();
        let mut dropped = 0;
        for i in 0..25u8 {
            let mut f = Box::new([0u8; adpcm::FRAME_LEN]);
            f[0] = i;
            dropped += push_bounded(&mut q, f, 20) as u32;
        }
        assert_eq!((q.len(), dropped, q[0][0]), (20, 5, 5));
    }
}
