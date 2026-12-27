//! Live-view audio: AAC -> Opus transcode (pure Rust). Protect's live relay
//! only plays Opus, so without this the live stream is silent; recordings use
//! the AAC we forward verbatim. symphonia decodes the source AAC to PCM,
//! opus_rs encodes Opus — no C, and it cross-compiles to musl ARM like the
//! rest. Mono, 20 ms CELT-fullband frames (source upsampled to 48 kHz).
//!
//! Protect opens three streams (video1/2/3) carrying the same audio, so the
//! transcode runs ONCE per process: the [`push`]/[`Reader`] hub below has one
//! stream (the leader) feed AAC and encode, and every stream's muxer reads the
//! shared Opus frames into its own 20 ms slots (silence when none is ready).
//!
//! At Opus complexity 0 the transcode takes ~4-6% of the camera's A9.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicI32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use opus_rs::{Application, OpusEncoder};
use symphonia_codec_aac::AacDecoder;
use symphonia_core::audio::{Channels, Position};
use symphonia_core::codecs::audio::{
    well_known::CODEC_ID_AAC, AudioCodecParameters, AudioDecoder, AudioDecoderOptions,
};
use symphonia_core::packet::PacketRef;
use symphonia_core::units;

/// Source rates we accept: each divides 48 kHz, so upsampling to Opus's 48 kHz
/// is an integer factor (no fractional resampler).
const OPUS_RATES: [u32; 5] = [8000, 12000, 16000, 24000, 48000];
/// AAC sampling-frequency index -> rate (ISO 14496-3), as ADTS and the
/// AudioSpecificConfig carry it.
pub const AAC_RATES: [u32; 13] = [
    96000, 88200, 64000, 48000, 44100, 32000, 24000, 22050, 16000, 12000, 11025, 8000, 7350,
];
/// Opus frame length in ms (matches the muxer's OPUS_FRAME_MS slot).
const FRAME_MS: u32 = 20;
/// We encode at 48 kHz fullband. Protect's live relay only plays the
/// CELT-fullband mode (TOC config 31) its own silent keep-alive frames use;
/// SILK/wideband packets (what Voip@16k produces) are received but not played.
/// RestrictedLowDelay forces CELT-only, and 48 kHz input makes it fullband, so
/// our frames match that config — the source audio is just band-limited within.
const OPUS_RATE: u32 = 48_000;

/// AAC access units -> mono i16 PCM at the stream's own rate. Shared by the
/// live-view transcode and the talk path; reuses its sample buffer.
pub struct AacMono {
    dec: AacDecoder,
    buf: Vec<i16>, // one access unit, channels interleaved
}

impl AacMono {
    /// Build from the AudioSpecificConfig and its declared rate/channels.
    /// None (logged) if the decoder can't be set up.
    pub fn new(asc: &[u8], rate: u32, channels: u8) -> Option<Self> {
        let mut params = AudioCodecParameters::new();
        params
            .for_codec(CODEC_ID_AAC)
            .with_sample_rate(rate)
            .with_extra_data(asc.to_vec().into_boxed_slice());
        params.with_channels(Channels::Positioned(if channels >= 2 {
            Position::FRONT_LEFT | Position::FRONT_RIGHT
        } else {
            Position::FRONT_LEFT
        }));
        let dec = AacDecoder::try_new(&params, &AudioDecoderOptions::default())
            .map_err(|e| tracing::warn!("AAC decoder init failed: {e}"))
            .ok()?;
        Some(Self {
            dec,
            buf: Vec::new(),
        })
    }

    /// Decode one raw access unit, appending its samples (channels averaged
    /// to mono) to `out`. False if the frame didn't decode.
    pub fn decode_mono(&mut self, au: &[u8], out: &mut Vec<i16>) -> bool {
        let packet = PacketRef::new(0, units::Timestamp::new(0), units::Duration::new(0), au);
        let decoded = match self.dec.decode_ref(&packet) {
            Ok(d) => d,
            Err(e) => {
                tracing::debug!("AAC decode error: {e}");
                return false;
            }
        };
        let ch = decoded.spec().channels().count().max(1);
        decoded.copy_to_vec_interleaved(&mut self.buf);
        let s = &self.buf;
        if ch == 1 {
            out.extend_from_slice(s);
        } else {
            out.extend(
                s.chunks_exact(ch)
                    .map(|f| (f.iter().map(|&v| v as i32).sum::<i32>() / ch as i32) as i16),
            );
        }
        true
    }
}

pub struct AudioTranscoder {
    dec: AacMono,
    mono: Vec<i16>, // reused decode output
    enc: OpusEncoder,
    pcm: VecDeque<i16>, // decoded mono samples (at source rate) awaiting framing
    frame: usize,       // source samples per 20 ms (rate / 50)
    up: usize,          // integer upsample factor to 48 kHz (48000 / rate)
    out_frame: usize,   // 48 kHz samples per 20 ms (960)
    last: i16,          // last source sample, for continuous interpolation
    up_buf: Vec<i16>,   // reused 48 kHz frame
    scratch: Vec<u8>,
}

impl AudioTranscoder {
    /// Build from the AAC AudioSpecificConfig and its declared rate/channels.
    /// Returns None (caller falls back to silence) if the rate isn't one Opus
    /// encodes natively, or decoder/encoder setup fails.
    pub fn new(asc: &[u8], rate: u32, channels: u8) -> Option<Self> {
        if !OPUS_RATES.contains(&rate) {
            tracing::warn!(
                rate,
                "AAC rate is not a native Opus rate; live-audio transcode off"
            );
            return None;
        }
        let dec = AacMono::new(asc, rate, channels)?;
        // CELT-only (RestrictedLowDelay) at 48 kHz -> fullband, matching the
        // mode Protect plays. 32 kbps CBR is plenty for a band-limited source.
        let mut enc = OpusEncoder::new(OPUS_RATE as i32, 1, Application::RestrictedLowDelay)
            .map_err(|e| tracing::warn!("Opus encoder init failed: {e}"))
            .ok()?;
        enc.bitrate_bps = 32_000;
        enc.use_cbr = true;
        enc.complexity = COMPLEXITY.load(Ordering::Relaxed);
        let frame = (rate / (1000 / FRAME_MS)) as usize;
        Some(Self {
            dec,
            mono: Vec::with_capacity(2048),
            enc,
            pcm: VecDeque::new(),
            frame,
            up: (OPUS_RATE / rate) as usize,
            out_frame: (OPUS_RATE / (1000 / FRAME_MS)) as usize,
            last: 0,
            up_buf: Vec::with_capacity((OPUS_RATE / (1000 / FRAME_MS)) as usize),
            scratch: vec![0u8; 1024],
        })
    }

    /// Decode one raw AAC access unit, downmix to mono, and buffer the PCM.
    pub fn push_aac(&mut self, au: &[u8]) {
        self.mono.clear();
        if !self.dec.decode_mono(au, &mut self.mono) {
            return; // a bad frame shouldn't kill the stream
        }
        self.pcm.extend(self.mono.drain(..));
        // Bound latency/memory: keep at most ~1 s of audio buffered (50 frames).
        while self.pcm.len() > self.frame * 50 {
            self.pcm.pop_front();
        }
    }

    /// One 20 ms Opus packet if enough PCM is buffered, else None (the muxer
    /// then emits a silent frame for that slot).
    pub fn next_opus(&mut self) -> Option<Arc<[u8]>> {
        if self.pcm.len() < self.frame {
            return None;
        }
        // Drain one source-rate frame and linearly upsample to a 48 kHz frame
        // (integer factor), carrying `last` across frames for continuity.
        self.up_buf.clear();
        let source = self.pcm.drain(..self.frame);
        let (last, out) = (&mut self.last, &mut self.up_buf);
        match self.up {
            1 => upsample::<1>(source, last, out),
            2 => upsample::<2>(source, last, out),
            3 => upsample::<3>(source, last, out),
            4 => upsample::<4>(source, last, out),
            _ => upsample::<6>(source, last, out),
        }
        let n_in = self.out_frame;
        match self.enc.encode_i16(&self.up_buf, n_in, &mut self.scratch) {
            Ok(n) if n > 0 => Some(self.scratch[..n].into()),
            _ => None,
        }
    }
}

/// Append `source` upsampled `UP` times, interpolating on from `last`. `UP` is
/// a constant because the Cortex-A9 has no divide instruction.
fn upsample<const UP: i32>(source: impl Iterator<Item = i16>, last: &mut i16, out: &mut Vec<i16>) {
    for s in source {
        let (from, step) = (i32::from(*last), i32::from(s) - i32::from(*last));
        out.extend((0..UP).map(|k| (from + step * k / UP) as i16));
        *last = s;
    }
}

/// Opus encoder complexity (0-10), set once from `--opus-complexity`. Encode
/// cost is ~3x lower at 0 than at 9 (opus_rs default) for the same CELT-FB
/// packet mode; on a voice mic the difference is hard to hear.
static COMPLEXITY: AtomicI32 = AtomicI32::new(0);

pub fn set_complexity(c: i32) {
    COMPLEXITY.store(c.clamp(0, 10), Ordering::Relaxed);
}

/// A leader that hasn't pushed for this long is presumed gone; the next stream
/// to push takes over feeding the transcoder.
const LEADER_TIMEOUT: Duration = Duration::from_millis(300);
/// Encoded frames kept for readers (~1.3 s).
const RING: usize = 64;
/// A reader further behind the newest frame than this skips ahead, so a stalled
/// stream can't build up audio latency. Must absorb bursts: the source's AAC
/// arrives in clumps (5 frames dropped ~93% of the audio), so allow ~1 s, the
/// same bound the pre-hub PCM buffer had (clap test: in sync).
const MAX_LAG: u64 = 50;

#[derive(Default)]
struct Hub {
    cfg: Option<(Vec<u8>, u32, u8)>,
    tx: Option<AudioTranscoder>,
    /// `tx` is out with the leader, transcoding outside the lock.
    tx_busy: bool,
    frames: VecDeque<Arc<[u8]>>,
    head: u64, // sequence number of the next frame to be published
    leader: Option<(String, Instant)>,
}

impl Hub {
    /// May `key` feed audio at `now`? Claims leadership if it's free or stale.
    fn lead(&mut self, key: &str, now: Instant) -> bool {
        match &self.leader {
            Some((k, t)) if k != key && now.duration_since(*t) < LEADER_TIMEOUT => false,
            _ => {
                self.leader = Some((key.to_string(), now));
                true
            }
        }
    }

    fn publish(&mut self, pkt: Arc<[u8]>) {
        self.frames.push_back(pkt);
        if self.frames.len() > RING {
            self.frames.pop_front();
        }
        self.head += 1;
    }

    fn read(&self, cursor: &mut Option<u64>) -> Option<Arc<[u8]>> {
        if self.head == 0 {
            return None;
        }
        let oldest = self.head - self.frames.len() as u64;
        let c = match *cursor {
            Some(c) if c >= oldest && self.head - c <= MAX_LAG => c,
            _ => self.head - 1, // new, or too far behind: jump to the newest
        };
        if c >= self.head {
            return None; // caught up: wait for the next frame
        }
        *cursor = Some(c + 1);
        self.frames.get((c - oldest) as usize).cloned()
    }
}

fn hub() -> &'static Mutex<Hub> {
    static HUB: std::sync::OnceLock<Mutex<Hub>> = std::sync::OnceLock::new();
    HUB.get_or_init(Default::default)
}

/// Set up (or keep) the shared transcoder for this source. Each stream calls it
/// on connect; it only rebuilds if the AAC config changed.
pub fn configure(asc: &[u8], rate: u32, channels: u8) {
    let mut h = hub().lock().unwrap();
    let cfg = (asc.to_vec(), rate, channels);
    if h.cfg.as_ref() != Some(&cfg) || (h.tx.is_none() && !h.tx_busy) {
        h.tx = AudioTranscoder::new(asc, rate, channels);
        h.cfg = Some(cfg);
    }
}

/// Feed one AAC access unit from stream `key`. Only the leader's audio is
/// transcoded (the streams carry the same audio); the rest return at once.
pub fn push(key: &str, au: &[u8]) {
    let mut tx = {
        let mut h = hub().lock().unwrap();
        if !h.lead(key, Instant::now()) {
            return;
        }
        let Some(tx) = h.tx.take() else { return };
        h.tx_busy = true;
        tx
    };
    // Decode + encode without the lock, so readers aren't held up by it.
    tx.push_aac(au);
    let pkts: Vec<_> = std::iter::from_fn(|| tx.next_opus()).collect();
    let mut h = hub().lock().unwrap();
    h.tx_busy = false;
    for pkt in pkts {
        h.publish(pkt);
    }
    if h.tx.is_none() {
        h.tx = Some(tx); // else configure() replaced it for a new source config
    }
}

/// One stream's position in the shared Opus frames.
#[derive(Default)]
pub struct Reader {
    cursor: Option<u64>,
}

impl Reader {
    /// The next shared Opus frame for this stream, or None (send silence).
    pub fn frame(&mut self) -> Option<Arc<[u8]>> {
        hub().lock().unwrap().read(&mut self.cursor)
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn upsampling_interpolates_across_frames() {
        let (mut last, mut out) = (0, Vec::new());
        super::upsample::<3>([30, -31].into_iter(), &mut last, &mut out);
        super::upsample::<3>([0].into_iter(), &mut last, &mut out);
        assert_eq!(out, [0, 10, 20, 30, 10, -10, -31, -21, -11]);
    }

    #[test]
    fn hub_leader_and_takeover() {
        let mut h = super::Hub::default();
        let t0 = std::time::Instant::now();
        assert!(h.lead("video1", t0));
        assert!(!h.lead("video2", t0 + std::time::Duration::from_millis(100)));
        assert!(h.lead("video1", t0 + std::time::Duration::from_millis(200)));
        // leader silent past the timeout: another stream takes over
        assert!(h.lead("video2", t0 + std::time::Duration::from_millis(600)));
        assert!(!h.lead("video1", t0 + std::time::Duration::from_millis(700)));
    }

    #[test]
    fn hub_readers_share_frames_and_skip_ahead() {
        let mut h = super::Hub::default();
        let (mut a, mut b) = (None, None);
        assert!(h.read(&mut a).is_none()); // nothing yet
        for i in 0..3u8 {
            h.publish([i].into());
        }
        // a new reader starts at the newest frame, then waits
        assert_eq!(&*h.read(&mut a).unwrap(), &[2]);
        assert!(h.read(&mut a).is_none());
        // every reader gets every new frame, in order
        h.publish([3].into());
        h.publish([4].into());
        assert_eq!(&*h.read(&mut b).unwrap(), &[4]);
        assert_eq!(&*h.read(&mut a).unwrap(), &[3]);
        assert_eq!(&*h.read(&mut a).unwrap(), &[4]);
        // a reader that falls more than MAX_LAG behind jumps to the newest
        for i in 5..60u8 {
            h.publish([i].into());
        }
        assert_eq!(&*h.read(&mut a).unwrap(), &[59]);
        // the ring stays bounded
        for i in 0..200u8 {
            h.publish([i].into());
        }
        assert_eq!(h.frames.len(), super::RING);
    }

    use opus_rs::{Application, OpusDecoder, OpusEncoder};
    use std::f32::consts::PI;

    /// Dominant frequency (Hz) of a mono f32 signal, via a Goertzel scan.
    fn dominant_hz(x: &[f32], sr: u32) -> u32 {
        let power = |f: u32| -> f32 {
            let w = 2.0 * PI * f as f32 / sr as f32;
            let c = 2.0 * w.cos();
            let (mut s1, mut s2) = (0.0f32, 0.0f32);
            for &v in x {
                let s0 = v + c * s1 - s2;
                s2 = s1;
                s1 = s0;
            }
            s1 * s1 + s2 * s2 - c * s1 * s2
        };
        (100..2000)
            .step_by(5)
            .max_by(|&a, &b| power(a).total_cmp(&power(b)))
            .unwrap()
    }

    /// The opus_rs encoder must round-trip a 16 kHz tone: encode -> decode gives
    /// back the same frequency at a sane level. A subtly-broken encoder would
    /// produce garbage, so this gates building the live path on it.
    #[test]
    fn opus_roundtrip_preserves_tone() {
        let sr = 16_000u32;
        let hz = 440.0f32;
        let pcm: Vec<i16> = (0..sr)
            .map(|n| ((2.0 * PI * hz * n as f32 / sr as f32).sin() * 0.5 * 32767.0) as i16)
            .collect();

        let mut enc = OpusEncoder::new(sr as i32, 1, Application::Voip).unwrap();
        enc.bitrate_bps = 24_000;
        enc.use_cbr = true;
        let mut dec = OpusDecoder::new(sr as i32, 1).unwrap();

        let frame = 320usize; // 20 ms at 16 kHz
        let mut pkt = vec![0u8; 512];
        let mut decoded = Vec::new();
        let mut total_pkt = 0usize;
        for chunk in pcm.chunks(frame) {
            if chunk.len() < frame {
                break;
            }
            let n = enc.encode_i16(chunk, frame, &mut pkt).unwrap();
            assert!(n > 0, "encoder produced an empty packet");
            total_pkt += n;
            let mut out = vec![0f32; frame];
            let got = dec.decode(&pkt[..n], frame, &mut out).unwrap();
            decoded.extend_from_slice(&out[..got]);
        }

        let steady = &decoded[sr as usize / 4..];
        let f = dominant_hz(steady, sr);
        let rms = (steady.iter().map(|v| v * v).sum::<f32>() / steady.len() as f32).sqrt();
        assert!(
            (f as i32 - 440).abs() <= 20,
            "recovered {f} Hz, expected ~440"
        );
        assert!(rms > 0.1, "recovered level too low: rms {rms}");
        assert!(total_pkt < pcm.len(), "no compression happened");
    }
}
