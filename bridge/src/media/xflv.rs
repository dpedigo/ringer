//! UniFi Protect 7.x "extended liveFLV" muxer for the camera -> NVR push on :7550.
//!
//! In: FLV tags (H.264/H.265 and AAC). Out: the layout Protect's media server
//! expects from a real camera. The extensions (onMpma, onClockSync and the
//! clock block after each tag) are the ones keshavdv/unifi-cam-proxy's
//! `clock_sync.py` writes; Protect 7.4.114 on the bench takes the stream as
//! described below. This is our own implementation of that format.
//!
//!   * The stream starts with a plain FLV header (`FLV 01 07`, no prefix), then a
//!     bootstrap of three script tags: onMetaData, onMpma, onClockSync.
//!   * EVERY tag is followed (after its PreviousTagSize) by a 16-byte block:
//!     u32 clock rate (90000 video/script, 48000 audio), zeros to offset 12,
//!     then a u32 time on that clock = base_ticks*rate/90000 + ms*rate/1000.
//!   * Tag timestamps are relative to the first audio/video frame.
//!   * onMpma + onClockSync go right before every keyframe, so new viewers can join.
//!   * Opus is REQUIRED: the live-view relay asks for `audiocodec: opus` and drops
//!     the stream after ~2 s without it. Opus goes in FLV tag type 0x0A on the
//!     48 kHz clock: one header tag (cf 00 + OpusHead) then one packet per 20 ms.
//!     Each slot carries a transcoded frame (access-unit path) or a silent packet.
//!   * SPS/PPS/AUD NAL units are removed from frames (a real camera sends them only
//!     in the AVC sequence header).

use super::hevc;
use crate::camera::VideoCodec;
use crate::clock::now_ms;
use std::sync::{Mutex, OnceLock};

/// Last (stream ms, wall ms) pair sent in onClockSync. Camera events are stamped
/// on this stream clock (clockStream) so Protect can line them up with the video.
static LAST_SYNC: Mutex<Option<(u64, u64)>> = Mutex::new(None);

/// The camera's stream clock now (ms), once a stream has sent a clock sync.
pub fn stream_clock_ms() -> Option<u64> {
    let (stream, wall) = (*LAST_SYNC.lock().ok()?)?;
    Some(stream + now_ms().saturating_sub(wall))
}

const TAG_AUDIO: u8 = 0x08;
const TAG_VIDEO: u8 = 0x09;
const TAG_OPUS: u8 = 0x0A;
const TAG_SCRIPT: u8 = 0x12;
const VIDEO_CLOCK: u64 = 90_000;
const AUDIO_CLOCK: u64 = 48_000;
/// Opus sequence header: `cf 00` then the codec setup bytes. Protect's media
/// server (`ms`, AudioCodecInfoOpus) takes either a full RFC 7845 OpusHead
/// (>18 bytes, magic "OpusHead\x01": channels at [9], rate LE at [12..16]) or a
/// 2-byte bit-packed form that sets only rate/frame-duration indices and leaves
/// channels at 0. A 0-channel track is fine for silence but live view plays
/// nothing from it, so send the full OpusHead: v1, mono, pre-skip 120 (CELT
/// low-delay lookahead), 48 kHz, gain 0, mapping family 0.
const OPUS_HEADER: [u8; 21] = [
    0xcf, 0x00, // prefix (as before), then setup bytes:
    b'O', b'p', b'u', b's', b'H', b'e', b'a', b'd', 0x01, // version
    0x01, // channels: mono
    0x78, 0x00, // pre-skip 120, LE
    0x80, 0xbb, 0x00, 0x00, // input rate 48000, LE
    0x00, 0x00, // output gain
    0x00, // channel mapping family
];
/// TOC byte: CELT fullband, 20 ms, mono, one frame, then a silent frame.
const OPUS_SILENCE: [u8; 3] = [0xf8, 0xff, 0xfe];
const OPUS_FRAME_MS: u64 = 20;

pub enum Amf<'a> {
    Num(f64),
    Bool(bool),
    Str(&'a str),
    Obj(Vec<(&'a str, Amf<'a>)>),
}

fn amf_str_raw(out: &mut Vec<u8>, s: &str) {
    out.extend_from_slice(&(s.len() as u16).to_be_bytes());
    out.extend_from_slice(s.as_bytes());
}

fn amf_value(out: &mut Vec<u8>, v: &Amf) {
    match v {
        Amf::Num(n) => {
            out.push(0x00);
            out.extend_from_slice(&n.to_be_bytes());
        }
        Amf::Bool(b) => {
            out.push(0x01);
            out.push(*b as u8);
        }
        Amf::Str(s) => {
            out.push(0x02);
            amf_str_raw(out, s);
        }
        Amf::Obj(fields) => {
            out.push(0x03);
            for (k, v) in fields {
                amf_str_raw(out, k);
                amf_value(out, v);
            }
            out.extend_from_slice(&[0, 0, 9]);
        }
    }
}

fn script_body(name: &str, obj: Amf) -> Vec<u8> {
    let mut b = Vec::new();
    amf_value(&mut b, &Amf::Str(name));
    amf_value(&mut b, &obj);
    b
}

/// Append one FLV tag (header, body, PreviousTagSize) followed by its
/// extended-FLV 16-byte block (clock rate, ticks). `body` appends the body.
fn write_tag_with(
    out: &mut Vec<u8>,
    kind: u8,
    ts_ms: u32,
    clock: u64,
    ticks: u64,
    body: impl FnOnce(&mut Vec<u8>),
) {
    let start = out.len();
    let [ts_high, ts @ ..] = ts_ms.to_be_bytes();
    out.extend_from_slice(&[kind, 0, 0, 0]); // the size, set below
    out.extend_from_slice(&ts);
    out.extend_from_slice(&[ts_high, 0, 0, 0]);
    body(out);
    let size = (out.len() - start - 11) as u32;
    out[start + 1..start + 4].copy_from_slice(&size.to_be_bytes()[1..]);
    out.extend_from_slice(&(11 + size).to_be_bytes());
    out.extend_from_slice(&(clock as u32).to_be_bytes());
    out.extend_from_slice(&[0; 8]);
    out.extend_from_slice(&(ticks as u32).to_be_bytes());
}

fn write_tag(out: &mut Vec<u8>, kind: u8, ts_ms: u32, body: &[u8], clock: u64, ticks: u64) {
    out.reserve(31 + body.len());
    write_tag_with(out, kind, ts_ms, clock, ticks, |out| {
        out.extend_from_slice(body)
    });
}

/// SPS, PPS and AUD travel in the sequence header, not frames.
pub fn is_avc_param(nal: &[u8]) -> bool {
    nal.first().is_some_and(|b| matches!(b & 0x1f, 7..=9))
}

/// The NAL units of an AVC video tag body with `n`-byte length prefixes, each
/// with its prefix, and whether it is a parameter set or AUD.
fn nal_units(body: &[u8], n: usize) -> impl Iterator<Item = (&[u8], bool)> {
    let mut pos = 5;
    std::iter::from_fn(move || {
        if pos + n > body.len() {
            return None;
        }
        let len = body[pos..pos + n]
            .iter()
            .fold(0usize, |a, b| (a << 8) | *b as usize);
        let end = (pos + n + len).min(body.len());
        let unit = (&body[pos..end], is_avc_param(&body[pos + n..end]));
        pos = end;
        Some(unit)
    })
}

/// The body without its parameter sets and AUD; None when there are none to
/// drop (most frames), so those go out without a copy or allocation.
fn strip_params(body: &[u8], n: usize) -> Option<Vec<u8>> {
    if !nal_units(body, n).any(|(_, p)| p) {
        return None;
    }
    let mut kept = body[..5].to_vec();
    for (unit, _) in nal_units(body, n).filter(|(_, p)| !p) {
        kept.extend_from_slice(unit);
    }
    (kept.len() > 5).then_some(kept)
}

/// onMpma never changes; build it once.
fn onmpma_body() -> &'static [u8] {
    static BODY: OnceLock<Vec<u8>> = OnceLock::new();
    BODY.get_or_init(build_onmpma)
}

fn build_onmpma() -> Vec<u8> {
    let range = |cur, max, min| {
        Amf::Obj(vec![
            ("cur", Amf::Num(cur)),
            ("max", Amf::Num(max)),
            ("min", Amf::Num(min)),
        ])
    };
    script_body(
        "onMpma",
        Amf::Obj(vec![
            ("cs", range(10_000_000.0, 10_000_000.0, 32_000.0)),
            ("m", range(3_062_500.0, 10_000_000.0, 2_000_000.0)),
            ("r", Amf::Num(0.0)),
            ("sp", range(10_000_000.0, 10_000_000.0, 0.0)),
            ("t", Amf::Num(3_062_500.0)),
        ]),
    )
}

fn onclocksync_body(stream_ms: u64, base_ms: u64) -> Vec<u8> {
    script_body(
        "onClockSync",
        Amf::Obj(vec![
            ("streamClock", Amf::Num(stream_ms as f64)),
            ("streamClockBase", Amf::Num(base_ms as f64)),
            ("wallClock", Amf::Num(now_ms() as f64)),
        ]),
    )
}

/// What Protect is told about the stream in onMetaData. Protect takes the
/// real video size from the SPS; these fixed profile sizes are metadata only.
pub struct StreamInfo {
    pub name: String,
    pub stream_id: u32,
    pub width: u32,
    pub height: u32,
    pub fps: u32,
    pub video_bps: u32,
    pub audio_bps: u32,
}

#[derive(Default)]
pub struct Stats {
    pub tags: u64,
    pub keyframes: u64,
    pub opus: u64,
    pub opus_real: u64, // of `opus`, how many were transcoded audio (not silence)
}

pub struct Muxer {
    buf: Vec<u8>,
    header_done: bool,
    base_ticks: u64,
    first_ts: Option<u32>,
    nalu_len: usize,
    opus_header_sent: bool,
    opus_next_ms: Option<u64>,
    // Access-unit path only: real source audio (AAC) forwarded for recordings, as its
    // own FLV audio stream alongside the live-view Opus.
    aac_header_sent: bool,
    audio_base_ts: Option<u32>,
    // Access-unit path only: this stream's cursor into the shared live-view Opus
    // frames (see audio.rs); the slots carry one when it's ready, else silence.
    audio: Option<super::audio::Reader>,
    // Access-unit path only: slews the camera's clock toward wall (unused by
    // `feed`, the host-paced ffmpeg path). `au_start` fixes wall-time zero.
    clock: MediaClock,
    au_start: Option<std::time::Instant>,
    // Access-unit path only: warned that the source is multi-slice (once).
    multi_slice_warned: bool,
    pub stats: Stats,
}

/// Slews a source media clock toward wall time so a drifting source crystal
/// can't push the trailer past Protect's ~1 s drop threshold
/// (InNetLiveFLVStream::FeedData FAILED). Ported (video only: the one caller
/// stamps video frames) from `MediaClock` in andy83-projects/reolink-unifi-protect's
/// clock_sync.py, Copyright (c) 2023 Keshav Varma, MIT (THIRD_PARTY_NOTICES.md).
/// All times in seconds. Used on the access-unit path (feed_access_unit), where the source clock is
/// the camera's, not the host's. The drift tests exercise it directly.
#[derive(Default)]
struct MediaClock {
    prev_ts_ms: Option<i64>,
    m: f64,   // unwrapped source media time
    off: f64, // m + off = emitted trailer time
    prev_video_m: Option<f64>,
    last_out: Option<f64>,
}

impl MediaClock {
    const RESYNC_S: f64 = 0.6;
    /// Behind wall by more than this: correct at DRAIN_RATE, not SLEW_RATE.
    const DRAIN_THRESHOLD_S: f64 = 0.25;
    const SLEW_RATE: f64 = 0.02;
    const DRAIN_RATE: f64 = 0.25;
    const MAX_STEP_MS: f64 = 5000.0;

    /// Trailer time (s) for a video frame with source timestamp `ts_ms`, read
    /// at `wall` s since start. Never goes backwards.
    fn stamp(&mut self, ts_ms: u32, wall: f64) -> f64 {
        match self.prev_ts_ms {
            None => {
                self.m = 0.0;
                self.off = wall;
            }
            Some(prev) => {
                let d = (ts_ms as i64).wrapping_sub(prev) as i32 as f64;
                self.m += d / 1000.0;
                if d.abs() > Self::MAX_STEP_MS {
                    self.off = wall - self.m; // source discontinuity: re-anchor
                    self.prev_video_m = None;
                }
            }
        }
        self.prev_ts_ms = Some(ts_ms as i64);
        let mut out = self.m + self.off;
        let err = wall - out;
        if err > Self::RESYNC_S {
            self.off += err; // a real stall: jump forward once
            out = wall;
        } else if let Some(pv) = self.prev_video_m {
            let dt = (self.m - pv).clamp(0.001, 1.0);
            let cap = if err < -Self::DRAIN_THRESHOLD_S {
                Self::DRAIN_RATE
            } else {
                Self::SLEW_RATE
            } * dt;
            let adj = err.clamp(-cap, cap);
            self.off += adj;
            out += adj;
        }
        self.prev_video_m = Some(self.m);
        let out = self.last_out.map_or(out, |l| out.max(l));
        self.last_out = Some(out);
        out
    }
}

impl Default for Muxer {
    fn default() -> Self {
        Self::new()
    }
}

impl Muxer {
    pub fn new() -> Self {
        Muxer {
            buf: Vec::new(),
            header_done: false,
            // 90 kHz time of stream time 0. A real camera starts its base at an
            // arbitrary uptime-ish value; any constant works.
            base_ticks: 90 * 30_000,
            first_ts: None,
            nalu_len: 4,
            opus_header_sent: false,
            opus_next_ms: None,
            aac_header_sent: false,
            audio_base_ts: None,
            audio: None,
            clock: MediaClock::default(),
            au_start: None,
            multi_slice_warned: false,
            stats: Stats::default(),
        }
    }

    fn ticks(&self, rel_ms: u64, clock: u64) -> u64 {
        self.base_ticks * clock / VIDEO_CLOCK + rel_ms * clock / 1000
    }

    /// FLV header + onMetaData + onMpma + onClockSync, each followed by its block.
    pub fn bootstrap(&self, s: &StreamInfo) -> Vec<u8> {
        let mut out = b"FLV\x01\x07\x00\x00\x00\x09\x00\x00\x00\x00".to_vec();
        let meta = script_body(
            "onMetaData",
            Amf::Obj(vec![
                ("audioBandwidth", Amf::Num(s.audio_bps as f64)),
                ("audioChannels", Amf::Num(1.0)),
                ("audioFrequency", Amf::Num(AUDIO_CLOCK as f64)),
                ("channelId", Amf::Num(s.stream_id as f64)),
                ("extendedFormat", Amf::Bool(true)),
                ("hasAudio", Amf::Bool(true)),
                ("hasVideo", Amf::Bool(true)),
                ("streamId", Amf::Num(s.stream_id as f64)),
                ("streamName", Amf::Str(&s.name)),
                ("videoBandwidth", Amf::Num(s.video_bps as f64)),
                ("videoFps", Amf::Num(s.fps as f64)),
                ("videoHeight", Amf::Num(s.height as f64)),
                ("videoWidth", Amf::Num(s.width as f64)),
            ]),
        );
        let sync = onclocksync_body(0, self.base_ticks / 90);
        for body in [&meta[..], onmpma_body(), &sync] {
            write_tag(&mut out, TAG_SCRIPT, 0, body, VIDEO_CLOCK, self.base_ticks);
        }
        out
    }

    fn opus_header(&mut self, out: &mut Vec<u8>) {
        if !self.opus_header_sent {
            self.opus_header_sent = true;
            let ticks = self.ticks(0, AUDIO_CLOCK);
            write_tag(out, TAG_OPUS, 0, &OPUS_HEADER, AUDIO_CLOCK, ticks);
        }
    }

    /// An Opus packet for every 20 ms slot up to `rel` ms: a real transcoded
    /// frame from the source audio when one is buffered, else silence (which
    /// keeps Protect's live relay happy before/through audio gaps).
    fn opus_fill(&mut self, rel: u64, out: &mut Vec<u8>) {
        self.opus_header(out);
        let mut slot = *self.opus_next_ms.get_or_insert(rel);
        while slot <= rel {
            let frame = self.audio.as_mut().and_then(|r| r.frame());
            let ticks = self.ticks(slot, AUDIO_CLOCK);
            let body: &[u8] = frame.as_deref().unwrap_or(&OPUS_SILENCE);
            write_tag(out, TAG_OPUS, slot as u32, body, AUDIO_CLOCK, ticks);
            slot += OPUS_FRAME_MS;
            self.stats.opus += 1;
            self.stats.opus_real += frame.is_some() as u64;
        }
        self.opus_next_ms = Some(slot);
    }

    /// Enable live-view audio: join the shared AAC -> Opus transcode, whose
    /// frames fill the slots above instead of silence (silence if setup fails).
    pub fn enable_transcoder(&mut self, asc: &[u8], rate: u32, channels: u8) {
        super::audio::configure(asc, rate, channels);
        self.audio = Some(super::audio::Reader::default());
    }

    /// Feed a raw AAC access unit from stream `key` to the shared live-audio
    /// transcoder (only the leading stream's audio is used; see audio.rs). The
    /// Opus frames surface through `opus_fill`. Separate from
    /// `feed_audio_frame`, which forwards the same AAC for recordings.
    pub fn push_aac(&mut self, key: &str, au: &[u8]) {
        if self.audio.is_some() {
            super::audio::push(key, au);
        }
    }

    fn sync_tags(&self, rel: u64, out: &mut Vec<u8>) {
        if let Ok(mut g) = LAST_SYNC.lock() {
            *g = Some((self.base_ticks / 90 + rel, now_ms()));
        }
        let ticks = self.ticks(rel, VIDEO_CLOCK);
        write_tag(out, TAG_SCRIPT, 0, onmpma_body(), VIDEO_CLOCK, ticks);
        let sync = onclocksync_body(rel, self.base_ticks / 90);
        write_tag(out, TAG_SCRIPT, rel as u32, &sync, VIDEO_CLOCK, ticks);
    }

    /// Feed plain FLV bytes; returns extended-layout bytes to send.
    pub fn feed(&mut self, data: &[u8]) -> Vec<u8> {
        self.buf.extend_from_slice(data);
        let mut out = Vec::new();
        if !self.header_done {
            if self.buf.len() < 13 {
                return out;
            }
            self.buf.drain(..13); // FLV header + PreviousTagSize0 (we send our own)
            self.header_done = true;
        }
        // Parse tags in place; drop the consumed bytes once at the end.
        let buf = std::mem::take(&mut self.buf);
        let mut off = 0;
        while buf.len() - off >= 11 {
            let tag = &buf[off..];
            let size = u32::from_be_bytes([0, tag[1], tag[2], tag[3]]) as usize;
            let end = 11 + size + 4;
            if tag.len() < end {
                break;
            }
            off += end;
            let kind = tag[0];
            if kind != TAG_AUDIO && kind != TAG_VIDEO {
                continue; // ffmpeg's own onMetaData: we sent ours
            }
            let ts = u32::from_be_bytes([tag[7], tag[4], tag[5], tag[6]]);
            let body = &tag[11..11 + size];
            self.process_media_tag(kind, ts, body, &mut out);
        }
        self.buf = buf;
        self.buf.drain(..off);
        out
    }

    /// Emit one FLV media tag (audio/video body, with its codec header byte(s))
    /// as extended-FLV bytes: silent-Opus fill, keyframe sync, SPS/PPS strip,
    /// the tag + block. For the ffmpeg FLV path (`feed`) and sequence headers.
    fn process_media_tag(&mut self, kind: u8, ts: u32, body: &[u8], out: &mut Vec<u8>) {
        let is_avc = kind == TAG_VIDEO && body.len() >= 5 && body[0] & 0x0f == 7;
        // UniFi's HEVC-in-FLV config tag: frame type 6, codec id 8.
        let hevc_config = kind == TAG_VIDEO && body.first() == Some(&0x68);
        let codec_hdr = (is_avc && body[1] == 0)
            || hevc_config
            || (kind == TAG_AUDIO && body.len() >= 2 && body[0] >> 4 == 10 && body[1] == 0);
        if is_avc && body[1] == 0 && body.len() > 9 {
            self.nalu_len = (body[9] & 0x03) as usize + 1; // from avcC
        }
        let stripped = if is_avc && body[1] == 1 {
            strip_params(body, self.nalu_len)
        } else {
            None
        };
        let body = stripped.as_deref().unwrap_or(body);
        let rel = if codec_hdr && self.first_ts.is_none() {
            self.opus_header(out);
            0
        } else {
            let keyframe = is_avc && body[0] >> 4 == 1 && body[1] == 1;
            self.begin_frame(ts, keyframe, out)
        };
        let clock = if kind == TAG_VIDEO {
            VIDEO_CLOCK
        } else {
            AUDIO_CLOCK
        };
        write_tag(out, kind, rel as u32, body, clock, self.ticks(rel, clock));
        self.stats.tags += 1;
    }

    /// What goes ahead of a frame at `ts`: the Opus slots up to it, and before
    /// a keyframe the sync tags. Returns its time since the first frame.
    fn begin_frame(&mut self, ts: u32, keyframe: bool, out: &mut Vec<u8>) -> u64 {
        let first = *self.first_ts.get_or_insert(ts);
        let rel = u64::from(ts.saturating_sub(first));
        self.opus_fill(rel, out);
        if keyframe {
            self.sync_tags(rel, out);
            self.stats.keyframes += 1;
        }
        rel
    }

    /// Append the AVC sequence header (avcC: SPS/PPS), sent once before any
    /// frame. From the stream buffer we synthesize it instead of getting it
    /// from ffmpeg.
    pub fn avc_sequence_header(&mut self, avcc: &[u8], out: &mut Vec<u8>) {
        // keyframe << 4 | h264(7), AVC seq header, composition time 0
        let body = [&[0x17, 0, 0, 0, 0], avcc].concat();
        self.process_media_tag(TAG_VIDEO, 0, &body, out);
    }

    /// Append the H.265 sequence header (UniFi's codec-id-8 config tag, from
    /// [`hevc::ParameterSets::unifi_config`]).
    pub fn hevc_sequence_header(&mut self, config: &[u8], out: &mut Vec<u8>) {
        self.process_media_tag(TAG_VIDEO, 0, config, out);
    }

    /// Append one access unit at `ts_ms` on the source clock: the Opus slots
    /// and sync tags due before it, and an FLV video tag with `nals`, which are
    /// without start codes, parameter sets and AUD. H.265 goes as UniFi
    /// Protect's HEVC-in-FLV (codec id 8).
    pub fn feed_access_unit(
        &mut self,
        codec: VideoCodec,
        nals: &[&[u8]],
        ts_ms: u32,
        keyframe: bool,
        out: &mut Vec<u8>,
    ) {
        // Slew the camera's source timestamp toward wall time, so its crystal's
        // offset can't drift the trailer past Protect's drop threshold over a
        // long session. The whole tag (video + the Opus/sync derived from its
        // `rel`) rides this one corrected timeline, so they can't desync.
        let wall = self
            .au_start
            .get_or_insert_with(std::time::Instant::now)
            .elapsed()
            .as_secs_f64();
        let corrected = (self.clock.stamp(ts_ms, wall) * 1000.0).max(0.0) as u32;
        if codec == VideoCodec::H264 && !self.multi_slice_warned && slice_count(nals) > 1 {
            self.multi_slice_warned = true;
            tracing::warn!(
                slices = slice_count(nals),
                "multi-slice H.264 source: Protect live view only decodes the first \
                 slice (rest smears); recordings are fine. Set the encoder to one slice per frame"
            );
        }
        let rel = self.begin_frame(corrected, keyframe, out);
        let codec_id = match codec {
            VideoCodec::H264 => 7,
            VideoCodec::H265 => hevc::CODEC_ID_HEVC,
        };
        let frame_type = if keyframe { 1 } else { 2 };
        // The tag's 31 bytes, the body's 5, and a length before each NAL unit.
        out.reserve(36 + nals.iter().map(|n| 4 + n.len()).sum::<usize>());
        let ticks = self.ticks(rel, VIDEO_CLOCK);
        write_tag_with(out, TAG_VIDEO, rel as u32, VIDEO_CLOCK, ticks, |out| {
            // NALU, composition time 0
            out.extend_from_slice(&[frame_type << 4 | codec_id, 1, 0, 0, 0]);
            for nal in nals {
                out.extend_from_slice(&(nal.len() as u32).to_be_bytes());
                out.extend_from_slice(nal);
            }
        });
        self.stats.tags += 1;
    }

    /// The AAC sequence header (AudioSpecificConfig), sent once before any audio
    /// frame. Carries the source's real sample rate / channels — Protect reads
    /// decode parameters from here, not from onMetaData.
    pub fn aac_sequence_header(&mut self, asc: &[u8], out: &mut Vec<u8>) {
        self.aac_header_sent = true;
        self.aac_tag(0, 0, asc, out);
    }

    /// `kind`: 0 = sequence header, 1 = raw frame.
    fn aac_tag(&self, kind: u8, rel: u32, data: &[u8], out: &mut Vec<u8>) {
        let ticks = self.ticks(u64::from(rel), AUDIO_CLOCK);
        write_tag_with(out, TAG_AUDIO, rel, AUDIO_CLOCK, ticks, |out| {
            out.extend_from_slice(&[0xAF, kind]);
            out.extend_from_slice(data);
        });
    }

    /// Append one raw AAC access unit at `ts_ms` on the source audio clock. This
    /// is the recorded-audio stream; live view gets the transcoded Opus instead.
    /// Timed naively (source media time), like the ffmpeg path's audio: the
    /// MediaClock slew guards the live video path, and recordings tolerate the
    /// small residual A/V skew.
    pub fn feed_audio_frame(&mut self, au: &[u8], ts_ms: u32, out: &mut Vec<u8>) {
        if !self.aac_header_sent {
            return; // no sequence header yet: Protect can't decode
        }
        let base = *self.audio_base_ts.get_or_insert(ts_ms);
        self.aac_tag(1, ts_ms.saturating_sub(base), au, out);
        self.stats.tags += 1;
    }
}

/// The H.264 picture slices among `nals`.
fn slice_count(nals: &[&[u8]]) -> usize {
    nals.iter().filter(|n| matches!(n[0] & 0x1f, 1 | 5)).count()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bootstrap_tag_sizes_match_real_camera() {
        // Real G4 capture: onMetaData 290 B (16-char streamName), onMpma 186, onClockSync 86.
        let m = Muxer::new();
        let s = StreamInfo {
            name: "ExampleStream004".into(),
            stream_id: 0,
            width: 2688,
            height: 1512,
            fps: 24,
            video_bps: 10_000_000,
            audio_bps: 64_000,
        };
        let b = m.bootstrap(&s);
        let size = |off: usize| u32::from_be_bytes([0, b[off + 1], b[off + 2], b[off + 3]]);
        let t1 = 13;
        assert_eq!(size(t1), 290);
        let t2 = t1 + 11 + 290 + 4 + 16;
        assert_eq!(size(t2), 186);
        let t3 = t2 + 11 + 186 + 4 + 16;
        assert_eq!(size(t3), 86);
        assert_eq!(b.len(), 668); // the whole bootstrap segment in the capture
        assert_eq!(&b[t1 + 11 + 290 + 4..][..4], &[0x00, 0x01, 0x5f, 0x90]);
    }

    /// Tag types in an extended-FLV byte stream (each tag: type, 3-byte size,
    /// 7 more header bytes, body, 4-byte prev-size, 16-byte block).
    fn tag_types(mut b: &[u8]) -> Vec<u8> {
        let mut types = Vec::new();
        while b.len() >= 11 {
            let size = u32::from_be_bytes([0, b[1], b[2], b[3]]) as usize;
            let end = 11 + size + 4 + 16;
            if b.len() < end {
                break;
            }
            types.push(b[0]);
            b = &b[end..];
        }
        types
    }

    #[test]
    fn counts_slices_per_access_unit() {
        // SEI, then two IDR slices.
        let nals: [&[u8]; 3] = [&[0x06, 0xaa], &[0x65, 0x88], &[0x65, 0x11]];
        assert_eq!(slice_count(&nals), 2);
        assert_eq!(slice_count(&nals[1..2]), 1);
        assert_eq!(slice_count(&nals[..1]), 0);
    }

    fn feed(m: &mut Muxer, nal: &[u8], ts_ms: u32, keyframe: bool) -> Vec<u8> {
        let mut out = Vec::new();
        m.feed_access_unit(VideoCodec::H264, &[nal], ts_ms, keyframe, &mut out);
        out
    }

    #[test]
    fn access_unit_path() {
        let mut m = Muxer::new();
        let _ = m.bootstrap(&StreamInfo {
            name: "cam".into(),
            stream_id: 0,
            width: 1280,
            height: 720,
            fps: 15,
            video_bps: 2_000_000,
            audio_bps: 64_000,
        });
        // avcC: version, 3 profile bytes, lengthSizeMinusOne=3 (nalu_len 4), then
        // a minimal SPS set (count byte, len, a type-7 NAL). Enough to parse.
        let avcc = [
            0x01, 0x64, 0x00, 0x1f, 0xff, 0xe1, 0x00, 0x03, 0x67, 0x64, 0x00, 0x01, 0xff,
        ];
        let mut hdr = Vec::new();
        m.avc_sequence_header(&avcc, &mut hdr);
        // First tag out also carries the silent-Opus header (as the ffmpeg path
        // does), then the AVC sequence header video tag.
        assert_eq!(tag_types(&hdr), vec![TAG_OPUS, TAG_VIDEO]);

        // Keyframe access unit: an IDR NAL (type 5), which gets a 4-byte length
        // prefix.
        let out = feed(&mut m, &[0x65, 0x88, 0x84], 0, true);
        let body = [0x17, 1, 0, 0, 0, 0, 0, 0, 3, 0x65, 0x88, 0x84];
        assert_eq!(&out[out.len() - 20 - body.len()..][..body.len()], &body);
        let types = tag_types(&out);
        // A keyframe triggers: silent-Opus header, the onMpma + onClockSync sync
        // scripts, then the video tag.
        assert!(types.contains(&TAG_OPUS), "opus injected: {types:02x?}");
        assert_eq!(
            types.iter().filter(|&&t| t == TAG_SCRIPT).count(),
            2,
            "onMpma + onClockSync: {types:02x?}"
        );
        assert_eq!(*types.last().unwrap(), TAG_VIDEO, "video tag last");
        assert_eq!(m.stats.keyframes, 1);

        // A following inter frame: a video tag, no new keyframe/sync.
        let out2 = feed(&mut m, &[0x41, 0x9a], 66, false);
        let t2 = tag_types(&out2);
        assert!(
            t2.contains(&TAG_VIDEO) && !t2.contains(&TAG_SCRIPT),
            "{t2:02x?}"
        );
        assert_eq!(m.stats.keyframes, 1, "no extra keyframe");
    }

    /// The last video tag's trailer time in seconds (block = clock, 8 zero,
    /// ticks; trailer_s = ticks / clock).
    fn last_video_trailer_s(b: &[u8]) -> Option<f64> {
        let (mut off, mut found) = (0usize, None);
        while off + 11 <= b.len() {
            let size = u32::from_be_bytes([0, b[off + 1], b[off + 2], b[off + 3]]) as usize;
            let end = off + 11 + size + 4 + 16;
            if end > b.len() {
                break;
            }
            if b[off] == TAG_VIDEO {
                let blk = &b[end - 16..end];
                let clock = u32::from_be_bytes([blk[0], blk[1], blk[2], blk[3]]) as f64;
                let ticks = u32::from_be_bytes([blk[12], blk[13], blk[14], blk[15]]) as f64;
                found = Some(ticks / clock);
            }
            off = end;
        }
        found
    }

    #[test]
    fn feed_access_unit_reanchors_source_jump_via_media_clock() {
        let mut m = Muxer::new();
        let _ = m.bootstrap(&StreamInfo {
            name: "c".into(),
            stream_id: 0,
            width: 1280,
            height: 720,
            fps: 15,
            video_bps: 2_000_000,
            audio_bps: 64_000,
        });
        let t0 = last_video_trailer_s(&feed(&mut m, &[0x65, 0x88, 0x84], 0, true)).unwrap();
        // A 10 s source-timestamp jump (> MediaClock::MAX_STEP_MS): the clock
        // re-anchors, so the emitted trailer barely moves. Were the raw source
        // ts used, the trailer would leap ~10 s — proving feed_access_unit
        // routes through MediaClock, not the naive media time.
        let t1 = last_video_trailer_s(&feed(&mut m, &[0x41, 0x9a], 10_000, false)).unwrap();
        assert!((t1 - t0).abs() < 1.0, "re-anchored: t0={t0} t1={t1}");
    }

    #[test]
    fn aac_audio_passthrough() {
        let mut m = Muxer::new();
        // AAC frame before the sequence header: dropped (Protect can't decode).
        let mut out = Vec::new();
        m.feed_audio_frame(&[0xde, 0xad], 0, &mut out);
        assert!(out.is_empty());
        // AudioSpecificConfig for 16 kHz mono AAC-LC (object 2, freq idx 8, 1 ch).
        let asc = [0x14, 0x08];
        let mut hdr = Vec::new();
        m.aac_sequence_header(&asc, &mut hdr);
        assert_eq!(tag_types(&hdr), vec![TAG_AUDIO]);
        // body = AF 00 <asc>; it sits right after the 11-byte tag header.
        assert_eq!(&hdr[11..11 + 2 + asc.len()], &[0xAF, 0x00, 0x14, 0x08]);
        // A raw frame now emits one audio tag (AF 01 <au>).
        let au = [0x21, 0x10, 0x05];
        let mut f = Vec::new();
        m.feed_audio_frame(&au, 20, &mut f);
        assert_eq!(tag_types(&f), vec![TAG_AUDIO]);
        assert_eq!(&f[11..11 + 2 + au.len()], &[0xAF, 0x01, 0x21, 0x10, 0x05]);
    }

    // Naive stamping (the ffmpeg `feed` path) sets each trailer from the SOURCE
    // media timestamp alone (`ticks(rel, clock)`, no wall component). Protect
    // compares that against its own wall clock and drops frames once the gap
    // passes ~1000 ms (InNetLiveFLVStream::FeedData FAILED). With the test
    // pattern there's no drift: `ffmpeg -re` advances media time at the host's
    // real rate. The access-unit path copies the camera's stream, whose encoder
    // crystal runs at some offset from Protect's clock, so media and wall time
    // diverge at that offset's rate — which is why `feed_access_unit` routes
    // its timestamps through the production `MediaClock` (above).
    //
    // These tests exercise that `MediaClock`: they confirm naive stamping does
    // fail over a long session, and that the slew bounds it.

    /// A drifting 15 fps source: video frames whose media timestamps advance
    /// at `skew_ppm` off real time, delivered at `wall` with up to `jitter_ms`
    /// of bursty lateness. Yields (ts_ms, wall_s) per frame.
    fn drifting_stream(secs: u64, skew_ppm: f64, jitter_ms: f64) -> Vec<(u32, f64)> {
        let fps = 15u64;
        let scale = 1.0 + skew_ppm / 1e6;
        let mut seq = Vec::new();
        let mut rng = 0x2545_f491_4f6c_dd1du64; // cheap deterministic xorshift
        let mut next = || {
            rng ^= rng << 13;
            rng ^= rng >> 7;
            rng ^= rng << 17;
            (rng >> 40) as f64 / (1u64 << 24) as f64 // 0..1
        };
        for i in 0..secs * fps {
            let real = i as f64 / fps as f64; // true elapsed
            let ts_ms = (real * scale * 1000.0) as u32; // source clock, skewed
            let wall = real + next() * jitter_ms / 1000.0; // bursty delivery
            seq.push((ts_ms, wall));
        }
        seq
    }

    /// The worst trailer-vs-wall gap (s) a mapping reaches over the stream.
    fn max_gap(seq: &[(u32, f64)], mut trailer: impl FnMut(u32, f64) -> f64) -> f64 {
        seq.iter()
            .map(|&(ts, wall)| (trailer(ts, wall) - wall).abs())
            .fold(0.0, f64::max)
    }

    const DROP_THRESHOLD_S: f64 = 1.0; // Protect drops past ~1000 ms

    // Crossover: a source clock off by `ppm` reaches the 1 s threshold after
    // 1e6/ppm seconds, independent of frame rate. So a 300 ppm crystal lasts
    // ~55 min, a typical 100 ppm one ~2.8 h — fine for a short clip, not for
    // the always-on sessions Protect keeps. We simulate 2 h at 300 ppm.
    const LONG_SESSION_S: u64 = 7200;

    #[test]
    fn naive_media_stamping_drifts_past_threshold() {
        let seq = drifting_stream(LONG_SESSION_S, 300.0, 0.0);
        let first = seq[0].0 as f64 / 1000.0;
        // What we ship: trailer = source media seconds (no wall correction).
        let gap = max_gap(&seq, |ts, _| ts as f64 / 1000.0 - first);
        assert!(
            gap > DROP_THRESHOLD_S,
            "expected naive stamping to exceed the drop threshold, gap={gap:.3}s"
        );
    }

    #[test]
    fn media_clock_bounds_drift_under_skew() {
        // Same drifting source; MediaClock must keep the gap well bounded.
        let seq = drifting_stream(LONG_SESSION_S, 300.0, 0.0);
        let mut mc = MediaClock::default();
        let gap = max_gap(&seq, |ts, wall| mc.stamp(ts, wall));
        assert!(
            gap < DROP_THRESHOLD_S / 2.0,
            "MediaClock should bound drift under the threshold, gap={gap:.3}s"
        );
    }

    #[test]
    fn media_clock_is_monotonic_and_bounded_with_jitter() {
        // Bursty delivery (120 ms lateness) on a mild 50 ppm skew.
        let seq = drifting_stream(120, 50.0, 120.0);
        let mut mc = MediaClock::default();
        let mut prev = f64::NEG_INFINITY;
        let mut worst = 0.0f64;
        for &(ts, wall) in &seq {
            let out = mc.stamp(ts, wall);
            assert!(out >= prev, "video trailer went backwards: {out} < {prev}");
            prev = out;
            worst = worst.max((out - wall).abs());
        }
        assert!(
            worst < DROP_THRESHOLD_S,
            "jittered gap too large: {worst:.3}s"
        );
    }

    #[test]
    fn media_clock_reanchors_on_discontinuity() {
        // A stream restart jumps the source timestamp by 10 s; the clock must
        // re-anchor to wall instead of emitting a 10 s step.
        let mut mc = MediaClock::default();
        for i in 0..30u32 {
            mc.stamp(i * 66, i as f64 * 0.066);
        }
        let before = mc.stamp(30 * 66, 2.0);
        let after = mc.stamp(30 * 66 + 10_000, 2.066); // +10 s source jump
        assert!(
            (after - before).abs() < 0.2,
            "discontinuity leaked into the trailer: {before:.3} -> {after:.3}"
        );
    }
}
