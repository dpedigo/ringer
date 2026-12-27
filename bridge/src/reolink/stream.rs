//! Video and audio from the shared-memory stream buffers to Protect.
//!
//! Reads Annex B video and ADTS AAC audio frames from [`Reader`], converts the
//! video to NAL units and the audio to raw AAC access units, derives the avcC
//! (SPS/PPS) and AudioSpecificConfig from the frames, and feeds
//! [`xflv::Muxer`] and [`sink::Sink`]. If the buffer cannot be opened or no
//! keyframe arrives within a few seconds it returns an error and the stream
//! task retries.

use super::aiboxes::tracked;
use super::streambuf::{Frame, FrameKind, Reader};
use crate::camera::{Au, Event, VideoCodec};
use crate::media::hevc::{self, annex_b_nals};
use crate::media::{audio::AAC_RATES, sink, xflv};
use anyhow::{bail, Context, Result};
use std::time::Duration;
use tokio::sync::mpsc::UnboundedSender;

/// How long to wait for a keyframe after opening the buffer (Protect's high
/// stream IDR interval defaults to 5 s).
const KEYFRAME_TIMEOUT: Duration = Duration::from_secs(5);

/// Audio waits for the next picture, to go out in one send with it: on the
/// doorbell's Wi-Fi a send takes over 1 ms of its one core, however small.
/// With this many audio frames (64 ms each) waiting they go without one.
const AUDIO_WAITS: u32 = 2;

fn make_avcc(sps: &[u8], pps: &[u8]) -> Option<Vec<u8>> {
    if sps.len() < 4 || pps.is_empty() {
        return None;
    }
    let mut v = Vec::with_capacity(11 + sps.len() + pps.len());
    v.extend_from_slice(&[1, sps[1], sps[2], sps[3], 0xff, 0xe1]);
    v.extend_from_slice(&(sps.len() as u16).to_be_bytes());
    v.extend_from_slice(sps);
    v.push(1);
    v.extend_from_slice(&(pps.len() as u16).to_be_bytes());
    v.extend_from_slice(pps);
    Some(v)
}

/// What [`xflv::Muxer::feed_access_unit`] takes of a frame.
struct Picture<'a> {
    nals: Vec<&'a [u8]>,
    ts_ms: u32,
    keyframe: bool,
}

struct VideoFeed {
    codec: VideoCodec,
    /// H.264 has no VPS.
    sets: hevc::ParameterSets,
    /// The sequence header's body, once all its sets are here.
    config: Option<Vec<u8>>,
    /// `config` changed since the last sequence header.
    unsent: bool,
}

impl VideoFeed {
    fn new(codec: VideoCodec, info: &[u8]) -> VideoFeed {
        let mut feed = VideoFeed {
            codec,
            sets: hevc::ParameterSets::default(),
            config: None,
            unsent: false,
        };
        feed.update_params(&annex_b_nals(info));
        feed
    }

    fn update_params(&mut self, nals: &[&[u8]]) {
        let mut changed = false;
        for nal in nals {
            changed |= match (self.codec, nal[0] & 0x1f) {
                (VideoCodec::H264, 7) => hevc::replace(&mut self.sets.sps, nal),
                (VideoCodec::H264, 8) => hevc::replace(&mut self.sets.pps, nal),
                (VideoCodec::H264, _) => false,
                (VideoCodec::H265, _) => self.sets.set(nal),
            };
        }
        if changed {
            self.config = match (self.codec, &self.sets.sps, &self.sets.pps) {
                (VideoCodec::H265, ..) => self.sets.unifi_config(),
                (VideoCodec::H264, Some(sps), Some(pps)) => make_avcc(sps, pps),
                _ => None,
            };
            self.unsent = true;
        }
    }

    /// Append the sequence header, if there is one that wasn't sent yet. False
    /// if there is none at all.
    fn new_header(&mut self, mux: &mut xflv::Muxer, out: &mut Vec<u8>) -> bool {
        let Some(config) = &self.config else {
            return false;
        };
        if std::mem::take(&mut self.unsent) {
            match self.codec {
                VideoCodec::H264 => mux.avc_sequence_header(config, out),
                VideoCodec::H265 => mux.hevc_sequence_header(config, out),
            }
        }
        true
    }

    /// The picture in one stream-buffer frame. None for audio or frames with
    /// no VCL NALs.
    fn prepare<'a>(&mut self, frame: &'a Frame) -> Result<Option<Picture<'a>>> {
        let FrameKind::Video { codec, keyframe } = frame.kind else {
            return Ok(None);
        };
        if codec != self.codec {
            bail!(
                "stream buffer video codec changed from {:?} to {codec:?}",
                self.codec
            );
        }
        let mut nals = annex_b_nals(&frame.data);
        self.update_params(&nals);
        let has_key = match self.codec {
            VideoCodec::H264 => nals.iter().any(|n| n[0] & 0x1f == 5),
            VideoCodec::H265 => nals.iter().any(|n| hevc::is_irap(n)),
        };
        let key = keyframe || has_key;
        // Parameter sets/AUD travel in the sequence header, not frames.
        nals.retain(|nal| match self.codec {
            VideoCodec::H264 => !xflv::is_avc_param(nal),
            VideoCodec::H265 => !hevc::is_parameter_set(nal) && !hevc::is_aud(nal),
        });
        if nals.is_empty() {
            return Ok(None);
        }
        if self.config.is_none() {
            if key {
                bail!("stream buffer keyframe without its parameter sets");
            }
            return Ok(None);
        }
        // The stock stream buffer stores encoder PTS in microseconds (the
        // stock rtsp code divides it by 1000 to compare against 1000 ms).
        let ts_ms = (frame.pts / 1000) as u32;
        Ok(Some(Picture {
            nals,
            ts_ms,
            keyframe: key,
        }))
    }
}

/// The ADTS frames in a payload, each with its rate in Hz and its samples
/// (1024 per raw data block). Normally exactly one frame (256 bytes at 16 kHz
/// mono AAC-LC).
fn parse_adts(mut data: &[u8]) -> Option<Vec<(Au, u32, u32)>> {
    let mut out = Vec::new();
    while !data.is_empty() {
        let (au, rest) = Au::split_adts(data)?;
        let rate = *AAC_RATES.get(au.rate_idx)?;
        // The header's layer bits are always 0.
        if data[1] & 0x06 != 0 || au.channels == 0 {
            return None;
        }
        out.push((au, rate, 1024 * ((data[6] & 3) as u32 + 1)));
        data = rest;
    }
    Some(out)
}

/// Audio state for one stream: the ADTS header from the first frame gives the
/// AudioSpecificConfig, and frame durations advance the audio clock (the
/// stream-buffer audio header carries no PTS).
#[derive(Default)]
struct AudioFeed {
    cfg: Option<AacConfig>,
    next_ts_ms: u32,
    /// At the last picture: its stream time, `next_ts_ms`, and the reader's
    /// skips.
    picture: (u64, u32, u64),
    warned_format: bool,
}

/// AudioSpecificConfig, rate in Hz and channels.
type AacConfig = ([u8; 2], u32, u8);

/// An AAC access unit, its timestamp, and the new configuration when it first
/// appears or changes.
type AacUnit = (Vec<u8>, u32, Option<AacConfig>);

impl AudioFeed {
    /// A picture went out at stream time `ms`. When the reader has skipped
    /// (`skips`, its count) since the last one, so must the audio clock.
    fn picture(&mut self, ms: u64, skips: u64) {
        let (last_ms, last_ts, last_skips) = self.picture;
        if skips != last_skips && self.cfg.is_some() {
            let heard = self.next_ts_ms.wrapping_sub(last_ts);
            let missed = (ms.saturating_sub(last_ms) as u32).saturating_sub(heard);
            self.next_ts_ms = self.next_ts_ms.wrapping_add(missed);
        }
        self.picture = (ms, self.next_ts_ms, skips);
    }

    /// Convert one stream-buffer audio frame to raw AAC access units with
    /// their timestamps, plus the configuration when it first appears or
    /// changes.
    fn prepare(&mut self, format: u8, data: &[u8]) -> Vec<AacUnit> {
        if format != 4 {
            if !self.warned_format {
                self.warned_format = true;
                tracing::warn!(
                    format,
                    "stream buffer audio format index not supported (only 4 = ADTS AAC)"
                );
            }
            return Vec::new();
        }
        let Some(frames) = parse_adts(data) else {
            tracing::debug!(len = data.len(), "stream buffer audio: not an ADTS frame");
            return Vec::new();
        };
        let mut out = Vec::new();
        for (au, rate, samples) in frames {
            let cfg = (au.asc(), rate, au.channels);
            let new_cfg = (self.cfg.replace(cfg) != Some(cfg)).then_some(cfg);
            let ts = self.next_ts_ms;
            let dur = ((samples as u64 * 1000 + rate as u64 / 2) / rate as u64) as u32;
            self.next_ts_ms = ts.wrapping_add(dur.max(1));
            out.push((au.data, ts, new_cfg));
        }
        out
    }
}

/// Read video and audio from the stream buffer and push extended FLV to `t`, and
/// the objects in its pictures to `events`. Returns an error if the buffer
/// cannot be opened or no keyframe arrives; the caller retries.
pub async fn stream_once(
    channel: u32,
    stream: u32,
    t: &sink::Target,
    events: Option<&UnboundedSender<Event>>,
) -> Result<()> {
    let ctx = || format!("stream buffer ch{channel} stream{stream}");
    let key = t.key.as_str();
    let mut reader = Reader::open(channel, stream).with_context(ctx)?;
    let first = match tokio::time::timeout(KEYFRAME_TIMEOUT, reader.next_frame()).await {
        Ok(frame) => frame?,
        Err(_) => bail!(
            "{}: no keyframe within {} s",
            ctx(),
            KEYFRAME_TIMEOUT.as_secs()
        ),
    };
    let codec = match first.kind {
        FrameKind::Video { codec, .. } => codec,
        FrameKind::Audio { .. } => bail!("{}: first frame was audio", ctx()),
    };
    t.set_codec(codec);
    let objects = |frame: &Frame| {
        if let (Some(ai), Some(tx)) = (&frame.ai, events) {
            let _ = tx.send(Event::Track(tracked(ai)));
        }
    };
    objects(&first);
    let mut feed = VideoFeed::new(codec, &reader.info_buffer()?);
    let pic = feed
        .prepare(&first)
        .with_context(ctx)?
        .with_context(|| format!("{}: keyframe had no video", ctx()))?;

    let mut mux = xflv::Muxer::new();
    let mut sink = sink::Sink::connect(t, &mux).await?;
    // What to send next.
    let mut out = Vec::new();
    if !feed.new_header(&mut mux, &mut out) {
        bail!("stream buffer has no parameter sets");
    }
    let mut audio = AudioFeed::default();
    let ms = mux.feed_access_unit(codec, &pic.nals, pic.ts_ms, pic.keyframe, &mut out);
    audio.picture(ms, reader.overruns());
    reader.recycle(first);
    sink.send(&mut out).await?;
    tracing::info!(key, channel, stream, codec = ?codec, "stream buffer media connected");

    let mut audio_waiting = 0;
    loop {
        tokio::select! {
            frame = reader.next_frame() => {
                let frame = frame?;
                let ready = match frame.kind {
                    FrameKind::Audio { format } => {
                        for (au, ts_ms, new_cfg) in audio.prepare(format, &frame.data) {
                            if let Some((asc, rate, channels)) = new_cfg {
                                mux.aac_sequence_header(&asc, &mut out);
                                mux.enable_transcoder(&asc, rate, channels);
                            }
                            mux.push_aac(key, &au);
                            mux.feed_audio_frame(&au, ts_ms, &mut out);
                        }
                        audio_waiting += 1;
                        audio_waiting >= AUDIO_WAITS
                    }
                    FrameKind::Video { .. } => {
                        objects(&frame);
                        let pic = feed.prepare(&frame)?;
                        if let Some(pic) = &pic {
                            if pic.keyframe {
                                feed.new_header(&mut mux, &mut out);
                            }
                            let ms = mux.feed_access_unit(codec, &pic.nals, pic.ts_ms, pic.keyframe, &mut out);
                            audio.picture(ms, reader.overruns());
                        }
                        pic.is_some()
                    }
                };
                reader.recycle(frame);
                if !ready {
                    continue;
                }
                sink.send(&mut out).await?;
                audio_waiting = 0;
            }
            r = sink.watch_server(&mux) => r?,
        }
        sink.report(&mux);
        // Behind, the next frame is always ready, and this loop would keep the
        // only thread for seconds at a time: pings, events and the bus wait.
        tokio::task::yield_now().await;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn avcc_layout() {
        let sps = [0x67u8, 0x42, 0xc0, 0x1e, 0x11];
        let pps = [0x68u8, 0xce, 0x3c, 0x80];
        let avcc = make_avcc(&sps, &pps).unwrap();
        assert_eq!(&avcc[..6], &[1, 0x42, 0xc0, 0x1e, 0xff, 0xe1]);
        assert_eq!(&avcc[6..8], &(sps.len() as u16).to_be_bytes());
    }

    #[test]
    fn takes_the_picture_out_of_a_frame() {
        let sps = [0x67u8, 0x42, 0xc0, 0x1e];
        let pps = [0x68u8, 0xce, 0x3c, 0x80];
        let idr = [0x65u8, 0x88, 0x84, 0x01];
        let mut payload = Vec::new();
        for n in [&sps[..], &pps[..], &idr[..]] {
            payload.extend_from_slice(&[0, 0, 0, 1]);
            payload.extend_from_slice(n);
        }
        let frame = Frame {
            kind: FrameKind::Video {
                codec: VideoCodec::H264,
                keyframe: true,
            },
            pts: 2_000_000,
            ai: None,
            data: payload,
        };
        let mut feed = VideoFeed::new(VideoCodec::H264, &[]);
        let pic = feed.prepare(&frame).unwrap().unwrap();
        assert_eq!((pic.ts_ms, pic.keyframe), (2000, true));
        assert_eq!(pic.nals, [&idr[..]], "SPS and PPS go in the header");
        assert!(feed.config.is_some());
    }

    /// H.265 parameter sets and AUD in a frame go in the header, and an IRAP
    /// NAL makes it a keyframe when the stream buffer doesn't say so.
    #[test]
    fn h265_params_are_stripped_and_an_irap_is_a_keyframe() {
        let frame = |nals: &[&[u8]]| Frame {
            kind: FrameKind::Video {
                codec: VideoCodec::H265,
                keyframe: false,
            },
            pts: 0,
            ai: None,
            data: nals
                .iter()
                .flat_map(|n| [&[0, 0, 0, 1], *n].concat())
                .collect(),
        };
        let vps = [0x40u8, 0x01, 0x0c];
        let sps = [0x42u8, 0x01, 0x01];
        let pps = [0x44u8, 0x01, 0xc1];
        let aud = [0x46u8, 0x01, 0x50];
        let idr = [0x26u8, 0x01, 0xaf, 0x08, 0x80];
        let cra = [0x2au8, 0x01, 0xaf];
        let trail = [0x02u8, 0x01, 0x9a];
        let mut feed = VideoFeed::new(VideoCodec::H265, &[]);
        let first = frame(&[&vps, &sps, &pps, &aud, &idr]);
        let pic = feed.prepare(&first).unwrap().unwrap();
        assert_eq!((pic.nals, pic.keyframe), (vec![&idr[..]], true));
        for (nal, is_key) in [(cra, true), (trail, false)] {
            let f = frame(&[&nal]);
            let pic = feed.prepare(&f).unwrap().unwrap();
            assert_eq!((pic.nals, pic.keyframe), (vec![&nal[..]], is_key));
        }
    }

    #[test]
    fn parses_adts_aac_from_the_stream_buffer() {
        // A 16 kHz mono AAC-LC ADTS frame as device writes it (header + 249
        // bytes of payload = 256 bytes total).
        let mut frame = vec![0u8; 256];
        frame[..7].copy_from_slice(&[0xff, 0xf9, 0x60, 0x40, 0x20, 0x02, 0x00]);
        frame[7..12].copy_from_slice(&[0x11, 0x22, 0x33, 0x44, 0x55]);
        let parsed = parse_adts(&frame).unwrap();
        assert_eq!(parsed.len(), 1);
        let (au, rate, samples) = &parsed[0];
        assert_eq!(
            (au.obj, au.rate_idx, *rate, au.channels, *samples),
            (2, 8, 16000, 1, 1024)
        );
        assert_eq!(au.data.len(), 249);
        assert_eq!(&au.data[..5], &[0x11, 0x22, 0x33, 0x44, 0x55]);
        assert_eq!(au.asc(), [0x14, 0x08]);

        let mut audio = AudioFeed::default();
        let items = audio.prepare(4, &frame);
        assert_eq!(items.len(), 1);
        assert_eq!(items[0].0.len(), 249);
        assert_eq!(items[0].1, 0);
        assert_eq!(items[0].2, Some(([0x14, 0x08], 16000, 1)));
        let next = audio.prepare(4, &frame);
        assert_eq!(next[0].1, 64); // 1024 samples at 16 kHz
        assert_eq!(next[0].2, None);
        // Other format indices are ignored, not mistaken for ADTS.
        assert!(audio.prepare(0, &frame).is_empty());
    }

    #[test]
    fn audio_clock_follows_the_reader_over_a_skip() {
        let mut frame = vec![0u8; 256];
        frame[..7].copy_from_slice(&[0xff, 0xf9, 0x60, 0x40, 0x20, 0x02, 0x00]);
        let mut audio = AudioFeed::default();
        let next = |audio: &mut AudioFeed| audio.prepare(4, &frame)[0].1;
        audio.picture(0, 0);
        assert_eq!(next(&mut audio), 0);
        // Pictures alone don't move it.
        audio.picture(100, 0);
        assert_eq!(next(&mut audio), 64);
        // 5 s to the next picture, 64 ms of them heard before the skip.
        audio.picture(5100, 1);
        assert_eq!(next(&mut audio), 64 + 5000);
        audio.picture(5200, 1);
        assert_eq!(next(&mut audio), 64 + 5064);
    }
}
