//! Reolink shared-memory stream-buffer video and audio source.
//!
//! Reads Annex B video and ADTS AAC audio frames from
//! `crate::reolink::streambuf::Reader`, converts the video to AVC
//! length-prefixed access units and the audio to raw AAC access units, derives
//! the avcC (SPS/PPS) and AudioSpecificConfig from the frames, and feeds
//! `xflv::Muxer` + `sink::Sink`. There is no RTSP fallback: if the buffer
//! cannot be opened or no keyframe arrives within a few seconds it returns an
//! error and the stream task retries.
//!
//! The camera's `device` interleaves audio frames into each video stream
//! buffer with format index 4 (`'5'`), codec char `'0'`: a 16 kHz mono AAC-LC
//! ADTS frame (verified in the emulated camera).

use super::hevc::{self, annex_b_nals};
use super::{audio::AAC_RATES, sink, xflv};
use crate::reolink::aiboxes::tracked;
use crate::reolink::streambuf::{Frame, FrameKind, Reader, VideoCodec};
use anyhow::{bail, Context, Result};
use futures_util::StreamExt;
use std::time::{Duration, Instant};

/// How long to wait for a keyframe after opening the buffer (Protect's high
/// stream IDR interval defaults to 5 s).
const KEYFRAME_TIMEOUT: Duration = Duration::from_secs(5);

fn wait_for_keyframe(channel: u32, stream: u32) -> Result<(Reader, Frame, Vec<u8>)> {
    let mut reader = Reader::open(channel, stream)?;
    let info = reader.info_buffer();
    let deadline = Instant::now() + KEYFRAME_TIMEOUT;
    loop {
        let remaining = deadline.saturating_duration_since(Instant::now());
        if remaining.is_zero() {
            bail!("no keyframe within {} s", KEYFRAME_TIMEOUT.as_secs());
        }
        let Some(frame) = reader.next_frame_timeout(remaining)? else {
            bail!("no keyframe within {} s", KEYFRAME_TIMEOUT.as_secs());
        };
        if let FrameKind::Video { keyframe: true, .. } = frame.kind {
            return Ok((reader, frame, info));
        }
    }
}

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

struct VideoFeed {
    codec: VideoCodec,
    /// H.264 has no VPS.
    sets: hevc::ParameterSets,
    avcc: Option<Vec<u8>>,
    /// The config in the last sequence header.
    sent: Option<Vec<u8>>,
}

impl VideoFeed {
    fn new(codec: VideoCodec, info: &[u8]) -> VideoFeed {
        let mut feed = VideoFeed {
            codec,
            sets: hevc::ParameterSets::default(),
            avcc: None,
            sent: None,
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
        if changed && self.codec == VideoCodec::H264 {
            self.avcc = match (&self.sets.sps, &self.sets.pps) {
                (Some(sps), Some(pps)) => make_avcc(sps, pps),
                _ => None,
            };
        }
    }

    /// The sequence header, if there is one that wasn't sent yet.
    fn new_header(&mut self, mux: &mut xflv::Muxer) -> Option<Vec<u8>> {
        let cfg = match self.codec {
            VideoCodec::H264 => self.avcc.clone(),
            VideoCodec::H265 => self.sets.unifi_config(),
        }?;
        if self.sent.as_ref() == Some(&cfg) {
            return None;
        }
        let tag = match self.codec {
            VideoCodec::H264 => mux.avc_sequence_header(&cfg),
            VideoCodec::H265 => mux.hevc_sequence_header(&self.sets),
        };
        self.sent = Some(cfg);
        Some(tag)
    }

    /// The tags for an access unit from [`VideoFeed::prepare`].
    fn tags(&self, mux: &mut xflv::Muxer, au: &[u8], ts: u32, keyframe: bool) -> Vec<u8> {
        match self.codec {
            VideoCodec::H264 => mux.feed_access_unit(au, ts, keyframe),
            VideoCodec::H265 => mux.feed_hevc_access_unit(au, ts, keyframe),
        }
    }

    /// Convert one stream-buffer frame to a length-prefixed access unit:
    /// `(au, timestamp_ms, keyframe)`. Returns None for audio or frames with
    /// no VCL NALs.
    fn prepare(&mut self, frame: &Frame) -> Result<Option<(Vec<u8>, u32, bool)>> {
        let FrameKind::Video { codec, keyframe } = frame.kind else {
            return Ok(None);
        };
        if codec != self.codec {
            bail!(
                "stream buffer video codec changed from {:?} to {codec:?}",
                self.codec
            );
        }
        let nals = annex_b_nals(&frame.data);
        if nals.is_empty() {
            return Ok(None);
        }
        self.update_params(&nals);
        let has_key = match self.codec {
            VideoCodec::H264 => nals.iter().any(|n| n[0] & 0x1f == 5),
            VideoCodec::H265 => nals.iter().any(|n| hevc::is_irap(n)),
        };
        let key = keyframe || has_key;
        let mut au = Vec::new();
        for nal in &nals {
            // Parameter sets/AUD travel in the sequence header, not frames.
            let param = match self.codec {
                VideoCodec::H264 => matches!(nal[0] & 0x1f, 7..=9),
                VideoCodec::H265 => hevc::is_parameter_set(nal) || hevc::is_aud(nal),
            };
            if param {
                continue;
            }
            au.extend_from_slice(&(nal.len() as u32).to_be_bytes());
            au.extend_from_slice(nal);
        }
        if au.is_empty() {
            return Ok(None);
        }
        let ready = match self.codec {
            VideoCodec::H264 => self.avcc.is_some(),
            VideoCodec::H265 => self.sets.complete(),
        };
        if !ready {
            if key {
                match self.codec {
                    VideoCodec::H264 => bail!("stream buffer keyframe without SPS/PPS"),
                    VideoCodec::H265 => bail!("stream buffer keyframe without VPS/SPS/PPS"),
                }
            }
            return Ok(None);
        }
        // The stock stream buffer stores encoder PTS in microseconds (the
        // stock rtsp code divides it by 1000 to compare against 1000 ms).
        let ts_ms = (frame.pts / 1000) as u32;
        Ok(Some((au, ts_ms, key)))
    }
}

#[derive(Debug, PartialEq, Eq)]
struct AdtsFrame<'a> {
    /// The raw AAC access unit (ADTS header stripped).
    au: &'a [u8],
    /// Audio object type (AAC-LC is 2).
    object_type: u8,
    /// ISO 14496-3 sampling frequency index.
    rate_index: u8,
    /// Sampling frequency in Hz.
    rate: u32,
    /// Channel configuration (1 = mono).
    channels: u8,
    /// Samples in this frame (1024 per raw data block).
    samples: u32,
}

/// The payload is normally exactly one ADTS frame (256 bytes at 16 kHz mono
/// AAC-LC).
fn parse_adts(mut data: &[u8]) -> Option<Vec<AdtsFrame<'_>>> {
    let mut out = Vec::new();
    while !data.is_empty() {
        if data.len() < 7 || data[0] != 0xff || data[1] & 0xf6 != 0xf0 {
            return None;
        }
        let protection_absent = data[1] & 1 != 0;
        let header_len = if protection_absent { 7 } else { 9 };
        let profile = (data[2] >> 6) & 3;
        let rate_index = (data[2] >> 2) & 0x0f;
        let channels = ((data[2] & 1) << 2) | ((data[3] >> 6) & 3);
        let len = (((data[3] & 3) as usize) << 11)
            | ((data[4] as usize) << 3)
            | ((data[5] as usize) >> 5);
        let blocks = (data[6] & 3) as u32 + 1;
        let rate = *AAC_RATES.get(rate_index as usize)?;
        if data.len() < len || len < header_len || channels == 0 {
            return None;
        }
        out.push(AdtsFrame {
            au: &data[header_len..len],
            object_type: profile + 1,
            rate_index,
            rate,
            channels,
            samples: 1024 * blocks,
        });
        data = &data[len..];
    }
    Some(out)
}

/// Build the two-byte AudioSpecificConfig for an AAC-LC stream (object type,
/// sample rate index, channel configuration).
fn make_asc(object_type: u8, rate_index: u8, channels: u8) -> Vec<u8> {
    let v = ((object_type as u16 & 0x1f) << 11)
        | ((rate_index as u16 & 0x0f) << 7)
        | (channels as u16 & 0x0f) << 3;
    v.to_be_bytes().to_vec()
}

/// Audio state for one stream: the ADTS header from the first frame gives the
/// AudioSpecificConfig, and frame durations advance the audio clock (the
/// stream-buffer audio header carries no PTS).
struct AudioFeed {
    cfg: Option<(Vec<u8>, u32, u8)>,
    next_ts_ms: Option<u32>,
    warned_format: bool,
}

/// An AAC access unit, its timestamp, and the new (ASC, rate, channels) when
/// the audio configuration first appears or changes.
type AacUnit = (Vec<u8>, u32, Option<(Vec<u8>, u32, u8)>);

impl AudioFeed {
    fn new() -> Self {
        AudioFeed {
            cfg: None,
            next_ts_ms: None,
            warned_format: false,
        }
    }

    /// Convert one stream-buffer audio frame to raw AAC access units with
    /// their timestamps, plus a new (ASC, rate, channels) when the audio
    /// configuration first appears or changes.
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
        for f in frames {
            let cfg = (
                make_asc(f.object_type, f.rate_index, f.channels),
                f.rate,
                f.channels,
            );
            let new_cfg = (self.cfg.as_ref() != Some(&cfg)).then(|| cfg.clone());
            if new_cfg.is_some() {
                self.cfg = Some(cfg);
            }
            let ts = *self.next_ts_ms.get_or_insert(0);
            let dur = ((f.samples as u64 * 1000 + f.rate as u64 / 2) / f.rate as u64) as u32;
            self.next_ts_ms = Some(ts.wrapping_add(dur.max(1)));
            out.push((f.au.to_vec(), ts, new_cfg));
        }
        out
    }
}

/// Read video and audio from the Reolink stream buffer and push extended FLV to
/// `t`. Returns an error if the buffer cannot be opened or no keyframe arrives;
/// the caller retries.
pub async fn stream_once(channel: u32, stream: u32, t: &sink::Target) -> Result<()> {
    let ctx = || format!("stream buffer ch{channel} stream{stream}");
    let key = t.key.as_str();
    let opened = tokio::task::spawn_blocking(move || wait_for_keyframe(channel, stream))
        .await
        .context("stream buffer reader task")?;
    let (reader, first, info) = opened.with_context(ctx)?;
    let codec = match first.kind {
        FrameKind::Video { codec, .. } => codec,
        FrameKind::Audio { .. } => bail!("{}: first frame was audio", ctx()),
    };
    t.set_codec(codec.name());
    let objects = |frame: &Frame| {
        if let (Some(ai), Some(f)) = (&frame.ai, &t.on_objects) {
            f(tracked(ai));
        }
    };
    objects(&first);
    let mut feed = VideoFeed::new(codec, &info);
    let (au, ts, keyframe) = feed
        .prepare(&first)
        .with_context(ctx)?
        .with_context(|| format!("{}: keyframe had no video", ctx()))?;
    // Each copy of the keyframe is dropped once used: this function runs as
    // long as the stream does.
    drop((first, info));

    let mut mux = xflv::Muxer::new();
    let mut sink = sink::Sink::connect(t, &mux).await?;
    let header = feed
        .new_header(&mut mux)
        .context("stream buffer has no parameter sets")?;
    sink.write(&header).await?;
    let out = feed.tags(&mut mux, &au, ts, keyframe);
    drop(au);
    sink.write(&out).await?;
    drop(out);
    tracing::info!(key, channel, stream, codec = ?codec, "stream buffer media connected");

    let mut audio = AudioFeed::new();
    let mut frames = Box::pin(reader.into_stream());
    loop {
        // Behind, the next frame is always ready, and this loop would keep the
        // only thread for seconds at a time: pings, events and the bus wait.
        tokio::task::yield_now().await;
        tokio::select! {
            item = frames.next() => {
                let Some(item) = item else { bail!("stream buffer reader ended"); };
                let frame = item?;
                match frame.kind {
                    FrameKind::Audio { format } => {
                        for (au, ts_ms, new_cfg) in audio.prepare(format, &frame.data) {
                            if let Some((asc, rate, channels)) = new_cfg {
                                let out = mux.aac_sequence_header(&asc);
                                sink.write(&out).await?;
                                mux.enable_transcoder(&asc, rate, channels);
                            }
                            mux.push_aac(key, &au);
                            let out = mux.feed_audio_frame(&au, ts_ms);
                            sink.write(&out).await?;
                        }
                    }
                    FrameKind::Video { .. } => {
                        objects(&frame);
                        let Some((au, ts, keyframe)) = feed.prepare(&frame)? else { continue; };
                        let header = if keyframe { feed.new_header(&mut mux) } else { None };
                        let mut out = feed.tags(&mut mux, &au, ts, keyframe);
                        if let Some(h) = header {
                            out.splice(..0, h);
                        }
                        sink.write(&out).await?;
                    }
                }
            }
            r = sink.watch_server(&mux) => r?,
        }
        sink.report(&mux);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn annex_b_and_avcc() {
        let sps = [0x67u8, 0x42, 0xc0, 0x1e, 0x11];
        let pps = [0x68u8, 0xce, 0x3c, 0x80];
        let idr = [0x65u8, 0x88, 0x84, 0x01, 0x02];
        let mut data = Vec::new();
        data.extend_from_slice(&[0, 0, 0, 1]);
        data.extend_from_slice(&sps);
        data.extend_from_slice(&[0, 0, 0, 1]);
        data.extend_from_slice(&pps);
        data.extend_from_slice(&[0, 0, 0, 1]);
        data.extend_from_slice(&idr);
        let nals = annex_b_nals(&data);
        assert_eq!(nals, vec![&sps[..], &pps[..], &idr[..]]);
        let avcc = make_avcc(&sps, &pps).unwrap();
        assert_eq!(&avcc[..6], &[1, 0x42, 0xc0, 0x1e, 0xff, 0xe1]);
        assert_eq!(&avcc[6..8], &(sps.len() as u16).to_be_bytes());
    }

    #[test]
    fn converts_frames_to_avc_access_units() {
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
            time: 0,
            ai: None,
            data: payload,
        };
        let mut feed = VideoFeed::new(VideoCodec::H264, &[]);
        let (au, ts, key) = feed.prepare(&frame).unwrap().unwrap();
        assert_eq!((ts, key), (2000, true));
        assert_eq!(&au[..4], &(idr.len() as u32).to_be_bytes());
        assert_eq!(&au[4..], &idr);
        assert!(feed.avcc.is_some());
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
        let f = &parsed[0];
        assert_eq!(
            (f.object_type, f.rate_index, f.rate, f.channels, f.samples),
            (2, 8, 16000, 1, 1024)
        );
        assert_eq!(f.au.len(), 249);
        assert_eq!(&f.au[..5], &[0x11, 0x22, 0x33, 0x44, 0x55]);
        assert_eq!(make_asc(2, 8, 1), vec![0x14, 0x08]);

        let mut audio = AudioFeed::new();
        let items = audio.prepare(4, &frame);
        assert_eq!(items.len(), 1);
        assert_eq!(items[0].0.len(), 249);
        assert_eq!(items[0].1, 0);
        assert_eq!(items[0].2, Some((vec![0x14, 0x08], 16000, 1)));
        let next = audio.prepare(4, &frame);
        assert_eq!(next[0].1, 64); // 1024 samples at 16 kHz
        assert_eq!(next[0].2, None);
        // Other format indices are ignored, not mistaken for ADTS.
        assert!(audio.prepare(0, &frame).is_empty());
    }
}
