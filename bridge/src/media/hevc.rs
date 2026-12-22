//! H.265 (HEVC) parameter sets and UniFi Protect's HEVC-in-FLV framing, and
//! the Annex B splitter H.264 uses too.
//!
//! A real UniFi camera sends HEVC under FLV video codec id 8, not as an
//! Enhanced-RTMP `hvc1` tag. The sequence-header tag is FLV frame type 6 and
//! carries the parameter sets as bare 2-byte big-endian length-prefixed VPS,
//! SPS and PPS NAL units after `[0x68, 0x01]` (the packet-type byte is 1 even
//! on the config tag). Frames are frame type 1 (key) or 2 (inter), codec id 8,
//! packet type 1, three zero composition-time bytes, then 4-byte
//! length-prefixed NAL units. Sending a standard hvcC record
//! (`HEVCDecoderConfigurationRecord`) in that tag makes
//! Protect identify the stream as `VUNK`.
//!
//! Open: H.265 live view in Protect's web UI and app. Protect ingests and
//! records an H.265 source (1280x720 15 fps tested: `OutFileUBV
//! videoCodec=VH265`, and `ubvexport` gives clean HEVC) even with only `h264`
//! in the hello's `videoCodecs`, which gates only Protect's UI. The Reolink
//! doorbell's firmware disables H.265 (`reolink::streambuf`), so this camera
//! can't test it.

/// UniFi's FLV codec id for HEVC (the legacy AVC codec-id slot reused).
pub const CODEC_ID_HEVC: u8 = 8;
pub const FRAME_KEY: u8 = 1;
pub const FRAME_INTER: u8 = 2;
pub const FRAME_SEQUENCE_HEADER: u8 = 6;

pub const NAL_VPS: u8 = 32;
pub const NAL_SPS: u8 = 33;
pub const NAL_PPS: u8 = 34;
pub const NAL_AUD: u8 = 35;

/// HEVC NAL unit type (six bits of the first header byte).
pub fn nal_type(nal: &[u8]) -> Option<u8> {
    nal.first().map(|b| (b >> 1) & 0x3f)
}

pub fn is_parameter_set(nal: &[u8]) -> bool {
    matches!(nal_type(nal), Some(NAL_VPS | NAL_SPS | NAL_PPS))
}

/// Access unit delimiter (35), stripped from frames like SPS/PPS.
pub fn is_aud(nal: &[u8]) -> bool {
    nal_type(nal) == Some(NAL_AUD)
}

/// Intra random access point: BLA/IDR/CRA NAL types 16..=21.
pub fn is_irap(nal: &[u8]) -> bool {
    matches!(nal_type(nal), Some(16..=21))
}

/// VPS, SPS and PPS for one stream. Each is optional until the encoder has
/// sent it (or the SDP carried it).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ParameterSets {
    pub vps: Option<Vec<u8>>,
    pub sps: Option<Vec<u8>>,
    pub pps: Option<Vec<u8>>,
}

impl ParameterSets {
    pub fn new(vps: &[u8], sps: &[u8], pps: &[u8]) -> ParameterSets {
        ParameterSets {
            vps: Some(vps.to_vec()),
            sps: Some(sps.to_vec()),
            pps: Some(pps.to_vec()),
        }
    }

    pub fn complete(&self) -> bool {
        self.vps.is_some() && self.sps.is_some() && self.pps.is_some()
    }

    /// VPS, SPS, PPS in decoder order, if all three are present.
    pub fn ordered(&self) -> Option<[&[u8]; 3]> {
        Some([
            self.vps.as_deref()?,
            self.sps.as_deref()?,
            self.pps.as_deref()?,
        ])
    }

    /// Keep `nal` if it is a parameter set; true if it differs from the last.
    pub fn set(&mut self, nal: &[u8]) -> bool {
        match nal_type(nal) {
            Some(NAL_VPS) => replace(&mut self.vps, nal),
            Some(NAL_SPS) => replace(&mut self.sps, nal),
            Some(NAL_PPS) => replace(&mut self.pps, nal),
            _ => false,
        }
    }

    /// The UniFi Protect sequence-header tag body (`0x68 0x01` followed by
    /// 2-byte length-prefixed VPS/SPS/PPS).
    pub fn unifi_config(&self) -> Option<Vec<u8>> {
        let [vps, sps, pps] = self.ordered()?;
        build_unifi_config(vps, sps, pps)
    }
}

/// Keep a copy of `nal` in `slot`; true if it differs from what was there.
pub fn replace(slot: &mut Option<Vec<u8>>, nal: &[u8]) -> bool {
    if slot.as_deref() == Some(nal) {
        return false;
    }
    *slot = Some(nal.to_vec());
    true
}

/// The NAL units of an Annex B byte stream (H.264 or H.265), without start
/// codes and trailing zeros.
pub fn annex_b_nals(data: &[u8]) -> Vec<&[u8]> {
    let mut out = Vec::new();
    let mut start = None;
    let mut i = 0;
    while i + 2 < data.len() {
        if data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 1 {
            if let Some(s) = start.take() {
                push_nal(&mut out, &data[s..i]);
            }
            i += 3;
            start = Some(i);
        } else if data[i + 2] > 1 {
            i += 3; // no start code can contain this byte
        } else {
            i += 1;
        }
    }
    if let Some(s) = start {
        push_nal(&mut out, &data[s..]);
    }
    out
}

fn push_nal<'a>(out: &mut Vec<&'a [u8]>, mut nal: &'a [u8]) {
    while nal.last() == Some(&0) {
        nal = &nal[..nal.len() - 1];
    }
    if !nal.is_empty() {
        out.push(nal);
    }
}

/// Split length-prefixed NAL units, stopping cleanly on a truncated tail.
pub fn split_length_prefixed(payload: &[u8], length_size: usize) -> Vec<&[u8]> {
    let mut out = Vec::new();
    if length_size == 0 || length_size > 4 {
        return out;
    }
    let mut pos = 0;
    while pos + length_size <= payload.len() {
        let len = payload[pos..pos + length_size]
            .iter()
            .fold(0usize, |a, b| (a << 8) | *b as usize);
        pos += length_size;
        if len == 0 || pos + len > payload.len() {
            break;
        }
        out.push(&payload[pos..pos + len]);
        pos += len;
    }
    out
}

pub fn au_has_irap(au: &[u8], length_size: usize) -> bool {
    split_length_prefixed(au, length_size)
        .iter()
        .any(|n| is_irap(n))
}

/// The sequence-header tag body a real UniFi camera sends for HEVC:
/// `[0x68, 0x01]` then bare 2-byte length-prefixed VPS, SPS and PPS.
pub fn build_unifi_config(vps: &[u8], sps: &[u8], pps: &[u8]) -> Option<Vec<u8>> {
    if [vps, sps, pps]
        .iter()
        .any(|u| u.is_empty() || u.len() > u16::MAX as usize)
    {
        return None;
    }
    let mut out = Vec::with_capacity(2 + 6 + vps.len() + sps.len() + pps.len());
    out.push((FRAME_SEQUENCE_HEADER << 4) | CODEC_ID_HEVC); // 0x68
    out.push(1); // AVCPacketType byte on a real camera's config tag is 1
    for unit in [vps, sps, pps] {
        out.extend_from_slice(&(unit.len() as u16).to_be_bytes());
        out.extend_from_slice(unit);
    }
    Some(out)
}
