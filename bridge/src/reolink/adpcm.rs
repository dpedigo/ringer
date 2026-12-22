//! Talk audio for the camera's speaker: PCM -> 16 kHz IMA ADPCM in the
//! '01wb' frames the `device` module's talk feed takes (device bc_audio.cpp,
//! 1024-sample blocks), plus the FEED (6004) payload that carries one frame.
//!
//! The layout is what `device`'s `'1'` decoder reads (`FUN_0005e194` ->
//! `FUN_000f981c`), which ignores bytes 6..11. It takes `L` up to 1024 and
//! drops frames over 1056 bytes.

pub const OUT_RATE: u32 = 16_000;
/// Samples per ADPCM block (`talk_samples_perframe` in dvr.xml).
pub const BLOCK_SAMPLES: usize = 1024;
/// Frame length: 8-byte header + L.
pub const FRAME_LEN: usize = 528;
/// L: bytes after the 8-byte header = 4 (ignored) + 4 (predictor, index) + 512 data.
const PAYLOAD_LEN: u16 = 520;
/// Audio duration of one frame (1024 / 16000 s); the device plays one per 64 ms.
pub const FRAME_MS: u64 = 64;
/// FEED (msg 6004) payload size.
pub const FEED_LEN: usize = 4508;

const STEP: [i32; 89] = [
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66,
    73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449,
    494, 544, 598, 658, 724, 796, 876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066, 2272,
    2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630, 9493,
    10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767,
];
const INDEX_ADJ: [i32; 8] = [-1, -1, -1, -1, 2, 4, 6, 8];

pub type Frame = [u8; FRAME_LEN];

/// IMA ADPCM encoder; the state carries across blocks.
#[derive(Default)]
pub struct Encoder {
    pred: i32,
    index: i32,
}

impl Encoder {
    /// Encode exactly [`BLOCK_SAMPLES`] samples into `out`. Layout (offsets
    /// from the frame start): 0 "01wb"; 4 u16 L=520; 6 u16 L again (the device
    /// ignores it); 8 `00 01 00 01` (the BcMedia ADPCM header: magic 0x0100 and
    /// block size/2 = 256 as u16 LE; the device ignores these 4 bytes); 12 i16
    /// predictor; 14 u8 step index; 15 zero; 16..528 data, high nibble first.
    /// The predictor/index are the state BEFORE the block; the decoder starts
    /// from them and does not emit them as a sample.
    pub fn encode_block(&mut self, pcm: &[i16], out: &mut Frame) {
        assert_eq!(pcm.len(), BLOCK_SAMPLES);
        out[0..4].copy_from_slice(b"01wb");
        out[4..6].copy_from_slice(&PAYLOAD_LEN.to_le_bytes());
        out[6..8].copy_from_slice(&PAYLOAD_LEN.to_le_bytes());
        out[8..12].copy_from_slice(&[0x00, 0x01, 0x00, 0x01]);
        out[12..14].copy_from_slice(&(self.pred as i16).to_le_bytes());
        out[14] = self.index as u8;
        out[15] = 0;
        for (byte, pair) in out[16..].iter_mut().zip(pcm.as_chunks::<2>().0) {
            *byte = self.nibble(pair[0]) << 4 | self.nibble(pair[1]);
        }
    }

    fn nibble(&mut self, sample: i16) -> u8 {
        let mut step = STEP[self.index as usize];
        let mut diff = sample as i32 - self.pred;
        let mut code = 0u8;
        if diff < 0 {
            code = 8;
            diff = -diff;
        }
        let mut vpdiff = step >> 3;
        if diff >= step {
            code |= 4;
            diff -= step;
            vpdiff += step;
        }
        step >>= 1;
        if diff >= step {
            code |= 2;
            diff -= step;
            vpdiff += step;
        }
        step >>= 1;
        if diff >= step {
            code |= 1;
            vpdiff += step;
        }
        self.pred = (self.pred + if code & 8 != 0 { -vpdiff } else { vpdiff })
            .clamp(i16::MIN as i32, i16::MAX as i32);
        self.index = (self.index + INDEX_ADJ[(code & 7) as usize]).clamp(0, 88);
        code
    }
}

/// FEED (6004) payload for one frame: u32 handle at 0, the frame at 4, u32
/// frame byte count at 4504, zero padding.
pub fn feed_payload(handle: u32, frame: &Frame) -> Vec<u8> {
    let mut p = vec![0u8; FEED_LEN];
    p[0..4].copy_from_slice(&handle.to_le_bytes());
    p[4..4 + FRAME_LEN].copy_from_slice(frame);
    p[4504..4508].copy_from_slice(&(FRAME_LEN as u32).to_le_bytes());
    p
}

/// Streaming linear resampler to [`OUT_RATE`]. No low-pass filter: for voice
/// the aliasing from 22.05 -> 16 kHz is quiet, and it costs ~one multiply per
/// output sample on a core without NEON.
pub struct Resampler {
    step: f32, // input samples per output sample
    pos: f32,  // output position between `prev` and the next input, in [0, 1)
    prev: i16,
}

impl Resampler {
    pub fn new(in_rate: u32) -> Self {
        Self {
            step: in_rate as f32 / OUT_RATE as f32,
            pos: 0.0,
            prev: 0,
        }
    }

    /// Change the input rate; the stream stays continuous.
    pub fn set_rate(&mut self, in_rate: u32) {
        self.step = in_rate as f32 / OUT_RATE as f32;
    }

    pub fn push(&mut self, input: &[i16], out: &mut Vec<i16>) {
        if self.step == 1.0 {
            out.extend_from_slice(input);
            return;
        }
        for &s in input {
            while self.pos < 1.0 {
                let v = self.prev as f32 + (s as f32 - self.prev as f32) * self.pos;
                out.push(v as i16);
                self.pos += self.step;
            }
            self.pos -= 1.0;
            self.prev = s;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Reference decoder: standard IMA, high nibble first, start state from
    /// the frame header.
    fn decode(frame: &Frame) -> Vec<i16> {
        let mut pred = i16::from_le_bytes([frame[12], frame[13]]) as i32;
        let mut index = frame[14] as i32;
        let mut out = Vec::new();
        for b in &frame[16..] {
            for code in [b >> 4, b & 15] {
                let step = STEP[index as usize];
                let mut vp = step >> 3;
                if code & 4 != 0 {
                    vp += step;
                }
                if code & 2 != 0 {
                    vp += step >> 1;
                }
                if code & 1 != 0 {
                    vp += step >> 2;
                }
                pred = (pred + if code & 8 != 0 { -vp } else { vp }).clamp(-32768, 32767);
                index = (index + INDEX_ADJ[(code & 7) as usize]).clamp(0, 88);
                out.push(pred as i16);
            }
        }
        out
    }

    fn sine(n: usize, rate: f32, hz: f32) -> Vec<i16> {
        (0..n)
            .map(|i| (12000.0 * (std::f32::consts::TAU * hz * i as f32 / rate).sin()) as i16)
            .collect()
    }

    #[test]
    fn round_trip_sine() {
        let mut enc = Encoder::default();
        let pcm = sine(BLOCK_SAMPLES * 3, 16000.0, 440.0);
        let mut err = 0i64;
        let mut n = 0i64;
        for (i, blk) in pcm.chunks(BLOCK_SAMPLES).enumerate() {
            let mut f = [0u8; FRAME_LEN];
            enc.encode_block(blk, &mut f);
            let dec = decode(&f);
            assert_eq!(dec.len(), BLOCK_SAMPLES);
            if i > 0 {
                // skip block 0: the step index is still adapting from 0
                for (a, b) in blk.iter().zip(&dec) {
                    err += (*a as i64 - *b as i64).abs();
                    n += 1;
                }
            }
        }
        assert!(err / n < 200, "mean abs error {}", err / n);
    }

    #[test]
    fn frame_layout() {
        let mut enc = Encoder::default();
        let pcm = sine(BLOCK_SAMPLES, 16000.0, 1000.0);
        let mut f = [0xAAu8; FRAME_LEN];
        enc.encode_block(&pcm, &mut f);
        assert_eq!(&f[0..4], b"01wb");
        assert_eq!(u16::from_le_bytes([f[4], f[5]]), 520);
        assert_eq!(u16::from_le_bytes([f[6], f[7]]), 520);
        assert_eq!(&f[8..12], &[0, 1, 0, 1]);
        assert_eq!(i16::from_le_bytes([f[12], f[13]]), 0); // state before block 0
        assert_eq!(f[14], 0);
        assert_eq!(f[15], 0);
        assert_eq!(f.len(), 8 + 520);
        // Second block starts from the state the first ended in.
        let first = decode(&f);
        enc.encode_block(&pcm, &mut f);
        assert_eq!(i16::from_le_bytes([f[12], f[13]]), *first.last().unwrap());
        assert!(f[14] > 0 && f[14] <= 88);
    }

    #[test]
    fn high_nibble_first() {
        // First sample far above the predictor 0 -> positive code in the
        // high nibble; second equal-ish to it adds a small code in the low.
        let mut pcm = vec![0i16; BLOCK_SAMPLES];
        pcm[0] = 30000;
        let mut f = [0u8; FRAME_LEN];
        Encoder::default().encode_block(&pcm, &mut f);
        assert_eq!(f[16] >> 4, 7); // 3 magnitude bits all set, sign clear
    }

    #[test]
    fn feed_layout() {
        let mut f = [0u8; FRAME_LEN];
        f[0] = b'0';
        f[527] = 9;
        let p = feed_payload(0x01020304, &f);
        assert_eq!(p.len(), 4508);
        assert_eq!(&p[0..4], &[4, 3, 2, 1]);
        assert_eq!(&p[4..4 + 528], &f[..]);
        assert_eq!(u32::from_le_bytes(p[4504..4508].try_into().unwrap()), 528);
        assert!(p[532..4504].iter().all(|&b| b == 0));
    }

    #[test]
    fn resample_lengths() {
        for (rate, expect) in [
            (22050u32, 16000i32),
            (44100, 16000),
            (8000, 16000),
            (16000, 16000),
        ] {
            let mut r = Resampler::new(rate);
            let mut out = Vec::new();
            let input = sine(rate as usize, rate as f32, 300.0);
            for c in input.chunks(1024) {
                r.push(c, &mut out);
            }
            assert!(
                (out.len() as i32 - expect).abs() <= 2,
                "{rate}: {}",
                out.len()
            );
        }
    }

    #[test]
    fn resample_keeps_tone() {
        let mut r = Resampler::new(22050);
        let mut out = Vec::new();
        r.push(&sine(22050, 22050.0, 300.0), &mut out);
        // The stream starts one input sample late (prev = 0).
        let want: Vec<i16> = (0..16000)
            .map(|i| {
                let t = i as f32 / 16000.0 - 1.0 / 22050.0;
                (12000.0 * (std::f32::consts::TAU * 300.0 * t).sin()) as i16
            })
            .collect();
        let err: i64 = out
            .iter()
            .zip(&want)
            .skip(10)
            .map(|(a, b)| (*a as i64 - *b as i64).abs())
            .sum::<i64>()
            / 15000;
        assert!(err < 400, "mean abs error {err}");
    }
}
