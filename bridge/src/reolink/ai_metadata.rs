//! The AI metadata in the main stream's frame headers: decoding.
//!
//! Main-stream video frames (stream 0) carry an extra header between the
//! 24-byte frame header and the payload. On a keyframe its first 8 bytes are
//! `time()` (u32), the stream's resolution enum (u8), a flag byte and a packed
//! flags byte; non-keyframes have no 8-byte prefix. What follows is the AI
//! metadata blob built by `device`'s `FUN_000b3984`:
//!
//!   0xff, u16 total_len - 3, version 1,
//!   fixed fields (tag 0x0b, tag 0x08 + u64 pts, tag 0x02 + lengths,
//!   tag 0x04 + "lz4 "), then a standard LZ4 frame of `compressed_len` bytes
//!   at +30 (compressed_len at +28..30). The blob is zero-padded to 8 bytes.
//!
//! The LZ4 frame decompresses to nested TLV (tag u8, len u16 LE, value):
//! outer tags 1/2/3 are the raw/tracked/active groups, each with six inner
//! records (tags 1 person, 4 face, 2 vehicle, 3 animal, 3 other, 5 package).
//! An inner payload has tag 2 len 0 when there is no data, otherwise tag 1
//! (u64 AI timestamp us), tag 5 (u64 frame counter), tag 3 (u16 width, height)
//! and tag 4 (or tag 6 for `other`) box records: five u16 x1,y1,x2,y2,score,
//! then optionally u16 class and a flag byte. The active group's
//! records equal 8011's for the same AI frame (box, counter, timestamp; bench
//! camera and emulator), and the flag is 8011's state byte. It is 1 only now and
//! then while a person walks: `device` broadcasts 8011 on a 1 and clears it 5 s
//! after the last one. The group lists objects with flag 0 too, a person in view
//! after 8011 cleared among them.

use super::le;

const WRAPPER_LEN: usize = 30;
/// The most of the extended header that's read.
pub const MAX_LEN: usize = 4096;
const MAX_PLAINTEXT: usize = 16 * 1024;
const LZ4_MAGIC: u32 = 0x184d_2204;

fn tlv_next<'a>(buf: &'a [u8], pos: &mut usize) -> Option<(u8, &'a [u8])> {
    let start = *pos;
    if start.checked_add(3)? > buf.len() {
        return None;
    }
    let len = le::u16_at(buf, start + 1) as usize;
    let end = start.checked_add(3)?.checked_add(len)?;
    if end > buf.len() {
        return None;
    }
    *pos = end;
    Some((buf[start], &buf[start + 3..end]))
}

fn lz4_block(src: &[u8], out: &mut Vec<u8>, max: usize) -> Option<()> {
    let mut i = 0usize;
    while i < src.len() {
        let token = src[i];
        i += 1;
        let mut lit_len = (token >> 4) as usize;
        if lit_len == 15 {
            loop {
                let b = *src.get(i)?;
                i += 1;
                lit_len = lit_len.checked_add(b as usize)?;
                if b != 255 {
                    break;
                }
            }
        }
        if i.checked_add(lit_len)? > src.len() || out.len().checked_add(lit_len)? > max {
            return None;
        }
        out.extend_from_slice(&src[i..i + lit_len]);
        i += lit_len;
        if i == src.len() {
            break;
        }
        if i + 2 > src.len() {
            return None;
        }
        let offset = le::u16_at(src, i) as usize;
        i += 2;
        if offset == 0 || offset > out.len() {
            return None;
        }
        let mut match_len = (token & 0x0f) as usize + 4;
        if (token & 0x0f) == 15 {
            loop {
                let b = *src.get(i)?;
                i += 1;
                match_len = match_len.checked_add(b as usize)?;
                if b != 255 {
                    break;
                }
            }
        }
        if out.len().checked_add(match_len)? > max {
            return None;
        }
        let start = out.len() - offset;
        for k in 0..match_len {
            let b = out[start + k];
            out.push(b);
        }
    }
    Some(())
}

/// Decompress one standard LZ4 frame (magic 0x184D2204), bounded to `max`
/// bytes of output. The content/block checksums are skipped, not checked.
fn lz4_decompress(src: &[u8], max: usize) -> Option<Vec<u8>> {
    if src.len() < 7 || le::u32_at(src, 0) != LZ4_MAGIC {
        return None;
    }
    let flg = src[4];
    if flg >> 6 != 1 {
        return None;
    }
    let mut pos = 6usize;
    if flg & 0x08 != 0 {
        pos = pos.checked_add(8)?;
    }
    if flg & 0x01 != 0 {
        pos = pos.checked_add(4)?;
    }
    pos = pos.checked_add(1)?; // header checksum
    if pos > src.len() {
        return None;
    }
    let mut out = Vec::new();
    loop {
        if pos.checked_add(4)? > src.len() {
            return None;
        }
        let block = le::u32_at(src, pos);
        pos += 4;
        if block == 0 {
            break;
        }
        let uncompressed = block & 0x8000_0000 != 0;
        let len = (block & 0x7fff_ffff) as usize;
        let end = pos.checked_add(len)?;
        if end > src.len() {
            return None;
        }
        if uncompressed {
            if out.len().checked_add(len)? > max {
                return None;
            }
            out.extend_from_slice(&src[pos..end]);
        } else {
            lz4_block(&src[pos..end], &mut out, max)?;
        }
        pos = end;
        if flg & 0x10 != 0 {
            pos = pos.checked_add(4)?;
            if pos > src.len() {
                return None;
            }
        }
    }
    if flg & 0x04 != 0 && pos.checked_add(4)? > src.len() {
        return None;
    }
    Some(out)
}

fn parse_plaintext(plain: &[u8]) -> Option<AiMetadata> {
    let mut meta = AiMetadata {
        timestamp_us: 0,
        seq: 0,
        width: 0,
        height: 0,
        detections: Vec::new(),
    };
    let mut have_info = false;
    let mut pos = 0usize;
    while pos < plain.len() {
        let (tag, group) = tlv_next(plain, &mut pos)?;
        if !(1..=3).contains(&tag) {
            continue;
        }
        let active = tag == 3;
        let mut boxes = Vec::new();
        let mut inner_pos = 0usize;
        let mut animal_seen = false;
        while inner_pos < group.len() {
            let (inner_tag, inner) = tlv_next(group, &mut inner_pos)?;
            let object = match inner_tag {
                1 => AiObject::Person,
                4 => AiObject::Face,
                2 => AiObject::Vehicle,
                3 => {
                    if animal_seen {
                        AiObject::Other
                    } else {
                        animal_seen = true;
                        AiObject::Animal
                    }
                }
                5 => AiObject::Package,
                _ => continue,
            };
            let mut p = 0usize;
            while p < inner.len() {
                let (ptag, value) = tlv_next(inner, &mut p)?;
                match ptag {
                    1 if value.len() == 8 => {
                        meta.timestamp_us = le::u64_at(value, 0);
                        have_info = true;
                    }
                    5 if value.len() == 8 => {
                        meta.seq = le::u64_at(value, 0);
                        have_info = true;
                    }
                    3 if value.len() == 4 => {
                        meta.width = le::u16_at(value, 0);
                        meta.height = le::u16_at(value, 2);
                        have_info = true;
                    }
                    4 | 6 if value.len() >= 10 && active => boxes.push(AiDetection {
                        object,
                        x1: le::u16_at(value, 0),
                        y1: le::u16_at(value, 2),
                        x2: le::u16_at(value, 4),
                        y2: le::u16_at(value, 6),
                        score: le::u16_at(value, 8),
                        class: if value.len() >= 12 {
                            le::u16_at(value, 10)
                        } else {
                            0
                        },
                        flag: if value.len() >= 13 { value[12] } else { 0 },
                    }),
                    _ => {}
                }
            }
        }
        if active {
            meta.detections = boxes;
        }
    }
    (have_info || !meta.detections.is_empty()).then_some(meta)
}

/// Parse a video frame's extended header into [`AiMetadata`], if it has the
/// LZ4 TLV. Keyframes have an 8-byte `time()`/flags prefix before the blob.
pub fn parse(extra: &[u8], keyframe: bool) -> Option<AiMetadata> {
    let body = if keyframe { extra.get(8..)? } else { extra };
    if body.len() < WRAPPER_LEN || body[0] != 0xff || body[3] != 1 || &body[23..27] != b"lz4 " {
        return None;
    }
    let compressed_len = le::u16_at(body, 28) as usize;
    let end = WRAPPER_LEN.checked_add(compressed_len)?;
    if end > body.len() {
        return None;
    }
    let plain = lz4_decompress(&body[WRAPPER_LEN..end], MAX_PLAINTEXT)?;
    parse_plaintext(&plain)
}

/// The AI object types in the stream-buffer metadata. `device`'s type slots
/// are person, face, vehicle, dog/cat, other and package; the wire tags are
/// 1, 4, 2, 3 (twice, animal then other) and 5.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AiObject {
    Person,
    Face,
    Vehicle,
    Animal,
    Other,
    Package,
}

/// One box from the active (`tag 3`) AI group. Coordinates are in the AI
/// frame's own space, [`AiMetadata::width`] x [`AiMetadata::height`]
/// (544x416 on the bench camera), not the main video resolution.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AiDetection {
    pub object: AiObject,
    pub x1: u16,
    pub y1: u16,
    pub x2: u16,
    pub y2: u16,
    pub score: u16,
    /// Class/type field from the tracked record (0 when the record omits it).
    pub class: u16,
    /// 8011's state byte (0 when the record omits it). A 1 starts or extends
    /// 8011's detection by 5 s; a person in view mostly has 0.
    pub flag: u8,
}

/// Decoded main-stream AI metadata. `device` writes three groups (raw, tracked,
/// active); this exposes the active group, the same set the 8011 message's
/// boxes come from.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AiMetadata {
    /// AI frame timestamp, microseconds (tag 1 in each record).
    pub timestamp_us: u64,
    /// AI frame counter, incremented per frame (tag 5).
    pub seq: u64,
    /// AI detection frame width and height (tag 3).
    pub width: u16,
    pub height: u16,
    pub detections: Vec<AiDetection>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_real_keyframe_ai_header_without_boxes() {
        let extra = include_bytes!("../../tests/fixtures/streambuf-real-key-152.bin");
        let meta = parse(extra, true).expect("real keyframe metadata");
        assert_eq!(meta.timestamp_us, 16_748_132_295);
        assert_eq!(meta.seq, 167_370);
        assert_eq!((meta.width, meta.height), (544, 416));
        assert!(meta.detections.is_empty());
        assert_eq!(
            u32::from_le_bytes(extra[..4].try_into().unwrap()),
            1_797_777_560
        );
    }

    #[test]
    fn parses_minimal_nonkey_header_as_no_metadata() {
        let extra = include_bytes!("../../tests/fixtures/streambuf-real-nonkey-104.bin");
        assert!(parse(extra, false).is_none());
    }

    #[test]
    fn parses_emulated_person_and_vehicle_boxes() {
        let extra = include_bytes!("../../tests/fixtures/streambuf-emu-key-272.bin");
        let meta = parse(extra, true).expect("emulated keyframe metadata");
        assert_eq!(meta.timestamp_us, 200_420_669);
        assert_eq!(meta.seq, 68);
        assert_eq!((meta.width, meta.height), (544, 416));
        assert_eq!(meta.detections.len(), 2);
        assert_eq!(
            meta.detections[0],
            AiDetection {
                object: AiObject::Person,
                x1: 191,
                y1: 60,
                x2: 427,
                y2: 364,
                score: 96,
                class: 1,
                flag: 0,
            }
        );
        assert_eq!(
            meta.detections[1],
            AiDetection {
                object: AiObject::Vehicle,
                x1: 0,
                y1: 255,
                x2: 83,
                y2: 332,
                score: 54,
                class: 8,
                flag: 0,
            }
        );

        let extra = include_bytes!("../../tests/fixtures/streambuf-emu-key-192.bin");
        let meta = parse(extra, true).expect("emulated keyframe metadata");
        assert_eq!((meta.timestamp_us, meta.seq), (267_405_653, 94));
        assert_eq!(
            meta.detections,
            vec![AiDetection {
                object: AiObject::Person,
                x1: 45,
                y1: 60,
                x2: 278,
                y2: 365,
                score: 96,
                class: 1,
                flag: 0,
            }]
        );
    }
}
