//! The detection boxes in the main stream's frame headers
//! ([`Frame::ai`](super::streambuf::Frame::ai)): turned into [`Tracked`]
//! objects while the stream runs, and printed by `ringer ai-boxes` to compare
//! them with the bus's 8011 broadcasts. The stream doesn't log them: they
//! change several times a second, and what they do to a detection is in the
//! logged messages to Protect.

use super::ai_metadata::{AiDetection, AiMetadata, AiObject};
use super::streambuf::{Frame, Reader};
use crate::camera::{BBox, ObjectType, Tracked};
use crate::clock::now_ms;
use anyhow::Result;
use std::time::{Duration, Instant};

/// Print the main stream's detection boxes, one line per change. Reads the
/// camera's stream buffer directly: Protect needn't be connected.
#[derive(clap::Args, Debug, Clone)]
pub struct AiBoxesArgs {
    /// How long to watch, in seconds.
    #[arg(default_value_t = 60)]
    pub secs: u64,
}

/// The last boxes seen, to report only changes.
#[derive(Default)]
struct Boxes {
    last: Vec<AiDetection>,
}

impl Boxes {
    /// This frame's boxes in the AI frame's pixels, or None when they are the
    /// last ones.
    fn changed(&mut self, ai: &AiMetadata) -> Option<String> {
        if ai.detections == self.last {
            return None;
        }
        self.last.clone_from(&ai.detections);
        let boxes: Vec<String> = ai
            .detections
            .iter()
            .map(|d| {
                format!(
                    "{:?} {},{}-{},{} score={} class={} flag={}",
                    d.object, d.x1, d.y1, d.x2, d.y2, d.score, d.class, d.flag
                )
            })
            .collect();
        Some(format!("[{}]", boxes.join("; ")))
    }

    fn line(&mut self, frame: &Frame) -> Option<String> {
        let ai = frame.ai.as_ref()?;
        let boxes = self.changed(ai)?;
        Some(format!(
            "AI boxes {boxes} size={}x{} seq={} ai_us={} pts_us={}",
            ai.width, ai.height, ai.seq, ai.timestamp_us, frame.pts
        ))
    }
}

/// The objects Protect has a type for, their boxes normalised to 0..1.
pub fn tracked(ai: &AiMetadata) -> Vec<Tracked> {
    ai.detections
        .iter()
        .filter_map(|d| {
            let object = match d.object {
                AiObject::Person => ObjectType::Person,
                AiObject::Vehicle => ObjectType::Vehicle,
                AiObject::Animal => ObjectType::Animal,
                AiObject::Package => ObjectType::Package,
                AiObject::Face | AiObject::Other => return None,
            };
            Some(Tracked {
                object,
                bbox: BBox::from_corners([d.x1, d.y1, d.x2, d.y2], ai.width, ai.height)?,
                score: u32::from(d.score).min(100),
            })
        })
        .collect()
}

/// `ringer ai-boxes`: each line starts with the wall clock in ms. The last
/// one counts the frames read and those that carried AI metadata.
pub fn cli(args: AiBoxesArgs) -> Result<()> {
    let mut reader = Reader::open(0, 0)?;
    let mut boxes = Boxes::default();
    let (mut frames, mut with_ai) = (0u64, 0u64);
    let deadline = Instant::now() + Duration::from_secs(args.secs);
    while Instant::now() < deadline {
        let Some(frame) = reader.next_frame_timeout(Duration::from_secs(1))? else {
            continue;
        };
        frames += 1;
        with_ai += u64::from(frame.ai.is_some());
        if let Some(line) = boxes.line(&frame) {
            println!("{} {line}", now_ms());
        }
    }
    println!("{} done frames={frames} with_ai={with_ai}", now_ms());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tracked_objects_are_normalised_and_typed() {
        let d = |object, x1, y1, x2, y2| AiDetection {
            object,
            x1,
            y1,
            x2,
            y2,
            score: 96,
            class: 1,
            flag: 0,
        };
        let mut meta = AiMetadata {
            timestamp_us: 0,
            seq: 0,
            width: 400,
            height: 200,
            detections: vec![
                d(AiObject::Person, 100, 50, 200, 250),
                d(AiObject::Face, 100, 50, 200, 150),
                d(AiObject::Vehicle, 10, 10, 10, 20),
            ],
        };
        assert_eq!(
            tracked(&meta),
            vec![Tracked {
                object: ObjectType::Person,
                bbox: BBox {
                    x: 0.25,
                    y: 0.25,
                    w: 0.25,
                    h: 0.75
                },
                score: 96
            }]
        );
        meta.width = 0;
        assert!(tracked(&meta).is_empty());
    }

    #[test]
    fn boxes_are_reported_when_they_change() {
        let person = AiDetection {
            object: AiObject::Person,
            x1: 191,
            y1: 60,
            x2: 427,
            y2: 364,
            score: 96,
            class: 1,
            flag: 0,
        };
        let meta = |detections: &[AiDetection]| AiMetadata {
            timestamp_us: 0,
            seq: 0,
            width: 544,
            height: 416,
            detections: detections.to_vec(),
        };
        let mut b = Boxes::default();
        assert_eq!(b.changed(&meta(&[])), None);
        let one = meta(&[person]);
        assert_eq!(
            b.changed(&one).as_deref(),
            Some("[Person 191,60-427,364 score=96 class=1 flag=0]")
        );
        assert_eq!(b.changed(&one), None);
        assert_eq!(b.changed(&meta(&[])).as_deref(), Some("[]"));
    }
}
