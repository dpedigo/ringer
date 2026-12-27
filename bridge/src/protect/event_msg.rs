//! The messages a detection sends Protect: motion, and an object's track from
//! enter to leave, in the shape real G4 cameras send them.
//!
//! Event clock fields use the video stream clock (`clockStream`: the last
//! onClockSync stream time plus the wall time since).

use super::msg::{envelope, merge};
use crate::camera::{BBox, ObjectType};
use crate::clock::{now_ms, START};
use crate::media::xflv;
use serde_json::{json, Map, Value};
use std::time::Duration;
use tokio::time::Instant;

/// The least time between two pictures of one object.
const PICTURE_EVERY: Duration = Duration::from_secs(2);

/// Clock fields every camera event carries, on the video stream clock.
fn clock_fields() -> Map<String, Value> {
    let up = xflv::stream_clock_ms().unwrap_or_else(|| {
        START
            .get_or_init(std::time::Instant::now)
            .elapsed()
            .as_millis() as u64
    });
    let mut p = Map::new();
    merge(
        &mut p,
        json!({
            "clockMonotonic": up, "clockStream": up, "clockStreamRate": 1000, "clockWall": now_ms(),
        }),
    );
    p
}

/// EventSmartMotion (Protect 7.x ignores the older EventAnalytics). Seen on
/// Protect 7.4.114: it takes these fields and then asks for the motion
/// snapshots.
/// edge: "start" | "unknown" (level update, eventId 2^64-1) | "stop";
/// levels are `{"1": n}`.
pub fn motion_msg(edge: &str, event_id: u64, level: Option<u32>) -> Value {
    let mut p = clock_fields();
    merge(
        &mut p,
        json!({
            "clockBestMonotonic": 0, "clockBestWall": 0,
            "edgeType": edge, "eventId": event_id, "eventType": "motion",
            "motionHeatmap": "", "motionHeatmapHeight": 0, "motionHeatmapWidth": 0,
            "motionRawHeatmapNPZ": "", "motionSnapshot": "",
            "motionSnapshotFullFoV": "", "motionSnapshotFullFoVHeight": 0,
            "motionSnapshotFullFoVWidth": 0, "motionSnapshotHeight": 0, "motionSnapshotWidth": 0,
        }),
    );
    if let Some(l) = level {
        p.insert("levels".into(), json!({ "1": l }));
    }
    envelope("EventSmartMotion", 0, Value::Object(p))
}

/// Convert a normalised (0..1) camera box to Protect's 0-1000 scale.
pub fn protect_box(b: BBox) -> [u32; 4] {
    let scale = |v: f32| (v.clamp(0.0, 1.0) * 1000.0).round() as u32;
    let x = scale(b.x);
    let y = scale(b.y);
    let w = scale(b.w).min(1000 - x);
    let h = scale(b.h).min(1000 - y);
    [x, y, w, h]
}

/// The largest box of `obj` in `boxes` on Protect's 0-1000 scale.
pub fn largest_box(boxes: &[(ObjectType, BBox)], obj: ObjectType) -> Option<[u32; 4]> {
    boxes
        .iter()
        .filter(|(k, _)| *k == obj)
        .max_by(|(_, a), (_, b)| a.area().total_cmp(&b.area()))
        .map(|(_, b)| protect_box(*b))
}

/// A typical box for an object type, in the middle of the lower half: for a
/// detection the camera gives no box for.
pub fn typical_box(obj: ObjectType) -> BBox {
    let (w, h) = match obj {
        ObjectType::Person => (0.09, 0.3),
        ObjectType::Vehicle => (0.26, 0.17),
        ObjectType::Animal => (0.13, 0.11),
        ObjectType::Package => (0.16, 0.12),
    };
    let (x, y) = ((1.0 - w) / 2.0, 0.65 - h / 2.0);
    BBox { x, y, w, h }
}

/// A box on Protect's 0-1000 scale and the detector's score for it.
pub type Place = ([u32; 4], u32);

fn typical_place(obj: ObjectType) -> Place {
    (protect_box(typical_box(obj)), SMART_CONFIDENCE)
}

/// One object in the frame as EventSmartDetect
/// messages (enter, moving, leave), in the shape real G4 cameras send.
pub struct SmartTrack {
    obj: ObjectType,
    pub tracker: u64,
    first_shown: u64,
    pub best: Best,
    /// The detector's score for the last box.
    score: u32,
    /// When the camera was last asked for a picture of it.
    pub pictured: Option<Instant>,
}

/// A track's best box so far.
#[derive(Debug, Clone, PartialEq)]
pub struct Best {
    pub coord: [u32; 4],
    score: u32,
    /// The clockMonotonic and clockWall it was seen at.
    mono: Value,
    wall: Value,
}

impl Best {
    fn now(coord: [u32; 4], score: u32) -> Best {
        let mut clock = clock_fields();
        Best {
            coord,
            score,
            mono: clock["clockMonotonic"].take(),
            wall: clock["clockWall"].take(),
        }
    }
}

/// The score when the camera gives none.
pub const SMART_CONFIDENCE: u32 = 85;

impl SmartTrack {
    pub fn new(obj: ObjectType, tracker: u64) -> Self {
        let (coord, score) = typical_place(obj);
        SmartTrack {
            obj,
            tracker,
            first_shown: now_ms(),
            best: Best::now(coord, score),
            score,
            pictured: None,
        }
    }

    /// The object is at `place`, or somewhere the camera doesn't say.
    fn seen(&mut self, place: Option<Place>) -> [u32; 4] {
        let (coord, score) = place.unwrap_or_else(|| typical_place(self.obj));
        self.score = score;
        self.best = Best::now(coord, score);
        coord
    }

    fn base(
        &self,
        edge: &str,
        event_id: u64,
        objects: Value,
        descriptors: Value,
    ) -> Map<String, Value> {
        let mut p = clock_fields();
        merge(
            &mut p,
            json!({
                "descriptors": descriptors, "displayTimeoutMSec": 400, "edgeType": edge,
                "eventId": event_id, "objectTypes": objects,
                "smartDetectSnapshotFullFoV": "", "smartDetectSnapshotFullFoVHeight": 0,
                "smartDetectSnapshotFullFoVWidth": 0, "smartDetectSnapshots": [],
                "zonesStatus": { "1": { "level": self.score, "status": edge } },
            }),
        );
        p
    }

    fn descriptor(&self, coord: [u32; 4]) -> Value {
        json!({
            "attributes": null, "boxColor": "red", "confidenceLevel": self.score,
            "coord": coord, "coord3d": [-1, -1], "firstShownTimeMs": self.first_shown,
            "idleSinceTimeMs": 0, "intelligenceZones": [], "lines": [], "loiterZones": [],
            "name": "", "objectType": self.obj.name(), "secondLensZones": [], "stationary": false,
            "tag": "", "trackerID": self.tracker, "zones": [1],
        })
    }

    /// Whether to take a (new) picture of it at `coord`: until there is one
    /// (`kept`, its box), then whenever it's clearly larger than in that one.
    pub fn wants_picture(&mut self, coord: [u32; 4], kept: Option<[u32; 4]>, now: Instant) -> bool {
        let area = |c: [u32; 4]| c[2] * c[3];
        let wants = self
            .pictured
            .is_none_or(|at| now.duration_since(at) >= PICTURE_EVERY)
            && kept.is_none_or(|last| area(coord) * 10 >= area(last) * 13);
        if wants {
            self.pictured = Some(now);
        }
        wants
    }

    /// "enter" or "moving".
    pub fn moving(&mut self, edge: &str, event_id: u64, place: Option<Place>) -> Value {
        let coord = self.seen(place);
        let desc = self.descriptor(coord);
        let p = self.base(edge, event_id, json!([self.obj.name()]), json!([desc]));
        envelope("EventSmartDetect", 0, Value::Object(p))
    }

    /// A package seen in zone 1: ONE EventSmartDetect, edgeType packageDetected,
    /// with the descriptor and the leave message's snapshot fields; Protect
    /// then asks for the package snapshots.
    pub fn package(&mut self, event_id: u64, place: Option<Place>) -> Value {
        let coord = self.seen(place);
        let desc = json!([self.descriptor(coord)]);
        let mut m = self.leave(event_id);
        let p = m["payload"].as_object_mut().unwrap();
        p.insert("edgeType".into(), json!("packageDetected"));
        p.insert("objectTypes".into(), json!(["package"]));
        p.insert("descriptors".into(), desc);
        p.insert(
            "zonesStatus".into(),
            json!({ "1": { "level": self.score, "status": "packageDetected" } }),
        );
        m
    }

    /// The leave message carries `smartDetectSnapshots` and
    /// `trackerIDAttrMap`; without them Protect's filter chips don't list the
    /// detection.
    pub fn leave(&self, event_id: u64) -> Value {
        let mut p = self.base("leave", event_id, json!([]), json!([]));
        let Best {
            coord,
            score,
            mono,
            wall,
        } = &self.best;
        let [x, y, w, h] = *coord;
        let fh = (h * 215 / 100).min(1000);
        let fw = (fh * 9 / 16).min(1000);
        let fx = (x + w / 2).saturating_sub(fw / 2).min(1000 - fw);
        let fy = (y + h / 2).saturating_sub(fh / 2).min(1000 - fh);
        let t = self.tracker;
        merge(
            &mut p,
            json!({
                "smartDetectSnapshotFullFoV": format!("smartdetectsnap_zone_{t:08}_fullfov.jpg"),
                "smartDetectSnapshotFullFoVHeight": 360,
                "smartDetectSnapshotFullFoVWidth": 640,
                "smartDetectSnapshots": [{
                    "clockBestMonotonic": mono,
                    "clockBestWall": wall,
                    "confidenceLevel": score,
                    "coord": coord,
                    "framingRect": [fx, fy, fw, fh],
                    "reVerifyEligible": false,
                    "smartDetectSnapshot": format!("smartdetectsnap_zone_{t}{wall}.jpg"),
                    "smartDetectSnapshotHeight": 360,
                    "smartDetectSnapshotName": "",
                    "smartDetectSnapshotType": self.obj.name(),
                    "smartDetectSnapshotWidth": 360,
                    "trackerID": t,
                }],
                "trackerIDAttrMap": { t.to_string(): { "objectType": self.obj.name(), "zone": [1] } },
            }),
        );
        envelope("EventSmartDetect", 0, Value::Object(p))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_picture_is_retaken_only_when_much_larger() {
        let mut t = SmartTrack::new(ObjectType::Person, 1);
        let t0 = Instant::now();
        let at = |s| t0 + Duration::from_secs(s);
        let small = [0, 0, 100, 100];
        assert!(t.wants_picture(small, None, at(0)));
        assert!(!t.wants_picture(small, None, at(1)), "being taken");
        assert!(t.wants_picture(small, None, at(2)), "none was");
        let kept = Some(small);
        assert!(!t.wants_picture([0, 0, 200, 200], kept, at(3)), "too soon");
        assert!(!t.wants_picture([0, 0, 110, 100], kept, at(5)));
        assert!(!t.wants_picture([0, 0, 50, 50], kept, at(5)));
        assert!(t.wants_picture([0, 0, 130, 100], kept, at(5)));
    }

    #[test]
    fn real_boxes_scale_and_pick_the_largest() {
        let b = |x, y, w, h| BBox { x, y, w, h };
        let boxes = vec![
            (ObjectType::Person, b(0.1, 0.2, 0.3, 0.4)),
            (ObjectType::Person, b(0.5, 0.5, 0.1, 0.1)),
            (ObjectType::Vehicle, b(0.0, 0.0, 1.0, 1.0)),
        ];
        assert_eq!(
            largest_box(&boxes, ObjectType::Person),
            Some([100, 200, 300, 400])
        );
        assert_eq!(
            largest_box(&boxes, ObjectType::Vehicle),
            Some([0, 0, 1000, 1000])
        );
        assert_eq!(largest_box(&boxes, ObjectType::Animal), None);
    }
}
