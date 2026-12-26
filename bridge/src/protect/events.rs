//! Protect events: motion, smart detections, packages, rings and day/night,
//! in the shape real G4 cameras send them, and the live session they go to.
//!
//! Event clock fields use the video stream clock (`clockStream`: the last
//! onClockSync stream time plus the wall time since).
//!
//! A detection starts when the camera's detector reports one
//! ([`Event::Detect`]). While the main stream is read, the objects in its
//! pictures ([`Event::Track`]) then give it a new box and score every 400 ms,
//! and keep a person's detection open: the Reolink's detector drops a person
//! 5 s after its last trigger, still in view.
//!
//! Protect shows each detection's score and hides those under its confidence
//! setting.

use super::msg::{envelope, frame, merge};
use crate::camera::{BBox, Event, Tracked};
use crate::clock::{now_ms, START};
use crate::media::xflv;
use serde_json::{json, Map, Value};
use std::collections::{HashMap, HashSet, VecDeque};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use tokio::sync::{
    mpsc::{self, UnboundedReceiver},
    Notify,
};
use tokio_tungstenite::tungstenite::Message;

/// Clock fields every camera event carries, on the video stream clock.
fn clock_fields() -> Map<String, Value> {
    let up = xflv::stream_clock_ms()
        .unwrap_or_else(|| START.get_or_init(Instant::now).elapsed().as_millis() as u64);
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
fn protect_box(b: BBox) -> [u32; 4] {
    let scale = |v: f32| (v.clamp(0.0, 1.0) * 1000.0).round() as u32;
    let x = scale(b.x).min(1000);
    let y = scale(b.y).min(1000);
    let w = scale(b.w).min(1000 - x);
    let h = scale(b.h).min(1000 - y);
    [x, y, w, h]
}

/// The largest box of `obj` in `boxes` on Protect's 0-1000 scale.
fn largest_box(boxes: &[(&'static str, BBox)], obj: &str) -> Option<[u32; 4]> {
    boxes
        .iter()
        .filter(|(k, _)| *k == obj)
        .max_by(|(_, a), (_, b)| a.area().total_cmp(&b.area()))
        .map(|(_, b)| protect_box(*b))
}

/// Typical box (w, h) on the 0-1000 scale for an object type.
fn box_size(obj: &str) -> (u32, u32) {
    match obj {
        "vehicle" => (260, 170),
        "animal" => (130, 110),
        "package" => (160, 120),
        _ => (90, 300),
    }
}

/// One simulated object crossing the frame, as EventSmartDetect messages
/// (enter, moving every 400 ms, leave), in the shape real G4 cameras send.
struct SmartTrack {
    obj: String,
    tracker: u64,
    first_shown: u64,
    best: Option<Best>,
    /// The detector's score for the last box.
    score: u32,
    /// When the camera was last asked for a picture of it.
    pictured: Option<Instant>,
}

/// A track's best box so far.
#[derive(Debug, Clone, PartialEq)]
struct Best {
    coord: [u32; 4],
    score: u32,
    /// The clockMonotonic and clockWall it was seen at.
    mono: Value,
    wall: Value,
}

/// The score when the camera gives none.
const SMART_CONFIDENCE: u32 = 85;

impl SmartTrack {
    fn new(obj: &str, tracker: u64) -> Self {
        SmartTrack {
            obj: obj.to_string(),
            tracker,
            first_shown: now_ms(),
            best: None,
            score: SMART_CONFIDENCE,
            pictured: None,
        }
    }

    fn coord(&self, progress: f32) -> [u32; 4] {
        let (w, h) = box_size(&self.obj);
        let x = 50 + (progress.clamp(0.0, 1.0) * (1000 - w - 100) as f32) as u32;
        let y = (650 - h / 2).min(1000 - h);
        [x, y, w, h]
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
            "name": "", "objectType": self.obj, "secondLensZones": [], "stationary": false,
            "tag": "", "trackerID": self.tracker, "zones": [1],
        })
    }

    /// Remember `coord` as the best box, seen at the clock in `p`.
    fn set_best(&mut self, coord: [u32; 4], p: &Map<String, Value>) {
        self.best = Some(Best {
            coord,
            score: self.score,
            mono: p["clockMonotonic"].clone(),
            wall: p["clockWall"].clone(),
        });
    }

    /// Whether to take a (new) picture of it at `coord`: until there is one
    /// (`kept`, its box), then whenever it's clearly larger than in that one.
    fn wants_picture(&mut self, coord: [u32; 4], kept: Option<[u32; 4]>, now: Instant) -> bool {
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

    /// "enter" or "moving", with the camera's real box when it has one (`real`,
    /// Protect's 0-1000 scale), else a simulated one at progress 0..1 across
    /// the frame.
    fn moving(
        &mut self,
        edge: &str,
        event_id: u64,
        progress: f32,
        real: Option<[u32; 4]>,
    ) -> Value {
        let coord = real.unwrap_or_else(|| self.coord(progress));
        let desc = self.descriptor(coord);
        let p = self.base(edge, event_id, json!([self.obj]), json!([desc]));
        if self.best.is_none() || real.is_some() || (progress - 0.5).abs() < 0.05 {
            self.set_best(coord, &p);
        }
        envelope("EventSmartDetect", 0, Value::Object(p))
    }

    /// A package seen in zone 1: ONE EventSmartDetect, edgeType packageDetected,
    /// with the descriptor and the leave message's snapshot fields; Protect
    /// then asks for the package snapshots. `real` as in [`SmartTrack::moving`].
    fn package(&mut self, event_id: u64, real: Option<[u32; 4]>) -> Value {
        let coord = real.unwrap_or_else(|| self.coord(0.5)); // parcel lower middle
        self.set_best(coord, &clock_fields());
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

    /// The best box and when it was seen; a default box now if none yet.
    fn best_or_default(&self) -> Best {
        self.best.clone().unwrap_or_else(|| {
            let c = clock_fields();
            Best {
                coord: [450, 500, 90, 300],
                score: SMART_CONFIDENCE,
                mono: c["clockMonotonic"].clone(),
                wall: c["clockWall"].clone(),
            }
        })
    }

    /// The leave message carries `smartDetectSnapshots` and
    /// `trackerIDAttrMap`; without them Protect's filter chips don't list the
    /// detection.
    fn leave(&self, event_id: u64) -> Value {
        let mut p = self.base("leave", event_id, json!([]), json!([]));
        let Best {
            coord,
            score,
            mono,
            wall,
        } = self.best_or_default();
        let [x, y, w, h] = coord;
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
                    "smartDetectSnapshotType": self.obj,
                    "smartDetectSnapshotWidth": 360,
                    "trackerID": t,
                }],
                "trackerIDAttrMap": { t.to_string(): { "objectType": self.obj, "zone": [1] } },
            }),
        );
        envelope("EventSmartDetect", 0, Value::Object(p))
    }
}

const DURATION_MS: u64 = 6000;

/// The least time between two pictures of one object.
const PICTURE_EVERY: Duration = Duration::from_secs(2);

/// A picture to take of a track, and its box when it was asked for.
#[derive(Debug, Clone)]
pub struct Want {
    tracker: u64,
    best: Best,
}

/// What a detection's thumbnails are cut from.
#[derive(Debug, Clone, PartialEq)]
pub struct Thumbnail {
    /// The picture kept of it; None = take one now.
    pub jpeg: Option<Arc<Vec<u8>>>,
    /// Its best box: the one in the picture, if there is one.
    pub coord: [u32; 4],
}

/// How many ended detections' thumbnails are kept: as many as can end at once.
const LEFT_MAX: usize = 4;

/// The pictures of the tracks in view, at most one per object type, and of the
/// last [`LEFT_MAX`] that left.
#[derive(Default)]
struct Pictures {
    /// Not taken yet.
    wanted: Vec<Want>,
    /// The trackers in view that a picture was wanted of.
    open: HashSet<u64>,
    /// By tracker: the last picture and the track's box in it.
    tracks: HashMap<u64, (Arc<Vec<u8>>, Best)>,
    /// The tracks that left, the last one last, until the next motion starts;
    /// with the file names in their leave messages.
    left: VecDeque<([Value; 2], Thumbnail)>,
}

/// The live session's outbound queue. Control messages (replies, pongs,
/// close) are kept; camera events have their own bounded queue and are
/// dropped (with a counter) when it fills, so a controller that stops reading
/// can't grow the bridge's memory.
#[derive(Clone)]
pub struct SessionTx {
    events: mpsc::Sender<Message>,
    control: mpsc::Sender<Message>,
    dropped: Arc<AtomicU64>,
}

impl SessionTx {
    pub fn new(events: mpsc::Sender<Message>, control: mpsc::Sender<Message>) -> Self {
        SessionTx {
            events,
            control,
            dropped: Arc::new(AtomicU64::new(0)),
        }
    }

    /// Queue a camera event; false if the session is gone. When the queue is
    /// full the event is dropped and counted.
    pub fn send_event(&self, m: Message) -> bool {
        match self.events.try_send(m) {
            Ok(()) => true,
            Err(mpsc::error::TrySendError::Full(_)) => {
                let n = self.dropped.fetch_add(1, Ordering::Relaxed) + 1;
                if n == 1 || n.is_multiple_of(100) {
                    tracing::warn!(
                        dropped = n,
                        "controller not reading: dropping camera events"
                    );
                }
                true
            }
            Err(mpsc::error::TrySendError::Closed(_)) => false,
        }
    }

    /// Queue a control message; false if the session is gone or its bounded
    /// queue is full.
    pub fn send_control(&self, m: Message) -> bool {
        self.control.try_send(m).is_ok()
    }

    pub fn dropped(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }

    #[cfg(test)]
    pub fn test_pair(capacity: usize) -> (Self, mpsc::Receiver<Message>) {
        let (tx, rx) = mpsc::channel(capacity);
        (SessionTx::new(tx.clone(), tx), rx)
    }
}

/// Where the camera's events go: the live Protect session, when there is
/// one, with the ids and state that outlive a session. Clones share it.
#[derive(Clone)]
pub struct Events(Arc<Inner>);

struct Inner {
    /// Presenting as a doorbell: rings count.
    doorbell: bool,
    /// Smart-detect object types advertised to Protect.
    objects: Vec<&'static str>,
    /// Sender of the live session (None while disconnected).
    session: Mutex<Option<SessionTx>>,
    // Event ids: motion +1 per start/stop; smart +1 per message (real cameras).
    motion_id: AtomicU64,
    smart_id: AtomicU64,
    tracker: AtomicU64,
    /// Best box (0-1000 scale) of the last detection, for cropping its thumbnail.
    last_box: Mutex<Option<[u32; 4]>>,
    pictures: Mutex<Pictures>,
    /// `pictures.wanted` has a new one (`snapshot::keep_pictures`).
    picture_wanted: Notify,
    /// Last day/night state the camera reported (true = night); None until then.
    scene: Mutex<Option<bool>>,
}

fn next(id: &AtomicU64) -> u64 {
    id.fetch_add(1, Ordering::SeqCst) + 1
}

impl Events {
    pub fn new(doorbell: bool, objects: Vec<&'static str>) -> Self {
        Events(Arc::new(Inner {
            doorbell,
            objects,
            session: Mutex::new(None),
            motion_id: AtomicU64::new(0),
            smart_id: AtomicU64::new(0),
            tracker: AtomicU64::new(0),
            last_box: Mutex::new(None),
            pictures: Mutex::default(),
            picture_wanted: Notify::new(),
            scene: Mutex::new(None),
        }))
    }

    pub fn doorbell(&self) -> bool {
        self.0.doorbell
    }

    fn supports(&self, obj: &str) -> bool {
        self.0.objects.contains(&obj)
    }

    /// The live session's sender, or None when it ends.
    pub fn set_session(&self, tx: Option<SessionTx>) {
        let connected = tx.is_some();
        *self.0.session.lock().unwrap() = tx;
        // A new session doesn't know whether it's dark: tell it what we last saw.
        if connected {
            if let Some(night) = *self.0.scene.lock().unwrap() {
                self.send_scene(night);
            }
        }
    }

    pub fn connected(&self) -> bool {
        self.0.session.lock().unwrap().is_some()
    }

    /// Best box of the last detection (0-1000 scale).
    pub fn last_box(&self) -> Option<[u32; 4]> {
        *self.0.last_box.lock().unwrap()
    }

    /// Wait for pictures to take, for `snapshot::keep_pictures`: all of them,
    /// as one snapshot shows every object in view.
    pub async fn wanted(&self) -> Vec<Want> {
        loop {
            let wanted = std::mem::take(&mut self.0.pictures.lock().unwrap().wanted);
            if !wanted.is_empty() {
                return wanted;
            }
            self.0.picture_wanted.notified().await;
        }
    }

    /// Ask for a picture of `t`, now at its best box, if it needs one.
    fn want_picture(&self, t: &mut SmartTrack, now: Instant) {
        let Some(best) = t.best.clone().filter(|_| self.connected()) else {
            return;
        };
        let mut pictures = self.0.pictures.lock().unwrap();
        let kept = pictures.tracks.get(&t.tracker).map(|(_, b)| b.coord);
        if t.wants_picture(best.coord, kept, now) {
            pictures.wanted.retain(|w| w.tracker != t.tracker);
            pictures.wanted.push(Want {
                tracker: t.tracker,
                best,
            });
            pictures.open.insert(t.tracker);
            self.0.picture_wanted.notify_one();
        }
    }

    /// Keep the picture taken for `wanted`, for those still in view.
    pub fn keep(&self, wanted: Vec<Want>, jpeg: Vec<u8>) {
        let jpeg = Arc::new(jpeg);
        let mut pictures = self.0.pictures.lock().unwrap();
        for Want { tracker, best } in wanted {
            if pictures.open.contains(&tracker) {
                tracing::debug!(tracker, len = jpeg.len(), coord = ?best.coord, "kept a picture of the detection");
                pictures.tracks.insert(tracker, (jpeg.clone(), best));
            }
        }
    }

    /// The thumbnail of the detection whose leave message named `filename`,
    /// else of the last one that ended. None once the next motion starts.
    /// Protect 7.4.114 repeats the name in its request for a detection's
    /// snapshots, and leaves it empty for a motion's.
    pub fn thumbnail(&self, filename: &str) -> Option<Thumbnail> {
        let pictures = self.0.pictures.lock().unwrap();
        let named = pictures
            .left
            .iter()
            .find(|(names, _)| names.iter().any(|n| n == filename));
        named.or(pictures.left.back()).map(|(_, t)| t.clone())
    }

    /// What starts now isn't about the detections that ended.
    fn drop_pictures(&self) {
        self.0.pictures.lock().unwrap().left.clear();
    }

    /// Remember `coord` (if any) for the next thumbnail crop.
    fn remember_box(&self, coord: Option<[u32; 4]>) {
        if let Some(coord) = coord {
            *self.0.last_box.lock().unwrap() = Some(coord);
        }
    }

    fn send(&self, v: Value) -> bool {
        match &*self.0.session.lock().unwrap() {
            Some(tx) => tx.send_event(frame(&v)),
            None => false,
        }
    }

    fn motion_id(&self) -> u64 {
        next(&self.0.motion_id)
    }

    fn smart_id(&self) -> u64 {
        next(&self.0.smart_id)
    }

    fn track(&self, obj: &str) -> SmartTrack {
        SmartTrack::new(obj, next(&self.0.tracker))
    }

    /// Send `t`'s "enter" or "moving" at `place`, and ask for a picture of it
    /// when the pictures say where it is (`pictures`).
    fn send_track(
        &self,
        t: &mut SmartTrack,
        edge: &str,
        place: Option<([u32; 4], u32)>,
        pictures: bool,
        now: Instant,
    ) {
        if let Some((coord, score)) = place {
            t.score = score;
            self.remember_box(Some(coord));
        }
        self.send(t.moving(edge, self.smart_id(), 0.5, place.map(|(c, _)| c)));
        if pictures && place.is_some() {
            self.want_picture(t, now);
        }
    }

    /// The track's leave message. Its thumbnail is the picture kept of it, with
    /// the box in that as the best one; without a picture it's a live one, cut
    /// at the last box.
    fn leave(&self, t: &mut SmartTrack) -> bool {
        let m = {
            let mut pictures = self.0.pictures.lock().unwrap();
            pictures.wanted.retain(|w| w.tracker != t.tracker);
            pictures.open.remove(&t.tracker);
            let jpeg = pictures.tracks.remove(&t.tracker).map(|(jpeg, best)| {
                t.best = Some(best);
                jpeg
            });
            let coord = t.best_or_default().coord;
            let m = t.leave(self.smart_id());
            let p = &m["payload"];
            let names = [
                p["smartDetectSnapshots"][0]["smartDetectSnapshot"].clone(),
                p["smartDetectSnapshotFullFoV"].clone(),
            ];
            if pictures.left.len() == LEFT_MAX {
                pictures.left.pop_front();
            }
            pictures.left.push_back((names, Thumbnail { jpeg, coord }));
            m
        };
        self.remember_box(Some(t.best_or_default().coord));
        self.send(m)
    }

    /// One detection as a real camera reports it: motion start, then (for an
    /// object) enter / moving every 400 ms / leave, or one packageDetected;
    /// motion stop. `obj` None = plain motion.
    pub async fn fire(&self, obj: Option<String>) -> bool {
        let obj = match obj {
            Some(o) if !self.supports(&o) => {
                tracing::warn!(
                    object = %o,
                    "ignoring smart-detect event for an unadvertised type"
                );
                None
            }
            other => other,
        };
        self.drop_pictures();
        let mid = self.motion_id();
        tracing::info!(motion_id = mid, object = ?obj, "-> EVENT motion start");
        if !self.send(motion_msg("start", mid, Some(80))) {
            return false;
        }
        match obj.as_deref() {
            Some("package") => {
                let mut t = self.track("package");
                tracing::info!(tracker = t.tracker, "-> EVENT package detected");
                if !self.send(t.package(self.smart_id(), None)) {
                    return false;
                }
                tokio::time::sleep(Duration::from_secs(3)).await;
            }
            Some(o) => {
                let mut t = self.track(o);
                let steps = DURATION_MS / 400;
                for i in 0..=steps {
                    let edge = if i == 0 { "enter" } else { "moving" };
                    if !self.send(t.moving(edge, self.smart_id(), i as f32 / steps as f32, None)) {
                        return false;
                    }
                    if i % 5 == 0 {
                        self.send(motion_msg("unknown", u64::MAX, Some(80)));
                    }
                    tokio::time::sleep(Duration::from_millis(400)).await;
                }
                tracing::info!(tracker = t.tracker, "-> EVENT smart {o} leave");
                if !self.leave(&mut t) {
                    return false;
                }
            }
            None => {
                for _ in 0..DURATION_MS / 2000 {
                    tokio::time::sleep(Duration::from_secs(2)).await;
                    self.send(motion_msg("unknown", u64::MAX, Some(80)));
                }
            }
        }
        let mid = self.motion_id();
        tracing::info!(motion_id = mid, "-> EVENT motion stop");
        self.send(motion_msg("stop", mid, None))
    }

    /// The camera switched day/night (or told us its state). Protect sets the
    /// camera's at-darkness state from `EventIspSceneStatus {scene: DAY|NIGHT}`
    /// (Protect 7.4.114 `handleEventIspSceneStatus`; other values are
    /// ignored). Sent when the state changes and again at session start.
    pub fn scene(&self, night: bool) {
        let changed = self.0.scene.lock().unwrap().replace(night) != Some(night);
        if changed {
            self.send_scene(night);
        }
    }

    fn send_scene(&self, night: bool) {
        let scene = if night { "NIGHT" } else { "DAY" };
        tracing::info!("-> EVENT scene {scene}");
        self.send(envelope(
            "EventIspSceneStatus",
            0,
            json!({ "scene": scene }),
        ));
    }
}

/// The type a parked object keeps reporting: a parked car stays a "vehicle"
/// for hours. People and animals at the door move or leave.
const PARKABLE: &str = "vehicle";

/// How long a parked vehicle must go undetected before the next sighting
/// counts as a new one: the detector drops objects for a poll or two.
const GONE_AFTER: Duration = Duration::from_secs(10);

/// The type whose detection the pictures keep open. A vehicle would stay for
/// as long as it's parked.
const HELD: &str = "person";
/// How long after it was last in a picture a held object has left: the
/// detector misses one for a moment.
const HELD_GAP: Duration = Duration::from_secs(3);
/// The longest a detection is held after the camera's detector dropped it:
/// something that only looks like a person stays in the pictures for good.
const HELD_MAX: Duration = Duration::from_secs(60);
/// How recent a box from the pictures must be to be the object's place now.
const FRESH: Duration = Duration::from_secs(2);

fn fresh(t: Instant, now: Instant) -> bool {
    now.duration_since(t) < FRESH
}

/// Where an object was in the last picture it was in.
struct Seen {
    at: Instant,
    /// On Protect's 0-1000 scale.
    coord: [u32; 4],
    score: u32,
}

/// What one poll of a real detector changes (see `Live::plan`).
#[derive(Debug, Clone, PartialEq)]
pub enum Action {
    MotionStart,
    MotionUpdate,
    MotionStop,
    Enter(&'static str),
    Moving(&'static str),
    Leave(&'static str),
    Package,
}

/// Events driven by a real detector (the Reolink poller), not a script:
/// motion and smart tracks follow the source's on/off states. Motion spans
/// every object (it starts before the first enter and stops after the last
/// leave); a package is one packageDetected per rising edge.
#[derive(Default)]
pub struct Live {
    /// The detector's last state. `boxes` may be empty: the simulated fixed
    /// box, as tests use.
    detector_motion: bool,
    objects: Vec<(&'static str, bool)>,
    boxes: Vec<(&'static str, BBox)>,
    /// When `boxes` last changed. A motion change alone comes with the boxes of
    /// the last detection, however old.
    boxed: Option<Instant>,
    motion: bool,
    active: std::collections::BTreeSet<&'static str>,
    package: bool,
    last_moving: Option<std::time::Instant>,
    last_motion: Option<std::time::Instant>,
    tracks: HashMap<&'static str, SmartTrack>,
    /// After this long continuously detected, a vehicle is taken as parked:
    /// its track leaves and it isn't reported again until the camera stops
    /// detecting it (`--stationary-secs`). None = off.
    stationary: Option<Duration>,
    /// When the vehicle in view was first and last seen.
    vehicle_since: Option<std::time::Instant>,
    vehicle_last: Option<std::time::Instant>,
    /// The vehicle in view is parked: ignored until it's gone.
    parked: bool,
    /// The largest object of each type in the pictures.
    seen: HashMap<&'static str, Seen>,
    /// When the last picture's objects came.
    pictures: Option<Instant>,
    /// When the camera's detector last had a [`HELD`] object.
    detected: Option<Instant>,
}

impl Live {
    pub fn new(stationary: Option<Duration>) -> Self {
        Live {
            stationary,
            ..Default::default()
        }
    }

    /// Pure state step: the actions for detector state (`md`, `objs`) at `now`.
    pub fn plan(
        &mut self,
        md: bool,
        objs: &[(&'static str, bool)],
        now: std::time::Instant,
    ) -> Vec<Action> {
        let on = |o: &str| objs.iter().any(|(k, a)| *k == o && *a);
        let mut active: std::collections::BTreeSet<&'static str> = objs
            .iter()
            .filter(|(k, a)| *a && *k != "package")
            .map(|(k, _)| *k)
            .collect();
        self.drop_parked(&mut active, now);
        let package_rising = on("package") && !self.package;
        self.package = on("package");
        let want_motion = md || !active.is_empty() || package_rising;
        let mut out = Vec::new();
        if want_motion && !self.motion {
            out.push(Action::MotionStart);
            self.last_motion = Some(now);
        }
        let fresh: Vec<_> = active.difference(&self.active).copied().collect();
        out.extend(fresh.iter().map(|o| Action::Enter(o)));
        for o in self.active.difference(&active) {
            out.push(Action::Leave(o));
        }
        if self
            .last_moving
            .is_none_or(|t| now.duration_since(t) >= Duration::from_millis(400))
        {
            for o in active.iter().filter(|o| !fresh.contains(o)) {
                out.push(Action::Moving(o));
            }
            self.last_moving = Some(now);
        }
        if package_rising {
            out.push(Action::Package);
        }
        if want_motion
            && self.motion
            && self
                .last_motion
                .is_none_or(|t| now.duration_since(t) >= Duration::from_secs(2))
        {
            out.push(Action::MotionUpdate);
            self.last_motion = Some(now);
        }
        if !want_motion && self.motion {
            out.push(Action::MotionStop);
        }
        self.motion = want_motion;
        self.active = active;
        out
    }

    /// Take a parked vehicle out of `active` (see [`Live::stationary`]).
    fn drop_parked(
        &mut self,
        active: &mut std::collections::BTreeSet<&'static str>,
        now: std::time::Instant,
    ) {
        let Some(limit) = self.stationary else {
            return;
        };
        if active.contains(PARKABLE) {
            self.vehicle_last = Some(now);
            let since = *self.vehicle_since.get_or_insert(now);
            if !self.parked && now.duration_since(since) >= limit {
                self.parked = true;
                tracing::info!(
                    secs = limit.as_secs(),
                    "vehicle detected without a break; treating it as parked"
                );
            }
            if self.parked {
                active.remove(PARKABLE);
            }
        } else if self
            .vehicle_last
            .is_some_and(|t| now.duration_since(t) >= GONE_AFTER)
        {
            // Gone for good: the next sighting is a new vehicle.
            self.vehicle_since = None;
            self.vehicle_last = None;
            if std::mem::take(&mut self.parked) {
                tracing::info!("parked vehicle gone; reporting vehicles again");
            }
        }
    }

    /// The objects in a picture of the main stream.
    fn track(&mut self, objects: &[Tracked], now: Instant) {
        self.pictures = Some(now);
        // The largest of a type comes last, and stays.
        let mut by_area: Vec<_> = objects.iter().collect();
        by_area.sort_by(|a, b| a.bbox.area().total_cmp(&b.bbox.area()));
        for o in by_area {
            self.seen.insert(
                o.object,
                Seen {
                    at: now,
                    coord: protect_box(o.bbox),
                    score: o.score,
                },
            );
        }
    }

    /// The pictures alone keep a [`HELD`] object's detection open: it ends
    /// without another event from the camera, so [`Live::update`] must run.
    fn holding(&self) -> bool {
        self.active.contains(HELD) && !self.objects.contains(&(HELD, true))
    }

    /// The detector's objects, with a [`HELD`] one it dropped still on while
    /// the pictures show it.
    fn hold(&mut self, now: Instant) -> Vec<(&'static str, bool)> {
        let mut objs = self.objects.clone();
        if objs.contains(&(HELD, true)) {
            self.detected = Some(now);
            return objs;
        }
        let since = |t: Instant| now.duration_since(t);
        if self.holding()
            && self.detected.is_some_and(|t| since(t) < HELD_MAX)
            && self.seen.get(HELD).is_some_and(|s| since(s.at) < HELD_GAP)
        {
            objs.retain(|(k, _)| *k != HELD);
            objs.push((HELD, true));
        }
        objs
    }

    /// `o`'s box and score now: from the pictures, else the camera's box for
    /// this state.
    fn place(&self, o: &str, now: Instant) -> Option<([u32; 4], u32)> {
        match self.seen.get(o) {
            Some(s) if fresh(s.at, now) => Some((s.coord, s.score)),
            _ => largest_box(&self.boxes, o).map(|b| (b, SMART_CONFIDENCE)),
        }
    }

    fn pictures_coming(&self, now: Instant) -> bool {
        self.pictures.is_some_and(|t| fresh(t, now))
    }

    /// `o` has no new place: it isn't in the pictures now, which are coming or
    /// have placed it before, and the detector hasn't just given its box.
    fn out_of_view(&self, o: &str, now: Instant) -> bool {
        let recent = |t: Option<Instant>| t.is_some_and(|t| fresh(t, now));
        let placed = self.tracks.get(o).is_some_and(|t| t.pictured.is_some());
        let boxed = recent(self.boxed) && self.boxes.iter().any(|(k, _)| *k == o);
        (placed || self.pictures_coming(now)) && !boxed && !recent(self.seen.get(o).map(|s| s.at))
    }

    /// The detector's new state.
    fn detect(
        &mut self,
        ev: &Events,
        motion: bool,
        objects: Vec<(&'static str, bool)>,
        boxes: Vec<(&'static str, BBox)>,
    ) {
        self.detector_motion = motion;
        self.objects = objects;
        if self.boxes != boxes {
            self.boxes = boxes;
            self.boxed = Some(Instant::now());
        }
        self.update(ev);
    }

    /// Plan from the detector's state and the pictures, then send the
    /// matching Protect messages.
    fn update(&mut self, ev: &Events) {
        let now = Instant::now();
        let objs = self.hold(now);
        let pictures = self.pictures_coming(now);
        for a in self.plan(self.detector_motion, &objs, now) {
            match a {
                Action::MotionStart => {
                    ev.drop_pictures();
                    let mid = ev.motion_id();
                    tracing::info!(motion_id = mid, "-> EVENT motion start (live)");
                    ev.send(motion_msg("start", mid, Some(80)));
                }
                Action::MotionUpdate => {
                    ev.send(motion_msg("unknown", u64::MAX, Some(80)));
                }
                Action::MotionStop => {
                    let mid = ev.motion_id();
                    tracing::info!(motion_id = mid, "-> EVENT motion stop (live)");
                    ev.send(motion_msg("stop", mid, None));
                }
                Action::Enter(o) => {
                    let mut t = ev.track(o);
                    tracing::info!(tracker = t.tracker, "-> EVENT smart {o} enter (live)");
                    ev.send_track(&mut t, "enter", self.place(o, now), pictures, now);
                    self.tracks.insert(o, t);
                }
                Action::Moving(o) => {
                    if self.out_of_view(o, now) {
                        continue;
                    }
                    let place = self.place(o, now);
                    if let Some(t) = self.tracks.get_mut(o) {
                        ev.send_track(t, "moving", place, pictures, now);
                    }
                }
                Action::Leave(o) => {
                    if let Some(mut t) = self.tracks.remove(o) {
                        tracing::info!(tracker = t.tracker, "-> EVENT smart {o} leave (live)");
                        ev.leave(&mut t);
                    }
                }
                Action::Package => {
                    let mut t = ev.track("package");
                    ev.drop_pictures();
                    let coord = largest_box(&self.boxes, "package");
                    tracing::info!(tracker = t.tracker, "-> EVENT package detected (live)");
                    ev.send(t.package(ev.smart_id(), coord));
                    ev.remember_box(coord);
                }
            }
        }
    }
}

/// How often to check whether a held object has left, for when the pictures
/// stop.
const HELD_CHECK: Duration = Duration::from_millis(500);

impl Events {
    /// Turn the camera's events into Protect's, for as long as it sends them.
    /// A ring counts only when presenting as a doorbell.
    pub async fn run(self, mut rx: UnboundedReceiver<Event>, stationary: Option<Duration>) {
        let mut live = Live::new(stationary);
        loop {
            let e = tokio::select! {
                e = rx.recv() => e,
                _ = tokio::time::sleep(HELD_CHECK), if live.holding() => {
                    live.update(&self);
                    continue;
                }
            };
            let Some(e) = e else { break };
            match e {
                Event::Detect {
                    motion,
                    mut objects,
                    mut boxes,
                } => {
                    objects.retain(|(k, _)| self.supports(k));
                    boxes.retain(|(k, _)| self.supports(k));
                    live.detect(&self, motion, objects, boxes);
                }
                Event::Track(objects) => {
                    live.track(&objects, Instant::now());
                    if !live.active.is_empty() {
                        live.update(&self);
                    }
                }
                Event::Ring if self.doorbell() => {
                    self.ring();
                }
                Event::Ring => tracing::debug!("doorbell pressed; not presenting as a doorbell"),
                Event::Night(night) => self.scene(night),
            }
        }
    }

    /// Doorbell button press: the whole message Protect needs. Seen on
    /// Protect 7.4.114: "Ring started", a ring event and its snapshot.
    pub fn ring(&self) -> bool {
        tracing::info!("-> RING (MCUEventMessage EventRingButtonPressed)");
        self.send(envelope(
            "MCUEventMessage",
            0,
            json!({ "eventType": "EventRingButtonPressed" }),
        ))
    }

    /// Close the live session cleanly (WebSocket Close), for shutdown.
    pub async fn close_session(&self) {
        let tx = self.0.session.lock().unwrap().clone();
        if let Some(tx) = tx {
            tracing::info!("shutting down: closing the Protect session");
            let _ = tx.send_control(Message::Close(None));
            tokio::time::sleep(Duration::from_millis(500)).await;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A camera's events, through `run`, as the messages Protect gets.
    #[tokio::test]
    async fn camera_events_become_protect_messages() {
        let (to_protect, mut sent) = SessionTx::test_pair(1024);
        let events = Events::new(true, vec!["person"]);
        events.set_session(Some(to_protect));
        let (cam, rx) = tokio::sync::mpsc::unbounded_channel();
        let task = tokio::spawn(events.clone().run(rx, None));
        for e in [
            detected(true),
            Event::Ring,
            Event::Night(true),
            detected(false),
        ] {
            cam.send(e).unwrap();
        }
        drop(cam);
        task.await.unwrap();
        events.set_session(None);

        let mut got = Vec::new();
        while let Ok(Message::Binary(b)) = sent.try_recv() {
            let v: Value = serde_json::from_slice(&b).unwrap();
            let edge = v["payload"]["edgeType"].as_str().map(String::from);
            got.push((v["functionName"].as_str().unwrap().to_string(), edge));
        }
        let f = |n: &str, e: Option<&str>| (n.to_string(), e.map(String::from));
        assert_eq!(
            got,
            vec![
                f("EventSmartMotion", Some("start")),
                f("EventSmartDetect", Some("enter")),
                f("MCUEventMessage", None),
                f("EventIspSceneStatus", None),
                f("EventSmartDetect", Some("leave")),
                f("EventSmartMotion", Some("stop")),
            ]
        );
    }

    fn seen(x: f32, w: f32, score: u32) -> Event {
        Event::Track(vec![Tracked {
            object: "person",
            bbox: BBox {
                x,
                y: 0.2,
                w,
                h: 0.5,
            },
            score,
        }])
    }

    fn thumbnail(jpeg: &[u8], coord: [u32; 4]) -> Option<Thumbnail> {
        let jpeg = Some(Arc::new(jpeg.to_vec()));
        Some(Thumbnail { jpeg, coord })
    }

    fn detected(on: bool) -> Event {
        Event::Detect {
            motion: on,
            objects: vec![("person", on)],
            boxes: vec![],
        }
    }

    /// The pictures move a detection and keep it open after the detector
    /// dropped the person, until they've been gone for a while; and the
    /// picture kept for the thumbnail is of its best box.
    #[tokio::test]
    async fn pictures_move_and_hold_a_person() {
        let (to_protect, mut sent) = SessionTx::test_pair(1024);
        let events = Events::new(true, vec!["person"]);
        events.set_session(Some(to_protect));
        let (cam, rx) = tokio::sync::mpsc::unbounded_channel();
        let task = tokio::spawn(events.clone().run(rx, None));
        let mut next = async || loop {
            let m = tokio::time::timeout(Duration::from_secs(6), sent.recv())
                .await
                .expect("a message to Protect")
                .unwrap();
            let Message::Binary(b) = m else { continue };
            let v: Value = serde_json::from_slice(&b).unwrap();
            if v["functionName"] == "EventSmartDetect" {
                return v["payload"].clone();
            }
        };

        // In the pictures only: not a detection.
        cam.send(seen(0.1, 0.2, 96)).unwrap();
        cam.send(detected(true)).unwrap();
        let p = next().await;
        assert_eq!(p["edgeType"], "enter");
        assert_eq!(p["descriptors"][0]["coord"], json!([100, 200, 200, 500]));
        assert_eq!(p["descriptors"][0]["confidenceLevel"], 96);
        let want = events.wanted().await;
        events.keep(want.clone(), vec![1, 2, 3]);

        // The detector drops the person, who walks on.
        cam.send(detected(false)).unwrap();
        tokio::time::sleep(Duration::from_millis(450)).await;
        cam.send(seen(0.6, 0.1, 91)).unwrap();
        let p = next().await;
        assert_eq!(p["edgeType"], "moving");
        assert_eq!(p["descriptors"][0]["coord"], json!([600, 200, 100, 500]));
        assert_eq!(p["descriptors"][0]["confidenceLevel"], 91);
        assert_eq!(events.last_box(), Some([600, 200, 100, 500]));

        // Gone: the leave comes without another event from the camera, and is
        // about the picture taken.
        let gone = Instant::now();
        let p = loop {
            let p = next().await;
            if p["edgeType"] == "leave" {
                break p;
            }
            assert_eq!(p["edgeType"], "moving");
        };
        assert!(gone.elapsed() >= HELD_GAP - Duration::from_millis(500));
        let snap = &p["smartDetectSnapshots"][0];
        assert_eq!(snap["coord"], json!([100, 200, 200, 500]));
        assert_eq!(snap["confidenceLevel"], 96);
        assert_eq!(
            events.thumbnail(""),
            thumbnail(&[1, 2, 3], [100, 200, 200, 500])
        );

        // The next motion has nothing to do with it; nor has a late picture.
        cam.send(Event::Detect {
            motion: true,
            objects: vec![],
            boxes: vec![],
        })
        .unwrap();
        drop(cam);
        task.await.unwrap();
        assert!(events.thumbnail("").is_none());
        events.keep(want, vec![4]);
        assert!(events.thumbnail("").is_none());
    }

    #[test]
    fn a_hold_ends() {
        let mut l = Live::new(None);
        let t0 = Instant::now();
        let at = |s| t0 + Duration::from_secs(s);
        let Event::Track(person) = seen(0.1, 0.2, 90) else {
            unreachable!()
        };
        let on = [(HELD, true)];
        let off = [(HELD, false)];
        let hold = |l: &mut Live, objects: &[(&'static str, bool)], now| {
            l.objects = objects.to_vec();
            l.hold(now)
        };
        l.track(&person, at(0));
        let objs = hold(&mut l, &off, at(0));
        assert_eq!(objs, off, "the pictures start nothing");
        let objs = hold(&mut l, &on, at(0));
        l.plan(false, &objs, at(0));
        assert_eq!(hold(&mut l, &off, at(2)), on, "missed for a moment");
        assert_eq!(l.hold(at(3)), off, "gone");
        l.track(&person, at(59));
        assert_eq!(l.hold(at(59)), on);
        l.track(&person, at(60));
        assert_eq!(l.hold(at(60)), off, "not a person, or not leaving");
    }

    #[test]
    fn a_picture_is_retaken_only_when_much_larger() {
        let mut t = SmartTrack::new("person", 1);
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

    fn at(object: &'static str, x: f32) -> Tracked {
        Tracked {
            object,
            bbox: BBox {
                x,
                y: 0.2,
                w: 0.2,
                h: 0.3,
            },
            score: 90,
        }
    }

    /// A session with nothing in it, and the edges and boxes of the detections
    /// it was sent (a leave's is its best box).
    fn session() -> (Events, impl FnMut() -> Vec<(String, Value)>) {
        let (to_protect, mut sent) = SessionTx::test_pair(1024);
        let events = Events::new(true, vec!["person", "vehicle"]);
        events.set_session(Some(to_protect));
        let detections = move || {
            let mut out = Vec::new();
            while let Ok(Message::Binary(b)) = sent.try_recv() {
                let v: Value = serde_json::from_slice(&b).unwrap();
                let p = &v["payload"];
                if v["functionName"] == "EventSmartDetect" {
                    let from = match p["edgeType"].as_str() {
                        Some("leave") => &p["smartDetectSnapshots"][0],
                        _ => &p["descriptors"][0],
                    };
                    out.push((
                        p["edgeType"].as_str().unwrap().into(),
                        from["coord"].clone(),
                    ));
                }
            }
            out
        };
        (events, detections)
    }

    #[tokio::test]
    async fn each_detection_gets_its_own_picture() {
        let (ev, mut sent) = session();
        let mut l = Live::new(None);
        let state = |v, p| vec![("vehicle", v), ("person", p)];
        l.track(&[at("vehicle", 0.6)], Instant::now());
        l.detect(&ev, true, state(true, false), vec![]);
        ev.keep(ev.wanted().await, b"vehicle".to_vec());
        l.track(&[at("vehicle", 0.6), at("person", 0.1)], Instant::now());
        l.detect(&ev, true, state(true, true), vec![]);
        ev.keep(ev.wanted().await, b"person".to_vec());
        assert_eq!(ev.thumbnail(""), None, "both are in view");
        l.detect(&ev, true, state(false, true), vec![]);
        let vehicle = thumbnail(b"vehicle", [600, 200, 200, 300]);
        assert_eq!(ev.thumbnail(""), vehicle);
        assert_eq!(
            sent().last().unwrap(),
            &("leave".into(), json!([600, 200, 200, 300]))
        );
        // The person leaves before Protect asked about the vehicle.
        l.seen.clear();
        l.detect(&ev, true, state(false, false), vec![]);
        let full = |tracker| format!("smartdetectsnap_zone_{tracker:08}_fullfov.jpg");
        assert_eq!(ev.thumbnail(&full(1)), vehicle);
        let person = thumbnail(b"person", [100, 200, 200, 300]);
        assert_eq!(ev.thumbnail(&full(2)), person);
        assert_eq!(ev.thumbnail(""), person);
        assert!(ev.0.pictures.lock().unwrap().tracks.is_empty());
    }

    /// Objects that come together are in the same picture.
    #[tokio::test]
    async fn one_picture_serves_all_that_wait() {
        let (ev, _) = session();
        let mut l = Live::new(None);
        l.track(&[at("vehicle", 0.6), at("person", 0.1)], Instant::now());
        l.detect(&ev, true, vec![("vehicle", true), ("person", true)], vec![]);
        let wanted = ev.wanted().await;
        assert_eq!(wanted.len(), 2);
        ev.keep(wanted, vec![1]);
        l.detect(&ev, true, vec![("vehicle", true)], vec![]);
        // Still held by the pictures: only the detector dropped it.
        assert!(ev.thumbnail("").is_none());
        l.seen.clear();
        l.update(&ev);
        assert_eq!(ev.thumbnail(""), thumbnail(&[1], [100, 200, 200, 300]));
    }

    /// Without a picture the thumbnail is live, so it's cut where the object
    /// was last.
    #[tokio::test]
    async fn a_failed_picture_doesnt_pin_the_box() {
        let (ev, mut sent) = session();
        let mut l = Live::new(None);
        l.track(&[at("vehicle", 0.0)], Instant::now());
        l.detect(&ev, true, vec![("vehicle", true)], vec![]);
        let want = ev.wanted().await;
        tokio::time::sleep(Duration::from_millis(450)).await;
        l.track(&[at("vehicle", 0.7)], Instant::now());
        l.update(&ev);
        l.detect(&ev, true, vec![("vehicle", false)], vec![]);
        ev.keep(want, vec![1]);
        let live = Thumbnail {
            jpeg: None,
            coord: [700, 200, 200, 300],
        };
        assert_eq!(ev.thumbnail(""), Some(live), "that picture was too late");
        assert_eq!(ev.last_box(), Some([700, 200, 200, 300]));
        assert_eq!(sent().last().unwrap().1, json!([700, 200, 200, 300]));
        assert!(ev.0.pictures.lock().unwrap().tracks.is_empty());
    }

    /// When the main stream stops, the detector's boxes place the object.
    #[test]
    fn the_detector_moves_a_track_the_pictures_lost() {
        let (ev, mut sent) = session();
        let mut l = Live::new(None);
        let t0 = Instant::now();
        l.track(&[at("vehicle", 0.0)], t0);
        l.detect(&ev, true, vec![("vehicle", true)], vec![]);
        let long_ago = t0.checked_sub(FRESH).unwrap();
        l.pictures = Some(long_ago);
        l.seen.get_mut("vehicle").unwrap().at = long_ago;
        l.last_moving = None;
        l.update(&ev);
        assert_eq!(sent().len(), 1, "no new place");
        l.last_moving = None;
        let b = at("vehicle", 0.7).bbox;
        l.detect(&ev, true, vec![("vehicle", true)], vec![("vehicle", b)]);
        assert_eq!(sent(), vec![("moving".into(), json!([700, 200, 200, 300]))]);
        // Motion ends later: the same box again says nothing new.
        l.boxed = Some(long_ago);
        l.last_moving = None;
        l.detect(&ev, false, vec![("vehicle", true)], vec![("vehicle", b)]);
        assert_eq!(sent(), vec![]);
    }

    #[tokio::test]
    async fn a_test_event_has_no_older_picture() {
        let (ev, _) = session();
        let mut l = Live::new(None);
        l.track(&[at("vehicle", 0.0)], Instant::now());
        l.detect(&ev, true, vec![("vehicle", true)], vec![]);
        ev.keep(ev.wanted().await, vec![1]);
        l.detect(&ev, false, vec![("vehicle", false)], vec![]);
        assert!(ev.thumbnail("").is_some());
        ev.set_session(None);
        ev.fire(None).await;
        assert!(ev.thumbnail("").is_none());
    }

    #[test]
    fn session_event_queue_is_bounded_and_counted() {
        let (tx, mut rx) = SessionTx::test_pair(2);
        let probe = tx.clone();
        let events = Events::new(true, vec!["person"]);
        events.set_session(Some(tx));
        for _ in 0..5 {
            assert!(events.ring());
        }
        let mut got = 0;
        while rx.try_recv().is_ok() {
            got += 1;
        }
        assert_eq!(got, 2, "only the queue capacity is kept");
        assert_eq!(probe.dropped(), 3, "dropped events are counted");
    }

    #[tokio::test]
    async fn unadvertised_objects_never_reach_protect() {
        let (to_protect, mut sent) = SessionTx::test_pair(1024);
        let events = Events::new(false, vec!["person"]);
        events.set_session(Some(to_protect));
        let (cam, rx) = tokio::sync::mpsc::unbounded_channel();
        let task = tokio::spawn(events.clone().run(rx, None));
        cam.send(Event::Detect {
            motion: false,
            objects: vec![("person", true), ("package", true), ("vehicle", true)],
            boxes: vec![
                (
                    "package",
                    BBox {
                        x: 0.0,
                        y: 0.0,
                        w: 0.5,
                        h: 0.5,
                    },
                ),
                (
                    "person",
                    BBox {
                        x: 0.1,
                        y: 0.1,
                        w: 0.2,
                        h: 0.2,
                    },
                ),
            ],
        })
        .unwrap();
        cam.send(Event::Detect {
            motion: false,
            objects: vec![],
            boxes: vec![],
        })
        .unwrap();
        drop(cam);
        task.await.unwrap();
        events.set_session(None);

        let mut types = Vec::new();
        while let Ok(Message::Binary(b)) = sent.try_recv() {
            let v: Value = serde_json::from_slice(&b).unwrap();
            if v["functionName"] == "EventSmartDetect" {
                for o in v["payload"]["objectTypes"].as_array().unwrap() {
                    types.push(o.as_str().unwrap().to_string());
                }
                if let Some(d) = v["payload"]["descriptors"][0]["objectType"].as_str() {
                    types.push(d.to_string());
                }
            }
        }
        assert!(!types.is_empty());
        assert!(types.iter().all(|t| t == "person"), "{types:?}");
    }

    #[test]
    fn live_plan_follows_detector_edges() {
        use std::time::{Duration as D, Instant};
        use Action::*;
        let mut l = Live::new(None);
        let t0 = Instant::now();
        let at = |ms| t0 + D::from_millis(ms);
        // quiet: nothing
        assert_eq!(l.plan(false, &[("person", false)], at(0)), vec![]);
        // a person appears: motion starts first, then the enter
        assert_eq!(
            l.plan(false, &[("person", true)], at(500)),
            vec![MotionStart, Enter("person")]
        );
        // still there: moving updates (>= 400 ms apart), motion update every 2 s
        assert_eq!(
            l.plan(true, &[("person", true)], at(1000)),
            vec![Moving("person")]
        );
        assert_eq!(l.plan(true, &[("person", true)], at(1200)), vec![]);
        assert_eq!(
            l.plan(true, &[("person", true)], at(2600)),
            vec![Moving("person"), MotionUpdate]
        );
        // person leaves but motion persists: leave, motion keeps going
        assert_eq!(
            l.plan(true, &[("person", false)], at(3000)),
            vec![Leave("person")]
        );
        // motion clears: stop
        assert_eq!(
            l.plan(false, &[("person", false)], at(3500)),
            vec![MotionStop]
        );
        // a package: one packageDetected per rising edge, wrapped in motion
        assert_eq!(
            l.plan(false, &[("package", true)], at(4000)),
            vec![MotionStart, Package]
        );
        assert_eq!(
            l.plan(false, &[("package", true)], at(4500)),
            vec![MotionStop]
        );
        assert_eq!(l.plan(false, &[("package", true)], at(5000)), vec![]);
    }

    #[test]
    fn parked_vehicle_leaves_and_stays_quiet() {
        use std::time::{Duration as D, Instant};
        use Action::*;
        let mut l = Live::new(Some(D::from_secs(60)));
        let t0 = Instant::now();
        let at = |s| t0 + D::from_secs(s);
        let car = |on| [("vehicle", on), ("person", false)];
        assert_eq!(
            l.plan(false, &car(true), at(0)),
            vec![MotionStart, Enter("vehicle")]
        );
        assert_eq!(
            l.plan(false, &car(true), at(30)),
            vec![Moving("vehicle"), MotionUpdate]
        );
        // A minute without a break: parked.
        assert_eq!(
            l.plan(false, &car(true), at(60)),
            vec![Leave("vehicle"), MotionStop]
        );
        assert_eq!(l.plan(false, &car(true), at(600)), vec![]);
        // A person still gets through while the car stays parked.
        assert_eq!(
            l.plan(false, &[("vehicle", true), ("person", true)], at(601)),
            vec![MotionStart, Enter("person")]
        );
        assert_eq!(
            l.plan(false, &car(true), at(602)),
            vec![Leave("person"), MotionStop]
        );
        // A missed detection or two doesn't un-park it.
        assert_eq!(l.plan(false, &car(false), at(603)), vec![]);
        assert_eq!(l.plan(false, &car(true), at(605)), vec![]);
        // Gone for 10 s: the next one is reported again.
        assert_eq!(l.plan(false, &car(false), at(606)), vec![]);
        assert_eq!(l.plan(false, &car(false), at(700)), vec![]);
        assert_eq!(
            l.plan(false, &car(true), at(800)),
            vec![MotionStart, Enter("vehicle")]
        );
    }

    #[test]
    fn stationary_off_by_default_in_new() {
        use std::time::{Duration as D, Instant};
        let mut l = Live::new(None);
        let t0 = Instant::now();
        l.plan(false, &[("vehicle", true)], t0);
        let a = l.plan(false, &[("vehicle", true)], t0 + D::from_secs(3600));
        assert_eq!(a, vec![Action::Moving("vehicle"), Action::MotionUpdate]);
    }

    #[test]
    fn real_boxes_scale_and_pick_the_largest() {
        let b = |x, y, w, h| BBox { x, y, w, h };
        let boxes = vec![
            ("person", b(0.1, 0.2, 0.3, 0.4)),
            ("person", b(0.5, 0.5, 0.1, 0.1)),
            ("vehicle", b(0.0, 0.0, 1.0, 1.0)),
        ];
        assert_eq!(largest_box(&boxes, "person"), Some([100, 200, 300, 400]));
        assert_eq!(largest_box(&boxes, "vehicle"), Some([0, 0, 1000, 1000]));
        assert_eq!(largest_box(&boxes, "animal"), None);
    }
}
