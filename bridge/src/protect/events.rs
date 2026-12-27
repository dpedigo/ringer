//! Protect events: motion, smart detections, packages, rings and day/night,
//! and the live session they go to.
//!
//! A detection starts when the camera's detector reports one
//! ([`Event::Detect`]). While the main stream is read, the objects in its
//! pictures ([`Event::Track`]) then give it a new box and score every 400 ms,
//! and keep a person's detection open: the Reolink's detector drops a person
//! 5 s after its last trigger, still in view.
//!
//! Protect shows each detection's score and hides those under its confidence
//! setting.

use super::event_msg::{
    largest_box, motion_msg, protect_box, typical_box, Best, Place, SmartTrack, SMART_CONFIDENCE,
};
use super::msg::{envelope, frame};
use super::ws::Ctrl;
use crate::camera::{BBox, Event, ObjectType, Tracked};
use serde_json::{json, Value};
use std::collections::{BTreeSet, HashMap, HashSet, VecDeque};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tokio::sync::{
    mpsc::{self, UnboundedReceiver},
    Notify,
};
use tokio::time::Instant;
use tokio_tungstenite::tungstenite::Message;

/// How often a track's moving message is sent.
const MOVING_EVERY: Duration = Duration::from_millis(400);

/// How many of them a test event has.
const TEST_STEPS: u32 = 15;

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
    control: Ctrl,
    dropped: Arc<AtomicU64>,
}

impl SessionTx {
    pub fn new(events: mpsc::Sender<Message>, control: Ctrl) -> Self {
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

    pub fn dropped(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }

    #[cfg(test)]
    pub fn test_pair(capacity: usize) -> (Self, mpsc::Receiver<Message>) {
        let (tx, rx) = mpsc::channel(capacity);
        (SessionTx::new(tx.clone(), Ctrl(tx)), rx)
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
    objects: Vec<ObjectType>,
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
    pub fn new(doorbell: bool, objects: Vec<ObjectType>) -> Self {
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

    fn supports(&self, obj: ObjectType) -> bool {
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
        if !self.connected() {
            return;
        }
        let mut pictures = self.0.pictures.lock().unwrap();
        let kept = pictures.tracks.get(&t.tracker).map(|(_, b)| b.coord);
        if t.wants_picture(t.best.coord, kept, now) {
            pictures.wanted.retain(|w| w.tracker != t.tracker);
            pictures.wanted.push(Want {
                tracker: t.tracker,
                best: t.best.clone(),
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

    /// Remember `place` (if any) for the next thumbnail crop.
    fn remember_box(&self, place: Option<Place>) {
        if let Some((coord, _)) = place {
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

    fn track(&self, obj: ObjectType) -> SmartTrack {
        SmartTrack::new(obj, next(&self.0.tracker))
    }

    /// Send `t`'s "enter" or "moving" at `place`, and ask for a picture of it
    /// when the pictures say where it is (`pictures`).
    fn send_track(
        &self,
        t: &mut SmartTrack,
        edge: &str,
        place: Option<Place>,
        pictures: bool,
        now: Instant,
    ) {
        self.remember_box(place);
        self.send(t.moving(edge, self.smart_id(), place));
        if pictures && place.is_some() {
            self.want_picture(t, now);
        }
    }

    /// The track's leave message. Its thumbnail is the picture kept of it, with
    /// the box in that as the best one; without a picture it's a live one, cut
    /// at the last box.
    fn leave(&self, t: &mut SmartTrack) {
        let m = {
            let mut pictures = self.0.pictures.lock().unwrap();
            pictures.wanted.retain(|w| w.tracker != t.tracker);
            pictures.open.remove(&t.tracker);
            let jpeg = pictures.tracks.remove(&t.tracker).map(|(jpeg, best)| {
                t.best = best;
                jpeg
            });
            let coord = t.best.coord;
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
        *self.0.last_box.lock().unwrap() = Some(t.best.coord);
        self.send(m);
    }

    /// A test event, as if the camera had detected `obj` crossing the picture
    /// (None: plain motion).
    pub async fn fire(&self, obj: Option<ObjectType>) {
        let obj = obj.filter(|o| {
            let supported = self.supports(*o);
            if !supported {
                tracing::warn!(
                    object = o.name(),
                    "type not advertised; sending motion only"
                );
            }
            supported
        });
        let mut live = Live::new(None);
        for i in 0..=TEST_STEPS {
            let boxes = obj.map(|o| {
                let b = typical_box(o);
                let x = (1.0 - b.w) * i as f32 / TEST_STEPS as f32;
                (o, BBox { x, ..b })
            });
            let objects = obj.map(|o| (o, true));
            live.detect(self, true, Vec::from_iter(objects), Vec::from_iter(boxes));
            if !self.connected() {
                return;
            }
            tokio::time::sleep(MOVING_EVERY).await;
        }
        live.detect(self, false, vec![], vec![]);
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
const PARKABLE: ObjectType = ObjectType::Vehicle;

/// How long a parked vehicle must go undetected before the next sighting
/// counts as a new one: the detector drops objects for a poll or two.
const GONE_AFTER: Duration = Duration::from_secs(10);

/// The type whose detection the pictures keep open. A vehicle would stay for
/// as long as it's parked.
const HELD: ObjectType = ObjectType::Person;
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
    Enter(ObjectType),
    Moving(ObjectType),
    Leave(ObjectType),
    Package,
}

/// Events driven by the camera's detector, not a script:
/// motion and smart tracks follow the source's on/off states. Motion spans
/// every object (it starts before the first enter and stops after the last
/// leave); a package is one packageDetected per rising edge.
#[derive(Default)]
pub struct Live {
    /// The detector's last state. `boxes` may be empty: the simulated fixed
    /// box, as tests use.
    detector_motion: bool,
    objects: Vec<(ObjectType, bool)>,
    boxes: Vec<(ObjectType, BBox)>,
    /// When `boxes` last changed. A motion change alone comes with the boxes of
    /// the last detection, however old.
    boxed: Option<Instant>,
    motion: bool,
    active: BTreeSet<ObjectType>,
    package: bool,
    last_moving: Option<Instant>,
    last_motion: Option<Instant>,
    tracks: HashMap<ObjectType, SmartTrack>,
    /// After this long continuously detected, a vehicle is taken as parked:
    /// its track leaves and it isn't reported again until the camera stops
    /// detecting it (`--stationary-secs`). None = off.
    stationary: Option<Duration>,
    /// When the vehicle in view was first and last seen.
    vehicle_since: Option<Instant>,
    vehicle_last: Option<Instant>,
    /// The vehicle in view is parked: ignored until it's gone.
    parked: bool,
    /// The largest object of each type in the pictures.
    seen: HashMap<ObjectType, Seen>,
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
    pub fn plan(&mut self, md: bool, objs: &[(ObjectType, bool)], now: Instant) -> Vec<Action> {
        let on = |o: ObjectType| objs.iter().any(|(k, a)| *k == o && *a);
        let mut active: BTreeSet<ObjectType> = objs
            .iter()
            .filter(|(k, a)| *a && *k != ObjectType::Package)
            .map(|(k, _)| *k)
            .collect();
        self.drop_parked(&mut active, now);
        let package_rising = on(ObjectType::Package) && !self.package;
        self.package = on(ObjectType::Package);
        let want_motion = md || !active.is_empty() || package_rising;
        let mut out = Vec::new();
        if want_motion && !self.motion {
            out.push(Action::MotionStart);
            self.last_motion = Some(now);
        }
        let fresh: Vec<_> = active.difference(&self.active).copied().collect();
        out.extend(fresh.iter().copied().map(Action::Enter));
        for o in self.active.difference(&active) {
            out.push(Action::Leave(*o));
        }
        if self
            .last_moving
            .is_none_or(|t| now.duration_since(t) >= MOVING_EVERY)
        {
            for o in active.iter().filter(|o| !fresh.contains(o)) {
                out.push(Action::Moving(*o));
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
    fn drop_parked(&mut self, active: &mut BTreeSet<ObjectType>, now: Instant) {
        let Some(limit) = self.stationary else {
            return;
        };
        if active.contains(&PARKABLE) {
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
                active.remove(&PARKABLE);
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
        self.active.contains(&HELD) && !self.objects.contains(&(HELD, true))
    }

    /// The detector's objects, with a [`HELD`] one it dropped still on while
    /// the pictures show it.
    fn hold(&mut self, now: Instant) -> Vec<(ObjectType, bool)> {
        let mut objs = self.objects.clone();
        if objs.contains(&(HELD, true)) {
            self.detected = Some(now);
            return objs;
        }
        let since = |t: Instant| now.duration_since(t);
        if self.holding()
            && self.detected.is_some_and(|t| since(t) < HELD_MAX)
            && self.seen.get(&HELD).is_some_and(|s| since(s.at) < HELD_GAP)
        {
            objs.retain(|(k, _)| *k != HELD);
            objs.push((HELD, true));
        }
        objs
    }

    /// `o`'s box and score now: from the pictures, else the camera's box for
    /// this state.
    fn place(&self, o: ObjectType, now: Instant) -> Option<Place> {
        match self.seen.get(&o) {
            Some(s) if fresh(s.at, now) => Some((s.coord, s.score)),
            _ => largest_box(&self.boxes, o).map(|b| (b, SMART_CONFIDENCE)),
        }
    }

    fn pictures_coming(&self, now: Instant) -> bool {
        self.pictures.is_some_and(|t| fresh(t, now))
    }

    /// `o` has no new place: it isn't in the pictures now, which are coming or
    /// have placed it before, and the detector hasn't just given its box.
    fn out_of_view(&self, o: ObjectType, now: Instant) -> bool {
        let recent = |t: Option<Instant>| t.is_some_and(|t| fresh(t, now));
        let placed = self.tracks.get(&o).is_some_and(|t| t.pictured.is_some());
        let boxed = recent(self.boxed) && self.boxes.iter().any(|(k, _)| *k == o);
        (placed || self.pictures_coming(now)) && !boxed && !recent(self.seen.get(&o).map(|s| s.at))
    }

    /// The detector's new state.
    fn detect(
        &mut self,
        ev: &Events,
        motion: bool,
        objects: Vec<(ObjectType, bool)>,
        boxes: Vec<(ObjectType, BBox)>,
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
                    tracing::info!(motion_id = mid, "-> EVENT motion start");
                    ev.send(motion_msg("start", mid, Some(80)));
                }
                Action::MotionUpdate => {
                    ev.send(motion_msg("unknown", u64::MAX, Some(80)));
                }
                Action::MotionStop => {
                    let mid = ev.motion_id();
                    tracing::info!(motion_id = mid, "-> EVENT motion stop");
                    ev.send(motion_msg("stop", mid, None));
                }
                Action::Enter(o) => {
                    let mut t = ev.track(o);
                    tracing::info!(tracker = t.tracker, "-> EVENT smart {} enter", o.name());
                    ev.send_track(&mut t, "enter", self.place(o, now), pictures, now);
                    self.tracks.insert(o, t);
                }
                Action::Moving(o) => {
                    if self.out_of_view(o, now) {
                        continue;
                    }
                    let place = self.place(o, now);
                    if let Some(t) = self.tracks.get_mut(&o) {
                        ev.send_track(t, "moving", place, pictures, now);
                    }
                }
                Action::Leave(o) => {
                    if let Some(mut t) = self.tracks.remove(&o) {
                        tracing::info!(tracker = t.tracker, "-> EVENT smart {} leave", o.name());
                        ev.leave(&mut t);
                    }
                }
                Action::Package => {
                    let mut t = ev.track(ObjectType::Package);
                    ev.drop_pictures();
                    let place = self.place(ObjectType::Package, now);
                    tracing::info!(tracker = t.tracker, "-> EVENT package detected");
                    ev.send(t.package(ev.smart_id(), place));
                    ev.remember_box(place);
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
                    objects.retain(|(k, _)| self.supports(*k));
                    boxes.retain(|(k, _)| self.supports(*k));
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
            let _ = tx.control.send(Message::Close(None));
            tokio::time::sleep(Duration::from_millis(500)).await;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A camera's events, through `run`, as the messages Protect gets.
    #[tokio::test(start_paused = true)]
    async fn camera_events_become_protect_messages() {
        let (to_protect, mut sent) = SessionTx::test_pair(1024);
        let events = Events::new(true, vec![ObjectType::Person]);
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
            object: ObjectType::Person,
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
            objects: vec![(ObjectType::Person, on)],
            boxes: vec![],
        }
    }

    /// The pictures move a detection and keep it open after the detector
    /// dropped the person, until they've been gone for a while; and the
    /// picture kept for the thumbnail is of its best box.
    #[tokio::test(start_paused = true)]
    async fn pictures_move_and_hold_a_person() {
        let (to_protect, mut sent) = SessionTx::test_pair(1024);
        let events = Events::new(true, vec![ObjectType::Person]);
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
        let hold = |l: &mut Live, objects: &[(ObjectType, bool)], now| {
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

    fn at(object: ObjectType, x: f32) -> Tracked {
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
        let events = Events::new(true, vec![ObjectType::Person, ObjectType::Vehicle]);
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

    #[tokio::test(start_paused = true)]
    async fn each_detection_gets_its_own_picture() {
        let (ev, mut sent) = session();
        let mut l = Live::new(None);
        let state = |v, p| vec![(ObjectType::Vehicle, v), (ObjectType::Person, p)];
        l.track(&[at(ObjectType::Vehicle, 0.6)], Instant::now());
        l.detect(&ev, true, state(true, false), vec![]);
        ev.keep(ev.wanted().await, b"vehicle".to_vec());
        l.track(
            &[at(ObjectType::Vehicle, 0.6), at(ObjectType::Person, 0.1)],
            Instant::now(),
        );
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
    #[tokio::test(start_paused = true)]
    async fn one_picture_serves_all_that_wait() {
        let (ev, _) = session();
        let mut l = Live::new(None);
        l.track(
            &[at(ObjectType::Vehicle, 0.6), at(ObjectType::Person, 0.1)],
            Instant::now(),
        );
        l.detect(
            &ev,
            true,
            vec![(ObjectType::Vehicle, true), (ObjectType::Person, true)],
            vec![],
        );
        let wanted = ev.wanted().await;
        assert_eq!(wanted.len(), 2);
        ev.keep(wanted, vec![1]);
        l.detect(&ev, true, vec![(ObjectType::Vehicle, true)], vec![]);
        // Still held by the pictures: only the detector dropped it.
        assert!(ev.thumbnail("").is_none());
        l.seen.clear();
        l.update(&ev);
        assert_eq!(ev.thumbnail(""), thumbnail(&[1], [100, 200, 200, 300]));
    }

    /// Without a picture the thumbnail is live, so it's cut where the object
    /// was last.
    #[tokio::test(start_paused = true)]
    async fn a_failed_picture_doesnt_pin_the_box() {
        let (ev, mut sent) = session();
        let mut l = Live::new(None);
        l.track(&[at(ObjectType::Vehicle, 0.0)], Instant::now());
        l.detect(&ev, true, vec![(ObjectType::Vehicle, true)], vec![]);
        let want = ev.wanted().await;
        tokio::time::sleep(Duration::from_millis(450)).await;
        l.track(&[at(ObjectType::Vehicle, 0.7)], Instant::now());
        l.update(&ev);
        l.detect(&ev, true, vec![(ObjectType::Vehicle, false)], vec![]);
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
        l.track(&[at(ObjectType::Vehicle, 0.0)], t0);
        l.detect(&ev, true, vec![(ObjectType::Vehicle, true)], vec![]);
        let long_ago = t0.checked_sub(FRESH).unwrap();
        l.pictures = Some(long_ago);
        l.seen.get_mut(&ObjectType::Vehicle).unwrap().at = long_ago;
        l.last_moving = None;
        l.update(&ev);
        assert_eq!(sent().len(), 1, "no new place");
        l.last_moving = None;
        let b = at(ObjectType::Vehicle, 0.7).bbox;
        l.detect(
            &ev,
            true,
            vec![(ObjectType::Vehicle, true)],
            vec![(ObjectType::Vehicle, b)],
        );
        assert_eq!(sent(), vec![("moving".into(), json!([700, 200, 200, 300]))]);
        // Motion ends later: the same box again says nothing new.
        l.boxed = Some(long_ago);
        l.last_moving = None;
        l.detect(
            &ev,
            false,
            vec![(ObjectType::Vehicle, true)],
            vec![(ObjectType::Vehicle, b)],
        );
        assert_eq!(sent(), vec![]);
    }

    #[tokio::test(start_paused = true)]
    async fn a_test_event_crosses_the_picture() {
        let (ev, mut sent) = session();
        ev.fire(Some(ObjectType::Person)).await;
        let got = sent();
        assert_eq!(
            got.first(),
            Some(&("enter".into(), json!([0, 500, 90, 300])))
        );
        assert_eq!(
            got.last(),
            Some(&("leave".into(), json!([910, 500, 90, 300])))
        );
        assert_eq!(got.len(), TEST_STEPS as usize + 2);
        let moving = &got[1..got.len() - 1];
        assert!(moving.iter().all(|(edge, _)| edge == "moving"));
    }

    #[tokio::test(start_paused = true)]
    async fn a_test_event_has_no_older_picture() {
        let (ev, _) = session();
        let mut l = Live::new(None);
        l.track(&[at(ObjectType::Vehicle, 0.0)], Instant::now());
        l.detect(&ev, true, vec![(ObjectType::Vehicle, true)], vec![]);
        ev.keep(ev.wanted().await, vec![1]);
        l.detect(&ev, false, vec![(ObjectType::Vehicle, false)], vec![]);
        assert!(ev.thumbnail("").is_some());
        ev.set_session(None);
        ev.fire(None).await;
        assert!(ev.thumbnail("").is_none());
    }

    #[test]
    fn session_event_queue_is_bounded_and_counted() {
        let (tx, mut rx) = SessionTx::test_pair(2);
        let probe = tx.clone();
        let events = Events::new(true, vec![ObjectType::Person]);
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

    #[tokio::test(start_paused = true)]
    async fn unadvertised_objects_never_reach_protect() {
        let (to_protect, mut sent) = SessionTx::test_pair(1024);
        let events = Events::new(false, vec![ObjectType::Person]);
        events.set_session(Some(to_protect));
        let (cam, rx) = tokio::sync::mpsc::unbounded_channel();
        let task = tokio::spawn(events.clone().run(rx, None));
        cam.send(Event::Detect {
            motion: false,
            objects: vec![
                (ObjectType::Person, true),
                (ObjectType::Package, true),
                (ObjectType::Vehicle, true),
            ],
            boxes: vec![
                (
                    ObjectType::Package,
                    BBox {
                        x: 0.0,
                        y: 0.0,
                        w: 0.5,
                        h: 0.5,
                    },
                ),
                (
                    ObjectType::Person,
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
        use std::time::Duration as D;
        use Action::*;
        let mut l = Live::new(None);
        let t0 = Instant::now();
        let at = |ms| t0 + D::from_millis(ms);
        // quiet: nothing
        assert_eq!(l.plan(false, &[(ObjectType::Person, false)], at(0)), vec![]);
        // a person appears: motion starts first, then the enter
        assert_eq!(
            l.plan(false, &[(ObjectType::Person, true)], at(500)),
            vec![MotionStart, Enter(ObjectType::Person)]
        );
        // still there: moving updates (>= 400 ms apart), motion update every 2 s
        assert_eq!(
            l.plan(true, &[(ObjectType::Person, true)], at(1000)),
            vec![Moving(ObjectType::Person)]
        );
        assert_eq!(
            l.plan(true, &[(ObjectType::Person, true)], at(1200)),
            vec![]
        );
        assert_eq!(
            l.plan(true, &[(ObjectType::Person, true)], at(2600)),
            vec![Moving(ObjectType::Person), MotionUpdate]
        );
        // person leaves but motion persists: leave, motion keeps going
        assert_eq!(
            l.plan(true, &[(ObjectType::Person, false)], at(3000)),
            vec![Leave(ObjectType::Person)]
        );
        // motion clears: stop
        assert_eq!(
            l.plan(false, &[(ObjectType::Person, false)], at(3500)),
            vec![MotionStop]
        );
        // a package: one packageDetected per rising edge, wrapped in motion
        assert_eq!(
            l.plan(false, &[(ObjectType::Package, true)], at(4000)),
            vec![MotionStart, Package]
        );
        assert_eq!(
            l.plan(false, &[(ObjectType::Package, true)], at(4500)),
            vec![MotionStop]
        );
        assert_eq!(
            l.plan(false, &[(ObjectType::Package, true)], at(5000)),
            vec![]
        );
    }

    #[test]
    fn parked_vehicle_leaves_and_stays_quiet() {
        use std::time::Duration as D;
        use Action::*;
        let mut l = Live::new(Some(D::from_secs(60)));
        let t0 = Instant::now();
        let at = |s| t0 + D::from_secs(s);
        let car = |on| [(ObjectType::Vehicle, on), (ObjectType::Person, false)];
        assert_eq!(
            l.plan(false, &car(true), at(0)),
            vec![MotionStart, Enter(ObjectType::Vehicle)]
        );
        assert_eq!(
            l.plan(false, &car(true), at(30)),
            vec![Moving(ObjectType::Vehicle), MotionUpdate]
        );
        // A minute without a break: parked.
        assert_eq!(
            l.plan(false, &car(true), at(60)),
            vec![Leave(ObjectType::Vehicle), MotionStop]
        );
        assert_eq!(l.plan(false, &car(true), at(600)), vec![]);
        // A person still gets through while the car stays parked.
        assert_eq!(
            l.plan(
                false,
                &[(ObjectType::Vehicle, true), (ObjectType::Person, true)],
                at(601)
            ),
            vec![MotionStart, Enter(ObjectType::Person)]
        );
        assert_eq!(
            l.plan(false, &car(true), at(602)),
            vec![Leave(ObjectType::Person), MotionStop]
        );
        // A missed detection or two doesn't un-park it.
        assert_eq!(l.plan(false, &car(false), at(603)), vec![]);
        assert_eq!(l.plan(false, &car(true), at(605)), vec![]);
        // Gone for 10 s: the next one is reported again.
        assert_eq!(l.plan(false, &car(false), at(606)), vec![]);
        assert_eq!(l.plan(false, &car(false), at(700)), vec![]);
        assert_eq!(
            l.plan(false, &car(true), at(800)),
            vec![MotionStart, Enter(ObjectType::Vehicle)]
        );
    }

    #[test]
    fn stationary_off_by_default_in_new() {
        use std::time::Duration as D;
        let mut l = Live::new(None);
        let t0 = Instant::now();
        l.plan(false, &[(ObjectType::Vehicle, true)], t0);
        let a = l.plan(
            false,
            &[(ObjectType::Vehicle, true)],
            t0 + D::from_secs(3600),
        );
        assert_eq!(
            a,
            vec![Action::Moving(ObjectType::Vehicle), Action::MotionUpdate]
        );
    }
}
