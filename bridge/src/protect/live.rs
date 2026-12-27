//! When a detection starts, moves and ends for Protect.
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
    largest_box, motion_msg, protect_box, typical_box, Place, SmartTrack, SMART_CONFIDENCE,
};
use super::events::Events;
use crate::camera::{BBox, Event, ObjectType, Tracked};
use std::collections::{BTreeSet, HashMap};
use std::time::Duration;
use tokio::sync::mpsc::UnboundedReceiver;
use tokio::time::Instant;

/// How often a track's moving message is sent.
const MOVING_EVERY: Duration = Duration::from_millis(400);

/// How many of them a test event has.
const TEST_STEPS: u32 = 15;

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
enum Action {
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
struct Live {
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
                    ev.pictures().forget_left();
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
                        ev.send(ev.pictures().leave(&mut t, ev.smart_id()));
                    }
                }
                Action::Package => {
                    let mut t = ev.track(ObjectType::Package);
                    ev.pictures().forget_left();
                    let place = self.place(ObjectType::Package, now);
                    tracing::info!(tracker = t.tracker, "-> EVENT package detected");
                    ev.send(t.package(ev.smart_id(), place));
                    if let Some((coord, _)) = place {
                        ev.pictures().set_last_box(coord);
                    }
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
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protect::pictures::Thumbnail;
    use crate::protect::ws::SessionTx;
    use serde_json::{json, Value};
    use std::sync::Arc;
    use tokio_tungstenite::tungstenite::Message;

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
        let want = events.pictures().wanted().await;
        events.pictures().keep(want.clone(), vec![1, 2, 3]);

        // The detector drops the person, who walks on.
        cam.send(detected(false)).unwrap();
        tokio::time::sleep(Duration::from_millis(450)).await;
        cam.send(seen(0.6, 0.1, 91)).unwrap();
        let p = next().await;
        assert_eq!(p["edgeType"], "moving");
        assert_eq!(p["descriptors"][0]["coord"], json!([600, 200, 100, 500]));
        assert_eq!(p["descriptors"][0]["confidenceLevel"], 91);
        assert_eq!(events.pictures().last_box(), Some([600, 200, 100, 500]));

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
            events.pictures().thumbnail(""),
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
        assert!(events.pictures().thumbnail("").is_none());
        events.pictures().keep(want, vec![4]);
        assert!(events.pictures().thumbnail("").is_none());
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
        ev.pictures()
            .keep(ev.pictures().wanted().await, b"vehicle".to_vec());
        l.track(
            &[at(ObjectType::Vehicle, 0.6), at(ObjectType::Person, 0.1)],
            Instant::now(),
        );
        l.detect(&ev, true, state(true, true), vec![]);
        ev.pictures()
            .keep(ev.pictures().wanted().await, b"person".to_vec());
        assert_eq!(ev.pictures().thumbnail(""), None, "both are in view");
        l.detect(&ev, true, state(false, true), vec![]);
        let vehicle = thumbnail(b"vehicle", [600, 200, 200, 300]);
        assert_eq!(ev.pictures().thumbnail(""), vehicle);
        assert_eq!(
            sent().last().unwrap(),
            &("leave".into(), json!([600, 200, 200, 300]))
        );
        // The person leaves before Protect asked about the vehicle.
        l.seen.clear();
        l.detect(&ev, true, state(false, false), vec![]);
        let full = |tracker| format!("smartdetectsnap_zone_{tracker:08}_fullfov.jpg");
        assert_eq!(ev.pictures().thumbnail(&full(1)), vehicle);
        let person = thumbnail(b"person", [100, 200, 200, 300]);
        assert_eq!(ev.pictures().thumbnail(&full(2)), person);
        assert_eq!(ev.pictures().thumbnail(""), person);
        assert!(ev.pictures().none_in_view());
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
        let wanted = ev.pictures().wanted().await;
        assert_eq!(wanted.len(), 2);
        ev.pictures().keep(wanted, vec![1]);
        l.detect(&ev, true, vec![(ObjectType::Vehicle, true)], vec![]);
        // Still held by the pictures: only the detector dropped it.
        assert!(ev.pictures().thumbnail("").is_none());
        l.seen.clear();
        l.update(&ev);
        assert_eq!(
            ev.pictures().thumbnail(""),
            thumbnail(&[1], [100, 200, 200, 300])
        );
    }

    /// Without a picture the thumbnail is live, so it's cut where the object
    /// was last.
    #[tokio::test(start_paused = true)]
    async fn a_failed_picture_doesnt_pin_the_box() {
        let (ev, mut sent) = session();
        let mut l = Live::new(None);
        l.track(&[at(ObjectType::Vehicle, 0.0)], Instant::now());
        l.detect(&ev, true, vec![(ObjectType::Vehicle, true)], vec![]);
        let want = ev.pictures().wanted().await;
        tokio::time::sleep(Duration::from_millis(450)).await;
        l.track(&[at(ObjectType::Vehicle, 0.7)], Instant::now());
        l.update(&ev);
        l.detect(&ev, true, vec![(ObjectType::Vehicle, false)], vec![]);
        ev.pictures().keep(want, vec![1]);
        let live = Thumbnail {
            jpeg: None,
            coord: [700, 200, 200, 300],
        };
        assert_eq!(
            ev.pictures().thumbnail(""),
            Some(live),
            "that picture was too late"
        );
        assert_eq!(ev.pictures().last_box(), Some([700, 200, 200, 300]));
        assert_eq!(sent().last().unwrap().1, json!([700, 200, 200, 300]));
        assert!(ev.pictures().none_in_view());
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
        ev.pictures().keep(ev.pictures().wanted().await, vec![1]);
        l.detect(&ev, false, vec![(ObjectType::Vehicle, false)], vec![]);
        assert!(ev.pictures().thumbnail("").is_some());
        ev.set_session(None);
        ev.fire(None).await;
        assert!(ev.pictures().thumbnail("").is_none());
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
