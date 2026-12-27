//! What the camera's events send to Protect, and the live session they go to:
//! motion, smart detections, packages, rings and day/night. `live` decides
//! what a detection sends when.

use super::event_msg::{Place, SmartTrack};
use super::msg::{envelope, frame};
use super::pictures::Pictures;
use super::ws::SessionTx;
use crate::camera::ObjectType;
use serde_json::{json, Value};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tokio::time::Instant;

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
    pictures: Pictures,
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
            pictures: Pictures::default(),
            scene: Mutex::new(None),
        }))
    }

    pub fn doorbell(&self) -> bool {
        self.0.doorbell
    }

    pub(super) fn supports(&self, obj: ObjectType) -> bool {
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

    pub fn pictures(&self) -> &Pictures {
        &self.0.pictures
    }

    pub(super) fn send(&self, v: Value) -> bool {
        match &*self.0.session.lock().unwrap() {
            Some(tx) => tx.send_event(frame(&v)),
            None => false,
        }
    }

    pub(super) fn motion_id(&self) -> u64 {
        next(&self.0.motion_id)
    }

    pub(super) fn smart_id(&self) -> u64 {
        next(&self.0.smart_id)
    }

    pub(super) fn track(&self, obj: ObjectType) -> SmartTrack {
        SmartTrack::new(obj, next(&self.0.tracker))
    }

    /// Send `t`'s "enter" or "moving" at `place`, and ask for a picture of it
    /// when the pictures say where it is (`pictures`).
    pub(super) fn send_track(
        &self,
        t: &mut SmartTrack,
        edge: &str,
        place: Option<Place>,
        pictures: bool,
        now: Instant,
    ) {
        if let Some((coord, _)) = place {
            self.pictures().set_last_box(coord);
        }
        self.send(t.moving(edge, self.smart_id(), place));
        if pictures && place.is_some() && self.connected() {
            self.pictures().want(t, now);
        }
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
            let _ = tx.close();
            tokio::time::sleep(Duration::from_millis(500)).await;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
}
