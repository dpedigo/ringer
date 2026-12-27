//! The pictures detections' thumbnails are cut from.
//!
//! Protect asks for a detection's thumbnails right after its leave message
//! (within 50 ms, Protect 7.4.114), when the object has gone, so a picture is
//! taken while it's in view (`snapshot::keep_pictures`).

use super::event_msg::{Best, SmartTrack};
use serde_json::Value;
use std::collections::{HashMap, HashSet, VecDeque};
use std::sync::{Arc, Mutex};
use tokio::sync::Notify;
use tokio::time::Instant;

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
pub struct Pictures {
    state: Mutex<State>,
    /// `state.wanted` has a new one.
    wanted: Notify,
}

#[derive(Default)]
struct State {
    /// Not taken yet.
    wanted: Vec<Want>,
    /// The trackers in view that a picture was wanted of.
    open: HashSet<u64>,
    /// By tracker: the last picture and the track's box in it.
    tracks: HashMap<u64, (Arc<Vec<u8>>, Best)>,
    /// The tracks that left, the last one last, until the next motion starts;
    /// with the file names in their leave messages.
    left: VecDeque<([Value; 2], Thumbnail)>,
    /// Best box (0-1000 scale) of the last detection, for cropping its thumbnail.
    last_box: Option<[u32; 4]>,
}

impl Pictures {
    /// Best box of the last detection (0-1000 scale).
    pub fn last_box(&self) -> Option<[u32; 4]> {
        self.state.lock().unwrap().last_box
    }

    pub fn set_last_box(&self, coord: [u32; 4]) {
        self.state.lock().unwrap().last_box = Some(coord);
    }

    /// Wait for pictures to take: all of them, as one snapshot shows every
    /// object in view.
    pub async fn wanted(&self) -> Vec<Want> {
        loop {
            let wanted = std::mem::take(&mut self.state.lock().unwrap().wanted);
            if !wanted.is_empty() {
                return wanted;
            }
            self.wanted.notified().await;
        }
    }

    /// Ask for a picture of `t`, now at its best box, if it needs one.
    pub fn want(&self, t: &mut SmartTrack, now: Instant) {
        let mut state = self.state.lock().unwrap();
        let kept = state.tracks.get(&t.tracker).map(|(_, b)| b.coord);
        if t.wants_picture(t.best.coord, kept, now) {
            state.wanted.retain(|w| w.tracker != t.tracker);
            state.wanted.push(Want {
                tracker: t.tracker,
                best: t.best.clone(),
            });
            state.open.insert(t.tracker);
            self.wanted.notify_one();
        }
    }

    /// Keep the picture taken for `wanted`, for those still in view.
    pub fn keep(&self, wanted: Vec<Want>, jpeg: Vec<u8>) {
        let jpeg = Arc::new(jpeg);
        let mut state = self.state.lock().unwrap();
        for Want { tracker, best } in wanted {
            if state.open.contains(&tracker) {
                tracing::debug!(tracker, len = jpeg.len(), coord = ?best.coord, "kept a picture of the detection");
                state.tracks.insert(tracker, (jpeg.clone(), best));
            }
        }
    }

    /// The thumbnail of the detection whose leave message named `filename`,
    /// else of the last one that ended. None once the next motion starts.
    /// Protect 7.4.114 repeats the name in its request for a detection's
    /// snapshots, and leaves it empty for a motion's.
    pub fn thumbnail(&self, filename: &str) -> Option<Thumbnail> {
        let state = self.state.lock().unwrap();
        let named = state
            .left
            .iter()
            .find(|(names, _)| names.iter().any(|n| n == filename));
        named.or(state.left.back()).map(|(_, t)| t.clone())
    }

    /// What starts now isn't about the detections that ended.
    pub fn forget_left(&self) {
        self.state.lock().unwrap().left.clear();
    }

    /// `t` leaves: its leave message, as `event_id`. Its thumbnail is the
    /// picture kept of it, with the box in that as the best one; without a
    /// picture it's a live one, cut at the last box.
    pub fn leave(&self, t: &mut SmartTrack, event_id: u64) -> Value {
        let mut state = self.state.lock().unwrap();
        state.wanted.retain(|w| w.tracker != t.tracker);
        state.open.remove(&t.tracker);
        let jpeg = state.tracks.remove(&t.tracker).map(|(jpeg, best)| {
            t.best = best;
            jpeg
        });
        let coord = t.best.coord;
        let m = t.leave(event_id);
        let p = &m["payload"];
        let names = [
            p["smartDetectSnapshots"][0]["smartDetectSnapshot"].clone(),
            p["smartDetectSnapshotFullFoV"].clone(),
        ];
        if state.left.len() == LEFT_MAX {
            state.left.pop_front();
        }
        state.left.push_back((names, Thumbnail { jpeg, coord }));
        state.last_box = Some(coord);
        m
    }

    #[cfg(test)]
    pub fn none_in_view(&self) -> bool {
        self.state.lock().unwrap().tracks.is_empty()
    }
}
