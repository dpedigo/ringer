//! The on-camera Reolink backend: the bridge runs on the camera and talks to
//! its hardware through the message bus (`--reolink-bus`).

use super::{bus, config, ctl, recovery, sd, settings, snap, speaker, store, wifi};
use crate::camera::settings::{Change, Image};
use crate::camera::{
    Camera, Capabilities, Event, RecordStream, Recording, RecordingSettings, SdCard, TalkSink,
    VideoSource,
};
use anyhow::Result;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use tokio::sync::mpsc::UnboundedSender;
use tokio::sync::watch;

pub struct Device {
    /// The message bus socket (`/dev/ROUT` on the camera).
    pub bus_path: String,
    bus: bus::Bus,
    image: Mutex<Image>,
    /// The SD card state from the storage module ([`watch_card`]).
    card: watch::Sender<Option<SdCard>>,
    /// The last full and sized snapshots and when they were taken. Protect
    /// asks for several cuts of one event at once; they share one JPEG, taken
    /// one request at a time (`device` hands a repeat request the same file,
    /// which the first reader deletes).
    last_snap: Arc<tokio::sync::Mutex<SnapCache>>,
    /// Wi-Fi credentials from the config file, applied once the bus is up.
    wifi: Option<wifi::Credentials>,
    rec_stream: Mutex<RecordStream>,
    /// Held across REC_TASK's read-modify-write: Protect's recording
    /// settings are applied in the background and may overlap.
    rec_task: tokio::sync::Mutex<()>,
    /// A firmware recovery PAK taken from the SD card before config parse,
    /// staged in the background once this Device's bus is connected.
    pending_upgrade: Option<recovery::PendingUpgrade>,
}

/// How long a snapshot answers further requests.
const SNAP_REUSE: Duration = Duration::from_secs(1);
/// How long to keep using full snapshots after the camera refused a sized one.
const SNAP_SIZED_RETRY: Duration = Duration::from_secs(60);

#[derive(Default)]
struct SnapCache {
    full: Option<(Instant, Vec<u8>)>,
    /// The last sized JPEG, its actual pixel size, and when it was taken.
    sized: Option<(Instant, Vec<u8>, (u32, u32))>,
    /// When a sized request failed; cuts use full snapshots for a while.
    sized_failed_at: Option<Instant>,
}

/// Drop the cached JPEGs once they're too old to share: a full one is a
/// large part of the camera's free memory.
fn expire(cache: Arc<tokio::sync::Mutex<SnapCache>>) {
    tokio::spawn(async move {
        tokio::time::sleep(SNAP_REUSE).await;
        let mut c = cache.lock().await;
        let old = |at: &Instant| at.elapsed() >= SNAP_REUSE;
        if c.full.as_ref().is_some_and(|(at, _)| old(at)) {
            c.full = None;
        }
        if c.sized.as_ref().is_some_and(|(at, ..)| old(at)) {
            c.sized = None;
        }
    });
}

impl Device {
    pub fn new(bus_path: String) -> Self {
        Device {
            bus_path,
            bus: bus::Bus::default(),
            image: Mutex::new(Image::default()),
            card: watch::channel(None).0,
            last_snap: Arc::default(),
            wifi: None,
            rec_stream: Mutex::new(RecordStream::Main),
            rec_task: tokio::sync::Mutex::new(()),
            pending_upgrade: None,
        }
    }

    /// Set the camera's Wi-Fi from the config file (if any) when the bus
    /// comes up. Without credentials the camera's Wi-Fi is left alone.
    pub fn set_wifi(&mut self, wifi: Option<wifi::Credentials>) {
        self.wifi = wifi;
    }

    pub fn bus(&self) -> &bus::Bus {
        &self.bus
    }

    pub fn set_pending_upgrade(&mut self, pending: recovery::PendingUpgrade) {
        self.pending_upgrade = Some(pending);
    }
}

/// Object types from the camera's supported AI, as the bridge names them
/// (`face` isn't sent to Protect).
fn detect_objects(supported_ai: &[&'static str]) -> Vec<&'static str> {
    ["person", "vehicle", "animal", "package"]
        .into_iter()
        .filter(|t| supported_ai.contains(t))
        .collect()
}

/// Query `MSG_STG_INFO_GET` and update the cached card state, logging when it
/// changes.
async fn refresh_card(bus: &bus::Bus, card: &watch::Sender<Option<SdCard>>) {
    match sd::card_info_bus(bus).await {
        Ok(now) => {
            if card.borrow().as_ref() == now.as_ref() {
                return;
            }
            match &now {
                Some(c) => tracing::info!(
                    mount = %c.mount_point,
                    size = c.size,
                    used = c.used,
                    "SD card mounted"
                ),
                None => tracing::info!("SD card unmounted"),
            }
            card.send_replace(now);
        }
        Err(e) => tracing::debug!("SD card state: {e:#}"),
    }
}

/// Keep `card` current: ask the storage module when the bus (re)connects and
/// after its broadcasts (one query for several queued), never on a timer.
async fn watch_card(bus: bus::Bus, card: watch::Sender<Option<SdCard>>) {
    let mut changes = bus.card_changed_watch();
    let mut conn = bus.connection_watch();
    if *conn.borrow_and_update() == 0 && conn.changed().await.is_err() {
        return;
    }
    loop {
        // Marked seen before asking: a broadcast that arrives during the query
        // may be newer than its answer, so it means asking again.
        conn.borrow_and_update();
        changes.borrow_and_update();
        refresh_card(&bus, &card).await;
        let changed = tokio::select! {
            r = changes.changed() => r,
            r = conn.changed() => r,
        };
        if changed.is_err() {
            return;
        }
    }
}

impl Camera for Device {
    fn capabilities(&self) -> Capabilities {
        // The stream buffer header carries the main stream's encoder, so the
        // hello can advertise H.265 only when video1 really is H.265.
        let main_codec = super::streambuf::probe_encoder(0, 0)
            .map_err(|e| tracing::debug!("stream buffer main encoder probe: {e:#}"))
            .map_or("h264", |c| c.name());
        Capabilities {
            settings: true,
            // Reolink's SetMask takes rectangles (settings.rs).
            privacy_masks: Some(settings::MASK_AREAS as u32),
            // `dvr.xml` is the same source `device_info` reads for its
            // supported AI, and unlike the bus it is available synchronously
            // before the first hello.
            objects: detect_objects(&store::dvr_supported_ai()),
            main_codec,
            main: config::encoder("mainStream"),
            sub: config::encoder("subStream"),
            sd_card: self.sd_card().is_some(),
        }
    }

    fn start(&self, events: UnboundedSender<Event>) {
        tokio::spawn(self.bus.clone().run(self.bus_path.clone(), events));
        let bus = self.bus.clone();
        tokio::spawn(async move {
            let d = config::retry(&bus, "read the camera's device info", || {
                store::device_info(&bus)
            })
            .await;
            tracing::info!(
                model = %d.model,
                firmware = %d.firmware_version,
                hardware = %d.hardware_version,
                serial = %d.serial,
                "camera device info"
            );
        });
        // Keep Reolink's firmware updates from replacing ours.
        tokio::spawn(config::hold_firmware(self.bus.clone()));
        if let Some(wifi) = self.wifi.clone() {
            tokio::spawn(wifi::apply_on_start(self.bus.clone(), wifi));
        }
        if let Some(pending) = self.pending_upgrade.clone() {
            let bus = self.bus.clone();
            tokio::spawn(async move {
                recovery::flash_pending(bus, pending).await;
            });
        }
        tokio::spawn(watch_card(self.bus.clone(), self.card.clone()));
    }

    /// The camera's own name, `DEV_NAME` over the bus, waited for up to 30 s
    /// so the first discovery/hello can introduce the camera by the name set
    /// in Reolink's app or by Protect's `SetDevName`. The bridge starts
    /// right after start_app, before `device` (which starts ~3 s later).
    async fn camera_name(&self) -> Option<String> {
        const NAME_WAIT: Duration = Duration::from_secs(30);
        let r = tokio::time::timeout(NAME_WAIT, async {
            config::wait_connected_for(&self.bus, NAME_WAIT).await?;
            store::device_name(&self.bus).await
        })
        .await;
        match r {
            Ok(Ok(name)) => Some(name),
            Ok(Err(e)) => {
                tracing::debug!("camera name over the bus: {e:#}");
                None
            }
            Err(_) => {
                tracing::warn!("camera name: timed out after {} s", NAME_WAIT.as_secs());
                None
            }
        }
    }

    fn serve_control(&self, path: &str) {
        let bus = self.bus.clone();
        let path = path.to_string();
        tokio::spawn(async move {
            if let Err(e) = ctl::serve_ctl(&path, bus).await {
                tracing::error!(path = %path, "control socket: {e:#}");
            }
        });
    }

    fn video(&self, key: &str) -> VideoSource {
        let stream = if key == "video1" { 0 } else { 1 };
        VideoSource::StreamBuffer { channel: 0, stream }
    }

    /// Taken when Protect asks, and for a detection's thumbnail
    /// (`protect::snapshot::keep_pictures`): `device` encodes a JPEG on each
    /// request, which pauses its bus task (0.14-0.41 s on the bench camera),
    /// the button's messages included, so there's no polling.
    async fn snapshot(&self) -> Option<Vec<u8>> {
        let mut last = self.last_snap.lock().await;
        if let Some((at, jpeg)) = &last.full {
            if at.elapsed() < SNAP_REUSE {
                return Some(jpeg.clone());
            }
        }
        let jpeg = snap::snap(&self.bus)
            .await
            .map_err(|e| tracing::warn!("reolink snapshot: {e:#}"))
            .ok()?;
        last.full = Some((Instant::now(), jpeg.clone()));
        expire(self.last_snap.clone());
        Some(jpeg)
    }

    /// A sized snapshot from `device`, shared by cuts whose source it covers;
    /// falls back to the full snapshot if the camera refuses a size (the
    /// emulated `device` does, `ret -831`).
    async fn snapshot_sized(&self, width: u32, height: u32) -> Option<Vec<u8>> {
        let mut last = self.last_snap.lock().await;
        if last
            .sized_failed_at
            .is_some_and(|at| at.elapsed() < SNAP_SIZED_RETRY)
        {
            drop(last);
            return self.snapshot().await;
        }
        if let Some((at, jpeg, (w, h))) = &last.sized {
            if at.elapsed() < SNAP_REUSE && *w >= width && *h >= height {
                return Some(jpeg.clone());
            }
        }
        match snap::snap_sized(&self.bus, width, height).await {
            Ok(jpeg) => {
                let dims = snap::jpeg_size(&jpeg).unwrap_or((width, height));
                last.sized = Some((Instant::now(), jpeg.clone(), dims));
                expire(self.last_snap.clone());
                Some(jpeg)
            }
            Err(e) => {
                tracing::debug!(
                    width,
                    height,
                    "reolink sized snapshot: {e:#}; using full snapshots for now"
                );
                last.sized_failed_at = Some(Instant::now());
                drop(last);
                self.snapshot().await
            }
        }
    }

    async fn reboot(&self) -> Result<()> {
        tracing::warn!("rebooting the Reolink");
        config::wait_connected(&self.bus).await?;
        store::reboot(&self.bus)
    }

    fn talk(&self) -> Option<Box<dyn TalkSink>> {
        if !self.bus.connected() {
            return None;
        }
        tracing::info!("TALKBACK: playing on the speaker");
        Some(Box::new(speaker::Speaker::start(self.bus.clone())))
    }

    async fn apply(&self, change: Change) -> Result<()> {
        let r = settings::apply(&self.bus, &change).await?;
        if let Some(img) = r.image {
            *self.image.lock().unwrap() = img;
        }
        if !r.failed.is_empty() {
            anyhow::bail!("reolink: rejected: {}", r.failed.join("; "));
        }
        Ok(())
    }

    fn image(&self) -> Image {
        self.image.lock().unwrap().clone()
    }

    fn sd_card(&self) -> Option<SdCard> {
        self.card.borrow().clone()
    }

    fn sd_card_watch(&self) -> Option<watch::Receiver<Option<SdCard>>> {
        Some(self.card.subscribe())
    }

    async fn unmount_sd(&self) -> Result<()> {
        sd::unmount_card()?;
        self.card.send_replace(None);
        tracing::info!("reolink: SD card unmounted");
        Ok(())
    }

    async fn format_sd(&self) -> Result<()> {
        config::wait_connected(&self.bus).await?;
        sd::format_card(&self.bus).await?;
        refresh_card(&self.bus, &self.card).await;
        tracing::info!("reolink: SD card format requested");
        Ok(())
    }

    async fn set_recording(&self, settings: RecordingSettings) -> Result<()> {
        if let Some(stream) = settings.stream {
            *self.rec_stream.lock().unwrap() = stream;
            tracing::info!(?stream, "reolink: recording stream");
        }
        if let Some(mode) = settings.mode {
            let _task = self.rec_task.lock().await;
            config::wait_connected(&self.bus).await?;
            sd::set_record_mode(&self.bus, mode).await?;
            tracing::info!(?mode, "reolink: set SD recording mode");
        }
        Ok(())
    }

    async fn recordings(&self, begin_ms: u64, end_ms: u64) -> Result<Vec<Recording>> {
        let Some(card) = self.sd_card() else {
            return Ok(Vec::new());
        };
        config::wait_connected(&self.bus).await?;
        let tz = match sd::timezone_from_bus(&self.bus).await {
            Ok(tz) => tz,
            Err(e) => {
                tracing::warn!("camera timezone over the bus: {e:#}; using /etc/localtime");
                sd::TimeZone::System
            }
        };
        let stream = *self.rec_stream.lock().unwrap();
        // A walk of the whole card: off the runtime's one thread.
        tokio::task::spawn_blocking(move || {
            sd::recordings_in(
                std::path::Path::new(&card.mount_point),
                begin_ms,
                end_ms,
                &tz,
                stream,
            )
        })
        .await
        .map_err(Into::into)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fsutil::TestDir;
    use crate::reolink::bus::fake_router::{serve, Seen};
    use crate::reolink::bus::TEST_BUS_LOCK;
    use tokio::sync::mpsc;

    /// Run `cam`'s bus and wait until it is up on the fake router just spawned.
    async fn run_bus(cam: &Device) -> mpsc::UnboundedReceiver<Event> {
        while !std::path::Path::new(&cam.bus_path).exists() {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        let (events, rx) = mpsc::unbounded_channel();
        tokio::spawn(cam.bus.clone().run(cam.bus_path.clone(), events));
        while !cam.bus.connected() {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        rx
    }

    /// A camera on a fake router that answers snapshots with one JPEG.
    struct Bench {
        cam: Device,
        seen: Arc<Mutex<Seen>>,
        _events: mpsc::UnboundedReceiver<Event>,
        _press: mpsc::UnboundedSender<()>,
        _dir: TestDir,
        _lock: tokio::sync::MutexGuard<'static, ()>,
    }

    impl Bench {
        async fn new(jpeg: &[u8], refuse_sized: bool) -> Bench {
            let lock = TEST_BUS_LOCK.lock().await;
            let dir = TestDir::new("device");
            let jpeg_path = dir.join("01_20261220052653062.jpg");
            std::fs::write(&jpeg_path, jpeg).unwrap();
            let sock = dir.join("bus");
            let seen = Arc::new(Mutex::new(Seen {
                snap_path: Some(jpeg_path.to_string_lossy().into_owned()),
                snap_refuse_sized: refuse_sized,
                ..Seen::default()
            }));
            let (press, press_rx) = mpsc::unbounded_channel();
            tokio::spawn(serve(sock.clone(), seen.clone(), press_rx));
            let cam = Device::new(sock.to_string_lossy().into_owned());
            Bench {
                _events: run_bus(&cam).await,
                cam,
                seen,
                _press: press,
                _dir: dir,
                _lock: lock,
            }
        }
    }

    #[test]
    fn detect_objects_follow_supported_ai() {
        assert_eq!(
            detect_objects(&["person", "vehicle", "animal"]),
            vec!["person", "vehicle", "animal"]
        );
        assert_eq!(
            detect_objects(&["face", "package", "vehicle"]),
            vec!["vehicle", "package"]
        );
        assert!(detect_objects(&[]).is_empty());
    }

    /// Protect asks for several cuts of one event at once. `device` answers a
    /// request right behind another with the same file, and the first reader's
    /// release deletes it, so the requests must share one snapshot.
    #[tokio::test]
    async fn concurrent_snapshots_share_one_bus_snapshot() {
        let jpeg = [0xff, 0xd8, 7, 7, 0xff, 0xd9];
        let bench = Bench::new(&jpeg, false).await;
        let (cam, seen) = (&bench.cam, &bench.seen);

        let (a, b, c) = tokio::join!(cam.snapshot(), cam.snapshot(), cam.snapshot());
        for got in [a, b, c] {
            assert_eq!(got.as_deref(), Some(&jpeg[..]));
        }
        assert_eq!(seen.lock().unwrap().snaps.len(), 1, "one bus snapshot");
    }

    /// A card broadcast during a card query may be newer than its answer: the
    /// card is asked again.
    #[tokio::test]
    async fn card_broadcast_during_a_query_is_not_lost() {
        use crate::reolink::bus::fake_router::serve_answers;
        use std::sync::atomic::{AtomicUsize, Ordering};
        let _test_lock = TEST_BUS_LOCK.lock().await;
        let dir = TestDir::new("card-watch");
        let sock = dir.join("bus");
        let cam = Device::new(sock.to_string_lossy().into_owned());
        let queries = Arc::new(AtomicUsize::new(0));
        let (bus, asked) = (cam.bus.clone(), queries.clone());
        tokio::spawn(serve_answers(sock, move |to, msg, _| {
            let card_query = (to, msg) == (sd::STG, sd::MSG_STG_INFO_GET);
            if card_query && asked.fetch_add(1, Ordering::SeqCst) == 0 {
                bus.card_changed();
            }
            async move { card_query.then(|| (0, vec![0; 0xa88])) }
        }));
        let _events = run_bus(&cam).await;
        tokio::spawn(watch_card(cam.bus.clone(), cam.card.clone()));
        tokio::time::timeout(Duration::from_secs(5), async {
            while queries.load(Ordering::SeqCst) < 2 {
                tokio::time::sleep(Duration::from_millis(10)).await;
            }
        })
        .await
        .expect("the card is asked again");
        tokio::time::sleep(Duration::from_millis(200)).await;
        assert_eq!(queries.load(Ordering::SeqCst), 2, "and not polled");
    }

    /// A 640x480 JPEG header (only the size matters to the cache).
    fn sub_jpeg() -> Vec<u8> {
        let mut b = vec![0xff, 0xd8, 0xff, 0xc0, 0x00, 0x11, 0x08];
        b.extend_from_slice(&480u16.to_be_bytes());
        b.extend_from_slice(&640u16.to_be_bytes());
        b.extend_from_slice(&[3, 1, 0x22, 0, 2, 0x11, 1, 3, 0x11, 1, 0xff, 0xd9]);
        b
    }

    /// Overlapping cuts of different requested sizes share one sized snapshot
    /// when the camera returns a frame that covers both.
    #[tokio::test]
    async fn concurrent_sized_snapshots_share_one_bus_snapshot() {
        let jpeg = sub_jpeg();
        let bench = Bench::new(&jpeg, false).await;
        let (cam, seen) = (&bench.cam, &bench.seen);

        let (a, b) = tokio::join!(cam.snapshot_sized(360, 360), cam.snapshot_sized(640, 360));
        assert_eq!(a.as_deref(), Some(&jpeg[..]));
        assert_eq!(b.as_deref(), Some(&jpeg[..]));
        let snaps = seen.lock().unwrap().snaps.clone();
        assert_eq!(snaps.len(), 1, "one bus snapshot");
        assert!(
            snaps[0] == snap::request_sized(360, 360) || snaps[0] == snap::request_sized(640, 360),
            "unexpected sized request"
        );
    }

    /// A refused sized request falls back to the full snapshot.
    #[tokio::test]
    async fn sized_snapshot_falls_back_to_full() {
        let jpeg = sub_jpeg();
        let bench = Bench::new(&jpeg, true).await;
        let (cam, seen) = (&bench.cam, &bench.seen);

        let got = cam.snapshot_sized(640, 360).await.unwrap();
        assert_eq!(got, jpeg);
        let snaps = seen.lock().unwrap().snaps.clone();
        assert_eq!(snaps.len(), 2);
        assert_eq!(snaps[0], snap::request_sized(640, 360));
        assert_eq!(snaps[1], snap::request());
        // Within the cooldown, cuts reuse the full snapshot instead of
        // trying a sized request again.
        let again = cam.snapshot_sized(360, 360).await.unwrap();
        assert_eq!(again, jpeg);
        assert_eq!(seen.lock().unwrap().snaps.len(), 2);
        // Too old to share: freed.
        tokio::time::sleep(SNAP_REUSE + Duration::from_millis(200)).await;
        assert!(cam.last_snap.lock().await.full.is_none());
    }
}
