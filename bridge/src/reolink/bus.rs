//! The camera's internal message bus (`router`, `/dev/ROUT`): receive motion,
//! AI detections and the doorbell button the moment `device` broadcasts them,
//! instead of polling the HTTP API. Tested against the stock router under qemu
//! (`firmware/sandbox/`).
//!
//! The stock router accepts a plain client only as module 144, and only one
//! at a time.
//!
//! The bridge registers in module slot 144 (`AMEM`), unused by the stock
//! processes, for the event broadcasts, answers any request with an ack, and
//! sends the router a heartbeat every 10 s. Other parts of the bridge send
//! their own requests to stock modules over the same connection with
//! [`Bus::request`] and [`Bus::post`] (two-way talk to `device`, the config
//! store).
//!
//! `device` broadcasts 8011 only when its state word changes, so boxes aren't
//! refreshed while a type stays detected.
//!
//! Detections use the largest active 8011 box per type, normalised by the
//! 544x416 AI frame; on the bench camera such a box framed the person in a
//! 2560x1920 snapshot. A person standing still is reported for about 5 s, then
//! cleared while still in view, and reported again when they move. Covering and
//! uncovering the lens sends 9103 mode 1 then 0 (each `stat` 1), each followed
//! by a `stat` 0 repeat.

use anyhow::{bail, Context, Result};
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::Duration;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::unix::{OwnedReadHalf, OwnedWriteHalf};
use tokio::net::UnixStream;
use tokio::sync::mpsc::UnboundedSender;
use tokio::sync::{mpsc, oneshot, watch};

use super::le;
use super::sd::MSG_STG_MOUNT_INFO_NOTIFY;
use crate::camera::{BBox, Event};

const MAGIC: u32 = 0xa5f32c6d;
/// Our module id: a slot no stock process uses.
const ME: u32 = 144;
const ROUTER: u32 = 51;
/// Request flag: the sender waits for an ack.
const FLAG_REQUEST: u32 = 2;
const NO_REPLY: u32 = u32::MAX;
const HEADER: usize = 36;
const MAX_DATA: usize = 32 * 1024;

const MSG_APP_REG: u32 = 2;
const MSG_APP_HB: u32 = 5;
pub const MSG_MD: u32 = 8005;
pub const MSG_AI: u32 = 8011;
/// `MSG_SYS_DOORBELL_BTN_NOTIFY`, `{u32 channel, u32 state}`: 1 a short
/// press, 2 held over 200 ms, 0 released.
pub const MSG_DOORBELL: u32 = 14016;
/// `MSG_IPS_CBW_MODIFY` (sic): `device`'s ISP module broadcasts it when the
/// image switches between colour and black & white, and again whenever a
/// module comes online (so we get the current state once registered).
/// 8 bytes `{u32 mode, u32 stat}`; no channel field.
/// `stat` is the device's transient event flag (1 on a change, 0 after 8 s);
/// only `mode` is the day/night state.
pub const MSG_CBW: u32 = 9103;
/// `MSG_IPS_CBW_MODIFY` mode for black & white (IR, night). 0 is colour and 2
/// colour while dark (colour forced); 4 is the uninitialised sentinel and is
/// not broadcast.
const CBW_NIGHT: u32 = 1;
const WANT: [u32; 5] = [
    MSG_AI,
    MSG_MD,
    MSG_DOORBELL,
    MSG_CBW,
    MSG_STG_MOUNT_INFO_NOTIFY,
];

/// AI state bit -> Protect smart-detect type (bit 20, face, isn't sent).
const AI_BITS: [(u32, &str); 4] = [
    (18, "person"),
    (19, "vehicle"),
    (22, "animal"),
    (24, "package"),
];

/// The five 256-byte per-type AI buffers in `MSG_ENC_AI_STAT_MODIFY`, in
/// payload order: person @16, vehicle @272, dog/cat @528, face @784 (not
/// sent to Protect), package @1040.
const AI_BUFFERS: [(&str, usize); 4] = [
    ("person", 16),
    ("vehicle", 272),
    ("animal", 528),
    ("package", 1040),
];
/// Layout of one AI buffer (device's `FUN_000279f0`/`FUN_0002b620`): u16
/// source width @0, u16 source height @2, u32 count @24, up to 16 records of
/// 14 bytes from @28. A record is x1,y1,x2,y2 (four u16), score (u16), class
/// (u16), and a state byte at +12 (the device requires it nonzero).
const AI_WIDTH: usize = 0;
const AI_HEIGHT: usize = 2;
const AI_COUNT: usize = 24;
const AI_RECORDS: usize = 28;
const AI_RECORD_LEN: usize = 14;
const AI_MAX_RECORDS: usize = 16;
const AI_STATE: usize = 12;
const AI_BUFFER_LEN: usize = 256;

/// Boxes from one 256-byte AI buffer, normalised to 0..1.
fn parse_ai_buffer(buf: &[u8]) -> Vec<BBox> {
    if buf.len() < AI_BUFFER_LEN {
        return Vec::new();
    }
    let w = le::u16_at(buf, AI_WIDTH) as f32;
    let h = le::u16_at(buf, AI_HEIGHT) as f32;
    if w <= 0.0 || h <= 0.0 {
        return Vec::new();
    }
    let count = u32::from_le_bytes(buf[AI_COUNT..AI_COUNT + 4].try_into().unwrap()) as usize;
    let mut out = Vec::new();
    for i in 0..count.min(AI_MAX_RECORDS) {
        let at = AI_RECORDS + i * AI_RECORD_LEN;
        if at + AI_RECORD_LEN > buf.len() {
            break;
        }
        let r = &buf[at..at + AI_RECORD_LEN];
        if r[AI_STATE] == 0 {
            continue;
        }
        let x1 = le::u16_at(r, 0) as f32;
        let y1 = le::u16_at(r, 2) as f32;
        let x2 = le::u16_at(r, 4) as f32;
        let y2 = le::u16_at(r, 6) as f32;
        let xmin = x1.min(x2).clamp(0.0, w);
        let xmax = x1.max(x2).clamp(0.0, w);
        let ymin = y1.min(y2).clamp(0.0, h);
        let ymax = y1.max(y2).clamp(0.0, h);
        if xmax <= xmin || ymax <= ymin {
            continue;
        }
        out.push(BBox {
            x: xmin / w,
            y: ymin / h,
            w: (xmax - xmin) / w,
            h: (ymax - ymin) / h,
        });
    }
    out
}

/// The boxes in an `MSG_ENC_AI_STAT_MODIFY` payload, per Protect type.
fn parse_ai_boxes(data: &[u8]) -> Vec<(&'static str, BBox)> {
    let mut out = Vec::new();
    for (obj, offset) in AI_BUFFERS {
        let Some(buf) = data.get(offset..offset + AI_BUFFER_LEN) else {
            continue;
        };
        out.extend(parse_ai_buffer(buf).into_iter().map(|b| (obj, b)));
    }
    out
}

/// One bus frame: the 36-byte header and the message it carries.
#[derive(Debug, PartialEq)]
pub struct Frame {
    /// Sequence number; [`NO_REPLY`] for posts and broadcasts.
    pub seq: u32,
    pub flag: u32,
    pub from: u32,
    pub to: u32,
    pub is_ack: bool,
    pub ret: i32,
    pub msg: u32,
    pub mask: u64,
    pub data: Vec<u8>,
}

impl Frame {
    /// A request to the router (registration, heartbeat).
    fn request(seq: u32, msg: u32, data: Vec<u8>) -> Frame {
        Frame::to(ROUTER, seq, FLAG_REQUEST, msg, data)
    }

    /// A message from us to module `to`: a request (flag 2, `seq` comes back
    /// in the ack) or a post (flag 0, no reply).
    fn to(to: u32, seq: u32, flag: u32, msg: u32, data: Vec<u8>) -> Frame {
        Frame {
            seq,
            flag,
            from: ME,
            to,
            is_ack: false,
            ret: 0,
            msg,
            mask: u64::MAX,
            data,
        }
    }

    fn ack_for(req: &Frame) -> Frame {
        Frame {
            seq: req.seq,
            flag: 0,
            from: 0,
            to: 0,
            is_ack: true,
            ret: 0,
            msg: req.msg,
            mask: req.mask,
            data: Vec::new(),
        }
    }

    pub fn encode(&self) -> Vec<u8> {
        // Message: u32 id, u32 pad, u64 channel mask, u32 length, data; its
        // length counts 24 bytes of header (the C struct's padded size).
        let body_len = 24 + self.data.len();
        let mut b = Vec::with_capacity(HEADER + body_len);
        for w in [
            MAGIC,
            self.seq,
            0,
            self.flag,
            self.from,
            self.to,
            u32::from(self.is_ack),
            self.ret as u32,
            body_len as u32,
        ] {
            b.extend_from_slice(&w.to_le_bytes());
        }
        b.extend_from_slice(&self.msg.to_le_bytes());
        b.extend_from_slice(&[0; 4]);
        b.extend_from_slice(&self.mask.to_le_bytes());
        b.extend_from_slice(&(self.data.len() as u32).to_le_bytes());
        b.extend_from_slice(&self.data);
        b.resize(HEADER + body_len, 0);
        b
    }

    fn body_len(h: &[u8; HEADER]) -> Result<usize> {
        anyhow::ensure!(
            le::u32_at(h, 0) == MAGIC,
            "bad magic {:#x}",
            le::u32_at(h, 0)
        );
        let n = le::u32_at(h, 32) as usize;
        anyhow::ensure!((20..=MAX_DATA + 24).contains(&n), "bad length {n}");
        Ok(n)
    }

    fn decode(h: &[u8; HEADER], body: &[u8]) -> Result<Frame> {
        let len = (le::u32_at(body, 16) as usize).min(body.len().saturating_sub(20));
        Ok(Frame {
            seq: le::u32_at(h, 4),
            flag: le::u32_at(h, 12),
            from: le::u32_at(h, 16),
            to: le::u32_at(h, 20),
            is_ack: le::u32_at(h, 24) == 1,
            ret: le::u32_at(h, 28) as i32,
            msg: le::u32_at(body, 0),
            mask: u64::from_le_bytes(body[8..16].try_into()?),
            data: body[20..20 + len].to_vec(),
        })
    }
}

/// Everything we register for: the events, and the config NOTIFYs the
/// config store pushes (store.rs keeps them for families without a GET).
fn wanted() -> Vec<u32> {
    WANT.iter()
        .copied()
        .chain(super::store::notifies())
        .collect()
}

/// `MSG_APP_REG` payload: u32 -1, u32 module, 8 zero bytes, then the
/// capability record: u32 module, u32 count, and one 24-byte entry
/// `{u32 msg, u32 pad, u64 channel mask, u32 flags, u32 pad}` per message.
fn registration(msgs: &[u32]) -> Vec<u8> {
    let mut b = Vec::with_capacity(2616);
    for w in [u32::MAX, ME, 0, 0, ME, msgs.len() as u32] {
        b.extend_from_slice(&w.to_le_bytes());
    }
    for m in msgs {
        b.extend_from_slice(&m.to_le_bytes());
        b.extend_from_slice(&[0; 4]);
        b.extend_from_slice(&u64::MAX.to_le_bytes());
        b.extend_from_slice(&[0; 8]);
    }
    b.resize(2616, 0);
    b
}

/// `{u32 channel, u32 state}`, the start of all three messages we take.
fn channel_state(data: &[u8]) -> Option<(u32, u32)> {
    (data.len() >= 8).then(|| (le::u32_at(data, 0), le::u32_at(data, 4)))
}

/// Night (true) or day from a `MSG_IPS_CBW_MODIFY` payload's mode (the first
/// word); None for "not known yet" or a short payload.
fn cbw_night(data: &[u8]) -> Option<bool> {
    let mode = (data.len() >= 8).then(|| le::u32_at(data, 0))?;
    match mode {
        CBW_NIGHT => Some(true),
        0 | 2 => Some(false),
        _ => None,
    }
}

/// Protect object types on/off from an AI state word.
fn ai_objects(state: u32) -> Vec<(&'static str, bool)> {
    AI_BITS
        .iter()
        .map(|(bit, obj)| (*obj, state & (1 << bit) != 0))
        .collect()
}

/// Payload for the log: hex with trailing zeros trimmed (the 1320-byte AI
/// message is mostly zeros).
fn hex(data: &[u8]) -> String {
    const DIGITS: &[u8; 16] = b"0123456789abcdef";
    let end = data.iter().rposition(|&b| b != 0).map_or(0, |i| i + 1);
    let mut s = String::with_capacity(end * 2);
    for &b in &data[..end] {
        s.push(DIGITS[(b >> 4) as usize] as char);
        s.push(DIGITS[(b & 0x0f) as usize] as char);
    }
    s
}

#[derive(Clone, Copy)]
enum Direction {
    In,
    Out,
}

/// One protocol frame queued for logging. Formatting (including hex) and the
/// tracing subscriber run on a dedicated thread so a slow subscriber or a 15 KB
/// config NOTIFY cannot stall the bus task reading the next frame or matching
/// an ack.
struct LogEntry {
    dir: Direction,
    msg: u32,
    from: u32,
    to: u32,
    seq: u32,
    flag: u32,
    is_ack: bool,
    ret: i32,
    data: Vec<u8>,
}

impl LogEntry {
    fn emit(&self) {
        match self.dir {
            Direction::In => tracing::debug!(
                msg = self.msg,
                from = self.from,
                seq = self.seq,
                flag = self.flag,
                ack = self.is_ack,
                ret = self.ret,
                len = self.data.len(),
                data = %hex(&self.data),
                "bus <-"
            ),
            Direction::Out => tracing::debug!(
                msg = self.msg,
                to = self.to,
                seq = self.seq,
                ack = self.is_ack,
                ret = self.ret,
                len = self.data.len(),
                data = %hex(&self.data),
                "bus ->"
            ),
        }
    }
}

/// Frames queued for the bus log thread before they are dropped (and
/// counted).
const LOG_QUEUE: usize = 256;
/// Payload bytes queued for the bus log thread before frames are dropped:
/// config notifies are up to ~15 KB, so a count alone could hold megabytes.
/// In hex this is the stdout log's own budget (`log::DEFAULT_QUEUE_BYTES`).
const LOG_QUEUE_BYTES: usize = 512 * 1024;

/// The bus's protocol logger. Bounded by frames and by payload bytes: when
/// either is full frames are dropped and counted. The thread captures the
/// current tracing dispatcher so tests with a thread-local subscriber see the
/// same logs.
#[derive(Clone)]
struct Logger {
    tx: mpsc::Sender<LogEntry>,
    dropped: Arc<AtomicU64>,
    queued_bytes: Arc<AtomicUsize>,
    debug: bool,
}

impl Logger {
    fn spawn() -> Logger {
        let (tx, mut rx) = mpsc::channel::<LogEntry>(LOG_QUEUE);
        let dropped = Arc::new(AtomicU64::new(0));
        let dropped_w = dropped.clone();
        let queued_bytes = Arc::new(AtomicUsize::new(0));
        let queued_w = queued_bytes.clone();
        let dispatch = tracing::dispatcher::get_default(|d| d.clone());
        let debug = tracing::dispatcher::with_default(&dispatch, || {
            tracing::enabled!(tracing::Level::DEBUG)
        });
        std::thread::Builder::new()
            .name("bus-log".into())
            .spawn(move || {
                tracing::dispatcher::with_default(&dispatch, || {
                    while let Some(entry) = rx.blocking_recv() {
                        entry.emit();
                        queued_w.fetch_sub(entry.data.len(), Ordering::Relaxed);
                        let n = dropped_w.swap(0, Ordering::Relaxed);
                        if n > 0 {
                            tracing::warn!(dropped = n, "bus log queue full; dropped frames");
                        }
                    }
                });
            })
            .expect("spawn bus log thread");
        Logger {
            tx,
            dropped,
            queued_bytes,
            debug,
        }
    }

    fn frame(&self, dir: Direction, f: &Frame) {
        if !self.debug {
            return;
        }
        let len = f.data.len();
        if self.queued_bytes.fetch_add(len, Ordering::Relaxed) + len > LOG_QUEUE_BYTES {
            self.queued_bytes.fetch_sub(len, Ordering::Relaxed);
            self.dropped.fetch_add(1, Ordering::Relaxed);
            return;
        }
        let mut data = f.data.clone();
        super::wifi::redact_log(f.msg, &mut data);
        let entry = LogEntry {
            dir,
            msg: f.msg,
            from: f.from,
            to: f.to,
            seq: f.seq,
            flag: f.flag,
            is_ack: f.is_ack,
            ret: f.ret,
            data,
        };
        match self.tx.try_send(entry) {
            Ok(()) => {}
            Err(mpsc::error::TrySendError::Full(_)) => {
                self.queued_bytes.fetch_sub(len, Ordering::Relaxed);
                self.dropped.fetch_add(1, Ordering::Relaxed);
            }
            Err(mpsc::error::TrySendError::Closed(_)) => {
                self.queued_bytes.fetch_sub(len, Ordering::Relaxed);
            }
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Ack {
    pub ret: i32,
    pub data: Vec<u8>,
}

/// A message another part of the bridge wants sent to a stock module.
struct Outgoing {
    to: u32,
    msg: u32,
    data: Vec<u8>,
    /// Some for a request (the ack goes here), None for a post.
    reply: Option<oneshot::Sender<Ack>>,
}

/// The bridge's place on the bus: what the rest of the bridge sends through
/// it and asks of it. [`Bus::run`] keeps the connection up. Clones share it.
#[derive(Clone)]
pub struct Bus(Arc<Inner>);

struct Inner {
    /// Our requests and posts, to the running connection.
    outbox: mpsc::UnboundedSender<Outgoing>,
    /// The outbox's other end, until [`Bus::run`] takes it.
    inbox: Mutex<Option<mpsc::UnboundedReceiver<Outgoing>>>,
    registered: AtomicBool,
    /// Doorbell presses seen. `device` closes the speaker's talk handles on a
    /// press and drops talk audio for 5.3 s; talk watches this to open the
    /// speaker again.
    presses: AtomicU64,
    /// The last config NOTIFY of each family, by notify id (store.rs).
    notifies: Mutex<HashMap<u32, Vec<u8>>>,
    /// Registration count, bumped whenever the bus (re)connects.
    connection: watch::Sender<u64>,
    /// `MSG_STG_MOUNT_INFO_NOTIFY` and `MSG_STG_STAT_NOTIFY` broadcast count.
    sd_changed: watch::Sender<u64>,
    logger: OnceLock<Logger>,
    /// How often we heartbeat the router, in ms (10 s; shorter in tests).
    heartbeat_ms: AtomicU64,
}

impl Default for Bus {
    fn default() -> Self {
        let (outbox, inbox) = mpsc::unbounded_channel();
        Bus(Arc::new(Inner {
            outbox,
            inbox: Mutex::new(Some(inbox)),
            registered: AtomicBool::new(false),
            presses: AtomicU64::new(0),
            notifies: Mutex::new(HashMap::new()),
            connection: watch::channel(0).0,
            sd_changed: watch::channel(0).0,
            logger: OnceLock::new(),
            heartbeat_ms: AtomicU64::new(10_000),
        }))
    }
}

impl Bus {
    /// Heartbeat every `every` instead of 10 s, so tests needn't wait.
    #[cfg(test)]
    pub(crate) fn set_heartbeat(&self, every: Duration) {
        self.0
            .heartbeat_ms
            .store(every.as_millis() as u64, Ordering::Relaxed);
    }

    pub fn doorbell_presses(&self) -> u64 {
        self.0.presses.load(Ordering::Relaxed)
    }

    /// Whether the bus is up (connected and registered), so
    /// [`Bus::request`] can work.
    pub fn connected(&self) -> bool {
        self.0.registered.load(Ordering::Relaxed)
    }

    /// Watch registrations: the value increases by one whenever the bus
    /// connects or reconnects, so a change means the connection is new.
    pub fn connection_watch(&self) -> watch::Receiver<u64> {
        self.0.connection.subscribe()
    }

    /// Watch SD-card broadcasts (`MSG_STG_MOUNT_INFO_NOTIFY`,
    /// `MSG_STG_STAT_NOTIFY`): the value increases by one for each. The bus
    /// doesn't query the card itself; the caller asks the storage module
    /// (`MSG_STG_INFO_GET`).
    pub fn sd_changed_watch(&self) -> watch::Receiver<u64> {
        self.0.sd_changed.subscribe()
    }

    fn logger(&self) -> Logger {
        self.0.logger.get_or_init(Logger::spawn).clone()
    }

    fn enqueue(&self, o: Outgoing) -> Result<()> {
        anyhow::ensure!(self.connected(), "bus not connected");
        self.0.outbox.send(o).ok().context("bus task gone")
    }

    /// Send `msg` to module `to` as a request and wait up to `timeout` for
    /// its ack. Fails if the bus is down, the connection drops meanwhile, or
    /// no ack comes in time.
    pub async fn request(
        &self,
        to: u32,
        msg: u32,
        data: Vec<u8>,
        timeout: Duration,
    ) -> Result<Ack> {
        let (tx, rx) = oneshot::channel();
        self.enqueue(Outgoing {
            to,
            msg,
            data,
            reply: Some(tx),
        })?;
        tokio::time::timeout(timeout, rx)
            .await
            .with_context(|| format!("bus: no ack for {msg} from {to}"))?
            .with_context(|| format!("bus: lost the connection waiting for {msg}"))
    }

    pub fn post(&self, to: u32, msg: u32, data: Vec<u8>) -> Result<()> {
        self.enqueue(Outgoing {
            to,
            msg,
            data,
            reply: None,
        })
    }

    /// Keep `msg` if it is a config NOTIFY (every message received comes here).
    pub(super) fn notified(&self, msg: u32, data: &[u8]) {
        if super::store::notifies().any(|n| n == msg) {
            self.0.notifies.lock().unwrap().insert(msg, data.to_vec());
        }
    }

    pub(super) fn last_notify(&self, msg: u32) -> Option<Vec<u8>> {
        self.0.notifies.lock().unwrap().get(&msg).cloned()
    }

    /// Keep a bus subscription up and send its broadcasts on as `events`.
    /// Once per bus: a second call returns at once.
    pub async fn run(self, path: String, events: UnboundedSender<Event>) {
        let Some(mut out) = self.0.inbox.lock().unwrap().take() else {
            return tracing::error!("bus: already running");
        };
        let mut d = Detections {
            bus: self.clone(),
            events,
            motion: false,
            objects: ai_objects(0),
            boxes: Vec::new(),
            ringing: false,
        };
        let mut backoff = 1;
        loop {
            match session(&path, &mut d, &mut out, &mut backoff).await {
                Ok(()) => backoff = 1,
                Err(e) => tracing::warn!("{e:#}; retrying in {backoff}s"),
            }
            d.reset();
            tokio::time::sleep(Duration::from_secs(backoff)).await;
            backoff = (backoff * 2).min(10);
        }
    }
}

/// Read one frame. Not cancel-safe (a half-read frame is lost), so after
/// registration it runs in its own task, never inside `select!`.
async fn read_frame(r: &mut OwnedReadHalf) -> Result<Frame> {
    let mut h = [0u8; HEADER];
    r.read_exact(&mut h).await.context("bus read")?;
    let mut body = vec![0u8; Frame::body_len(&h)?];
    r.read_exact(&mut body).await.context("bus read")?;
    Frame::decode(&h, &body)
}

struct Writer {
    w: OwnedWriteHalf,
    seq: u32,
    log: Option<Logger>,
}

impl Writer {
    fn next_seq(&mut self) -> u32 {
        self.seq = self.seq.wrapping_add(1);
        self.seq
    }

    fn log_frame(&self, dir: Direction, f: &Frame) {
        if let Some(log) = &self.log {
            log.frame(dir, f);
        }
    }

    async fn send(&mut self, f: &Frame) -> Result<()> {
        self.log_frame(Direction::Out, f);
        self.w.write_all(&f.encode()).await.context("bus write")
    }

    async fn ack_if_asked(&mut self, f: &Frame) -> Result<()> {
        if !f.is_ack && f.flag == FLAG_REQUEST && f.seq != NO_REPLY {
            self.send(&Frame::ack_for(f)).await?;
        }
        Ok(())
    }
}

struct Conn {
    r: OwnedReadHalf,
    w: Writer,
}

impl Conn {
    /// Send a request and wait for its ack; return the ack's code. Anything
    /// else arriving meanwhile is acked if it asks for one, and dropped unless
    /// it is a config NOTIFY: the store pushes those before it acks our
    /// registration (only used before we're registered).
    async fn call(&mut self, bus: &Bus, msg: u32, data: Vec<u8>) -> Result<i32> {
        let seq = self.w.next_seq();
        self.w.send(&Frame::request(seq, msg, data)).await?;
        let wait = async {
            loop {
                let f = read_frame(&mut self.r).await?;
                self.w.log_frame(Direction::In, &f);
                if f.is_ack && f.seq == seq && f.msg == msg {
                    return Ok(f.ret);
                }
                self.w.ack_if_asked(&f).await?;
                bus.notified(f.msg, &f.data);
            }
        };
        tokio::time::timeout(Duration::from_secs(10), wait)
            .await
            .context("bus: no ack from router")?
    }
}

/// What the bus has told us, sent on as the camera's events.
struct Detections {
    bus: Bus,
    events: UnboundedSender<Event>,
    motion: bool,
    objects: Vec<(&'static str, bool)>,
    boxes: Vec<(&'static str, BBox)>,
    ringing: bool,
}

impl Detections {
    fn apply(&mut self, f: &Frame) {
        if f.msg == MSG_STG_MOUNT_INFO_NOTIFY || f.msg == super::sd::MSG_STG_STAT_NOTIFY {
            self.bus
                .0
                .sd_changed
                .send_modify(|n| *n = n.wrapping_add(1));
            return;
        }
        if f.msg == MSG_CBW {
            if let Some(night) = cbw_night(&f.data) {
                let _ = self.events.send(Event::Night(night));
            }
            return;
        }
        let Some((channel, state)) = channel_state(&f.data) else {
            return;
        };
        if channel != 0 {
            return;
        }
        match f.msg {
            MSG_MD => self.motion = state != 0,
            MSG_AI => {
                // A nonzero state with no known type bit changes nothing, as
                // in the camera's own GetAiState.
                if state != 0 && AI_BITS.iter().all(|(b, _)| state & (1 << b) == 0) {
                    tracing::info!(
                        state = format!("{state:#x}"),
                        "bus: AI state with no known type"
                    );
                    return;
                }
                self.objects = ai_objects(state);
                self.boxes = parse_ai_boxes(&f.data)
                    .into_iter()
                    .filter(|(obj, _)| self.objects.iter().any(|(k, on)| k == obj && *on))
                    .collect();
            }
            MSG_DOORBELL => {
                let pressed = state > 0;
                if pressed && !self.ringing {
                    self.bus.0.presses.fetch_add(1, Ordering::Relaxed);
                    let _ = self.events.send(Event::Ring);
                }
                self.ringing = pressed;
                return;
            }
            _ => return,
        }
        self.detect();
    }

    fn detect(&self) {
        let ev = Event::Detect {
            motion: self.motion,
            objects: self.objects.clone(),
            boxes: self.boxes.clone(),
        };
        let _ = self.events.send(ev);
    }

    /// Lost the bus: close any open events instead of leaving them on.
    fn reset(&mut self) {
        self.motion = false;
        self.objects = ai_objects(0);
        self.boxes.clear();
        self.ringing = false;
        self.detect();
    }
}

async fn session(
    path: &str,
    d: &mut Detections,
    out: &mut mpsc::UnboundedReceiver<Outgoing>,
    backoff: &mut u64,
) -> Result<()> {
    let s = UnixStream::connect(path)
        .await
        .with_context(|| format!("connecting to {path}"))?;
    let (r, w) = s.into_split();
    let mut c = Conn {
        r,
        w: Writer {
            w,
            seq: 0,
            log: Some(d.bus.logger()),
        },
    };
    // Unregistered, the heartbeat's ack is -1; that's expected.
    let hb = c
        .call(&d.bus, MSG_APP_HB, ME.to_le_bytes().to_vec())
        .await?;
    tracing::debug!(ret = hb, "bus: first heartbeat");
    let reg = c.call(&d.bus, MSG_APP_REG, registration(&wanted())).await?;
    if reg != 0 {
        bail!("router refused registration (ret {reg})");
    }
    tracing::info!(
        path,
        module = ME,
        "bus: registered for motion, AI, doorbell, day/night, SD mount and config notifies"
    );
    *backoff = 1;

    // Anything queued while we were down is stale (talk audio): drop it.
    while out.try_recv().is_ok() {}
    let registered = d.bus.clone();
    registered.0.registered.store(true, Ordering::Relaxed);
    registered
        .0
        .connection
        .send_modify(|n| *n = n.wrapping_add(1));
    let r = serve(c, d, out).await;
    registered.0.registered.store(false, Ordering::Relaxed);
    r
}

/// The registered connection: heartbeats, broadcasts in, our requests out.
async fn serve(
    c: Conn,
    d: &mut Detections,
    out: &mut mpsc::UnboundedReceiver<Outgoing>,
) -> Result<()> {
    let Conn { mut r, w: mut c } = c;
    let log = c.log.clone();
    let (frames_tx, mut frames) = mpsc::channel::<Result<Frame>>(64);
    let reader = tokio::spawn(async move {
        loop {
            let f = read_frame(&mut r).await;
            if let (Ok(frame), Some(log)) = (&f, &log) {
                log.frame(Direction::In, frame);
            }
            let failed = f.is_err();
            if frames_tx.send(f).await.is_err() || failed {
                return;
            }
        }
    });
    let r = serve_loop(&mut c, d, out, &mut frames).await;
    reader.abort();
    r
}

async fn serve_loop(
    c: &mut Writer,
    d: &mut Detections,
    out: &mut mpsc::UnboundedReceiver<Outgoing>,
    frames: &mut mpsc::Receiver<Result<Frame>>,
) -> Result<()> {
    let mut beat = tokio::time::interval(Duration::from_millis(
        d.bus.0.heartbeat_ms.load(Ordering::Relaxed),
    ));
    beat.tick().await;
    let mut pending: Option<u32> = None;
    // Our requests waiting for an ack, by sequence number.
    let mut waiting: HashMap<u32, (u32, oneshot::Sender<Ack>)> = HashMap::new();
    loop {
        tokio::select! {
            Some(o) = out.recv() => {
                let (seq, flag) = match o.reply {
                    Some(reply) => {
                        // Forget callers that gave up (timed out).
                        waiting.retain(|_, (_, r)| !r.is_closed());
                        let seq = c.next_seq();
                        waiting.insert(seq, (o.msg, reply));
                        (seq, FLAG_REQUEST)
                    }
                    None => (NO_REPLY, 0),
                };
                c.send(&Frame::to(o.to, seq, flag, o.msg, o.data)).await?;
            }
            _ = beat.tick() => {
                if let Some(seq) = pending {
                    bail!("router didn't ack heartbeat {seq}");
                }
                let seq = c.next_seq();
                pending = Some(seq);
                let f = Frame::request(seq, MSG_APP_HB, ME.to_le_bytes().to_vec());
                c.send(&f).await?;
            }
            f = frames.recv() => {
                let f = f.context("bus reader stopped")??;
                if f.is_ack {
                    if let Some((msg, reply)) = waiting.remove(&f.seq) {
                        if msg == f.msg {
                            let _ = reply.send(Ack { ret: f.ret, data: f.data });
                            continue;
                        }
                        waiting.insert(f.seq, (msg, reply));
                    }
                    if f.msg == MSG_APP_HB && Some(f.seq) == pending {
                        pending = None;
                        if f.ret != 0 {
                            bail!("router dropped our registration (heartbeat ret {})", f.ret);
                        }
                    }
                    continue;
                }
                c.ack_if_asked(&f).await?;
                d.bus.notified(f.msg, &f.data);
                d.apply(&f);
            }
        }
    }
}

/// Serialises tests that start a `Bus` logger: tracing's scoped-subscriber
/// callsite interest cache is process-global and not safe across threads.
#[cfg(test)]
pub(crate) static TEST_BUS_LOCK: tokio::sync::Mutex<()> = tokio::sync::Mutex::const_new(());

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frame_round_trip() {
        let f = Frame::request(7, MSG_APP_HB, ME.to_le_bytes().to_vec());
        let b = f.encode();
        assert_eq!(b.len(), 36 + 24 + 4);
        assert_eq!(&b[..4], &MAGIC.to_le_bytes());
        assert_eq!(le::u32_at(&b, 32), 28); // body: 24 + 4 data
        let h: [u8; HEADER] = b[..HEADER].try_into().unwrap();
        assert_eq!(Frame::body_len(&h).unwrap(), 28);
        assert_eq!(Frame::decode(&h, &b[HEADER..]).unwrap(), f);
    }

    #[test]
    fn decodes_a_broadcast_from_the_stock_router() {
        // As received from rpctool -b -c 8011 under qemu (firmware/sandbox/).
        let mut b = Vec::new();
        for w in [MAGIC, NO_REPLY, 0, 0, 61, 144, 0, 0, 32] {
            b.extend_from_slice(&w.to_le_bytes());
        }
        b.extend_from_slice(&MSG_AI.to_le_bytes());
        b.extend_from_slice(&[0; 4]);
        b.extend_from_slice(&u64::MAX.to_le_bytes());
        b.extend_from_slice(&8u32.to_le_bytes());
        b.extend_from_slice(&[0, 0, 0, 0, 0, 0, 0x04, 0]); // channel 0, bit 18
        let h: [u8; HEADER] = b[..HEADER].try_into().unwrap();
        let f = Frame::decode(&h, &b[HEADER..]).unwrap();
        assert_eq!(
            (f.msg, f.from, f.seq, f.is_ack),
            (MSG_AI, 61, NO_REPLY, false)
        );
        assert_eq!(channel_state(&f.data), Some((0, 1 << 18)));
        assert_eq!(
            ai_objects(1 << 18),
            vec![
                ("person", true),
                ("vehicle", false),
                ("animal", false),
                ("package", false)
            ]
        );
    }

    #[test]
    fn registration_layout() {
        let r = registration(&WANT);
        assert_eq!(r.len(), 2616);
        assert_eq!(
            &r[..24],
            &[
                0xff, 0xff, 0xff, 0xff, 144, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 144, 0, 0, 0, 5, 0,
                0, 0
            ]
        );
        assert_eq!(le::u32_at(&r, 20), 5);
        assert_eq!(le::u32_at(&r, 24), MSG_AI);
        assert_eq!(&r[32..40], &[0xff; 8]);
        assert_eq!(le::u32_at(&r, 48), MSG_MD);
        assert_eq!(le::u32_at(&r, 72), MSG_DOORBELL);
        assert_eq!(le::u32_at(&r, 96), MSG_CBW);
        assert_eq!(le::u32_at(&r, 120), MSG_STG_MOUNT_INFO_NOTIFY);
    }

    #[test]
    fn day_night_states() {
        let p = |st: u32| [st.to_le_bytes(), 1u32.to_le_bytes()].concat();
        assert_eq!(cbw_night(&p(1)), Some(true));
        assert_eq!(cbw_night(&p(0)), Some(false));
        assert_eq!(cbw_night(&p(2)), Some(false)); // colour forced at night
        assert_eq!(cbw_night(&p(3)), None); // not a broadcast value
        assert_eq!(cbw_night(&p(4)), None); // uninitialised
        assert_eq!(cbw_night(&[1, 0, 0, 0]), None);
    }

    #[test]
    fn rejects_bad_frames() {
        let mut h = [0u8; HEADER];
        assert!(Frame::body_len(&h).is_err());
        h[..4].copy_from_slice(&MAGIC.to_le_bytes());
        h[32..].copy_from_slice(&(1u32 << 20).to_le_bytes());
        assert!(Frame::body_len(&h).is_err());
    }

    #[test]
    fn ack_echoes_the_request() {
        let req = Frame::request(9, 1234, vec![1, 2]);
        let a = Frame::ack_for(&req);
        assert!(a.is_ack);
        assert_eq!((a.seq, a.msg, a.mask, a.ret), (9, 1234, u64::MAX, 0));
        assert_eq!(hex(&[1, 0, 2, 0, 0]), "010002");
    }

    /// Write a 256-byte AI buffer at `offset`: size, count and records of
    /// `(x1, y1, x2, y2, state)`.
    fn put_ai(buf: &mut [u8], offset: usize, w: u16, h: u16, recs: &[(u16, u16, u16, u16, u8)]) {
        let b = &mut buf[offset..offset + 256];
        b[0..2].copy_from_slice(&w.to_le_bytes());
        b[2..4].copy_from_slice(&h.to_le_bytes());
        b[24..28].copy_from_slice(&(recs.len() as u32).to_le_bytes());
        for (i, &(x1, y1, x2, y2, state)) in recs.iter().take(16).enumerate() {
            let r = &mut b[28 + i * 14..28 + i * 14 + 14];
            r[0..2].copy_from_slice(&x1.to_le_bytes());
            r[2..4].copy_from_slice(&y1.to_le_bytes());
            r[4..6].copy_from_slice(&x2.to_le_bytes());
            r[6..8].copy_from_slice(&y2.to_le_bytes());
            r[8..10].copy_from_slice(&85u16.to_le_bytes()); // score
            r[10..12].copy_from_slice(&1u16.to_le_bytes()); // class
            r[12] = state;
        }
    }

    #[test]
    fn parses_ai_buffers_into_normalised_boxes() {
        let mut d = vec![0u8; 1320];
        // person @16: one active record and one inactive (state 0) record.
        put_ai(
            &mut d,
            16,
            1000,
            500,
            &[(100, 50, 300, 150, 1), (10, 10, 20, 20, 0)],
        );
        // vehicle @272
        put_ai(&mut d, 272, 1000, 1000, &[(400, 400, 600, 600, 1)]);
        // dog/cat @528 (animal), with reversed corners and clamping.
        put_ai(&mut d, 528, 100, 100, &[(80, 90, 20, 10, 1)]);
        // face @784 is not mapped to Protect and is ignored.
        put_ai(&mut d, 784, 100, 100, &[(0, 0, 50, 50, 1)]);
        // package @1040
        put_ai(&mut d, 1040, 200, 200, &[(50, 50, 150, 150, 1)]);
        assert_eq!(
            parse_ai_boxes(&d),
            vec![
                (
                    "person",
                    BBox {
                        x: 0.1,
                        y: 0.1,
                        w: 0.2,
                        h: 0.2
                    }
                ),
                (
                    "vehicle",
                    BBox {
                        x: 0.4,
                        y: 0.4,
                        w: 0.2,
                        h: 0.2
                    }
                ),
                (
                    "animal",
                    BBox {
                        x: 0.2,
                        y: 0.1,
                        w: 0.6,
                        h: 0.8
                    }
                ),
                (
                    "package",
                    BBox {
                        x: 0.25,
                        y: 0.25,
                        w: 0.5,
                        h: 0.5
                    }
                ),
            ]
        );
        // Count is clamped to 16 and a zero-sized buffer has no boxes.
        let mut many = vec![0u8; 1320];
        let recs: Vec<_> = (0..20).map(|i| (i, i, i + 1, i + 1, 1)).collect();
        put_ai(&mut many, 16, 100, 100, &recs);
        assert_eq!(parse_ai_buffer(&many[16..272]).len(), 16);
        put_ai(&mut many, 16, 0, 100, &[(0, 0, 10, 10, 1)]);
        assert!(parse_ai_buffer(&many[16..272]).is_empty());
    }

    #[tokio::test]
    async fn broadcast_with_boxes_yields_events_with_boxes() {
        let _test_lock = TEST_BUS_LOCK.lock().await;
        let dir = std::env::temp_dir().join(format!("ringer-bus-boxes-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let sock = dir.join("bus");
        let seen = Arc::new(Mutex::new(fake_router::Seen::default()));
        let (_press, press_rx) = mpsc::unbounded_channel();
        let (extra_tx, extra_rx) = mpsc::unbounded_channel();
        tokio::spawn(fake_router::serve_with(
            sock.clone(),
            seen,
            press_rx,
            extra_rx,
        ));
        tokio::time::sleep(Duration::from_millis(50)).await;
        let (events, mut rx) = mpsc::unbounded_channel();
        let bus = Bus::default();
        tokio::spawn(bus.clone().run(sock.to_string_lossy().into_owned(), events));
        while !bus.connected() {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }

        let mut d = vec![0u8; 1320];
        d[4..8].copy_from_slice(&(1u32 << 18).to_le_bytes());
        put_ai(&mut d, 16, 1000, 1000, &[(100, 200, 300, 400, 1)]);
        let mut f = Frame::to(ME, NO_REPLY, 0, MSG_AI, d);
        f.from = 61;
        extra_tx.send(f).unwrap();
        let ev = tokio::time::timeout(Duration::from_secs(2), rx.recv())
            .await
            .unwrap()
            .unwrap();
        assert_eq!(
            ev,
            Event::Detect {
                motion: false,
                objects: ai_objects(1 << 18),
                boxes: vec![(
                    "person",
                    BBox {
                        x: 0.1,
                        y: 0.2,
                        w: 0.2,
                        h: 0.2
                    }
                )],
            }
        );

        // Clearing the AI state goes back to plain Detect (no boxes).
        let mut clear = vec![0u8; 1320];
        put_ai(&mut clear, 16, 1000, 1000, &[(100, 200, 300, 400, 1)]);
        let mut f = Frame::to(ME, NO_REPLY, 0, MSG_AI, clear);
        f.from = 61;
        extra_tx.send(f).unwrap();
        let ev = tokio::time::timeout(Duration::from_secs(2), rx.recv())
            .await
            .unwrap()
            .unwrap();
        assert_eq!(
            ev,
            Event::Detect {
                motion: false,
                objects: ai_objects(0),
                boxes: vec![]
            }
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A subscriber writer that sleeps per write while `sleep` is set, then
    /// keeps everything it was given. Used to show registration does not wait
    /// for protocol logging.
    #[derive(Clone)]
    struct SlowWriter {
        state: Arc<Mutex<SlowState>>,
    }

    struct SlowState {
        sleep: bool,
        buf: Vec<u8>,
    }

    impl std::io::Write for SlowWriter {
        fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            let sleep = self.state.lock().unwrap().sleep;
            if sleep {
                std::thread::sleep(Duration::from_millis(200));
            }
            self.state.lock().unwrap().buf.extend_from_slice(buf);
            Ok(buf.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    impl<'a> tracing_subscriber::fmt::MakeWriter<'a> for SlowWriter {
        type Writer = SlowWriter;
        fn make_writer(&'a self) -> Self::Writer {
            self.clone()
        }
    }

    /// The router floods 16 large config NOTIFYs before the registration ack,
    /// as it does on the camera. Even with a subscriber that sleeps 200 ms per
    /// write, registration succeeds quickly, and every flooded frame is logged
    /// in full.
    #[tokio::test]
    async fn registers_despite_slow_logging_of_flooded_config_notifies() {
        let _test_lock = TEST_BUS_LOCK.lock().await;
        let state = Arc::new(Mutex::new(SlowState {
            sleep: true,
            buf: Vec::new(),
        }));
        let subscriber = tracing_subscriber::fmt()
            .with_max_level(tracing::Level::TRACE)
            .with_ansi(false)
            .with_writer(SlowWriter {
                state: state.clone(),
            })
            .finish();
        let _guard = tracing::subscriber::set_default(subscriber);
        // A parallel test may have evaluated the log callsite with no
        // subscriber before this scoped one was installed.
        let dir = std::env::temp_dir().join(format!("ringer-bus-flood-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let sock = dir.join("bus");
        let listener = tokio::net::UnixListener::bind(&sock).unwrap();
        let flood = 16usize;
        let notify = crate::reolink::store::MD;
        let notify_len = notify.len;
        tokio::spawn(async move {
            let (s, _) = listener.accept().await.unwrap();
            let (mut r, w) = s.into_split();
            let mut w = Writer {
                w,
                seq: 0,
                log: None,
            };
            let hb = read_frame(&mut r).await.unwrap();
            let mut ack = Frame::ack_for(&hb);
            ack.ret = -1;
            w.send(&ack).await.unwrap();
            let reg = read_frame(&mut r).await.unwrap();
            let data = vec![0xABu8; notify_len];
            for _ in 0..flood {
                let mut f = Frame::to(ME, NO_REPLY, 0, notify.notify, data.clone());
                f.from = 1;
                w.send(&f).await.unwrap();
            }
            let mut ack = Frame::ack_for(&reg);
            ack.ret = 0;
            w.send(&ack).await.unwrap();
            while let Ok(f) = read_frame(&mut r).await {
                if f.flag == FLAG_REQUEST {
                    let ack = Frame::ack_for(&f);
                    w.send(&ack).await.unwrap();
                }
            }
        });

        let (events, _rx) = mpsc::unbounded_channel();
        let bus = Bus::default();
        let started = std::time::Instant::now();
        tokio::spawn(bus.clone().run(sock.to_string_lossy().into_owned(), events));
        tokio::time::timeout(Duration::from_secs(2), async {
            while !bus.connected() {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .unwrap_or_else(|_| panic!("registration took longer than 2 s with a slow log subscriber"));
        println!(
            "registered in {:?} with {flood} x {notify_len}-byte notifies and a slow subscriber",
            started.elapsed()
        );

        // Let the logger thread drain the flood; check all frames were logged
        // in full (no dropped lines, full hex payload).
        state.lock().unwrap().sleep = false;
        let deadline = std::time::Instant::now() + Duration::from_secs(5);
        loop {
            let count = {
                let st = state.lock().unwrap();
                let text = String::from_utf8_lossy(&st.buf);
                let lines: Vec<&str> = text
                    .lines()
                    .filter(|l| {
                        l.contains("bus <-") && l.contains(&format!("msg={}", notify.notify))
                    })
                    .collect();
                if lines.len() >= flood {
                    let line = lines.last().unwrap();
                    let data = line
                        .split("data=")
                        .nth(1)
                        .and_then(|s| s.split_whitespace().next())
                        .unwrap_or_else(|| panic!("no data field in {line:?}"));
                    assert_eq!(
                        data.len(),
                        notify_len * 2,
                        "logged hex truncated: {} chars in {line:?}",
                        data.len()
                    );
                    break;
                }
                lines.len()
            };
            if count < flood && std::time::Instant::now() >= deadline {
                panic!("only {count} of {flood} flooded notifies logged");
            }
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A router restart closes the connection; the bridge reconnects and
    /// registers module 144 again, then its requests work on the new
    /// connection.
    #[tokio::test]
    async fn reconnects_and_reregisters_after_router_restart() {
        let _test_lock = TEST_BUS_LOCK.lock().await;
        let dir = std::env::temp_dir().join(format!("ringer-bus-restart-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let sock = dir.join("bus");
        let listener = tokio::net::UnixListener::bind(&sock).unwrap();
        let regs = Arc::new(Mutex::new(Vec::<Vec<u8>>::new()));
        let regs2 = regs.clone();
        let (drop_first_tx, drop_first_rx) = tokio::sync::oneshot::channel::<()>();
        let (done_tx, done_rx) = tokio::sync::oneshot::channel::<()>();
        let server = tokio::spawn(async move {
            let mut drop_first = Some(drop_first_rx);
            let mut done = Some(done_rx);
            for n in 0..2 {
                let (s, _) = listener.accept().await.unwrap();
                let (mut r, w) = s.into_split();
                let mut w = Writer {
                    w,
                    seq: 0,
                    log: None,
                };
                let hb = read_frame(&mut r).await.unwrap();
                assert_eq!(hb.msg, MSG_APP_HB);
                let mut ack = Frame::ack_for(&hb);
                ack.ret = -1;
                w.send(&ack).await.unwrap();
                let reg = read_frame(&mut r).await.unwrap();
                assert_eq!(reg.msg, MSG_APP_REG);
                assert_eq!(le::u32_at(&reg.data, 4), ME);
                regs2.lock().unwrap().push(reg.data.clone());
                let mut ack = Frame::ack_for(&reg);
                ack.ret = 0;
                w.send(&ack).await.unwrap();
                if n == 0 {
                    drop_first.take().unwrap().await.unwrap();
                    // Dropping r/w closes the connection, as a dead router would.
                } else {
                    let f = read_frame(&mut r).await.unwrap();
                    assert_eq!((f.to, f.msg), (1, 13001));
                    let mut ack = Frame::ack_for(&f);
                    ack.data = vec![1, 2, 3];
                    w.send(&ack).await.unwrap();
                    let _ = done.take().unwrap().await;
                }
            }
        });
        let (events, _rx) = mpsc::unbounded_channel();
        let bus = Bus::default();
        tokio::spawn(bus.clone().run(sock.to_string_lossy().into_owned(), events));
        tokio::time::timeout(Duration::from_secs(2), async {
            while !bus.connected() {
                tokio::time::sleep(Duration::from_millis(10)).await;
            }
        })
        .await
        .expect("first registration");
        drop_first_tx.send(()).unwrap();
        tokio::time::timeout(Duration::from_secs(2), async {
            while bus.connected() {
                tokio::time::sleep(Duration::from_millis(10)).await;
            }
        })
        .await
        .expect("disconnect noticed");
        tokio::time::timeout(Duration::from_secs(5), async {
            while !bus.connected() {
                tokio::time::sleep(Duration::from_millis(10)).await;
            }
        })
        .await
        .expect("re-registration");
        let a = bus
            .request(1, 13001, vec![9], Duration::from_secs(2))
            .await
            .unwrap();
        assert_eq!((a.ret, a.data), (0, vec![1, 2, 3]));
        {
            let regs = regs.lock().unwrap();
            assert_eq!(regs.len(), 2);
            for r in regs.iter() {
                assert_eq!(le::u32_at(r, 4), ME);
                assert_eq!(r.len(), 2616);
            }
        }
        let _ = done_tx.send(());
        let _ = server.await;
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The router can drop our registration on a live connection (a second
    /// client registering as module 144 does it): the next heartbeat's ack is
    /// -1. The bridge then reconnects and registers again.
    #[tokio::test]
    async fn reregisters_when_router_drops_registration() {
        let _test_lock = TEST_BUS_LOCK.lock().await;
        let dir = std::env::temp_dir().join(format!("ringer-bus-dropped-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let sock = dir.join("bus");
        let listener = tokio::net::UnixListener::bind(&sock).unwrap();
        let regs = Arc::new(Mutex::new(0));
        let regs2 = regs.clone();
        let server = tokio::spawn(async move {
            for n in 0..2 {
                let (s, _) = listener.accept().await.unwrap();
                let (mut r, w) = s.into_split();
                let mut w = Writer {
                    w,
                    seq: 0,
                    log: None,
                };
                loop {
                    let f = read_frame(&mut r).await;
                    let Ok(f) = f else { break };
                    let mut ack = Frame::ack_for(&f);
                    match f.msg {
                        // Unregistered (the first heartbeat), or dropped (the
                        // first connection's heartbeat after registering).
                        MSG_APP_HB if *regs2.lock().unwrap() == n => ack.ret = -1,
                        MSG_APP_HB if n == 0 => ack.ret = -1,
                        MSG_APP_HB => ack.ret = 0,
                        MSG_APP_REG => {
                            *regs2.lock().unwrap() += 1;
                            ack.ret = 0;
                        }
                        _ => continue,
                    }
                    if w.send(&ack).await.is_err() {
                        break;
                    }
                }
            }
        });
        let (events, _rx) = mpsc::unbounded_channel();
        let bus = Bus::default();
        bus.set_heartbeat(Duration::from_millis(200));
        let mut connections = bus.connection_watch();
        tokio::spawn(bus.clone().run(sock.to_string_lossy().into_owned(), events));
        tokio::time::timeout(Duration::from_secs(5), async {
            while *connections.borrow_and_update() < 2 || !bus.connected() {
                connections.changed().await.unwrap();
            }
        })
        .await
        .expect("registered again after the router dropped us");
        assert_eq!(*regs.lock().unwrap(), 2);
        // Registered on the second connection, it stays registered.
        tokio::time::sleep(Duration::from_millis(600)).await;
        assert!(bus.connected());
        assert_eq!(*regs.lock().unwrap(), 2);
        server.abort();
        let _ = std::fs::remove_dir_all(&dir);
    }
}

/// A stand-in for the stock `router` and `device`'s audio module, for tests:
/// it registers the bridge, acks heartbeats, and answers talk OPEN with handle
/// 0 and FEED/CLOSE like `device` (speaker.rs), and
/// SNAPPIC with a path and DEL like `device`'s `SNAP` (snap.rs).
#[cfg(test)]
pub mod fake_router {
    use super::*;
    use std::future::Future;
    use tokio::net::{unix::OwnedReadHalf, UnixListener};

    /// What the bridge sent to module 105.
    #[derive(Default, Debug)]
    pub struct Seen {
        pub opens: Vec<Vec<u8>>,
        pub feeds: Vec<(std::time::Instant, Vec<u8>)>,
        pub closes: Vec<Vec<u8>>,
        /// The path SNAPPIC (to `AUTO`) is answered with; None answers -1.
        pub snap_path: Option<String>,
        /// Answer sized SNAPPIC requests (nonzero width/height) with -1.
        pub snap_refuse_sized: bool,
        /// SNAPPIC requests and DEL posts the bridge sent.
        pub snaps: Vec<Vec<u8>>,
        pub snap_dels: Vec<Vec<u8>>,
    }

    async fn next_extra(rx: &mut Option<mpsc::UnboundedReceiver<Frame>>) -> Option<Frame> {
        match rx {
            Some(rx) => rx.recv().await,
            None => std::future::pending().await,
        }
    }

    async fn accept(path: &std::path::Path) -> Result<(OwnedReadHalf, Writer)> {
        let (s, _) = UnixListener::bind(path)?.accept().await?;
        let (r, w) = s.into_split();
        let w = Writer {
            w,
            seq: 0,
            log: None,
        };
        Ok((r, w))
    }

    /// Serve one connection on `path`, answering each request to a module with
    /// `answer(to, msg, data)`: the ack's `ret` and data, or None for no ack.
    pub async fn serve_answers<F: Future<Output = Option<(i32, Vec<u8>)>>>(
        path: std::path::PathBuf,
        mut answer: impl FnMut(u32, u32, &[u8]) -> F,
    ) -> Result<()> {
        let (mut r, mut w) = accept(&path).await?;
        loop {
            let f = read_frame(&mut r).await?;
            let reply = match f.to {
                ROUTER => Some((0, Vec::new())),
                to => answer(to, f.msg, &f.data).await,
            };
            if let (Some((ret, data)), FLAG_REQUEST) = (reply, f.flag) {
                let mut ack = Frame::ack_for(&f);
                (ack.ret, ack.data) = (ret, data);
                w.send(&ack).await?;
            }
        }
    }

    /// Serve one connection on `path`, recording into `seen`; broadcast a
    /// doorbell press (14016) when `press` fires.
    pub async fn serve(
        path: std::path::PathBuf,
        seen: std::sync::Arc<Mutex<Seen>>,
        press: mpsc::UnboundedReceiver<()>,
    ) -> Result<()> {
        serve_inner(path, seen, press, None).await
    }

    /// Like [`serve`], also sending each frame from `extra` to the bridge.
    pub async fn serve_with(
        path: std::path::PathBuf,
        seen: std::sync::Arc<Mutex<Seen>>,
        press: mpsc::UnboundedReceiver<()>,
        extra: mpsc::UnboundedReceiver<Frame>,
    ) -> Result<()> {
        serve_inner(path, seen, press, Some(extra)).await
    }

    async fn serve_inner(
        path: std::path::PathBuf,
        seen: std::sync::Arc<Mutex<Seen>>,
        mut press: mpsc::UnboundedReceiver<()>,
        mut extra: Option<mpsc::UnboundedReceiver<Frame>>,
    ) -> Result<()> {
        let (mut r, mut w) = accept(&path).await?;
        loop {
            let f = tokio::select! {
                f = read_frame(&mut r) => f?,
                Some(()) = press.recv() => {
                    let mut b = Frame::to(ME, NO_REPLY, 0, MSG_DOORBELL, vec![0, 0, 0, 0, 1, 0, 0, 0]);
                    b.from = 61;
                    w.send(&b).await?;
                    continue;
                }
                Some(b) = next_extra(&mut extra) => {
                    w.send(&b).await?;
                    continue;
                }
            };
            let mut ack = Frame::ack_for(&f);
            match (f.to, f.msg) {
                (ROUTER, MSG_APP_HB | MSG_APP_REG) => {}
                (105, 6002) => {
                    seen.lock().unwrap().opens.push(f.data.clone());
                    ack.data = 0u32.to_le_bytes().to_vec();
                }
                (105, 6004) => seen
                    .lock()
                    .unwrap()
                    .feeds
                    .push((std::time::Instant::now(), f.data.clone())),
                (105, 6003) => seen.lock().unwrap().closes.push(f.data.clone()),
                (1, 13001) => {
                    let mut s = seen.lock().unwrap();
                    s.snaps.push(f.data.clone());
                    let sized = f.data.get(8..16).is_some_and(|b| b.iter().any(|&x| x != 0));
                    match &s.snap_path {
                        Some(p) if !(s.snap_refuse_sized && sized) => {
                            let mut d = vec![0u8; 144];
                            d[..p.len()].copy_from_slice(p.as_bytes());
                            if let Ok(m) = std::fs::metadata(p) {
                                d[128..132].copy_from_slice(&(m.len() as u32).to_le_bytes());
                            }
                            ack.data = d;
                        }
                        _ => ack.ret = -1,
                    }
                }
                (1, 13004) => {
                    // Released: `device` deletes the file, as here.
                    let end = f.data.iter().position(|&b| b == 0).unwrap_or(f.data.len());
                    let _ = std::fs::remove_file(String::from_utf8_lossy(&f.data[..end]).as_ref());
                    seen.lock().unwrap().snap_dels.push(f.data.clone());
                }
                _ => continue,
            }
            if f.flag == FLAG_REQUEST {
                w.send(&ack).await?;
            }
        }
    }
}
