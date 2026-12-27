//! A stand-in for the stock `router` and the modules behind it, for tests
//! (`cfg(test)` or the `test-support` feature), never for the camera. The
//! message format is checked against the real router in `tests/sandbox.rs`.

use super::*;
use std::future::{ready, Future, Ready};
use std::path::Path;
use tokio::net::UnixListener;

pub struct FakeRouter(UnixListener);

impl FakeRouter {
    pub fn bind(sock: &Path) -> Self {
        FakeRouter(UnixListener::bind(sock).expect("bind the fake router's socket"))
    }

    /// The bridge's next connection, once it has registered.
    pub async fn accept(&self) -> Link {
        let (s, _) = self.0.accept().await.expect("accept the bridge");
        let (r, w) = s.into_split();
        let mut link = Link {
            r,
            w: Writer { w, seq: 0 },
            wanted: Vec::new(),
        };
        let hb = link.read().await.expect("the first heartbeat");
        assert_eq!(hb.msg, MSG_APP_HB);
        // Not registered yet.
        link.answer(&hb, -1, Vec::new()).await.unwrap();
        let reg = link.read().await.expect("the registration");
        assert_eq!(reg.msg, MSG_APP_REG);
        assert_eq!(reg.data.len(), 2616);
        assert_eq!(le::u32_at(&reg.data, 4), ME);
        link.wanted = (0..le::u32_at(&reg.data, 20) as usize)
            .map(|i| le::u32_at(&reg.data, 24 + i * 24))
            .collect();
        link.answer(&reg, 0, Vec::new()).await.unwrap();
        link
    }
}

/// A connection the bridge has registered on. Dropping it closes it, as a
/// dead router would.
pub struct Link {
    r: OwnedReadHalf,
    w: Writer,
    /// The broadcasts the bridge registered for.
    wanted: Vec<u32>,
}

impl Link {
    pub async fn read(&mut self) -> Result<Frame> {
        read_frame(&mut self.r).await
    }

    pub async fn answer(&mut self, f: &Frame, ret: i32, data: Vec<u8>) -> Result<()> {
        ack(&mut self.w, f, ret, data).await
    }

    /// Until the bridge disconnects: send it `broadcasts`, ack its heartbeats
    /// and answer each request to a module with `answer(to, msg, data)`: the
    /// ack's `ret` and data, or None for no ack.
    pub async fn serve<F: Future<Output = Option<(i32, Vec<u8>)>>>(
        self,
        mut broadcasts: mpsc::UnboundedReceiver<Frame>,
        mut answer: impl FnMut(u32, u32, &[u8]) -> F,
    ) {
        let Link {
            mut r,
            mut w,
            wanted,
        } = self;
        // `read_frame` loses data when cancelled, so it gets a task. It ends
        // with the connection.
        let (tx, mut frames) = mpsc::unbounded_channel();
        tokio::spawn(async move {
            while let Ok(f) = read_frame(&mut r).await {
                if tx.send(f).is_err() {
                    return;
                }
            }
        });
        loop {
            let f = tokio::select! {
                f = frames.recv() => match f {
                    Some(f) => f,
                    None => return,
                },
                Some(b) = broadcasts.recv() => {
                    assert!(wanted.contains(&b.msg), "not registered for {}", b.msg);
                    if w.send(&b).await.is_err() {
                        return;
                    }
                    continue;
                }
            };
            let reply = match f.to {
                ROUTER => Some((0, Vec::new())),
                to => answer(to, f.msg, &f.data).await,
            };
            if let (Some((ret, data)), FLAG_REQUEST) = (reply, f.flag) {
                if ack(&mut w, &f, ret, data).await.is_err() {
                    return;
                }
            }
        }
    }
}

async fn ack(w: &mut Writer, f: &Frame, ret: i32, data: Vec<u8>) -> Result<()> {
    let mut ack = Frame::ack_for(f);
    (ack.ret, ack.data) = (ret, data);
    w.send(&ack).await
}

/// [`Link::serve`] one connection on `sock`; returns where to send
/// broadcasts.
pub fn spawn<F: Future<Output = Option<(i32, Vec<u8>)>> + Send>(
    sock: &Path,
    answer: impl FnMut(u32, u32, &[u8]) -> F + Send + 'static,
) -> mpsc::UnboundedSender<Frame> {
    let router = FakeRouter::bind(sock);
    let (tx, broadcasts) = mpsc::unbounded_channel();
    tokio::spawn(async move { router.accept().await.serve(broadcasts, answer).await });
    tx
}

/// A broadcast from module `from`.
pub fn broadcast(from: u32, msg: u32, data: Vec<u8>) -> Frame {
    let mut f = Frame::to(ME, NO_REPLY, 0, msg, data);
    f.from = from;
    f
}

/// A doorbell press.
pub fn press() -> Frame {
    broadcast(61, MSG_DOORBELL, vec![0, 0, 0, 0, 1, 0, 0, 0])
}

/// Run `bus` on the router at `sock`, and wait until it's up.
pub async fn connect(bus: &Bus, sock: &Path) -> mpsc::UnboundedReceiver<Event> {
    let (events, rx) = mpsc::unbounded_channel();
    tokio::spawn(bus.clone().run(sock.to_string_lossy().into_owned(), events));
    wait_connected(bus, true).await;
    rx
}

/// Wait up to 5 s for `bus` to be connected, or not.
pub async fn wait_connected(bus: &Bus, connected: bool) {
    tokio::time::timeout(Duration::from_secs(5), async {
        while bus.connected() != connected {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .unwrap_or_else(|_| panic!("not connected={connected} within 5 s"));
}

/// What `device` was sent, and how it answers snapshots.
#[derive(Default, Debug)]
pub struct Seen {
    pub opens: Vec<Vec<u8>>,
    pub feeds: Vec<(tokio::time::Instant, Vec<u8>)>,
    pub closes: Vec<Vec<u8>>,
    /// The path SNAPPIC (to `AUTO`) is answered with; None answers -1.
    pub snap_path: Option<String>,
    /// Answer sized SNAPPIC requests (nonzero width/height) with -1.
    pub snap_refuse_sized: bool,
    /// SNAPPIC requests and DEL posts the bridge sent.
    pub snaps: Vec<Vec<u8>>,
    pub snap_dels: Vec<Vec<u8>>,
}

impl Seen {
    /// Talk OPEN (handle 0), FEED and CLOSE as `device` answers them
    /// (speaker.rs), and SNAPPIC with a path and DEL as its `SNAP` does
    /// (snap.rs).
    fn answer(&mut self, to: u32, msg: u32, data: &[u8]) -> Option<(i32, Vec<u8>)> {
        let ok = Some((0, Vec::new()));
        match (to, msg) {
            (105, 6002) => {
                self.opens.push(data.to_vec());
                Some((0, 0u32.to_le_bytes().to_vec()))
            }
            (105, 6004) => {
                self.feeds
                    .push((tokio::time::Instant::now(), data.to_vec()));
                ok
            }
            (105, 6003) => {
                self.closes.push(data.to_vec());
                ok
            }
            (1, 13001) => {
                self.snaps.push(data.to_vec());
                let sized = data.get(8..16).is_some_and(|b| b.iter().any(|&x| x != 0));
                match &self.snap_path {
                    Some(p) if !(self.snap_refuse_sized && sized) => {
                        let mut d = vec![0u8; 144];
                        d[..p.len()].copy_from_slice(p.as_bytes());
                        if let Ok(m) = std::fs::metadata(p) {
                            d[128..132].copy_from_slice(&(m.len() as u32).to_le_bytes());
                        }
                        Some((0, d))
                    }
                    _ => Some((-1, Vec::new())),
                }
            }
            (1, 13004) => {
                // Released: `device` deletes the file, as here.
                let _ = std::fs::remove_file(le::cstr(data, 0, data.len()));
                self.snap_dels.push(data.to_vec());
                ok
            }
            _ => None,
        }
    }
}

/// `device` behind a router on `sock`, with `bus` connected to it: where to
/// send broadcasts, and the bus's events.
pub async fn device(
    bus: &Bus,
    sock: &Path,
    seen: Arc<Mutex<Seen>>,
) -> (mpsc::UnboundedSender<Frame>, mpsc::UnboundedReceiver<Event>) {
    let answer = move |to, msg, data: &[u8]| -> Ready<_> {
        ready(seen.lock().unwrap().answer(to, msg, data))
    };
    let broadcasts = spawn(sock, answer);
    (broadcasts, connect(bus, sock).await)
}
