//! What the video path costs, as counts: sends and allocations per picture.
//! They are the same on any machine, unlike CPU time (AGENTS.md, "The hot path is counted").

mod common;

use common::flv_tags;
use ringer::camera::{Event, VideoCodec};
use ringer::media::sink::Target;
use ringer::media::xflv::StreamInfo;
use ringer::reolink::stream;
use ringer::reolink::streambuf::{access_unit, Writer};
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::io::Read;
use std::net::{TcpListener, TcpStream};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Duration;
use tokio::sync::mpsc::{unbounded_channel, UnboundedReceiver};

/// Counts what the threads that set [`COUNTED`] allocate.
struct Counting;

#[global_allocator]
static ALLOCATOR: Counting = Counting;
static ALLOCATIONS: AtomicUsize = AtomicUsize::new(0);
static ALLOCATED: AtomicUsize = AtomicUsize::new(0);

thread_local! {
    static COUNTED: Cell<bool> = const { Cell::new(false) };
}

fn count(bytes: usize) {
    if COUNTED.get() {
        ALLOCATIONS.fetch_add(1, Ordering::Relaxed);
        ALLOCATED.fetch_add(bytes, Ordering::Relaxed);
    }
}

// SAFETY: every call goes to `System` as it came.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        count(l.size());
        System.alloc(l)
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        System.dealloc(p, l)
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, size: usize) -> *mut u8 {
        count(size);
        System.realloc(p, l, size)
    }
}

/// A stream buffer channel of the test's own: SysV shm keys are global.
fn channel(n: u32) -> u32 {
    0x4000 + (std::process::id() % 0x1000) * 4 + n
}

const PICTURE: usize = 8 * 1024;

/// A NAL unit that makes a picture of [`PICTURE`] bytes with its start code.
fn slice(kind: u8) -> Vec<u8> {
    let mut n = vec![0x55; PICTURE - 4];
    n[0] = kind;
    n
}

/// A keyframe's extended header in the main stream, with the AI metadata of
/// two objects. Other pictures have it without the first 8 bytes.
const KEY_EXTRA: &[u8] = include_bytes!("fixtures/streambuf-emu-key-272.bin");

/// `stream_once` on a thread of its own, its allocations `counted`, and the
/// media server's end of its connection, past the first picture. The objects in
/// its pictures come as events.
fn start_stream(channel: u32, counted: bool) -> (Writer, TcpStream, UnboundedReceiver<Event>) {
    let mut writer = Writer::create(channel, 0, 64 * 1024, 8).unwrap();
    let server = TcpListener::bind("127.0.0.1:0").unwrap();
    let target = Target {
        host: "127.0.0.1".into(),
        port: server.local_addr().unwrap().port(),
        key: "video1".into(),
        info: StreamInfo {
            name: "hot-path".into(),
            stream_id: 0,
            width: 1920,
            height: 1080,
            fps: 15,
            video_bps: 2_000_000,
            audio_bps: 64_000,
        },
        idr_secs: 5,
        on_codec: None,
        connected: Default::default(),
    };
    let (events, seen) = unbounded_channel();
    std::thread::spawn(move || {
        COUNTED.set(counted);
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(stream::stream_once(channel, 0, &target, Some(&events)))
    });
    // The stream starts at whatever is written once its reader is there.
    std::thread::sleep(Duration::from_millis(200));
    let (sps, pps) = ([0x67, 0x42, 0xc0, 0x1e], [0x68, 0xce, 0x3c, 0x80]);
    let key = access_unit(&[&sps, &pps, &slice(0x65)]);
    writer
        .write_video_with(KEY_EXTRA, &key, true, 0, VideoCodec::H264)
        .unwrap();
    let (mut sock, _) = server.accept().unwrap();
    sock.set_read_timeout(Some(Duration::from_millis(500)))
        .unwrap();
    let mut buf = vec![0; 64 * 1024];
    let mut got = 0;
    while got < PICTURE {
        got += sock.read(&mut buf).expect("the first picture");
    }
    (writer, sock, seen)
}

fn write_picture(writer: &mut Writer, extra: &[u8], n: u64) {
    let picture = access_unit(&[&slice(0x41)]);
    writer
        .write_video_with(extra, &picture, false, n * 66_000, VideoCodec::H264)
        .unwrap();
}

#[test]
fn audio_and_the_next_picture_go_out_in_one_send() {
    let (mut writer, mut sock, _seen) = start_stream(channel(0), false);
    // A 16 kHz mono AAC-LC ADTS frame, as `device` writes it.
    let mut aac = vec![0u8; 256];
    aac[..7].copy_from_slice(&[0xff, 0xf9, 0x60, 0x40, 0x20, 0x02, 0x00]);
    let mut buf = vec![0; 64 * 1024];
    for n in 1..=20 {
        writer.write_audio(&aac, 4, 0).unwrap();
        // Long enough for the audio to be read, and sent if it doesn't wait.
        std::thread::sleep(Duration::from_millis(25));
        write_picture(&mut writer, &KEY_EXTRA[8..], n);
        // One read takes what one send gave the loopback.
        let len = sock.read(&mut buf).expect("a picture");
        let kinds: Vec<u8> = flv_tags(&buf[..len]).iter().map(|t| t.0).collect();
        assert!(kinds.contains(&0x08), "picture {n}: no audio in {kinds:?}");
        assert_eq!(kinds.last(), Some(&0x09), "picture {n}: {kinds:?}");
    }
}

/// Allocations and bytes allocated per picture with the extended header
/// `extra`, from picture `first` on.
fn cost(writer: &mut Writer, sock: &mut TcpStream, extra: &[u8], first: u64) -> (f64, usize) {
    const PICTURES: u64 = 50;
    let mut buf = vec![0; 64 * 1024];
    let mut before = (0, 0);
    let counts = || {
        (
            ALLOCATIONS.load(Ordering::Relaxed),
            ALLOCATED.load(Ordering::Relaxed),
        )
    };
    // The first ones grow the buffers that are reused after.
    for n in 0..10 + PICTURES {
        if n == 10 {
            before = counts();
        }
        write_picture(writer, extra, first + n);
        let mut got = 0;
        while got < PICTURE {
            got += sock.read(&mut buf).expect("a picture");
        }
    }
    let after = counts();
    (
        (after.0 - before.0) as f64 / PICTURES as f64,
        (after.1 - before.1) / PICTURES as usize,
    )
}

#[test]
fn a_picture_is_not_copied_to_new_memory() {
    let (mut writer, mut sock, mut seen) = start_stream(channel(1), true);
    let (allocations, bytes) = cost(&mut writer, &mut sock, &[], 1);
    println!("per picture: {allocations} allocations, {bytes} bytes");
    assert!(allocations <= 2.0, "{allocations} allocations a picture");
    assert!(bytes < PICTURE / 8, "{bytes} bytes allocated a picture");

    // Printed, not limited: reading the metadata takes 15 us a picture on the
    // bench camera (27 with two objects), 0.03% of its core at 20 pictures/s.
    // Reusing the parser's buffers halves that.
    while seen.try_recv().is_ok() {}
    let (allocations, bytes) = cost(&mut writer, &mut sock, &KEY_EXTRA[8..], 100);
    println!("with AI metadata: {allocations} allocations, {bytes} bytes");
    let mut tracks = 0;
    while let Ok(Event::Track(objects)) = seen.try_recv() {
        assert_eq!(objects.len(), 2);
        tracks += 1;
    }
    assert_eq!(tracks, 60, "each picture's objects");
}
