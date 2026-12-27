//! What the video path costs, as counts: sends and allocations per picture.
//! They are the same on any machine, unlike CPU time (AGENTS.md, "The hot path is counted").

mod common;

use common::flv_tags;
use ringer::camera::VideoCodec;
use ringer::media::sink::Target;
use ringer::media::xflv::StreamInfo;
use ringer::reolink::stream;
use ringer::reolink::streambuf::Writer;
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::io::Read;
use std::net::{TcpListener, TcpStream};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Duration;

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

fn picture(nal: u8) -> Vec<u8> {
    let mut p = vec![0x55; PICTURE];
    p[..5].copy_from_slice(&[0, 0, 0, 1, nal]);
    p
}

/// `stream_once` on a thread of its own, its allocations `counted`, and the
/// media server's end of its connection, past the first picture.
fn start_stream(channel: u32, counted: bool) -> (Writer, TcpStream) {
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
        osd: Default::default(),
        on_codec: None,
        connected: Default::default(),
    };
    for nal in [&[0x67, 0x42, 0xc0, 0x1e][..], &[0x68, 0xce, 0x3c, 0x80]] {
        writer.write_nal(nal, 0, VideoCodec::H264).unwrap();
    }
    std::thread::spawn(move || {
        COUNTED.set(counted);
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(stream::stream_once(channel, 0, &target, None))
    });
    // The stream starts at whatever is written once its reader is there.
    std::thread::sleep(Duration::from_millis(200));
    writer
        .write_nal(&picture(0x65)[4..], 0, VideoCodec::H264)
        .unwrap();
    let (mut sock, _) = server.accept().unwrap();
    sock.set_read_timeout(Some(Duration::from_millis(500)))
        .unwrap();
    let mut buf = vec![0; 64 * 1024];
    let mut got = 0;
    while got < PICTURE {
        got += sock.read(&mut buf).expect("the first picture");
    }
    (writer, sock)
}

fn write_picture(writer: &mut Writer, n: u64) {
    writer
        .write_video_frame(&picture(0x41), false, n * 66_000, VideoCodec::H264)
        .unwrap();
}

#[test]
fn audio_and_the_next_picture_go_out_in_one_send() {
    let (mut writer, mut sock) = start_stream(channel(0), false);
    // A 16 kHz mono AAC-LC ADTS frame, as `device` writes it.
    let mut aac = vec![0u8; 256];
    aac[..7].copy_from_slice(&[0xff, 0xf9, 0x60, 0x40, 0x20, 0x02, 0x00]);
    let mut buf = vec![0; 64 * 1024];
    for n in 1..=20 {
        writer.write_audio(&aac, 4, 0).unwrap();
        // Long enough for the audio to be read, and sent if it doesn't wait.
        std::thread::sleep(Duration::from_millis(25));
        write_picture(&mut writer, n);
        // One read takes what one send gave the loopback.
        let len = sock.read(&mut buf).expect("a picture");
        let kinds: Vec<u8> = flv_tags(&buf[..len]).iter().map(|t| t.0).collect();
        assert!(kinds.contains(&0x08), "picture {n}: no audio in {kinds:?}");
        assert_eq!(kinds.last(), Some(&0x09), "picture {n}: {kinds:?}");
    }
}

#[test]
fn a_picture_is_not_copied_to_new_memory() {
    const PICTURES: usize = 50;
    let (mut writer, mut sock) = start_stream(channel(1), true);
    let mut buf = vec![0; 64 * 1024];
    let mut before = (0, 0);
    let counts = || {
        (
            ALLOCATIONS.load(Ordering::Relaxed),
            ALLOCATED.load(Ordering::Relaxed),
        )
    };
    // The first ones grow the buffers that are reused after.
    for n in 1..=10 + PICTURES {
        if n == 11 {
            before = counts();
        }
        write_picture(&mut writer, n as u64);
        let mut got = 0;
        while got < PICTURE {
            got += sock.read(&mut buf).expect("a picture");
        }
    }
    let after = counts();
    let allocations = (after.0 - before.0) as f64 / PICTURES as f64;
    let bytes = (after.1 - before.1) / PICTURES;
    println!("per picture: {allocations} allocations, {bytes} bytes");
    assert!(allocations <= 2.0, "{allocations} allocations a picture");
    assert!(bytes < PICTURE / 8, "{bytes} bytes allocated a picture");
}
