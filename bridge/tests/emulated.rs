//! End-to-end tests in the emulated camera (`firmware/qemu/boot.sh`): build
//! the direct firmware image with the ARMv7 bridge, boot it on qemu-bench,
//! check the processes/listeners and backend, adopt from a fake Protect on the
//! host, receive video and audio, and check snapshots.
//!
//! The image runs no nginx/cgiserver/rtsp and only the bridge listens on 443;
//! the bridge registers on the camera's message bus, takes snapshots from the
//! real `device`, receives video and AAC audio from the shared-memory stream
//! buffer (no RTSP), applies Protect's settings over the bus and reads them
//! back from the bus store (`store::get`).
//!
//! Each test skips (passes with `skipped: ...`) unless qemu-bench (built by
//! `firmware/qemu/boot.sh` or `setup.sh`), the stock firmware `.pak`, podman
//! or docker and the emulator tools are present. Each takes
//! about four minutes: it boots the emulator twice (a fresh flash needs one
//! boot to create `sp`/`para`, then the image boots with `device`).

mod common;

use common::emulator::{
    adopt_and_hello, build_bridge_image, pick_ports, prepare_flash, test_dir, unavailable,
    wait_bridge_ready, wait_log, Boot, Emu, Ports,
};
use common::{fixture, flv_bodies, FakeProtect};
use serde_json::{json, Value};
use std::path::Path;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};
use tokio::io::{AsyncReadExt, AsyncWriteExt};

async fn collect_media(
    listener: tokio::net::TcpListener,
    timeout: Duration,
    want: impl Fn(&[u8]) -> bool,
) -> Option<Vec<u8>> {
    let Ok(Ok((mut sock, _))) = tokio::time::timeout(timeout, listener.accept()).await else {
        return None;
    };
    let mut got = Vec::new();
    let mut buf = [0u8; 8192];
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if want(&got) {
            break;
        }
        let remain = deadline.saturating_duration_since(Instant::now());
        match tokio::time::timeout(remain.min(Duration::from_millis(500)), sock.read(&mut buf))
            .await
        {
            Ok(Ok(n)) => {
                if n == 0 {
                    break;
                }
                got.extend_from_slice(&buf[..n]);
            }
            Ok(Err(e)) => panic!("media read: {e}"),
            Err(_) => {}
        }
    }
    Some(got)
}

fn has_video_keyframe(data: &[u8]) -> bool {
    flv_bodies(data, 0x09)
        .iter()
        .any(|b| b.len() >= 2 && b[0] >> 4 == 1 && b[1] == 1)
}

fn has_aac_audio(data: &[u8]) -> bool {
    let audio = flv_bodies(data, 0x08);
    let seq = audio
        .iter()
        .any(|b| b.starts_with(&[0xaf, 0x00, 0x14, 0x08]));
    let frame = audio
        .iter()
        .any(|b| b.starts_with(&[0xaf, 0x01]) && b.len() > 12);
    seq && frame
}

/// Width and height of the JPEG somewhere in `b` (a
/// multipart body).
fn jpeg_size(b: &[u8]) -> Option<(u32, u32)> {
    let i = b.windows(3).position(|w| w == [0xff, 0xd8, 0xff])?;
    ringer::reolink::snap::jpeg_size(&b[i..])
}

async fn snapshot_server() -> (u16, tokio::task::JoinHandle<Vec<u8>>) {
    let pem = std::fs::read(fixture("test-protect.pem")).unwrap();
    let (certs, key) = ringer::protect::tls::load_identity(&pem).unwrap();
    let cfg = rustls::ServerConfig::builder_with_provider(Arc::new(
        ringer::protect::tls::ring_provider(),
    ))
    .with_safe_default_protocol_versions()
    .unwrap()
    .with_no_client_auth()
    .with_single_cert(certs, key)
    .unwrap();
    let acceptor = tokio_rustls::TlsAcceptor::from(Arc::new(cfg));
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let handle = tokio::spawn(async move {
        let (tcp, _) = listener.accept().await.unwrap();
        let mut tls = acceptor.accept(tcp).await.unwrap();
        let mut head = Vec::new();
        let mut buf = [0u8; 1024];
        let end = loop {
            let n = tls.read(&mut buf).await.unwrap();
            assert!(n > 0, "snapshot request ended before headers");
            head.extend_from_slice(&buf[..n]);
            if let Some(i) = head.windows(4).position(|w| w == b"\r\n\r\n") {
                break i + 4;
            }
            assert!(head.len() < 64 * 1024, "snapshot request head too large");
        };
        let text = String::from_utf8_lossy(&head[..end]).to_ascii_lowercase();
        let len = text
            .lines()
            .find_map(|l| l.strip_prefix("content-length:"))
            .and_then(|v| v.trim().parse::<usize>().ok())
            .unwrap_or(0);
        if text.contains("expect: 100-continue") {
            tls.write_all(b"HTTP/1.1 100 Continue\r\n\r\n")
                .await
                .unwrap();
        }
        let mut body = head[end..].to_vec();
        while body.len() < len {
            let n = tls.read(&mut buf).await.unwrap();
            assert!(n > 0, "snapshot request body ended early");
            body.extend_from_slice(&buf[..n]);
        }
        body.truncate(len);
        tls.write_all(b"HTTP/1.1 200 OK\r\nContent-Length: 2\r\nConnection: close\r\n\r\nok")
            .await
            .unwrap();
        body
    });
    (port, handle)
}

async fn upload(h: tokio::task::JoinHandle<Vec<u8>>, what: &str) -> Vec<u8> {
    tokio::time::timeout(Duration::from_secs(40), h)
        .await
        .unwrap_or_else(|_| panic!("timed out waiting for the {what} upload"))
        .expect("snapshot upload task")
}

fn parse_listeners(tcp: &str) -> Vec<u16> {
    tcp.lines()
        .filter_map(|l| {
            let f: Vec<&str> = l.split_whitespace().collect();
            if f.len() < 4 || !f[3].eq_ignore_ascii_case("0A") {
                return None;
            }
            let port = f[1].rsplit_once(':')?.1;
            u16::from_str_radix(port, 16).ok()
        })
        .collect()
}

fn tcp_listeners(emu: &Emu) -> Vec<u16> {
    let text = emu
        .ssh("cat /proc/net/tcp /proc/net/tcp6 2>/dev/null; true")
        .unwrap_or_default();
    parse_listeners(&text)
}

fn process_names(emu: &Emu) -> Vec<String> {
    emu.ssh("cat /proc/[0-9]*/comm 2>/dev/null; true")
        .unwrap_or_default()
        .lines()
        .map(|l| l.trim().to_string())
        .filter(|l| !l.is_empty())
        .collect()
}

/// Read config keys with the bridge's `store::get` subcommand (JSON lines).
fn store_get(emu: &Emu, keys: &[&str]) -> Vec<Value> {
    let cmd = format!(
        "RUST_LOG=error /usr/bin/ringer store-get {}",
        keys.join(" ")
    );
    let out = emu
        .ssh(&cmd)
        .unwrap_or_else(|| panic!("store-get failed: {cmd}"));
    let values: Vec<Value> = out
        .lines()
        .map(str::trim)
        .filter(|l| l.starts_with('{'))
        .map(|l| {
            serde_json::from_str(l)
                .unwrap_or_else(|e| panic!("store-get output {l:?}: {e}\nall:\n{out}"))
        })
        .collect();
    assert_eq!(
        values.len(),
        keys.len(),
        "store-get returned {} lines for {keys:?}:\n{out}",
        values.len()
    );
    values
}

fn log_after<'a>(log: &'a str, needle: &str) -> &'a str {
    log.rfind(needle)
        .map(|i| &log[i..])
        .unwrap_or_else(|| panic!("log has no {needle:?}:\n{log}"))
}

/// Parse a PCM16 WAV's format and first channel, tolerating an unfinalized
/// data size (QEMU's wav backend writes the size on close).
fn parse_wav_pcm16(bytes: &[u8]) -> (u32, u16, Vec<i16>) {
    assert!(
        bytes.len() >= 44 && &bytes[..4] == b"RIFF" && &bytes[8..12] == b"WAVE",
        "not a WAV file ({} bytes)",
        bytes.len()
    );
    let mut pos = 12;
    let (mut rate, mut channels, mut bits) = (0u32, 0u16, 0u16);
    let mut data: &[u8] = &[];
    while pos + 8 <= bytes.len() {
        let id = &bytes[pos..pos + 4];
        let len = u32::from_le_bytes(bytes[pos + 4..pos + 8].try_into().unwrap()) as usize;
        let start = pos + 8;
        let end = start.saturating_add(len).min(bytes.len());
        match id {
            b"fmt " => {
                assert!(end - start >= 16, "short fmt chunk");
                assert_eq!(u16::from_le_bytes([bytes[start], bytes[start + 1]]), 1);
                channels = u16::from_le_bytes([bytes[start + 2], bytes[start + 3]]);
                rate = u32::from_le_bytes(bytes[start + 4..start + 8].try_into().unwrap());
                bits = u16::from_le_bytes([bytes[start + 14], bytes[start + 15]]);
            }
            b"data" => {
                data = if len == 0 {
                    &bytes[start..]
                } else {
                    &bytes[start..end]
                };
            }
            _ => {}
        }
        if len == 0 {
            break;
        }
        pos = start + len + (len & 1);
    }
    assert_eq!(bits, 16, "speaker WAV is not PCM16");
    assert!(rate > 0 && channels > 0, "speaker WAV has no format");
    let samples: Vec<i16> = data
        .as_chunks::<2>()
        .0
        .iter()
        .map(|c| i16::from_le_bytes(*c))
        .collect();
    if channels > 1 {
        let left = samples.iter().step_by(channels as usize).copied().collect();
        (rate, channels, left)
    } else {
        (rate, channels, samples)
    }
}

/// Dominant tone (Hz) in the non-silent part of `samples`, by Goertzel scan.
fn dominant_hz(samples: &[i16], rate: u32) -> f64 {
    let (peak_idx, peak) = samples
        .iter()
        .enumerate()
        .map(|(i, s)| (i, s.abs()))
        .max_by_key(|&(_, a)| a)
        .unwrap_or((0, 0));
    assert!(peak > 0, "silent samples");
    // Center the analysis window on the loudest sample, avoiding the silent
    // gaps when the device's jitter buffer runs dry between snapshots.
    let n = samples.len().min(8192);
    let start = peak_idx.saturating_sub(n / 2).min(samples.len() - n);
    let win = &samples[start..start + n];
    let power = |f: f64| -> f64 {
        let w = 2.0 * std::f64::consts::PI * f / rate as f64;
        let coeff = 2.0 * w.cos();
        let (mut s1, mut s2) = (0.0f64, 0.0f64);
        for &x in win {
            let s0 = x as f64 + coeff * s1 - s2;
            s2 = s1;
            s1 = s0;
        }
        s1 * s1 + s2 * s2 - coeff * s1 * s2
    };
    let mut best = (0.0, 0.0);
    let mut f = 100.0;
    while f <= 1500.0 {
        let p = power(f);
        if p > best.1 {
            best = (f, p);
        }
        f += 2.0;
    }
    let mut refined = best.0;
    let mut rf = best.0 - 2.0;
    while rf <= best.0 + 2.0 {
        let p = power(rf);
        if p > best.1 {
            best = (rf, p);
            refined = rf;
        }
        rf += 0.25;
    }
    refined
}

/// Guards against a leftover stock binary in /mnt/app stopping router's
/// watchdog feed.
fn check_router_modules(emu: &Emu) {
    let console = emu.console_log();
    assert!(
        !console.contains("[check_expected] not found"),
        "router reports an expected module missing:\n{}",
        console
            .lines()
            .filter(|l| l.contains("[check_expected]") || l.contains("expect mod_cnt"))
            .collect::<Vec<_>>()
            .join("\n")
    );
    if let Some(i) = console.find("expect mod_cnt(") {
        let rest = &console[i + "expect mod_cnt(".len()..];
        let n: usize = rest[..rest.find(')').unwrap()].parse().unwrap();
        let expected: Vec<&str> = console[..i]
            .lines()
            .rev()
            .find_map(|l| {
                let toks: Vec<&str> = l
                    .trim()
                    .trim_end_matches(',')
                    .split(',')
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .collect();
                (!toks.is_empty()
                    && toks
                        .iter()
                        .all(|t| t.len() == 4 && t.chars().all(|c| c.is_ascii_alphanumeric())))
                .then_some(toks)
            })
            .expect("expected module list before expect mod_cnt");
        assert_eq!(expected.len(), n, "router expected list vs mod_cnt({n})");
        for name in expected {
            assert!(
                console.contains(&format!("accepted event:/dev/{name}")),
                "expected module {name} did not register with router"
            );
        }
    }
}

/// No nginx, cgiserver, stock rtsp, netserver or factory; only the bridge
/// listens on 443, and the web, RTSP and Reolink app ports are closed.
fn check_direct_image(emu: &Emu, log: &str) {
    let names = process_names(emu);
    for bad in ["nginx", "cgiserver.cgi", "rtsp", "netserver", "factory"] {
        assert!(
            !names.iter().any(|n| n == bad),
            "{bad} is running in the direct image: {names:?}"
        );
    }
    let listeners = tcp_listeners(emu);
    assert_eq!(
        listeners.iter().filter(|&&p| p == 443).count(),
        1,
        "expected only the bridge listening on 443: {listeners:?}"
    );
    for port in [80u16, 554, 8443, 9000] {
        assert!(
            !listeners.contains(&port),
            "port {port} should not be listening in the direct image: {listeners:?}"
        );
    }
    assert!(
        !log.contains("moved the camera's HTTPS web UI"),
        "direct image tried to move the HTTPS port:\n{log}"
    );
}

/// Video and AAC audio arrive as extended FLV from the stream buffer (no
/// RTSP anywhere in the direct backend).
async fn check_stream_media(media: tokio::net::TcpListener, emu: &Emu) {
    let got = collect_media(media, Duration::from_secs(60), |b| {
        has_video_keyframe(b) && has_aac_audio(b)
    })
    .await
    .unwrap_or_else(|| {
        panic!(
            "no stream-buffer media connection; bridge log:\n{}",
            emu.bridge_log()
        )
    });
    assert!(
        got.starts_with(b"FLV"),
        "stream-buffer stream is not extended FLV: {:?}",
        &got[..got.len().min(16)]
    );
    let video_tags = flv_bodies(&got, 0x09);
    assert!(
        !video_tags.is_empty(),
        "no stream-buffer video tags in {} bytes",
        got.len()
    );
    assert!(
        has_video_keyframe(&got),
        "no stream-buffer H.264 keyframe tag"
    );
    assert!(
        has_aac_audio(&got),
        "no stream-buffer AAC audio (seq header + raw frames) in {} bytes",
        got.len()
    );
    let log = wait_log(
        emu,
        "the stream-buffer media path",
        Duration::from_secs(60),
        |l| l.contains("stream buffer media connected"),
    );
    assert!(
        !log.contains("rtsp media connected"),
        "direct backend used RTSP:\n{log}"
    );
    assert!(
        !log.contains("falling back to RTSP"),
        "stream buffer fell back to RTSP:\n{log}"
    );
    assert!(
        !log.contains("stream buffer RTSP audio"),
        "stream-buffer audio still used RTSP:\n{log}"
    );
    println!(
        "stream-buffer FLV: {} bytes, {} video tags, {} audio tags",
        got.len(),
        flv_bodies(&got, 0x09).len(),
        flv_bodies(&got, 0x08).len()
    );
}

/// Snapshot upload: Protect's GetRequest asks for a JPEG; the bridge takes
/// one from the camera over the bus and uploads it to our HTTPS server.
async fn check_snapshots(
    c: &mut common::Conn,
    emu: &Emu,
    snap_port: u16,
    snap_upload: tokio::task::JoinHandle<Vec<u8>>,
    motion_port: u16,
    motion_upload: tokio::task::JoinHandle<Vec<u8>>,
) {
    let snap_uri = format!("https://10.0.2.2:{snap_port}/internal/camera-upload/1");
    let _ = c
        .request(
            "GetRequest",
            json!({"what": "snapshot", "uri": snap_uri, "formFields": {}}),
        )
        .await;
    let uploaded = tokio::time::timeout(Duration::from_secs(20), snap_upload)
        .await
        .expect("timed out waiting for snapshot upload")
        .expect("snapshot upload task");
    assert!(
        uploaded.windows(2).any(|w| w == [0xff, 0xd8]) && uploaded.len() > 10_000,
        "snapshot upload wasn't a JPEG ({} bytes)",
        uploaded.len()
    );
    // The snapshot came over the real SNAP module: the reply's u32 @128 is
    // the JPEG's size.
    let log = wait_log(emu, "a bus snapshot", Duration::from_secs(20), |l| {
        l.contains("bus <- snapshot")
    });
    let snap_line = log
        .lines()
        .rev()
        .find(|l| l.contains("bus <- snapshot"))
        .unwrap();
    let field = |name: &str| -> u64 {
        snap_line
            .split_whitespace()
            .find_map(|w| w.strip_prefix(name))
            .unwrap_or_else(|| panic!("no {name} in {snap_line:?}"))
            .parse()
            .unwrap()
    };
    let len = field("len=");
    let declared = field("declared=");
    assert!(len > 10_000, "snapshot too small: {len}");
    assert_eq!(
        declared, len,
        "SNAPPIC reply u32 @128 is not the JPEG size: {snap_line}"
    );
    println!("bus snapshot: len={len} declared={declared} {snap_line}");
    // A motion snapshot is cut from the frame in the bridge (no ffmpeg on the
    // camera): a 360x360 JPEG.
    let motion_uri = format!("https://10.0.2.2:{motion_port}/internal/camera-upload/2");
    let _ = c
        .request(
            "GetRequest",
            json!({"what": "motionSnapshot", "uri": motion_uri, "formFields": {}}),
        )
        .await;
    let motion = tokio::time::timeout(Duration::from_secs(20), motion_upload)
        .await
        .expect("timed out waiting for the motion snapshot upload")
        .expect("motion snapshot upload task");
    assert_eq!(
        jpeg_size(&motion),
        Some((360, 360)),
        "motion snapshot wasn't cut to 360x360 ({} bytes)",
        motion.len()
    );
}

/// Guards against overlapping snapshot cuts each taking a bus snapshot (or
/// missing a size).
async fn check_overlapping_snapshots(c: &mut common::Conn, emu: &Emu) {
    tokio::time::sleep(Duration::from_millis(1200)).await;
    let (zone_port, zone_upload) = snapshot_server().await;
    let (full_port, full_upload) = snapshot_server().await;
    let (motion_full_port, motion_full_upload) = snapshot_server().await;
    let before = emu.bridge_log();
    let bus_before = before.matches("bus <- snapshot").count();
    let uploaded_before = before.matches("uploaded snapshot").count();
    for (what, port, id) in [
        ("smartDetectZoneSnapshot", zone_port, 3),
        ("smartDetectZoneSnapshotFullFoV", full_port, 4),
        ("motionSnapshotFullFoV", motion_full_port, 5),
    ] {
        let _ = c
            .send(
                "GetRequest",
                json!({
                    "what": what,
                    "uri": format!("https://10.0.2.2:{port}/internal/camera-upload/{id}"),
                    "formFields": {}
                }),
            )
            .await;
    }
    let (zone, full, motion_full) = tokio::join!(
        upload(zone_upload, "zone"),
        upload(full_upload, "full FoV"),
        upload(motion_full_upload, "motion full FoV"),
    );
    for (what, jpeg, size) in [
        ("smartDetectZoneSnapshot", &zone, (360, 360)),
        ("smartDetectZoneSnapshotFullFoV", &full, (640, 360)),
        ("motionSnapshotFullFoV", &motion_full, (640, 360)),
    ] {
        assert!(
            jpeg.windows(2).any(|w| w == [0xff, 0xd8]) && jpeg.len() > 1000,
            "{what} upload wasn't a JPEG ({} bytes)",
            jpeg.len()
        );
        assert_eq!(
            jpeg_size(jpeg),
            Some(size),
            "{what} wasn't cut to {size:?} ({} bytes)",
            jpeg.len()
        );
    }
    let log = wait_log(
        emu,
        "the overlapping snapshot uploads",
        Duration::from_secs(20),
        |l| l.matches("uploaded snapshot").count() >= uploaded_before + 3,
    );
    let bus_taken = log.matches("bus <- snapshot").count() - bus_before;
    assert_eq!(
        bus_taken, 1,
        "overlapping snapshots took {bus_taken} bus snapshots, expected 1"
    );
}

/// Protect's settings were applied over the bus and reached the camera's
/// config store: check the bridge log first.
fn check_settings_applied(emu: &Emu) {
    let log = wait_log(
        emu,
        "Protect's settings applied over the bus",
        Duration::from_secs(60),
        |l| {
            // One line per Get/Set pair, its changes in Protect's order.
            l.contains("Isp rotation 1 (was 0)")
                && l.contains("Isp mirroring 1 (was 0)")
                && l.contains("reolink: set Mask 1 areas [[100, 200, 300, 400]]")
        },
    );
    assert!(
        log_after(&log, "bus: registered").contains("stream buffer media connected"),
        "stream-buffer media path was not used"
    );
    let console = emu.console_log();
    assert!(
        !console.contains("mirror_rotation_state_set fail"),
        "device failed to apply SetIsp flip/mirror"
    );
    println!(
        "device log lines for mirror/flip/ISP:\n{}",
        console
            .lines()
            .filter(|l| {
                let l = l.to_ascii_lowercase();
                l.contains("mirror") || l.contains("flip") || l.contains("set isp config")
            })
            .collect::<Vec<_>>()
            .join("\n")
    );
}

/// Protect's UDP audio reaches device's speaker over AAC (ADPCM) and Opus
/// (RTP). Returns the WAV sample count before Opus and the final bridge log.
async fn check_talkback(
    c: &mut common::Conn,
    emu: &Emu,
    ports: Ports,
    wav_path: &Path,
) -> (usize, String) {
    // Protect asks for AAC over UDP; the bridge answers with its configured
    // port, opens a talk session on the bus, and feeds `device` IMA ADPCM.
    let tb = c
        .request(
            "ChangeTalkbackSettings",
            json!({
                "typeFmt": "aac", "typeIn": "serverudp",
                "samplingRate": 22050, "channels": 1, "bindPort": 7004
            }),
        )
        .await;
    assert_eq!(tb["bindPort"], ports.talkback, "talkback reply: {tb}");
    wait_log(
        emu,
        "the talkback UDP listener",
        Duration::from_secs(20),
        |l| l.contains("TALKBACK: listening on udp"),
    );

    // Send the 440 Hz ADTS fixture one frame per datagram at real time, as
    // Protect does, to the forwarded UDP port.
    let aac = std::fs::read(fixture("talk-22050.aac")).unwrap();
    let mut frames = Vec::new();
    let mut rest = &aac[..];
    while let Some((_, r)) = ringer::protect::talkback::split_adts(rest) {
        let n = rest.len() - r.len();
        frames.push(rest[..n].to_vec());
        rest = r;
    }
    assert!(rest.is_empty() && frames.len() > 30, "fixture ADTS frames");
    let udp = tokio::net::UdpSocket::bind("127.0.0.1:0").await.unwrap();
    let dest = format!("127.0.0.1:{}", ports.talkback);
    // Repeat the 1.6 s fixture so the session outlasts the device's periodic
    // snapshots (its bus task pauses for over a second on each under qemu).
    for _ in 0..4 {
        for f in &frames {
            udp.send_to(f, &dest).await.unwrap();
            tokio::time::sleep(Duration::from_micros(46_440)).await;
        }
    }

    let log = wait_log(
        emu,
        "the talkback session to end",
        Duration::from_secs(60),
        |l| l.contains("TALKBACK: speaker session ended"),
    );
    let talk = log_after(&log, "TALKBACK: listening on udp");
    assert!(talk.contains("TALKBACK: speaker opened"), "{talk}");
    assert!(talk.contains("TALKBACK: frame accepted"), "{talk}");
    assert!(!talk.contains("TALKBACK: feed failed"), "{talk}");
    assert!(talk.contains("bus -> msg=6002"), "{talk}");
    assert!(talk.contains("bus -> msg=6004"), "{talk}");
    assert!(talk.contains("bus -> msg=6003"), "{talk}");
    for msg in [6002u32, 6004] {
        assert!(
            talk.lines().any(|l| {
                l.contains("bus <-")
                    && l.contains(&format!("msg={msg}"))
                    && l.contains("ack=true")
                    && l.contains("ret=0")
            }),
            "no bus ack for msg {msg} in talkback log:\n{talk}"
        );
    }
    let end = talk
        .lines()
        .rev()
        .find(|l| l.contains("TALKBACK: speaker session ended"))
        .unwrap();
    let fed: u64 = end
        .split("fed: ")
        .nth(1)
        .and_then(|s| s.split(|c: char| !c.is_ascii_digit()).next())
        .and_then(|s| s.parse().ok())
        .unwrap_or(0);
    assert!(
        fed >= 15,
        "device did not get the 15-frame prebuffer: {end}"
    );
    println!("talkback session: {end}");

    // Guards against the Opus/RTP talk path (Protect's web UI/phone app at 24 kHz) not reaching the speaker.
    tokio::time::sleep(Duration::from_secs(2)).await;
    let aac_wav_samples = {
        let wav = std::fs::read(wav_path).unwrap_or_else(|e| panic!("speaker.wav: {e}"));
        parse_wav_pcm16(&wav).2.len()
    };
    let before_opus = emu.bridge_log();
    let speaker_ends_before = before_opus
        .matches("TALKBACK: speaker session ended")
        .count();
    let tb = c
        .request(
            "ChangeTalkbackSettings",
            json!({
                "typeFmt": "opus", "typeIn": "serverudp-rtp",
                "bindAddr": "0.0.0.0", "bindPort": 7004, "channels": 1,
                "samplingRate": 24000, "bitsPerSample": 16, "quality": 100
            }),
        )
        .await;
    assert_eq!(tb["bindPort"], ports.talkback, "opus talkback reply: {tb}");
    let udp = tokio::net::UdpSocket::bind("127.0.0.1:0").await.unwrap();
    let dest = format!("127.0.0.1:{}", ports.talkback);
    let mut enc = opus_rs::OpusEncoder::new(24_000, 1, opus_rs::Application::Voip).unwrap();
    enc.bitrate_bps = 24_000;
    let mut packet = vec![0u8; 1024];
    let mut pcm = Vec::with_capacity(480);
    let (mut seq, mut ts) = (0u16, 0u32);
    for i in 0..300u32 {
        pcm.clear();
        for n in 0..480u32 {
            let t = (i * 480 + n) as f32 / 24_000.0;
            pcm.push(((2.0 * std::f32::consts::PI * 440.0 * t).sin() * 12000.0) as i16);
        }
        let n = enc.encode_i16(&pcm, 480, &mut packet).unwrap();
        assert!(n > 0, "empty Opus packet");
        let mut rtp = Vec::with_capacity(12 + n);
        rtp.push(0x80); // RTP v2
        rtp.push(if i == 0 { 0x80 | 111 } else { 111 });
        rtp.extend_from_slice(&seq.to_be_bytes());
        rtp.extend_from_slice(&ts.to_be_bytes());
        rtp.extend_from_slice(&0x1234_5678u32.to_be_bytes());
        rtp.extend_from_slice(&packet[..n]);
        udp.send_to(&rtp, &dest).await.unwrap();
        seq = seq.wrapping_add(1);
        ts = ts.wrapping_add(480);
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    let log = wait_log(
        emu,
        "the Opus talkback session to end",
        Duration::from_secs(60),
        |l| l.matches("TALKBACK: speaker session ended").count() > speaker_ends_before,
    );
    let opus_talk = log
        .strip_prefix(&before_opus)
        .unwrap_or_else(|| log_after(&log, "TALKBACK: audio arriving, session started"));
    assert!(
        opus_talk.contains("kind=Rtp"),
        "not an RTP session:\n{opus_talk}"
    );
    assert!(
        opus_talk.contains("TALKBACK: speaker opened"),
        "{opus_talk}"
    );
    assert!(
        opus_talk.contains("TALKBACK: frame accepted"),
        "{opus_talk}"
    );
    assert!(!opus_talk.contains("TALKBACK: feed failed"), "{opus_talk}");
    let end = opus_talk
        .lines()
        .rev()
        .find(|l| l.contains("TALKBACK: speaker session ended"))
        .unwrap();
    assert!(
        end.contains("decode_errors: 0"),
        "Opus decode errors: {end}"
    );
    let fed: u64 = end
        .split("fed: ")
        .nth(1)
        .and_then(|s| s.split(|c: char| !c.is_ascii_digit()).next())
        .and_then(|s| s.parse().ok())
        .unwrap_or(0);
    assert!(fed >= 15, "device did not get the Opus prebuffer: {end}");
    println!("opus talkback session: {end}");
    (aac_wav_samples, log)
}

/// After adoption the bridge stops its adoption endpoint: 443 is closed.
fn check_adoption_closed(emu: &Emu) {
    let deadline = Instant::now() + Duration::from_secs(10);
    loop {
        let l = tcp_listeners(emu);
        if !l.contains(&443) {
            break;
        }
        assert!(
            Instant::now() < deadline,
            "bridge still listens on 443 after adoption: {l:?}"
        );
        std::thread::sleep(Duration::from_millis(200));
    }
}

/// Read the settings back through the bus store (no cgiserver/HTTP API in
/// the direct image), through the running bridge's control socket.
fn read_settings_back(emu: &Emu) {
    let vals = store_get(
        emu,
        &[
            "Isp", "IrLights", "Image", "DevName", "PowerLed", "AudioCfg", "Enc", "Mask", "MdAlarm",
        ],
    );
    let (isp, ir, image, dev, led, audio, enc, mask, md) = (
        &vals[0], &vals[1], &vals[2], &vals[3], &vals[4], &vals[5], &vals[6], &vals[7], &vals[8],
    );
    assert_eq!(
        (
            isp["Isp"]["rotation"].clone(),
            isp["Isp"]["mirroring"].clone()
        ),
        (json!(1), json!(1)),
        "SetIsp flip/mirror did not reach the bus store: {isp}"
    );
    assert_eq!(ir["IrLights"]["state"], "Off", "{ir}");
    assert_eq!(image["Image"]["bright"], 179, "{image}");
    assert_eq!(image["Image"]["sharpen"], 77, "{image}");
    assert_eq!(dev["DevName"]["name"], "Front Door Test", "{dev}");
    assert_eq!(led["PowerLed"]["eDoorbellLightState"], "Off", "{led}");
    assert_eq!(audio["AudioCfg"]["volume"], 35, "{audio}");
    assert_eq!(enc["Enc"]["mainStream"]["frameRate"], 15, "{enc}");
    assert_eq!(enc["Enc"]["mainStream"]["bitRate"], 5120, "{enc}");
    assert_eq!(
        mask["Mask"]["area"].as_array().map(Vec::len),
        Some(1),
        "{mask}"
    );
    assert_eq!(mask["Mask"]["area"][0]["block"]["width"], 300, "{mask}");
    assert_eq!(mask["Mask"]["area"][0]["block"]["height"], 400, "{mask}");
    assert_eq!(
        md["MdAlarm"]["scope"]["table"]
            .as_str()
            .unwrap()
            .matches('1')
            .count(),
        40 * 60,
        "{md}"
    );
}

/// QEMU's WAV backend records the audio codec's TX1 output through the EAC
/// DAC path; device decoded the ADPCM into that PCM. Check the captured
/// speaker signal is the fixture's 440 Hz tone (AAC, then Opus after
/// `aac_wav_samples`).
fn check_speaker_tone(wav_path: &Path, aac_wav_samples: usize) {
    let wav = std::fs::read(wav_path).unwrap_or_else(|e| panic!("speaker.wav: {e}"));
    let (rate, channels, samples) = parse_wav_pcm16(&wav);
    assert!(channels >= 1 && !samples.is_empty(), "empty speaker WAV");
    let peak = samples.iter().map(|s| s.abs()).max().unwrap_or(0);
    assert!(peak > 100, "speaker WAV is silent (peak {peak})");
    let active = samples.iter().filter(|s| s.abs() > 50).count();
    assert!(
        active > rate as usize / 10,
        "speaker WAV has only {active} active samples"
    );
    let hz = dominant_hz(&samples, rate);
    println!(
        "speaker WAV: {} bytes, {} Hz, {} ch, {} samples, {active} active, peak {peak}, tone {:.1} Hz",
        wav.len(),
        rate,
        channels,
        samples.len(),
        hz
    );
    assert!(
        (hz - 440.0).abs() < 20.0,
        "speaker PCM tone is {hz:.1} Hz, expected the 440 Hz fixture"
    );
    // Guards against the Opus/RTP session not reaching the speaker: the post-AAC WAV is the 440 Hz tone.
    let opus = &samples[aac_wav_samples.min(samples.len())..];
    assert!(
        !opus.is_empty(),
        "speaker WAV has no samples after the AAC session"
    );
    let opus_peak = opus.iter().map(|s| s.abs()).max().unwrap_or(0);
    assert!(
        opus_peak > 100,
        "Opus speaker WAV is silent (peak {opus_peak})"
    );
    let opus_active = opus.iter().filter(|s| s.abs() > 50).count();
    assert!(
        opus_active > rate as usize / 10,
        "Opus speaker WAV has only {opus_active} active samples"
    );
    let opus_hz = dominant_hz(opus, rate);
    println!(
        "opus speaker WAV: {} samples, {opus_active} active, peak {opus_peak}, tone {opus_hz:.1} Hz",
        opus.len()
    );
    assert!(
        (opus_hz - 440.0).abs() < 20.0,
        "Opus speaker PCM tone is {opus_hz:.1} Hz, expected the 440 Hz tone"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
#[ignore = "boots the emulated camera twice; takes ~4 minutes (run with --ignored)"]
async fn bridge_in_the_emulated_camera() {
    if let Some(why) = unavailable(&[]) {
        eprintln!("skipped: {why}");
        return;
    }
    let _ = ringer::protect::tls::ring_provider().install_default();
    let (dir, _cleanup) = test_dir();
    let ports = pick_ports();
    let cfg = format!(
        // `snapshot` isn't a setting: the bridge logs it and starts anyway.
        r#"name = "Emulated Doorbell"
snapshot = "snapshot.jpg"
talkback_port = {}
"#,
        ports.talkback
    );
    let pak_direct = build_bridge_image(&dir, &cfg);
    prepare_flash(&dir, &pak_direct);

    let wav_path = dir.join("speaker.wav");
    let emu = Emu::boot(
        &dir,
        &pak_direct,
        ports,
        Boot {
            net: true,
            audio_wav: Some(&wav_path),
            ..Boot::default()
        },
    );
    let log = wait_bridge_ready(&emu);
    // No preset in the config: the camera's dvr.xml makes it a doorbell.
    assert!(
        log.contains(r#"preset chosen preset="g4doorbell""#),
        "the doorbell preset wasn't chosen from dvr.xml:\n{log}"
    );
    // Guards against a leftover config key stopping the bridge instead of warning and being ignored.
    assert!(
        log.contains("`snapshot` is not a setting; ignored"),
        "no warning for the leftover snapshot config key:\n{log}"
    );
    check_router_modules(&emu);
    check_direct_image(&emu, &log);

    // The camera broadcasts 9103 day/night when a module comes online; the
    // bridge sees NIGHT (mode 1) after registering.
    let log = wait_log(
        &emu,
        "the day/night state after registration",
        Duration::from_secs(60),
        |l| l.contains("EVENT scene NIGHT"),
    );
    assert!(log_after(&log, "bus: registered").contains("EVENT scene NIGHT"));

    let protect = FakeProtect::bind().await;
    let media = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let media_port = media.local_addr().unwrap().port();
    let (snap_port, snap_upload) = snapshot_server().await;
    let (motion_port, motion_upload) = snapshot_server().await;

    let (_mac, mut c, _hello, p) = adopt_and_hello(ports, &protect).await;
    assert_eq!(p["features"]["isDoorbell"], true);

    // Ask for video from the stream buffer and send Protect's settings in the
    // same burst.
    start_video(&mut c, media_port, "emulated-direct").await;

    let left = json!([0, 0, 500, 0, 500, 1000, 0, 1000]);
    let _ = c
        .request(
            "ChangeIspSettings",
            json!({
                "irLedMode": "off", "brightness": 70, "contrast": 40,
                "saturation": 60, "sharpness": 30, "flip": 1, "mirror": 1,
                "masks": {"color": [0, 128, 128], "2": {"update": true,
                    "coord": [100, 200, 400, 200, 400, 600, 100, 600, 100, 200]}}
            }),
        )
        .await;
    let _ = c
        .request("ChangeDeviceSettings", json!({"name": "Front Door Test"}))
        .await;
    let _ = c
        .request(
            "ChangeSoundLedSettings",
            json!({"ledFaceEnabled": 0, "speakerVolume": 35, "ringVolume": 0}),
        )
        .await;
    let _ = c
        .request(
            "ChangeSmartMotionSettings",
            json!({"zones": {"1": {"coord": left, "level": 80}}}),
        )
        .await;

    check_stream_media(media, &emu).await;

    check_snapshots(
        &mut c,
        &emu,
        snap_port,
        snap_upload,
        motion_port,
        motion_upload,
    )
    .await;

    check_overlapping_snapshots(&mut c, &emu).await;

    check_settings_applied(&emu);

    let (aac_wav_samples, log) = check_talkback(&mut c, &emu, ports, &wav_path).await;

    check_adoption_closed(&emu);

    // Log what the bridge saw for the snapshot timing and HTTP fallback.
    println!(
        "emulated bridge log (snapshot/settings lines):\n{}",
        log.lines()
            .filter(|l| l.contains("snapshot") || l.contains("reolink: set") || l.contains("scene"))
            .collect::<Vec<_>>()
            .join("\n")
    );

    read_settings_back(&emu);

    drop(c);
    emu.stop();

    check_speaker_tone(&wav_path, aac_wav_samples);
}

/// Build and boot the direct image, waiting for the bus registration and the
/// adoption endpoint. The caller owns the temp dir and its cleanup guard.
async fn boot_direct(dir: &Path, log_filter: Option<&str>) -> (Emu, Ports) {
    let ports = pick_ports();
    let cfg = format!(
        r#"name = "Emulated Doorbell"
talkback_port = {}
"#,
        ports.talkback
    );
    let pak = build_bridge_image(dir, &cfg);
    prepare_flash(dir, &pak);
    let emu = Emu::boot(
        dir,
        &pak,
        ports,
        Boot {
            net: true,
            log_filter,
            ..Boot::default()
        },
    );
    wait_bridge_ready(&emu);
    (emu, ports)
}

#[derive(Default)]
struct MediaCounts {
    video: AtomicU64,
    keyframes: AtomicU64,
    audio: AtomicU64,
    bytes: AtomicU64,
    connections: AtomicU64,
}

/// Accept stream connections and count complete extended-FLV video/keyframe
/// and audio tags, across reconnects.
fn spawn_media_drain(listener: tokio::net::TcpListener) -> Arc<MediaCounts> {
    let counts = Arc::new(MediaCounts::default());
    let c2 = counts.clone();
    tokio::spawn(async move {
        loop {
            let Ok((mut sock, _)) = listener.accept().await else {
                break;
            };
            let c = c2.clone();
            c.connections.fetch_add(1, Ordering::Relaxed);
            tokio::spawn(async move {
                let mut buf = [0u8; 16384];
                let mut pending = Vec::new();
                let mut started = false;
                loop {
                    let n = match sock.read(&mut buf).await {
                        Ok(0) | Err(_) => break,
                        Ok(n) => n,
                    };
                    c.bytes.fetch_add(n as u64, Ordering::Relaxed);
                    pending.extend_from_slice(&buf[..n]);
                    if !started {
                        if pending.len() < 13 {
                            continue;
                        }
                        assert_eq!(&pending[..3], b"FLV", "media stream is not FLV");
                        pending.drain(..13);
                        started = true;
                    }
                    let mut off = 0;
                    while pending.len() >= off + 11 {
                        let kind = pending[off];
                        let size = u32::from_be_bytes([
                            0,
                            pending[off + 1],
                            pending[off + 2],
                            pending[off + 3],
                        ]) as usize;
                        let body_end = off + 11 + size;
                        let end = body_end + 4 + 16;
                        if pending.len() < end {
                            break;
                        }
                        let body = &pending[off + 11..body_end];
                        if kind == 9 {
                            c.video.fetch_add(1, Ordering::Relaxed);
                            if body.len() >= 2 && body[0] >> 4 == 1 && body[1] == 1 {
                                c.keyframes.fetch_add(1, Ordering::Relaxed);
                            }
                        } else if kind == 8 {
                            c.audio.fetch_add(1, Ordering::Relaxed);
                        }
                        off = end;
                    }
                    if off > 0 {
                        pending.drain(..off);
                    }
                }
            });
        }
    });
    counts
}

async fn wait_media(
    counts: &MediaCounts,
    what: &str,
    timeout: Duration,
    pred: impl Fn(&MediaCounts) -> bool,
) {
    let deadline = Instant::now() + timeout;
    loop {
        if pred(counts) {
            return;
        }
        assert!(
            Instant::now() < deadline,
            "timed out waiting for {what}: video={} keyframes={} audio={} bytes={} connections={}",
            counts.video.load(Ordering::Relaxed),
            counts.keyframes.load(Ordering::Relaxed),
            counts.audio.load(Ordering::Relaxed),
            counts.bytes.load(Ordering::Relaxed),
            counts.connections.load(Ordering::Relaxed),
        );
        tokio::time::sleep(Duration::from_millis(200)).await;
    }
}

fn kill_named(emu: &Emu, name: &str) -> bool {
    let cmd = format!("killall -9 {name} 2>/dev/null; echo done");
    emu.ssh(&cmd).is_some_and(|s| s.contains("done"))
}

fn wait_process(emu: &Emu, name: &str, present: bool, timeout: Duration) {
    let deadline = Instant::now() + timeout;
    loop {
        let names = process_names(emu);
        if names.iter().any(|n| n == name) == present {
            return;
        }
        assert!(
            Instant::now() < deadline,
            "timed out waiting for {name} present={present}: {names:?}"
        );
        std::thread::sleep(Duration::from_millis(500));
    }
}

fn device_log(emu: &Emu) -> String {
    emu.ssh("cat /mnt/tmp/ringer/device/current 2>/dev/null; true")
        .unwrap_or_default()
}

fn wait_device_log(
    emu: &Emu,
    what: &str,
    timeout: Duration,
    pred: impl Fn(&str) -> bool,
) -> String {
    let deadline = Instant::now() + timeout;
    loop {
        let log = device_log(emu);
        if pred(&log) {
            return log;
        }
        if Instant::now() >= deadline {
            panic!("timed out waiting for {what} in the device log:\n{log}");
        }
        std::thread::sleep(Duration::from_millis(500));
    }
}

/// Start video1 to `media` from Protect's ChangeVideoSettings.
async fn start_video(c: &mut common::Conn, media_port: u16, name: &str) {
    let dest = format!("tcp://10.0.2.2:{media_port}");
    let reply = c
        .request(
            "ChangeVideoSettings",
            json!({
                "audio": {"bitRate": 64000, "volume": 100},
                "video": {
                    "video1": {
                        "fps": 15,
                        "bitRateVbrMax": 5_000_000,
                        "avSerializer": {
                            "destinations": [dest],
                            "parameters": {"streamName": name},
                            "type": "extendedFlv"
                        }
                    }
                }
            }),
        )
        .await;
    assert!(reply["video"]["video1"]["enabled"]
        .as_bool()
        .unwrap_or(false));
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
#[ignore = "boots the emulated camera twice; takes ~4 minutes (run with --ignored)"]
async fn device_restart_in_the_emulated_camera() {
    if let Some(why) = unavailable(&[]) {
        eprintln!("skipped: {why}");
        return;
    }
    let _ = ringer::protect::tls::ring_provider().install_default();
    let (dir, _cleanup) = test_dir();
    let (emu, ports) = boot_direct(&dir, Some("ringer=info")).await;

    let protect = FakeProtect::bind().await;
    let (_mac, mut c, _hello, _agreement) = adopt_and_hello(ports, &protect).await;

    let media = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let media_port = media.local_addr().unwrap().port();
    let counts = spawn_media_drain(media);
    start_video(&mut c, media_port, "emulated-restart").await;
    wait_media(
        &counts,
        "initial stream-buffer video",
        Duration::from_secs(60),
        |c| c.keyframes.load(Ordering::Relaxed) >= 1 && c.audio.load(Ordering::Relaxed) >= 1,
    )
    .await;

    let old_pid = emu
        .ssh("pidof device")
        .unwrap_or_default()
        .trim()
        .to_string();
    assert!(!old_pid.is_empty(), "no device pid before the kill");
    let before = emu.bridge_log();
    let snap_fails_before = before.matches("reolink snapshot:").count();
    let media_conn_before = before.matches("stream buffer media connected").count();
    c.clear_backlog();
    assert!(kill_named(&emu, "device"), "could not kill device");
    wait_process(&emu, "device", false, Duration::from_secs(20));
    // A snapshot asked for while device is down fails (an error or the 28 s
    // SNAPPIC timeout).
    let _ = c
        .request(
            "GetRequest",
            json!({"what": "snapshot", "uri": "https://10.0.2.2:9/x", "formFields": {}}),
        )
        .await;
    let dlog = wait_device_log(
        &emu,
        "the supervisor logging device's exit and restart delay",
        Duration::from_secs(20),
        |l| {
            l.contains("device exited (status 137)")
                && l.contains("device exited (status 137); restarting in 15s")
        },
    );
    let kf0 = counts.keyframes.load(Ordering::Relaxed);
    let audio0 = counts.audio.load(Ordering::Relaxed);
    // No manual start: the supervisor restarts device after its backoff.
    wait_process(&emu, "device", true, Duration::from_secs(60));
    let new_pid = emu
        .ssh("pidof device")
        .unwrap_or_default()
        .trim()
        .to_string();
    assert!(
        !new_pid.is_empty() && new_pid != old_pid,
        "device was not restarted by the supervisor: old pid {old_pid:?}, new pid {new_pid:?}\n{dlog}"
    );
    let dlog = wait_device_log(
        &emu,
        "the supervisor logging the restarted device",
        Duration::from_secs(20),
        |l| l.contains(&format!("started device (pid {new_pid})")),
    );
    println!("device restart supervisor log:\n{dlog}");
    wait_log(
        &emu,
        "the snapshot asked for while device was down failing",
        Duration::from_secs(40),
        |l| l.matches("reolink snapshot:").count() > snap_fails_before,
    );
    // And once device is back, a snapshot is uploaded again.
    let (snap_port, mut snap_upload) = snapshot_server().await;
    let snap_uri = format!("https://10.0.2.2:{snap_port}/internal/camera-upload/1");
    let mut uploaded = None;
    for _ in 0..18 {
        let _ = c
            .request(
                "GetRequest",
                json!({"what": "snapshot", "uri": snap_uri, "formFields": {}}),
            )
            .await;
        if let Ok(r) = tokio::time::timeout(Duration::from_secs(5), &mut snap_upload).await {
            uploaded = Some(r.expect("snapshot upload task"));
            break;
        }
    }
    let uploaded = uploaded.expect("no snapshot uploaded after device restarted");
    assert!(
        uploaded.windows(2).any(|w| w == [0xff, 0xd8]),
        "snapshot after device restart wasn't a JPEG"
    );
    wait_media(
        &counts,
        "video after device restart",
        Duration::from_secs(90),
        |c| c.keyframes.load(Ordering::Relaxed) > kf0 && c.audio.load(Ordering::Relaxed) > audio0,
    )
    .await;
    wait_log(
        &emu,
        "the bridge re-registering its stream-buffer media after device restarts",
        Duration::from_secs(60),
        |l| l.matches("stream buffer media connected").count() > media_conn_before,
    );
    let ev = c
        .recv_where_timeout(
            "an event after device restart",
            Duration::from_secs(60),
            |m| m["functionName"] == "EventSmartMotion",
        )
        .await;
    println!(
        "after device restart: event={} video={} keyframes={} audio={}",
        ev["payload"]["edgeType"],
        counts.video.load(Ordering::Relaxed),
        counts.keyframes.load(Ordering::Relaxed),
        counts.audio.load(Ordering::Relaxed)
    );

    drop(c);
    emu.stop();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
#[ignore = "boots the emulated camera twice; takes ~4 minutes (run with --ignored)"]
async fn protect_reconnect_in_the_emulated_camera() {
    if let Some(why) = unavailable(&[]) {
        eprintln!("skipped: {why}");
        return;
    }
    let _ = ringer::protect::tls::ring_provider().install_default();
    let (dir, _cleanup) = test_dir();
    let (emu, ports) = boot_direct(&dir, Some("ringer=info")).await;

    let port = common::free_tcp_port().await;
    let protect = FakeProtect::bind_on(port).await;
    let (mac, mut c, _hello, _agreement) = adopt_and_hello(ports, &protect).await;

    let media = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let media_port = media.local_addr().unwrap().port();
    let counts = spawn_media_drain(media);
    start_video(&mut c, media_port, "emulated-reconnect").await;
    wait_media(
        &counts,
        "initial stream-buffer video",
        Duration::from_secs(60),
        |c| c.keyframes.load(Ordering::Relaxed) >= 1 && c.audio.load(Ordering::Relaxed) >= 1,
    )
    .await;

    // Protect closes the websocket and goes away (listener closed too).
    let mark = emu.bridge_log().len();
    c.close().await;
    drop(c);
    drop(protect);
    wait_log(
        &emu,
        "the bridge noticing the closed session",
        Duration::from_secs(30),
        |l| {
            l.get(mark..)
                .is_some_and(|t| t.contains("session ended") || t.contains("session error"))
        },
    );
    // The first reconnect attempt fails while Protect is gone.
    wait_log(
        &emu,
        "a failed reconnect while Protect is gone",
        Duration::from_secs(30),
        |l| {
            l.get(mark..).is_some_and(|t| {
                t.contains("session error") && t.contains("connecting")
                    || t.contains("session error: tcp connect")
            })
        },
    );

    // Protect comes back on the same address.
    let protect = FakeProtect::bind_on(port).await;
    let mut c = tokio::time::timeout(Duration::from_secs(40), protect.accept())
        .await
        .expect("timed out waiting for the bridge's reconnect");
    assert_eq!(c.uri, "/camera/1.0/ws", "adopted reconnect without token");
    assert_eq!(c.headers["adopted"], "true");
    assert_eq!(c.headers["camera-mac"], mac);
    let hello = c.recv("ubnt_avclient_hello").await;
    assert_eq!(hello["payload"]["mac"], mac);
    let _ = c.request("ubnt_avclient_paramAgreement", json!({})).await;

    // Protect asks for video again; the bridge streams from the buffer.
    let kf0 = counts.keyframes.load(Ordering::Relaxed);
    let audio0 = counts.audio.load(Ordering::Relaxed);
    start_video(&mut c, media_port, "emulated-reconnect").await;
    wait_media(
        &counts,
        "video after Protect reconnect",
        Duration::from_secs(90),
        |c| c.keyframes.load(Ordering::Relaxed) > kf0 && c.audio.load(Ordering::Relaxed) > audio0,
    )
    .await;
    let log = wait_log(
        &emu,
        "the stream-buffer path after reconnect",
        Duration::from_secs(60),
        |l| {
            l.get(mark..)
                .is_some_and(|t| t.contains("stream buffer media connected"))
        },
    );
    assert!(log
        .get(mark..)
        .is_some_and(|t| t.contains("connected (secure_transfer)")));
    println!(
        "after Protect reconnect: video={} keyframes={} audio={} connections={}",
        counts.video.load(Ordering::Relaxed),
        counts.keyframes.load(Ordering::Relaxed),
        counts.audio.load(Ordering::Relaxed),
        counts.connections.load(Ordering::Relaxed)
    );
    drop(c);
    emu.stop();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
#[ignore = "set REOLINK_EMU_SOAK_SECS=1200 to run a 20-minute emulated soak"]
async fn soak_in_the_emulated_camera() {
    let secs: u64 = match std::env::var("REOLINK_EMU_SOAK_SECS")
        .ok()
        .and_then(|v| v.parse().ok())
    {
        Some(s) if s > 0 => s,
        _ => {
            eprintln!("skipped: set REOLINK_EMU_SOAK_SECS to run the soak");
            return;
        }
    };
    if let Some(why) = unavailable(&[]) {
        eprintln!("skipped: {why}");
        return;
    }
    let _ = ringer::protect::tls::ring_provider().install_default();
    let (dir, _cleanup) = test_dir();
    let (emu, ports) = boot_direct(&dir, None).await;

    let protect = FakeProtect::bind().await;
    let (_mac, mut c, _hello, _agreement) = adopt_and_hello(ports, &protect).await;
    let media = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let media_port = media.local_addr().unwrap().port();
    let counts = spawn_media_drain(media);
    start_video(&mut c, media_port, "emulated-soak").await;
    wait_media(
        &counts,
        "initial stream-buffer video",
        Duration::from_secs(60),
        |c| c.keyframes.load(Ordering::Relaxed) >= 1 && c.audio.load(Ordering::Relaxed) >= 1,
    )
    .await;
    tokio::time::sleep(Duration::from_secs(2)).await;

    let started = Instant::now();
    let mut last_bytes = counts.bytes.load(Ordering::Relaxed);
    let mut last_kf = counts.keyframes.load(Ordering::Relaxed);
    let mut first: Option<(u64, u64, u64)> = None;
    let mut max = (0u64, 0u64, 0u64);
    let mut samples = Vec::new();
    loop {
        let elapsed = started.elapsed().as_secs();
        let cmd = r#"pid=$(pidof ringer | awk '{print $1}'); if [ -n "$pid" ]; then rss=$(awk '/VmRSS/{print $2}' /proc/$pid/status); thr=$(awk '/Threads/{print $2}' /proc/$pid/status); fds=$(ls /proc/$pid/fd 2>/dev/null | wc -l); echo "$pid $rss $thr $fds"; else echo missing; fi"#;
        let line = emu.ssh_async(cmd).await.unwrap_or_default();
        let f: Vec<u64> = line
            .split_whitespace()
            .filter_map(|w| w.parse().ok())
            .collect();
        assert!(f.len() >= 4, "soak metrics failed at {elapsed}s: {line:?}");
        let (rss, thr, fds) = (f[1], f[2], f[3]);
        let bytes = counts.bytes.load(Ordering::Relaxed);
        let kf = counts.keyframes.load(Ordering::Relaxed);
        assert!(
            bytes > last_bytes && (elapsed == 0 || kf > last_kf),
            "media stalled at {elapsed}s: bytes {last_bytes}->{bytes}, keyframes {last_kf}->{kf}"
        );
        last_bytes = bytes;
        last_kf = kf;
        first.get_or_insert((rss, thr, fds));
        max = (max.0.max(rss), max.1.max(thr), max.2.max(fds));
        samples.push((elapsed, rss, thr, fds));
        println!(
            "soak t={elapsed}s rss_kb={rss} threads={thr} fds={fds} media_mb={} keyframes={kf} connections={}",
            bytes / (1024 * 1024),
            counts.connections.load(Ordering::Relaxed)
        );
        if elapsed >= secs {
            break;
        }
        tokio::time::sleep(Duration::from_secs(60.min(secs - elapsed).max(1))).await;
    }
    let (r0, t0, f0) = first.unwrap();
    // Ignore the first few minutes of warm-up (decoder/encoder setup, log
    // buffers and allocator arenas), then flag any growth.
    let warm = samples
        .iter()
        .find(|(t, _, _, _)| *t >= 180)
        .copied()
        .unwrap_or(samples[0]);
    println!(
        "soak summary: {} samples over {}s; first rss={r0}KB threads={t0} fds={f0}; warm(t={}s) rss={}KB threads={} fds={}; max rss={}KB threads={} fds={}",
        samples.len(),
        started.elapsed().as_secs(),
        warm.0,
        warm.1,
        warm.2,
        warm.3,
        max.0,
        max.1,
        max.2
    );
    let (_, r1, t1, f1) = *samples.last().unwrap();
    assert!(
        r1 <= warm.1 + 2048 && max.0 <= warm.1 + 2048,
        "bridge RSS grew after warm-up from {} to {} KB (max {}) over {}s",
        warm.1,
        r1,
        max.0,
        started.elapsed().as_secs()
    );
    assert!(
        t1 <= t0 + 2 && f1 <= f0 + 8,
        "bridge threads/fds grew from {t0}/{f0} to {t1}/{f1}"
    );
    drop(c);
    emu.stop();
}
