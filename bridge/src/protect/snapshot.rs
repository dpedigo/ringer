//! The snapshots Protect asks for (GetRequest `what`), cut from the newest
//! frame the camera has. Pure Rust (the camera has no ffmpeg): the JPEG is
//! decoded at a reduced scale (1/2 to 1/8, in the IDCT, so a 2560x1920 frame
//! costs ~1 MB), cropped, resampled and encoded again.
//!
//! With live view open in the Protect app, Protect asks for a full `snapshot`
//! every 4-7 s. Around a person event it asks for `smartDetectZoneSnapshot` and
//! `smartDetectZoneSnapshotFullFoV` together; both are cut from one camera
//! snapshot. On the bench camera the cuts from the 640x480 sub stream take
//! 0.9-1.4 s with live view and AI running (from the full frame: 1.7-2.8 s).

use super::events::Events;
use crate::camera::Camera;
use anyhow::Result;
use jpeg_decoder::{Decoder, PixelFormat};
use serde_json::Value;
use std::sync::Arc;
use std::time::Duration;
use tokio::sync::Semaphore;

/// Largest picture the decoder is asked for: bounds the memory a cut takes.
const MAX_DECODE: (u32, u32) = (640, 480);
const QUALITY: u8 = 80;
/// The size of a *FullFoV picture, large enough for the square cuts too.
const FULL_FOV: (u32, u32) = (640, 360);

/// A rectangle in pixels: x, y, width, height.
type Rect = (u32, u32, u32, u32);

/// What to cut from the frame, and the output size.
#[derive(Debug, PartialEq)]
enum Cut {
    /// The whole frame at this size.
    Whole(u32, u32),
    /// A 360x360 square: the centre one, or around a box (0-1000 scale).
    Square(Option<[u32; 4]>),
}

impl Cut {
    /// The cut for a GetRequest `what`, or None to send the frame as it is.
    /// *ZoneSnapshot / motionSnapshot = 360x360 crop, *FullFoV = 640x360,
    /// snapshot = full; Protect 7.4.114 on the bench takes each of them.
    fn for_what(what: &str, last_box: Option<[u32; 4]>) -> Option<Cut> {
        if what.ends_with("FullFoV") {
            Some(Cut::Whole(FULL_FOV.0, FULL_FOV.1))
        } else if what.contains("Zone") {
            Some(Cut::Square(last_box))
        } else if what == "motionSnapshot" {
            Some(Cut::Square(None))
        } else {
            None
        }
    }

    fn out_size(&self) -> (u32, u32) {
        match self {
            Cut::Whole(w, h) => (*w, *h),
            Cut::Square(_) => (360, 360),
        }
    }

    /// The source rectangle in a `(fw, fh)` frame.
    fn rect(&self, (fw, fh): (u32, u32)) -> Rect {
        match self {
            Cut::Whole(..) => (0, 0, fw, fh),
            Cut::Square(None) => {
                let side = fw.min(fh);
                ((fw - side) / 2, (fh - side) / 2, side, side)
            }
            Cut::Square(Some(b)) => box_square(*b, (fw, fh)),
        }
    }
}

/// A square around box `[x, y, w, h]` (0-1000 scale) in a `(fw, fh)` frame,
/// with some margin, at least a quarter of the frame's short side and inside
/// the frame.
fn box_square(b: [u32; 4], (fw, fh): (u32, u32)) -> Rect {
    let [x, y, w, h] = b.map(|v| v.min(1000));
    let (cx, cy) = ((x + w / 2) * fw / 1000, (y + h / 2) * fh / 1000);
    let short = fw.min(fh);
    let side = ((w * fw / 1000).max(h * fh / 1000) * 13 / 10).clamp(short / 4, short);
    let x0 = cx.saturating_sub(side / 2).min(fw - side);
    let y0 = cy.saturating_sub(side / 2).min(fh - side);
    (x0, y0, side, side)
}

/// How long a snapshot upload to Protect may take.
const UPLOAD_TIMEOUT: Duration = Duration::from_secs(10);

/// Upload the picture a GetRequest (payload `p`) asks for, in a task of its
/// own that holds one of `uploads`' permits.
pub fn serve<C: Camera>(
    cam: &Arc<C>,
    http: &reqwest::Client,
    events: &Events,
    uploads: &Arc<Semaphore>,
    p: &Value,
) {
    let Some(uri) = p["uri"].as_str().map(String::from) else {
        return;
    };
    let what = p["what"].as_str().unwrap_or("").to_string();
    let Ok(permit) = uploads.clone().try_acquire_owned() else {
        tracing::warn!(%what, "snapshot request dropped: uploads already in flight");
        return;
    };
    let thumbnail = of_detection(&what)
        .then(|| events.thumbnail(p["filename"].as_str().unwrap_or("")))
        .flatten();
    let last_box = thumbnail
        .as_ref()
        .map_or_else(|| events.last_box(), |t| Some(t.coord));
    let kept = thumbnail.and_then(|t| t.jpeg);
    let (cam, http, fields) = (cam.clone(), http.clone(), p["formFields"].clone());
    tokio::spawn(async move {
        let _permit = permit;
        let frame = match (kept, source_size(&what, last_box)) {
            (Some(jpeg), _) => Some(jpeg),
            (None, Some((w, h))) => cam.snapshot_sized(w, h).await.map(Arc::new),
            (None, None) => cam.snapshot().await.map(Arc::new),
        };
        let Some(frame) = frame else {
            tracing::info!(%what, "no frame for the snapshot; not sent");
            return;
        };
        let jpeg = snapshot_for(&what, frame, last_box).await;
        match upload(&http, &uri, jpeg, &fields).await {
            Ok(()) => tracing::info!(%what, "uploaded snapshot"),
            Err(e) => tracing::warn!(%what, err = %e, "snapshot upload failed"),
        }
    });
}

/// Upload a JPEG to a controller snapshot URI (multipart, field "payload").
async fn upload(
    client: &reqwest::Client,
    uri: &str,
    jpeg: Vec<u8>,
    form_fields: &Value,
) -> Result<()> {
    let part = reqwest::multipart::Part::bytes(jpeg)
        .file_name("snap.jpg")
        .mime_str("image/jpeg")?;
    let mut form = reqwest::multipart::Form::new().part("payload", part);
    if let Some(obj) = form_fields.as_object() {
        for (k, v) in obj {
            if let Some(s) = v.as_str() {
                form = form.text(k.clone(), s.to_string());
            }
        }
    }
    client
        .post(uri)
        .multipart(form)
        .timeout(UPLOAD_TIMEOUT)
        .send()
        .await?
        .error_for_status()?;
    Ok(())
}

/// The source JPEG size to ask the camera for a GetRequest `what`, or None for
/// the full frame (`snapshot` and anything else that isn't cut): the cut's
/// output size, so the camera can pick its smallest stream that covers it (a
/// 640x480 sub stream for both current cut sizes on the bench camera).
fn source_size(what: &str, last_box: Option<[u32; 4]>) -> Option<(u32, u32)> {
    Cut::for_what(what, last_box).map(|cut| cut.out_size())
}

/// Whether `what` is a detection's thumbnail, which the picture kept from
/// that detection answers ([`keep_pictures`]).
fn of_detection(what: &str) -> bool {
    what.starts_with("smartDetect") || what.starts_with("motionSnapshot")
}

/// The nice value of a thread working on a picture.
const PICTURE_NICE: libc::c_int = 5;

/// Run `work` on a thread of its own, one at a time and at a lower priority
/// than the video. After a detection Protect asks for three cuts at once, and
/// together they kept the bench camera's one core from the video for over a
/// second, so frames were dropped. None if `work` panicked.
async fn behind_the_video<T: Send + 'static>(
    work: impl FnOnce() -> T + Send + 'static,
) -> Option<T> {
    static ONE: tokio::sync::Mutex<()> = tokio::sync::Mutex::const_new(());
    let one = ONE.lock().await;
    let (tx, rx) = tokio::sync::oneshot::channel();
    // Not tokio's pool: its threads go on to read video at the same priority.
    std::thread::spawn(move || {
        let _one = one;
        // Linux sets the calling thread's priority only.
        unsafe { libc::setpriority(libc::PRIO_PROCESS, 0, PICTURE_NICE) };
        let _ = tx.send(work());
    });
    rx.await.ok()
}

/// Take the pictures [`Events`] wants of the objects in view. Protect asks
/// for a detection's thumbnails right after its leave message (within 50 ms,
/// Protect 7.4.114), when the object has gone.
pub async fn keep_pictures<C: Camera>(cam: Arc<C>, events: Events) {
    loop {
        let wanted = events.wanted().await;
        let Some(jpeg) = cam.snapshot_sized(FULL_FOV.0, FULL_FOV.1).await else {
            tracing::debug!("no picture of the detection");
            continue;
        };
        match behind_the_video(move || shrink(jpeg)).await {
            Some(Ok(jpeg)) => events.keep(wanted, jpeg),
            Some(Err(e)) => tracing::debug!("the detection's picture: {e:#}; not kept"),
            None => {}
        }
    }
}

/// `jpeg` made to fit [`MAX_DECODE`], in its own proportions: kept pictures
/// stay in memory until the next motion, and a camera that refuses a sized
/// snapshot gives the full frame.
fn shrink(jpeg: Vec<u8>) -> anyhow::Result<Vec<u8>> {
    let mut d = Decoder::new(&jpeg[..]);
    d.read_info()?;
    let info = d.info().ok_or_else(|| anyhow::anyhow!("no JPEG header"))?;
    let (w, h) = (u32::from(info.width), u32::from(info.height));
    if w <= MAX_DECODE.0 && h <= MAX_DECODE.1 {
        return Ok(jpeg);
    }
    let (ow, oh) = if w * MAX_DECODE.1 >= h * MAX_DECODE.0 {
        (MAX_DECODE.0, (h * MAX_DECODE.0 / w).max(1))
    } else {
        ((w * MAX_DECODE.1 / h).max(1), MAX_DECODE.1)
    };
    cut_jpeg(&jpeg, &Cut::Whole(ow, oh))
}

/// JPEG for a GetRequest `what`, cut from `frame`. `last_box` is the last
/// detection's best box. A frame that can't be cut is sent whole.
async fn snapshot_for(
    what: &str,
    frame: impl Into<Arc<Vec<u8>>>,
    last_box: Option<[u32; 4]>,
) -> Vec<u8> {
    let src = frame.into();
    let Some(cut) = Cut::for_what(what, last_box) else {
        return Arc::unwrap_or_clone(src);
    };
    let input = src.clone();
    let started = std::time::Instant::now();
    match behind_the_video(move || cut_jpeg(&input, &cut)).await {
        Some(Ok(jpeg)) => {
            tracing::debug!(
                what,
                from = src.len(),
                to = jpeg.len(),
                ms = started.elapsed().as_millis() as u64,
                "snapshot cut"
            );
            jpeg
        }
        Some(Err(e)) => {
            tracing::debug!(what, "snapshot cut: {e:#}; sending the whole frame");
            Arc::unwrap_or_clone(src)
        }
        None => Arc::unwrap_or_clone(src),
    }
}

/// Decode `jpeg` at the smallest scale that still covers the cut (at most
/// [`MAX_DECODE`]), crop, resample to the cut's size and encode.
fn cut_jpeg(jpeg: &[u8], cut: &Cut) -> anyhow::Result<Vec<u8>> {
    let mut d = Decoder::new(jpeg);
    d.read_info()?;
    let info = d.info().ok_or_else(|| anyhow::anyhow!("no JPEG header"))?;
    let full = (u32::from(info.width), u32::from(info.height));
    let (fx, fy, fw, fh) = cut.rect(full);
    let (ow, oh) = cut.out_size();
    // A frame already within MAX_DECODE (a sized snapshot from the camera)
    // is decoded whole; a larger one is decoded at the smallest scale that
    // still covers the cut.
    let (dw, dh) = if full.0 <= MAX_DECODE.0 && full.1 <= MAX_DECODE.1 {
        full
    } else {
        // The frame size at which the source rectangle is the output size.
        let want = |n: u32, out: u32, part: u32, cap: u32| (n * out / part.max(1)).min(cap) as u16;
        let (w, h) = d.scale(
            want(full.0, ow, fw, MAX_DECODE.0),
            want(full.1, oh, fh, MAX_DECODE.1),
        )?;
        (u32::from(w), u32::from(h))
    };
    let px = d.decode()?;
    let rgb = match d.info().map(|i| i.pixel_format) {
        Some(PixelFormat::RGB24) => px,
        Some(PixelFormat::L8) => px.iter().flat_map(|&l| [l, l, l]).collect(),
        f => anyhow::bail!("unsupported JPEG pixel format {f:?}"),
    };
    // The source rectangle in decoded pixels.
    let scale = |v: u32, d: u32, f: u32| v * d / f;
    let rect = (
        scale(fx, dw, full.0),
        scale(fy, dh, full.1),
        scale(fw, dw, full.0).max(1),
        scale(fh, dh, full.1).max(1),
    );
    let out = resample(&rgb, dw, rect, ow, oh);
    let mut buf = Vec::new();
    jpeg_encoder::Encoder::new(&mut buf, QUALITY).encode(
        &out,
        ow as u16,
        oh as u16,
        jpeg_encoder::ColorType::Rgb,
    )?;
    Ok(buf)
}

/// Bilinear resample of `rect` in an RGB24 picture `width` pixels wide to
/// `ow` x `oh`, with fixed-point weights (256 per axis).
fn resample(rgb: &[u8], width: u32, (rx, ry, rw, rh): Rect, ow: u32, oh: u32) -> Vec<u8> {
    // Pixel centres in 1/256 pixel units, clamped to the rectangle.
    let coord = |o: u32, out: u32, len: u32| -> (usize, usize, u32) {
        let max = i64::from(len - 1) * 256;
        let s = (((2 * i64::from(o) + 1) * i64::from(len) * 256 / (2 * i64::from(out))) - 128)
            .clamp(0, max) as u32;
        let i = (s / 256) as usize;
        (i, (i + 1).min(len as usize - 1), s % 256)
    };
    let xs: Vec<_> = (0..ow).map(|ox| coord(ox, ow, rw)).collect();
    let mut out = Vec::with_capacity((ow * oh * 3) as usize);
    for oy in 0..oh {
        let (y0, y1, ty) = coord(oy, oh, rh);
        let top = &rgb[((ry as usize + y0) * width as usize + rx as usize) * 3..];
        let bot = &rgb[((ry as usize + y1) * width as usize + rx as usize) * 3..];
        for &(x0, x1, tx) in &xs {
            let (x0, x1) = (x0 * 3, x1 * 3);
            for c in 0..3 {
                let t = u32::from(top[x0 + c]) * (256 - tx) + u32::from(top[x1 + c]) * tx;
                let b = u32::from(bot[x0 + c]) * (256 - tx) + u32::from(bot[x1 + c]) * tx;
                out.push(((t * (256 - ty) + b * ty + 32768) >> 16) as u8);
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn pictures_are_made_one_at_a_time_behind_the_video() {
        use std::sync::atomic::{AtomicUsize, Ordering};
        static RUNNING: AtomicUsize = AtomicUsize::new(0);
        let nice = || unsafe { libc::getpriority(libc::PRIO_PROCESS, 0) };
        let own = nice();
        let work = move || {
            let others = RUNNING.fetch_add(1, Ordering::SeqCst);
            std::thread::sleep(std::time::Duration::from_millis(30));
            RUNNING.fetch_sub(1, Ordering::SeqCst);
            (others, nice())
        };
        let (a, b, c) = tokio::join!(
            behind_the_video(work),
            behind_the_video(work),
            behind_the_video(work)
        );
        let want = Some((0, own.max(PICTURE_NICE)));
        assert_eq!((a, b, c), (want, want, want));
        assert_eq!(nice(), own, "the caller keeps its priority");
        // One that panics doesn't block the next.
        assert_eq!(behind_the_video(|| panic!("bad picture")).await, None::<()>);
        assert_eq!(behind_the_video(|| 1).await, Some(1));
    }

    #[test]
    fn box_square_stays_inside_frame() {
        // Person box at the right edge of a 1920x1080 frame.
        assert_eq!(
            box_square([900, 300, 90, 300], (1920, 1080)),
            (1499, 276, 421, 421)
        );
        // A tiny box gets a quarter of the short side.
        assert_eq!(box_square([0, 0, 50, 50], (2560, 1920)), (0, 0, 480, 480));
    }

    #[test]
    fn what_picks_the_cut() {
        assert_eq!(
            Cut::for_what("smartDetectFullFoV", None),
            Some(Cut::Whole(640, 360))
        );
        let b = Some([1, 2, 3, 4]);
        assert_eq!(
            Cut::for_what("smartDetectZoneSnapshot", b),
            Some(Cut::Square(b))
        );
        assert_eq!(Cut::for_what("motionSnapshot", b), Some(Cut::Square(None)));
        assert_eq!(Cut::for_what("snapshot", b), None);
    }

    #[test]
    fn source_size_is_the_cut_output_size() {
        assert_eq!(source_size("smartDetectFullFoV", None), Some((640, 360)));
        assert_eq!(source_size("motionSnapshot", None), Some((360, 360)));
        assert_eq!(
            source_size("smartDetectZoneSnapshot", Some([1, 2, 3, 4])),
            Some((360, 360))
        );
        assert_eq!(source_size("snapshot", None), None);
    }

    /// A `w` x `h` JPEG, red on the left half and blue on the right.
    fn halves(w: u16, h: u16) -> Vec<u8> {
        let mut px = Vec::new();
        for _ in 0..h {
            for x in 0..w {
                px.extend(if x < w / 2 {
                    [220, 20, 20]
                } else {
                    [20, 20, 220]
                });
            }
        }
        let mut buf = Vec::new();
        jpeg_encoder::Encoder::new(&mut buf, 90)
            .encode(&px, w, h, jpeg_encoder::ColorType::Rgb)
            .unwrap();
        buf
    }

    /// Size and the mean colour of a JPEG.
    fn look(jpeg: &[u8]) -> ((u16, u16), [u32; 3]) {
        let mut d = Decoder::new(jpeg);
        let px = d.decode().unwrap();
        let i = d.info().unwrap();
        let mut sum = [0u32; 3];
        for p in px.chunks(3) {
            for c in 0..3 {
                sum[c] += u32::from(p[c]);
            }
        }
        let n = (px.len() / 3) as u32;
        ((i.width, i.height), sum.map(|s| s / n))
    }

    #[tokio::test]
    async fn cuts_a_camera_frame_without_ffmpeg() {
        let frame = halves(2560, 1920);
        let get = |what: &'static str, b| {
            let frame = frame.clone();
            async move { look(&snapshot_for(what, frame, b).await) }
        };
        assert_eq!(get("smartDetectFullFoV", None).await.0, (640, 360));
        assert_eq!(get("motionSnapshot", None).await.0, (360, 360));
        // A box on the right half gives a blue square, on the left a red one.
        let (size, [r, _, b]) = get("smartDetectZoneSnapshot", Some([800, 400, 100, 200])).await;
        assert_eq!(size, (360, 360));
        assert!(b > 180 && r < 60, "right box: r {r} b {b}");
        let (_, [r, _, b]) = get("smartDetectZoneSnapshot", Some([50, 400, 100, 200])).await;
        assert!(r > 180 && b < 60, "left box: r {r} b {b}");
        // The full snapshot is the frame itself.
        let full = snapshot_for("snapshot", frame.clone(), None).await;
        assert_eq!(full, frame);
        // Not a JPEG: sent as it is.
        let junk = snapshot_for("motionSnapshot", vec![1, 2, 3], None).await;
        assert_eq!(junk, vec![1, 2, 3]);
    }

    #[test]
    fn a_kept_picture_is_small() {
        let size = |w, h| look(&shrink(halves(w, h)).unwrap()).0;
        assert_eq!(size(2560, 1920), (640, 480));
        assert_eq!(size(1920, 1080), (640, 360));
        assert_eq!(size(480, 960), (240, 480));
        let small = halves(640, 480);
        assert_eq!(shrink(small.clone()).unwrap(), small);
        assert!(shrink(vec![1, 2, 3]).is_err());
    }

    #[tokio::test]
    async fn cuts_a_small_sized_camera_frame() {
        // The 640x480 JPEG the camera gives for a cut; the fast path.
        let frame = halves(640, 480);
        let get = |what: &'static str, b| {
            let frame = frame.clone();
            async move { look(&snapshot_for(what, frame, b).await) }
        };
        assert_eq!(get("smartDetectFullFoV", None).await.0, (640, 360));
        assert_eq!(get("motionSnapshot", None).await.0, (360, 360));
        let (size, [r, _, b]) = get("smartDetectZoneSnapshot", Some([800, 400, 100, 200])).await;
        assert_eq!(size, (360, 360));
        assert!(b > 180 && r < 60, "right box: r {r} b {b}");
        let (_, [r, _, b]) = get("smartDetectZoneSnapshot", Some([50, 400, 100, 200])).await;
        assert!(r > 180 && b < 60, "left box: r {r} b {b}");
    }
}
