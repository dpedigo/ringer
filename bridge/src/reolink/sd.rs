//! The Reolink SD card: where `recorder` writes MP4 recordings and how to
//! find them by time.
//!
//! From `libStorageFileManager.so`, `recorder` and the doorbell firmware:
//! the card is mounted by `autosd.sh` at `/mnt/sda` (vfat or exfat), and
//! `recorder` writes ISO MP4 files (`bc_mp4_*`, H.264/H.265 + AAC) under
//! `Mp4Record/YYYY-MM-DD/` (with an optional `U<len><uid>-<device>` directory
//! above `Mp4Record`). File names are
//! `Rec<stream><len><ver>_<date>_<start>_<end>_... .mp4`, where `<date>` is
//! `YYYYMMDD` or `DSTYYYYMMDD`, and start/end are local `HHMMSS`. `RecM` is
//! the main stream, `RecS`/`RecE`/`RecC`/`RecA` the other stream types.
//! The file itself is a normal MP4 (Protect zips it as-is; no conversion).
//!
//! The local times are in the camera's timezone ([`super::timezone`]).
//!
//! Card state (mounted, size, used) comes from the storage module (`STG_`,
//! module 125) with `MSG_STG_INFO_GET` (21101); `/proc/mounts` is used only
//! to locate the mount point for reading the files. The sandbox router has no
//! `STG_` (-10009), so these layouts come from `recorder`'s code, not a
//! capture.

use crate::camera::{RecordMode, RecordStream, Recording, SdCard};
use crate::clock::{civil_from_days, days_from_civil};
use crate::reolink::bus::Bus;
use crate::reolink::le;
use crate::reolink::store;
use crate::reolink::timezone::TimeZone;
use anyhow::{bail, ensure, Context, Result};
use std::path::Path;
use std::time::Duration;

/// Module `STG_`: storage manager in `recorder`.
pub const STG: u32 = 125;
/// `MSG_STG_INFO_GET`: storage slots and usage. Request payload is empty; the
/// reply is 0xa88 bytes: `{u32 count, ... slot 0 at offset 0, stride 0x54}`.
pub const MSG_STG_INFO_GET: u32 = 21101;
/// `MSG_STG_MOUNT_INFO_NOTIFY`: 8-byte broadcast `{u32 mounted, u32 count}`.
pub const MSG_STG_MOUNT_INFO_NOTIFY: u32 = 21106;
/// `MSG_STG_STAT_NOTIFY` (1168 bytes): `recorder` sends it to a module that
/// has just registered, and when the number of cards or the disk-full state
/// changes or a format starts, not when the used space grows
/// (`FUN_00023410`, `FUN_00022b0c`).
pub const MSG_STG_STAT_NOTIFY: u32 = 21103;
pub const MSG_STG_FORMAT: u32 = 21102;
const TIMEOUT: Duration = Duration::from_secs(8);

/// `MSG_CFG_REC_TASK_SET`/`NOTIFY` struct (688 bytes): word 0 is the channel,
/// word 1 is recording enabled, word 2 is post-record seconds, words 3..170
/// are the 168 hourly schedule masks (7 days x 24 h). Each mask's bits:
/// 0 motion, 16 timing (continuous), 18 person, 19 vehicle, 22 dog/cat,
/// 23 visitor (doorbell).
const REC_TASK_ENABLE: usize = 4;
const REC_TASK_SCHEDULE: usize = 12;
const REC_TASK_HOURS: usize = 168;
const REC_TASK_TIMING: u32 = 1 << 16;
const REC_TASK_EVENTS: u32 = 0x00cc_0001;

/// Apply `mode` to a 688-byte REC_TASK struct: `Off` disables recording,
/// `FullTime` sets the timing bit in every hour, `SmartDetect` clears it and
/// keeps the event bits (all of them in an hour that had none).
fn patch_record_mode(b: &mut [u8], mode: RecordMode) -> Result<()> {
    ensure!(
        b.len() == store::REC_TASK.len,
        "REC_TASK is {} bytes, expected {}",
        b.len(),
        store::REC_TASK.len
    );
    le::put(b, REC_TASK_ENABLE, u32::from(mode != RecordMode::Off))?;
    if mode == RecordMode::Off {
        return Ok(());
    }
    for h in 0..REC_TASK_HOURS {
        let off = REC_TASK_SCHEDULE + h * 4;
        let mut w = le::get(b, off)?;
        if mode == RecordMode::FullTime {
            w |= REC_TASK_TIMING;
        } else {
            w &= !REC_TASK_TIMING;
            if w & REC_TASK_EVENTS == 0 {
                w |= REC_TASK_EVENTS;
            }
        }
        le::put(b, off, w)?;
    }
    Ok(())
}

/// Set Reolink's recording mode from Protect's Internal Storage Manage. An
/// unchanged schedule isn't written again.
pub async fn set_record_mode(bus: &Bus, mode: RecordMode) -> Result<()> {
    store::edit(bus, &store::REC_TASK, |b| patch_record_mode(b, mode)).await?;
    Ok(())
}

/// `MSG_STG_FORMAT`: 72 bytes `{u32 count, [u32 id, u32 fs_type] x 8}`.
/// The stock API sends one storage, number 0, with fs type 1 (an IPC's).
pub async fn format_card(bus: &Bus) -> Result<()> {
    let d = le::words(&[1, 0, 1], 72);
    let a = bus
        .request(STG, MSG_STG_FORMAT, d, Duration::from_secs(60))
        .await?;
    ensure!(a.ret == 0, "MSG_STG_FORMAT failed ({})", a.ret);
    Ok(())
}

/// Unmount the mounted SD card from the bridge process (lazy, so recorder's
/// open files don't block it) and report success. A reboot or reinsertion
/// mounts it again.
pub fn unmount_card() -> Result<()> {
    let (mount, _) = card_mount().context("no mounted SD card")?;
    let path = std::ffi::CString::new(mount.as_str()).context("mount path has NUL")?;
    let r = unsafe { libc::umount2(path.as_ptr(), libc::MNT_DETACH) };
    if r != 0 {
        return Err(std::io::Error::last_os_error()).with_context(|| format!("umount {mount}"));
    }
    Ok(())
}

/// Mount points `autosd.sh` uses for the SD card (`/mnt/sda`, `/mnt/sd2`,
/// `/mnt/sd3`), and `/mnt/sd`, which the stock `K99_Sys` unmounts and
/// `ftpd` serves.
fn is_sd_mount(mount_point: &str) -> bool {
    mount_point == "/mnt/sda"
        || mount_point == "/mnt/sd2"
        || mount_point == "/mnt/sd3"
        || mount_point == "/mnt/sd"
}

fn card_mount_from(text: &str) -> Option<(String, String)> {
    text.lines().find_map(|line| {
        let mut f = line.split_whitespace();
        let device = f.next()?;
        let mount_point = f.next()?;
        is_sd_mount(mount_point).then(|| (mount_point.to_string(), device.to_string()))
    })
}

/// The mounted card's `(mount_point, device)`, if one is mounted and its
/// directory exists.
pub fn card_mount() -> Option<(String, String)> {
    let mounts = std::fs::read_to_string("/proc/mounts").ok()?;
    let (mount_point, device) = card_mount_from(&mounts)?;
    Path::new(&mount_point)
        .is_dir()
        .then_some((mount_point, device))
}

/// Card serial from sysfs, falling back to the mount's device name.
fn card_serial(device: &str) -> String {
    for path in [
        "/sys/block/mmcblk0/device/serial",
        "/sys/block/mmcblk0/device/cid",
    ] {
        if let Ok(s) = std::fs::read_to_string(path) {
            let s = s.trim();
            if !s.is_empty() {
                return s.to_string();
            }
        }
    }
    if !device.is_empty() {
        device.to_string()
    } else {
        "reolink-sd".to_string()
    }
}

/// Parse an `MSG_STG_INFO_GET` reply: `(size, used)` bytes when a formatted,
/// mounted card is present, else `None`.
///
/// `recorder`'s `FUN_00023954` fills the 0xa88-byte reply from
/// `_sfm_av_rec_file_attr_`/`_sfm_fs_info_`: word 0 is the device count
/// (1 with a card), word 12 is "formatted/entry present", word 13 is the
/// storage module's mounted/init flag, words 8-9 are total bytes (64-bit LE),
/// words 10-11 are free/remaining bytes, and words 5/6 are the same in MiB.
fn parse_stg_info(data: &[u8]) -> Result<Option<(u64, u64)>> {
    ensure!(
        data.len() >= 0xa88,
        "MSG_STG_INFO_GET reply is {} bytes, expected 2696 (0xa88)",
        data.len()
    );
    let count = le::get(data, 0)?;
    if count == 0 {
        return Ok(None);
    }
    let formatted = le::get(data, 0x30)? != 0;
    let mounted = le::get(data, 0x34)? != 0;
    if !formatted || !mounted {
        return Ok(None);
    }
    let size = le::u64_at(data, 0x20);
    let free = le::u64_at(data, 0x28);
    let size = if size != 0 {
        size
    } else {
        (le::get(data, 0x14)? as u64) << 20
    };
    let free = if free != 0 || size == 0 {
        free
    } else {
        (le::get(data, 0x18)? as u64) << 20
    };
    Ok(Some((size, size.saturating_sub(free))))
}

/// The mounted SD card's state over the bus (`MSG_STG_INFO_GET` to module
/// `STG_`). `/proc/mounts` supplies only the mount point and sysfs the serial.
pub async fn card_info_bus(bus: &Bus) -> Result<Option<SdCard>> {
    let ack = bus
        .request(STG, MSG_STG_INFO_GET, Vec::new(), TIMEOUT)
        .await?;
    if ack.ret != 0 {
        bail!("MSG_STG_INFO_GET failed: ret {}", ack.ret);
    }
    let Some((size, used)) = parse_stg_info(&ack.data)? else {
        tracing::debug!(len = ack.data.len(), "MSG_STG_INFO_GET: no mounted card");
        return Ok(None);
    };
    let (mount_point, device) =
        card_mount().unwrap_or_else(|| ("/mnt/sda".to_string(), "/dev/mmcblk0p1".to_string()));
    let card = SdCard {
        mount_point,
        serial: card_serial(&device),
        size,
        used,
    };
    tracing::debug!(
        len = ack.data.len(),
        mount = %card.mount_point,
        size = card.size,
        used = card.used,
        "MSG_STG_INFO_GET: mounted card"
    );
    Ok(Some(card))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct ParsedName {
    stream: char,
    begin_ms: u64,
    end_ms: u64,
    /// The end time token is `000000`: recorder writes this while the file is
    /// still open, then renames it with the real end time, which can also be
    /// midnight ([`ended_at_midnight`]).
    no_end: bool,
}

/// Whether a file named without an end was last written at the midnight
/// `end_ms`, and is done: it ended then. Any other is still open, or was when
/// the camera lost power.
fn ended_at_midnight(modified_ms: u64, end_ms: u64, now_ms: u64) -> bool {
    const SLACK_MS: u64 = 30_000;
    modified_ms.abs_diff(end_ms) <= SLACK_MS && now_ms > modified_ms + 2 * SLACK_MS
}

fn modified_ms(entry: &std::fs::DirEntry) -> Option<u64> {
    let t = entry.metadata().ok()?.modified().ok()?;
    let since = t.duration_since(std::time::UNIX_EPOCH).ok()?;
    Some(since.as_millis() as u64)
}

fn parse_date(s: &str) -> Option<(i32, u32, u32)> {
    let digits: String = s.chars().filter(|c| *c != '-').collect();
    if digits.len() != 8 || !digits.chars().all(|c| c.is_ascii_digit()) {
        return None;
    }
    let y: i32 = digits[0..4].parse().ok()?;
    let mo: u32 = digits[4..6].parse().ok()?;
    let d: u32 = digits[6..8].parse().ok()?;
    ((1..=12).contains(&mo) && (1..=31).contains(&d)).then_some((y, mo, d))
}

fn parse_time(s: &str) -> Option<(u32, u32, u32)> {
    if s.len() != 6 || !s.chars().all(|c| c.is_ascii_digit()) {
        return None;
    }
    let h: u32 = s[0..2].parse().ok()?;
    let m: u32 = s[2..4].parse().ok()?;
    let sec: u32 = s[4..6].parse().ok()?;
    (h < 24 && m < 60 && sec <= 60).then_some((h, m, sec))
}

fn parse_file_name(name: &str, tz: &TimeZone) -> Option<ParsedName> {
    let stem = name
        .strip_suffix(".mp4")
        .or_else(|| name.strip_suffix(".MP4"))?;
    let mut parts = stem.split('_');
    let prefix = parts.next()?;
    let b = prefix.as_bytes();
    if b.len() != 6 || &b[..3] != b"Rec" {
        return None;
    }
    let stream = b[3] as char;
    if !matches!(stream, 'M' | 'S' | 'E' | 'C' | 'A')
        || !b[4].is_ascii_hexdigit()
        || !b[5].is_ascii_hexdigit()
    {
        return None;
    }
    let date_token = parts.next()?;
    let (date, dst_flag) = match date_token.strip_prefix("DST") {
        Some(rest) => (rest, true),
        None => (date_token, false),
    };
    let (y, mo, d) = parse_date(date)?;
    let (h1, m1, s1) = parse_time(parts.next()?)?;
    let end_token = parts.next()?;
    let no_end = end_token == "000000";
    let (h2, m2, s2) = parse_time(end_token)?;
    let begin_ms = tz.local_to_utc_ms(y, mo, d, h1, m1, s1, dst_flag)?;
    let mut end_ms = tz.local_to_utc_ms(y, mo, d, h2, m2, s2, dst_flag)?;
    if end_ms <= begin_ms {
        // The clocks went back during it: the prefix is right for its start.
        end_ms = tz.local_to_utc_ms(y, mo, d, h2, m2, s2, !dst_flag)?;
    }
    if end_ms <= begin_ms {
        // A recording crossing midnight ends on the next day (or a zero end
        // time means the same).
        let (y, mo, d) = civil_from_days(days_from_civil(y as i64, mo, d) + 1);
        end_ms = tz.local_to_utc_ms(y as i32, mo, d, h2, m2, s2, dst_flag)?;
    }
    Some(ParsedName {
        stream,
        begin_ms,
        end_ms,
        no_end,
    })
}

/// Add the files under `dir` that `wanted` takes to `out`.
fn walk(
    dir: &Path,
    depth: usize,
    tz: &TimeZone,
    wanted: &impl Fn(&ParsedName) -> bool,
    out: &mut Vec<Recording>,
) {
    if depth > 6 {
        return;
    }
    let entries = match std::fs::read_dir(dir) {
        Ok(e) => e,
        Err(e) => {
            tracing::debug!(path = %dir.display(), err = %e, "sd scan: cannot read directory");
            return;
        }
    };
    for entry in entries.flatten() {
        let Ok(ft) = entry.file_type() else {
            continue;
        };
        if ft.is_dir() {
            walk(&entry.path(), depth + 1, tz, wanted, out);
        } else if ft.is_file() {
            let Ok(name) = entry.file_name().into_string() else {
                continue;
            };
            let Some(parsed) = parse_file_name(&name, tz).filter(wanted) else {
                continue;
            };
            if parsed.no_end
                && !modified_ms(&entry)
                    .is_some_and(|t| ended_at_midnight(t, parsed.end_ms, crate::clock::now_ms()))
            {
                continue;
            }
            out.push(Recording {
                name,
                path: entry.path(),
                begin_ms: parsed.begin_ms,
                end_ms: parsed.end_ms,
            });
        }
    }
}

/// Recordings on the card at `root` whose interval overlaps `[begin_ms,
/// end_ms]`, oldest first, from `stream`'s files (`RecM` main, `RecS` sub).
pub fn recordings_in(
    root: &Path,
    begin_ms: u64,
    end_ms: u64,
    tz: &TimeZone,
    stream: RecordStream,
) -> Vec<Recording> {
    let stream = match stream {
        RecordStream::Main => 'M',
        RecordStream::Sub => 'S',
    };
    let wanted = |f: &ParsedName| f.stream == stream && f.end_ms > begin_ms && f.begin_ms < end_ms;
    let mut out = Vec::new();
    walk(root, 0, tz, &wanted, &mut out);
    out.sort_by(|a, b| {
        a.begin_ms
            .cmp(&b.begin_ms)
            .then_with(|| a.name.cmp(&b.name))
    });
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn stg_reply(count: u32, format: u32, mount: u32, size: u64, free: u64) -> Vec<u8> {
        let mut b = vec![0u8; 0xa88];
        let mut put = |off: usize, v: u32| b[off..off + 4].copy_from_slice(&v.to_le_bytes());
        put(0, count);
        put(0x14, (size >> 20) as u32);
        put(0x18, (free >> 20) as u32);
        put(0x20, size as u32);
        put(0x24, (size >> 32) as u32);
        put(0x28, free as u32);
        put(0x2c, (free >> 32) as u32);
        put(0x30, format);
        put(0x34, mount);
        b
    }

    #[test]
    fn parses_reolink_file_names() {
        let tz = TimeZone::utc();
        let p = parse_file_name("RecM00_20261215_120000_120030_0_0_0_0_0.mp4", &tz).unwrap();
        assert_eq!(p.stream, 'M');
        assert_eq!(
            p.begin_ms,
            tz.local_to_utc_ms(2026, 12, 15, 12, 0, 0, false).unwrap()
        );
        assert_eq!(
            p.end_ms,
            tz.local_to_utc_ms(2026, 12, 15, 12, 0, 30, false).unwrap()
        );
        let dst = parse_file_name("RecS1A_DST20261215_120000_000000_x.mp4", &tz).unwrap();
        assert_eq!(dst.stream, 'S');
        assert_eq!(dst.begin_ms, p.begin_ms);
        assert_eq!(
            dst.end_ms,
            tz.local_to_utc_ms(2026, 12, 16, 0, 0, 0, true).unwrap()
        );
        assert!(parse_file_name("RecM00_20261315_120000_120030_x.mp4", &tz).is_none());
        assert!(parse_file_name("RecX00_20261215_120000_120030_x.mp4", &tz).is_none());
        assert!(parse_file_name("something.mp4", &tz).is_none());
    }

    #[test]
    fn recording_crossing_midnight_ends_the_next_day() {
        let tz = TimeZone::Fixed {
            offset: 28800,
            dst: None,
        };
        for (date, next) in [
            ("20261031", (2026, 11, 1)),
            ("20261130", (2026, 12, 1)),
            ("20261231", (2027, 1, 1)),
            ("20270228", (2027, 3, 1)),
            ("20280228", (2028, 2, 29)),
        ] {
            let p = parse_file_name(&format!("RecM00_{date}_235950_000020_x.mp4"), &tz).unwrap();
            let (y, mo, d) = next;
            assert_eq!(
                Some(p.end_ms),
                tz.local_to_utc_ms(y, mo, d, 0, 0, 20, false),
                "{date}"
            );
            assert_eq!(p.end_ms - p.begin_ms, 30_000, "{date}");
        }
    }

    #[test]
    fn recording_over_the_end_of_dst_is_short() {
        // US Pacific: 2:00 DST becomes 1:00 on 2026-11-01.
        let words = [28800, 1, 1, 3, 2, 0, 2, 0, 0, 11, 1, 0, 2, 0, 0];
        let tz = TimeZone::from_bus_payload(&le::words(&words, 60)).unwrap();
        let p = parse_file_name("RecM00_DST20261101_015950_010020_x.mp4", &tz).unwrap();
        assert_eq!(p.end_ms - p.begin_ms, 30_000);
        // Over midnight the same day: still the next day's end.
        let p = parse_file_name("RecM00_DST20261031_235950_000020_x.mp4", &tz).unwrap();
        assert_eq!(p.end_ms - p.begin_ms, 30_000);
    }

    #[test]
    fn a_recording_can_end_at_midnight() {
        let (root, tz) = (crate::fsutil::TestDir::new("sd-midnight"), TimeZone::utc());
        std::fs::create_dir_all(&*root).unwrap();
        let name = "RecM00_20261215_235930_000000_0_0_0_0_0.mp4";
        let midnight = tz.local_to_utc_ms(2026, 12, 16, 0, 0, 0, false).unwrap();
        let file = std::fs::File::create(root.join(name)).unwrap();
        for (written, found) in [
            (midnight, 1),
            (midnight + 2000, 1),
            // Cut off by a power loss, long before.
            (midnight - 3_600_000, 0),
        ] {
            let at = std::time::UNIX_EPOCH + Duration::from_millis(written);
            file.set_modified(at).unwrap();
            let got = recordings_in(&root, 0, u64::MAX, &tz, RecordStream::Main);
            assert_eq!(got.len(), found, "{written}");
        }
        assert!(
            !ended_at_midnight(midnight, midnight, midnight + 5000),
            "may still be written to"
        );
    }

    #[test]
    fn stg_info_reply_fields() {
        let size = 64 * 1024 * 1024 * 1024u64;
        let free = 16 * 1024 * 1024 * 1024u64;
        let data = stg_reply(1, 1, 1, size, free);
        assert_eq!(parse_stg_info(&data).unwrap(), Some((size, size - free)));
        assert_eq!(parse_stg_info(&stg_reply(0, 0, 0, 0, 0)).unwrap(), None);
        assert_eq!(
            parse_stg_info(&stg_reply(1, 0, 1, size, free)).unwrap(),
            None
        );
        assert_eq!(
            parse_stg_info(&stg_reply(1, 1, 0, size, free)).unwrap(),
            None
        );
        assert!(parse_stg_info(&vec![0u8; 0xa87]).is_err());
    }

    #[test]
    fn mount_parser_finds_sd_only() {
        let mounts = "\
proc /proc proc rw 0 0
/dev/mtdblock4 /mnt/para ubifs rw 0 0
/dev/mmcblk0p1 /mnt/sda vfat rw,dirsync 0 0
";
        assert_eq!(
            card_mount_from(mounts),
            Some(("/mnt/sda".to_string(), "/dev/mmcblk0p1".to_string()))
        );
        assert_eq!(card_mount_from("proc /proc proc rw 0 0\n"), None);
    }

    #[test]
    fn record_mode_updates_task() {
        let mut b = vec![0u8; 688];
        le::put(&mut b, REC_TASK_ENABLE, 1).unwrap();
        for h in 0..REC_TASK_HOURS {
            le::put(&mut b, REC_TASK_SCHEDULE + h * 4, REC_TASK_EVENTS).unwrap();
        }
        let enabled = |b: &[u8]| le::get(b, REC_TASK_ENABLE).unwrap();
        let first_hour = |b: &[u8]| le::get(b, REC_TASK_SCHEDULE).unwrap();
        patch_record_mode(&mut b, RecordMode::FullTime).unwrap();
        assert_eq!(enabled(&b), 1);
        assert_eq!(first_hour(&b), REC_TASK_EVENTS | REC_TASK_TIMING);
        patch_record_mode(&mut b, RecordMode::SmartDetect).unwrap();
        assert_eq!(first_hour(&b), REC_TASK_EVENTS);
        patch_record_mode(&mut b, RecordMode::Off).unwrap();
        assert_eq!(enabled(&b), 0);
    }

    #[test]
    fn scans_fake_card_by_time_and_stream() {
        let root = crate::fsutil::TestDir::new("sd");
        let day = root.join("Mp4Record/2026-12-15");
        std::fs::create_dir_all(&day).unwrap();
        for name in [
            "RecM00_20261215_120000_120030_0_0_0_0_0.mp4",
            "RecM00_20261215_120100_120130_0_0_0_0_0.mp4",
            "RecS00_20261215_120000_120030_0_0_0_0_0.mp4",
            "RecM00_20261215_130000_130030_0_0_0_0_0.mp4",
            "RecM00_20261215_120200_000000_0_0_0_0_0.mp4",
        ] {
            std::fs::write(day.join(name), b"x").unwrap();
        }
        let tz = TimeZone::utc();
        let begin = tz.local_to_utc_ms(2026, 12, 15, 11, 59, 0, false).unwrap();
        let end = tz.local_to_utc_ms(2026, 12, 15, 12, 5, 0, false).unwrap();
        let got = recordings_in(&root, begin, end, &tz, RecordStream::Main);
        let names: Vec<&str> = got.iter().map(|r| r.name.as_str()).collect();
        assert_eq!(
            names,
            vec![
                "RecM00_20261215_120000_120030_0_0_0_0_0.mp4",
                "RecM00_20261215_120100_120130_0_0_0_0_0.mp4",
            ]
        );
        let got = recordings_in(&root, begin, end, &tz, RecordStream::Sub);
        let names: Vec<&str> = got.iter().map(|r| r.name.as_str()).collect();
        assert_eq!(names, vec!["RecS00_20261215_120000_120030_0_0_0_0_0.mp4"]);
    }
}
