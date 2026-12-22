//! The Reolink SD card: where `recorder` writes MP4 recordings and how to
//! find them by time, without `cgiserver` or the HTTP API.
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
//! The recorder formats those local times with `localtime_r`, after libbase
//! sets `TZ` from the camera's timezone/DST setting (`MSG_APP_TZ_DST_NOTIFY`
//! / `MSG_APP_TZ_DST_DEF` from the config store, module 101). `bc_tz_set`
//! builds the POSIX string `GMT±HH:MM:SS[DST...]`; `TimeZone` mirrors that
//! conversion, including the M-month/week/weekday DST rules. `/etc/localtime`
//! is only the boot default and is ignored once the notify arrives.
//!
//! Card state (mounted, size, used) comes from the storage module (`STG_`,
//! module 125) with `MSG_STG_INFO_GET` (21101); `/proc/mounts` is used only
//! to locate the mount point for reading the files. The sandbox router has no
//! `STG_` (-10009), so these layouts come from `recorder`'s code, not a
//! capture.

use crate::camera::{RecordMode, RecordStream, Recording, SdCard};
use crate::reolink::bus::Bus;
use crate::reolink::le;
use crate::reolink::store;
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
/// `MSG_STG_STAT_NOTIFY`: storage slot state/usage changed (1168 bytes).
pub const MSG_STG_STAT_NOTIFY: u32 = 21103;
pub const MSG_STG_FORMAT: u32 = 21102;
/// `MSG_APP_TZ_DST_DEF`: the config store's current timezone/DST (60 bytes);
/// `MSG_APP_TZ_DST_NOTIFY` (10) pushes changes.
pub const MSG_APP_TZ_DST_DEF: u32 = 12;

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
    let old = store::read(bus, &store::REC_TASK).await?;
    let mut b = old.clone();
    patch_record_mode(&mut b, mode)?;
    if b != old {
        store::write(bus, &store::REC_TASK, b).await?;
    }
    Ok(())
}

/// `MSG_STG_FORMAT`: 72 bytes `{u32 count, [u32 id, u32 fs_type] x 8}`.
/// The stock API sends one storage, number 0, with fs type 1 (an IPC's).
pub async fn format_card(bus: &Bus) -> Result<()> {
    let mut d = vec![0u8; 72];
    d[0] = 1;
    d[8] = 1;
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
    let size_lo = le::get(data, 0x20)? as u64;
    let size_hi = le::get(data, 0x24)? as u64;
    let free_lo = le::get(data, 0x28)? as u64;
    let free_hi = le::get(data, 0x2c)? as u64;
    let size = (size_hi << 32) | size_lo;
    let free = (free_hi << 32) | free_lo;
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

/// One M-rule transition from the firmware's DST settings (`Dst` in GetTime:
/// `offset` is in hours; month 1-12, week 1-5 (5 = last), weekday 0 = Sunday).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DstRule {
    pub offset_hours: i32,
    pub start_mon: u32,
    pub start_week: u32,
    pub start_weekday: u32,
    pub start_hour: u32,
    pub start_min: u32,
    pub start_sec: u32,
    pub end_mon: u32,
    pub end_week: u32,
    pub end_weekday: u32,
    pub end_hour: u32,
    pub end_min: u32,
    pub end_sec: u32,
}

/// The camera's timezone setting, as `bc_tz_set` turns it into a POSIX TZ
/// string: `offset` is seconds in the POSIX sense (the value added to local
/// time to get UTC; Reolink's `timeZone`, e.g. 28800 = UTC-8). `System` is the
/// fallback when the bus is unavailable: libc's `/etc/localtime` (`mktime`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TimeZone {
    Fixed { offset: i32, dst: Option<DstRule> },
    System,
}

impl TimeZone {
    pub fn utc() -> TimeZone {
        TimeZone::Fixed {
            offset: 0,
            dst: None,
        }
    }

    /// Parse the 60-byte `MSG_APP_TZ_DST_NOTIFY` / `MSG_APP_TZ_DST_DEF`
    /// payload: `{i32 timezone, Dst {i32 enable, offset, startMon, startWeek,
    /// startWeekday, startHour, startMin, startSec, endMon, endWeek,
    /// endWeekday, endHour, endMin, endSec}}`.
    pub fn from_bus_payload(data: &[u8]) -> Result<TimeZone> {
        ensure!(
            data.len() >= 60,
            "timezone payload is {} bytes, expected 60",
            data.len()
        );
        let w = |i: usize| -> Result<i32> {
            let b = &data[i * 4..i * 4 + 4];
            Ok(i32::from_le_bytes(b.try_into().unwrap()))
        };
        let offset = w(0)?;
        let enabled = w(1)? != 0;
        let dst = if enabled {
            let u = |i: usize| -> Result<u32> {
                u32::try_from(w(i)?).with_context(|| format!("timezone field {i} is negative"))
            };
            let rule = DstRule {
                offset_hours: w(2)?,
                start_mon: u(3)?,
                start_week: u(4)?,
                start_weekday: u(5)?,
                start_hour: u(6)?,
                start_min: u(7)?,
                start_sec: u(8)?,
                end_mon: u(9)?,
                end_week: u(10)?,
                end_weekday: u(11)?,
                end_hour: u(12)?,
                end_min: u(13)?,
                end_sec: u(14)?,
            };
            // bc_tz_set ignores DST when both rules have the same month/week/day.
            let same = rule.start_mon == rule.end_mon
                && rule.start_week == rule.end_week
                && rule.start_weekday == rule.end_weekday;
            if same
                || rule.start_mon == 0
                || rule.end_mon == 0
                || rule.start_mon > 12
                || rule.end_mon > 12
            {
                None
            } else {
                Some(rule)
            }
        } else {
            None
        };
        Ok(TimeZone::Fixed { offset, dst })
    }

    /// Convert a camera-local date/time to Unix milliseconds the way
    /// `recorder`'s `localtime_r` does. `dst_flag` is the file name's `DST`
    /// date prefix; it resolves the ambiguous hour when DST ends.
    #[allow(clippy::too_many_arguments)]
    pub fn local_to_utc_ms(
        &self,
        y: i32,
        mo: u32,
        d: u32,
        h: u32,
        m: u32,
        s: u32,
        dst_flag: bool,
    ) -> Option<u64> {
        match *self {
            TimeZone::System => {
                let mut tm: libc::tm = unsafe { std::mem::zeroed() };
                tm.tm_year = y - 1900;
                tm.tm_mon = mo as i32 - 1;
                tm.tm_mday = d as i32;
                tm.tm_hour = h as i32;
                tm.tm_min = m as i32;
                tm.tm_sec = s as i32;
                tm.tm_isdst = if dst_flag { 1 } else { -1 };
                let t = unsafe { libc::mktime(&mut tm) };
                if t == -1 {
                    None
                } else {
                    u64::try_from(t).ok().map(|t| t.saturating_mul(1000))
                }
            }
            TimeZone::Fixed { offset, dst } => {
                let naive = naive_seconds(y, mo, d, h, m, s)?;
                let std_off = offset as i64;
                let utc = if let Some(rule) = dst {
                    let dst_off = std_off - rule.offset_hours as i64 * 3600;
                    let std_utc = naive + std_off;
                    let dst_utc = naive + dst_off;
                    let std_valid = !fixed_is_dst(offset, &rule, std_utc);
                    let dst_valid = fixed_is_dst(offset, &rule, dst_utc);
                    let use_dst = match (std_valid, dst_valid) {
                        (true, false) => false,
                        (false, true) => true,
                        // Ambiguous fall-back hour: the file name's DST prefix
                        // is what localtime_r reported. Gap (never recorded):
                        // honour the prefix too.
                        (true, true) | (false, false) => dst_flag,
                    };
                    if use_dst {
                        dst_utc
                    } else {
                        std_utc
                    }
                } else {
                    naive + std_off
                };
                if utc < 0 {
                    return None;
                }
                u64::try_from(utc).ok()?.checked_mul(1000)
            }
        }
    }
}

/// `MSG_APP_TZ_DST_DEF` (12) to module `AUTO`: the config store's timezone
/// and DST settings. The bus logs the full request/reply.
pub async fn timezone_from_bus(bus: &Bus) -> Result<TimeZone> {
    let ack = bus
        .request(store::AUTO, MSG_APP_TZ_DST_DEF, Vec::new(), TIMEOUT)
        .await?;
    if ack.ret != 0 {
        bail!("MSG_APP_TZ_DST_DEF failed: ret {}", ack.ret);
    }
    let tz = TimeZone::from_bus_payload(&ack.data)?;
    tracing::debug!(?tz, len = ack.data.len(), "MSG_APP_TZ_DST_DEF");
    Ok(tz)
}

/// Days since 1970-01-01 for a proleptic Gregorian date (day may overflow).
fn days_from_civil(y: i64, m: u32, d: u32) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = if y >= 0 { y } else { y - 399 } / 400;
    let yoe = y - era * 400;
    let mp = if m > 2 { m - 3 } else { m + 9 } as i64;
    let doy = (153 * mp + 2) / 5 + d as i64 - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146097 + doe - 719468
}

fn naive_seconds(y: i32, mo: u32, d: u32, h: u32, m: u32, s: u32) -> Option<i64> {
    if !(1..=12).contains(&mo) || !(1..=31).contains(&d) || h >= 24 || m >= 60 || s > 60 {
        return None;
    }
    let days = days_from_civil(y as i64, mo, d);
    Some(days * 86400 + h as i64 * 3600 + m as i64 * 60 + s as i64)
}

fn days_in_month(y: i32, mo: u32) -> u32 {
    match mo {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        4 | 6 | 9 | 11 => 30,
        2 if (y % 4 == 0 && y % 100 != 0) || y % 400 == 0 => 29,
        2 => 28,
        _ => 30,
    }
}

fn weekday_of_date(y: i32, mo: u32, d: u32) -> u32 {
    // 1970-01-01 was Thursday (4 with Sunday = 0).
    (days_from_civil(y as i64, mo, d) + 4).rem_euclid(7) as u32
}

fn rule_local_seconds(
    y: i32,
    mon: u32,
    week: u32,
    weekday: u32,
    h: u32,
    m: u32,
    s: u32,
) -> Option<i64> {
    if !(1..=12).contains(&mon) || weekday > 6 || h >= 24 || m >= 60 || s > 60 {
        return None;
    }
    let week = week.clamp(1, 5);
    let first = weekday_of_date(y, mon, 1) as i64;
    let mut day = 1 + (weekday as i64 - first).rem_euclid(7) + (week as i64 - 1) * 7;
    let dim = days_in_month(y, mon) as i64;
    while day > dim {
        day -= 7;
    }
    naive_seconds(y, mon, day as u32, h, m, s)
}

fn dst_transitions(offset: i32, rule: &DstRule, year: i32) -> Option<(i64, i64)> {
    let start_local = rule_local_seconds(
        year,
        rule.start_mon,
        rule.start_week,
        rule.start_weekday,
        rule.start_hour,
        rule.start_min,
        rule.start_sec,
    )?;
    let end_local = rule_local_seconds(
        year,
        rule.end_mon,
        rule.end_week,
        rule.end_weekday,
        rule.end_hour,
        rule.end_min,
        rule.end_sec,
    )?;
    let std_off = offset as i64;
    let dst_off = std_off - rule.offset_hours as i64 * 3600;
    Some((start_local + std_off, end_local + dst_off))
}

fn fixed_is_dst(offset: i32, rule: &DstRule, utc: i64) -> bool {
    let year = crate::clock::civil_from_days(utc.div_euclid(86400)).0 as i32;
    let Some((start, end)) = dst_transitions(offset, rule, year) else {
        return false;
    };
    if start < end {
        utc >= start && utc < end
    } else {
        utc >= start || utc < end
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct ParsedName {
    stream: char,
    begin_ms: u64,
    end_ms: u64,
    /// The end time token is `000000`: recorder writes this while the file is
    /// still open, then renames it with the real end time.
    in_progress: bool,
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
    let in_progress = end_token == "000000";
    let (h2, m2, s2) = parse_time(end_token)?;
    let begin_ms = tz.local_to_utc_ms(y, mo, d, h1, m1, s1, dst_flag)?;
    let mut end_ms = tz.local_to_utc_ms(y, mo, d, h2, m2, s2, dst_flag)?;
    if end_ms <= begin_ms {
        // A recording crossing midnight ends on the next day (or a zero end
        // time means the same).
        end_ms = tz
            .local_to_utc_ms(y, mo, d + 1, h2, m2, s2, dst_flag)
            .unwrap_or(begin_ms);
    }
    Some(ParsedName {
        stream,
        begin_ms,
        end_ms,
        in_progress,
    })
}

fn walk(dir: &Path, depth: usize, tz: &TimeZone, stream: char, out: &mut Vec<Recording>) {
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
        let path = entry.path();
        let Ok(ft) = entry.file_type() else {
            continue;
        };
        if ft.is_dir() {
            walk(&path, depth + 1, tz, stream, out);
        } else if ft.is_file() {
            let Some(name) = path.file_name().and_then(|n| n.to_str()) else {
                continue;
            };
            let Some(parsed) = parse_file_name(name, tz) else {
                continue;
            };
            if parsed.stream != stream || parsed.in_progress {
                continue;
            }
            let mut end_ms = parsed.end_ms;
            if end_ms <= parsed.begin_ms {
                if let Ok(meta) = std::fs::metadata(&path) {
                    if let Ok(mtime) = meta.modified() {
                        if let Ok(d) = mtime.duration_since(std::time::UNIX_EPOCH) {
                            let m = d.as_millis() as u64;
                            if m > parsed.begin_ms {
                                end_ms = m;
                            }
                        }
                    }
                }
                if end_ms <= parsed.begin_ms {
                    end_ms = parsed.begin_ms.saturating_add(1000);
                }
            }
            out.push(Recording {
                name: name.to_string(),
                path,
                begin_ms: parsed.begin_ms,
                end_ms,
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
) -> Result<Vec<Recording>> {
    let stream = match stream {
        RecordStream::Main => 'M',
        RecordStream::Sub => 'S',
    };
    if !root.is_dir() {
        return Ok(Vec::new());
    }
    let mut all = Vec::new();
    walk(root, 0, tz, stream, &mut all);
    let mut out: Vec<Recording> = all
        .into_iter()
        .filter(|r| r.end_ms > begin_ms && r.begin_ms < end_ms)
        .collect();
    out.sort_by(|a, b| {
        a.begin_ms
            .cmp(&b.begin_ms)
            .then_with(|| a.name.cmp(&b.name))
    });
    out.into_iter()
        .map(|r| {
            std::fs::metadata(&r.path).with_context(|| format!("stat {}", r.path.display()))?;
            Ok(r)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn payload(words: [i32; 15]) -> Vec<u8> {
        words.iter().flat_map(|w| w.to_le_bytes()).collect()
    }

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
    fn timezone_payload_and_dst_rules() {
        // Captured in the sandbox: timezone 28800 (POSIX +08:00 = UTC-8),
        // DST disabled; the rest are the camera's default rules.
        let data = payload([28800, 0, 1, 3, 2, 0, 2, 0, 0, 10, 5, 0, 2, 0, 0]);
        let tz = TimeZone::from_bus_payload(&data).unwrap();
        assert_eq!(
            tz,
            TimeZone::Fixed {
                offset: 28800,
                dst: None
            }
        );
        let utc = TimeZone::utc();
        // Local 12:00 at UTC-8 is 20:00 UTC.
        assert_eq!(
            tz.local_to_utc_ms(2026, 12, 15, 12, 0, 0, false),
            utc.local_to_utc_ms(2026, 12, 15, 20, 0, 0, false)
        );

        // US-style DST: UTC-8 standard, +1 hour from the second Sunday in
        // March 02:00 to the first Sunday in November 02:00.
        let data = payload([28800, 1, 1, 3, 2, 0, 2, 0, 0, 11, 1, 0, 2, 0, 0]);
        let tz = TimeZone::from_bus_payload(&data).unwrap();
        assert_eq!(
            tz.local_to_utc_ms(2026, 7, 1, 12, 0, 0, true),
            utc.local_to_utc_ms(2026, 7, 1, 19, 0, 0, false)
        );
        assert_eq!(
            tz.local_to_utc_ms(2026, 12, 15, 12, 0, 0, false),
            utc.local_to_utc_ms(2026, 12, 15, 20, 0, 0, false)
        );
        // 2026-11-01 01:30 happens twice: DST prefix -> 08:30 UTC, none -> 09:30.
        assert_eq!(
            tz.local_to_utc_ms(2026, 11, 1, 1, 30, 0, true),
            utc.local_to_utc_ms(2026, 11, 1, 8, 30, 0, false)
        );
        assert_eq!(
            tz.local_to_utc_ms(2026, 11, 1, 1, 30, 0, false),
            utc.local_to_utc_ms(2026, 11, 1, 9, 30, 0, false)
        );
        // Negative timezone: -18000 = UTC+5.
        let east = TimeZone::from_bus_payload(&payload([
            -18000, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        ]))
        .unwrap();
        assert_eq!(
            east.local_to_utc_ms(2026, 7, 1, 12, 0, 0, false),
            utc.local_to_utc_ms(2026, 7, 1, 7, 0, 0, false)
        );
        assert!(TimeZone::from_bus_payload(&[0u8; 59]).is_err());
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
        let root = std::env::temp_dir().join(format!(
            "ringer-sd-test-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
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
        let got = recordings_in(&root, begin, end, &tz, RecordStream::Main).unwrap();
        let names: Vec<&str> = got.iter().map(|r| r.name.as_str()).collect();
        assert_eq!(
            names,
            vec![
                "RecM00_20261215_120000_120030_0_0_0_0_0.mp4",
                "RecM00_20261215_120100_120130_0_0_0_0_0.mp4",
            ]
        );
        let got = recordings_in(&root, begin, end, &tz, RecordStream::Sub).unwrap();
        let names: Vec<&str> = got.iter().map(|r| r.name.as_str()).collect();
        assert_eq!(names, vec!["RecS00_20261215_120000_120030_0_0_0_0_0.mp4"]);
        let _ = std::fs::remove_dir_all(&root);
    }
}
