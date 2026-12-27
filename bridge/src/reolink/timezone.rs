//! The camera's timezone, for the local times in the SD card's file names.
//!
//! The recorder formats those local times with `localtime_r`, after libbase
//! sets `TZ` from the camera's timezone/DST setting (`MSG_APP_TZ_DST_NOTIFY`
//! / `MSG_APP_TZ_DST_DEF` from the config store, module 101). `bc_tz_set`
//! builds the POSIX string `GMT±HH:MM:SS[DST...]`; `TimeZone` mirrors that
//! conversion, including the M-month/week/weekday DST rules. `/etc/localtime`
//! is only the boot default and is ignored once the notify arrives.

use super::bus::Bus;
use super::{le, store};
use crate::clock::{civil_from_days, days_from_civil};
use anyhow::{bail, ensure, Context, Result};
use std::time::Duration;

/// `MSG_APP_TZ_DST_DEF`: the config store's current timezone/DST (60 bytes);
/// `MSG_APP_TZ_DST_NOTIFY` (10) pushes changes.
const MSG_APP_TZ_DST_DEF: u32 = 12;

const TIMEOUT: Duration = Duration::from_secs(8);

/// When DST starts or ends, as the firmware has it (`Dst` in GetTime): month
/// 1-12, week 1-5 (5 = last), weekday 0 = Sunday.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Transition {
    mon: u32,
    week: u32,
    weekday: u32,
    hour: u32,
    min: u32,
    sec: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DstRule {
    offset_hours: i32,
    start: Transition,
    end: Transition,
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
        let w = |i: usize| -> Result<i32> { Ok(le::get(data, i * 4)? as i32) };
        let offset = w(0)?;
        let enabled = w(1)? != 0;
        let dst = if enabled {
            let u = |i: usize| -> Result<u32> {
                u32::try_from(w(i)?).with_context(|| format!("timezone field {i} is negative"))
            };
            let transition = |i: usize| -> Result<Transition> {
                Ok(Transition {
                    mon: u(i)?,
                    week: u(i + 1)?,
                    weekday: u(i + 2)?,
                    hour: u(i + 3)?,
                    min: u(i + 4)?,
                    sec: u(i + 5)?,
                })
            };
            let rule = DstRule {
                offset_hours: w(2)?,
                start: transition(3)?,
                end: transition(9)?,
            };
            // bc_tz_set ignores DST when both rules have the same month/week/day.
            let day = |t: Transition| (t.mon, t.week, t.weekday);
            let months = 1..=12;
            (day(rule.start) != day(rule.end)
                && months.contains(&rule.start.mon)
                && months.contains(&rule.end.mon))
            .then_some(rule)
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
                u64::try_from(t).ok().map(|t| t.saturating_mul(1000))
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
                u64::try_from(utc).ok()?.checked_mul(1000)
            }
        }
    }
}

/// `MSG_APP_TZ_DST_DEF` (12) to module `AUTO`: the config store's timezone
/// and DST settings. The bus logs the full request/reply.
pub async fn from_bus(bus: &Bus) -> Result<TimeZone> {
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

/// Seconds since 1970 of a local time.
fn naive_seconds(y: i32, mo: u32, d: u32, h: u32, m: u32, s: u32) -> Option<i64> {
    if !(1..=12).contains(&mo) || !(1..=31).contains(&d) || h >= 24 || m >= 60 || s > 60 {
        return None;
    }
    let days = days_from_civil(y as i64, mo, d);
    Some(days * 86400 + h as i64 * 3600 + m as i64 * 60 + s as i64)
}

/// `t` in year `y`, in seconds since 1970 of the local time before it.
fn transition_seconds(y: i32, t: &Transition) -> Option<i64> {
    if !(1..=12).contains(&t.mon) || t.weekday > 6 {
        return None;
    }
    let first = days_from_civil(y as i64, t.mon, 1);
    // 1970-01-01 was Thursday (4 with Sunday = 0).
    let to_weekday = (t.weekday as i64 - (first + 4)).rem_euclid(7);
    let mut day = first + to_weekday + (t.week.clamp(1, 5) as i64 - 1) * 7;
    if civil_from_days(day).1 != t.mon {
        day -= 7; // no fifth one: the last
    }
    let (_, _, d) = civil_from_days(day);
    naive_seconds(y, t.mon, d, t.hour, t.min, t.sec)
}

fn dst_transitions(offset: i32, rule: &DstRule, year: i32) -> Option<(i64, i64)> {
    let std_off = offset as i64;
    let dst_off = std_off - rule.offset_hours as i64 * 3600;
    Some((
        transition_seconds(year, &rule.start)? + std_off,
        transition_seconds(year, &rule.end)? + dst_off,
    ))
}

fn fixed_is_dst(offset: i32, rule: &DstRule, utc: i64) -> bool {
    let year = civil_from_days(utc.div_euclid(86400)).0 as i32;
    let Some((start, end)) = dst_transitions(offset, rule, year) else {
        return false;
    };
    if start < end {
        utc >= start && utc < end
    } else {
        utc >= start || utc < end
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn payload(words: [i32; 15]) -> Vec<u8> {
        words.iter().flat_map(|w| w.to_le_bytes()).collect()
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
}
