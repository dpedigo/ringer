//! The Reolink Chime (the plug-in one): `ringer chime`, and Protect's ring
//! volume.
//!
//! The doorbell reaches its chimes over a sub-GHz FSK radio (868, 915 or
//! 920 MHz by region), a TI CC1311 on `/dev/i2c-2` that only `alarmcenter`
//! drives, as module 153. Up to five can be paired; the pairing is in the
//! CC1311 and, with each chime's name and rules, in the config store
//! (`fsk_rf.cfg`). A doorbell sold with a chime comes with it paired.
//!
//! `alarmcenter` rings by itself: on the button (`MSG_DOORBELL`) or a
//! detection it rings every online chime whose rule for that event is on, so
//! a press rings the chime without the bridge. Verified on the bench camera
//! with the button; the bridge only changes the rules and settings.
//!
//! `MSG_CFG_FSK_RF`: 964 bytes, a u32 (channel) and ten 96-byte entries:
//! i32 id (-1: free), name (32 bytes), six rules `{u32 on, u32 tune}`
//! ([`Event`]), then `{u32 mask, u32 start, u32 seconds}` of a timed silence.
//! The rules' order is `alarmcenter`'s table of event bits and matches the
//! stock `GetDingDongCfg`.
//!
//! Protect's ring volume owns whether the button rings the chime (0: off),
//! so `ringer chime tune button` changes only the tune.
//!
//! On the bench camera the chime also takes RING, and keeps the volume, light
//! and name SET gives it.

use std::fmt;
use std::time::Duration;

use anyhow::{anyhow, bail, ensure, Context, Result};
use clap::ValueEnum;
use serde_json::{json, Value};
use tokio::sync::Mutex;

use super::bus::Bus;
use super::store::{self, Family};
use super::{config, ctl, le};

/// `alarmcenter`'s radio module.
const FSK: u32 = 153;
/// `alarmcenter` waits up to 22 s for the CC1311.
const TIMEOUT: Duration = Duration::from_secs(25);

/// `{u32 0}` starts looking for chimes in pairing mode, `{u32 1}` stops.
const MSG_PAIRMODE: u32 = 46001;
/// Chimes found while pairing: u32 count, ten `{u32 id, u32, name[32]}`.
const MSG_SCAN_LIST: u32 = 46002;
/// Paired chimes: u32 count, ten `{u32 id, name[32], u32 state}`.
const MSG_PAIRED_LIST: u32 = 46003;
/// `{u32 id}`, all three; ADD and DEL also update the config store.
const MSG_ADD: u32 = 46004;
const MSG_DEL: u32 = 46005;
const MSG_GET_DEV: u32 = 46011;
/// `{u32 id, u32 volume, u32 led, name[32]}`; GET answers it without the id.
const MSG_SET_DEV: u32 = 46012;
/// u32 count, ten `{u32 id, u32 tune, u32 rule}`.
const MSG_RING: u32 = 46007;

const LIST_LEN: usize = 404;
const LIST_ENTRY: usize = 40;
const RING_LEN: usize = 124;
const NAME_LEN: usize = 32;
/// A paired chime's state when `alarmcenter` can reach it.
const ONLINE: u32 = 2;

pub const CONFIG: Family = Family {
    name: "FSK_RF",
    notify: 2521,
    set: 2522,
    get: Some(2523),
    len: 964,
};
const ENTRIES: usize = 10;
const ENTRY_LEN: usize = 96;
const RULES_AT: usize = 36;
const FREE: u32 = u32::MAX;

/// Held across the config's read-modify-write: Protect's settings and the
/// command line may overlap.
static CONFIG_LOCK: Mutex<()> = Mutex::const_new(());

/// Held while pairing: the bridge finishes a search whose command was
/// interrupted, and leaving pairing mode would end another one's.
static PAIRING: Mutex<()> = Mutex::const_new(());

/// Tunes by number, named as in Reolink's app (names and the volume range
/// 0-4 from the reolink_aio project, not from the firmware).
const TUNES: [&str; 10] = [
    "citybird",
    "original",
    "pianokey",
    "loop",
    "attraction",
    "hophop",
    "goodday",
    "operetta",
    "moonlight",
    "waybackhome",
];
const VOLUME_MAX: i64 = 4;

fn tune_name(n: u32) -> String {
    TUNES
        .get(n as usize)
        .map_or_else(|| n.to_string(), |s| s.to_string())
}

fn parse_tune(s: &str) -> Result<u32, String> {
    TUNES
        .iter()
        .position(|t| t.eq_ignore_ascii_case(s))
        .or_else(|| s.parse().ok().filter(|n| *n < TUNES.len()))
        .map(|n| n as u32)
        .ok_or_else(|| format!("not a tune; use 0-9 or one of {}", TUNES.join(", ")))
}

/// A tune, or silence for the event.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Choice {
    Off,
    Tune(u32),
}

/// As `parse_choice` reads it.
impl fmt::Display for Choice {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            Choice::Off => f.write_str("off"),
            Choice::Tune(n) => f.write_str(&tune_name(*n)),
        }
    }
}

fn parse_choice(s: &str) -> Result<Choice, String> {
    if s.eq_ignore_ascii_case("off") {
        return Ok(Choice::Off);
    }
    parse_tune(s)
        .map(Choice::Tune)
        .map_err(|e| format!("{e}, or off"))
}

fn parse_name(s: &str) -> Result<String, String> {
    if s.is_empty() || s.len() >= NAME_LEN || s.chars().any(char::is_control) {
        return Err(format!("must be 1 to {} bytes of text", NAME_LEN - 1));
    }
    Ok(s.to_string())
}

/// What can ring a chime, with its rule number.
#[derive(Debug, Clone, Copy, PartialEq, ValueEnum)]
pub enum Event {
    Button = 0,
    Person = 1,
    Motion = 3,
    Vehicle = 4,
    Animal = 5,
}

/// A value's name on the command line.
fn value_name(v: &impl ValueEnum) -> String {
    let v = v.to_possible_value().expect("no value is skipped");
    v.get_name().to_string()
}

#[derive(Debug, Clone, Copy, PartialEq, ValueEnum)]
pub enum OnOff {
    On,
    Off,
}

/// Manage the Reolink Chimes paired with the doorbell
#[derive(clap::Args, Debug)]
pub struct ChimeArgs {
    #[command(flatten)]
    pub bridge: ctl::BridgeArgs,
    #[command(subcommand)]
    pub command: ChimeCommand,
}

#[derive(clap::Subcommand, Debug, Clone, PartialEq)]
pub enum ChimeCommand {
    /// Show the paired chimes, their settings and what rings them
    List,
    /// Ring a chime now
    Ring {
        /// The chime's id; needed only with more than one paired
        #[arg(long)]
        id: Option<u32>,
        /// The tune, by number (0-9) or name; default: the button's
        #[arg(long, value_parser = parse_tune)]
        tune: Option<u32>,
    },
    /// Change a chime's volume, light or name
    #[command(arg_required_else_help = true)]
    Set {
        /// The chime's id; needed only with more than one paired
        #[arg(long)]
        id: Option<u32>,
        /// 0 to 4
        #[arg(long, value_parser = clap::value_parser!(u32).range(0..=VOLUME_MAX))]
        volume: Option<u32>,
        /// The chime's light
        #[arg(long)]
        led: Option<OnOff>,
        /// Up to 31 bytes
        #[arg(long, value_parser = parse_name)]
        name: Option<String>,
    },
    /// Choose the tune an event plays, or turn it off
    Tune {
        event: Event,
        /// 0-9, a name (citybird, original, pianokey, loop, attraction,
        /// hophop, goodday, operetta, moonlight, waybackhome), or off. For
        /// the button, off is Protect's ring volume 0
        #[arg(value_parser = parse_choice)]
        tune: Choice,
        /// The chime's id; needed only with more than one paired
        #[arg(long)]
        id: Option<u32>,
    },
    /// Pair a chime that is in pairing mode
    Pair {
        /// How long to look for one
        #[arg(long, default_value_t = 60, value_parser = clap::value_parser!(u32).range(5..=300))]
        seconds: u32,
    },
    /// Unpair a chime
    Remove {
        /// The chime's id, from `list`
        id: u32,
    },
}

/// The control socket's request: a [`ChimeCommand`]'s arguments as a JSON
/// array, parsed again by the bridge.
#[derive(clap::Parser)]
#[command(no_binary_name = true)]
struct Wire {
    #[command(subcommand)]
    command: ChimeCommand,
}

impl ChimeCommand {
    fn to_line(&self) -> String {
        // `--name=value`, so a value may start with a dash.
        fn opt(a: &mut Vec<String>, name: &str, v: Option<impl fmt::Display>) {
            a.extend(v.map(|v| format!("--{name}={v}")));
        }
        let mut a: Vec<String> = Vec::new();
        match self {
            ChimeCommand::List => a.push("list".into()),
            ChimeCommand::Ring { id, tune } => {
                a.push("ring".into());
                opt(&mut a, "id", *id);
                opt(&mut a, "tune", *tune);
            }
            ChimeCommand::Set {
                id,
                volume,
                led,
                name,
            } => {
                a.push("set".into());
                opt(&mut a, "id", *id);
                opt(&mut a, "volume", *volume);
                opt(&mut a, "led", led.as_ref().map(value_name));
                opt(&mut a, "name", name.as_ref());
            }
            ChimeCommand::Tune { event, tune, id } => {
                a.extend(["tune".into(), value_name(event), tune.to_string()]);
                opt(&mut a, "id", *id);
            }
            ChimeCommand::Pair { seconds } => {
                a.push("pair".into());
                opt(&mut a, "seconds", Some(seconds));
            }
            ChimeCommand::Remove { id } => a.extend(["remove".into(), id.to_string()]),
        }
        Value::from(a).to_string()
    }

    pub fn from_line(line: &str) -> Result<Self> {
        let v: Value = serde_json::from_str(line).context("chime request")?;
        let args = v.as_array().context("chime request: not an array")?;
        let args = args.iter().map(|a| a.as_str().unwrap_or_default());
        Ok(<Wire as clap::Parser>::try_parse_from(args)?.command)
    }
}

/// `ringer chime`: through a running bridge's control socket if one answers,
/// otherwise over our own bus connection.
pub async fn cli(args: ChimeArgs) -> Result<()> {
    let request = format!("chime {}", args.command.to_line());
    let done = ctl::request(&args.bridge.ctl_socket, &request, |l| {
        if let Some(text) = l.strip_prefix("out ") {
            println!("{text}");
        }
        (l == "ok").then_some(())
    })
    .await?;
    if done.is_some() {
        return Ok(());
    }
    let bus = config::connect(&args.bridge.bus, config::BUS_WAIT).await?;
    execute(&bus, &args.command, |l| println!("{l}")).await
}

/// Carry out one command, passing what it prints to `say` line by line.
pub async fn execute(bus: &Bus, cmd: &ChimeCommand, mut say: impl FnMut(String)) -> Result<()> {
    config::wait_connected(bus).await?;
    match cmd {
        ChimeCommand::List => {
            let chimes = paired(bus).await?;
            if chimes.is_empty() {
                say("no chime is paired (`ringer chime pair`)".into());
            }
            let cfg = store::read(bus, &CONFIG).await?;
            for c in &chimes {
                let state = if c.online { "online" } else { "offline" };
                say(format!("{} \"{}\" {state}", c.id, c.name));
                if c.online {
                    match device(bus, c.id).await {
                        Ok(d) => say(format!("  {}", d.show())),
                        Err(e) => say(format!("  settings: {e:#}")),
                    }
                }
                for event in Event::value_variants() {
                    let shown = rule(&cfg, c.id, *event)
                        .map_or_else(|| "no rule".into(), |choice| choice.to_string());
                    say(format!("  {}: {shown}", value_name(event)));
                }
            }
        }
        ChimeCommand::Ring { id, tune } => {
            let c = pick(bus, *id).await?;
            ensure!(c.online, "chime {} is offline", c.id);
            let tune = match tune {
                Some(t) => *t,
                None => button_tune(&store::read(bus, &CONFIG).await?, c.id),
            };
            call(bus, MSG_RING, ring_payload(c.id, tune)).await?;
            say(format!("rang {} with {}", c.id, tune_name(tune)));
        }
        ChimeCommand::Set {
            id,
            volume,
            led,
            name,
        } => {
            let c = pick(bus, *id).await?;
            ensure!(c.online, "chime {} is offline", c.id);
            let mut d = device(bus, c.id).await?;
            d.volume = volume.unwrap_or(d.volume);
            d.led = led.map_or(d.led, |l| u32::from(l == OnOff::On));
            if let Some(n) = name {
                d.name = n.clone().into_bytes();
            }
            call(bus, MSG_SET_DEV, d.encode(c.id)).await?;
            // Read back; GET also copies the name into the config store.
            let now = device(bus, c.id).await?;
            say(format!(
                "{} \"{}\" {}",
                c.id,
                String::from_utf8_lossy(&now.name),
                now.show()
            ));
            ensure!(now == d, "the chime kept different settings");
        }
        ChimeCommand::Tune { event, tune, id } => {
            ensure!(
                (*event, *tune) != (Event::Button, Choice::Off),
                "the button follows Protect: set its ring volume to 0 instead"
            );
            let c = pick(bus, *id).await?;
            edit(bus, |cfg| {
                let at = entry(cfg, c.id).context("the chime isn't in the camera's config")?;
                let r = rule_at(at, *event);
                match *tune {
                    Choice::Off => le::put(cfg, r, 0)?,
                    Choice::Tune(t) => {
                        if *event != Event::Button {
                            le::put(cfg, r, 1)?;
                        }
                        le::put(cfg, r + 4, t)?;
                    }
                }
                Ok(())
            })
            .await?;
            say(format!("{} {}: {tune}", c.id, value_name(event)));
        }
        ChimeCommand::Pair { seconds } => {
            let _pairing = PAIRING.try_lock().context(
                "already looking for a chime: put it in pairing mode, or try again later",
            )?;
            let known: Vec<u32> = paired(bus).await?.iter().map(|c| c.id).collect();
            // Starting is refused while a previous pairing is still on.
            let _ = pair_mode(bus, false).await;
            pair_mode(bus, true).await?;
            say(format!("looking for a chime for {seconds} s"));
            let limit = Duration::from_secs(u64::from(*seconds));
            // The limit is for the search only: `alarmcenter` finishes an ADD
            // whether or not we wait for its answer.
            let added = match tokio::time::timeout(limit, find(bus, &known)).await {
                Ok(Ok(id)) => call(bus, MSG_ADD, id.to_le_bytes().to_vec())
                    .await
                    .map(|_| id),
                Ok(Err(e)) => Err(e),
                Err(_) => Err(anyhow!(
                    "no new chime found; put it in pairing mode and try again"
                )),
            };
            if let Err(e) = pair_mode(bus, false).await {
                tracing::warn!("chime: leaving pairing mode: {e:#}");
            }
            let id = added?;
            follow_ring_volume(bus, id).await?;
            say(format!("paired {id}"));
        }
        ChimeCommand::Remove { id } => {
            let c = pick(bus, Some(*id)).await?;
            call(bus, MSG_DEL, c.id.to_le_bytes().to_vec()).await?;
            say(format!("removed {}", c.id));
        }
    }
    Ok(())
}

/// Turn the button's rule on or off for every paired chime; returns what
/// changed, for the log.
pub async fn set_button(bus: &Bus, on: bool) -> Result<Option<String>> {
    config::wait_connected(bus).await?;
    let mut changed = 0;
    edit(bus, |cfg| {
        changed = put_button(cfg, None, on)?;
        Ok(())
    })
    .await?;
    let state = if on { "on" } else { "off" };
    Ok((changed > 0).then(|| format!("chime button ring {state} ({changed} paired)")))
}

async fn call(bus: &Bus, msg: u32, data: Vec<u8>) -> Result<Vec<u8>> {
    let a = bus.request(FSK, msg, data, TIMEOUT).await?;
    ensure!(a.ret >= 0, "the camera refused {msg} ({})", a.ret);
    Ok(a.data)
}

async fn pair_mode(bus: &Bus, on: bool) -> Result<()> {
    call(bus, MSG_PAIRMODE, u32::from(!on).to_le_bytes().to_vec())
        .await
        .map(drop)
}

/// Wait for a chime that isn't paired yet.
async fn find(bus: &Bus, known: &[u32]) -> Result<u32> {
    loop {
        tokio::time::sleep(Duration::from_secs(1)).await;
        let ids = list_ids(&call(bus, MSG_SCAN_LIST, Vec::new()).await?)?;
        if let Some(id) = ids.into_iter().find(|id| !known.contains(id)) {
            return Ok(id);
        }
    }
}

/// A new chime rings on the button; turn that off if Protect's ring volume
/// is 0, which the doorbell's own ring setting records.
async fn follow_ring_volume(bus: &Bus, id: u32) -> Result<()> {
    let on = match config::get(bus, "AudioCfg", &json!({})).await {
        Ok(audio) => audio["visitorLoudspeaker"].as_i64() != Some(0),
        Err(e) => {
            tracing::warn!("chime: ring volume unknown, the button will ring it: {e:#}");
            true
        }
    };
    // `alarmcenter` stores the new chime after answering ADD.
    for _ in 0..20 {
        if entry(&store::read(bus, &CONFIG).await?, id).is_some() {
            return edit(bus, |cfg| put_button(cfg, Some(id), on).map(drop)).await;
        }
        tokio::time::sleep(Duration::from_millis(500)).await;
    }
    bail!("paired {id}, but the camera didn't store it")
}

#[derive(Debug, PartialEq)]
struct Paired {
    id: u32,
    name: String,
    online: bool,
}

async fn paired(bus: &Bus) -> Result<Vec<Paired>> {
    parse_paired(&call(bus, MSG_PAIRED_LIST, Vec::new()).await?)
}

/// The chime `id`, or the only one paired.
async fn pick(bus: &Bus, id: Option<u32>) -> Result<Paired> {
    let mut all = paired(bus).await?;
    match id {
        Some(id) => all.retain(|c| c.id == id),
        None if all.len() > 1 => bail!("more than one chime is paired: choose one with --id"),
        None => {}
    }
    all.pop().with_context(|| match id {
        Some(id) => format!("chime {id} isn't paired"),
        None => "no chime is paired (`ringer chime pair`)".into(),
    })
}

fn entries(b: &[u8]) -> Result<impl Iterator<Item = &[u8]>> {
    ensure!(
        b.len() == LIST_LEN,
        "chime list is {} bytes, expected {LIST_LEN}",
        b.len()
    );
    let n = le::u32_at(b, 0) as usize;
    Ok(b[4..]
        .as_chunks::<LIST_ENTRY>()
        .0
        .iter()
        .map(|e| &e[..])
        .take(n))
}

fn list_ids(b: &[u8]) -> Result<Vec<u32>> {
    Ok(entries(b)?.map(|e| le::u32_at(e, 0)).collect())
}

fn parse_paired(b: &[u8]) -> Result<Vec<Paired>> {
    Ok(entries(b)?
        .map(|e| Paired {
            id: le::u32_at(e, 0),
            name: le::cstr(e, 4, NAME_LEN),
            online: le::u32_at(e, 4 + NAME_LEN) == ONLINE,
        })
        .collect())
}

/// A chime's own settings.
#[derive(Debug, PartialEq)]
struct Dev {
    volume: u32,
    led: u32,
    /// As stored: writing it back must not change one that isn't UTF-8.
    name: Vec<u8>,
}

impl Dev {
    fn parse(b: &[u8]) -> Result<Self> {
        ensure!(
            b.len() == 8 + NAME_LEN,
            "chime settings are {} bytes",
            b.len()
        );
        Ok(Dev {
            volume: le::u32_at(b, 0),
            led: le::u32_at(b, 4),
            name: b[8..].iter().copied().take_while(|c| *c != 0).collect(),
        })
    }

    fn encode(&self, id: u32) -> Vec<u8> {
        let mut b = Vec::with_capacity(12 + NAME_LEN);
        for w in [id, self.volume, self.led] {
            b.extend_from_slice(&w.to_le_bytes());
        }
        b.extend_from_slice(&self.name);
        b.resize(12 + NAME_LEN, 0);
        b
    }

    fn show(&self) -> String {
        let led = if self.led == 0 { "off" } else { "on" };
        format!("volume {}, light {led}", self.volume)
    }
}

async fn device(bus: &Bus, id: u32) -> Result<Dev> {
    Dev::parse(&call(bus, MSG_GET_DEV, id.to_le_bytes().to_vec()).await?)
}

fn ring_payload(id: u32, tune: u32) -> Vec<u8> {
    let mut b = Vec::with_capacity(RING_LEN);
    for w in [1, id, tune] {
        b.extend_from_slice(&w.to_le_bytes());
    }
    b.resize(RING_LEN, 0);
    b
}

/// Change the chimes' config, writing it only if `change` changed it.
async fn edit(bus: &Bus, change: impl FnOnce(&mut Vec<u8>) -> Result<()>) -> Result<()> {
    let _lock = CONFIG_LOCK.lock().await;
    store::edit(bus, &CONFIG, change).await
}

/// Offsets of the used entries.
fn used(cfg: &[u8]) -> impl Iterator<Item = usize> + '_ {
    (0..ENTRIES)
        .map(|i| 4 + i * ENTRY_LEN)
        .filter(|at| le::u32_at(cfg, *at) != FREE)
}

fn entry(cfg: &[u8], id: u32) -> Option<usize> {
    used(cfg).find(|at| le::u32_at(cfg, *at) == id)
}

/// Offset of an event's rule in the entry at `at`.
fn rule_at(at: usize, event: Event) -> usize {
    at + RULES_AT + 8 * event as usize
}

fn rule(cfg: &[u8], id: u32, event: Event) -> Option<Choice> {
    let r = rule_at(entry(cfg, id)?, event);
    Some(if le::u32_at(cfg, r) == 0 {
        Choice::Off
    } else {
        Choice::Tune(le::u32_at(cfg, r + 4))
    })
}

/// The button's tune, also while the button's rule is off.
fn button_tune(cfg: &[u8], id: u32) -> u32 {
    entry(cfg, id).map_or(0, |at| le::u32_at(cfg, rule_at(at, Event::Button) + 4))
}

/// Set the button's rule for chime `id` (None: all); returns how many changed.
fn put_button(cfg: &mut [u8], id: Option<u32>, on: bool) -> Result<usize> {
    let all: Vec<usize> = used(cfg)
        .filter(|at| id.is_none_or(|id| le::u32_at(cfg, *at) == id))
        .collect();
    let mut changed = 0;
    for at in all {
        let r = rule_at(at, Event::Button);
        if (le::u32_at(cfg, r) != 0) != on {
            le::put(cfg, r, u32::from(on))?;
            changed += 1;
        }
    }
    Ok(changed)
}

#[cfg(test)]
mod tests {
    use super::super::bus::fake_router;
    use super::*;
    use std::sync::{Arc, Mutex as StdMutex};

    const ID: u32 = 1066941247;

    fn cfg_with(ids: &[u32]) -> Vec<u8> {
        let mut b = vec![0u8; CONFIG.len];
        for i in 0..ENTRIES {
            let at = 4 + i * ENTRY_LEN;
            le::put(&mut b, at, ids.get(i).copied().unwrap_or(FREE)).unwrap();
            le::put(&mut b, at + RULES_AT, 1).unwrap();
        }
        b
    }

    fn list(ids: &[u32], state: u32) -> Vec<u8> {
        let mut b = vec![0u8; LIST_LEN];
        le::put(&mut b, 0, ids.len() as u32).unwrap();
        for (i, id) in ids.iter().enumerate() {
            let at = 4 + i * LIST_ENTRY;
            le::put(&mut b, at, *id).unwrap();
            b[at + 4..at + 8].copy_from_slice(b"Hall");
            le::put(&mut b, at + 36, state).unwrap();
        }
        b
    }

    #[test]
    fn requests_survive_the_control_socket() {
        for cmd in [
            ChimeCommand::List,
            ChimeCommand::Ring {
                id: Some(ID),
                tune: Some(3),
            },
            ChimeCommand::Set {
                id: None,
                volume: Some(4),
                led: Some(OnOff::Off),
                name: Some("--Up \"stairs\" é".into()),
            },
            ChimeCommand::Tune {
                event: Event::Person,
                tune: Choice::Off,
                id: Some(ID),
            },
            ChimeCommand::Tune {
                event: Event::Animal,
                tune: Choice::Tune(9),
                id: None,
            },
            ChimeCommand::Pair { seconds: 30 },
            ChimeCommand::Remove { id: ID },
        ] {
            let line = cmd.to_line();
            assert!(!line.contains('\n'));
            assert_eq!(ChimeCommand::from_line(&line).unwrap(), cmd, "{line}");
        }
        for bad in [
            r#"["set","--volume=5"]"#,
            r#"["ring","--tune=10"]"#,
            r#"["tune","package","1"]"#,
            r#"["set","--name=01234567890123456789012345678901"]"#,
            "{}",
        ] {
            assert!(ChimeCommand::from_line(bad).is_err(), "{bad}");
        }
        assert_eq!(parse_tune("MoonLight"), Ok(8));
    }

    #[test]
    fn button_rule_touches_only_paired_chimes() {
        let mut cfg = cfg_with(&[ID, 7]);
        let was = cfg.clone();
        assert_eq!(put_button(&mut cfg, None, true).unwrap(), 0);
        assert_eq!(cfg, was);
        assert_eq!(put_button(&mut cfg, None, false).unwrap(), 2);
        assert_eq!(rule(&cfg, ID, Event::Button), Some(Choice::Off));
        // The free slots keep the default a new chime starts with.
        assert_eq!(cfg[4 + 2 * ENTRY_LEN..], was[4 + 2 * ENTRY_LEN..]);
        assert_eq!(put_button(&mut cfg, Some(7), true).unwrap(), 1);
        assert_eq!(rule(&cfg, 7, Event::Button), Some(Choice::Tune(0)));
        assert_eq!(rule(&cfg, FREE, Event::Button), None);
    }

    #[test]
    fn short_replies_are_errors() {
        assert!(parse_paired(&[0; 40]).is_err());
        assert!(Dev::parse(&[]).is_err());
        // A count past the ten entries doesn't read past them.
        let mut b = list(&[], 0);
        le::put(&mut b, 0, 1000).unwrap();
        assert_eq!(parse_paired(&b).unwrap().len(), 10);
    }

    /// `alarmcenter` and the config store as `execute` sees them.
    struct Fake {
        cfg: Vec<u8>,
        paired: Vec<u32>,
        in_range: Vec<u32>,
        pairing: bool,
        /// How long ADD's answer takes.
        add_takes: Duration,
        dev: Vec<u8>,
        rings: Vec<Vec<u8>>,
        writes: usize,
    }

    impl Fake {
        fn answer(&mut self, to: u32, msg: u32, d: &[u8]) -> Option<(i32, Vec<u8>)> {
            let ok = Some((0, Vec::new()));
            match (to, msg) {
                (1, 2523) => Some((0, self.cfg.clone())),
                (1, 2522) => {
                    self.cfg = d.to_vec();
                    self.writes += 1;
                    ok
                }
                (FSK, MSG_PAIRED_LIST) => Some((0, list(&self.paired, ONLINE))),
                (FSK, MSG_PAIRMODE) => {
                    let start = le::u32_at(d, 0) == 0;
                    let ret = if start == self.pairing { -1 } else { 0 };
                    self.pairing = start;
                    Some((ret, Vec::new()))
                }
                (FSK, MSG_SCAN_LIST) if self.pairing => Some((0, list(&self.in_range, 0))),
                (FSK, MSG_ADD) => {
                    let id = le::u32_at(d, 0);
                    self.paired.push(id);
                    self.cfg = cfg_with(&self.paired);
                    ok
                }
                (FSK, MSG_GET_DEV) => Some((0, self.dev.clone())),
                (FSK, MSG_SET_DEV) => {
                    self.dev = d[4..].to_vec();
                    ok
                }
                (FSK, MSG_RING) => {
                    self.rings.push(d.to_vec());
                    ok
                }
                _ => None,
            }
        }
    }

    fn dev(volume: u32, led: u32, name: &[u8]) -> Vec<u8> {
        let mut b = vec![0; 8 + NAME_LEN];
        le::put(&mut b, 0, volume).unwrap();
        le::put(&mut b, 4, led).unwrap();
        b[8..8 + name.len()].copy_from_slice(name);
        b
    }

    /// One paired chime, and a bus with [`Fake`] on it. The bus knows the
    /// doorbell's own ring setting: off.
    async fn start(test: &str) -> (Arc<StdMutex<Fake>>, Bus) {
        let sock = std::env::temp_dir().join(format!("ringer-chime-{test}-{}", std::process::id()));
        let _ = std::fs::remove_file(&sock);
        let fake = Arc::new(StdMutex::new(Fake {
            cfg: cfg_with(&[ID]),
            paired: vec![ID],
            in_range: vec![ID, 42],
            pairing: false,
            add_takes: Duration::ZERO,
            dev: dev(4, 1, b"Hall"),
            rings: Vec::new(),
            writes: 0,
        }));
        let f = fake.clone();
        tokio::spawn(fake_router::serve_answers(
            sock.clone(),
            move |to, msg, d: &[u8]| {
                let mut f = f.lock().unwrap();
                let a = f.answer(to, msg, d);
                let wait = match msg {
                    MSG_ADD => f.add_takes,
                    _ => Duration::ZERO,
                };
                async move {
                    tokio::time::sleep(wait).await;
                    a
                }
            },
        ));
        while !sock.exists() {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        let bus = config::connect(&sock.to_string_lossy(), Duration::from_secs(5))
            .await
            .unwrap();
        let _ = std::fs::remove_file(&sock);
        let audio = &store::AUDIO_CUSTOM;
        bus.notified(audio.notify, &vec![0; audio.len]);
        (fake, bus)
    }

    async fn pair(bus: &Bus, seconds: u32) -> Result<()> {
        execute(bus, &ChimeCommand::Pair { seconds }, |_| {}).await
    }

    /// A chime found just before the time is up is still paired properly.
    #[tokio::test]
    async fn the_time_limit_does_not_cut_pairing_off() {
        let _test_lock = crate::reolink::bus::TEST_BUS_LOCK.lock().await;
        let (fake, bus) = start("limit").await;
        fake.lock().unwrap().add_takes = Duration::from_secs(2);
        let r = pair(&bus, 2).await;
        let f = fake.lock().unwrap();
        assert_eq!(f.paired, [ID, 42], "alarmcenter paired it");
        r.unwrap();
        assert_eq!(rule(&f.cfg, 42, Event::Button), Some(Choice::Off));
        assert!(!f.pairing);
    }

    /// The bridge finishes a search whose command was interrupted: another
    /// one meanwhile doesn't disturb it.
    #[tokio::test]
    async fn one_search_at_a_time() {
        let _test_lock = crate::reolink::bus::TEST_BUS_LOCK.lock().await;
        let (fake, bus) = start("twice").await;
        fake.lock().unwrap().in_range.clear();
        let second = async {
            tokio::time::sleep(Duration::from_millis(500)).await;
            let r = pair(&bus, 1).await;
            assert!(fake.lock().unwrap().pairing, "the first search was ended");
            fake.lock().unwrap().in_range.push(42);
            r
        };
        let (first, second) = tokio::join!(pair(&bus, 5), second);
        first.unwrap();
        let e = second.unwrap_err().to_string();
        assert!(e.contains("already"), "{e}");
        assert_eq!(fake.lock().unwrap().paired, [ID, 42]);
        // The next one may search again.
        let e = pair(&bus, 1).await.unwrap_err().to_string();
        assert!(e.contains("no new chime"), "{e}");
    }

    /// Changing the volume writes the name back as it was, also one that
    /// isn't UTF-8 (cut off inside a character) or fills its field.
    #[tokio::test]
    async fn set_keeps_the_name_as_it_is() {
        let _test_lock = crate::reolink::bus::TEST_BUS_LOCK.lock().await;
        let (fake, bus) = start("name").await;
        for name in [
            &b"Flur \xc3"[..],
            b"0123456789012345678901234567890\xc3",
            b"",
        ] {
            fake.lock().unwrap().dev = dev(4, 1, name);
            let set = ChimeCommand::from_line(r#"["set","--volume=2"]"#).unwrap();
            let r = execute(&bus, &set, |_| {}).await;
            assert_eq!(fake.lock().unwrap().dev, dev(2, 1, name));
            r.unwrap();
        }
    }

    #[tokio::test]
    async fn commands_against_a_fake_alarmcenter() {
        let _test_lock = crate::reolink::bus::TEST_BUS_LOCK.lock().await;
        let (fake, bus) = start("commands").await;
        let run = |line: &'static str| {
            let bus = bus.clone();
            async move {
                let mut text = String::new();
                let cmd = ChimeCommand::from_line(line).unwrap();
                execute(&bus, &cmd, |l| text += &(l + "\n")).await?;
                anyhow::Ok(text)
            }
        };

        let text = run(r#"["tune","person","moonlight"]"#).await.unwrap();
        assert_eq!(text, format!("{ID} person: moonlight\n"));
        run(r#"["tune","button","3"]"#).await.unwrap();
        run(r#"["tune","button","off"]"#).await.unwrap_err();
        let text = run(r#"["list"]"#).await.unwrap();
        for want in ["\"Hall\" online", "volume 4, light on", "button: loop"] {
            assert!(text.contains(want), "{text}");
        }
        assert!(text.contains("person: moonlight") && text.contains("motion: off"));

        // Without --tune, the button's tune.
        run(r#"["ring"]"#).await.unwrap();
        assert_eq!(fake.lock().unwrap().rings, [ring_payload(ID, 3)]);
        let text = run(r#"["set","--volume=1","--name=Up"]"#).await.unwrap();
        assert_eq!(text, format!("{ID} \"Up\" volume 1, light on\n"));

        // Protect's ring volume: off keeps the tunes, and no change no write.
        assert!(set_button(&bus, false).await.unwrap().is_some());
        let writes = fake.lock().unwrap().writes;
        assert!(set_button(&bus, false).await.unwrap().is_none());
        {
            let f = fake.lock().unwrap();
            assert_eq!(f.writes, writes);
            assert_eq!(rule(&f.cfg, ID, Event::Button), Some(Choice::Off));
            assert_eq!(rule(&f.cfg, ID, Event::Person), Some(Choice::Tune(8)));
        }
        set_button(&bus, true).await.unwrap();
        assert_eq!(
            rule(&fake.lock().unwrap().cfg, ID, Event::Button),
            Some(Choice::Tune(3))
        );

        // Pairing takes the chime that isn't paired yet, leaves pairing mode,
        // and follows the doorbell's own ring setting (off here).
        let text = run(r#"["pair"]"#).await.unwrap();
        assert!(text.ends_with("paired 42\n"), "{text}");
        {
            let f = fake.lock().unwrap();
            assert!(!f.pairing);
            assert_eq!(f.paired, [ID, 42]);
            assert_eq!(rule(&f.cfg, 42, Event::Button), Some(Choice::Off));
        }
        let e = run(r#"["ring"]"#).await.unwrap_err().to_string();
        assert!(e.contains("--id"), "{e}");

        // Nothing new in range: an error, and pairing mode is off again.
        run(r#"["pair","--seconds=5"]"#).await.unwrap_err();
        assert!(!fake.lock().unwrap().pairing);
    }
}
