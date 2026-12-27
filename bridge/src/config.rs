//! Config file: a flat TOML table whose keys are the long CLI flag names
//! (`reolink_bus` or `reolink-bus`). The file's settings go to clap as flags ahead
//! of the real command line, so clap's own validation and defaults apply, and
//! (with `args_override_self`) anything given on the command line wins. A key
//! that isn't a setting is logged and ignored: on the camera the config is
//! built into the image, and a leftover setting mustn't stop the bridge.
//!
//! The defaults given to [`parse_with_defaults`] (the camera's paths,
//! `main.rs`) come before both.

use anyhow::{anyhow, Context, Result};
use std::ffi::OsString;
use std::fmt;
use std::path::{Path, PathBuf};

/// Flags whose values are file paths. Relative ones in a config file resolve
/// against the file's directory, not the working directory (on the camera,
/// the bridge's working directory is wherever the init script ran it).
const PATH_FLAGS: [&str; 3] = ["cert", "state", "ctl-socket"];

/// What the config file gives besides flags.
#[derive(Default)]
pub struct FileSettings {
    /// Camera Wi-Fi SSID/key from the config file, never flags: the key must
    /// stay out of `ps`. Only applied when both are present.
    pub wifi_ssid: Option<String>,
    pub wifi_password: Option<String>,
    /// The config file's directory, for paths the caller computes itself
    /// (the state and certificate files' per-MAC default names). None without
    /// --config.
    pub dir: Option<PathBuf>,
}

impl fmt::Debug for FileSettings {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("FileSettings")
            .field("wifi_ssid", &self.wifi_ssid)
            .field("wifi_password", &self.wifi_password.as_ref().map(|_| "***"))
            .field("dir", &self.dir)
            .finish()
    }
}

/// Parse `argv` (program name first) into `P`, merging in the file named by
/// `--config` if there is one. `defaults` go before the file and the command
/// line, so both override them; they use `--flag=value`. A clap error is
/// returned as such.
pub fn parse_with_defaults<P: clap::Parser>(
    argv: Vec<OsString>,
    defaults: Vec<OsString>,
) -> Result<(P, FileSettings)> {
    let mut merged: Vec<OsString> = argv.iter().take(1).cloned().collect();
    merged.extend(defaults);
    let mut settings = FileSettings::default();
    if let Some(path) = config_path(&argv) {
        let flags;
        (flags, settings) = file_flags::<P>(Path::new(&path))?;
        merged.extend(flags.into_iter().map(OsString::from));
    }
    merged.extend(argv.into_iter().skip(1));
    let parsed = P::try_parse_from(merged)?;
    Ok((parsed, settings))
}

/// The `--config` value, found without a full parse: flags may only be in the
/// file.
fn config_path(argv: &[OsString]) -> Option<OsString> {
    let mut it = argv.iter().skip(1);
    while let Some(a) = it.next() {
        let s = a.to_string_lossy();
        if s == "--" {
            break;
        }
        if s == "--config" {
            return it.next().cloned();
        }
        if let Some(v) = s.strip_prefix("--config=") {
            return Some(v.into());
        }
    }
    None
}

/// The config file as `--flag=value` arguments, and what never goes in flags.
fn file_flags<P: clap::CommandFactory>(path: &Path) -> Result<(Vec<String>, FileSettings)> {
    let shown = path.display();
    let text = std::fs::read_to_string(path).with_context(|| format!("reading config {shown}"))?;
    let table: toml::Table = text.parse().map_err(|e: toml::de::Error| {
        // Without the line itself, which toml quotes: it may be a password.
        let line = e
            .span()
            .map_or(0, |s| text[..s.start].lines().count().max(1));
        anyhow!("config {shown}, near line {line}: {}", e.message())
    })?;
    let dir = path.parent().unwrap_or(Path::new(""));
    let cmd = P::command();
    let known: Vec<&str> = cmd
        .get_arguments()
        .filter_map(|a| a.get_long())
        .filter(|l| *l != "config")
        .collect();

    let mut flags = Vec::new();
    let mut settings = FileSettings {
        dir: Some(dir.to_path_buf()),
        ..FileSettings::default()
    };
    for (key, value) in table {
        let flag = key.replace('_', "-");
        let bad = |what: &str| anyhow!("config {shown}: `{key}` {what}");
        let string = || {
            let s = value.as_str().ok_or_else(|| bad("must be a string"))?;
            anyhow::Ok(s.to_string())
        };
        match flag.as_str() {
            "wifi-ssid" => {
                settings.wifi_ssid = Some(string()?);
                continue;
            }
            "wifi-password" => {
                settings.wifi_password = Some(string()?);
                continue;
            }
            _ => {}
        }
        if !known.contains(&flag.as_str()) {
            tracing::warn!("config {shown}: `{key}` is not a setting; ignored");
            continue;
        }
        let value = match value {
            toml::Value::Boolean(true) => {
                flags.push(format!("--{flag}"));
                continue;
            }
            toml::Value::Boolean(false) => continue,
            toml::Value::String(s) if PATH_FLAGS.contains(&flag.as_str()) => {
                dir.join(s).to_string_lossy().into_owned()
            }
            toml::Value::String(s) => s,
            toml::Value::Integer(n) => n.to_string(),
            _ => return Err(bad("must be a string, integer or boolean")),
        };
        // `--flag=value`, so a value starting with '-' isn't read as a flag.
        flags.push(format!("--{flag}={value}"));
    }
    Ok((flags, settings))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fsutil::TestDir;
    use clap::Parser;

    fn parse<P: Parser>(argv: Vec<OsString>) -> Result<(P, FileSettings)> {
        parse_with_defaults(argv, Vec::new())
    }

    #[derive(Parser, Debug)]
    #[command(args_override_self = true)]
    struct T {
        #[arg(short = 'H', long)]
        host: String,
        #[arg(long)]
        config: Option<String>,
        #[arg(long)]
        cert: String,
        #[arg(long)]
        reolink_bus: Option<String>,
        #[arg(long, default_value_t = 500)]
        poll_ms: u64,
        #[arg(long)]
        test_events: bool,
    }

    /// A config file, in a directory of `test`'s own.
    fn write(test: &str, body: &str) -> (TestDir, std::path::PathBuf) {
        let dir = TestDir::new(&format!("config-{test}"));
        let p = dir.join("c.toml");
        std::fs::write(&p, body).unwrap();
        (dir, p)
    }

    fn argv(a: &[&str]) -> Vec<OsString> {
        std::iter::once("ringer")
            .chain(a.iter().copied())
            .map(OsString::from)
            .collect()
    }

    #[test]
    fn file_supplies_and_cli_overrides() {
        let (_dir, p) = write(
            "file_supplies_and_cli_overrides",
            "# comment\nhost = \"10.0.0.1\"\ncert = \"cam.pem\"\nreolink-bus = \"/dev/ROUT\"\n\
             poll_ms = 250\ntest_events = true\n",
        );
        let cfg = p.to_str().unwrap();
        let (t, s): (T, _) = parse(argv(&["--config", cfg])).unwrap();
        assert_eq!(t.host, "10.0.0.1");
        assert_eq!(t.reolink_bus.as_deref(), Some("/dev/ROUT"));
        assert_eq!(t.poll_ms, 250);
        assert!(t.test_events);
        // Relative paths go next to the config file.
        let dir = p.parent().unwrap();
        assert_eq!(Path::new(&t.cert), dir.join("cam.pem"));
        assert_eq!(s.dir.as_deref(), Some(dir));

        // The command line wins, wherever --config sits in it.
        let (t, _): (T, _) = parse(argv(&[
            "-H",
            "10.0.0.2",
            &format!("--config={cfg}"),
            "--poll-ms",
            "100",
        ]))
        .unwrap();
        assert_eq!((t.host.as_str(), t.poll_ms), ("10.0.0.2", 100));
    }

    #[test]
    fn ignores_unknown_keys_and_rejects_bad_values() {
        // A typo or a nested `config` is ignored; the rest still applies.
        let (_dir, p) = write(
            "ignores_unknown_keys_and_rejects_bad_values",
            "host = \"h\"\ncert = \"/c.pem\"\nhots = \"typo\"\nconfig = \"other.toml\"\n",
        );
        let (t, _): (T, _) = parse(argv(&["--config", p.to_str().unwrap()])).unwrap();
        assert_eq!(t.host, "h");
        let (_dir, p) = write(
            "ignores_unknown_keys_and_rejects_bad_values",
            "host = [\"h\"]\n",
        );
        let e = parse::<T>(argv(&["--config", p.to_str().unwrap()])).unwrap_err();
        assert!(e.to_string().contains("must be a string"), "{e}");
    }

    #[test]
    fn wifi_keys_are_config_only() {
        let (_dir, p) = write(
            "wifi_keys_are_config_only",
            "host = \"h\"\ncert = \"/c.pem\"\nwifi_ssid = \"TestSSID\"\nwifi_password = \"TestPassword123\"\n",
        );
        let cfg = p.to_str().unwrap();
        let (t, s): (T, _) = parse(argv(&["--config", cfg])).unwrap();
        assert_eq!(t.host, "h");
        assert_eq!(s.wifi_ssid.as_deref(), Some("TestSSID"));
        assert_eq!(s.wifi_password.as_deref(), Some("TestPassword123"));
        // Neither key is a command-line flag.
        for key in ["wifi_ssid", "wifi_password"] {
            let (_dir, p) = write("wifi_keys_are_config_only", &format!("{key} = \"x\"\n"));
            let (a, s) = parse::<crate::Args>(argv(&[
                "-m",
                "AABBCCDDEE09",
                "-c",
                "c.pem",
                "--config",
                p.to_str().unwrap(),
            ]))
            .unwrap();
            let bridge = crate::Bridge::resolve(a, s, None).unwrap();
            assert!(bridge.wifi.is_none(), "{key}");
            assert!(crate::Args::try_parse_from([
                "ringer",
                "-m",
                "AABBCCDDEE09",
                "-c",
                "c.pem",
                "--wifi-password",
                "x",
            ])
            .is_err());
        }
        let (_dir, p) = write("wifi_keys_are_config_only", "wifi_password = 5\n");
        let e = parse::<T>(argv(&["--config", p.to_str().unwrap()])).unwrap_err();
        assert!(e.to_string().contains("must be a string"), "{e}");
    }

    #[test]
    fn cli_run_options_include_log_and_config() {
        let (_dir, p) = write(
            "cli_run_options_include_log_and_config",
            "mac = \"AABBCCDDEE09\"\nlog = \"ringer=info\"\n",
        );
        let cfg = p.to_str().unwrap();
        let (cli, _): (crate::Cli, _) = parse(argv(&["--config", cfg])).unwrap();
        assert_eq!(cli.args.mac.as_deref(), Some("AABBCCDDEE09"));
        assert_eq!(cli.args.log.as_deref(), Some("ringer=info"));
        assert!(cli.command.is_none());
        let (cli, _): (crate::Cli, _) = parse(argv(&["--config", cfg, "--log", "error"])).unwrap();
        assert_eq!(cli.args.log.as_deref(), Some("error"));
    }

    /// They go to the camera's log.
    #[test]
    fn errors_say_what_is_wrong_without_the_secrets() {
        let (_dir, p) = write(
            "bad-toml",
            "host = \"h\"\nwifi_password = \"hunter2\ncert = \"c\"\n",
        );
        let parsed = parse::<T>(argv(&["--config", p.to_str().unwrap()]));
        let e = format!("{:#}", parsed.unwrap_err());
        assert!(e.contains("near line 2"), "{e}");
        assert!(!e.contains("hunter2"), "{e}");

        let (_dir, p) = write("bad-value", "host = \"h\"\ncert = \"c\"\npoll_ms = \"x\"\n");
        let e = parse::<T>(argv(&["--config", p.to_str().unwrap()])).unwrap_err();
        assert!(e.is::<clap::Error>(), "{e:#}");
        assert!(e.to_string().contains("--poll-ms"), "{e:#}");
    }

    #[test]
    fn defaults_are_overridden_by_config_and_cli() {
        let (_dir, p) = write(
            "defaults_are_overridden_by_config_and_cli",
            "host = \"from-file\"\ncert = \"file.pem\"\n",
        );
        let defaults = vec![
            OsString::from("--host=from-default"),
            OsString::from("--cert=default.pem"),
            OsString::from("--reolink-bus=/dev/ROUT"),
        ];
        let (t, _): (T, _) =
            parse_with_defaults(argv(&["--config", p.to_str().unwrap()]), defaults.clone())
                .unwrap();
        assert_eq!(t.host, "from-file");
        assert_eq!(t.reolink_bus.as_deref(), Some("/dev/ROUT"));
        assert_eq!(Path::new(&t.cert), p.parent().unwrap().join("file.pem"));

        let (t, _): (T, _) = parse_with_defaults(
            argv(&["--config", p.to_str().unwrap(), "--host", "from-cli"]),
            defaults,
        )
        .unwrap();
        assert_eq!(t.host, "from-cli");
    }

    #[test]
    fn absolute_paths_kept_and_no_config_is_plain_cli() {
        let (_dir, p) = write(
            "absolute_paths_kept_and_no_config_is_plain_cli",
            "host = \"h\"\ncert = \"/mnt/para/cam.pem\"\n",
        );
        let (t, _): (T, _) = parse(argv(&["--config", p.to_str().unwrap()])).unwrap();
        assert_eq!(t.cert, "/mnt/para/cam.pem");
        let (t, s): (T, _) = parse(argv(&["-H", "h", "--cert", "c"])).unwrap();
        assert_eq!((t.host.as_str(), t.cert.as_str()), ("h", "c"));
        assert!(s.dir.is_none());
    }
}
