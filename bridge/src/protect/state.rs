//! The state file: what the camera remembers between connections and restarts.

use serde_json::{json, Value};

/// What a camera remembers across restarts.
#[derive(Clone, Debug)]
pub struct State {
    /// The token we answered paramAgreement with at adoption; Protect stores it
    /// as the camera's authToken.
    pub auth_token: Option<String>,
    /// Set once Protect has treated us as adopted (sent ChangeVideoSettings).
    pub adopted: bool,
    /// Firmware version from a faked update (see UpdateFirmwareRequest).
    pub fw_version: Option<String>,
    /// Console address learned at adoption (when --host isn't given).
    pub host: Option<String>,
    /// Protect's recording settings (`sd::NVR_KEYS`): it sends `{}` when it
    /// syncs them, so the bridge keeps what it last asked for.
    pub nvr: Value,
    /// The MAC the camera first ran with: its identity in Protect, used on
    /// every later start (`resolve_mac`).
    pub mac: Option<String>,
    path: String,
}

/// The state file's contents; Null when there is none yet.
fn read(path: &str) -> std::io::Result<Value> {
    match std::fs::read_to_string(path) {
        Ok(text) => Ok(serde_json::from_str(&text)?),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(Value::Null),
        Err(e) => Err(e),
    }
}

impl State {
    pub fn load(path: &str) -> State {
        let v = read(path).unwrap_or_else(|e| {
            // Out of the way of the next save, which would replace it.
            let kept = format!("{path}.bad");
            let r = std::fs::rename(path, &kept);
            tracing::error!(
                path, kept, renamed = ?r,
                "the state file is unreadable; starting as not adopted: {e}"
            );
            Value::Null
        });
        State {
            auth_token: v["authToken"].as_str().map(String::from),
            adopted: v["adopted"].as_bool().unwrap_or(false),
            fw_version: v["fwVersion"].as_str().map(String::from),
            host: v["host"].as_str().map(String::from),
            nvr: v["nvr"].clone(),
            mac: v["mac"].as_str().map(String::from),
            path: path.to_string(),
        }
    }

    pub fn save(&self) {
        let v = json!({
            "authToken": self.auth_token, "adopted": self.adopted, "fwVersion": self.fw_version,
            "host": self.host, "nvr": self.nvr, "mac": self.mac,
        });
        // Atomic: the file holds the camera's identity (MAC, adoption).
        let text = serde_json::to_string_pretty(&v).unwrap();
        let path = std::path::Path::new(&self.path);
        if let Err(e) = crate::fsutil::write_private_atomic(path, text.as_bytes()) {
            tracing::warn!(path = %self.path, "saving state failed: {e}");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_damaged_state_file_is_kept() {
        let dir = crate::fsutil::TestDir::new("state");
        let path = dir.join("state.json").to_str().unwrap().to_string();
        let bad = format!("{path}.bad");
        let mut state = State::load(&path);
        assert!(!state.adopted && !std::path::Path::new(&bad).exists());
        state.adopted = true;
        state.save();
        assert!(State::load(&path).adopted);

        std::fs::write(&path, r#"{"adopted": tr"#).unwrap();
        let state = State::load(&path);
        assert!(!state.adopted);
        state.save();
        assert_eq!(std::fs::read_to_string(&bad).unwrap(), r#"{"adopted": tr"#);
    }
}
