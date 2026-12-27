//! The state file: what the camera remembers between connections and restarts.

use serde_json::{json, Value};

/// What a camera remembers across restarts.
#[derive(Default, Clone, Debug)]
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

impl State {
    pub fn load(path: &str) -> State {
        let Ok(text) = std::fs::read_to_string(path) else {
            return State {
                path: path.to_string(),
                ..State::default()
            };
        };
        let v: Value = serde_json::from_str(&text).unwrap_or(Value::Null);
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
