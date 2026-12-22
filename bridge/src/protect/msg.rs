//! The AVClient message envelope: JSON in binary WebSocket frames.

use crate::clock::iso_now;
use serde_json::{json, Map, Value};
use std::sync::atomic::{AtomicU64, Ordering};
use tokio_tungstenite::tungstenite::Message;

static MSG_ID: AtomicU64 = AtomicU64::new(0);

/// Keys whose values never go in the log, at any depth: `UpdateUsernamePassword`'s
/// password hash, the session's `authToken` and the adoption request's token.
const SECRET_KEYS: [&str; 4] = ["password", "hashedPassword", "authToken", "token"];

/// A message as logged: in full, but with [`SECRET_KEYS`] values replaced.
pub fn loggable(bytes: &[u8]) -> String {
    let raw = String::from_utf8_lossy(bytes);
    if !SECRET_KEYS
        .iter()
        .any(|k| raw.contains(&format!("\"{k}\"")))
    {
        return raw.into_owned();
    }
    let Ok(mut v) = serde_json::from_slice::<Value>(bytes) else {
        return raw.into_owned();
    };
    redact(&mut v);
    v.to_string()
}

fn redact(v: &mut Value) {
    match v {
        Value::Object(m) => {
            for (k, x) in m.iter_mut() {
                if SECRET_KEYS.contains(&k.as_str()) {
                    *x = json!("<redacted>");
                } else {
                    redact(x);
                }
            }
        }
        Value::Array(a) => a.iter_mut().for_each(redact),
        _ => {}
    }
}

fn next_id() -> u64 {
    MSG_ID.fetch_add(1, Ordering::SeqCst)
}

/// A message as the camera sends it: JSON in a binary WebSocket frame.
pub fn frame(v: &Value) -> Message {
    Message::Binary(v.to_string().into())
}

pub fn merge(p: &mut Map<String, Value>, v: Value) {
    if let Value::Object(m) = v {
        p.extend(m);
    }
}

pub fn envelope(function_name: &str, in_response_to: u64, payload: Value) -> Value {
    json!({
        "from": "ubnt_avclient",
        "to": "UniFiVideo",
        "functionName": function_name,
        "messageId": next_id(),
        "inResponseTo": in_response_to,
        "responseExpected": false,
        "timeStamp": iso_now(),
        "payload": payload,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn secrets_stay_out_of_the_log() {
        let m = br#"{"functionName":"UpdateUsernamePassword","payload":{"username":"ubnt","hashedPassword":"$6$salt$hash"}}"#;
        let l = loggable(m);
        assert!(
            !l.contains("$6$") && l.contains("<redacted>") && l.contains("ubnt"),
            "{l}"
        );
        let m = br#"{"functionName":"ubnt_avclient_paramAgreement","payload":{"authToken":"oRxSecret","features":{}}}"#;
        assert!(!loggable(m).contains("oRxSecret"));
        let m = br#"{"mgmt":{"token":"tok123","hosts":["192.168.1.1:7442"]}}"#;
        assert!(!loggable(m).contains("tok123"));
        let m = br#"{"functionName":"GetRequest","payload":{"what":"snapshot"}}"#;
        assert_eq!(loggable(m), String::from_utf8_lossy(m));
    }
}
