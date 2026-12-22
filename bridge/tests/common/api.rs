//! Minimal Reolink HTTP API client for the sandbox tests that compare the
//! bridge's bus decoding with cgiserver's own readings. The bridge itself no
//! longer talks to the camera's HTTP API.

use anyhow::{bail, Context, Result};
use serde_json::{json, Value};
use std::time::Duration;

/// GetMdState `value`: `{"state":0}` (or `{"alarm_state":0}` in some builds).
pub fn parse_md_state(v: &Value) -> bool {
    if v.get("support").and_then(Value::as_i64) == Some(0) {
        return false;
    }
    v.get("alarm_state")
        .or_else(|| v.get("state"))
        .and_then(Value::as_i64)
        .is_some_and(|s| s != 0)
}

/// The first response item of a response array, if its command succeeded.
fn first_item(body: &Value, cmd: &str) -> Result<Value> {
    let item = body
        .as_array()
        .context("response is not a JSON array")?
        .first()
        .with_context(|| format!("reolink: empty {cmd} response"))?;
    if item.get("code").and_then(Value::as_i64) != Some(0) {
        let code = item["error"]["rspCode"].as_i64().unwrap_or(-1);
        bail!("reolink: {cmd} failed (rspCode {code})");
    }
    Ok(item.clone())
}

/// Logs in on the first command and keeps that token: a sandbox test is far
/// shorter than the token's lease.
pub struct Client {
    http: reqwest::Client,
    base: String,
    user: String,
    pass: String,
    token: Option<String>,
}

impl Client {
    pub fn new(base: &str, user: &str, pass: &str) -> Result<Self> {
        Ok(Client {
            http: reqwest::Client::builder()
                .timeout(Duration::from_secs(5))
                .build()?,
            base: base.trim_end_matches('/').to_string(),
            user: user.to_string(),
            pass: pass.to_string(),
            token: None,
        })
    }

    async fn post(&self, cmd: &str, query: &str, param: Value) -> Result<Value> {
        let url = format!("{}/cgi-bin/api.cgi?{query}", self.base);
        let body = json!([{ "cmd": cmd, "action": 0, "param": param }]);
        let r = self
            .http
            .post(&url)
            .header("Content-Type", "application/json")
            .body(serde_json::to_vec(&body)?)
            .send()
            .await
            .context("reolink api request")?;
        let bytes = r.bytes().await.context("reolink api response")?;
        let resp = serde_json::from_slice(&bytes).context("reolink api response is not JSON")?;
        first_item(&resp, cmd)
    }

    async fn token(&mut self) -> Result<String> {
        if let Some(t) = &self.token {
            return Ok(t.clone());
        }
        let param = json!({ "User": { "userName": self.user, "password": self.pass } });
        let item = self.post("Login", "cmd=Login", param).await?;
        let name = item["value"]["Token"]["name"]
            .as_str()
            .context("login: no Token.name")?
            .to_string();
        self.token = Some(name.clone());
        Ok(name)
    }

    /// A command's current value (action 0).
    pub async fn get(&mut self, cmd: &str, param: Value) -> Result<Value> {
        let token = self.token().await?;
        let query = format!("cmd={cmd}&token={token}");
        Ok(self.post(cmd, &query, param).await?["value"].take())
    }
}
