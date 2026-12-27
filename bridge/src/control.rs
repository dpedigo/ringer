//! Local HTTP control endpoint for testing: ring the doorbell or fire an
//! event on the live Protect session.

use crate::camera::ObjectType;
use crate::protect::events::Events;
use tokio::io::{AsyncReadExt, AsyncWriteExt};

/// Local HTTP control on 127.0.0.1:port. Any method:
///   /ring                    press the doorbell button (doorbell preset only)
///   /event/motion            plain motion
///   /event/<person|vehicle|animal|package>
pub async fn serve(port: u16, events: Events) {
    let listener = match tokio::net::TcpListener::bind(("127.0.0.1", port)).await {
        Ok(l) => l,
        Err(e) => {
            tracing::warn!(port, "control endpoint not started: {e}");
            return;
        }
    };
    tracing::info!("control endpoint: http://127.0.0.1:{port}/ring, /event/<motion|person|vehicle|animal|package>");
    loop {
        let Ok((mut conn, _)) = listener.accept().await else {
            continue;
        };
        let events = events.clone();
        tokio::spawn(async move {
            let mut buf = [0u8; 1024];
            let n = conn.read(&mut buf).await.unwrap_or(0);
            let req = String::from_utf8_lossy(&buf[..n]);
            let path = req.split_whitespace().nth(1).unwrap_or("").to_string();
            let connected = events.connected();
            let event = path.strip_prefix("/event/");
            let (status, body) = match (path.as_str(), event) {
                _ if !connected => ("503 Service Unavailable", "not connected to Protect".into()),
                ("/ring", _) if events.doorbell() => {
                    events.ring();
                    ("200 OK", "rang".into())
                }
                ("/ring", _) => (
                    "409 Conflict",
                    "not a doorbell (use --preset g4doorbell)".into(),
                ),
                (_, Some(kind)) if kind == "motion" || ObjectType::from_name(kind).is_some() => {
                    let obj = ObjectType::from_name(kind);
                    let events = events.clone();
                    tokio::spawn(async move { events.fire(obj).await });
                    ("200 OK", format!("{kind} event started"))
                }
                (_, Some(_)) => ("404 Not Found", "unknown event type".into()),
                _ => ("404 Not Found", "try /ring or /event/<type>".into()),
            };
            let body: String = body + "\n";
            let resp = format!(
                "HTTP/1.1 {status}\r\nContent-Type: text/plain\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
                body.len()
            );
            let _ = conn.write_all(resp.as_bytes()).await;
        });
    }
}
