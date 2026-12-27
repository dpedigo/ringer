//! The UniFi Protect side of the bridge: everything a camera says to Protect
//! and how it answers, independent of where video and events come from.
//!
//! Protocol, as seen against Protect 7.4.114 on a UDM Pro:
//!   - TLS WebSocket to wss://{host}:7442/camera/1.0/ws (`?token=` only until
//!     adopted) with a TLS client certificate; Protect pins its fingerprint.
//!   - `Sec-WebSocket-Protocol: secure_transfer` plus camera-* headers (see
//!     ws::connect; the upgrade is hand-rolled because ds doesn't echo it).
//!   - Messages are UTF-8 JSON in BINARY frames: { from, to, functionName,
//!     messageId, inResponseTo, responseExpected, timeStamp, payload }.
//!   - We open with `ubnt_avclient_hello`; the controller then drives with
//!     requests we must answer with real payloads (empty acks drop the session).
//!   - Snapshots: GetRequest{what,uri} -> multipart POST of a JPEG to :7444.
//!   - Events: EventSmartMotion (motion), EventSmartDetect (objects),
//!     EventRingButtonPressed (the doorbell button).

pub mod adopt;
pub mod event_msg;
pub mod events;
pub mod hello;
mod live;
pub mod msg;
pub mod pictures;
pub mod sd;
pub mod session;
pub mod settings;
pub mod snapshot;
pub mod state;
pub mod talkback;
pub mod tls;
pub mod video;
pub mod ws;
