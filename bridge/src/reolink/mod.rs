//! The on-camera Reolink backend: the bridge runs on the camera itself and
//! talks to its hardware through the message bus (`reolink_bus`).
//!
//! [`Device`] receives motion, AI, doorbell and day/night events as they
//! happen, plays talk on the speaker, takes snapshots over the bus, applies
//! Protect's settings, reads video and audio from the shared-memory stream
//! buffers, holds off Reolink's automatic firmware updates and serves the
//! control socket of `ringer upgrade`, `store-get` and `chime`.

pub mod adpcm;
pub mod ai_metadata;
pub mod aiboxes;
pub mod bus;
pub mod chime;
pub mod config;
pub mod ctl;
pub mod fields;
pub mod info;
pub mod le;
pub mod mac;
pub mod paths;
pub mod recovery;
pub mod sd;
pub mod settings;
pub mod snap;
pub mod speaker;
pub mod startup;
pub mod store;
pub mod stream;
pub mod streambuf;
pub mod timezone;
pub mod upgrade;
pub mod view;
pub mod wifi;

mod device;

pub use device::Device;
