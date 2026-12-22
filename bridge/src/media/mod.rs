//! Video and audio toward Protect's media server: the extended-FLV muxer,
//! the Opus transcode, the sources (Reolink stream buffer, test pattern) and
//! snapshots.

pub mod audio;
pub mod hevc;
pub mod sink;
pub mod snapshot;
pub mod streambuf;
pub mod testpattern;
pub mod xflv;
