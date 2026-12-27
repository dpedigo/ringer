//! TCP socket options for the bridge's connections to Protect.
//!
//! A dead route (the peer's address stops answering without an RST, as when
//! the camera switches from Ethernet to Wi-Fi) would otherwise leave a TCP
//! connection stalled until the kernel's default keepalive (~2 h). Keepalive
//! probes plus Linux's `TCP_USER_TIMEOUT` close it in seconds.
//!
//! Sockets to Protect time out after 15 s, writes too; the session reconnects
//! after 20 s without a message (`protect::ws`). 15-20 s is longer than the
//! 7 s an Ethernet-to-Wi-Fi switch takes. Every queue toward a stalled peer is
//! bounded: queueing every frame for a stalled media sink takes 61 MB in 6 s
//! (`tests/stalled_peer.rs`). Video waits in the camera's own stream buffer, and
//! a stream that is behind skips to the next keyframe; the WebSocket queues hold
//! 256 control and 64 event messages (events past that are dropped and counted);
//! at most 4 snapshot uploads run at once; the log writer (1 MiB) drops and
//! counts.

use std::os::unix::io::AsRawFd;
use tokio::net::TcpStream;

/// Configure `sock` for a Protect connection (WebSocket or media).
pub fn tune_protect_socket(sock: &TcpStream) {
    let fd = sock.as_raw_fd();
    let opt = |level: libc::c_int, name: libc::c_int, val: libc::c_int| {
        let r = unsafe {
            libc::setsockopt(
                fd,
                level,
                name,
                (&val as *const libc::c_int).cast(),
                std::mem::size_of::<libc::c_int>() as libc::socklen_t,
            )
        };
        if r != 0 {
            tracing::debug!(
                name,
                err = %std::io::Error::last_os_error(),
                "setsockopt"
            );
        }
    };
    opt(libc::SOL_SOCKET, libc::SO_KEEPALIVE, 1);
    #[cfg(target_os = "linux")]
    {
        opt(libc::IPPROTO_TCP, libc::TCP_KEEPIDLE, 5);
        opt(libc::IPPROTO_TCP, libc::TCP_KEEPINTVL, 2);
        opt(libc::IPPROTO_TCP, libc::TCP_KEEPCNT, 5);
        // Any data unacknowledged for 15 s (a WebSocket ping, a media tag)
        // closes the socket instead of ~15 min of retransmits.
        opt(libc::IPPROTO_TCP, libc::TCP_USER_TIMEOUT, 15_000);
    }
}
