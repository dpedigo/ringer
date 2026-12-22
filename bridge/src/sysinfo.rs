//! What the camera reports about itself (network, uptime, load), read from
//! Linux: `/proc/net/route`, `/sys/class/net`, `/etc/resolv.conf`,
//! `/proc/uptime`, `/proc/loadavg`. The same files exist on the Reolink.

use serde_json::{json, Value};
use std::net::{IpAddr, Ipv4Addr, SocketAddr, UdpSocket};

/// One row of `/proc/net/route` (IPv4 routes; addresses are little-endian hex).
#[derive(Debug, PartialEq)]
struct Route {
    iface: String,
    dest: Ipv4Addr,
    gateway: Ipv4Addr,
    mask: Ipv4Addr,
}

fn hex_le(s: &str) -> Option<Ipv4Addr> {
    u32::from_str_radix(s, 16)
        .ok()
        .map(|v| Ipv4Addr::from(v.swap_bytes()))
}

fn parse_routes(text: &str) -> Vec<Route> {
    text.lines()
        .skip(1)
        .filter_map(|l| {
            let f: Vec<&str> = l.split_whitespace().collect();
            Some(Route {
                iface: f.first()?.to_string(),
                dest: hex_le(f.get(1)?)?,
                gateway: hex_le(f.get(2)?)?,
                mask: hex_le(f.get(7)?)?,
            })
        })
        .collect()
}

/// The interface `ip` is on, its netmask and the default gateway, from the
/// routing table: the most specific directly-connected route containing `ip`.
fn iface_for(routes: &[Route], ip: Ipv4Addr) -> Option<(String, Ipv4Addr, Option<Ipv4Addr>)> {
    let ipn = u32::from(ip);
    let link = routes
        .iter()
        .filter(|r| r.gateway.is_unspecified() && !r.mask.is_unspecified())
        .filter(|r| ipn & u32::from(r.mask) == u32::from(r.dest))
        .max_by_key(|r| u32::from(r.mask).count_ones())?;
    let gw = routes
        .iter()
        .find(|r| r.iface == link.iface && r.dest.is_unspecified() && r.mask.is_unspecified())
        .map(|r| r.gateway);
    Some((link.iface.clone(), link.mask, gw))
}

fn parse_nameservers(text: &str) -> Vec<String> {
    text.lines()
        .filter_map(|l| l.trim().strip_prefix("nameserver"))
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .collect()
}

fn read(path: &str) -> String {
    std::fs::read_to_string(path).unwrap_or_default()
}

/// The `NetworkStatus` reply for the interface `ip` is on. Link speed and
/// duplex come from the kernel; Wi-Fi interfaces have neither, and report 0.
/// `mode`/`dhcpLeasetime` aren't visible from here: reported as DHCP.
pub fn network_status(ip: Ipv4Addr) -> Value {
    let routes = parse_routes(&read("/proc/net/route"));
    let (iface, mask, gw) =
        iface_for(&routes, ip).unwrap_or((String::new(), Ipv4Addr::UNSPECIFIED, None));
    let sys = |f: &str| read(&format!("/sys/class/net/{iface}/{f}"));
    let speed = sys("speed").trim().parse::<i64>().unwrap_or(0).max(0);
    let full = sys("duplex").trim() == "full";
    json!({
        "connectionState": 2, "connectionStateDescription": "CONNECTED",
        "defaultInterface": iface,
        "dhcpLeasetime": 86400,
        "dnsServer": parse_nameservers(&read("/etc/resolv.conf")).join(" "),
        "gateway": gw.map(|g| g.to_string()).unwrap_or_default(),
        "ipAddress": ip.to_string(),
        "linkDuplex": u8::from(full),
        "linkSpeedMbps": speed,
        "mode": "dhcp",
        "networkMask": mask.to_string(),
    })
}

pub fn uptime_s() -> f64 {
    read("/proc/uptime")
        .split_whitespace()
        .next()
        .and_then(|s| s.parse().ok())
        .unwrap_or(0.0)
}

pub fn load_1m() -> f64 {
    read("/proc/loadavg")
        .split_whitespace()
        .next()
        .and_then(|s| s.parse().ok())
        .unwrap_or(0.0)
}

/// Our IPv4 address on the route toward `peer` (no packet is sent).
pub fn local_ip_toward(peer: IpAddr) -> Option<Ipv4Addr> {
    let s = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0)).ok()?;
    s.connect(SocketAddr::new(peer, 9)).ok()?;
    match s.local_addr().ok()?.ip() {
        IpAddr::V4(v4) if !v4.is_unspecified() => Some(v4),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ROUTE: &str = "\
Iface\tDestination\tGateway \tFlags\tRefCnt\tUse\tMetric\tMask\t\tMTU\tWindow\tIRTT
wlan0\t00000000\t0101A8C0\t0003\t0\t0\t600\t00000000\t0\t0\t0
wlan0\t0001A8C0\t00000000\t0001\t0\t0\t600\t00FFFFFF\t0\t0\t0
virbr0\t007AA8C0\t00000000\t0001\t0\t0\t0\t00FFFFFF\t0\t0\t0
";

    #[test]
    fn finds_interface_mask_and_gateway() {
        let r = parse_routes(ROUTE);
        assert_eq!(r.len(), 3);
        assert_eq!(r[0].gateway, Ipv4Addr::new(192, 168, 1, 1));
        let (iface, mask, gw) = iface_for(&r, Ipv4Addr::new(192, 168, 1, 20)).unwrap();
        assert_eq!(iface, "wlan0");
        assert_eq!(mask, Ipv4Addr::new(255, 255, 255, 0));
        assert_eq!(gw, Some(Ipv4Addr::new(192, 168, 1, 1)));
        let (iface, _, gw) = iface_for(&r, Ipv4Addr::new(192, 168, 122, 1)).unwrap();
        assert_eq!((iface.as_str(), gw), ("virbr0", None));
        assert!(iface_for(&r, Ipv4Addr::new(8, 8, 8, 8)).is_none());
    }

    #[test]
    fn reads_nameservers() {
        let t = "# comment\nnameserver 192.168.1.1\nsearch lan\nnameserver 1.1.1.1\n";
        assert_eq!(parse_nameservers(t), ["192.168.1.1", "1.1.1.1"]);
    }
}
