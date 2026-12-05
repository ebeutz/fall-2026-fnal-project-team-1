//! The phone's own IPv4 addresses, for the "website at http://<ip>:8000" line on the
//! screen (on the Pi the README told people to look the address up).

use std::net::Ipv4Addr;

/// Every IPv4 address of an interface that is up, except loopback, with the interface
/// name ("wlan0", "rndis0", ...), sorted by name.
pub fn ipv4_addresses() -> Vec<(String, Ipv4Addr)> {
    let mut out = Vec::new();
    let mut list: *mut libc::ifaddrs = std::ptr::null_mut();
    // SAFETY: getifaddrs fills `list` with a linked list we free with freeifaddrs; every
    // pointer in it is valid until then.
    unsafe {
        if libc::getifaddrs(&mut list) != 0 {
            return out;
        }
        let mut p = list;
        while !p.is_null() {
            let ifa = &*p;
            p = ifa.ifa_next;
            if ifa.ifa_addr.is_null() || i32::from((*ifa.ifa_addr).sa_family) != libc::AF_INET {
                continue;
            }
            if ifa.ifa_flags & libc::IFF_UP as u32 == 0 {
                continue;
            }
            let sin = &*(ifa.ifa_addr as *const libc::sockaddr_in);
            let ip = Ipv4Addr::from(u32::from_be(sin.sin_addr.s_addr));
            let name = std::ffi::CStr::from_ptr(ifa.ifa_name).to_string_lossy().into_owned();
            out.push((name, ip));
        }
        libc::freeifaddrs(list);
    }
    keep_reachable(out)
}

/// Drop loopback and unusable addresses, sort and deduplicate.
fn keep_reachable(mut v: Vec<(String, Ipv4Addr)>) -> Vec<(String, Ipv4Addr)> {
    v.retain(|(_, ip)| !ip.is_loopback() && !ip.is_unspecified());
    v.sort();
    v.dedup();
    v
}

/// The website's address on each interface ("http://192.168.1.20:8000 (wlan0)").
pub fn website_urls(port: u16) -> Vec<String> {
    urls(port, &ipv4_addresses())
}

/// The website's address for each (interface, address).
fn urls(port: u16, addrs: &[(String, Ipv4Addr)]) -> Vec<String> {
    addrs.iter().map(|(name, ip)| format!("http://{ip}:{port} ({name})")).collect()
}

/// The port of a listen address such as "0.0.0.0:8000" (8000 if there is none).
pub fn listen_port(listen: &str) -> u16 {
    listen.rsplit(':').next().and_then(|p| p.trim().parse().ok()).unwrap_or(8000)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn loopback_is_dropped() {
        let v = keep_reachable(vec![
            ("wlan0".into(), Ipv4Addr::new(192, 168, 1, 20)),
            ("lo".into(), Ipv4Addr::LOCALHOST),
            ("ap0".into(), Ipv4Addr::new(10, 0, 0, 1)),
            ("wlan0".into(), Ipv4Addr::new(192, 168, 1, 20)),
            ("x".into(), Ipv4Addr::UNSPECIFIED),
        ]);
        assert_eq!(v, vec![("ap0".into(), Ipv4Addr::new(10, 0, 0, 1)), ("wlan0".into(), Ipv4Addr::new(192, 168, 1, 20))]);
    }

    #[test]
    fn lists_this_machine_without_loopback() {
        // Whatever this machine has: never loopback, and the call does not fail.
        assert!(ipv4_addresses().iter().all(|(_, ip)| !ip.is_loopback()));
    }

    #[test]
    fn port_from_listen_address() {
        assert_eq!(listen_port("0.0.0.0:8000"), 8000);
        assert_eq!(listen_port("[::]:8080"), 8080);
        assert_eq!(listen_port("nonsense"), 8000);
    }

    #[test]
    fn every_kind_of_address() {
        let a = |n: &str, ip: [u8; 4]| (n.to_string(), Ipv4Addr::from(ip));
        let v = keep_reachable(vec![
            a("wlan0", [192, 168, 43, 17]),   // Wi-Fi
            a("ap0", [192, 168, 43, 1]),      // the phone's own hotspot
            a("rndis0", [192, 168, 42, 129]), // USB tethering
            a("rmnet_data0", [100, 64, 3, 9]), // mobile data (carrier NAT)
            a("p2p0", [192, 168, 49, 1]),     // Wi-Fi Direct
            a("eth0", [169, 254, 7, 7]),      // link-local, no DHCP on a cable
            a("lo", [127, 0, 0, 1]),
            a("lo", [127, 1, 2, 3]),          // all of 127/8 is loopback
            a("dummy0", [0, 0, 0, 0]),
            a("wlan0", [192, 168, 43, 17]),   // listed twice
        ]);
        let names: Vec<&str> = v.iter().map(|(n, _)| n.as_str()).collect();
        // Sorted by name, no loopback, nothing unspecified, no duplicates; link-local is
        // kept (it reaches a laptop on the same cable).
        assert_eq!(names, vec!["ap0", "eth0", "p2p0", "rmnet_data0", "rndis0", "wlan0"]);
        // Two addresses on one interface are both listed.
        let v = keep_reachable(vec![a("wlan0", [10, 0, 0, 2]), a("wlan0", [10, 0, 0, 1])]);
        assert_eq!(v.len(), 2);
        assert_eq!(v[0].1, Ipv4Addr::new(10, 0, 0, 1));
    }

    #[test]
    fn no_network() {
        // Aeroplane mode: only loopback; the screen then says "no network".
        assert!(keep_reachable(vec![("lo".into(), Ipv4Addr::LOCALHOST)]).is_empty());
        assert!(keep_reachable(vec![]).is_empty());
        assert!(urls(8000, &[]).is_empty());
    }

    #[test]
    fn urls_for_the_screen() {
        let v = urls(8000, &[("wlan0".into(), Ipv4Addr::new(192, 168, 1, 20)), ("ap0".into(), Ipv4Addr::new(10, 0, 0, 1))]);
        assert_eq!(v, vec!["http://192.168.1.20:8000 (wlan0)", "http://10.0.0.1:8000 (ap0)"]);
        // IPv6 is not listed: the addresses are IPv4 by type, and this machine's (which may
        // have IPv6 and link-local ones) all format as dotted quads.
        for u in website_urls(8000) {
            assert!(u.starts_with("http://") && !u.contains('['), "{u}");
        }
    }

    #[test]
    fn ports_from_every_kind_of_listen_address() {
        assert_eq!(listen_port("8080"), 8080);
        assert_eq!(listen_port(" 0.0.0.0 : 8081 "), 8081);
        assert_eq!(listen_port("0.0.0.0:"), 8000);
        assert_eq!(listen_port("0.0.0.0:65536"), 8000);
        assert_eq!(listen_port("0.0.0.0:-1"), 8000);
        assert_eq!(listen_port("[::1]"), 8000);
        assert_eq!(listen_port("::"), 8000);
        assert_eq!(listen_port(""), 8000);
    }
}
