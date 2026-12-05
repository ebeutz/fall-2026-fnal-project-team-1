//! Device discovery through sysfs.
//!
//! Nothing here needs libudev or udevd, so it works the same on the host and inside a
//! container (sysfs is always mounted, even where `/run/udev` is not). Serial ports are
//! identified by the USB device that owns them, so `ttyUSB0` and `ttyUSB3` are the same
//! lidar as long as it is the same CP2102.

use crate::config::{DeviceKind, DeviceRule};
use std::fs;
use std::path::{Path, PathBuf};

/// Where sysfs and devtmpfs are mounted. Tests point these at a fake tree.
#[derive(Debug, Clone)]
pub struct SysRoots {
    pub sys: PathBuf,
    pub dev: PathBuf,
}

impl Default for SysRoots {
    fn default() -> Self {
        Self {
            sys: PathBuf::from("/sys"),
            dev: PathBuf::from("/dev"),
        }
    }
}

/// Identity of a USB device (the `usb_device` node in sysfs, e.g. `1-1.2`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct UsbInfo {
    pub vid: u16,
    pub pid: u16,
    pub serial: Option<String>,
    pub manufacturer: Option<String>,
    pub product: Option<String>,
    /// Kernel name of the USB device: bus-port path such as `1-1.2`.
    pub bus_path: String,
    pub busnum: Option<u32>,
    pub devnum: Option<u32>,
    /// Link speed in Mbit/s (`480` = USB 2 high speed, `5000` = USB 3).
    pub speed_mbps: Option<u32>,
    /// Power the device asked for, e.g. `"500mA"`.
    pub max_power: Option<String>,
}

impl UsbInfo {
    /// `/dev/bus/usb/BBB/DDD` node for this device.
    pub fn dev_node(&self, roots: &SysRoots) -> Option<PathBuf> {
        Some(
            roots
                .dev
                .join(format!("bus/usb/{:03}/{:03}", self.busnum?, self.devnum?)),
        )
    }
}

/// A serial port and the USB device behind it.
#[derive(Debug, Clone, PartialEq)]
pub struct TtyDevice {
    /// Kernel name, e.g. `ttyUSB0`.
    pub name: String,
    /// Device node, e.g. `/dev/ttyUSB0`.
    pub dev_path: PathBuf,
    pub usb: Option<UsbInfo>,
    /// USB interface number (`bInterfaceNumber`).
    pub interface: Option<u8>,
    /// Kernel driver bound to the interface (`cp210x`, `cdc_acm`, ...).
    pub driver: Option<String>,
    /// Matching `/dev/serial/by-id/...` link, if udev created one.
    pub by_id: Option<PathBuf>,
}

/// A Linux joystick device.
#[derive(Debug, Clone, PartialEq)]
pub struct JoystickDevice {
    /// Kernel name, e.g. `js0`.
    pub name: String,
    /// Device node, e.g. `/dev/input/js0`.
    pub dev_path: PathBuf,
    /// Name reported by the driver, e.g. `Xbox Wireless Controller`.
    pub device_name: String,
    /// Bus type from `id/bustype` (`0x0003` USB, `0x0005` Bluetooth).
    pub bustype: Option<u16>,
    pub vid: Option<u16>,
    pub pid: Option<u16>,
}

fn read_trim(p: &Path) -> Option<String> {
    fs::read_to_string(p)
        .ok()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
}

fn read_hex(p: &Path) -> Option<u16> {
    read_trim(p).and_then(|s| u16::from_str_radix(&s, 16).ok())
}

fn read_usb_info(dir: &Path) -> Option<UsbInfo> {
    Some(UsbInfo {
        vid: read_hex(&dir.join("idVendor"))?,
        pid: read_hex(&dir.join("idProduct"))?,
        serial: read_trim(&dir.join("serial")),
        manufacturer: read_trim(&dir.join("manufacturer")),
        product: read_trim(&dir.join("product")),
        bus_path: dir.file_name()?.to_string_lossy().into_owned(),
        busnum: read_trim(&dir.join("busnum")).and_then(|s| s.parse().ok()),
        devnum: read_trim(&dir.join("devnum")).and_then(|s| s.parse().ok()),
        speed_mbps: read_trim(&dir.join("speed")).and_then(|s| s.parse::<f64>().ok().map(|v| v as u32)),
        max_power: read_trim(&dir.join("bMaxPower")),
    })
}

/// Map of canonical device node -> `/dev/serial/by-id` link.
fn by_id_links(roots: &SysRoots) -> Vec<(PathBuf, PathBuf)> {
    let dir = roots.dev.join("serial/by-id");
    let Ok(entries) = fs::read_dir(&dir) else {
        return Vec::new();
    };
    entries
        .filter_map(|e| e.ok())
        .filter_map(|e| {
            let link = e.path();
            let target = fs::read_link(&link).ok()?;
            let name = target.file_name()?.to_owned();
            Some((roots.dev.join(name), link))
        })
        .collect()
}

/// All USB serial ports (`ttyUSB*`, `ttyACM*`).
pub fn scan_ttys(roots: &SysRoots) -> Vec<TtyDevice> {
    let links = by_id_links(roots);
    let Ok(entries) = fs::read_dir(roots.sys.join("class/tty")) else {
        return Vec::new();
    };
    let mut out: Vec<TtyDevice> = entries
        .filter_map(|e| e.ok())
        .filter_map(|e| {
            let name = e.file_name().to_string_lossy().into_owned();
            if !(name.starts_with("ttyUSB") || name.starts_with("ttyACM")) {
                return None;
            }
            let device = fs::canonicalize(e.path().join("device")).ok()?;
            let sys = fs::canonicalize(&roots.sys).unwrap_or_else(|_| roots.sys.clone());
            let mut interface = None;
            let mut driver = None;
            let mut usb = None;
            for dir in device.ancestors() {
                if dir == sys || !dir.starts_with(&sys) {
                    break;
                }
                if interface.is_none() {
                    if let Some(n) = read_trim(&dir.join("bInterfaceNumber")) {
                        interface = u8::from_str_radix(&n, 16).ok();
                        driver = fs::read_link(dir.join("driver"))
                            .ok()
                            .and_then(|d| d.file_name().map(|n| n.to_string_lossy().into_owned()));
                    }
                }
                if dir.join("idVendor").exists() {
                    usb = read_usb_info(dir);
                    break;
                }
            }
            let dev_path = roots.dev.join(&name);
            let by_id = links
                .iter()
                .find(|(t, _)| *t == dev_path)
                .map(|(_, l)| l.clone());
            Some(TtyDevice {
                name,
                dev_path,
                usb,
                interface,
                driver,
                by_id,
            })
        })
        .collect();
    out.sort_by_key(|d| natural_key(&d.name));
    out
}

fn natural_key(name: &str) -> (String, u32) {
    let digits = name.trim_start_matches(|c: char| !c.is_ascii_digit());
    let prefix = &name[..name.len() - digits.len()];
    (prefix.to_string(), digits.parse().unwrap_or(u32::MAX))
}

/// All joysticks (`/dev/input/js*`).
pub fn scan_joysticks(roots: &SysRoots) -> Vec<JoystickDevice> {
    let Ok(entries) = fs::read_dir(roots.sys.join("class/input")) else {
        return Vec::new();
    };
    let mut out: Vec<JoystickDevice> = entries
        .filter_map(|e| e.ok())
        .filter_map(|e| {
            let name = e.file_name().to_string_lossy().into_owned();
            if !name.starts_with("js") {
                return None;
            }
            // js0/device -> the parent inputN node that carries name and id/.
            let input = fs::canonicalize(e.path().join("device")).ok()?;
            Some(JoystickDevice {
                dev_path: roots.dev.join("input").join(&name),
                name,
                device_name: read_trim(&input.join("name")).unwrap_or_default(),
                bustype: read_hex(&input.join("id/bustype")),
                vid: read_hex(&input.join("id/vendor")),
                pid: read_hex(&input.join("id/product")),
            })
        })
        .collect();
    out.sort_by_key(|d| natural_key(&d.name));
    out
}

/// All USB devices (not interfaces, not root hubs).
pub fn scan_usb(roots: &SysRoots) -> Vec<UsbInfo> {
    let Ok(entries) = fs::read_dir(roots.sys.join("bus/usb/devices")) else {
        return Vec::new();
    };
    let mut out: Vec<UsbInfo> = entries
        .filter_map(|e| e.ok())
        .filter(|e| {
            let n = e.file_name();
            let n = n.to_string_lossy();
            !n.contains(':') && !n.starts_with("usb")
        })
        .filter_map(|e| read_usb_info(&fs::canonicalize(e.path()).ok()?))
        .collect();
    out.sort_by(|a, b| a.bus_path.cmp(&b.bus_path));
    out
}

fn name_matches(rule: &DeviceRule, names: &[Option<&str>]) -> bool {
    if rule.name_contains.is_empty() {
        return true;
    }
    rule.name_contains.iter().any(|needle| {
        let needle = needle.to_lowercase();
        names
            .iter()
            .flatten()
            .any(|n| n.to_lowercase().contains(&needle))
    })
}

fn usb_matches(rule: &DeviceRule, usb: &UsbInfo) -> bool {
    if let Some(vid) = rule.vid_u16() {
        if usb.vid != vid {
            return false;
        }
    }
    let pids = rule.pids_u16();
    if !pids.is_empty() && !pids.contains(&usb.pid) {
        return false;
    }
    if let Some(serial) = &rule.serial {
        if usb.serial.as_deref() != Some(serial.as_str()) {
            return false;
        }
    }
    name_matches(rule, &[usb.product.as_deref(), usb.manufacturer.as_deref()])
}

pub fn tty_matches(rule: &DeviceRule, tty: &TtyDevice) -> bool {
    let Some(usb) = &tty.usb else {
        return false;
    };
    if let Some(iface) = rule.interface {
        if tty.interface != Some(iface) {
            return false;
        }
    }
    usb_matches(rule, usb)
}

pub fn joystick_matches(rule: &DeviceRule, js: &JoystickDevice) -> bool {
    if let (Some(vid), Some(jv)) = (rule.vid_u16(), js.vid) {
        if vid != jv {
            return false;
        }
    }
    name_matches(rule, &[Some(js.device_name.as_str())])
}

/// Outcome of looking up a role.
#[derive(Debug, Clone, PartialEq)]
pub enum Resolution {
    /// Exactly one device matched (or the rule names an explicit path).
    Found(PathBuf),
    /// Several devices matched; listed in kernel-name order.
    Ambiguous(Vec<PathBuf>),
    NotFound,
}

impl Resolution {
    /// The single match, or the first of several (with a warning logged).
    pub fn first(self, role: &str) -> Option<PathBuf> {
        match self {
            Resolution::Found(p) => Some(p),
            Resolution::Ambiguous(v) => {
                log::warn!(
                    "{role}: {} devices match ({}); using the first. Add `serial` or `interface` \
                     to [devices.{role}] in robocar.toml to pick one.",
                    v.len(),
                    v.iter().map(|p| p.display().to_string()).collect::<Vec<_>>().join(", ")
                );
                v.into_iter().next()
            }
            Resolution::NotFound => None,
        }
    }
}

fn to_resolution(mut v: Vec<PathBuf>) -> Resolution {
    match v.len() {
        0 => Resolution::NotFound,
        1 => Resolution::Found(v.remove(0)),
        _ => Resolution::Ambiguous(v),
    }
}

/// Find the device node for a rule.
pub fn resolve(rule: &DeviceRule, roots: &SysRoots) -> Resolution {
    if let Some(p) = &rule.path {
        return Resolution::Found(p.clone());
    }
    match rule.kind {
        DeviceKind::Tty => to_resolution(
            scan_ttys(roots)
                .into_iter()
                .filter(|t| tty_matches(rule, t))
                .map(|t| t.dev_path)
                .collect(),
        ),
        DeviceKind::Joystick => to_resolution(
            scan_joysticks(roots)
                .into_iter()
                .filter(|j| joystick_matches(rule, j))
                .map(|j| j.dev_path)
                .collect(),
        ),
        DeviceKind::Usb => to_resolution(
            scan_usb(roots)
                .into_iter()
                .filter(|u| usb_matches(rule, u))
                .filter_map(|u| u.dev_node(roots))
                .collect(),
        ),
    }
}

/// Resolve a node's `port` parameter: `auto` (or empty) means discover the device for
/// `role` using the rules in the config file; anything else is used as a path.
pub fn resolve_port_param(param: &str, role: &str) -> Result<PathBuf, String> {
    let param = param.trim();
    if !(param.is_empty() || param == "auto") {
        return Ok(PathBuf::from(param));
    }
    let cfg = crate::config::RobocarConfig::load_default()?;
    let rule = cfg
        .rule(role)
        .ok_or_else(|| format!("no device rule for role '{role}'"))?;
    resolve(&rule, &SysRoots::default())
        .first(role)
        .ok_or_else(|| format!("no device found for role '{role}' ({})", describe_rule(&rule)))
}

/// One-line description of a rule, for messages.
pub fn describe_rule(rule: &DeviceRule) -> String {
    let mut parts = Vec::new();
    if let Some(p) = &rule.path {
        return format!("path {}", p.display());
    }
    if let Some(v) = &rule.vid {
        if rule.pid.is_empty() {
            parts.push(format!("usb {v}:*"));
        } else {
            parts.push(format!("usb {v}:{}", rule.pid.join("|")));
        }
    }
    if let Some(s) = &rule.serial {
        parts.push(format!("serial {s}"));
    }
    if let Some(i) = rule.interface {
        parts.push(format!("interface {i}"));
    }
    if !rule.name_contains.is_empty() {
        parts.push(format!("name ~ {}", rule.name_contains.join("|")));
    }
    if parts.is_empty() {
        "any".into()
    } else {
        parts.join(", ")
    }
}

#[cfg(test)]
pub(crate) mod fake {
    //! A miniature sysfs/devtmpfs laid out like the Pi's.
    use super::SysRoots;
    use std::fs;
    use std::os::unix::fs::symlink;
    use std::path::Path;

    pub fn write(p: &Path, s: &str) {
        fs::create_dir_all(p.parent().unwrap()).unwrap();
        fs::write(p, format!("{s}\n")).unwrap();
    }

    pub struct UsbDev<'a> {
        pub path: &'a str,
        pub vid: &'a str,
        pub pid: &'a str,
        pub serial: Option<&'a str>,
        pub product: &'a str,
        pub busnum: u32,
        pub devnum: u32,
    }

    pub fn usb_device(root: &Path, d: &UsbDev) -> std::path::PathBuf {
        let dir = root.join("sys/devices/platform/usb").join(d.path);
        write(&dir.join("idVendor"), d.vid);
        write(&dir.join("idProduct"), d.pid);
        write(&dir.join("product"), d.product);
        write(&dir.join("busnum"), &d.busnum.to_string());
        write(&dir.join("devnum"), &d.devnum.to_string());
        write(&dir.join("speed"), "480");
        write(&dir.join("bMaxPower"), "500mA");
        if let Some(s) = d.serial {
            write(&dir.join("serial"), s);
        }
        let link = root.join("sys/bus/usb/devices").join(d.path.rsplit('/').next().unwrap());
        fs::create_dir_all(link.parent().unwrap()).unwrap();
        symlink(&dir, link).unwrap();
        dir
    }

    /// Adds `ttyX` below interface `iface` of `usb_dir`.
    pub fn tty(root: &Path, usb_dir: &Path, iface: u8, tty: &str, usb_serial_layout: bool, by_id: Option<&str>) {
        let name = usb_dir.file_name().unwrap().to_string_lossy().into_owned();
        let iface_dir = usb_dir.join(format!("{name}:1.{iface}"));
        write(&iface_dir.join("bInterfaceNumber"), &format!("{iface:02x}"));
        let dev_dir = if usb_serial_layout {
            iface_dir.join(tty)
        } else {
            iface_dir.clone()
        };
        fs::create_dir_all(&dev_dir).unwrap();
        let class = root.join("sys/class/tty").join(tty);
        fs::create_dir_all(&class).unwrap();
        symlink(&dev_dir, class.join("device")).unwrap();
        write(&root.join("dev").join(tty), "");
        if let Some(id) = by_id {
            let l = root.join("dev/serial/by-id").join(id);
            fs::create_dir_all(l.parent().unwrap()).unwrap();
            symlink(format!("../../{tty}"), l).unwrap();
        }
    }

    pub fn joystick(root: &Path, js: &str, name: &str, bustype: &str) {
        let input = root.join("sys/devices/virtual/bt/input42");
        write(&input.join("name"), name);
        write(&input.join("id/bustype"), bustype);
        write(&input.join("id/vendor"), "045e");
        write(&input.join("id/product"), "0b13");
        let js_dir = input.join(js);
        fs::create_dir_all(&js_dir).unwrap();
        let class = root.join("sys/class/input").join(js);
        fs::create_dir_all(&class).unwrap();
        symlink(&input, class.join("device")).unwrap();
    }

    /// The Pi from HARDWARE.md (as of 2026-12-03).
    pub fn robocar(root: &Path) -> SysRoots {
        let vesc = usb_device(root, &UsbDev { path: "usb3/3-1", vid: "0483", pid: "5740", serial: Some("304"), product: "ChibiOS/RT Virtual COM Port", busnum: 3, devnum: 2 });
        tty(root, &vesc, 0, "ttyACM0", false, Some("usb-STMicroelectronics_ChibiOS_RT_Virtual_COM_Port_304-if00"));
        let lidar = usb_device(root, &UsbDev { path: "usb1/1-1/1-1.2", vid: "10c4", pid: "ea60", serial: Some("0001"), product: "CP2102 USB to UART Bridge Controller", busnum: 1, devnum: 3 });
        tty(root, &lidar, 0, "ttyUSB0", true, Some("usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"));
        // The GNSS receiver (HARDWARE.md): still plugged in, but not used.
        let gps = usb_device(root, &UsbDev { path: "usb1/1-1/1-1.3", vid: "10c4", pid: "ea70", serial: Some("0129F02A"), product: "CP2105 Dual USB to UART Bridge Controller", busnum: 1, devnum: 4 });
        tty(root, &gps, 0, "ttyUSB1", true, Some("usb-Silicon_Labs_CP2105_Dual_USB_to_UART_Bridge_Controller_0129F02A-if00-port0"));
        tty(root, &gps, 1, "ttyUSB2", true, Some("usb-Silicon_Labs_CP2105_Dual_USB_to_UART_Bridge_Controller_0129F02A-if01-port0"));
        usb_device(root, &UsbDev { path: "usb2/2-1", vid: "03e7", pid: "2485", serial: Some("03e72485"), product: "Movidius MyriadX", busnum: 2, devnum: 2 });
        joystick(root, "js0", "Xbox Wireless Controller", "0005");
        SysRoots { sys: root.join("sys"), dev: root.join("dev") }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::builtin_rules;

    #[test]
    fn scans_ttys_with_usb_identity() {
        let tmp = tempfile::tempdir().unwrap();
        let roots = fake::robocar(tmp.path());
        let ttys = scan_ttys(&roots);
        let names: Vec<_> = ttys.iter().map(|t| t.name.as_str()).collect();
        assert_eq!(names, ["ttyACM0", "ttyUSB0", "ttyUSB1", "ttyUSB2"]);
        // The second port of a two-port bridge (the unused GNSS receiver).
        let gps1 = &ttys[3];
        assert_eq!(gps1.interface, Some(1));
        let usb = gps1.usb.as_ref().unwrap();
        assert_eq!((usb.vid, usb.pid), (0x10c4, 0xea70));
        assert_eq!(usb.serial.as_deref(), Some("0129F02A"));
        assert!(gps1.by_id.as_ref().unwrap().ends_with(
            "usb-Silicon_Labs_CP2105_Dual_USB_to_UART_Bridge_Controller_0129F02A-if01-port0"
        ));
        assert_eq!(ttys[0].interface, Some(0)); // cdc_acm layout: device -> interface dir
    }

    #[test]
    fn resolves_every_role() {
        let tmp = tempfile::tempdir().unwrap();
        let roots = fake::robocar(tmp.path());
        let rules = builtin_rules();
        let dev = |p: &str| Resolution::Found(roots.dev.join(p));
        assert_eq!(resolve(&rules["vesc"], &roots), dev("ttyACM0"));
        assert_eq!(resolve(&rules["lidar"], &roots), dev("ttyUSB0"));
        assert_eq!(resolve(&rules["joystick"], &roots), dev("input/js0"));
        assert_eq!(resolve(&rules["oakd"], &roots), dev("bus/usb/002/002"));
    }

    #[test]
    fn renumbered_ports_still_resolve() {
        // Lidar came up as ttyUSB3 instead of ttyUSB0 (HARDWARE.md).
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path();
        let lidar = fake::usb_device(root, &fake::UsbDev { path: "usb1/1-1/1-1.2", vid: "10c4", pid: "ea60", serial: Some("0001"), product: "CP2102", busnum: 1, devnum: 7 });
        fake::tty(root, &lidar, 0, "ttyUSB3", true, None);
        let roots = SysRoots { sys: root.join("sys"), dev: root.join("dev") };
        assert_eq!(
            resolve(&builtin_rules()["lidar"], &roots),
            Resolution::Found(roots.dev.join("ttyUSB3"))
        );
    }

    #[test]
    fn ambiguity_is_reported_and_serial_disambiguates() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path();
        for (i, (path, serial)) in [("usb1/1-1/1-1.2", "0001"), ("usb1/1-1/1-1.4", "0002")].iter().enumerate() {
            let d = fake::usb_device(root, &fake::UsbDev { path, vid: "10c4", pid: "ea60", serial: Some(serial), product: "CP2102", busnum: 1, devnum: 3 + i as u32 });
            fake::tty(root, &d, 0, &format!("ttyUSB{i}"), true, None);
        }
        let roots = SysRoots { sys: root.join("sys"), dev: root.join("dev") };
        let mut rule = builtin_rules()["lidar"].clone();
        assert!(matches!(resolve(&rule, &roots), Resolution::Ambiguous(v) if v.len() == 2));
        rule.serial = Some("0002".into());
        assert_eq!(resolve(&rule, &roots), Resolution::Found(roots.dev.join("ttyUSB1")));
    }

    #[test]
    fn missing_device_and_explicit_path() {
        let tmp = tempfile::tempdir().unwrap();
        let roots = SysRoots { sys: tmp.path().join("sys"), dev: tmp.path().join("dev") };
        let mut rule = builtin_rules()["vesc"].clone();
        assert_eq!(resolve(&rule, &roots), Resolution::NotFound);
        rule.path = Some("/dev/robocar/vesc".into());
        assert_eq!(resolve(&rule, &roots), Resolution::Found("/dev/robocar/vesc".into()));
    }

    #[test]
    fn natural_sort() {
        assert!(natural_key("ttyUSB2") < natural_key("ttyUSB10"));
    }

    #[test]
    fn fuzz_never_panics() {
        // sysfs attributes come from the devices (a USB serial number or product name is
        // whatever the device says, in any bytes): garbage in them must not stop a scan.
        let tmp = tempfile::tempdir().unwrap();
        let roots = fake::robocar(tmp.path());
        let mut files = Vec::new();
        let mut dirs = vec![tmp.path().join("sys/devices")];
        while let Some(dir) = dirs.pop() {
            for e in fs::read_dir(&dir).unwrap().flatten() {
                match e.file_type().unwrap() {
                    t if t.is_dir() => dirs.push(e.path()),
                    t if t.is_file() => files.push(e.path()),
                    _ => {}
                }
            }
        }
        assert!(files.len() > 20);
        let rules = builtin_rules();
        let mut rng = crate::fuzz::XorShift(0x5EED_0007);
        for _ in 0..300 {
            let len = rng.below(12);
            fs::write(&files[rng.below(files.len())], rng.bytes(len, None)).unwrap();
            let (ttys, joysticks, usb) = (scan_ttys(&roots), scan_joysticks(&roots), scan_usb(&roots));
            assert!(ttys.len() <= 4 && joysticks.len() <= 1 && usb.len() <= 4);
            for rule in rules.values() {
                let _ = (resolve(rule, &roots), describe_rule(rule));
            }
        }
        for _ in 0..20_000 {
            let len = rng.below(12);
            let name = String::from_utf8_lossy(&rng.bytes(len, Some(b"tyUSBjs019 \xc3\xa9\xf0\x9f\x9a\x97"))).into_owned();
            let (prefix, _) = natural_key(&name);
            assert!(name.starts_with(&prefix));
        }
    }
}
