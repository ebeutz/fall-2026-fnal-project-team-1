//! Robocar configuration: device identification rules and node settings.
//!
//! The file is TOML (default `/etc/robocar/robocar.toml`, overridable with the
//! `ROBOCAR_CONFIG` environment variable). Rules given in `[devices.<role>]` replace the
//! built-in rule for that role; roles not mentioned keep the built-in rule.

use serde::Deserialize;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

/// Default location of the configuration file inside the container.
pub const DEFAULT_CONFIG_PATH: &str = "/etc/robocar/robocar.toml";
/// Environment variable that overrides [`DEFAULT_CONFIG_PATH`].
pub const CONFIG_ENV: &str = "ROBOCAR_CONFIG";

/// Well-known device roles.
pub mod roles {
    pub const VESC: &str = "vesc";
    pub const LIDAR: &str = "lidar";
    pub const GPS: &str = "gps";
    pub const GPS_RTCM: &str = "gps_rtcm";
    pub const JOYSTICK: &str = "joystick";
    pub const OAKD: &str = "oakd";
}

/// What kind of device node a rule resolves to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Default)]
#[serde(rename_all = "lowercase")]
pub enum DeviceKind {
    /// A serial port (`/dev/ttyUSB*`, `/dev/ttyACM*`).
    #[default]
    Tty,
    /// A Linux joystick (`/dev/input/js*`).
    Joystick,
    /// A raw USB device (`/dev/bus/usb/BBB/DDD`), e.g. the OAK-D camera.
    Usb,
}

/// How to recognise one device.
#[derive(Debug, Clone, Deserialize, Default, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct DeviceRule {
    #[serde(default)]
    pub kind: DeviceKind,
    /// USB vendor ID, hex (e.g. `"0483"`).
    pub vid: Option<String>,
    /// USB product IDs, hex. Any of them matches (the OAK-D changes product ID after boot).
    #[serde(default, deserialize_with = "one_or_many")]
    pub pid: Vec<String>,
    /// USB serial number (`iSerial`), exact match.
    pub serial: Option<String>,
    /// USB interface number, for multi-port adapters such as the CP2105 (0 or 1).
    pub interface: Option<u8>,
    /// Case-insensitive substrings; one must occur in the device's name/product string.
    #[serde(default)]
    pub name_contains: Vec<String>,
    /// Explicit device path. When set, no discovery is done for this role.
    pub path: Option<PathBuf>,
    /// Serial baud rate the device talks at (informational for `robocar-ports probe`).
    pub baud: Option<u32>,
    /// Human description.
    pub description: Option<String>,
}

fn one_or_many<'de, D: serde::Deserializer<'de>>(d: D) -> Result<Vec<String>, D::Error> {
    #[derive(Deserialize)]
    #[serde(untagged)]
    enum OneOrMany {
        One(String),
        Many(Vec<String>),
    }
    Ok(match OneOrMany::deserialize(d)? {
        OneOrMany::One(s) => vec![s],
        OneOrMany::Many(v) => v,
    })
}

impl DeviceRule {
    pub fn vid_u16(&self) -> Option<u16> {
        self.vid.as_deref().and_then(parse_hex_u16)
    }

    pub fn pids_u16(&self) -> Vec<u16> {
        self.pid.iter().filter_map(|p| parse_hex_u16(p)).collect()
    }
}

pub fn parse_hex_u16(s: &str) -> Option<u16> {
    u16::from_str_radix(s.trim().trim_start_matches("0x"), 16).ok()
}

fn tty(vid: &str, pid: &str, interface: Option<u8>, baud: u32, description: &str) -> DeviceRule {
    DeviceRule {
        kind: DeviceKind::Tty,
        vid: Some(vid.into()),
        pid: vec![pid.into()],
        interface,
        baud: Some(baud),
        description: Some(description.into()),
        ..Default::default()
    }
}

/// Built-in rules for the hardware described in `HARDWARE.md`.
pub fn builtin_rules() -> BTreeMap<String, DeviceRule> {
    let mut m = BTreeMap::new();
    m.insert(
        roles::VESC.into(),
        tty("0483", "5740", None, 115_200, "VESC motor controller (STM32 ChibiOS virtual COM port)"),
    );
    m.insert(
        roles::LIDAR.into(),
        tty("10c4", "ea60", None, 230_400, "LD06 lidar behind a CP2102 USB-UART"),
    );
    m.insert(
        roles::GPS.into(),
        tty("10c4", "ea70", Some(1), 460_800, "GNSS, CP2105 port 1 (NMEA only)"),
    );
    m.insert(
        roles::GPS_RTCM.into(),
        tty("10c4", "ea70", Some(0), 460_800, "GNSS, CP2105 port 0 (NMEA + RTCM3)"),
    );
    m.insert(
        roles::JOYSTICK.into(),
        DeviceRule {
            kind: DeviceKind::Joystick,
            name_contains: vec!["xbox".into()],
            description: Some("Xbox Wireless Controller (Bluetooth)".into()),
            ..Default::default()
        },
    );
    m.insert(
        roles::OAKD.into(),
        DeviceRule {
            kind: DeviceKind::Usb,
            vid: Some("03e7".into()),
            // 2485: MyriadX not booted; f63b: booted by depthai; f63c: bootloader.
            pid: vec!["2485".into(), "f63b".into(), "f63c".into()],
            description: Some("Luxonis OAK-D Lite (MyriadX)".into()),
            ..Default::default()
        },
    );
    m
}

/// The whole configuration file.
#[derive(Debug, Clone, Deserialize, Default)]
#[serde(deny_unknown_fields)]
pub struct RobocarConfig {
    /// Device rules keyed by role. Merged over [`builtin_rules`].
    #[serde(default)]
    pub devices: BTreeMap<String, DeviceRule>,
    /// Node definitions for `robocar-bringup`, kept as raw TOML (interpreted there).
    #[serde(default)]
    pub nodes: BTreeMap<String, toml::Table>,
    /// Bringup-wide settings.
    #[serde(default)]
    pub bringup: toml::Table,
}

impl RobocarConfig {
    pub fn parse(text: &str) -> Result<Self, String> {
        toml::from_str(text).map_err(|e| e.to_string())
    }

    pub fn load(path: &Path) -> Result<Self, String> {
        let text = std::fs::read_to_string(path)
            .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        Self::parse(&text).map_err(|e| format!("{}: {e}", path.display()))
    }

    /// Path from `ROBOCAR_CONFIG`, else the default path.
    pub fn default_path() -> PathBuf {
        std::env::var_os(CONFIG_ENV)
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from(DEFAULT_CONFIG_PATH))
    }

    /// Load the default config file; if it does not exist, use built-in rules only.
    pub fn load_default() -> Result<Self, String> {
        let path = Self::default_path();
        if path.exists() {
            Self::load(&path)
        } else {
            Ok(Self::default())
        }
    }

    /// Built-in rules overlaid with the rules from this file.
    pub fn device_rules(&self) -> BTreeMap<String, DeviceRule> {
        let mut rules = builtin_rules();
        for (role, rule) in &self.devices {
            rules.insert(role.clone(), rule.clone());
        }
        rules
    }

    pub fn rule(&self, role: &str) -> Option<DeviceRule> {
        self.device_rules().remove(role)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builtin_rules_cover_hardware() {
        let r = builtin_rules();
        for role in ["vesc", "lidar", "gps", "gps_rtcm", "joystick", "oakd"] {
            assert!(r.contains_key(role), "{role}");
        }
        assert_eq!(r["gps"].interface, Some(1));
        assert_eq!(r["vesc"].vid_u16(), Some(0x0483));
        assert_eq!(r["oakd"].pids_u16(), vec![0x2485, 0xf63b, 0xf63c]);
    }

    #[test]
    fn file_overrides_one_role() {
        let cfg = RobocarConfig::parse(
            r#"
            [devices.lidar]
            path = "/dev/robocar/lidar"

            [devices.gps]
            vid = "10c4"
            pid = ["ea70"]
            serial = "0129F02A"
            interface = 1

            [nodes.lidar]
            executable = "robocar-ld06"
            "#,
        )
        .unwrap();
        let rules = cfg.device_rules();
        assert_eq!(rules["lidar"].path.as_deref(), Some(Path::new("/dev/robocar/lidar")));
        assert_eq!(rules["gps"].serial.as_deref(), Some("0129F02A"));
        assert_eq!(rules["vesc"], builtin_rules()["vesc"]);
        assert!(cfg.nodes.contains_key("lidar"));
    }

    #[test]
    fn rejects_unknown_keys() {
        assert!(RobocarConfig::parse("[devices.vesc]\nvendor = \"0483\"\n").is_err());
    }

    #[test]
    fn fuzz_never_panics() {
        // The shipped file with bytes changed, removed and inserted: a config edited by
        // hand on the car must give an error or a config, never a panic in every node.
        let shipped = include_str!("../../../config/robocar.toml");
        assert!(RobocarConfig::parse(shipped).is_ok());
        let alphabet = b"[]{}=\"'#.,\n -_0123456789abcdefxyzTF\\";
        let mut rng = crate::fuzz::XorShift(0x5EED_0006);
        let mut parsed = 0;
        for _ in 0..1500 {
            let mut text = shipped.as_bytes().to_vec();
            for _ in 0..1 + rng.below(4) {
                let at = rng.below(text.len());
                match rng.below(3) {
                    0 => text[at] = alphabet[rng.below(alphabet.len())],
                    1 => drop(text.remove(at)),
                    _ => text.insert(at, alphabet[rng.below(alphabet.len())]),
                }
            }
            let text = String::from_utf8_lossy(&text);
            if let Ok(cfg) = RobocarConfig::parse(&text) {
                parsed += 1;
                for (role, rule) in cfg.device_rules() {
                    let _ = (rule.vid_u16(), rule.pids_u16(), cfg.rule(&role));
                }
            }
        }
        assert!(parsed > 100, "only {parsed} mutated files parsed");
        for _ in 0..20_000 {
            let len = 1 + rng.below(8);
            let _ = parse_hex_u16(&String::from_utf8_lossy(&rng.bytes(len, Some(b"0x1aAfF9gG +-_\xc3\xa9"))));
        }
        assert_eq!(parse_hex_u16(" 0x10C4 "), Some(0x10c4));
        assert_eq!(parse_hex_u16("10c45"), None);
    }
}
