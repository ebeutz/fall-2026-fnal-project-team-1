//! The configuration the real stack is run with: the repo's `config/robocar.toml` as
//! shipped, changed in as few places as a simulated car needs, each change by editing the
//! one line it concerns so that everything else (comments included) stays what the car
//! gets. Every change is listed, and the list goes into the run's log.

use crate::scenario::{pin_devices, Device};
use std::path::Path;

/// One difference from the shipped configuration.
#[derive(Debug, Clone, PartialEq)]
pub struct Override {
    pub what: String,
    pub why: String,
}

/// The configuration text being changed, and what was changed in it.
#[derive(Debug, Clone)]
pub struct StackConfig {
    pub text: String,
    pub overrides: Vec<Override>,
}

fn section_of(line: &str) -> Option<&str> {
    let l = line.trim();
    (l.starts_with('[') && !l.starts_with("[[")).then(|| l.trim_start_matches('[').split(']').next().unwrap_or("").trim())
}

impl StackConfig {
    pub fn new(shipped: &str) -> StackConfig {
        StackConfig { text: shipped.to_string(), overrides: Vec::new() }
    }

    fn note(&mut self, what: String, why: &str) {
        self.overrides.push(Override { what, why: why.to_string() });
    }

    /// Give `[nodes.<node>.params] <key>` a new value. The parameter must be in the file
    /// (the shipped file lists every parameter): a misspelt name is an error, not a new
    /// parameter the node then refuses.
    pub fn set_param(&mut self, node: &str, key: &str, value: &toml::Value, why: &str) -> Result<(), String> {
        let section = format!("nodes.{node}.params");
        let mut inside = false;
        let mut out = Vec::new();
        let mut old = None;
        for line in self.text.lines() {
            if let Some(s) = section_of(line) {
                inside = s == section;
            }
            let is_key = inside && old.is_none() && line.split_once('=').is_some_and(|(k, _)| k.trim() == key);
            if is_key {
                let was = line.split_once('=').map(|(_, v)| v.split(" #").next().unwrap_or(v).trim().to_string()).unwrap_or_default();
                old = Some(was);
                out.push(format!("{key} = {value}"));
            } else {
                out.push(line.to_string());
            }
        }
        let Some(old) = old else {
            return Err(format!("[{section}] has no parameter `{key}` to change"));
        };
        self.text = out.join("\n") + "\n";
        if old != value.to_string() {
            self.note(format!("[{section}] {key} = {value} (shipped: {old})"), why);
        }
        Ok(())
    }

    /// Add a line right under the `[nodes.<node>]` heading.
    fn node_line(&mut self, node: &str, line: &str) -> Result<(), String> {
        let section = format!("nodes.{node}");
        let mut found = false;
        let mut out = Vec::new();
        for l in self.text.lines() {
            out.push(l.to_string());
            if !found && section_of(l) == Some(section.as_str()) {
                found = true;
                out.push(line.to_string());
            }
        }
        if !found {
            return Err(format!("the configuration has no [{section}]"));
        }
        self.text = out.join("\n") + "\n";
        Ok(())
    }

    /// Do not start a node.
    pub fn disable(&mut self, node: &str, why: &str) -> Result<(), String> {
        self.node_line(node, "enabled = false")?;
        self.note(format!("[nodes.{node}] enabled = false"), why);
        Ok(())
    }

    /// Give one of a node's topics another name.
    pub fn remap(&mut self, node: &str, from: &str, to: &str, why: &str) -> Result<(), String> {
        let parsed: toml::Table = toml::from_str(&self.text).map_err(|e| e.to_string())?;
        if parsed.get("nodes").and_then(|n| n.get(node)).and_then(|n| n.get("remap")).is_some() {
            return Err(format!("[nodes.{node}] already remaps topics; adding to that is not supported"));
        }
        self.node_line(node, &format!("remap = {{ {from} = {} }}", toml::Value::String(to.to_string())))?;
        self.note(format!("[nodes.{node}] remap {from} -> {to}"), why);
        Ok(())
    }

    /// Pin the three serial devices to the emulated ones.
    pub fn pin(&mut self, devices: &[(Device, &Path)]) -> Result<(), String> {
        self.text = pin_devices(&self.text, devices)?;
        for (d, p) in devices {
            self.note(format!("[devices.{}] path = \"{}\"", d.role(), p.display()), "the device is emulated on a pty");
        }
        Ok(())
    }

    /// The differences, one a line, for the run's log.
    pub fn report(&self) -> String {
        let mut s = String::new();
        for o in &self.overrides {
            s.push_str(&format!("{}    # {}\n", o.what, o.why));
        }
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use robocar_hw::config::RobocarConfig;

    const SHIPPED: &str = include_str!("../../../config/robocar.toml");

    fn param<'a>(cfg: &'a RobocarConfig, node: &str, key: &str) -> &'a toml::Value {
        cfg.nodes[node]["params"].get(key).unwrap()
    }

    #[test]
    fn a_parameter_is_changed_on_its_own_line_and_nothing_else_moves() {
        let mut c = StackConfig::new(SHIPPED);
        c.set_param("joy", "device", &toml::Value::String("/run/sim/js0".into()), "the controller is emulated").unwrap();
        c.set_param("audio", "listen", &toml::Value::String("127.0.0.1:18431".into()), "a port of its own").unwrap();
        c.set_param("safety", "decel", &toml::Value::Float(1.5), "tried").unwrap();
        let cfg = RobocarConfig::parse(&c.text).unwrap();
        assert_eq!(param(&cfg, "joy", "device").as_str(), Some("/run/sim/js0"));
        assert_eq!(param(&cfg, "audio", "listen").as_str(), Some("127.0.0.1:18431"));
        assert_eq!(param(&cfg, "safety", "decel").as_float(), Some(1.5));
        // The navigator's `decel` is another parameter of the same name: untouched.
        let shipped = RobocarConfig::parse(SHIPPED).unwrap();
        assert_eq!(param(&cfg, "navigator", "decel"), param(&shipped, "navigator", "decel"));
        let changed: Vec<(&str, &str)> = SHIPPED.lines().zip(c.text.lines()).filter(|(a, b)| a != b).collect();
        assert_eq!(changed.len(), 3, "{changed:?}");
        assert_eq!(SHIPPED.lines().count(), c.text.lines().count());
        assert_eq!(c.overrides.len(), 3);
        assert!(c.report().contains("[nodes.safety.params] decel = 1.5 (shipped: 1.0)    # tried"), "{}", c.report());
        // The shipped value again is no difference; a name the file does not have is an error.
        c.set_param("safety", "stop_distance", &toml::Value::Float(0.35), "same").unwrap();
        assert_eq!(c.overrides.len(), 3);
        assert!(c.set_param("safety", "deccel", &toml::Value::Float(1.0), "typo").is_err());
        assert!(c.set_param("nobody", "decel", &toml::Value::Float(1.0), "no such node").is_err());
    }

    #[test]
    fn nodes_are_switched_off_and_topics_renamed_under_their_heading() {
        let mut c = StackConfig::new(SHIPPED);
        c.disable("oakd", "the camera is simulated").unwrap();
        c.remap("detector", "detections", "detections/vision", "the simulator stands in for the model").unwrap();
        c.pin(&[(Device::Vesc, Path::new("/run/sim/dev/vesc"))]).unwrap();
        let cfg = RobocarConfig::parse(&c.text).unwrap();
        assert_eq!(cfg.nodes["oakd"].get("enabled").and_then(|v| v.as_bool()), Some(false));
        assert_eq!(cfg.nodes["oakd"]["executable"].as_str(), Some("robocar-oakd"));
        assert_eq!(cfg.nodes["detector"]["remap"]["detections"].as_str(), Some("detections/vision"));
        assert_eq!(param(&cfg, "detector", "conf").as_float(), Some(0.35));
        assert_eq!(cfg.nodes["vesc"].get("enabled"), None);
        assert!(c.remap("teleop", "joy", "joy2", "it has a remap already").is_err());
        assert!(c.disable("nobody", "no such node").is_err());
        assert_eq!(c.overrides.len(), 3);
    }
}
