//! `robocar-ports`: find the robocar's devices and report or configure their ports.

mod probe;
mod udev;

use anyhow::{bail, Context, Result};
use clap::{Parser, Subcommand};
use robocar_hw::config::{DeviceKind, DeviceRule, RobocarConfig};
use robocar_hw::discovery::{self, describe_rule, Resolution, SysRoots};
use std::collections::BTreeMap;
use std::path::PathBuf;
use std::time::{Duration, Instant};

#[derive(Parser)]
#[command(version, about = "Find the robocar's devices (VESC, lidar, GPS, joystick, OAK-D) by USB identity")]
struct Cli {
    /// Config file with [devices.*] rules (default: $ROBOCAR_CONFIG or /etc/robocar/robocar.toml).
    #[arg(long, global = true)]
    config: Option<PathBuf>,
    /// Use only the built-in rules (ignore any config file).
    #[arg(long, global = true)]
    no_config: bool,
    /// sysfs mount point (for testing).
    #[arg(long, global = true, default_value = "/sys", hide = true)]
    sys: PathBuf,
    /// devtmpfs mount point (for testing).
    #[arg(long, global = true, default_value = "/dev", hide = true)]
    dev: PathBuf,
    #[command(subcommand)]
    cmd: Option<Cmd>,
}

#[derive(Subcommand)]
enum Cmd {
    /// Show every role, the device found for it, and all USB serial ports and joysticks (default).
    List,
    /// Print the device path for one role (exit status 1 if not found).
    Resolve { role: String },
    /// Print `ROBOCAR_PORT_<ROLE>=<path>` lines for the roles that were found (for shell scripts).
    Env,
    /// Print udev rules for the host: /dev/robocar/<role> symlinks and permissions.
    UdevRules,
    /// Open devices and check that they speak the expected protocol.
    Probe {
        /// Roles to probe (default: all serial roles and the joystick).
        roles: Vec<String>,
    },
    /// Wait until the given roles are present (default: vesc lidar gps).
    Wait {
        roles: Vec<String>,
        /// Give up after this many seconds.
        #[arg(long, default_value_t = 30)]
        timeout: u64,
    },
    /// Print joystick events as they arrive, to find axis and button numbers.
    JoyTest {
        /// Joystick device (default: the `joystick` role).
        device: Option<PathBuf>,
    },
}

fn main() -> Result<()> {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("warn")).init();
    let cli = Cli::parse();
    let roots = SysRoots { sys: cli.sys.clone(), dev: cli.dev.clone() };
    let cfg = if cli.no_config {
        RobocarConfig::default()
    } else if let Some(p) = &cli.config {
        RobocarConfig::load(p).map_err(anyhow::Error::msg)?
    } else {
        RobocarConfig::load_default().map_err(anyhow::Error::msg)?
    };
    let rules = cfg.device_rules();

    match cli.cmd.unwrap_or(Cmd::List) {
        Cmd::List => list(&rules, &roots),
        Cmd::Resolve { role } => {
            let rule = rule_for(&rules, &role)?;
            match discovery::resolve(rule, &roots) {
                Resolution::Found(p) => println!("{}", p.display()),
                Resolution::Ambiguous(v) => {
                    eprintln!("warning: {role}: several devices match; printing the first");
                    println!("{}", v[0].display());
                }
                Resolution::NotFound => {
                    eprintln!("{role}: not found ({})", describe_rule(rule));
                    std::process::exit(1);
                }
            }
            Ok(())
        }
        Cmd::Env => {
            for (role, rule) in &rules {
                if let Some(p) = discovery::resolve(rule, &roots).first(role) {
                    println!("ROBOCAR_PORT_{}={}", role.to_uppercase(), p.display());
                }
            }
            Ok(())
        }
        Cmd::UdevRules => {
            print!("{}", udev::rules(&rules));
            Ok(())
        }
        Cmd::Probe { roles } => {
            let roles = if roles.is_empty() {
                rules
                    .iter()
                    .filter(|(_, r)| r.kind != DeviceKind::Usb)
                    .map(|(k, _)| k.clone())
                    .collect()
            } else {
                roles
            };
            let mut failed = false;
            for role in roles {
                let rule = rule_for(&rules, &role)?;
                let result = match discovery::resolve(rule, &roots).first(&role) {
                    None => Err(format!("not found ({})", describe_rule(rule))),
                    Some(path) => probe::probe(&role, rule, &path).map(|msg| format!("{}: {msg}", path.display())),
                };
                match result {
                    Ok(msg) => println!("ok    {role:<9} {msg}"),
                    Err(msg) => {
                        failed = true;
                        println!("FAIL  {role:<9} {msg}");
                    }
                }
            }
            if failed {
                std::process::exit(1);
            }
            Ok(())
        }
        Cmd::Wait { roles, timeout } => {
            let roles = if roles.is_empty() {
                vec!["vesc".into(), "lidar".into(), "gps".into()]
            } else {
                roles
            };
            let deadline = Instant::now() + Duration::from_secs(timeout);
            loop {
                let missing: Vec<&String> = roles
                    .iter()
                    .filter(|r| {
                        rules
                            .get(r.as_str())
                            .map(|rule| discovery::resolve(rule, &roots) == Resolution::NotFound)
                            .unwrap_or(true)
                    })
                    .collect();
                if missing.is_empty() {
                    return Ok(());
                }
                if Instant::now() >= deadline {
                    bail!("still missing after {timeout}s: {missing:?}");
                }
                std::thread::sleep(Duration::from_millis(500));
            }
        }
        Cmd::JoyTest { device } => {
            let path = match device {
                Some(p) => p,
                None => discovery::resolve(rule_for(&rules, "joystick")?, &roots)
                    .first("joystick")
                    .context("no joystick found (is the controller connected over Bluetooth?)")?,
            };
            probe::joy_test(&path)
        }
    }
}

fn rule_for<'a>(rules: &'a BTreeMap<String, DeviceRule>, role: &str) -> Result<&'a DeviceRule> {
    rules.get(role).with_context(|| {
        format!(
            "unknown role '{role}' (known: {})",
            rules.keys().cloned().collect::<Vec<_>>().join(", ")
        )
    })
}

fn list(rules: &BTreeMap<String, DeviceRule>, roots: &SysRoots) -> Result<()> {
    println!("ROLES");
    for (role, rule) in rules {
        let (status, path) = match discovery::resolve(rule, roots) {
            Resolution::Found(p) => ("found", p.display().to_string()),
            Resolution::Ambiguous(v) => (
                "AMBIGUOUS",
                v.iter().map(|p| p.display().to_string()).collect::<Vec<_>>().join(" "),
            ),
            Resolution::NotFound => ("missing", "-".into()),
        };
        println!("  {role:<9} {status:<9} {path:<22} [{}]", describe_rule(rule));
    }

    println!("\nUSB SERIAL PORTS");
    let ttys = discovery::scan_ttys(roots);
    if ttys.is_empty() {
        println!("  (none)");
    }
    for t in &ttys {
        let roles: Vec<&str> = rules
            .iter()
            .filter(|(_, r)| r.kind == DeviceKind::Tty && discovery::tty_matches(r, t))
            .map(|(k, _)| k.as_str())
            .collect();
        let (id, product) = match &t.usb {
            Some(u) => (
                format!(
                    "{:04x}:{:04x} serial={} if={}",
                    u.vid,
                    u.pid,
                    u.serial.as_deref().unwrap_or("-"),
                    t.interface.map(|i| i.to_string()).unwrap_or("-".into())
                ),
                u.product.clone().unwrap_or_default(),
            ),
            None => ("(not USB)".into(), String::new()),
        };
        println!(
            "  {:<13} {:<38} {:<10} {}",
            t.dev_path.display(),
            id,
            if roles.is_empty() { "-".to_string() } else { roles.join(",") },
            product
        );
        if let Some(b) = &t.by_id {
            println!("  {:<13} by-id: {}", "", b.display());
        }
    }

    println!("\nJOYSTICKS");
    let js = discovery::scan_joysticks(roots);
    if js.is_empty() {
        println!("  (none: a Bluetooth controller shows up here only while it is connected)");
    }
    for j in &js {
        let bus = match j.bustype {
            Some(0x0003) => "usb",
            Some(0x0005) => "bluetooth",
            _ => "?",
        };
        println!("  {:<18} {:<10} {}", j.dev_path.display(), bus, j.device_name);
    }

    if let Some(oak) = rules.get("oakd") {
        println!("\nOAK-D");
        let devs: Vec<_> = discovery::scan_usb(roots)
            .into_iter()
            .filter(|u| Some(u.vid) == oak.vid_u16())
            .collect();
        if devs.is_empty() {
            println!("  (none)");
        }
        for u in devs {
            let state = match u.pid {
                0x2485 => "not booted (depthai boots it on open)",
                0xf63b => "booted (in use, or left booted by a previous process)",
                0xf63c => "bootloader",
                _ => "unknown state",
            };
            let speed = match u.speed_mbps {
                Some(s) if s >= 5000 => format!("USB3 {s} Mb/s"),
                Some(s) => format!("USB2 {s} Mb/s"),
                None => "?".into(),
            };
            println!(
                "  {} {:04x}:{:04x} {state}; {speed}; asks for {}",
                u.dev_node(roots).map(|p| p.display().to_string()).unwrap_or_default(),
                u.vid,
                u.pid,
                u.max_power.as_deref().unwrap_or("?")
            );
        }
    }
    Ok(())
}
