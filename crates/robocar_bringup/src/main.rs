//! `robocar-bringup`: start the nodes listed in robocar.toml and keep them running.
//!
//! This replaces a Python `ros2 launch` file. Each `[nodes.<name>]` table names an
//! executable and its ROS parameters; every node runs as its own process (so a crash in
//! one driver does not take down the others) and is restarted if it exits.
//! SIGINT/SIGTERM are forwarded to the nodes so they can stop the motor cleanly.
//!
//! A table with `ros = false` runs a program that is not a ROS node (the PipeWire sound
//! server): it gets its `args` and nothing else. `wait_for = "<path>"` holds a program back
//! until that file exists (WirePlumber until PipeWire's socket is there), at its first start
//! and at every restart.

mod params;

use anyhow::{bail, Context, Result};
use clap::Parser;
use robocar_hw::config::RobocarConfig;
use std::path::PathBuf;
use std::process::{Child, Command};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

#[derive(Parser)]
#[command(version, about = "Start the robocar's ROS 2 nodes from robocar.toml and supervise them")]
struct Cli {
    /// Configuration file (default: $ROBOCAR_CONFIG or /etc/robocar/robocar.toml).
    #[arg(long)]
    config: Option<PathBuf>,
    /// Start only these nodes (default: every node with enabled = true).
    #[arg(long = "only", value_delimiter = ',')]
    only: Vec<String>,
    /// Print the commands that would run, then exit.
    #[arg(long)]
    dry_run: bool,
}

#[derive(Debug, Clone)]
struct NodeSpec {
    name: String,
    argv: Vec<String>,
    restart: bool,
    /// Not started before this file exists.
    wait_for: Option<PathBuf>,
}

/// The configuration the image ships (`config/robocar.toml`). It gives every parameter of
/// the robocar nodes with the type the node declares, which is how a value from the user's
/// file is typed for ROS (see `params::coerce`).
const BUILTIN_CONFIG: &str = include_str!("../../../config/robocar.toml");

/// The built-in parameters of the node that `[nodes.<name>]` runs: the built-in node of the
/// same name if it runs the same executable, else any built-in node that does.
fn builtin_params<'a>(builtin: &'a RobocarConfig, name: &str, exe: &str) -> Option<&'a toml::Table> {
    let runs_exe = |t: &&toml::Table| t.get("executable").and_then(|v| v.as_str()) == Some(exe);
    builtin
        .nodes
        .get(name)
        .filter(runs_exe)
        .or_else(|| builtin.nodes.values().find(runs_exe))
        .and_then(|t| t.get("params"))
        .and_then(|v| v.as_table())
}

fn node_specs(cfg: &RobocarConfig, only: &[String]) -> Result<Vec<NodeSpec>> {
    let builtin = RobocarConfig::parse(BUILTIN_CONFIG).unwrap_or_default();
    let mut specs = Vec::new();
    for (name, table) in &cfg.nodes {
        let enabled = table.get("enabled").and_then(|v| v.as_bool()).unwrap_or(true);
        if !only.is_empty() {
            if !only.contains(name) {
                continue;
            }
        } else if !enabled {
            continue;
        }
        let exe = table
            .get("executable")
            .and_then(|v| v.as_str())
            .with_context(|| format!("[nodes.{name}] needs `executable`"))?;
        let mut argv = vec![exe.to_string()];
        if let Some(extra) = table.get("args").and_then(|v| v.as_array()) {
            argv.extend(extra.iter().filter_map(|a| a.as_str().map(String::from)));
        }
        let restart = table.get("restart").and_then(|v| v.as_bool()).unwrap_or(true);
        let wait_for = match table.get("wait_for") {
            None => None,
            Some(v) => Some(PathBuf::from(v.as_str().with_context(|| format!("[nodes.{name}] wait_for: must be a path"))?)),
        };
        if !table.get("ros").and_then(|v| v.as_bool()).unwrap_or(true) {
            for key in ["params", "remap"] {
                if table.contains_key(key) {
                    bail!("[nodes.{name}] has `{key}`, which only a ROS node takes (ros = false)");
                }
            }
            specs.push(NodeSpec { name: name.clone(), argv, restart, wait_for });
            continue;
        }
        argv.extend(["--ros-args".into(), "-r".into(), format!("__node:={name}")]);
        if let Some(remaps) = table.get("remap").and_then(|v| v.as_table()) {
            for (from, to) in remaps {
                let to = to.as_str().with_context(|| format!("[nodes.{name}.remap] {from}: must be a string"))?;
                argv.extend(["-r".into(), format!("{from}:={to}")]);
            }
        }
        if let Some(p) = table.get("params").and_then(|v| v.as_table()) {
            let (args, warnings) = params::ros_param_args(p, builtin_params(&builtin, name, exe))
                .map_err(|e| anyhow::anyhow!("[nodes.{name}] {e}"))?;
            for w in warnings {
                log::warn!("[nodes.{name}.params] {w}: the node may refuse it and not start");
            }
            argv.extend(args);
        }
        specs.push(NodeSpec { name: name.clone(), argv, restart, wait_for });
    }
    for o in only {
        if !cfg.nodes.contains_key(o) {
            bail!("--only {o}: no [nodes.{o}] in the config");
        }
    }
    Ok(specs)
}

struct Running {
    spec: NodeSpec,
    child: Option<Child>,
    restart_at: Option<Instant>,
    failures: u32,
    started: Instant,
    /// "waiting for <wait_for>" has been logged since the last start.
    waiting: bool,
}

/// Whether the file a node waits for (`wait_for`) is there; says once that it is not.
fn may_start(n: &mut Running) -> bool {
    let Some(path) = &n.spec.wait_for else {
        return true;
    };
    if path.exists() {
        n.waiting = false;
        return true;
    }
    if !n.waiting {
        n.waiting = true;
        log::info!("{}: waiting for {} before starting it", n.spec.name, path.display());
    }
    false
}

/// Look `exe` up like execvp does: as a path if it contains a slash, else in $PATH.
fn find_executable(exe: &str) -> Option<std::path::PathBuf> {
    use std::os::unix::fs::PermissionsExt;
    let is_exe = |p: &std::path::Path| {
        p.metadata().map(|m| m.is_file() && m.permissions().mode() & 0o111 != 0).unwrap_or(false)
    };
    if exe.contains('/') {
        let p = std::path::PathBuf::from(exe);
        return is_exe(&p).then_some(p);
    }
    std::env::split_paths(&std::env::var_os("PATH")?)
        .map(|d| d.join(exe))
        .find(|p| is_exe(p))
}

fn spawn(spec: &NodeSpec) -> Option<Child> {
    match Command::new(&spec.argv[0]).args(&spec.argv[1..]).spawn() {
        Ok(c) => {
            log::info!("started {} (pid {})", spec.name, c.id());
            Some(c)
        }
        Err(e) => {
            log::error!("cannot start {} ({}): {e}", spec.name, spec.argv[0]);
            None
        }
    }
}

fn signal(child: &Child, sig: libc::c_int) {
    // SAFETY: plain kill(2) on a child we own.
    unsafe {
        libc::kill(child.id() as libc::pid_t, sig);
    }
}

fn main() -> Result<()> {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info")).init();
    let cli = Cli::parse();
    let path = cli.config.clone().unwrap_or_else(RobocarConfig::default_path);
    let cfg = RobocarConfig::load(&path).map_err(anyhow::Error::msg)?;
    let restart_delay = cfg
        .bringup
        .get("restart_delay_s")
        .and_then(|v| v.as_float().or_else(|| v.as_integer().map(|i| i as f64)))
        .unwrap_or(2.0);
    // The nodes resolve `port = "auto"` with the same file.
    std::env::set_var(robocar_hw::config::CONFIG_ENV, &path);

    let mut specs = node_specs(&cfg, &cli.only)?;
    if specs.is_empty() {
        bail!("no nodes enabled in {}", path.display());
    }
    if cli.dry_run {
        for s in &specs {
            println!("{}", s.argv.join(" "));
        }
        return Ok(());
    }
    // A node whose executable is not in this image (robocar-oakd in an image built with
    // WITH_OAKD=0) is skipped instead of failing to start forever.
    specs.retain(|s| {
        let found = find_executable(&s.argv[0]).is_some();
        if !found {
            log::warn!(
                "{}: '{}' is not installed in this image; not starting it (set enabled = false in [nodes.{}] to silence this)",
                s.name,
                s.argv[0],
                s.name
            );
        }
        found
    });
    if specs.is_empty() {
        bail!("none of the enabled nodes is installed in this image");
    }

    let stop = Arc::new(AtomicBool::new(false));
    {
        let stop = stop.clone();
        ctrlc::set_handler(move || stop.store(true, Ordering::SeqCst)).context("signal handler")?;
    }

    let mut nodes: Vec<Running> = specs
        .into_iter()
        .map(|spec| Running { child: None, spec, restart_at: None, failures: 0, started: Instant::now(), waiting: false })
        .collect();
    for n in &mut nodes {
        if may_start(n) {
            n.child = spawn(&n.spec);
            if n.child.is_none() {
                n.restart_at = Some(Instant::now() + Duration::from_secs_f64(restart_delay));
            }
        } else {
            n.restart_at = Some(Instant::now());
        }
    }

    while !stop.load(Ordering::SeqCst) {
        for n in &mut nodes {
            if let Some(child) = &mut n.child {
                if let Ok(Some(status)) = child.try_wait() {
                    log::warn!("{} exited: {status}", n.spec.name);
                    n.child = None;
                    if n.spec.restart {
                        n.failures += 1;
                        // Back off up to 10x the delay for a node that keeps failing.
                        let delay = restart_delay * (n.failures.min(10) as f64);
                        n.restart_at = Some(Instant::now() + Duration::from_secs_f64(delay));
                        log::info!("restarting {} in {delay:.0} s", n.spec.name);
                    }
                }
            } else if let Some(at) = n.restart_at {
                if Instant::now() >= at && may_start(n) {
                    n.restart_at = None;
                    n.started = Instant::now();
                    n.child = spawn(&n.spec);
                    if n.child.is_none() {
                        n.restart_at = Some(Instant::now() + Duration::from_secs_f64(restart_delay * 5.0));
                    }
                }
            }
            // A node that has stayed up for a minute is healthy again: reset its back-off.
            if n.child.is_some() && n.failures > 0 && n.started.elapsed() > Duration::from_secs(60) {
                n.failures = 0;
            }
        }
        std::thread::sleep(Duration::from_millis(200));
    }

    log::info!("stopping nodes");
    for n in &nodes {
        if let Some(c) = &n.child {
            signal(c, libc::SIGINT);
        }
    }
    let deadline = Instant::now() + Duration::from_secs(5);
    for n in &mut nodes {
        if let Some(c) = &mut n.child {
            while Instant::now() < deadline {
                if let Ok(Some(_)) = c.try_wait() {
                    break;
                }
                std::thread::sleep(Duration::from_millis(50));
            }
            if c.try_wait().ok().flatten().is_none() {
                log::warn!("{} did not stop; killing it", n.spec.name);
                let _ = c.kill();
                let _ = c.wait();
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builds_argv_from_config() {
        let cfg = RobocarConfig::parse(
            r#"
            [nodes.lidar]
            executable = "robocar-ld06"
            [nodes.lidar.params]
            port = "auto"
            frame_id = "laser"
            [nodes.lidar.remap]
            scan = "/scan"

            [nodes.gps]
            executable = "robocar-gps"
            enabled = false
            "#,
        )
        .unwrap();
        let specs = node_specs(&cfg, &[]).unwrap();
        assert_eq!(specs.len(), 1);
        assert_eq!(
            specs[0].argv,
            [
                "robocar-ld06", "--ros-args", "-r", "__node:=lidar", "-r", "scan:=/scan",
                "-p", "frame_id:='laser'", "-p", "port:='auto'"
            ]
        );
        // --only can start a disabled node.
        let only = node_specs(&cfg, &["gps".into()]).unwrap();
        assert_eq!(only[0].name, "gps");
        assert!(node_specs(&cfg, &["nope".into()]).is_err());
    }

    #[test]
    fn finds_executables() {
        assert!(find_executable("sh").is_some());
        assert!(find_executable("/bin/sh").is_some());
        assert!(find_executable("robocar-no-such-node").is_none());
        assert!(find_executable("/nonexistent/sh").is_none());
    }

    #[test]
    fn shipped_config_is_valid() {
        let cfg = RobocarConfig::parse(BUILTIN_CONFIG).unwrap();
        let specs = node_specs(&cfg, &[]).unwrap();
        let names: Vec<_> = specs.iter().map(|s| s.name.as_str()).collect();
        for n in ["vesc", "lidar", "gps", "joy", "teleop", "oakd", "safety", "navigator", "detector", "audio", "pipewire", "wireplumber"] {
            assert!(names.contains(&n), "{n} missing from {names:?}");
        }
    }

    /// Only the safety governor may publish `cmd_vel`, the topic the VESC node drives the
    /// motor from: every other source of commands is remapped to one of its inputs.
    #[test]
    fn shipped_config_drives_the_vesc_through_safety_only() {
        let cfg = RobocarConfig::parse(BUILTIN_CONFIG).unwrap();
        let specs = node_specs(&cfg, &[]).unwrap();
        let argv = |name: &str| specs.iter().find(|s| s.name == name).unwrap().argv.join(" ");
        assert!(argv("teleop").contains("-r cmd_vel:=cmd_vel/teleop"), "{}", argv("teleop"));
        for name in ["vesc", "safety"] {
            assert!(!argv(name).contains("cmd_vel:="), "{name} must use cmd_vel itself: {}", argv(name));
        }
    }

    #[test]
    fn user_values_take_the_builtin_types() {
        let cfg = RobocarConfig::parse(
            r#"
            [nodes.navigator]
            executable = "robocar-navigator"
            params = { cruise_speed = 1, route = "" }

            [nodes.audio]
            executable = "robocar-audio"
            params = { alsa_card = 1, volume = 1, speech_rate = 165 }

            # Another name for a built-in node: typed by its executable.
            [nodes.front_lidar]
            executable = "robocar-ld06"
            params = { range_max = 8, beams = 450 }

            # A built-in name with another program, and a program of the user's: as written.
            [nodes.vesc]
            executable = "my-vesc"
            params = { max_erpm = 3000 }

            [nodes.mine]
            executable = "my-node"
            params = { gain = 2 }
            "#,
        )
        .unwrap();
        let specs = node_specs(&cfg, &[]).unwrap();
        let params = |name: &str| {
            let argv = &specs.iter().find(|s| s.name == name).unwrap().argv;
            argv[argv.iter().position(|a| a == "-p").unwrap()..].join(" ")
        };
        assert_eq!(params("navigator"), "-p cruise_speed:=1.0 -p route:=''");
        assert_eq!(params("audio"), "-p alsa_card:='1' -p speech_rate:=165 -p volume:=1.0");
        assert_eq!(params("front_lidar"), "-p beams:=450 -p range_max:=8.0");
        assert_eq!(params("vesc"), "-p max_erpm:=3000");
        assert_eq!(params("mine"), "-p gain:=2");
    }

    /// A program that is not a ROS node gets its arguments alone, and can wait for a file.
    #[test]
    fn programs_that_are_not_ros_nodes() {
        let cfg = RobocarConfig::parse(
            r#"
            [nodes.pipewire]
            executable = "pipewire"
            ros = false

            [nodes.wireplumber]
            executable = "wireplumber"
            args = ["--profile", "robocar"]
            ros = false
            wait_for = "/run/pipewire/pipewire-0"
            "#,
        )
        .unwrap();
        let specs = node_specs(&cfg, &[]).unwrap();
        assert_eq!(specs[0].argv, ["pipewire"]);
        assert_eq!(specs[0].wait_for, None);
        assert_eq!(specs[1].argv, ["wireplumber", "--profile", "robocar"]);
        assert_eq!(specs[1].wait_for.as_deref(), Some(std::path::Path::new("/run/pipewire/pipewire-0")));

        let bad = |text: &str| node_specs(&RobocarConfig::parse(text).unwrap(), &[]).unwrap_err().to_string();
        assert!(bad("[nodes.x]\nexecutable = \"x\"\nros = false\nparams = { a = 1 }").contains("only a ROS node takes"));
        assert!(bad("[nodes.x]\nexecutable = \"x\"\nwait_for = 1").contains("wait_for"));
    }

    #[test]
    fn remaps_args_and_switches() {
        let cfg = RobocarConfig::parse(
            r#"
            [nodes.teleop]
            executable = "robocar-teleop"
            args = ["--verbose", 7]
            restart = false
            remap = { cmd_vel = "cmd_vel/teleop", joy = "/pad/joy" }

            [nodes.off]
            executable = "robocar-gps"
            enabled = false
            "#,
        )
        .unwrap();
        let specs = node_specs(&cfg, &[]).unwrap();
        assert_eq!(specs.len(), 1, "enabled = false is not started");
        assert!(!specs[0].restart);
        // Extra arguments come before --ros-args (non-strings are dropped); remaps after
        // the node name.
        assert_eq!(
            specs[0].argv,
            [
                "robocar-teleop", "--verbose", "--ros-args", "-r", "__node:=teleop", "-r",
                "cmd_vel:=cmd_vel/teleop", "-r", "joy:=/pad/joy"
            ]
        );

        let bad = |text: &str| node_specs(&RobocarConfig::parse(text).unwrap(), &[]).unwrap_err().to_string();
        assert!(bad("[nodes.x]\nremap = { a = 1 }\nexecutable = \"x\"").contains("[nodes.x.remap] a"));
        assert!(bad("[nodes.x]\nenabled = true").contains("[nodes.x] needs `executable`"));
        assert!(bad("[nodes.x]\nexecutable = \"x\"\nparams = { t = 1979-05-27 }").contains("[nodes.x] parameter t"));
    }

    /// `config/fastdds.xml` is read by Fast DDS in every node, and no crate here parses XML.
    /// Check what a typo would break: comments without "--" (not well-formed otherwise),
    /// balanced elements, UDP as the only transport, and a receive buffer that holds camera
    /// frames (`scripts/install-host.sh` raises the kernel's limit to the same number).
    #[test]
    fn shipped_dds_profile_is_well_formed() {
        let xml = include_str!("../../../config/fastdds.xml");
        let mut body = String::new();
        let mut rest = xml;
        while let Some(start) = rest.find("<!--") {
            body.push_str(&rest[..start]);
            let comment = &rest[start + 4..];
            let end = comment.find("-->").expect("unterminated comment");
            assert!(!comment[..end].contains("--"), "\"--\" inside a comment: {}", &comment[..end]);
            rest = &comment[end + 3..];
        }
        body.push_str(rest);

        let mut open = Vec::new();
        for tag in body.split('<').skip(1) {
            let tag = &tag[..tag.find('>').expect("unterminated tag")];
            if tag.starts_with('?') || tag.ends_with('/') {
                continue;
            }
            let name = tag.trim_start_matches('/').split_whitespace().next().unwrap();
            if tag.starts_with('/') {
                assert_eq!(open.pop(), Some(name), "</{name}> closes another element");
            } else {
                open.push(name);
            }
        }
        assert!(open.is_empty(), "not closed: {open:?}");

        assert!(body.contains("<type>UDPv4</type>"));
        assert!(body.contains("<useBuiltinTransports>false</useBuiltinTransports>"));
        assert!(body.contains(r#"is_default_profile="true""#));
        let size = body.split("<receiveBufferSize>").nth(1).and_then(|s| s.split('<').next()).expect("receiveBufferSize");
        let size: u64 = size.parse().unwrap();
        // Two bursts of a 640x400 colour and a depth image.
        assert!(size >= 2 * (640 * 400 * 3 + 640 * 400 * 2), "receiveBufferSize {size}");
        let repo = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let install = std::fs::read_to_string(repo.join("scripts/install-host.sh")).unwrap();
        assert!(install.contains("<receiveBufferSize>") && install.contains("net.core.rmem_max"), "install-host.sh");
    }

    /// The parameters a node source declares with `params::declare` / `params::string`, as
    /// (name, default as a TOML value of the declared type).
    fn declared_params(source: &str) -> Vec<(String, toml::Value)> {
        let mut found = Vec::new();
        for (call, is_string) in [("params::declare(", false), ("params::string(", true)] {
            for (at, _) in source.match_indices(call) {
                // arguments: node, "name", default, "description"
                let args = &source[at + call.len()..];
                let after_node = &args[args.find(',').unwrap() + 1..];
                let name_start = after_node.find('"').unwrap() + 1;
                let name_len = after_node[name_start..].find('"').unwrap();
                let name = &after_node[name_start..name_start + name_len];
                let rest = after_node[name_start + name_len + 1..].trim_start().strip_prefix(',').unwrap();
                let default = rest[..rest.find(',').unwrap()].trim().replace('_', "");
                let value = if is_string {
                    toml::Value::String(String::new())
                } else if let Ok(b) = default.parse::<bool>() {
                    toml::Value::Boolean(b)
                } else if let Some(i) = default.strip_suffix("i64") {
                    toml::Value::Integer(i.parse().unwrap())
                } else if default.contains('.') {
                    toml::Value::Float(default.parse().unwrap_or_else(|_| panic!("{name}: default {default}")))
                } else {
                    panic!("{name}: cannot tell the type of the default `{default}`");
                };
                found.push((name.to_string(), value));
            }
        }
        found
    }

    /// rclrs refuses an override whose type differs from the declared one, and the node then
    /// exits at start. So every parameter in the shipped configuration must be declared by
    /// its node, with the same type; `params::coerce` relies on this as well.
    #[test]
    fn shipped_config_matches_the_declared_parameters() {
        let crates = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap();
        let sources = [
            ("robocar-vesc", "robocar_nodes/src/bin/vesc.rs"),
            ("robocar-ld06", "robocar_nodes/src/bin/ld06.rs"),
            ("robocar-gps", "robocar_nodes/src/bin/gps.rs"),
            ("robocar-joy", "robocar_nodes/src/bin/joy.rs"),
            ("robocar-teleop", "robocar_nodes/src/bin/teleop.rs"),
            ("robocar-safety", "robocar_nodes/src/bin/safety.rs"),
            ("robocar-navigator", "robocar_nodes/src/bin/navigator.rs"),
            ("robocar-oakd", "robocar_oakd/src/main.rs"),
            ("robocar-detector", "robocar_vision/src/main.rs"),
            ("robocar-audio", "robocar_audio/src/main.rs"),
        ];
        let cfg = RobocarConfig::parse(BUILTIN_CONFIG).unwrap();
        let mut checked = 0;
        for (name, table) in &cfg.nodes {
            if table.get("ros").and_then(|v| v.as_bool()) == Some(false) {
                continue;
            }
            let exe = table["executable"].as_str().unwrap();
            let path = sources.iter().find(|(e, _)| *e == exe).unwrap_or_else(|| panic!("[nodes.{name}]: add {exe} to this test")).1;
            let declared = declared_params(&std::fs::read_to_string(crates.join(path)).unwrap());
            assert!(declared.len() >= 3, "{path}: found only {} parameter declarations", declared.len());
            for (param, value) in table["params"].as_table().unwrap() {
                let (_, default) = declared
                    .iter()
                    .find(|(n, _)| n == param)
                    .unwrap_or_else(|| panic!("[nodes.{name}.params] {param}: {exe} declares no such parameter"));
                assert_eq!(
                    std::mem::discriminant(value),
                    std::mem::discriminant(default),
                    "[nodes.{name}.params] {param} = {value}: {exe} declares it like {default}"
                );
                checked += 1;
            }
        }
        assert!(checked > 100, "only {checked} parameters checked");
    }
}
