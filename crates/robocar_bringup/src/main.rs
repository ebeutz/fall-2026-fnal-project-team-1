//! `robocar-bringup`: start the nodes listed in robocar.toml and keep them running.
//!
//! This replaces a Python `ros2 launch` file. Each `[nodes.<name>]` table names an
//! executable and its ROS parameters; every node runs as its own process (so a crash in
//! one driver does not take down the others) and is restarted if it exits.
//! SIGINT/SIGTERM are forwarded to the nodes so they can stop the motor cleanly.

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
}

fn node_specs(cfg: &RobocarConfig, only: &[String]) -> Result<Vec<NodeSpec>> {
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
        argv.extend(["--ros-args".into(), "-r".into(), format!("__node:={name}")]);
        if let Some(remaps) = table.get("remap").and_then(|v| v.as_table()) {
            for (from, to) in remaps {
                let to = to.as_str().with_context(|| format!("[nodes.{name}.remap] {from}: must be a string"))?;
                argv.extend(["-r".into(), format!("{from}:={to}")]);
            }
        }
        if let Some(p) = table.get("params").and_then(|v| v.as_table()) {
            argv.extend(params::ros_param_args(p).map_err(|e| anyhow::anyhow!("[nodes.{name}] {e}"))?);
        }
        let restart = table.get("restart").and_then(|v| v.as_bool()).unwrap_or(true);
        specs.push(NodeSpec { name: name.clone(), argv, restart });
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
        .map(|spec| Running { child: spawn(&spec), spec, restart_at: None, failures: 0, started: Instant::now() })
        .collect();
    for n in nodes.iter_mut().filter(|n| n.child.is_none()) {
        n.restart_at = Some(Instant::now() + Duration::from_secs_f64(restart_delay));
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
                if Instant::now() >= at {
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
        let cfg = RobocarConfig::parse(include_str!("../../../config/robocar.toml")).unwrap();
        let specs = node_specs(&cfg, &[]).unwrap();
        let names: Vec<_> = specs.iter().map(|s| s.name.as_str()).collect();
        for n in ["vesc", "lidar", "gps", "joy", "teleop", "oakd"] {
            assert!(names.contains(&n), "{n} missing from {names:?}");
        }
    }
}
