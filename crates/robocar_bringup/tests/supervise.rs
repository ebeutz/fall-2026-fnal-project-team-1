//! The supervisor itself, run as a real process with shell scripts standing in for nodes:
//! what `podman stop` (SIGTERM to bringup, the container's PID 1) and a crashing or hanging
//! node lead to. No ROS needed.

use std::fs;
use std::os::unix::fs::PermissionsExt;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, ExitStatus, Stdio};
use std::time::{Duration, Instant};

/// A fresh directory for one test.
fn dir(test: &str) -> PathBuf {
    let d = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("supervise-{test}-{}", std::process::id()));
    let _ = fs::remove_dir_all(&d);
    fs::create_dir_all(&d).unwrap();
    d
}

/// An executable shell script; `$OUT` in `body` is a file next to it.
fn script(dir: &Path, name: &str, body: &str) -> (PathBuf, PathBuf) {
    let out = dir.join(format!("{name}.out"));
    let path = dir.join(format!("{name}.sh"));
    fs::write(&path, format!("#!/bin/sh\nOUT='{}'\n{body}\n", out.display())).unwrap();
    fs::set_permissions(&path, fs::Permissions::from_mode(0o755)).unwrap();
    (path, out)
}

struct Bringup {
    child: Child,
    log: PathBuf,
}

impl Bringup {
    fn start(dir: &Path, config: &str, args: &[&str]) -> Self {
        let cfg = dir.join("robocar.toml");
        fs::write(&cfg, config).unwrap();
        let log = dir.join("bringup.log");
        let child = Command::new(env!("CARGO_BIN_EXE_robocar-bringup"))
            .arg("--config")
            .arg(&cfg)
            .args(args)
            .env("RUST_LOG", "info")
            .stdin(Stdio::null())
            .stdout(fs::File::create(dir.join("bringup.stdout")).unwrap())
            .stderr(fs::File::create(&log).unwrap())
            .spawn()
            .unwrap();
        Self { child, log }
    }

    fn signal(&self, sig: libc::c_int) {
        // SAFETY: kill(2) on a child this test owns.
        assert_eq!(unsafe { libc::kill(self.child.id() as libc::pid_t, sig) }, 0);
    }

    fn wait(&mut self, timeout: Duration) -> Option<ExitStatus> {
        let deadline = Instant::now() + timeout;
        loop {
            if let Some(status) = self.child.try_wait().unwrap() {
                return Some(status);
            }
            if Instant::now() >= deadline {
                return None;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
    }

    fn log(&self) -> String {
        fs::read_to_string(&self.log).unwrap_or_default()
    }
}

impl Drop for Bringup {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

fn lines(path: &Path) -> Vec<String> {
    fs::read_to_string(path).unwrap_or_default().lines().map(String::from).collect()
}

fn wait_for(what: &str, timeout: Duration, mut done: impl FnMut() -> bool) {
    let deadline = Instant::now() + timeout;
    while !done() {
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(20));
    }
}

fn alive(pid: i32) -> bool {
    // SAFETY: signal 0 only checks that the process exists.
    unsafe { libc::kill(pid, 0) == 0 }
}

/// A node that stops on SIGINT, as the robocar nodes do (robocar-vesc zeroes the motor
/// current there), and records that it did.
const POLITE: &str = r#"trap 'echo stopped >> "$OUT"; exit 0' INT
echo "started $* config=$ROBOCAR_CONFIG" >> "$OUT"
while :; do sleep 0.05; done"#;

#[test]
fn a_termination_signal_stops_every_node_before_bringup_exits() {
    for (name, sig) in [("term", libc::SIGTERM), ("int", libc::SIGINT), ("hup", libc::SIGHUP)] {
        let d = dir(name);
        let (a, a_out) = script(&d, "a", POLITE);
        let (b, b_out) = script(&d, "b", POLITE);
        let config = format!(
            "[nodes.vesc]\nexecutable = '{}'\nparams = {{ port = \"auto\" }}\n[nodes.safety]\nexecutable = '{}'\n",
            a.display(),
            b.display()
        );
        let mut bringup = Bringup::start(&d, &config, &[]);
        wait_for("both nodes to start", Duration::from_secs(10), || lines(&a_out).len() == 1 && lines(&b_out).len() == 1);
        // The node gets its name, its parameters and the configuration file's path.
        let started = &lines(&a_out)[0];
        assert!(started.contains("--ros-args -r __node:=vesc -p port:='auto'"), "{started}");
        assert!(started.ends_with(&format!("config={}", d.join("robocar.toml").display())), "{started}");

        bringup.signal(sig);
        let status = bringup.wait(Duration::from_secs(4)).unwrap_or_else(|| panic!("{name}: bringup did not exit: {}", bringup.log()));
        assert!(status.success(), "{name}: {status}: {}", bringup.log());
        // Both nodes had finished their own shutdown by the time bringup was gone.
        assert_eq!(lines(&a_out).last().map(String::as_str), Some("stopped"), "{name}");
        assert_eq!(lines(&b_out).last().map(String::as_str), Some("stopped"), "{name}");
        assert!(bringup.log().contains("stopping nodes"), "{}", bringup.log());
    }
}

/// podman waits 10 s after SIGTERM (`--stop-timeout=10` in the unit) before it kills the
/// container. A node that hangs must not use that up: bringup gives the nodes 5 s.
#[test]
fn a_node_that_ignores_the_signal_is_killed_after_five_seconds() {
    let d = dir("hang");
    let (hang, hang_out) = script(&d, "hang", "trap '' INT TERM\necho $$ >> \"$OUT\"\nexec sleep 600");
    let (polite, polite_out) = script(&d, "polite", POLITE);
    let config = format!(
        "[nodes.hang]\nexecutable = '{}'\n[nodes.polite]\nexecutable = '{}'\n",
        hang.display(),
        polite.display()
    );
    let mut bringup = Bringup::start(&d, &config, &[]);
    wait_for("the nodes to start", Duration::from_secs(10), || lines(&hang_out).len() == 1 && lines(&polite_out).len() == 1);
    let pid: i32 = lines(&hang_out)[0].parse().unwrap();
    assert!(alive(pid));

    let asked = Instant::now();
    bringup.signal(libc::SIGTERM);
    // The node that listens stops at once, whatever the other one does.
    wait_for("the polite node to stop", Duration::from_secs(3), || lines(&polite_out).len() == 2);
    let status = bringup.wait(Duration::from_secs(9)).unwrap_or_else(|| panic!("bringup did not exit: {}", bringup.log()));
    let took = asked.elapsed();
    assert!(status.success(), "{status}");
    assert!(took >= Duration::from_millis(4800) && took < Duration::from_secs(9), "took {took:?}");
    assert!(bringup.log().contains("hang did not stop; killing it"), "{}", bringup.log());
    assert!(!alive(pid), "the hanging node outlived bringup");
}

#[test]
fn a_node_that_exits_is_restarted_with_a_growing_delay() {
    let d = dir("restart");
    let (crash, crash_out) = script(&d, "crash", "date +%s%N >> \"$OUT\"\nexit 1");
    let (once, once_out) = script(&d, "once", "echo ran >> \"$OUT\"\nexit 0");
    let (steady, steady_out) = script(&d, "steady", POLITE);
    let config = format!(
        "[bringup]\nrestart_delay_s = 0.3\n\
         [nodes.crash]\nexecutable = '{}'\n\
         [nodes.once]\nexecutable = '{}'\nrestart = false\n\
         [nodes.steady]\nexecutable = '{}'\n",
        crash.display(),
        once.display(),
        steady.display()
    );
    let mut bringup = Bringup::start(&d, &config, &[]);
    wait_for("four starts of the crashing node", Duration::from_secs(20), || lines(&crash_out).len() >= 4);
    bringup.signal(libc::SIGTERM);
    assert!(bringup.wait(Duration::from_secs(4)).is_some());

    // Delays of 1x, 2x, 3x restart_delay_s after the first, second and third exit.
    let at: Vec<f64> = lines(&crash_out).iter().map(|l| l.parse::<f64>().unwrap() / 1e9).collect();
    let gaps: Vec<f64> = at.windows(2).map(|w| w[1] - w[0]).collect();
    for (i, min) in [0.3, 0.6, 0.9].iter().enumerate() {
        assert!(gaps[i] >= min - 0.02, "gap {i} was {:.3} s, expected at least {min}: {gaps:?}", gaps[i]);
    }
    let log = bringup.log();
    assert!(log.contains("crash exited: exit status: 1") && log.contains("restarting crash in"), "{log}");
    // restart = false: run once. A node that keeps running is left alone meanwhile.
    assert_eq!(lines(&once_out), ["ran"]);
    assert!(!log.contains("restarting once"), "{log}");
    assert_eq!(lines(&steady_out).iter().filter(|l| l.starts_with("started")).count(), 1);
}

#[test]
fn a_missing_executable_is_skipped_not_retried() {
    let d = dir("missing");
    let (real, real_out) = script(&d, "real", POLITE);
    let config = format!(
        "[nodes.oakd]\nexecutable = 'robocar-no-such-node'\n[nodes.real]\nexecutable = '{}'\n",
        real.display()
    );
    let mut bringup = Bringup::start(&d, &config, &[]);
    wait_for("the real node to start", Duration::from_secs(10), || lines(&real_out).len() == 1);
    bringup.signal(libc::SIGTERM);
    assert!(bringup.wait(Duration::from_secs(4)).unwrap().success());
    let log = bringup.log();
    assert!(log.contains("oakd: 'robocar-no-such-node' is not installed in this image"), "{log}");
    assert!(!log.contains("started oakd") && !log.contains("restarting oakd"), "{log}");

    // Nothing to run is an error, so that systemd restarts the unit and it shows as failed.
    let d = dir("nothing");
    let mut bringup = Bringup::start(&d, "[nodes.oakd]\nexecutable = 'robocar-no-such-node'\n", &[]);
    let status = bringup.wait(Duration::from_secs(5)).expect("bringup should exit");
    assert!(!status.success());
    assert!(bringup.log().contains("none of the enabled nodes is installed"), "{}", bringup.log());

    let d = dir("disabled");
    let mut bringup = Bringup::start(&d, "[nodes.camera]\nexecutable = 'sh'\nenabled = false\n", &[]);
    assert!(!bringup.wait(Duration::from_secs(5)).expect("bringup should exit").success());
    assert!(bringup.log().contains("no nodes enabled"), "{}", bringup.log());
}

#[test]
fn dry_run_and_only_start_nothing_they_should_not() {
    let d = dir("dry");
    let (a, a_out) = script(&d, "a", POLITE);
    let (b, b_out) = script(&d, "b", POLITE);
    let config = format!(
        "[nodes.a]\nexecutable = '{}'\n[nodes.b]\nexecutable = '{}'\nenabled = false\n",
        a.display(),
        b.display()
    );
    let mut dry = Bringup::start(&d, &config, &["--dry-run"]);
    assert!(dry.wait(Duration::from_secs(5)).expect("dry run should exit").success());
    let printed = fs::read_to_string(d.join("bringup.stdout")).unwrap();
    assert_eq!(printed.trim(), format!("{} --ros-args -r __node:=a", a.display()));
    assert!(lines(&a_out).is_empty(), "--dry-run started a node");

    // --only starts the named node, enabled or not, and nothing else.
    let mut only = Bringup::start(&d, &config, &["--only", "b"]);
    wait_for("node b to start", Duration::from_secs(10), || lines(&b_out).len() == 1);
    only.signal(libc::SIGTERM);
    assert!(only.wait(Duration::from_secs(4)).unwrap().success());
    assert!(lines(&a_out).is_empty(), "--only b started a");
}

/// The sound server's session manager waits for the server's socket: a program with
/// `wait_for` starts once that file is there, and after it exits only when it is there
/// again. `ros = false` passes no ROS arguments.
#[test]
fn a_program_waits_for_its_file_at_start_and_at_every_restart() {
    let d = dir("waitfor");
    let socket = d.join("server-socket");
    let (server, server_out) = script(&d, "server", POLITE);
    // Exits once its file is gone, as WirePlumber does when PipeWire goes away.
    let client_body = format!(
        "echo \"started $*\" >> \"$OUT\"\ntrap 'exit 0' INT\nwhile [ -e '{}' ]; do sleep 0.05; done\nexit 0",
        socket.display()
    );
    let (client, client_out) = script(&d, "client", &client_body);
    let config = format!(
        "[bringup]\nrestart_delay_s = 0.2\n\
         [nodes.server]\nexecutable = '{}'\nros = false\n\
         [nodes.client]\nexecutable = '{}'\nargs = [\"--profile\", \"robocar\"]\nros = false\nwait_for = '{}'\n",
        server.display(),
        client.display(),
        socket.display()
    );
    let mut bringup = Bringup::start(&d, &config, &[]);
    wait_for("the server to start", Duration::from_secs(10), || lines(&server_out).len() == 1);
    assert!(lines(&server_out)[0].starts_with("started  config="), "ROS arguments given: {:?}", lines(&server_out));
    std::thread::sleep(Duration::from_millis(800));
    assert!(lines(&client_out).is_empty(), "started before its file existed");
    let waiting = format!("client: waiting for {} before starting it", socket.display());
    assert!(bringup.log().contains(&waiting), "{}", bringup.log());

    fs::write(&socket, "").unwrap();
    wait_for("the client to start", Duration::from_secs(5), || lines(&client_out).len() == 1);
    assert_eq!(lines(&client_out)[0], "started --profile robocar");

    // The file goes away: the client exits and is not started again until it is back.
    fs::remove_file(&socket).unwrap();
    wait_for("the client to exit", Duration::from_secs(5), || bringup.log().contains("client exited"));
    std::thread::sleep(Duration::from_millis(1000));
    assert_eq!(lines(&client_out).len(), 1, "restarted without its file");
    fs::write(&socket, "").unwrap();
    wait_for("the client to start again", Duration::from_secs(5), || lines(&client_out).len() == 2);

    bringup.signal(libc::SIGTERM);
    assert!(bringup.wait(Duration::from_secs(4)).unwrap().success(), "{}", bringup.log());
    assert_eq!(lines(&server_out).last().map(String::as_str), Some("stopped"));
}
