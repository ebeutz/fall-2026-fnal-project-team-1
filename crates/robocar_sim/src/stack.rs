//! A scenario run against the real stack: the repo's own `robocar-bringup` starts the
//! repo's own node binaries with the shipped configuration (changed only where a
//! simulated car needs it, see [`configure`]), the simulator plays the car and its
//! devices in real time, and an operator drives through the website and the controller
//! as a person would.

use crate::operator::{self, Joystick, Web};
use crate::rig::{run_realtime_with, Companion, Ports, RunEnd, RunLog, RunOptions, RunReport};
use crate::ros::{RosSide, Shot, VISION_TOPIC};
use crate::scenario::{web_default_expect, Action, DetectorMode, Device, Scenario, WebCall};
use crate::sim::Sim;
use crate::stackconf::StackConfig;
use crate::truth::{json_number, json_string, Check, Verdict};
use std::collections::{BTreeMap, BTreeSet};
use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::os::unix::fs::PermissionsExt;
use std::os::unix::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{channel, Receiver, Sender};
use std::sync::Arc;
use std::time::{Duration, Instant};

#[derive(Debug, Clone)]
pub struct StackOptions {
    pub run_dir: PathBuf,
    /// The repo's `config/robocar.toml`.
    pub shipped_config: PathBuf,
    /// Where `robocar-bringup` and the node binaries are; None: on `PATH`.
    pub bin_dir: Option<PathBuf>,
    /// Instead of the scenario's `[stack] detector`.
    pub detector: Option<DetectorMode>,
    /// The detector's model file for `detector = "model"`, if not at the shipped path.
    pub model: Option<PathBuf>,
    /// The website's port on 127.0.0.1.
    pub web_port: u16,
    pub quiet: bool,
}

/// The shipped configuration, changed for a simulated car. Everything changed is listed
/// in the result's `overrides`.
pub fn configure(shipped: &str, scenario: &Scenario, mode: DetectorMode, dir: &Path, ports: &Ports, joystick: &Path, listen: &str, model: Option<&Path>) -> Result<StackConfig, String> {
    let text = |p: PathBuf| toml::Value::String(p.to_string_lossy().into_owned());
    let mut c = StackConfig::new(shipped);
    c.disable("oakd", "the camera is simulated: robocar-sim publishes oakd/rgb/image_raw and oakd/stereo/depth in its place")?;
    c.set_param("joy", "device", &text(joystick.to_path_buf()), "the controller is emulated: a FIFO of js_event records")?;
    c.set_param("audio", "listen", &toml::Value::String(listen.to_string()), "a port of this run's own, on the loopback interface")?;
    for (node, key, sub) in [("audio", "routes_dir", "routes"), ("audio", "music_dir", "music"), ("audio", "token_file", "web-token"), ("navigator", "routes_dir", "routes"), ("detector", "calibration_file", "calibration/camera.json")] {
        c.set_param(node, key, &text(dir.join(sub)), "kept in the run's directory")?;
    }
    match mode {
        DetectorMode::Oracle => {
            c.set_param("detector", "model", &toml::Value::String(String::new()), "detector = \"oracle\": the simulator stands in for the GPU model")?;
            c.remap("detector", "detections", VISION_TOPIC, "detector = \"oracle\": robocar-sim adds the people in view and republishes on detections")?;
        }
        DetectorMode::None => c.set_param("detector", "model", &toml::Value::String(String::new()), "detector = \"none\": the car without its GPU model")?,
        DetectorMode::Model => {
            if let Some(m) = model {
                c.set_param("detector", "model", &text(m.to_path_buf()), "the model file is elsewhere on this machine")?;
            }
        }
    }
    for (node, params) in &scenario.stack.params {
        for (key, value) in params {
            c.set_param(node, key, value, "the scenario's [stack.params]")?;
        }
    }
    let paths = ports.paths();
    let pins: Vec<(Device, &Path)> = paths.iter().map(|(d, p)| (*d, p.as_path())).collect();
    c.pin(&pins)?;
    Ok(c)
}

/// robocar-bringup and everything it started; killed when dropped.
struct Bringup {
    child: Child,
    exited: Option<String>,
}

impl Bringup {
    fn pid(&self) -> u32 {
        self.child.id()
    }

    /// Whether it has ended, and how.
    fn ended(&mut self) -> Option<&str> {
        if self.exited.is_none() {
            if let Ok(Some(status)) = self.child.try_wait() {
                self.exited = Some(status.to_string());
            }
        }
        self.exited.as_deref()
    }

    /// Stop it as `podman stop` would, then make sure nothing of it is left.
    fn stop(&mut self) {
        if self.ended().is_none() {
            let _ = operator::signal(self.pid(), libc::SIGTERM);
            let deadline = Instant::now() + Duration::from_secs(8);
            while self.ended().is_none() && Instant::now() < deadline {
                std::thread::sleep(Duration::from_millis(50));
            }
        }
        // The whole process group: nodes that outlived it included.
        // SAFETY: plain system call; a negative pid addresses the group.
        unsafe { libc::kill(-(self.pid() as libc::pid_t), libc::SIGKILL) };
        let _ = self.child.wait();
    }
}

impl Drop for Bringup {
    fn drop(&mut self) {
        self.stop();
    }
}

enum Job {
    Status,
    Call { id: u64, call: WebCall, route_text: String },
}

struct Done {
    id: Option<u64>,
    result: io::Result<operator::Reply>,
    took: Duration,
}

fn operator_thread(web: Web, jobs: Receiver<Job>, done: Sender<Done>) {
    for job in jobs {
        let began = Instant::now();
        let (id, result) = match job {
            Job::Status => (None, web.status()),
            Job::Call { id, call, route_text } => {
                let r = match call.what.as_str() {
                    "upload" => web.upload(call.route.as_deref().unwrap_or("route"), &route_text),
                    what => web.drive(what, call.route.as_deref(), call.speed, call.target.as_deref()),
                };
                (Some(id), r)
            }
        };
        if done.send(Done { id, result, took: began.elapsed() }).is_err() {
            break;
        }
    }
}

#[derive(Debug, Clone)]
pub struct WebOutcome {
    pub t: f64,
    pub call: String,
    pub expected: String,
    pub status: u16,
    pub answer: String,
    pub ok: bool,
    pub ms: f64,
}

#[derive(Debug, Clone)]
pub struct NodeEvent {
    pub t: f64,
    pub clock: f64,
    pub node: String,
    pub what: &'static str,
    pub expected: bool,
}

enum Phase {
    Waiting,
    Uploading,
    Running,
}

struct Stack<'a> {
    scenario: &'a Scenario,
    quiet: bool,
    ros: RosSide,
    bringup: Bringup,
    joystick: Joystick,
    jobs: Sender<Job>,
    done: Receiver<Done>,
    pending: BTreeMap<u64, (f64, WebCall)>,
    next_id: u64,
    web_up: bool,
    status_asked: bool,
    phase: Phase,
    autostart: bool,
    route_name: String,
    camera_on: bool,
    shot_period: f64,
    next_shot: f64,
    next_slow: f64,
    next_progress: f64,
    heard: usize,
    started: Option<Instant>,
    ready_after: Option<f64>,
    waiting_for: String,
    nodes: BTreeMap<String, u32>,
    known: BTreeSet<String>,
    killed: BTreeSet<String>,
    stopped_stack: bool,
    bringup_gone_noted: bool,
    fatal: Option<String>,
    counts_at_start: BTreeMap<&'static str, u64>,
    csv: BufWriter<File>,
    web: Vec<WebOutcome>,
    node_events: Vec<NodeEvent>,
    /// (scenario time, what, odometer then)
    stop_marks: Vec<(f64, String, f64)>,
}

impl Stack<'_> {
    fn odometer(sim: &Sim) -> f64 {
        sim.truth.last.map(|s| s.odometer).unwrap_or(0.0)
    }

    fn ask(&mut self, sim: &mut Sim, call: WebCall) {
        let id = self.next_id;
        self.next_id += 1;
        let route_text = if call.what == "upload" { operator::route_text(&self.scenario.route_latlon(), call.format, call.route.as_deref().unwrap_or("route")) } else { String::new() };
        self.pending.insert(id, (sim.t, call.clone()));
        if self.jobs.send(Job::Call { id, call, route_text }).is_err() {
            self.fatal = Some("the operator thread ended".into());
        }
    }

    fn act(&mut self, sim: &mut Sim, action: &Action) -> io::Result<()> {
        match action {
            Action::Web(call) => {
                let mut call = call.clone();
                if call.what == "upload" && call.route.is_none() {
                    call.route = Some(self.route_name.clone());
                }
                self.ask(sim, call);
            }
            Action::Joy { throttle, steering, deadman, turbo, present } => {
                match present {
                    Some(false) => {
                        self.joystick.disconnect();
                        self.stop_marks.push((sim.t, "controller gone".into(), Self::odometer(sim)));
                    }
                    Some(true) => self.joystick.connect()?,
                    None => {}
                }
                self.joystick.set((sim.clock * 1000.0) as u32, *throttle, *steering, *deadman, *turbo)?;
            }
            Action::Kill { node, signal } => match operator::node_pid(self.bringup.pid(), node) {
                Some(pid) => {
                    operator::signal(pid, *signal)?;
                    if ![libc::SIGSTOP, libc::SIGCONT].contains(signal) {
                        self.killed.insert(node.clone());
                    }
                    self.stop_marks.push((sim.t, format!("{node} sent signal {signal}"), Self::odometer(sim)));
                }
                None => {
                    sim.truth.note(sim.t, "node", format!("{node} was to be killed, but robocar-bringup runs no such node now"), Vec::new());
                    self.node_events.push(NodeEvent { t: sim.t, clock: sim.clock, node: node.clone(), what: "was not running when it was to be killed", expected: false });
                }
            },
            Action::StopStack => {
                operator::signal(self.bringup.pid(), libc::SIGTERM)?;
                self.stopped_stack = true;
                self.stop_marks.push((sim.t, "stack stopped".into(), Self::odometer(sim)));
            }
            Action::Camera(on) => self.camera_on = *on,
            Action::Model(on) => self.ros.model_on.store(*on, Ordering::Relaxed),
            _ => {}
        }
        Ok(())
    }

    fn web_done(&mut self, sim: &mut Sim, d: Done) {
        let Some(id) = d.id else {
            self.status_asked = false;
            self.web_up = d.result.as_ref().is_ok_and(|r| r.status == 200);
            return;
        };
        let Some((t, call)) = self.pending.remove(&id) else { return };
        let expected = call.expect.clone().or_else(|| web_default_expect(&call.what).map(str::to_string)).unwrap_or_default();
        let wanted = operator::result_text(&expected).unwrap_or(expected.as_str()).to_string();
        let (status, answer) = match &d.result {
            Ok(r) => (r.status, operator::json_field(&r.body, "result").or_else(|| operator::json_field(&r.body, "error")).unwrap_or_else(|| r.body.trim().to_string())),
            Err(e) => (0, format!("no answer: {e}")),
        };
        let ok = answer.contains(&wanted);
        let text = Action::Web(call.clone()).describe();
        let ms = d.took.as_secs_f64() * 1000.0;
        sim.truth.note(sim.t, "web", format!("{text} -> {status} \"{answer}\" after {ms:.0} ms{}", if ok { "" } else { " (NOT what the scenario expects)" }), Vec::new());
        self.web.push(WebOutcome { t, call: text, expected, status, answer, ok, ms });
        if matches!(self.phase, Phase::Uploading) && call.what == "upload" {
            if ok {
                // The stack is ready and has the route: the scenario's clock starts, and
                // the operator presses Start.
                self.begin(sim);
                self.ask(sim, WebCall { what: "start".into(), route: Some(self.route_name.clone()), speed: None, target: None, format: call.format, expect: None });
            } else {
                self.fatal = Some("the website did not take the scenario's route".into());
            }
        }
    }

    fn begin(&mut self, sim: &mut Sim) {
        sim.start();
        self.phase = Phase::Running;
        self.started = Some(Instant::now());
        self.ready_after = Some(sim.clock);
        self.counts_at_start = self.ros.ears.lock().unwrap().counts.clone();
        sim.truth.note(0.0, "stack", format!("ready after {:.1} s: the scenario starts", sim.clock), vec![("ready_after", sim.clock)]);
        if !self.quiet {
            eprintln!("the stack is ready after {:.1} s: the scenario starts", sim.clock);
        }
    }

    fn drain_heard(&mut self, sim: &mut Sim) {
        let ears = self.ros.ears.lock().unwrap();
        for h in &ears.heard[self.heard..] {
            let t = match self.started {
                Some(s) => h.at.saturating_duration_since(s).as_secs_f64().min(sim.t),
                None => 0.0,
            };
            sim.truth.note(t, h.kind, h.text.clone(), Vec::new());
        }
        self.heard = ears.heard.len();
    }

    fn watch_processes(&mut self, sim: &mut Sim) {
        if let Some(status) = self.bringup.ended().map(str::to_string) {
            if !self.bringup_gone_noted {
                self.bringup_gone_noted = true;
                sim.truth.note(sim.t, "node", format!("robocar-bringup ended ({status})"), Vec::new());
                if !self.stopped_stack {
                    self.fatal = Some(format!("robocar-bringup ended by itself ({status}); see bringup.log"));
                }
            }
            return;
        }
        let now: BTreeMap<String, u32> = operator::nodes_of(self.bringup.pid()).into_iter().collect();
        let mut events: Vec<(String, &'static str, bool, u32)> = Vec::new();
        for (name, pid) in &now {
            if self.nodes.get(name) == Some(pid) {
                continue;
            }
            if self.known.insert(name.clone()) {
                // The first start is no event to judge.
                sim.truth.note(sim.t, "node", format!("{name} started (pid {pid})"), Vec::new());
            } else {
                events.push((name.clone(), "restarted by robocar-bringup", self.killed.remove(name), *pid));
            }
        }
        for (name, pid) in &self.nodes {
            if !now.contains_key(name) {
                events.push((name.clone(), "exited", self.killed.contains(name) || self.stopped_stack, *pid));
            }
        }
        for (node, what, expected, pid) in events {
            sim.truth.note(sim.t, "node", format!("{node} {what} (pid {pid}){}", if expected { "" } else { ", which the scenario did not cause" }), Vec::new());
            self.node_events.push(NodeEvent { t: sim.t, clock: sim.clock, node, what, expected });
        }
        self.nodes = now;
    }

    /// While the scenario waits: is the stack ready to be driven?
    fn readiness(&mut self, sim: &mut Sim, ports: &mut Ports) {
        if !matches!(self.phase, Phase::Waiting) {
            return;
        }
        if !self.status_asked {
            self.status_asked = true;
            let _ = self.jobs.send(Job::Status);
        }
        let mut missing = Vec::new();
        for d in Device::ALL {
            if !ports.link(d).has_reader() {
                missing.push(format!("{} port not open", d.role()));
            }
        }
        {
            let e = self.ros.ears.lock().unwrap();
            let heard = |topic: &str| e.counts.get(topic).copied().unwrap_or(0) > 0;
            for topic in ["scan", "odom", "fix", "detections", "safety/status", "nav/status"] {
                if !heard(topic) {
                    missing.push(format!("nothing on {topic}"));
                }
            }
            if e.nav.as_ref().is_some_and(|n| !n.fix) {
                missing.push("the navigator has no fix".into());
            }
            if !self.scenario.stack.skip_camera_ready && !e.calibration.as_deref().is_some_and(|c| c.contains("(from the floor)")) {
                missing.push("the camera has not found the floor".into());
            }
        }
        if !self.web_up {
            missing.push("the website does not answer".into());
        }
        self.waiting_for = missing.join("; ");
        if !self.quiet && sim.clock >= self.next_progress {
            self.next_progress += 5.0;
            eprintln!("waiting for the stack ({:.0} s): {}", sim.clock, if missing.is_empty() { "ready" } else { &self.waiting_for });
        }
        if !missing.is_empty() {
            return;
        }
        if self.autostart {
            self.phase = Phase::Uploading;
            let format = self.scenario.stack.route_format;
            self.ask(sim, WebCall { what: "upload".into(), route: Some(self.route_name.clone()), speed: None, target: None, format, expect: None });
        } else {
            self.begin(sim);
        }
    }

    fn sample(&mut self, sim: &Sim) -> io::Result<()> {
        let e = self.ros.ears.lock().unwrap();
        let nav = e.nav.clone().unwrap_or_default();
        let s = e.safety.clone().unwrap_or_default();
        let (cmd_v, cmd_steer) = e.cmd_vel.unwrap_or((f64::NAN, f64::NAN));
        let num = |v: f64| if v.is_finite() { format!("{v:.3}") } else { String::new() };
        writeln!(
            self.csv,
            "{:.2},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
            sim.t,
            nav.mode,
            s.state,
            s.source,
            num(s.requested),
            num(cmd_v),
            num(s.limit),
            num(cmd_steer),
            num(s.person_distance),
            s.estop as u8,
            e.detections.0,
            e.detections.1,
            e.detections.2,
            (e.detections.3 > 0.0) as u8,
            e.depth_nearest.map(|d| format!("{d:.2}")).unwrap_or_default(),
            num(nav.cross_track),
        )
    }

    fn rates(&self, duration: f64) -> BTreeMap<&'static str, f64> {
        let e = self.ros.ears.lock().unwrap();
        e.counts.iter().map(|(topic, n)| (*topic, (n - self.counts_at_start.get(topic).copied().unwrap_or(0)) as f64 / duration.max(1e-9))).collect()
    }

    fn summary_json(&self, sim: &Sim, mode: DetectorMode, overrides: &StackConfig) -> String {
        let e = self.ros.ears.lock().unwrap();
        let rates: Vec<String> = self.rates_locked(&e.counts, sim.t).iter().map(|(k, v)| format!("{}:{}", json_string(k), json_number((*v * 100.0).round() / 100.0))).collect();
        let web: Vec<String> = self
            .web
            .iter()
            .map(|w| format!("{{\"t\":{},\"call\":{},\"status\":{},\"answer\":{},\"expected\":{},\"ok\":{},\"ms\":{}}}", json_number(w.t), json_string(&w.call), w.status, json_string(&w.answer), json_string(&w.expected), w.ok, json_number(w.ms.round())))
            .collect();
        let nodes: Vec<String> = self
            .node_events
            .iter()
            .filter(|n| n.what != "started")
            .map(|n| format!("{{\"t\":{},\"clock\":{},\"node\":{},\"what\":{},\"expected\":{}}}", json_number(n.t), json_number(n.clock), json_string(&n.node), json_string(n.what), n.expected))
            .collect();
        let rolls: Vec<String> = self.stop_marks.iter().map(|(t, what, odo)| format!("{{\"t\":{},\"what\":{},\"rolled\":{}}}", json_number(*t), json_string(what), json_number(Self::odometer(sim) - odo))).collect();
        let list = |v: &[&'static str]| v.iter().map(|s| json_string(s)).collect::<Vec<_>>().join(",");
        let over: Vec<String> = overrides.overrides.iter().map(|o| json_string(&o.what)).collect();
        let cam = &self.ros.camera;
        format!(
            "{{\"detector\":\"{}\",\"ready_after\":{},\"waiting_for\":{},\"rates\":{{{}}},\"modes_seen\":[{}],\"safety_seen\":[{}],\"final_mode\":{},\"final_safety\":{},\"web\":[{}],\"node_events\":[{}],\"rolled_after\":[{}],\"camera\":{{\"published\":{},\"skipped\":{},\"worst_ms\":{}}},\"overrides\":[{}]}}",
            mode.name(),
            self.ready_after.map(json_number).unwrap_or_else(|| "null".into()),
            json_string(&self.waiting_for),
            rates.join(","),
            list(&e.modes_seen),
            list(&e.states_seen),
            json_string(e.nav.as_ref().map(|n| n.mode).unwrap_or("")),
            json_string(e.safety.as_ref().map(|s| s.state).unwrap_or("")),
            web.join(","),
            nodes.join(","),
            rolls.join(","),
            cam.published.load(Ordering::Relaxed),
            cam.skipped.load(Ordering::Relaxed),
            json_number(cam.worst_us.load(Ordering::Relaxed) as f64 / 1000.0),
            over.join(","),
        )
    }

    fn rates_locked(&self, counts: &BTreeMap<&'static str, u64>, duration: f64) -> BTreeMap<&'static str, f64> {
        counts.iter().map(|(topic, n)| (*topic, (n - self.counts_at_start.get(topic).copied().unwrap_or(0)) as f64 / duration.max(1e-9))).collect()
    }
}

impl Companion for Stack<'_> {
    fn after_step(&mut self, sim: &mut Sim, ports: &mut Ports, actions: &[Action]) -> io::Result<bool> {
        for a in actions {
            self.act(sim, a)?;
        }
        if sim.clock + 1e-9 >= self.next_shot {
            // Missed frames are not caught up with.
            self.next_shot = (self.next_shot + self.shot_period).max(sim.clock);
            if self.camera_on {
                self.ros.shoot(Shot { t: sim.t, pos: sim.car.pos, yaw: sim.car.yaw });
            }
        }
        while let Ok(d) = self.done.try_recv() {
            self.web_done(sim, d);
        }
        if sim.clock + 1e-9 >= self.next_slow {
            self.next_slow += 0.1;
            self.drain_heard(sim);
            self.watch_processes(sim);
            if sim.started() {
                self.sample(sim)?;
            } else {
                self.readiness(sim, ports);
            }
        }
        Ok(self.fatal.is_none())
    }

    fn judge(&mut self, sim: &mut Sim, verdict: &mut Verdict) {
        self.drain_heard(sim);
        let c = &self.scenario.criteria;
        let mut check = |name: &'static str, passed: bool, detail: String| verdict.checks.push(Check { name, passed, detail });
        if let Some(why) = &self.fatal {
            check("stack", false, why.clone());
        }
        if !sim.started() {
            check("stack_ready", false, format!("the stack was not ready within {} s: {}", self.scenario.stack.ready_timeout, self.waiting_for));
            return;
        }
        for w in &self.web {
            check("web", w.ok, format!("at {:.2} s {} -> {} \"{}\" in {:.0} ms (expected: {})", w.t, w.call, w.status, w.answer, w.ms, w.expected));
        }
        for (t, call) in self.pending.values() {
            check("web", false, format!("at {t:.2} s {}: no answer by the end of the run", Action::Web(call.clone()).describe()));
        }
        let (final_mode, final_safety, modes, states) = {
            let e = self.ros.ears.lock().unwrap();
            (e.nav.as_ref().map(|n| n.mode).unwrap_or("unknown"), e.safety.as_ref().map(|s| s.state).unwrap_or("unknown"), e.modes_seen.clone(), e.states_seen.clone())
        };
        if let Some(want) = &c.final_mode {
            check("final_mode", final_mode == want, format!("the navigator ended in '{final_mode}' (governor: '{final_safety}'); wanted '{want}'"));
        }
        for want in &c.saw_mode {
            check("saw_mode", modes.iter().any(|m| m == want), format!("navigator modes seen: {}; wanted '{want}'", modes.join(", ")));
        }
        for want in &c.saw_safety {
            check("saw_safety", states.iter().any(|s| s == want), format!("governor states seen: {}; wanted '{want}'", states.join(", ")));
        }
        let unexpected: Vec<String> = self.node_events.iter().filter(|n| !n.expected).map(|n| format!("{} {} at {:.1} s", n.node, n.what, n.t)).collect();
        let expected = self.node_events.iter().filter(|n| n.expected).count();
        if !c.allow_restarts || !unexpected.is_empty() {
            check(
                "nodes_stay_up",
                unexpected.is_empty() || c.allow_restarts,
                if unexpected.is_empty() { format!("no node exited or restarted by itself ({expected} scripted)") } else { unexpected.join("; ") },
            );
        }
        let rates = self.rates(sim.t);
        for (topic, want) in &c.min_rate {
            let got = rates.get(topic.as_str()).copied().unwrap_or(0.0);
            check("min_rate", got >= *want, format!("{topic}: {got:.1} messages a second over the run; wanted at least {want}"));
        }
        if let Some(limit) = c.max_roll_after_stop {
            for (t, what, odo) in &self.stop_marks {
                let rolled = Self::odometer(sim) - odo;
                check("max_roll_after_stop", rolled <= limit, format!("after '{what}' at {t:.2} s the car travelled {rolled:.2} m more; limit {limit} m"));
            }
        }
    }
}

/// The outcome of a run with the stack.
pub struct StackRun {
    pub report: RunReport,
    pub sim: Sim,
    pub mode: DetectorMode,
    /// What was not ready, if the scenario never started.
    pub waiting_for: String,
    /// Seconds from starting robocar-bringup to the stack being ready.
    pub ready_after: Option<f64>,
    pub overrides: String,
}

/// Run `scenario` against the real stack. Everything started is stopped before this
/// returns, also on an error.
pub fn run_stack(scenario: Scenario, opts: &StackOptions, stop: &AtomicBool) -> Result<StackRun, String> {
    let io_err = |what: &str, e: io::Error| format!("{what}: {e}");
    let dir = &opts.run_dir;
    for sub in ["dev", "routes", "calibration", "music"] {
        std::fs::create_dir_all(dir.join(sub)).map_err(|e| io_err(&dir.join(sub).display().to_string(), e))?;
    }
    let mode = opts.detector.unwrap_or(scenario.stack.detector);
    let mut ports = Ports::create(&dir.join("dev")).map_err(|e| io_err("creating the serial ports", e))?;
    let joystick = Joystick::create(&dir.join("js0")).map_err(|e| io_err("creating the controller", e))?;

    // The website's password: a file, as on the car (scripts/install-host.sh makes it).
    let token = format!("robocar-sim-{:08x}-{:04x}", std::process::id(), scenario.seed & 0xffff);
    let token_file = dir.join("web-token");
    std::fs::write(&token_file, format!("{token}\n")).and_then(|_| std::fs::set_permissions(&token_file, std::fs::Permissions::from_mode(0o600))).map_err(|e| io_err("writing the website password", e))?;
    let listen = format!("127.0.0.1:{}", opts.web_port);

    let shipped = std::fs::read_to_string(&opts.shipped_config).map_err(|e| io_err(&opts.shipped_config.display().to_string(), e))?;
    let config = configure(&shipped, &scenario, mode, dir, &ports, joystick.path(), &listen, opts.model.as_deref())?;
    let config_path = dir.join("robocar.toml");
    std::fs::write(&config_path, &config.text).map_err(|e| io_err("writing robocar.toml", e))?;
    let mut overrides = format!("# Differences from {} in this run ({} of them):\n", opts.shipped_config.display(), config.overrides.len());
    overrides.push_str(&config.report());
    if mode == DetectorMode::Model {
        overrides.push_str("environment: YVK_CPU=1    # detector = \"model\": let the detector's model run on a software Vulkan device\n");
    }
    std::fs::write(dir.join("overrides.txt"), &overrides).map_err(|e| io_err("writing overrides.txt", e))?;
    if !opts.quiet {
        eprint!("{overrides}");
    }

    let mut sim = Sim::new(scenario.clone());
    let ros = RosSide::start(Arc::new(sim.world.clone()), sim.camera.clone(), mode == DetectorMode::Oracle)?;

    let log_file = File::create(dir.join("bringup.log")).map_err(|e| io_err("bringup.log", e))?;
    let exe = opts.bin_dir.as_ref().map(|d| d.join("robocar-bringup")).unwrap_or_else(|| PathBuf::from("robocar-bringup"));
    let mut cmd = Command::new(&exe);
    cmd.arg("--config").arg(&config_path).stdin(Stdio::null()).stdout(log_file.try_clone().map_err(|e| io_err("bringup.log", e))?).stderr(log_file).env_remove("CAR_TOKEN").env_remove("ROBOCAR_CONFIG").process_group(0);
    if let Some(bin) = &opts.bin_dir {
        let path = std::env::var_os("PATH").unwrap_or_default();
        let mut dirs = vec![bin.clone()];
        dirs.extend(std::env::split_paths(&path));
        cmd.env("PATH", std::env::join_paths(dirs).map_err(|e| e.to_string())?);
    }
    if mode == DetectorMode::Model {
        cmd.env("YVK_CPU", "1");
    } else {
        cmd.env_remove("YVK_CPU");
    }
    let child = cmd.spawn().map_err(|e| format!("cannot start {}: {e} (build the workspace, or give --bin-dir)", exe.display()))?;
    let bringup = Bringup { child, exited: None };

    let (jobs, job_rx) = channel();
    let (done_tx, done) = channel();
    let web = Web::new(&listen, &token);
    std::thread::Builder::new().name("operator".into()).spawn(move || operator_thread(web, job_rx, done_tx)).map_err(|e| e.to_string())?;

    let mut csv = BufWriter::new(File::create(dir.join("stack.csv")).map_err(|e| io_err("stack.csv", e))?);
    writeln!(csv, "t,nav_mode,safety_state,driver,requested,cmd_speed,limit,cmd_steering,person_distance,estop,people,people_in_path,cones,model_looked,depth_nearest,nav_cross_track").map_err(|e| io_err("stack.csv", e))?;
    let has_web_events = scenario.timeline().iter().any(|(_, a)| matches!(a, Action::Web(_)));
    let route_name: String = scenario.name.chars().map(|c| if c.is_ascii_alphanumeric() { c.to_ascii_lowercase() } else { '_' }).collect();
    let mut stack = Stack {
        scenario: &scenario,
        quiet: opts.quiet,
        ros,
        bringup,
        joystick,
        jobs,
        done,
        pending: BTreeMap::new(),
        next_id: 1,
        web_up: false,
        status_asked: false,
        phase: Phase::Waiting,
        autostart: scenario.stack.autostart.unwrap_or(!scenario.route_latlon().is_empty() && !has_web_events),
        route_name,
        camera_on: true,
        shot_period: 1.0 / scenario.camera.fps.max(0.1),
        next_shot: 0.0,
        next_slow: 0.0,
        next_progress: 5.0,
        heard: 0,
        started: None,
        ready_after: None,
        waiting_for: String::new(),
        nodes: BTreeMap::new(),
        known: BTreeSet::new(),
        killed: BTreeSet::new(),
        stopped_stack: false,
        bringup_gone_noted: false,
        fatal: None,
        counts_at_start: BTreeMap::new(),
        csv,
        web: Vec::new(),
        node_events: Vec::new(),
        stop_marks: Vec::new(),
    };
    let mut log = RunLog::create(dir).map_err(|e| io_err("creating the run's log", e))?;
    let run_opts = RunOptions { start_on: None, wait_timeout: scenario.stack.ready_timeout, status: !opts.quiet, hold: true };
    let result = run_realtime_with(&mut sim, &mut ports, Some(&mut log), stop, &run_opts, &mut stack);
    // Whatever happened: stop the stack first.
    stack.bringup.stop();
    let _ = stack.csv.flush();
    let summary = stack.summary_json(&sim, mode, &config);
    let waiting_for = stack.waiting_for.clone();
    let ready_after = stack.ready_after;
    drop(stack);
    std::fs::write(dir.join("stack.json"), summary + "\n").map_err(|e| io_err("stack.json", e))?;
    let mut report = result.map_err(|e| io_err("running the scenario", e))?;
    if report.end == RunEnd::NobodyCame && waiting_for.is_empty() {
        report.end = RunEnd::Interrupted;
    }
    Ok(StackRun { report, sim, mode, waiting_for, overrides, ready_after })
}
