//! A scenario run against the real stack: the repo's own `robocar-bringup` starts the
//! repo's own node binaries with the shipped configuration (changed only where a
//! simulated car needs it, see [`configure`]), the simulator plays the car and its
//! devices in real time, and an operator drives through the website and the controller
//! as a person would.

use crate::operator::{self, Joystick, Web};
use crate::rig::{run_realtime_with, Companion, Ports, RunEnd, RunLog, RunOptions, RunReport};
use crate::ros::{RosSide, Shot, VISION_TOPIC};
use crate::scenario::{web_default_expect, Action, DetectorMode, Device, LineMode, Scenario, WebCall};
use crate::sim::Sim;
use crate::stackconf::StackConfig;
use crate::truth::{json_number, json_string, Check, Verdict};
use crate::vesc::MotorAction;
use std::collections::{BTreeMap, BTreeSet};
use std::fs::File;
use std::io::{self, BufWriter, Write};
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
    /// Instead of the scenario's `[stack] line`.
    pub line: Option<LineMode>,
}

/// The shipped configuration, changed for a simulated car. Everything changed is listed
/// in the result's `overrides`.
#[allow(clippy::too_many_arguments)]
pub fn configure(shipped: &str, scenario: &Scenario, mode: DetectorMode, dir: &Path, ports: &Ports, joystick: &Path, listen: &str, model: Option<&Path>) -> Result<StackConfig, String> {
    let text = |p: PathBuf| toml::Value::String(p.to_string_lossy().into_owned());
    let mut c = StackConfig::new(shipped);
    c.disable("oakd", "the camera is simulated: robocar-sim publishes oakd/rgb/image_raw and oakd/stereo/depth in its place")?;
    c.set_param("joy", "device", &text(joystick.to_path_buf()), "the controller is emulated: a FIFO of js_event records")?;
    c.set_param("audio", "listen", &toml::Value::String(listen.to_string()), "a port of this run's own, on the loopback interface")?;
    for (node, key, sub) in [
        ("audio", "music_dir", "music"),
        ("detector", "calibration_file", "calibration/camera.json"),
        ("detector", "line_colour_file", "calibration/line.json"),
        ("navigator", "steering_file", "calibration/steering.json"),
    ] {
        c.set_param(node, key, &text(dir.join(sub)), "kept in the run's directory")?;
    }
    if scenario.stack.line == LineMode::Oracle {
        c.set_param("detector", "line", &toml::Value::Boolean(false), "line = \"oracle\": robocar-sim publishes what an ideal line finder sees on track/line")?;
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
    Call { id: u64, call: WebCall },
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
            Job::Call { id, call } => (Some(id), web.drive(&call.what, call.speed)),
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
    Running,
}

/// A press of a recalibrate button, followed through the website's status.
#[derive(Debug, Clone)]
pub struct Recal {
    /// "line" or "camera".
    pub which: &'static str,
    /// Scenario time of the press.
    pub t: f64,
    /// The website's last word: phase and seconds since the press (to the end, once done).
    pub phase: String,
    pub seconds: f64,
    /// It said "no line" at some time.
    pub no_line: bool,
    /// Every phase the website showed, in order.
    pub said: Vec<String>,
    /// The website said done, at this scenario time.
    pub done_at: Option<f64>,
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
    recals: Vec<Recal>,
    next_status: f64,
    /// When the line's colour was first learnt (s since robocar-bringup was started),
    /// and the state it is in.
    colour_learnt_at: Option<f64>,
    colour_state: &'static str,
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
    stop_marks: Vec<StopMark>,
    stall: Stall,
    wait_for_model: bool,
}

/// Something was done to the stack that should stop the car: how far did it still go?
struct StopMark {
    t: f64,
    what: String,
    odometer: f64,
    /// Metres and seconds from then until the car first stood (None: it has not yet).
    rolled: Option<(f64, f64)>,
}

impl StopMark {
    /// "0.73 m in 1.00 s", or how far it has come if it never stood.
    fn outcome(&self, sim: &Sim) -> (f64, String) {
        match self.rolled {
            Some((m, s)) => (m, format!("the car stood after {m:.2} m and {s:.2} s")),
            None => {
                let m = Stack::odometer(sim) - self.odometer;
                (m, format!("the car never stood: {m:.2} m by the end of the run"))
            }
        }
    }
}

/// The car standing still while the stack asks the motor controller for a speed below the
/// lowest one it regulates (`s_pid_min_erpm`): the firmware brakes instead of creeping, and
/// the stack, which believes it is driving slowly, waits for a movement that never comes.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Stall {
    last_t: f64,
    /// Seconds in all, and of the stretch that is going on.
    pub total: f64,
    pub current: f64,
    /// The longest stretch: how long, when it began, and the speed asked for (ERPM).
    pub longest: f64,
    pub longest_from: f64,
    pub longest_erpm: f64,
    /// It was still going on when the run ended.
    pub at_end: bool,
}

impl Stall {
    fn observe(&mut self, sim: &Sim) {
        let dt = (sim.t - self.last_t).max(0.0);
        self.last_t = sim.t;
        let erpm = sim.vesc.speed_command();
        let asked_too_little = sim.vesc.action() == MotorAction::SpeedBelowMinimum && erpm != 0.0 && erpm.abs() < sim.vesc.cfg.s_pid_min_erpm;
        self.at_end = asked_too_little && sim.car.speed.abs() < 0.02;
        if !self.at_end {
            self.current = 0.0;
            return;
        }
        self.total += dt;
        self.current += dt;
        if self.current > self.longest {
            (self.longest, self.longest_from, self.longest_erpm) = (self.current, sim.t - self.current, erpm);
        }
    }
}

impl Stack<'_> {
    fn odometer(sim: &Sim) -> f64 {
        sim.truth.last.map(|s| s.odometer).unwrap_or(0.0)
    }

    fn ask(&mut self, sim: &mut Sim, call: WebCall) {
        let id = self.next_id;
        self.next_id += 1;
        self.pending.insert(id, (sim.t, call.clone()));
        if self.jobs.send(Job::Call { id, call }).is_err() {
            self.fatal = Some("the operator thread ended".into());
        }
    }

    fn act(&mut self, sim: &mut Sim, action: &Action) -> io::Result<()> {
        match action {
            Action::Web(call) => self.ask(sim, call.clone()),
            Action::Joy { throttle, steering, deadman, turbo, present } => {
                match present {
                    Some(false) => {
                        self.joystick.disconnect();
                        self.stop_marks.push(StopMark { t: sim.t, what: "controller gone".into(), odometer: Self::odometer(sim), rolled: None });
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
                    self.stop_marks.push(StopMark { t: sim.t, what: format!("{node} sent signal {signal}"), odometer: Self::odometer(sim), rolled: None });
                }
                None => {
                    sim.truth.note(sim.t, "node", format!("{node} was to be killed, but robocar-bringup runs no such node now"), Vec::new());
                    self.node_events.push(NodeEvent { t: sim.t, clock: sim.clock, node: node.clone(), what: "was not running when it was to be killed", expected: false });
                }
            },
            Action::StopStack => {
                operator::signal(self.bringup.pid(), libc::SIGTERM)?;
                self.stopped_stack = true;
                self.stop_marks.push(StopMark { t: sim.t, what: "stack stopped".into(), odometer: Self::odometer(sim), rolled: None });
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
            if let Ok(r) = &d.result {
                self.follow_recalibrations(sim, &r.body);
            }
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
        let which = match call.what.as_str() {
            "recalibrate_line" => Some("line"),
            "recalibrate_camera" => Some("camera"),
            _ => None,
        };
        if let (Some(which), true) = (which, ok) {
            // From now on the page is watched, as a person would watch it, until it says
            // how the recalibration ended.
            self.recals.push(Recal { which, t, phase: "sent".into(), seconds: 0.0, no_line: false, said: Vec::new(), done_at: None });
        }
    }

    /// What the website's status says about the recalibrations asked for.
    fn follow_recalibrations(&mut self, sim: &mut Sim, body: &str) {
        for i in 0..self.recals.len() {
            let r = &self.recals[i];
            if r.done_at.is_some() {
                continue;
            }
            // The status shows the last press of each button only.
            if self.recals[i + 1..].iter().any(|later| later.which == r.which) {
                continue;
            }
            let Some((phase, seconds)) = operator::recalibration(body, r.which) else { continue };
            let r = &mut self.recals[i];
            if phase != r.phase {
                sim.truth.note(sim.t, "recalibration", format!("{} recalibration pressed at {:.2} s: the website says \"{phase}\" after {seconds:.2} s", r.which, r.t), vec![("seconds", seconds)]);
            }
            r.no_line |= phase == "no line";
            if !r.said.contains(&phase) {
                r.said.push(phase.clone());
            }
            if phase == "done" {
                r.done_at = Some(sim.t);
            }
            (r.phase, r.seconds) = (phase, seconds);
        }
    }

    /// Whether a recalibration is being watched (the status is then asked for often).
    fn watching_recalibration(&self, sim: &Sim) -> bool {
        self.recals.iter().any(|r| r.done_at.is_none() && r.phase != "no answer" && sim.t - r.t < 60.0)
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
            for topic in ["scan", "odom", "detections", "safety/status", "nav/status", "track/line"] {
                if !heard(topic) {
                    missing.push(format!("nothing on {topic}"));
                }
            }
            if !self.scenario.stack.skip_camera_ready && !e.calibration.as_deref().is_some_and(|c| c.contains("(from the floor)")) {
                missing.push("the camera has not found the floor".into());
            }
            // The rest of the stack is up seconds before the model is: the first start
            // compiles its GPU kernels. A run with the model is about the model.
            if self.wait_for_model && e.detections.3 <= 0.0 {
                missing.push("the detector's model has not looked at a frame".into());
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
        self.begin(sim);
        if self.autostart {
            // The operator presses Start as the scenario's clock starts.
            self.ask(sim, WebCall { what: "start".into(), speed: None, expect: None });
        }
    }

    /// The line finder's colour calibration: when it was first learnt, in seconds since
    /// robocar-bringup was started (the stack starts cold: nothing learnt is kept from
    /// an earlier run).
    fn watch_colour(&mut self, sim: &mut Sim) {
        let state = self.ros.ears.lock().unwrap().line.as_ref().map(|l| l.colour_state).unwrap_or("");
        if state == "learnt" && self.colour_learnt_at.is_none() {
            self.colour_learnt_at = Some(sim.clock);
            sim.truth.note(sim.t, "line", format!("the line colour is learnt, {:.2} s after the stack was started from cold", sim.clock), vec![("learnt_after", sim.clock)]);
        }
        if !state.is_empty() {
            self.colour_state = state;
        }
    }

    fn sample(&mut self, sim: &Sim) -> io::Result<()> {
        let e = self.ros.ears.lock().unwrap();
        let nav = e.nav.clone().unwrap_or_default();
        let s = e.safety.clone().unwrap_or_default();
        let line = e.line.clone().unwrap_or_default();
        let (cmd_v, cmd_steer) = e.cmd_vel.unwrap_or((f64::NAN, f64::NAN));
        let num = |v: f64| if v.is_finite() { format!("{v:.3}") } else { String::new() };
        writeln!(
            self.csv,
            "{:.2},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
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
            line.found as u8,
            num(nav.line_offset),
            line.colour_state,
            num(nav.steering_trim),
            nav.steering_learnt as u8,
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
        let rolls: Vec<String> = self
            .stop_marks
            .iter()
            .map(|m| format!("{{\"t\":{},\"what\":{},\"rolled\":{},\"stood_after\":{}}}", json_number(m.t), json_string(&m.what), json_number(m.outcome(sim).0), m.rolled.map(|(_, s)| json_number(s)).unwrap_or_else(|| "null".into())))
            .collect();
        let list = |v: &[&'static str]| v.iter().map(|s| json_string(s)).collect::<Vec<_>>().join(",");
        let over: Vec<String> = overrides.overrides.iter().map(|o| json_string(&o.what)).collect();
        let cam = &self.ros.camera;
        let recals: Vec<String> = self
            .recals
            .iter()
            .map(|r| format!("{{\"which\":{},\"t\":{},\"phase\":{},\"seconds\":{},\"no_line\":{},\"done_at\":{}}}", json_string(r.which), json_number(r.t), json_string(&r.phase), json_number(r.seconds), r.no_line, r.done_at.map(json_number).unwrap_or_else(|| "null".into())))
            .collect();
        let line_frames = e.counts.get("track/line").copied().unwrap_or(0);
        let nav = e.nav.clone().unwrap_or_default();
        let line = format!(
            "{{\"mode\":\"{}\",\"frames\":{line_frames},\"found\":{},\"worst_ms\":{},\"colour_learnt_after\":{},\"colour_state\":{},\"recalibrations\":[{}],\"steering_trim\":{},\"steering_learnt\":{}}}",
            self.scenario.stack.line.name(),
            e.lines_found,
            json_number(e.line_worst_ms),
            self.colour_learnt_at.map(json_number).unwrap_or_else(|| "null".into()),
            json_string(self.colour_state),
            recals.join(","),
            json_number(nav.steering_trim),
            nav.steering_learnt,
        );
        format!(
            "{{\"detector\":\"{}\",\"line\":{line},\"stall\":{{\"total\":{},\"longest\":{},\"from\":{},\"erpm\":{},\"at_end\":{}}},\"ready_after\":{},\"waiting_for\":{},\"rates\":{{{}}},\"modes_seen\":[{}],\"safety_seen\":[{}],\"final_mode\":{},\"final_safety\":{},\"web\":[{}],\"node_events\":[{}],\"rolled_after\":[{}],\"camera\":{{\"published\":{},\"skipped\":{},\"worst_ms\":{}}},\"overrides\":[{}]}}",
            mode.name(),
            json_number((self.stall.total * 100.0).round() / 100.0),
            json_number((self.stall.longest * 100.0).round() / 100.0),
            json_number((self.stall.longest_from * 100.0).round() / 100.0),
            json_number(self.stall.longest_erpm.round()),
            self.stall.at_end,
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
        if sim.started() {
            self.stall.observe(sim);
            if sim.car.speed.abs() < 0.02 {
                let odometer = Self::odometer(sim);
                for m in self.stop_marks.iter_mut().filter(|m| m.rolled.is_none() && sim.t > m.t) {
                    m.rolled = Some((odometer - m.odometer, sim.t - m.t));
                }
            }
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
            self.watch_colour(sim);
            if sim.started() {
                self.sample(sim)?;
                // A person watching a recalibration on the page: it reloads every second;
                // the status is read four times a second to time it more finely.
                if self.watching_recalibration(sim) && sim.clock >= self.next_status && !self.status_asked {
                    self.next_status = sim.clock + 0.25;
                    self.status_asked = true;
                    let _ = self.jobs.send(Job::Status);
                }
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
        let (final_mode, final_safety, modes, states, said) = {
            let e = self.ros.ears.lock().unwrap();
            // How far the navigator's status lines got through the texts asked for.
            let mut said = 0;
            for h in e.heard.iter().filter(|h| h.kind == "nav") {
                if c.nav_said.get(said).is_some_and(|want| h.text.contains(want.as_str())) {
                    said += 1;
                }
            }
            if c.steering_learnt {
                let (learnt, trim) = e.nav.as_ref().map(|n| (n.steering_learnt, n.steering_trim)).unwrap_or((false, 0.0));
                check("steering_learnt", learnt, format!("the navigator's steering trim is {:.2} degrees, {}", trim.to_degrees(), if learnt { "learnt" } else { "still being learnt" }));
            }
            (e.nav.as_ref().map(|n| n.mode).unwrap_or("unknown"), e.safety.as_ref().map(|s| s.state).unwrap_or("unknown"), e.modes_seen.clone(), e.states_seen.clone(), said)
        };
        if !c.nav_said.is_empty() {
            let detail = match c.nav_said.get(said) {
                Some(missing) => format!("the navigator's status never said \"{missing}\" ({said} of {} texts came, in order)", c.nav_said.len()),
                None => format!("the navigator's status said all {} texts, in order", c.nav_said.len()),
            };
            check("nav_said", said == c.nav_said.len(), detail);
        }
        if let Some(want) = &c.final_mode {
            check("final_mode", final_mode == want, format!("the navigator ended in '{final_mode}' (governor: '{final_safety}'); wanted '{want}'"));
        }
        if let Some(want) = &c.final_safety {
            check("final_safety", final_safety == want, format!("the governor ended in '{final_safety}' (navigator: '{final_mode}'); wanted '{want}'"));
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
        for m in &self.stop_marks {
            let (rolled, outcome) = m.outcome(sim);
            sim.truth.note(sim.t, "roll", format!("after '{}' at {:.2} s {outcome}", m.what, m.t), vec![("rolled", rolled)]);
            if let Some(limit) = c.max_roll_after_stop {
                check("max_roll_after_stop", rolled <= limit && m.rolled.is_some(), format!("after '{}' at {:.2} s {outcome}; limit {limit} m", m.what, m.t));
            }
        }
        if let Some(limit) = c.recalibrated_within {
            for r in &self.recals {
                let detail = match r.done_at {
                    Some(_) => format!("{} pressed at {:.2} s: the website said done after {:.2} s{}; allowed {limit} s", r.which, r.t, r.seconds, if r.no_line { " (it said \"no line\" on the way)" } else { "" }),
                    None => format!("{} pressed at {:.2} s: the website's last word was \"{}\" after {:.2} s; allowed {limit} s", r.which, r.t, r.phase, r.seconds),
                };
                check("recalibrated_within", r.done_at.is_some() && r.seconds <= limit, detail);
            }
            if self.recals.is_empty() {
                check("recalibrated_within", false, "the website never took a press of a recalibrate button".into());
            }
        }
        for want in &c.recalibration_said {
            let by = self.recals.iter().find(|r| r.said.contains(want));
            let all: Vec<String> = self.recals.iter().map(|r| format!("{}: {}", r.which, r.said.join(", "))).collect();
            check("recalibration_said", by.is_some(), format!("wanted \"{want}\"; the website showed {}", if all.is_empty() { "no recalibration".into() } else { all.join("; ") }));
        }
        let s = &self.stall;
        if s.total > 0.0 {
            sim.truth.note(
                sim.t,
                "stall",
                format!(
                    "the car stood for {:.1} s in all while a speed below the motor controller's minimum was asked for; longest {:.1} s from {:.1} s at {:.0} ERPM{}",
                    s.total,
                    s.longest,
                    s.longest_from,
                    s.longest_erpm,
                    if s.at_end { ", and so the run ended" } else { "" }
                ),
                vec![("total", s.total), ("longest", s.longest), ("from", s.longest_from), ("erpm", s.longest_erpm)],
            );
        }
        if let Some(limit) = c.max_stall {
            check("max_stall", s.longest <= limit, format!("longest time standing with a speed below the motor controller's minimum asked for: {:.1} s (from {:.1} s, {:.0} ERPM); allowed {limit} s", s.longest, s.longest_from, s.longest_erpm));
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
    pub stall: Stall,
    /// The farthest the car went on after something that should have stopped it (a node
    /// killed, the controller gone, the stack stopped), m.
    pub rolled: Option<f64>,
    /// The presses of recalibrate buttons and how they ended.
    pub recals: Vec<Recal>,
    /// Seconds from starting robocar-bringup (cold) to the line colour being learnt.
    pub colour_learnt_after: Option<f64>,
}

/// Run `scenario` against the real stack. Everything started is stopped before this
/// returns, also on an error.
pub fn run_stack(scenario: Scenario, opts: &StackOptions, stop: &AtomicBool) -> Result<StackRun, String> {
    let io_err = |what: &str, e: io::Error| format!("{what}: {e}");
    let dir = &opts.run_dir;
    for sub in ["dev", "calibration", "music"] {
        std::fs::create_dir_all(dir.join(sub)).map_err(|e| io_err(&dir.join(sub).display().to_string(), e))?;
    }
    let mut scenario = scenario;
    if let Some(line) = opts.line {
        scenario.stack.line = line;
    }
    let mode = opts.detector.unwrap_or(scenario.stack.detector);
    let mut ports = Ports::create(&dir.join("dev")).map_err(|e| io_err("creating the serial ports", e))?;
    let joystick = Joystick::create(&dir.join("js0")).map_err(|e| io_err("creating the controller", e))?;

    let listen = format!("127.0.0.1:{}", opts.web_port);

    let shipped = std::fs::read_to_string(&opts.shipped_config).map_err(|e| io_err(&opts.shipped_config.display().to_string(), e))?;
    let config = configure(&shipped, &scenario, mode, dir, &ports, joystick.path(), &listen, opts.model.as_deref())?;
    let config_path = dir.join("robocar.toml");
    std::fs::write(&config_path, &config.text).map_err(|e| io_err("writing robocar.toml", e))?;
    let mut overrides = format!("# Differences from {} in this run ({} of them):\n", opts.shipped_config.display(), config.overrides.len());
    overrides.push_str(&config.report());
    // The detector's model runs on Vulkan and refuses a software device (Mesa's lavapipe),
    // which is all a machine without a GPU has: YVK_CPU=1 lets it, and lavapipe's small
    // uniform buffers need YVK_UBO=0. Whoever sets YVK_CPU decides for themselves (0 on a
    // machine with a GPU).
    let software_gpu: &[(&str, &str)] = if mode == DetectorMode::Model && std::env::var_os("YVK_CPU").is_none() { &[("YVK_CPU", "1"), ("YVK_UBO", "0")] } else { &[] };
    if !software_gpu.is_empty() {
        overrides.push_str("environment: YVK_CPU=1 YVK_UBO=0    # detector = \"model\": let the detector's model run on a software Vulkan device (lavapipe)\n");
    }
    std::fs::write(dir.join("overrides.txt"), &overrides).map_err(|e| io_err("writing overrides.txt", e))?;
    if !opts.quiet {
        eprint!("{overrides}");
    }

    let mut sim = Sim::new(scenario.clone());
    let photo = sim.camera.load_person_photo()?;
    if mode == DetectorMode::Model && !photo && !scenario.world.persons.is_empty() {
        return Err("detector = \"model\" and people in the scenario: the model only recognises people it gets a photograph of (--person-photo, or person_photo under [camera])".into());
    }
    let ros = RosSide::start(Arc::new(sim.world.clone()), sim.camera.clone(), mode == DetectorMode::Oracle, scenario.stack.line == LineMode::Oracle)?;
    ros.model_on.store(scenario.stack.model_at_start, Ordering::Relaxed);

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
    for (name, value) in software_gpu {
        cmd.env(name, value);
    }
    let child = cmd.spawn().map_err(|e| format!("cannot start {}: {e} (build the workspace, or give --bin-dir)", exe.display()))?;
    let bringup = Bringup { child, exited: None };

    let (jobs, job_rx) = channel();
    let (done_tx, done) = channel();
    let web = Web::new(&listen);
    std::thread::Builder::new().name("operator".into()).spawn(move || operator_thread(web, job_rx, done_tx)).map_err(|e| e.to_string())?;

    let mut csv = BufWriter::new(File::create(dir.join("stack.csv")).map_err(|e| io_err("stack.csv", e))?);
    writeln!(csv, "t,nav_mode,safety_state,driver,requested,cmd_speed,limit,cmd_steering,person_distance,estop,people,people_in_path,cones,model_looked,depth_nearest,line_found,line_offset,colour_state,steering_trim,steering_learnt").map_err(|e| io_err("stack.csv", e))?;
    let has_web_events = scenario.timeline().iter().any(|(_, a)| matches!(a, Action::Web(_)));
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
        autostart: scenario.stack.autostart.unwrap_or(scenario.track.is_some() && !has_web_events),
        recals: Vec::new(),
        next_status: 0.0,
        colour_learnt_at: None,
        colour_state: "",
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
        stall: Stall::default(),
        wait_for_model: mode == DetectorMode::Model,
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
    let stall = stack.stall;
    let rolled = stack.stop_marks.iter().map(|m| m.outcome(&sim).0).reduce(f64::max);
    let (recals, colour_learnt_after) = (stack.recals.clone(), stack.colour_learnt_at);
    drop(stack);
    std::fs::write(dir.join("stack.json"), summary + "\n").map_err(|e| io_err("stack.json", e))?;
    let mut report = result.map_err(|e| io_err("running the scenario", e))?;
    if report.end == RunEnd::NobodyCame && waiting_for.is_empty() {
        report.end = RunEnd::Interrupted;
    }
    Ok(StackRun { report, sim, mode, waiting_for, overrides, ready_after, stall, rolled, recals, colour_learnt_after })
}
