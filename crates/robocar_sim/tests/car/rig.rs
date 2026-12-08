//! The whole car as the app wires it (`robocar_android`'s `app::start` and `workers`): `Car`
//! with the `Simulator`, the simulated VESC driven through `Car::run_vesc`, the simulated
//! sensors fed by the simulator's own thread, the real camera's frames through
//! `Simulator::for_car`, the controller repeated every 50 ms, the emergency stop's taps
//! shared by the screen and the website (`robocar_audio::web::EstopTaps`, released 3 s
//! after the last tap), the app going to the background, a real VESC plugged in.
//!
//! All of it runs on a [`VirtualClock`]: the car's threads take turns on simulated time,
//! so a run is the same every time and takes as long as its computation. The test's own
//! thread is the clock's first: it plays the person with the phone, and every 10 ms of
//! simulated time it reads the simulated car's true state and checks the rules that must
//! always hold ([`Watch`]).

#![allow(dead_code)]

use robocar_audio::web::EstopTaps;
use robocar_autonomy::audio_policy::Mood;
use robocar_autonomy::codes::{nav as nav_mode, safety as safety_state};
use robocar_autonomy::geo::{LatLon, LocalFrame};
use robocar_autonomy::route::Route;
use robocar_autonomy::safety::stopping_speed;
use robocar_core::car::{Car, Dirs};
use robocar_core::config::Config;
use robocar_core::drive::{Drive, DriveSnapshot};
use robocar_core::msgs::{Detection, Detections, Fix, Gamepad};
use robocar_core::platform::{AudioSink, Clock, VescTransport};
use robocar_core::safety::{visible_along_arc, CameraView};
use robocar_hw::vesc::{self as proto, Command, Decoder, Values};
use robocar_sim::clock::VirtualClock;
use robocar_sim::engine::Engine;
use robocar_sim::vesc::Motor;
use robocar_sim::world::{Kind, Obstacle};
use robocar_sim::{Hooks, SimConfig, Simulator, WithSimulator};
use std::io;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::Duration;

/// Where the simulated world's (0, 0) is: a car park on the UCSD campus.
pub const START: (f64, f64) = (32.8801, -117.2340);
/// The test's step: it reads the true state this often, s.
pub const STEP: f64 = 0.01;
/// From the emergency stop engaged to the VESC told to stop, at most: the next control
/// cycle (50 ms), the VESC loop's wait (10 ms), the USB to the VESC (the car model's 20 ms),
/// and a step of the test.
pub const ESTOP_LATENCY: f64 = 0.05 + 0.01 + 0.02 + STEP;

pub fn local() -> LocalFrame {
    LocalFrame::new(LatLon::new(START.0, START.1))
}

pub fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|p| p.into_inner())
}

/// What the car says, and when (simulated s).
pub struct Voice {
    clock: Arc<VirtualClock>,
    pub said: Mutex<Vec<(f64, String)>>,
    pub moods: Mutex<Vec<Mood>>,
}

impl AudioSink for Voice {
    fn announce(&self, text: &str) {
        let t = self.clock.elapsed().as_secs_f64();
        let mut s = lock(&self.said);
        // Bounded (an hour's soak): the oldest go.
        if s.len() >= 2000 {
            s.drain(..1000);
        }
        s.push((t, text.to_string()));
    }
    fn set_mood(&self, m: Mood) {
        let mut v = lock(&self.moods);
        if v.len() >= 2000 {
            v.drain(..1000);
        }
        v.push(m);
    }
    fn tick(&self) {}
}

impl Voice {
    pub fn said(&self, what: &str) -> bool {
        lock(&self.said).iter().any(|(_, s)| s.contains(what))
    }
    pub fn said_after(&self, t: f64, what: &str) -> bool {
        lock(&self.said).iter().any(|(at, s)| *at >= t && s.contains(what))
    }
}

/// What the phone itself gives the car: the person in front of the real camera, the
/// controller, the app in the foreground or not.
#[derive(Clone, Debug)]
pub struct Inputs {
    /// The real camera sees somebody this far ahead in the path, m.
    pub person: Option<f32>,
    /// LB held, the left stick's y and the right stick's x (-1..1), RB (turbo).
    pub stick: Option<(f32, f32)>,
    pub turbo: bool,
    /// B pressed (the app sends it with the next controller state, then lets go).
    pub press_b: bool,
    /// A controller is connected.
    pub pad: bool,
    /// The real camera delivers frames, and its model runs.
    pub camera: bool,
    pub model: bool,
    /// The app is in the background (no camera, no controller).
    pub paused: bool,
}

impl Default for Inputs {
    fn default() -> Self {
        Inputs { person: None, stick: None, turbo: false, press_b: false, pad: true, camera: true, model: true, paused: false }
    }
}

/// The simulated car's state at one step.
#[derive(Clone, Debug)]
pub struct Sample {
    pub t: f64,
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    pub v: f64,
    /// The VESC's speed set-point (m/s; None: the motor is free).
    pub setpoint: Option<f64>,
    pub servo: f64,
    pub gap: f64,
    pub mode: u8,
    pub safety: u8,
    pub estop: bool,
    pub source: String,
}

/// A real VESC on USB: answers telemetry, records what it is told, can be unplugged.
pub struct RealVesc {
    clock: Arc<dyn Clock>,
    dec: Decoder,
    inbox: Vec<u8>,
    pub told: Arc<Mutex<Vec<Command>>>,
    pub unplug: Arc<AtomicBool>,
}

impl VescTransport for RealVesc {
    fn write_all(&mut self, data: &[u8]) -> io::Result<()> {
        for p in self.dec.push(data) {
            if let Some(c) = Command::parse(&p) {
                if c == Command::GetValues {
                    self.inbox.extend(proto::encode(&Values { voltage_input: 12.4, ..Default::default() }.payload()));
                }
                lock(&self.told).push(c);
            }
        }
        Ok(())
    }
    fn read(&mut self, buf: &mut [u8], timeout: Duration) -> io::Result<usize> {
        if self.unplug.load(Ordering::SeqCst) {
            return Err(io::Error::other("unplugged"));
        }
        if self.inbox.is_empty() {
            self.clock.sleep(timeout);
            return Ok(0);
        }
        let n = buf.len().min(self.inbox.len());
        buf[..n].copy_from_slice(&self.inbox[..n]);
        self.inbox.drain(..n);
        Ok(n)
    }
}

/// How a rig is made.
#[derive(Clone)]
pub struct Opts {
    pub core: Config,
    pub sim: SimConfig,
    pub routes: Vec<(String, Vec<(f64, f64)>)>,
    /// The steering's saved trim and gain ("trim gain").
    pub steering_file: Option<String>,
    /// Keep a sample every this many steps (0: none).
    pub trace_every: usize,
    /// The real camera's frame rate, Hz.
    pub fps: f64,
}

impl Default for Opts {
    fn default() -> Self {
        Opts { core: Config::default(), sim: at_start(), routes: Vec::new(), steering_file: None, trace_every: 1, fps: 20.0 }
    }
}

/// The simulator starting at `START`, facing east, with 0.5 m of GPS noise.
pub fn at_start() -> SimConfig {
    SimConfig { start_lat: Some(START.0), start_lon: Some(START.1), start_heading: Some(90.0), gps_noise: 0.5, ..SimConfig::default() }
}

pub struct Rig {
    pub clock: Arc<VirtualClock>,
    pub car: Arc<Car>,
    pub sim: Arc<Simulator>,
    pub voice: Arc<Voice>,
    pub taps: Arc<EstopTaps>,
    pub inputs: Arc<Mutex<Inputs>>,
    pub dir: tempfile::TempDir,
    pub opts: Opts,
    pub trace: Vec<Sample>,
    pub watch: Watch,
    pub last: Option<Sample>,
    pub snap: DriveSnapshot,
    steps: u64,
    real: Option<Plugged>,
}

/// A real VESC plugged in: what it was told, and its unplug switch.
type Plugged = (Arc<Mutex<Vec<Command>>>, Arc<AtomicBool>);

impl Rig {
    pub fn new(opts: Opts) -> Rig {
        let clock = VirtualClock::new();
        let dir = tempfile::tempdir().unwrap();
        let dirs = Dirs { routes: dir.path().join("routes"), data: dir.path().join("data") };
        std::fs::create_dir_all(&dirs.routes).unwrap();
        std::fs::create_dir_all(&dirs.data).unwrap();
        if let Some(text) = &opts.steering_file {
            std::fs::write(dirs.data.join("steering.txt"), text).unwrap();
        }
        for (name, pts) in &opts.routes {
            let wps = pts.iter().map(|&(x, y)| local().to_global(x, y)).collect();
            std::fs::write(dirs.routes.join(format!("{name}.gpx")), Route::new(name, wps).to_gpx()).unwrap();
        }
        let voice = Arc::new(Voice { clock: clock.clone(), said: Mutex::default(), moods: Mutex::default() });
        let car = Car::start_on(opts.core.clone(), dirs.clone(), voice.clone(), clock.clone());
        let taps = Arc::new(EstopTaps::default());
        let hooks = {
            let (car, taps, clock) = (car.clone(), taps.clone(), clock.clone());
            Hooks { engage_estop: Box::new(move || taps.engage_with(clock.now(), || car.set_estop(true))), field_at: Box::new(|_, _| None) }
        };
        let sim = Simulator::new(car.clone(), opts.sim.clone(), opts.core.vesc.clone(), dirs.routes.clone(), hooks);
        sim.spawn();
        let inputs = Arc::new(Mutex::new(Inputs::default()));
        // The app's threads: the camera's frames, and the controller's state every 50 ms.
        {
            let (car, sim, inputs, c) = (car.clone(), sim.clone(), inputs.clone(), clock.clone());
            let period = Duration::from_secs_f64(1.0 / opts.fps.max(1.0));
            clock
                .spawn(
                    "camera",
                    Box::new(move || loop {
                        let i = lock(&inputs).clone();
                        if i.camera && !i.paused {
                            let objects = match i.person {
                                Some(d) => vec![Detection { class_name: "person".into(), score: 0.9, x1: 0.0, y1: 0.0, x2: 10.0, y2: 10.0, distance: d, bearing: 0.0, x: d + 0.4, y: 0.0, in_path: true, distance_sigma: f32::NAN, range_method: Default::default(), ground_distance: f32::NAN }],
                                None => Vec::new(),
                            };
                            let frame = Detections { stamp: c.now(), width: 640, height: 480, inference_ms: if i.model { 50.0 } else { 0.0 }, objects };
                            if let Some(d) = sim.for_car(&frame) {
                                car.on_detections(&d);
                            }
                        }
                        c.sleep(period);
                    }),
                )
                .unwrap();
        }
        {
            let (car, inputs, c) = (car.clone(), inputs.clone(), clock.clone());
            clock
                .spawn(
                    "controller",
                    Box::new(move || loop {
                        let pad = {
                            let mut i = lock(&inputs);
                            let b = std::mem::take(&mut i.press_b);
                            if i.pad && !i.paused {
                                let mut p = Gamepad { connected: true, b, stamp: Some(c.now()), ..Default::default() };
                                if let Some((y, x)) = i.stick {
                                    p.lb = true;
                                    p.rb = i.turbo;
                                    p.left_y = y;
                                    p.right_x = x;
                                }
                                Some(p)
                            } else {
                                None
                            }
                        };
                        if let Some(p) = pad {
                            car.on_gamepad(p);
                        }
                        c.sleep(Duration::from_millis(50));
                    }),
                )
                .unwrap();
        }
        let watch = Watch::new(&opts);
        Rig { clock, car, sim, voice, taps, inputs, dir, opts, trace: Vec::new(), watch, last: None, snap: DriveSnapshot::default(), steps: 0, real: None }
    }

    /// The simulated time, s.
    pub fn t(&self) -> f64 {
        self.clock.elapsed().as_secs_f64()
    }

    /// The website's view of the car (the app's `WithSimulator`).
    pub fn web(&self) -> WithSimulator<Arc<Car>> {
        WithSimulator { drive: self.car.clone(), sim: self.sim.clone() }
    }

    pub fn input(&self, f: impl FnOnce(&mut Inputs)) {
        f(&mut lock(&self.inputs));
    }

    /// The controller: LB held, the sticks at (throttle, steering), or let go (None).
    pub fn stick(&mut self, s: Option<(f32, f32)>) {
        self.input(|i| i.stick = s);
        self.watch.stick_changed(self.t(), s, lock(&self.inputs).turbo);
    }

    pub fn turbo(&mut self, on: bool) {
        self.input(|i| i.turbo = on);
        let s = lock(&self.inputs).stick;
        self.watch.stick_changed(self.t(), s, on);
    }

    /// No VESC on the USB: the app's USB loop tells the simulator.
    pub fn no_vesc(&self) {
        self.sim.set_real_vesc(false);
    }

    /// Turn the simulator on (no VESC), as the screen's button does.
    pub fn sim_on(&mut self, route: Option<&str>) -> Result<String, String> {
        self.no_vesc();
        let r = self.sim.action("on", route);
        self.watch.estop_expected(self.t());
        r
    }

    /// A tap on the screen's or the website's emergency stop (they share the taps).
    pub fn estop_tap(&mut self) {
        let car = self.car.clone();
        self.taps.engage_with(self.clock.now(), || car.set_estop(true));
        self.watch.estop_expected(self.t());
    }

    /// Release, on the screen or the website: refused within 3 s of the last tap (which a
    /// refusal is, too), and from the website while the app is in the background.
    pub fn release(&mut self) -> bool {
        if lock(&self.inputs).paused {
            return false;
        }
        let car = self.car.clone();
        let done = self.taps.release_with(self.clock.now(), || car.set_estop(false)).is_some();
        if done {
            self.watch.released(self.t());
        }
        done
    }

    /// B on the controller.
    pub fn press_b(&mut self) {
        self.input(|i| i.press_b = true);
    }

    /// Release the stop directly (`Car::set_estop`, as the lifecycle and the tests do).
    pub fn release_now(&mut self) {
        self.car.set_estop(false);
        self.watch.released(self.t());
    }

    /// The app goes to the background (engages the stop) or comes back.
    pub fn pause_app(&mut self, paused: bool) {
        let was = lock(&self.inputs).paused;
        self.input(|i| i.paused = paused);
        if paused && !was {
            self.car.set_estop(true);
            self.watch.estop_expected(self.t());
        }
    }

    /// A website or screen command for the navigator.
    pub fn command(&mut self, c: &str) {
        self.car.command(c).unwrap();
        if let Some(v) = c.strip_prefix("speed ").and_then(|v| v.trim().parse::<f64>().ok()) {
            self.watch.nav_speed = self.watch.nav_speed.max(v);
        }
    }

    /// Plug a real VESC in: the USB loop tells the simulator (which ends the simulation,
    /// with the stop engaged) and opens the real link.
    pub fn plug_real_vesc(&mut self) {
        self.sim.set_real_vesc(true);
        self.watch.estop_expected(self.t());
        let told = Arc::new(Mutex::new(Vec::new()));
        let unplug = Arc::new(AtomicBool::new(false));
        let (car, t, u, c) = (self.car.clone(), told.clone(), unplug.clone(), self.clock.clone());
        self.clock
            .spawn(
                "usb-vesc",
                Box::new(move || {
                    let mut link = RealVesc { clock: c, dec: Decoder::default(), inbox: Vec::new(), told: t, unplug: u };
                    let _ = car.run_vesc(&mut link);
                }),
            )
            .unwrap();
        self.real = Some((told, unplug));
    }

    pub fn real_told(&self) -> Vec<Command> {
        self.real.as_ref().map(|(t, _)| lock(t).clone()).unwrap_or_default()
    }

    pub fn unplug_real_vesc(&mut self) {
        if let Some((_, u)) = self.real.take() {
            u.store(true, Ordering::SeqCst);
        }
        self.run(0.1);
        self.no_vesc();
    }

    /// The simulated world (while simulating).
    pub fn engine<R>(&self, f: impl FnOnce(&mut Engine) -> R) -> Option<R> {
        let e = self.sim.engine()?;
        let mut g = lock(&e);
        Some(f(&mut g))
    }

    /// Put an obstacle in the simulated world.
    pub fn place(&mut self, o: Obstacle) {
        self.engine(|e| e.place(o)).expect("simulating");
    }

    /// Run for `secs` of simulated time, checking.
    pub fn run(&mut self, secs: f64) {
        let end = self.t() + secs;
        while self.t() < end - 1e-9 {
            self.step();
        }
    }

    /// Run until `f` holds (true) or `secs` have gone by (false).
    pub fn run_until(&mut self, secs: f64, mut f: impl FnMut(&Rig) -> bool) -> bool {
        let end = self.t() + secs;
        while self.t() < end - 1e-9 {
            if f(self) {
                return true;
            }
            self.step();
        }
        f(self)
    }

    /// One step: the car's threads run 10 ms, then the true state is read and checked.
    pub fn step(&mut self) {
        self.clock.sleep(Duration::from_secs_f64(STEP));
        self.steps += 1;
        let t = self.t();
        let snap = self.car.snapshot();
        let world = self.engine(|e| {
            let p = e.physics();
            let (motor, servo) = e.commanded();
            let setpoint = match motor {
                Motor::Speed(v) => Some(v),
                Motor::Coast => None,
            };
            (p.pose, p.v, setpoint, servo, e.gap(), e.collisions(), e.obstacle_list().to_vec(), e.t())
        });
        let Some((pose, v, setpoint, servo, gap, collisions, obstacles, et)) = world else {
            self.watch.not_simulating(t, &snap);
            self.snap = snap;
            self.last = None;
            return;
        };
        let s = Sample { t, x: pose.x, y: pose.y, yaw: pose.yaw, v, setpoint, servo, gap, mode: snap.mode, safety: snap.safety_state, estop: snap.estop, source: snap.source.clone() };
        let inputs = lock(&self.inputs).clone();
        let screen = (self.steps % 100 == 0).then(|| self.car.screen_lines());
        self.watch.check(&s, &snap, &inputs, screen.as_deref(), collisions, &obstacles, et);
        if self.opts.trace_every > 0 && self.steps % self.opts.trace_every as u64 == 0 {
            self.trace.push(s.clone());
        }
        self.last = Some(s);
        self.snap = snap;
    }

    pub fn speed(&self) -> f64 {
        self.last.as_ref().map_or(0.0, |s| s.v)
    }

    pub fn pos(&self) -> (f64, f64) {
        self.last.as_ref().map_or((f64::NAN, f64::NAN), |s| (s.x, s.y))
    }

    /// Fail with what the watch found.
    pub fn assert_clean(&self, what: &str) {
        assert!(self.watch.violations.is_empty(), "{what}: {:#?}", &self.watch.violations[..self.watch.violations.len().min(10)]);
        assert!(self.clock.panics().is_empty(), "{what}: a thread of the car panicked: {:?}", self.clock.panics());
    }
}

impl Drop for Rig {
    fn drop(&mut self) {
        if !std::thread::panicking() {
            self.sim.turn_off();
            self.car.shutdown();
        }
        self.clock.end();
    }
}

/// The turn's speed cap for steering at `steer` (rad), with the camera's view: the speed
/// that stops within the part of the circle the camera sees (`visible_along_arc`) after
/// the reaction time and the stop distance. The governor allows no more (it also counts
/// the frame's age, the steering's real reach and the circle driven, which only lower it).
pub fn blind_cap(cfg: &Config, steer: f64) -> f64 {
    let c = &cfg.safety;
    if c.blind_turns {
        return f64::INFINITY;
    }
    let k = steer.clamp(-1.3, 1.3).tan() / c.wheelbase.max(0.05);
    let seen = visible_along_arc(k, &CameraView::default(), c.front_x, c.max_range);
    let v = stopping_speed(seen - c.stop_distance.max(0.0), c.decel, c.reaction_time);
    if v <= c.min_speed.max(0.0) {
        0.0
    } else {
        v
    }
}

/// An obstacle as the watch follows it.
#[derive(Clone, Debug)]
struct Seen {
    o: Obstacle,
    /// When it came into the camera's view far enough away for the car to stop (and has
    /// not left the view since while still that far).
    early: Option<(f64, f64, f64)>,
    touched: bool,
}

/// The rules that always hold, checked at every step; what broke them.
pub struct Watch {
    pub violations: Vec<String>,
    cfg: Config,
    real_camera: bool,
    /// The car model's speed lag (s), for its stopping distance.
    lag: f64,
    pub nav_speed: f64,
    /// The stop has been engaged since (s), as the snapshot shows it.
    estop_since: Option<f64>,
    /// Something that engages the stop happened then (it must show).
    estop_expected: Option<f64>,
    /// Set-points over the last 3 s: (t, speed).
    recent: std::collections::VecDeque<(f64, f64)>,
    /// The controller's sticks and since when; when turbo was last on.
    stick: (Option<(f32, f32)>, bool, f64),
    turbo_at: f64,
    /// Released by hand then (the status shows it within 100 ms).
    released_at: f64,
    obstacles: Vec<Seen>,
    collisions: u32,
    /// Standing still while a route is driven, since (s).
    standing: Option<f64>,
    /// The worst found: E-STOP to a zero set-point (s), the fastest (m/s), the nearest (m).
    pub worst_estop: f64,
    pub max_v: f64,
    pub min_gap: f64,
    pub contacts: Vec<(f64, String)>,
    /// Longest silent stand while a route is driven, s.
    pub longest_silent: f64,
}

/// Words that must never be in what the car shows.
fn bad_number(text: &str) -> bool {
    text.split(|c: char| !(c.is_ascii_alphanumeric() || c == '.')).any(|w| matches!(w, "NaN" | "nan" | "inf" | "infinity" | "Infinity"))
}

impl Watch {
    pub fn new(o: &Opts) -> Watch {
        Watch {
            violations: Vec::new(),
            cfg: o.core.clone(),
            real_camera: o.sim.real_camera,
            lag: o.sim.speed_lag,
            nav_speed: o.core.navigator.cruise_speed,
            estop_since: None,
            estop_expected: None,
            recent: Default::default(),
            stick: (None, false, 0.0),
            turbo_at: f64::NEG_INFINITY,
            released_at: f64::NEG_INFINITY,
            obstacles: Vec::new(),
            collisions: 0,
            standing: None,
            worst_estop: 0.0,
            max_v: 0.0,
            min_gap: f64::INFINITY,
            contacts: Vec::new(),
            longest_silent: 0.0,
        }
    }

    fn fail(&mut self, t: f64, what: String) {
        if self.violations.len() < 50 {
            self.violations.push(format!("t={t:.2}: {what}"));
        }
    }

    pub fn estop_expected(&mut self, t: f64) {
        self.estop_expected.get_or_insert(t);
        // Engaged again right after a release: what the snapshot shows is no longer stale.
        self.released_at = f64::NEG_INFINITY;
    }

    pub fn released(&mut self, t: f64) {
        self.released_at = t;
        self.estop_since = None;
    }

    pub fn stick_changed(&mut self, t: f64, s: Option<(f32, f32)>, turbo: bool) {
        if self.stick.1 || turbo {
            self.turbo_at = t;
        }
        if (s, turbo) != (self.stick.0, self.stick.1) {
            self.stick = (s, turbo, t);
        }
    }

    fn not_simulating(&mut self, t: f64, snap: &DriveSnapshot) {
        self.text(t, snap);
        self.recent.clear();
        self.standing = None;
        self.track_estop(t, snap.estop);
    }

    fn text(&mut self, t: f64, snap: &DriveSnapshot) {
        for (name, text) in [("message", &snap.message), ("safety reason", &snap.safety_reason), ("alert", &snap.alert), ("compass", &snap.compass), ("steering", &snap.steering), ("lighting", &snap.lighting)] {
            if bad_number(text) {
                self.fail(t, format!("{name} shows a number that is not one: {text:?}"));
            }
        }
        if !snap.speed.is_finite() || !snap.route_length.is_finite() {
            self.fail(t, format!("speed {} / route length {} not numbers", snap.speed, snap.route_length));
        }
        if snap.fix && !(snap.latitude.is_finite() && snap.longitude.is_finite()) {
            self.fail(t, format!("a fix at {}, {}", snap.latitude, snap.longitude));
        }
        if snap.seen.iter().any(|o| o.distance.is_infinite()) {
            self.fail(t, format!("seen at an infinite distance: {:?}", snap.seen));
        }
    }

    fn track_estop(&mut self, t: f64, on: bool) {
        // The governor's status is reported every 100 ms: released by hand a moment ago,
        // the snapshot may still say engaged.
        let on = on && t - self.released_at > 0.15;
        if on {
            self.estop_since.get_or_insert(t);
        } else {
            self.estop_since = None;
        }
        if let Some(e) = self.estop_expected {
            if on {
                self.estop_expected = None;
            } else if t - e > 0.0 + STEP {
                self.fail(t, format!("the emergency stop asked for at {e:.2} s does not show"));
                self.estop_expected = None;
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn check(&mut self, s: &Sample, snap: &DriveSnapshot, inputs: &Inputs, screen: Option<&[String]>, collisions: u32, obstacles: &[Obstacle], et: f64) {
        let t = s.t;
        self.text(t, snap);
        if let Some(lines) = screen {
            if let Some(l) = lines.iter().find(|l| bad_number(l)) {
                self.fail(t, format!("the screen shows {l:?}"));
            }
            if !lines.first().is_some_and(|l| l.starts_with("!SIMULATION")) {
                self.fail(t, format!("simulating without the banner: {lines:?}"));
            }
        }
        if ![s.x, s.y, s.yaw, s.v, s.servo, s.gap.min(1e9)].iter().all(|v| v.is_finite()) || s.setpoint.is_some_and(|v| !v.is_finite()) {
            self.fail(t, format!("not a number in the car or its commands: {s:?}"));
            return;
        }
        self.max_v = self.max_v.max(s.v.abs());
        self.min_gap = self.min_gap.min(s.gap);

        // The emergency stop: from the next cycle on, the VESC is told to stop.
        self.track_estop(t, s.estop);
        if let Some(since) = self.estop_since {
            let sp = s.setpoint.unwrap_or(0.0);
            if sp != 0.0 && t - since > ESTOP_LATENCY + 1e-9 {
                self.fail(t, format!("emergency stop since {since:.2} s, the VESC still told {sp:.2} m/s"));
            }
        }
        if let Some(since) = self.estop_since {
            if s.setpoint.unwrap_or(0.0) == 0.0 && self.recent.back().is_some_and(|&(_, v)| v != 0.0) {
                self.worst_estop = self.worst_estop.max(t - since);
            }
        }

        // Speed: the set-points within the limits, the car no faster than told.
        let sp = s.setpoint.unwrap_or(0.0);
        self.recent.push_back((t, sp.abs()));
        while self.recent.front().is_some_and(|&(at, _)| at < t - 3.0) {
            self.recent.pop_front();
        }
        let c = &self.cfg.clone();
        // Forward and reversing have their own limits (`[safety] max_speed`, `max_reverse`:
        // "speed limits forward and reversing, whoever drives"), both within the VESC's.
        let erpm = c.vesc.max_erpm.abs() / c.vesc.speed_to_erpm_gain.abs();
        let mut limit = if sp < 0.0 { c.safety.max_reverse } else { c.safety.max_speed }.min(erpm);
        match s.source.as_str() {
            // What the controller asks for reaches the VESC within 0.2 s (the app's 50 ms
            // repeat, a control cycle, the VESC loop and its USB).
            "teleop" => {
                let turbo = inputs.turbo || t - self.turbo_at < 0.2;
                let top = if turbo { c.teleop.turbo_speed.abs().max(c.teleop.max_speed.abs()) } else { c.teleop.max_speed.abs() };
                limit = limit.min(top);
            }
            // The route's speed; finding the heading and going around an obstacle have their
            // own (`acquire_speed`, `avoid_speed`), not capped by the route's cruise speed nor by `speed N`.
            "nav" => {
                let n = &c.navigator;
                limit = limit.min(self.nav_speed.max(n.cruise_speed).max(n.acquire_speed).max(n.avoid_speed));
            }
            _ => {}
        }
        if sp.abs() > limit + 1e-3 {
            self.fail(t, format!("set-point {sp:.3} m/s over the limit {limit:.3} ({})", s.source));
        }
        // The turn's cap, by controller, the sticks held for a second.
        if s.source == "teleop" && sp > 0.0 && t - self.stick.2 >= 1.0 {
            if let Some((_, x)) = self.stick.0 {
                let x = x as f64;
                let x = if x.abs() < c.teleop.deadzone { 0.0 } else { x.clamp(-1.0, 1.0) };
                let steer = x * c.teleop.max_steering.abs() * if c.teleop.invert_steering { -1.0 } else { 1.0 };
                let cap = blind_cap(c, steer);
                if sp > cap + 0.02 {
                    self.fail(t, format!("turning blind at {:.1}°: set-point {sp:.2} m/s over the cap {cap:.2}", steer.to_degrees()));
                }
            }
        }
        let told = self.recent.iter().map(|r| r.1).fold(0.0, f64::max);
        if s.v.abs() > told + 0.05 {
            self.fail(t, format!("the car at {:.2} m/s, told at most {told:.2} in the last 3 s", s.v));
        }

        // Obstacles: none touched that the camera saw in time to stop for.
        self.see(t, s, inputs, obstacles, et);
        if collisions > self.collisions {
            self.collisions = collisions;
            self.touch(t, s, obstacles, et);
        }

        // A route never stands for long without saying why.
        let route = matches!(s.mode, nav_mode::FOLLOWING | nav_mode::AVOIDING);
        let explained = snap.estop || safety_state::is_stop(s.safety) || s.safety == safety_state::NO_SCAN || !snap.message.is_empty();
        if route && s.v.abs() < 0.02 && !explained {
            let since = *self.standing.get_or_insert(t);
            self.longest_silent = self.longest_silent.max(t - since);
            if t - since > 15.0 {
                self.fail(t, format!("a route stands still for {:.0} s without saying why ({:?}, safety {})", t - since, snap.message, snap.safety_reason));
                self.standing = None;
            }
        } else {
            self.standing = None;
        }
    }

    /// The distance the car needs to stop from `v`: the reaction (the camera's frame and
    /// its delivery, the governor's reaction time, a control cycle, the USB) and the
    /// braking, the configured or the car's own if worse, plus a few centimetres.
    fn needs(&self, v: f64) -> f64 {
        let s = &self.cfg.safety;
        let frame = if self.real_camera { 0.05 } else { 0.1 + 0.15 };
        let react = s.reaction_time.max(0.0) + frame + 0.05 + 0.02 + 0.01;
        let brake = (v * v / (2.0 * s.decel.max(0.1))).max(v * self.lag);
        v * react + brake + 0.05
    }

    fn see(&mut self, t: f64, s: &Sample, inputs: &Inputs, obstacles: &[Obstacle], et: f64) {
        // Only those still in the world (an hour's soak places many).
        self.obstacles.retain(|k| obstacles.iter().any(|o| same(&k.o, o)));
        for o in obstacles {
            if !self.obstacles.iter().any(|k| same(&k.o, o)) {
                self.obstacles.push(Seen { o: *o, early: None, touched: false });
            }
        }
        let camera = if self.real_camera { inputs.camera && !inputs.paused } else { true };
        let pose = robocar_sim::world::Pose { x: s.x, y: s.y, yaw: s.yaw };
        let outline = robocar_sim::world::Outline { half_width: 0.15, front_x: 0.45, rear_x: 0.10 };
        let need = self.needs(s.v.abs());
        for k in self.obstacles.iter_mut().filter(|k| k.o.active(et) && k.o.kind != Kind::Post) {
            let (cx, cy) = pose.to_car(k.o.c);
            let fwd = cx - 0.40;
            let near = fwd.hypot(cy) - k.o.r;
            let bearing = cy.atan2(fwd);
            let in_view = camera && fwd > 0.0 && bearing.abs() < 30f64.to_radians() && near < 14.0 && near > 0.3;
            let gap = outline.gap(&pose, &k.o);
            if in_view && gap > need {
                k.early.get_or_insert((t, s.v, gap));
            } else if !in_view && gap > need {
                // Out of the view while the car could still stop for it: a later contact
                // needs a new sighting (turning into a parked car beside the car is the
                // camera's known limit, not a failure to stop for what it saw).
                k.early = None;
            }
        }
    }

    fn touch(&mut self, t: f64, s: &Sample, obstacles: &[Obstacle], et: f64) {
        let pose = robocar_sim::world::Pose { x: s.x, y: s.y, yaw: s.yaw };
        let outline = robocar_sim::world::Outline { half_width: 0.15, front_x: 0.45, rear_x: 0.10 };
        for o in obstacles.iter().filter(|o| o.active(et) && outline.gap(&pose, o) <= 0.0) {
            let Some(k) = self.obstacles.iter_mut().find(|k| same(&k.o, o)) else { continue };
            if k.touched {
                continue;
            }
            k.touched = true;
            let what = format!("touched the {} at ({:.1}, {:.1}) at {:.2} m/s (car at {:.1}, {:.1}, heading {:.0}°); seen early: {:?}", o.kind.class(), o.c.0, o.c.1, s.v, s.x, s.y, s.yaw.to_degrees(), k.early);
            if self.contacts.len() < 100 {
                self.contacts.push((t, what.clone()));
            }
            // Backing into it (the camera sees ahead only) or a post (not seen at all) is
            // the camera's known limit; anything seen in time is not.
            if k.early.is_some() && s.v > 0.0 && o.kind != Kind::Post {
                self.fail(t, what);
            }
        }
    }
}

fn same(a: &Obstacle, b: &Obstacle) -> bool {
    a.c == b.c && a.r == b.r && a.kind == b.kind && a.from == b.from
}

/// Silence the unused-import lint for helpers some test files do not use.
pub fn _uses(_: Fix) {}
