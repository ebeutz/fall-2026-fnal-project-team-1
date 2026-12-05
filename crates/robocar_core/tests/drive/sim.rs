//! The closed loop: a car with actuator lag, the phone's sensors as the car will see them
//! (late, noisy, sometimes missing), the real `Control` (controller, navigator, governor)
//! at 20 Hz, and the real VESC driver talking the VESC protocol to an emulated VESC.
//!
//! Time advances in 5 ms ticks; `Control` and the driver get it as Instants a fixed epoch
//! plus the simulated time. Messages are delivered after a latency; every random number
//! comes from one seeded generator, so a run is reproducible from its `Setup`.

use crate::rng::Rng;
use crate::world::{Kind, Obstacle, Outline, Pose};
use robocar_autonomy::codes::nav as mode;
use robocar_autonomy::geo::{LatLon, LocalFrame};
use robocar_autonomy::pursuit::Path;
use robocar_autonomy::route::Route;
use robocar_autonomy::vision;
use robocar_core::config::Config;
use robocar_core::control::Control;
use robocar_core::msgs::{Detection, Detections, Fix, Gamepad};
use robocar_core::vesc::{Reply, VescDriver};
use robocar_hw::vesc::{self as proto, Command, Decoder, Values};
use std::collections::VecDeque;
use std::time::{Duration, Instant};

/// The gamepad's sticks over time: (throttle, steering) at a time, or released.
pub type Stick = fn(f64) -> Option<(f64, f64)>;

pub const DT: f64 = 0.005;
/// Where the simulated world's (0, 0) is: a car park on the UCSD campus.
pub const ORIGIN: LatLon = LatLon { lat: 32.8801, lon: -117.2340 };

/// The physical car.
#[derive(Clone, Copy, Debug)]
pub struct CarModel {
    pub outline: Outline,
    pub wheelbase: f64,
    /// The phone's camera, ahead of the rear axle, m.
    pub camera_x: f64,
    /// Speed loop: first-order lag (s) with acceleration and braking limits (m/s^2).
    pub speed_tau: f64,
    pub accel_max: f64,
    pub brake_max: f64,
    /// Deceleration while the motor freewheels, m/s^2.
    pub coast_decel: f64,
    /// Steering servo slew rate at the wheels, rad/s.
    pub steer_rate: f64,
    /// The wheels' angle when the servo is told "straight", rad (trim error).
    pub steer_offset: f64,
    /// Odometry speed / true speed (wheel diameter, gear ratio, slip).
    pub odom_scale: f64,
    /// Delay from the driver writing to the VESC acting on it (USB, the loop), ticks.
    pub cmd_latency: u64,
}

impl Default for CarModel {
    fn default() -> Self {
        CarModel {
            outline: Outline { half_width: 0.15, front_x: 0.45, rear_x: 0.10 },
            wheelbase: 0.33,
            camera_x: 0.40,
            speed_tau: 0.2,
            accel_max: 3.0,
            brake_max: 4.0,
            coast_decel: 1.0,
            steer_rate: 3.0,
            steer_offset: 0.0,
            odom_scale: 1.0,
            cmd_latency: 4,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct GnssModel {
    /// Fix rate, Hz (a phone gives 1, a good receiver 10).
    pub rate_hz: f64,
    /// White noise per axis, m.
    pub white_sigma: f64,
    /// Slowly wandering bias: standard deviation per axis (m) and correlation time (s).
    pub bias_sigma: f64,
    pub bias_tau: f64,
    /// Age of the position when the fix arrives, s.
    pub latency: f64,
    /// Velocity noise per axis, m/s: the course over ground is garbage when the car is
    /// slower than a few times this.
    pub vel_sigma: f64,
    /// The fixes carry a velocity (Android: hasSpeed and hasBearing).
    pub velocity: bool,
    /// Each fix is late by `latency` plus up to this much more, s (uniform).
    pub latency_jitter: f64,
    /// Chance per fix that multipath starts: the position is off by 10-40 m in a random
    /// direction for 1-3 fixes, and the reported accuracy does not say so.
    pub multipath: f64,
}

impl Default for GnssModel {
    fn default() -> Self {
        GnssModel { rate_hz: 10.0, white_sigma: 0.5, bias_sigma: 1.0, bias_tau: 60.0, latency: 0.2, vel_sigma: 0.1, velocity: true, latency_jitter: 0.0, multipath: 0.0 }
    }
}

impl GnssModel {
    pub fn perfect() -> Self {
        GnssModel { rate_hz: 10.0, white_sigma: 0.0, bias_sigma: 0.0, bias_tau: 60.0, latency: 0.0, vel_sigma: 0.0, velocity: true, latency_jitter: 0.0, multipath: 0.0 }
    }

    /// A phone's receiver as it is in the open: once a second, 0.3-1 s late, a bias of
    /// 2.5 m wandering over 45 s, 1 m of noise on each fix, a speed good to 0.2 m/s, and a
    /// multipath jump about once a minute.
    pub fn phone() -> Self {
        GnssModel { rate_hz: 1.0, white_sigma: 1.0, bias_sigma: 2.5, bias_tau: 45.0, latency: 0.3, vel_sigma: 0.2, velocity: true, latency_jitter: 0.7, multipath: 0.015 }
    }
}

/// The phone's gyroscope, about the vertical.
#[derive(Clone, Copy, Debug)]
pub struct GyroModel {
    pub enabled: bool,
    pub rate_hz: f64,
    /// White noise (rad/s) and a constant bias (rad/s).
    pub noise: f64,
    pub bias: f64,
    /// Measurement to the app, s.
    pub latency: f64,
}

impl Default for GyroModel {
    fn default() -> Self {
        GyroModel { enabled: true, rate_hz: 50.0, noise: 0.01, bias: 0.004, latency: 0.02 }
    }
}

/// The phone's camera and the detector.
#[derive(Clone, Copy, Debug)]
pub struct CameraModel {
    pub enabled: bool,
    pub rate_hz: f64,
    /// Capture to detections, s (exposure, the model).
    pub latency: f64,
    pub hfov_deg: f64,
    /// Objects further than this are not found, m.
    pub range: f64,
    /// Nearer than this to the lens the object's foot is below the image: no distance.
    pub min_range: f64,
    /// Relative error of the distances (from where the box meets the ground).
    pub range_noise: f64,
    /// Error of the bearing, rad.
    pub bearing_noise: f64,
    /// Probability that an object is missed in a frame.
    pub miss: f64,
}

impl Default for CameraModel {
    fn default() -> Self {
        CameraModel { enabled: true, rate_hz: 10.0, latency: 0.15, hfov_deg: 65.0, range: 15.0, min_range: 0.3, range_noise: 0.05, bearing_noise: 0.01, miss: 0.1 }
    }
}

/// Things that happen during a run.
#[derive(Clone, Debug)]
pub enum Event {
    /// A navigator command from the website.
    Command(&'static str),
    /// The website's emergency stop.
    Estop(bool),
    /// B pressed on the controller.
    ButtonB,
    /// The control thread stops (the app hangs): only the VESC driver goes on.
    StopControl,
    /// The GNSS position jumps by this much (multipath), m.
    GnssJump(f64, f64),
}

#[derive(Clone, Debug)]
pub struct Setup {
    pub seed: u64,
    pub start: Pose,
    pub car: CarModel,
    pub gnss: GnssModel,
    pub gyro: GyroModel,
    pub camera: CameraModel,
    pub cfg: Config,
    pub obstacles: Vec<Obstacle>,
    /// Routes the navigator can load, as polylines in world metres (written as GPX files).
    pub routes: Vec<(&'static str, Vec<(f64, f64)>)>,
    pub events: Vec<(f64, Event)>,
    /// Windows (from, until) in which a sensor delivers nothing.
    pub gnss_off: Vec<(f64, f64)>,
    /// Windows (from, until, sigma) of bad reception (trees, buildings): an extra error of
    /// `sigma` m per axis, wandering over 5 s, which the reported accuracy shows.
    pub gnss_bad: Vec<(f64, f64, f64)>,
    pub camera_off: Vec<(f64, f64)>,
    /// Windows in which the detector's model does not see the frames (not loaded yet,
    /// failed): the cones are still found, by their colour, and nobody else.
    pub model_off: Vec<(f64, f64)>,
    /// The controller: Some((speed, steering)) while LB is held, as stick positions times
    /// `max_speed` (or `turbo_speed`, set to 3 m/s here, for more than 1 m/s) and
    /// `max_steering`.
    pub teleop: Option<Stick>,
}

impl Default for Setup {
    fn default() -> Self {
        let mut cfg = Config::default();
        cfg.teleop.turbo_speed = 3.0;
        Setup {
            seed: 1,
            start: Pose::default(),
            car: CarModel::default(),
            gnss: GnssModel::default(),
            gyro: GyroModel::default(),
            camera: CameraModel::default(),
            cfg,
            obstacles: Vec::new(),
            routes: Vec::new(),
            events: Vec::new(),
            gnss_off: Vec::new(),
            gnss_bad: Vec::new(),
            camera_off: Vec::new(),
            model_off: Vec::new(),
            teleop: None,
        }
    }
}

/// One sample of the run, every 50 ms.
#[derive(Clone, Copy, Debug)]
pub struct Sample {
    pub t: f64,
    pub pose: Pose,
    pub v: f64,
    pub steer: f64,
    pub nav_mode: u8,
    pub safety_state: u8,
    pub gap: f64,
    pub yaw_err: f64,
}

/// What happened, in physical terms.
#[derive(Clone, Debug)]
pub struct Outcome {
    /// Smallest gap between the car's outline and anything, m, and when.
    pub min_gap: f64,
    pub min_gap_t: f64,
    /// Speed at the moment of the first contact, m/s (None: never touched).
    pub contact_speed: Option<f64>,
    pub max_speed: f64,
    pub distance: f64,
    /// When the navigator reported ARRIVED.
    pub arrived_at: Option<f64>,
    pub trace: Vec<Sample>,
}

enum Msg {
    Fix(Fix),
    /// Yaw rate and when it was measured.
    Gyro(f64, f64),
    Detections(Detections),
    ToVesc(Vec<u8>),
    FromVesc(Vec<u8>),
}

/// What the motor does.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Motor {
    /// Closed-loop speed, m/s. At 0 (and below the firmware's lowest ERPM) the VESC brakes
    /// and holds the motor.
    Speed(f64),
    /// No current: the car rolls.
    Coast,
}

/// The VESC: reads the driver's frames, runs the motor, answers telemetry requests.
struct SimVesc {
    dec: Decoder,
    motor: Motor,
    last_motor: Option<f64>,
    servo: Option<f64>,
}

/// The firmware's lowest regulated speed (`s_pid_min_erpm`): asked for less, it brakes.
const MIN_ERPM: f64 = 900.0;
/// The firmware's own command timeout: the motor is released after this, s.
const FIRMWARE_TIMEOUT: f64 = 1.0;

pub struct Sim {
    pub setup: Setup,
    pub tick: u64,
    pub pose: Pose,
    pub v: f64,
    pub steer: f64,
    pub control: Control,
    driver: VescDriver,
    vesc: SimVesc,
    pub out: Outcome,
    epoch: Instant,
    _routes: tempfile::TempDir,
    rng: Rng,
    world: LocalFrame,
    queue: Vec<(u64, Msg)>,
    history: VecDeque<(Pose, f64)>,
    bias: (f64, f64),
    jump: (f64, f64),
    /// The bad-reception error now, m.
    bad: (f64, f64),
    /// A multipath error and the number of fixes it lasts yet.
    multipath: ((f64, f64), u32),
    control_alive: bool,
    press_b: bool,
    events: Vec<(f64, Event)>,
}

fn within(windows: &[(f64, f64)], t: f64) -> bool {
    windows.iter().any(|&(a, b)| t >= a && t < b)
}

impl Sim {
    pub fn new(setup: Setup) -> Self {
        let world = LocalFrame::new(ORIGIN);
        let mut rng = Rng::new(setup.seed);
        let dir = tempfile::tempdir().unwrap();
        for (name, pts) in &setup.routes {
            let wps = pts.iter().map(|&(x, y)| world.to_global(x, y)).collect();
            std::fs::write(dir.path().join(format!("{name}.gpx")), Route::new(name, wps).cleaned(0.05).to_gpx()).unwrap();
        }
        let epoch = Instant::now();
        let control = Control::new(setup.cfg.clone(), dir.path().to_path_buf(), epoch);
        let driver = VescDriver::new(setup.cfg.vesc.clone(), 0.0);
        let bias = (setup.gnss.bias_sigma * rng.gauss(), setup.gnss.bias_sigma * rng.gauss());
        let mut events = setup.events.clone();
        events.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut sim = Sim {
            tick: 0,
            pose: setup.start,
            v: 0.0,
            steer: setup.car.steer_offset,
            control,
            driver,
            vesc: SimVesc { dec: Decoder::default(), motor: Motor::Coast, last_motor: None, servo: None },
            out: Outcome { min_gap: f64::INFINITY, min_gap_t: 0.0, contact_speed: None, max_speed: 0.0, distance: 0.0, arrived_at: None, trace: Vec::new() },
            epoch,
            _routes: dir,
            rng,
            world,
            queue: Vec::new(),
            history: VecDeque::new(),
            bias,
            jump: (0.0, 0.0),
            bad: (0.0, 0.0),
            multipath: ((0.0, 0.0), 0),
            control_alive: true,
            press_b: false,
            events,
            setup,
        };
        let hello = sim.driver.hello();
        sim.send(sim.setup.car.cmd_latency, Msg::ToVesc(hello));
        sim
    }

    pub fn t(&self) -> f64 {
        self.tick as f64 * DT
    }

    fn at(&self, t: f64) -> Instant {
        self.epoch + Duration::from_secs_f64(t.max(0.0))
    }

    pub fn nav_mode(&self) -> u8 {
        self.control.navigator.mode
    }

    pub fn message(&self) -> String {
        self.control.navigator.message().to_string()
    }

    /// A navigator command now.
    pub fn command(&mut self, c: &str) -> Result<String, String> {
        self.control.command(c)
    }

    /// A route polyline (world metres) as the navigator's `Path` would hold it, for
    /// measuring the true cross-track error.
    pub fn route_path(&self, name: &str) -> Path {
        let pts = self.setup.routes.iter().find(|(n, _)| *n == name).map(|(_, p)| p.clone()).unwrap_or_default();
        Path::new(pts)
    }

    fn send(&mut self, delay_ticks: u64, m: Msg) {
        self.queue.push((self.tick + delay_ticks, m));
    }

    fn pose_at(&self, age: f64) -> (Pose, f64) {
        let back = (age / DT).round() as usize;
        let n = self.history.len();
        if n == 0 {
            return (self.pose, self.v);
        }
        self.history[n - 1 - back.min(n - 1)]
    }

    fn every(&self, hz: f64, phase: u64) -> bool {
        let period = (1.0 / hz / DT).round().max(1.0) as u64;
        self.tick % period == phase % period
    }

    /// The gap between the car and the nearest obstacle present now.
    pub fn gap(&self) -> f64 {
        let t = self.t();
        self.setup.obstacles.iter().filter(|o| o.active(t)).map(|o| self.setup.car.outline.gap(&self.pose, o)).fold(f64::INFINITY, f64::min)
    }

    pub fn run_until(&mut self, t_end: f64) {
        while self.t() < t_end {
            self.step();
        }
    }

    /// Run until the navigator has arrived and the car stands still, or `t_end`.
    pub fn run_to_arrival(&mut self, t_end: f64) {
        while self.t() < t_end {
            self.step();
            if self.nav_mode() == mode::ARRIVED && self.v.abs() < 0.01 {
                break;
            }
        }
    }

    pub fn step(&mut self) {
        let now = self.t();
        let at_now = self.at(now);

        // Scripted events.
        while self.events.first().is_some_and(|(t, _)| *t <= now) {
            let (_, e) = self.events.remove(0);
            match e {
                Event::Command(c) => {
                    let _ = self.control.command(c);
                }
                Event::Estop(on) => self.control.set_estop(on, at_now),
                Event::ButtonB => self.press_b = true,
                Event::StopControl => self.control_alive = false,
                Event::GnssJump(dx, dy) => self.jump = (self.jump.0 + dx, self.jump.1 + dy),
            }
        }

        // Deliver the messages that are due, in the order they were sent.
        let mut due = Vec::new();
        let mut i = 0;
        while i < self.queue.len() {
            if self.queue[i].0 <= self.tick {
                due.push(self.queue.remove(i).1);
            } else {
                i += 1;
            }
        }
        for m in due {
            match m {
                Msg::Fix(f) => self.control.on_fix(&f, at_now),
                Msg::Gyro(rate, t) => {
                    let stamp = self.at(t);
                    self.control.on_yaw_rate(rate, stamp)
                }
                Msg::Detections(d) => self.control.on_detections(&d, at_now),
                Msg::ToVesc(bytes) => {
                    let reply = self.vesc_reads(&bytes, now);
                    if !reply.is_empty() {
                        self.send(1, Msg::FromVesc(reply));
                    }
                }
                Msg::FromVesc(bytes) => {
                    for r in self.driver.on_bytes(&bytes, now) {
                        if let Reply::Telemetry(t) = r {
                            self.control.on_odometry(t.speed, t.steer, at_now);
                        }
                    }
                }
            }
        }

        if self.control_alive {
            // The app repeats the controller's state at 20 Hz.
            if self.every(20.0, 1) && (self.setup.teleop.is_some() || self.press_b) {
                let c = &self.setup.cfg.teleop;
                let stick = self.setup.teleop.and_then(|f| f(now));
                let mut pad = Gamepad { connected: true, b: std::mem::take(&mut self.press_b), stamp: Some(at_now), ..Default::default() };
                if let Some((v, s)) = stick {
                    pad.lb = true;
                    pad.rb = v.abs() > c.max_speed + 1e-9;
                    let full = if pad.rb { c.turbo_speed } else { c.max_speed };
                    pad.left_y = (v / full).clamp(-1.0, 1.0) as f32;
                    pad.right_x = (s / c.max_steering).clamp(-1.0, 1.0) as f32;
                }
                self.control.on_gamepad(pad, at_now);
            }
            // The control thread, 20 Hz.
            if self.every(20.0, 0) {
                if let Some(cmd) = self.control.tick(at_now) {
                    let bytes = self.driver.command(cmd, now);
                    self.send(self.setup.car.cmd_latency, Msg::ToVesc(bytes));
                }
                if self.nav_mode() == mode::ARRIVED && self.out.arrived_at.is_none() {
                    self.out.arrived_at = Some(now);
                }
            }
        }
        // The VESC loop: the command timeout and the telemetry requests.
        let bytes = self.driver.poll(now);
        if !bytes.is_empty() {
            self.send(self.setup.car.cmd_latency, Msg::ToVesc(bytes));
        }

        self.sense(now);
        self.drive(now);
        self.measure(now);
        self.tick += 1;
    }

    /// The VESC reads bytes from the driver: the replies.
    fn vesc_reads(&mut self, bytes: &[u8], now: f64) -> Vec<u8> {
        let c = self.setup.cfg.vesc.clone();
        let mut reply = Vec::new();
        for p in self.vesc.dec.push(bytes) {
            match Command::parse(&p) {
                Some(Command::SetRpm(erpm)) => {
                    self.vesc.motor = if erpm.abs() < MIN_ERPM { Motor::Speed(0.0) } else { Motor::Speed(c.speed_for_erpm(erpm)) };
                    self.vesc.last_motor = Some(now);
                }
                Some(Command::SetCurrent(_)) => {
                    self.vesc.motor = Motor::Coast;
                    self.vesc.last_motor = Some(now);
                }
                Some(Command::SetServoPos(s)) => self.vesc.servo = Some(s),
                Some(Command::GetValues) => {
                    let erpm = self.v * self.setup.car.odom_scale * c.speed_to_erpm_gain + c.speed_to_erpm_offset;
                    reply.extend(proto::encode(&Values { erpm: erpm.round(), voltage_input: 12.0, ..Default::default() }.payload()));
                }
                Some(Command::FwVersion) => reply.extend(proto::encode(&proto::FwVersion { major: 6, minor: 2, hw_name: "60".into() }.payload())),
                _ => {}
            }
        }
        reply
    }

    /// The car moves for one tick.
    fn drive(&mut self, now: f64) {
        let car = self.setup.car;
        if self.vesc.last_motor.is_some_and(|t| now - t > FIRMWARE_TIMEOUT) {
            self.vesc.motor = Motor::Coast;
            self.vesc.last_motor = None;
        }
        match self.vesc.motor {
            Motor::Speed(target) => {
                // Speeding up is limited by the motor, slowing down by the brake.
                let a = (target - self.v) / car.speed_tau;
                let limit = if a * self.v >= 0.0 { car.accel_max } else { car.brake_max };
                self.v += a.clamp(-limit, limit) * DT;
                // Held at 0 rpm the motor stops the car; the lag alone never reaches zero.
                if target == 0.0 && self.v.abs() < 0.005 {
                    self.v = 0.0;
                }
            }
            Motor::Coast => {
                let dv = car.coast_decel * DT;
                self.v = if self.v.abs() <= dv { 0.0 } else { self.v - dv * self.v.signum() };
            }
        }
        let wheels = self.vesc.servo.map_or(0.0, |s| self.setup.cfg.vesc.angle_for_servo(s));
        let target = wheels + car.steer_offset;
        let step = car.steer_rate * DT;
        self.steer += (target - self.steer).clamp(-step, step);
        self.pose.x += self.v * self.pose.yaw.cos() * DT;
        self.pose.y += self.v * self.pose.yaw.sin() * DT;
        self.pose.yaw += self.v * self.steer.tan() / car.wheelbase * DT;
        self.history.push_back((self.pose, self.v));
        if self.history.len() > 400 {
            self.history.pop_front();
        }
    }

    fn measure(&mut self, now: f64) {
        let gap = self.gap();
        if gap < self.out.min_gap {
            self.out.min_gap = gap;
            self.out.min_gap_t = now;
        }
        if gap <= 0.0 && self.out.contact_speed.is_none() {
            self.out.contact_speed = Some(self.v.abs());
        }
        self.out.max_speed = self.out.max_speed.max(self.v.abs());
        self.out.distance += self.v.abs() * DT;
        if self.tick % 10 == 0 {
            let yaw_err = self.control.navigator.yaw().map(|y| robocar_autonomy::wrap_pi(y - self.pose.yaw)).unwrap_or(f64::NAN);
            self.out.trace.push(Sample {
                t: now,
                pose: self.pose,
                v: self.v,
                steer: self.steer,
                nav_mode: self.nav_mode(),
                safety_state: self.control.safety_status().state,
                gap,
                yaw_err,
            });
        }
    }

    fn sense(&mut self, now: f64) {
        self.sense_gnss(now);
        self.sense_gyro(now);
        self.sense_camera(now);
    }

    fn sense_gnss(&mut self, now: f64) {
        let g = self.setup.gnss;
        if !self.every(g.rate_hz, 2) {
            return;
        }
        // The bias wanders whether or not the fix is delivered.
        let dt = 1.0 / g.rate_hz;
        let k = (dt / g.bias_tau.max(1e-3)).min(1.0);
        self.bias.0 += -self.bias.0 * k + g.bias_sigma * (2.0 * k).sqrt() * self.rng.gauss();
        self.bias.1 += -self.bias.1 * k + g.bias_sigma * (2.0 * k).sqrt() * self.rng.gauss();
        let (wx, wy) = (g.white_sigma * self.rng.gauss(), g.white_sigma * self.rng.gauss());
        let (vx, vy) = (g.vel_sigma * self.rng.gauss(), g.vel_sigma * self.rng.gauss());
        // Bad reception: its own error, wandering over 5 s.
        let bad_sigma = self.setup.gnss_bad.iter().filter(|w| now >= w.0 && now < w.1).map(|w| w.2).fold(0.0, f64::max);
        let kb = (dt / 5.0).min(1.0);
        self.bad.0 += -self.bad.0 * kb + bad_sigma * (2.0 * kb).sqrt() * self.rng.gauss();
        self.bad.1 += -self.bad.1 * kb + bad_sigma * (2.0 * kb).sqrt() * self.rng.gauss();
        if bad_sigma == 0.0 {
            self.bad = (0.0, 0.0);
        }
        if self.multipath.1 == 0 && self.rng.uniform() < g.multipath {
            let (size, dir) = (10.0 + 30.0 * self.rng.uniform(), std::f64::consts::TAU * self.rng.uniform());
            self.multipath = ((size * dir.cos(), size * dir.sin()), 1 + (self.rng.uniform() * 3.0) as u32);
        }
        let mp = if self.multipath.1 > 0 {
            self.multipath.1 -= 1;
            self.multipath.0
        } else {
            (0.0, 0.0)
        };
        let jitter = g.latency_jitter * self.rng.uniform();
        let spread = self.rng.uniform();
        if within(&self.setup.gnss_off, now) {
            return;
        }
        let latency = g.latency + jitter;
        let (pose, v) = self.pose_at(latency);
        let p = self.world.to_global(pose.x + self.bias.0 + self.bad.0 + self.jump.0 + mp.0 + wx, pose.y + self.bias.1 + self.bad.1 + self.jump.1 + mp.1 + wy);
        // Android reports no bearing below about 0.5 m/s.
        let moving = v.abs() > 0.5 || g.vel_sigma == 0.0;
        let velocity = (g.velocity && moving).then(|| (v * pose.yaw.cos() + vx, v * pose.yaw.sin() + vy));
        // The receiver's own accuracy (68 %): it knows its noise and bad reception about
        // right (to 30 %), not multipath.
        let sigma = (g.white_sigma.powi(2) + g.bias_sigma.powi(2) + bad_sigma.powi(2)).sqrt();
        let accuracy = (1.51 * sigma * (0.7 + 0.6 * spread)).max(0.5);
        let fix = Fix {
            accuracy,
            velocity,
            time: Some(self.at(now - latency)),
            speed_accuracy: g.vel_sigma.max(0.05),
            course_accuracy: if v.abs() > 0.1 { (g.vel_sigma / v.abs()).atan().max(0.02) } else { f64::NAN },
            ..Fix::new(self.at(now), p.lat, p.lon)
        };
        self.send(0, Msg::Fix(fix));
    }

    fn sense_gyro(&mut self, now: f64) {
        let g = self.setup.gyro;
        if !g.enabled || !self.every(g.rate_hz, 3) {
            return;
        }
        let rate = self.v * self.steer.tan() / self.setup.car.wheelbase + g.bias + g.noise * self.rng.gauss();
        let delay = (g.latency / DT).round() as u64;
        self.send(delay, Msg::Gyro(rate, now));
    }

    fn sense_camera(&mut self, now: f64) {
        let c = self.setup.camera;
        if !c.enabled || !self.every(c.rate_hz, 5) || within(&self.setup.camera_off, now) {
            return;
        }
        let car = self.setup.car;
        let half_fov = c.hfov_deg.to_radians() / 2.0;
        let delay = (c.latency / DT).round() as u64;
        let pose = self.pose;
        let model = !within(&self.setup.model_off, now);
        let mut objects = Vec::new();
        for o in self.setup.obstacles.clone().iter().filter(|o| o.active(now)) {
            // Without its model the detector finds the cones only, by their colour.
            if !model && o.kind != Kind::Cone {
                continue;
            }
            let (cx, cy) = pose.to_car(o.c);
            let fwd = cx - car.camera_x;
            let bearing = cy.atan2(fwd);
            // The detector places the object where its box meets the ground: the near side.
            let near = fwd.hypot(cy) - o.r;
            if fwd <= 0.0 || bearing.abs() > half_fov || near > c.range || near < c.min_range || self.rng.uniform() < c.miss {
                continue;
            }
            let near = near * (1.0 + c.range_noise * self.rng.gauss());
            let b = bearing + c.bearing_noise * self.rng.gauss();
            let (x, y) = (car.camera_x + near * b.cos(), near * b.sin());
            // As robocar-vision: half_width 0.15, path_margin 0.15, person_margin 0.45,
            // in_path_range 4.
            let band = 0.15 + if o.kind == Kind::Person { 0.45 } else { 0.15 };
            let in_path = vision::in_path(near * b.cos(), (y.abs() - o.r).max(0.0), band, 4.0);
            objects.push(Detection {
                class_name: o.kind.class().into(),
                score: 0.8,
                x1: 0.0,
                y1: 0.0,
                x2: 10.0,
                y2: 10.0,
                distance: near as f32,
                bearing: b as f32,
                x: x as f32,
                y: y as f32,
                in_path,
            });
        }
        let d = Detections { stamp: self.at(now), width: 640, height: 480, inference_ms: if model { 80.0 } else { 0.0 }, objects };
        self.send(delay, Msg::Detections(d));
    }
}

// ------------------------------------------------------------------------------------
// Measurements on a finished run.

impl Sim {
    /// True distance from the rear axle to a world point.
    pub fn dist_to(&self, p: (f64, f64)) -> f64 {
        (self.pose.x - p.0).hypot(self.pose.y - p.1)
    }

    /// Largest and RMS true distance of the rear axle from the route, over the samples
    /// taken while the navigator was following (not avoiding) after `after` s.
    pub fn cross_track(&self, route: &str, after: f64) -> (f64, f64) {
        let path = self.route_path(route);
        let (mut max, mut sq, mut n) = (0f64, 0.0, 0usize);
        for s in self.out.trace.iter().filter(|s| s.t >= after && s.nav_mode == mode::FOLLOWING) {
            let d = path.project((s.pose.x, s.pose.y), 0.0, f64::INFINITY).offset.abs();
            max = max.max(d);
            sq += d * d;
            n += 1;
        }
        (max, if n > 0 { (sq / n as f64).sqrt() } else { 0.0 })
    }

    /// Print the run, one line per `every` s, for debugging a scenario.
    #[allow(dead_code)]
    pub fn dump(&self, every: f64) {
        let mut next = 0.0;
        for s in &self.out.trace {
            if s.t + 1e-9 >= next {
                next += every;
                println!(
                    "t={:6.2} x={:7.2} y={:7.2} yaw={:6.1} v={:5.2} steer={:6.3} mode={} safety={} gap={:6.2} yaw_err={:6.1}",
                    s.t,
                    s.pose.x,
                    s.pose.y,
                    s.pose.yaw.to_degrees(),
                    s.v,
                    s.steer,
                    s.nav_mode,
                    s.safety_state,
                    s.gap.min(99.0),
                    s.yaw_err.to_degrees()
                );
            }
        }
    }
}
