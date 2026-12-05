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
use robocar_autonomy::compass::{field_for, Reference};
use robocar_autonomy::inertial::G;
use robocar_core::msgs::{Detection, Detections, Fix, Gamepad, Imu, Lighting, Magnetic, MagneticReference};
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
    /// The wheels' angle per radian the servo is told (servo throw, linkage geometry).
    pub steer_gain: f64,
    /// Play in the steering, rad (all of it, both ways): the wheels sit anywhere within it
    /// around where the servo puts them, pushed towards straight by the road while moving.
    pub backlash: f64,
    /// Understeer: the circle driven is that of the wheels' angle / (1 + understeer v²)
    /// (s²/m²; a small car's tyres, about 0.03-0.08).
    pub understeer: f64,
    /// On a slope across the car, the tyres slide downhill: the car turns as if steered
    /// this many radians downhill per unit of side slope (rise over run).
    pub slope_steer: f64,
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
            steer_gain: 1.0,
            backlash: 0.0,
            understeer: 0.0,
            slope_steer: 0.3,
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

/// The phone's accelerometer (with the gyroscope's yaw rate, as one `Imu` sample), in the
/// car's level frame as the app delivers it.
#[derive(Clone, Copy, Debug)]
pub struct ImuModel {
    pub enabled: bool,
    pub rate_hz: f64,
    /// White noise of each axis, m/s².
    pub noise: f64,
    /// Vibration from the road and the motor, m/s² per m/s of speed (each axis).
    pub vibration: f64,
    /// The camera's tilt below the horizon in its mount, rad.
    pub mount_tilt: f64,
    /// The phone's lean in its mount, rad (+ left side up).
    pub mount_roll: f64,
}

impl Default for ImuModel {
    fn default() -> Self {
        ImuModel { enabled: false, rate_hz: 100.0, noise: 0.05, vibration: 0.4, mount_tilt: 0.1, mount_roll: 0.04 }
    }
}

/// The phone's magnetometer, uncalibrated, in the car's level frame.
#[derive(Clone, Debug)]
pub struct MagModel {
    pub enabled: bool,
    pub rate_hz: f64,
    /// The earth's field here.
    pub reference: Reference,
    /// White noise of each axis, µT.
    pub noise: f64,
    /// The phone's and the car's own field (hard iron), µT.
    pub hard_iron: [f64; 3],
    /// The field of the motor's current (wires, battery), µT per A.
    pub per_amp: [f64; 3],
    /// Local disturbances: a centre (world m), a radius (m), and the field added at the
    /// centre (µT), falling off linearly to the radius (a manhole cover, a parked car).
    pub anomalies: Vec<((f64, f64), f64, [f64; 3])>,
    /// The app knows the hard iron from an earlier calibration (its saved file).
    pub calibrated: bool,
}

impl Default for MagModel {
    fn default() -> Self {
        MagModel {
            enabled: false,
            rate_hz: 50.0,
            reference: Reference { declination: 11f64.to_radians(), inclination: 58f64.to_radians(), strength: 45.0 },
            noise: 0.4,
            hard_iron: [25.0, -12.0, 30.0],
            per_amp: [0.4, 0.2, -0.3],
            anomalies: Vec::new(),
            calibrated: true,
        }
    }
}

/// The phone's barometer.
#[derive(Clone, Copy, Debug)]
pub struct BaroModel {
    pub enabled: bool,
    pub rate_hz: f64,
    /// White noise, hPa (0.03: a quarter of a metre).
    pub noise: f64,
    /// The weather's drift, hPa/s (0.5 hPa an hour: 0.00014).
    pub drift: f64,
    /// The air rushing past the phone: an error of this many hPa per (m/s)².
    pub airflow: f64,
}

impl Default for BaroModel {
    fn default() -> Self {
        BaroModel { enabled: false, rate_hz: 10.0, noise: 0.03, drift: 0.00014, airflow: 0.006 }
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
    /// Something the car cannot climb holds its wheels (a kerb, a stuck wheel) or lets
    /// them go.
    Blocked(bool),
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
    /// `sigma` m per axis, wandering over 5 s, and a tenth of it (m/s) on the velocity,
    /// which the reported accuracies show.
    pub gnss_bad: Vec<(f64, f64, f64)>,
    pub camera_off: Vec<(f64, f64)>,
    /// Windows in which the detector's model does not see the frames (not loaded yet,
    /// failed): the cones are still found, by their colour, and nobody else.
    pub model_off: Vec<(f64, f64)>,
    /// The controller: Some((speed, steering)) while LB is held, as stick positions times
    /// `max_speed` (or `turbo_speed`, set to 3 m/s here, for more than 1 m/s) and
    /// `max_steering`.
    pub teleop: Option<Stick>,
    pub imu: ImuModel,
    pub mag: MagModel,
    pub baro: BaroModel,
    /// The ground's height (m) at a world point; flat when None.
    pub ground: Option<fn(f64, f64) -> f64>,
    /// Windows (from, until, factor) in which the wheels spin: the odometry reads the
    /// true speed times `factor`.
    pub slip: Vec<(f64, f64, f64)>,
    /// The scene's light over time (log10, in `robocar_autonomy::lighting` units: 2.5
    /// daylight, 0 dusk, -1.5 a dark street); sent with each camera frame when given.
    pub light: Option<fn(f64) -> f64>,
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
            imu: ImuModel::default(),
            mag: MagModel::default(),
            baro: BaroModel::default(),
            ground: None,
            slip: Vec::new(),
            light: None,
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
    /// What the car announced (time, text).
    pub alerts: Vec<(f64, String)>,
}

enum Msg {
    Fix(Fix),
    /// Yaw rate and when it was measured.
    Gyro(f64, f64),
    Detections(Detections),
    Imu(Imu),
    Magnetic(Magnetic),
    /// hPa, and when.
    Pressure(f64, f64),
    Lighting(Lighting),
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
    /// The wheels are held (`Event::Blocked`).
    blocked: bool,
    /// The car's acceleration along its path in the last tick, m/s², and the motor's part
    /// of it (what the current pays for).
    accel: f64,
    motor_accel: f64,
    /// The slope under the car (rise over run along its heading), and across it (rise to
    /// the left over run).
    slope: f64,
    side_slope: f64,
    /// Where the servo has the steering now, as a steering angle (rad).
    servo_angle: f64,
    /// The car's true yaw rate, rad/s.
    pub yaw_rate: f64,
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
            out: Outcome { min_gap: f64::INFINITY, min_gap_t: 0.0, contact_speed: None, max_speed: 0.0, distance: 0.0, arrived_at: None, trace: Vec::new(), alerts: Vec::new() },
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
            blocked: false,
            accel: 0.0,
            motor_accel: 0.0,
            slope: 0.0,
            side_slope: 0.0,
            servo_angle: 0.0,
            yaw_rate: 0.0,
            setup,
        };
        if sim.setup.mag.enabled {
            let r = sim.setup.mag.reference;
            sim.control.set_magnetic_reference(MagneticReference { declination: r.declination, inclination: r.inclination, strength: r.strength });
            if sim.setup.mag.calibrated {
                sim.control.compass.set_offset(sim.setup.mag.hard_iron);
            }
        }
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

    /// The Instant `Control` sees for simulated time `t`.
    pub fn instant(&self, t: f64) -> Instant {
        self.at(t)
    }

    /// The folder the navigator keeps its routes in (recordings are saved there).
    pub fn routes_dir(&self) -> std::path::PathBuf {
        self._routes.path().to_path_buf()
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
                Event::Blocked(on) => self.blocked = on,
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
                Msg::Imu(s) => self.control.on_imu(&s),
                Msg::Magnetic(m) => self.control.on_magnetic(&m),
                Msg::Pressure(hpa, t) => {
                    let stamp = self.at(t);
                    self.control.on_pressure(hpa, stamp)
                }
                Msg::Lighting(l) => self.control.on_lighting(&l),
                Msg::ToVesc(bytes) => {
                    let reply = self.vesc_reads(&bytes, now);
                    if !reply.is_empty() {
                        self.send(1, Msg::FromVesc(reply));
                    }
                }
                Msg::FromVesc(bytes) => {
                    for r in self.driver.on_bytes(&bytes, now) {
                        if let Reply::Telemetry(t) = r {
                            self.control.on_motor_current(t.values.current_motor);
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
                for a in self.control.take_alerts() {
                    self.out.alerts.push((now, a));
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
                    let slip = self.setup.slip.iter().filter(|w| now >= w.0 && now < w.1).map(|w| w.2).next().unwrap_or(1.0);
                    let erpm = self.v * slip * self.setup.car.odom_scale * c.speed_to_erpm_gain + c.speed_to_erpm_offset;
                    // About 4 A per m/s² the motor gives (a 3 kg car), 1 A to roll; the
                    // VESC's current is the motor's phase current (sign: driving).
                    let current = if self.vesc.motor == Motor::Coast { 0.0 } else { 4.0 * self.motor_accel.abs() + if self.v.abs() > 0.05 { 1.0 } else { 0.0 } };
                    reply.extend(proto::encode(&Values { erpm: erpm.round(), voltage_input: 12.0, current_motor: current, ..Default::default() }.payload()));
                }
                Some(Command::FwVersion) => reply.extend(proto::encode(&proto::FwVersion { major: 6, minor: 2, hw_name: "60".into() }.payload())),
                _ => {}
            }
        }
        reply
    }

    /// The ground's height at a world point.
    fn height(&self, x: f64, y: f64) -> f64 {
        self.setup.ground.map_or(0.0, |h| h(x, y))
    }

    /// The car moves for one tick.
    fn drive(&mut self, now: f64) {
        let car = self.setup.car;
        if self.vesc.last_motor.is_some_and(|t| now - t > FIRMWARE_TIMEOUT) {
            self.vesc.motor = Motor::Coast;
            self.vesc.last_motor = None;
        }
        // The slope along the car's heading, and what gravity does along it.
        let (c, s) = (self.pose.yaw.cos(), self.pose.yaw.sin());
        self.slope = (self.height(self.pose.x + 0.1 * c, self.pose.y + 0.1 * s) - self.height(self.pose.x - 0.1 * c, self.pose.y - 0.1 * s)) / 0.2;
        let theta = self.slope.atan();
        let a_gravity = -G * theta.sin();
        let v0 = self.v;
        match self.vesc.motor {
            Motor::Speed(target) => {
                // The speed loop asks for this much; the motor gives it up to its limits
                // (speeding up by the motor, slowing down by the brake), gravity the rest.
                let wanted = (target - self.v) / car.speed_tau;
                let motor = wanted - a_gravity;
                let limit = if motor * self.v >= 0.0 { car.accel_max } else { car.brake_max };
                let motor = motor.clamp(-limit, limit);
                self.motor_accel = motor;
                self.v += (motor + a_gravity) * DT;
                // Held at 0 rpm the motor stops the car; the lag alone never reaches zero.
                if target == 0.0 && self.v.abs() < 0.005 && motor.abs() < limit {
                    self.v = 0.0;
                }
            }
            Motor::Coast => {
                self.motor_accel = 0.0;
                let dv = car.coast_decel * DT;
                self.v = if self.v.abs() <= dv { 0.0 } else { self.v - dv * self.v.signum() };
                self.v += a_gravity * DT;
            }
        }
        // Held wheels, or a post in front: the car does not go on that way. Into a post
        // it stops within a few centimetres (bumper and tyres give): about 25 m/s².
        let t = self.t();
        let post_ahead = self.setup.obstacles.iter().filter(|o| o.kind == Kind::Post && o.active(t)).any(|o| self.setup.car.outline.gap(&self.pose, o) <= 0.0 && self.pose.to_car(o.c).0 > 0.0);
        let post_behind = self.setup.obstacles.iter().filter(|o| o.kind == Kind::Post && o.active(t)).any(|o| self.setup.car.outline.gap(&self.pose, o) <= 0.0 && self.pose.to_car(o.c).0 < 0.0);
        if self.blocked {
            self.v = 0.0;
        } else if (post_ahead && self.v > 0.0) || (post_behind && self.v < 0.0) {
            let dv = 25.0 * DT;
            self.v = if self.v.abs() <= dv { 0.0 } else { self.v - dv * self.v.signum() };
        }
        self.accel = (self.v - v0) / DT;
        // The servo slews to its command; the wheels follow through the linkage, within
        // its play, which the road pushes towards straight while the car moves.
        let commanded = self.vesc.servo.map_or(0.0, |s| self.setup.cfg.vesc.angle_for_servo(s));
        let step = car.steer_rate * DT;
        self.servo_angle += (commanded - self.servo_angle).clamp(-step, step);
        let want = car.steer_gain * self.servo_angle + car.steer_offset;
        let half = car.backlash / 2.0;
        if self.v.abs() > 0.1 {
            self.steer -= self.steer.clamp(-0.5 * DT, 0.5 * DT);
        }
        self.steer = self.steer.clamp(want - half, want + half);
        // Across the slope: the tyres slide downhill, the car turns that way.
        let (lx, ly) = (-s, c);
        self.side_slope = (self.height(self.pose.x + 0.1 * lx, self.pose.y + 0.1 * ly) - self.height(self.pose.x - 0.1 * lx, self.pose.y - 0.1 * ly)) / 0.2;
        let effective = self.steer / (1.0 + car.understeer * self.v * self.v) - car.slope_steer * self.side_slope;
        self.yaw_rate = self.v * effective.tan() / car.wheelbase;
        // Along the slope: the map distance is the horizontal part.
        let flat = self.v * theta.cos();
        self.pose.x += flat * self.pose.yaw.cos() * DT;
        self.pose.y += flat * self.pose.yaw.sin() * DT;
        self.pose.yaw += self.yaw_rate * DT;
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
        self.sense_imu(now);
        self.sense_mag(now);
        self.sense_baro(now);
    }

    /// The gyroscope's yaw rate now, as the phone measures it (NaN without one).
    fn gyro_rate(&mut self) -> f64 {
        let g = self.setup.gyro;
        if !g.enabled {
            return f64::NAN;
        }
        self.yaw_rate + g.bias + g.noise * self.rng.gauss()
    }

    /// The accelerometer: the car's acceleration without gravity in its level frame, with
    /// noise and the vibration of driving, and the camera's pitch (its tilt in the mount
    /// less the slope, and a little of the car's acceleration that Android's gravity
    /// estimate lets through).
    fn sense_imu(&mut self, now: f64) {
        let m = self.setup.imu;
        if !m.enabled || !self.every(m.rate_hz, 1) {
            return;
        }
        let theta = self.slope.atan();
        let sigma = m.noise + m.vibration * self.v.abs();
        let yaw_rate = self.gyro_rate();
        let true_rate = self.yaw_rate;
        let accel = [
            self.accel * theta.cos() + sigma * self.rng.gauss(),
            self.v * true_rate + sigma * self.rng.gauss(),
            self.accel * theta.sin() + sigma * self.rng.gauss(),
        ];
        let pitch = m.mount_tilt - theta + 0.3 * self.accel / G + 0.003 * self.rng.gauss();
        // Leaning with the side slope, and a little with the turn (as the pitch with the
        // acceleration).
        let roll = m.mount_roll + self.side_slope.atan() + 0.3 * self.v * true_rate / G + 0.003 * self.rng.gauss();
        let delay = (0.01 / DT).round() as u64;
        self.send(delay, Msg::Imu(Imu { stamp: self.at(now), accel, yaw_rate, pitch, roll }));
    }

    /// The magnetometer: the earth's field at the car's true heading, the hard iron, the
    /// motor's current and local disturbances, with noise.
    fn sense_mag(&mut self, now: f64) {
        let m = &self.setup.mag;
        if !m.enabled || !self.every(m.rate_hz, 4) {
            return;
        }
        let earth = field_for(&m.reference, self.pose.yaw);
        let current = if self.vesc.motor == Motor::Coast { 0.0 } else { 4.0 * self.motor_accel.abs() + if self.v.abs() > 0.05 { 1.0 } else { 0.0 } };
        let mut f = [0.0; 3];
        for (i, fi) in f.iter_mut().enumerate() {
            *fi = earth[i] + m.hard_iron[i] + m.per_amp[i] * current;
        }
        for (c, r, add) in &m.anomalies {
            let d = (self.pose.x - c.0).hypot(self.pose.y - c.1);
            if d < *r {
                let k = 1.0 - d / r;
                for i in 0..3 {
                    f[i] += add[i] * k;
                }
            }
        }
        let noise = m.noise;
        for fi in f.iter_mut() {
            *fi += noise * self.rng.gauss();
        }
        let delay = (0.02 / DT).round() as u64;
        self.send(delay, Msg::Magnetic(Magnetic { stamp: self.at(now), field: f }));
    }

    /// The barometer: the pressure at the car's height, with noise, the weather's drift
    /// and the airflow of driving.
    fn sense_baro(&mut self, now: f64) {
        let b = self.setup.baro;
        if !b.enabled || !self.every(b.rate_hz, 6) {
            return;
        }
        let h = self.height(self.pose.x, self.pose.y);
        let p = 1013.25 * (1.0 - h / 44330.0).powf(5.255) + b.drift * now - b.airflow * self.v * self.v + b.noise * self.rng.gauss();
        self.send(2, Msg::Pressure(p, now));
    }

    /// What the camera's auto exposure makes of the scene's light: brightness 0..1,
    /// exposure (ms, at most 33) and ISO (100 to 3200). Out of exposure and ISO, the picture
    /// gets dark.
    fn exposure_for(light: f64) -> (f64, f64, f64) {
        let wanted = 0.45 / 10f64.powf(light); // exposure (s) × ISO/100
        let exposure = wanted.min(0.033);
        let iso = (wanted / exposure * 100.0).clamp(100.0, 3200.0);
        let brightness = (10f64.powf(light) * exposure * iso / 100.0).min(0.45);
        (brightness, exposure * 1000.0, iso)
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
        // Bad reception: its own error, wandering over 5 s, and a poor velocity.
        let bad_sigma = self.setup.gnss_bad.iter().filter(|w| now >= w.0 && now < w.1).map(|w| w.2).fold(0.0, f64::max);
        let vel_sigma = g.vel_sigma.hypot(bad_sigma / 10.0);
        let (vx, vy) = (vel_sigma * self.rng.gauss(), vel_sigma * self.rng.gauss());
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
            speed_accuracy: vel_sigma.max(0.05),
            course_accuracy: if v.abs() > 0.1 { (vel_sigma / v.abs()).atan().max(0.02) } else { f64::NAN },
            ..Fix::new(self.at(now), p.lat, p.lon)
        };
        self.send(0, Msg::Fix(fix));
    }

    fn sense_gyro(&mut self, now: f64) {
        let g = self.setup.gyro;
        // With the accelerometer on, its samples carry the gyroscope's rate.
        if !g.enabled || self.setup.imu.enabled || !self.every(g.rate_hz, 3) {
            return;
        }
        let rate = self.gyro_rate();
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
            // Without its model the detector finds the cones only, by their colour. Posts
            // and walls it does not find at all.
            if (!model && o.kind != Kind::Cone) || o.kind == Kind::Post {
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
        if let Some(light) = self.setup.light {
            let (b, e, iso) = Self::exposure_for(light(now));
            let l = Lighting { stamp: self.at(now), ambient_lux: None, image_brightness: Some(b as f32), exposure_ms: Some(e as f32), iso: Some(iso as i32), torch: false };
            self.send(delay, Msg::Lighting(l));
        }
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
