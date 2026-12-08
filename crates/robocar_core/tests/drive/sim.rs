//! The closed loop: a car with actuator lag, the phone's sensors as the car will see them
//! (late, noisy, sometimes missing), the real `Control` (controller, navigator, governor)
//! at 20 Hz, and the real VESC driver talking the VESC protocol to an emulated VESC.
//!
//! The car, the VESC and the sensors are `robocar_sim`'s (the app's simulator runs the
//! same ones in real time); this is the harness around them: the scenario, the clock and
//! the messages between the parts.
//!
//! Time advances in 5 ms ticks; `Control` and the driver get it as Instants a fixed epoch
//! plus the simulated time. Messages are delivered after a latency; every random number
//! comes from one seeded generator, so a run is reproducible from its `Setup`.

use crate::world::{Obstacle, Pose};
use robocar_autonomy::codes::nav as mode;
use robocar_autonomy::geo::{LatLon, LocalFrame};
use robocar_autonomy::pursuit::Path;
use robocar_autonomy::route::Route;
use robocar_core::config::Config;
use robocar_core::control::Control;
use robocar_core::msgs::{Detections, Fix, Gamepad, Imu, Lighting, Magnetic, MagneticReference};
use robocar_core::vesc::{Reply, VescDriver};
use robocar_hw::ld06::Revolution;
use robocar_sim::ld06::{LidarModel, Ld06, Receiver};
use robocar_sim::physics::{Held, Physics};
use robocar_sim::sensors::{exposure_for, SensorGen};
use robocar_sim::vesc::EmulatedVesc;
use std::time::{Duration, Instant};

pub use robocar_sim::models::*;

/// The gamepad's sticks over time: (throttle, steering) at a time, or released.
pub type Stick = fn(f64) -> Option<(f64, f64)>;

pub const DT: f64 = 0.005;
/// Where the simulated world's (0, 0) is: a car park on the UCSD campus.
pub const ORIGIN: LatLon = LatLon { lat: 32.8801, lon: -117.2340 };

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
    /// `max_steering`. The governor's `[safety] max_speed` is set to 3 m/s here too (the
    /// shipped 2 m/s would cap every test of driving faster).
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
    /// The optional LD06 lidar (`robocar_sim::ld06`; its bytes read back by the car's
    /// parser), where `cfg.lidar` says it sits; None: no lidar, as shipped.
    pub lidar: Option<LidarModel>,
    /// Windows in which the lidar's USB cable is out.
    pub lidar_off: Vec<(f64, f64)>,
}

impl Default for Setup {
    fn default() -> Self {
        let mut cfg = Config::default();
        cfg.teleop.turbo_speed = 3.0;
        cfg.safety.max_speed = 3.0;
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
            lidar: None,
            lidar_off: Vec::new(),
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
    /// A lidar revolution and when its last packet arrived.
    Lidar(Revolution, f64),
    ToVesc(Vec<u8>),
    FromVesc(Vec<u8>),
}

pub struct Sim {
    pub setup: Setup,
    pub tick: u64,
    /// The car's true state (`sim.pose`, `sim.v`, `sim.steer`, `sim.yaw_rate` through
    /// `Deref`).
    pub car: Physics,
    pub control: Control,
    driver: VescDriver,
    vesc: EmulatedVesc,
    /// The sensors' random numbers and slow errors.
    sens: SensorGen,
    pub out: Outcome,
    epoch: Instant,
    _routes: tempfile::TempDir,
    queue: Vec<(u64, Msg)>,
    control_alive: bool,
    press_b: bool,
    events: Vec<(f64, Event)>,
    /// The wheels are held (`Event::Blocked`).
    blocked: bool,
    /// The lidar, the car's end of its serial line, and its random numbers.
    lidar: Option<(Ld06, Receiver, robocar_sim::rng::Rng)>,
}

impl std::ops::Deref for Sim {
    type Target = Physics;
    fn deref(&self) -> &Physics {
        &self.car
    }
}

/// A scenario may move the car (carry it somewhere): `sim.pose = ...`.
impl std::ops::DerefMut for Sim {
    fn deref_mut(&mut self) -> &mut Physics {
        &mut self.car
    }
}

fn within(windows: &[(f64, f64)], t: f64) -> bool {
    windows.iter().any(|&(a, b)| t >= a && t < b)
}

impl Sim {
    pub fn new(setup: Setup) -> Self {
        let world = LocalFrame::new(ORIGIN);
        let dir = tempfile::tempdir().unwrap();
        for (name, pts) in &setup.routes {
            let wps = pts.iter().map(|&(x, y)| world.to_global(x, y)).collect();
            std::fs::write(dir.path().join(format!("{name}.gpx")), Route::new(name, wps).cleaned(0.05).to_gpx()).unwrap();
        }
        let epoch = Instant::now();
        let control = Control::new(setup.cfg.clone(), dir.path().to_path_buf(), epoch);
        let driver = VescDriver::new(setup.cfg.vesc.clone(), 0.0);
        let sens = SensorGen::new(setup.seed, world, &setup.gnss);
        let mut events = setup.events.clone();
        events.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut sim = Sim {
            tick: 0,
            car: Physics::new(setup.start, setup.car.steer_offset),
            control,
            driver,
            vesc: EmulatedVesc::default(),
            sens,
            out: Outcome { min_gap: f64::INFINITY, min_gap_t: 0.0, contact_speed: None, max_speed: 0.0, distance: 0.0, arrived_at: None, trace: Vec::new(), alerts: Vec::new() },
            epoch,
            _routes: dir,
            queue: Vec::new(),
            control_alive: true,
            press_b: false,
            events,
            blocked: false,
            lidar: setup.lidar.clone().map(|m| {
                let mut rng = robocar_sim::rng::Rng::new(setup.seed ^ 0x1d06);
                let start = rng.uniform() * 360.0;
                (Ld06::new(m, start), Receiver::default(), rng)
            }),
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

    fn every(&self, hz: f64, phase: u64) -> bool {
        let period = (1.0 / hz / DT).round().max(1.0) as u64;
        self.tick % period == phase % period
    }

    /// The gap between the car and the nearest obstacle present now.
    pub fn gap(&self) -> f64 {
        let t = self.t();
        self.setup.obstacles.iter().filter(|o| o.active(t)).map(|o| self.setup.car.outline.gap(&self.car.pose, o)).fold(f64::INFINITY, f64::min)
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
            if self.nav_mode() == mode::ARRIVED && self.car.v.abs() < 0.01 {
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
                Event::GnssJump(dx, dy) => self.sens.jump = (self.sens.jump.0 + dx, self.sens.jump.1 + dy),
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
                Msg::Lidar(rev, t) => {
                    let stamp = self.at(t);
                    self.control.on_lidar(&rev, stamp, at_now)
                }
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

    /// The speed the wheels' rotation stands for now (wheel slip, odometry error).
    fn odometry(&self, now: f64) -> f64 {
        let slip = self.setup.slip.iter().filter(|w| now >= w.0 && now < w.1).map(|w| w.2).next().unwrap_or(1.0);
        self.car.v * slip * self.setup.car.odom_scale
    }

    /// The VESC reads bytes from the driver: the replies.
    fn vesc_reads(&mut self, bytes: &[u8], now: f64) -> Vec<u8> {
        let (odometry, current) = (self.odometry(now), self.vesc.current(&self.car));
        self.vesc.reads(bytes, now, &self.setup.cfg.vesc, odometry, current)
    }

    /// The ground's height at a world point.
    fn height(&self, x: f64, y: f64) -> f64 {
        self.setup.ground.map_or(0.0, |h| h(x, y))
    }

    /// The car moves for one tick.
    fn drive(&mut self, now: f64) {
        self.vesc.timeout(now);
        let commanded = self.vesc.commanded_angle(&self.setup.cfg.vesc);
        let ground = self.setup.ground;
        let height = |x: f64, y: f64| ground.map_or(0.0, |h| h(x, y));
        self.car.step(&self.setup.car, self.vesc.motor, commanded, height, &self.setup.obstacles, now, Held { blocked: self.blocked }, DT);
        let erpm = self.odometry(now) * self.setup.cfg.vesc.speed_to_erpm_gain;
        self.vesc.turn(erpm, DT);
    }

    fn measure(&mut self, now: f64) {
        let gap = self.gap();
        if gap < self.out.min_gap {
            self.out.min_gap = gap;
            self.out.min_gap_t = now;
        }
        if gap <= 0.0 && self.out.contact_speed.is_none() {
            self.out.contact_speed = Some(self.car.v.abs());
        }
        self.out.max_speed = self.out.max_speed.max(self.car.v.abs());
        self.out.distance += self.car.v.abs() * DT;
        if self.tick % 10 == 0 {
            let yaw_err = self.control.navigator.yaw().map(|y| robocar_autonomy::wrap_pi(y - self.car.pose.yaw)).unwrap_or(f64::NAN);
            self.out.trace.push(Sample {
                t: now,
                pose: self.car.pose,
                v: self.car.v,
                steer: self.car.steer,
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
        self.sense_lidar(now);
    }

    /// The lidar's bytes in this tick, through the car's parser (none while unplugged:
    /// what was half received is gone).
    fn sense_lidar(&mut self, now: f64) {
        let Some((l, rx, rng)) = self.lidar.as_mut() else { return };
        if within(&self.setup.lidar_off, now) {
            rx.reset();
            return;
        }
        let active: Vec<Obstacle> = self.setup.obstacles.iter().filter(|o| o.active(now)).copied().collect();
        let bytes = l.step(&active, now, self.car.pose, DT, rng);
        let revs = rx.push(&bytes);
        for rev in revs {
            self.send(0, Msg::Lidar(rev, now));
        }
    }

    fn sense_imu(&mut self, now: f64) {
        let m = self.setup.imu;
        if !m.enabled || !self.every(m.rate_hz, 1) {
            return;
        }
        let stamp = self.at(now);
        let imu = self.sens.imu(&m, &self.setup.gyro, &self.car, stamp);
        let delay = (0.01 / DT).round() as u64;
        self.send(delay, Msg::Imu(imu));
    }

    fn sense_mag(&mut self, now: f64) {
        if !self.setup.mag.enabled || !self.every(self.setup.mag.rate_hz, 4) {
            return;
        }
        let current = self.vesc.current(&self.car);
        let field = self.sens.magnetic(&self.setup.mag, self.car.pose, current);
        let delay = (0.02 / DT).round() as u64;
        self.send(delay, Msg::Magnetic(Magnetic { stamp: self.at(now), field }));
    }

    fn sense_baro(&mut self, now: f64) {
        let b = self.setup.baro;
        if !b.enabled || !self.every(b.rate_hz, 6) {
            return;
        }
        let h = self.height(self.car.pose.x, self.car.pose.y);
        let p = self.sens.pressure(&b, h, self.car.v, now);
        self.send(2, Msg::Pressure(p, now));
    }

    fn sense_gnss(&mut self, now: f64) {
        let g = self.setup.gnss;
        if !self.every(g.rate_hz, 2) {
            return;
        }
        let bad_sigma = self.setup.gnss_bad.iter().filter(|w| now >= w.0 && now < w.1).map(|w| w.2).fold(0.0, f64::max);
        let off = within(&self.setup.gnss_off, now);
        let epoch = self.epoch;
        let at = |t: f64| epoch + Duration::from_secs_f64(t.max(0.0));
        if let Some(fix) = self.sens.gnss(&g, now, &self.car, DT, bad_sigma, off, at) {
            self.send(0, Msg::Fix(fix));
        }
    }

    fn sense_gyro(&mut self, now: f64) {
        let g = self.setup.gyro;
        // With the accelerometer on, its samples carry the gyroscope's rate.
        if !g.enabled || self.setup.imu.enabled || !self.every(g.rate_hz, 3) {
            return;
        }
        let rate = self.sens.gyro_rate(&g, self.car.yaw_rate);
        let delay = (g.latency / DT).round() as u64;
        self.send(delay, Msg::Gyro(rate, now));
    }

    fn sense_camera(&mut self, now: f64) {
        let c = self.setup.camera;
        if !c.enabled || !self.every(c.rate_hz, 5) || within(&self.setup.camera_off, now) {
            return;
        }
        let delay = (c.latency / DT).round() as u64;
        let model = !within(&self.setup.model_off, now);
        let active: Vec<Obstacle> = self.setup.obstacles.iter().filter(|o| o.active(now)).copied().collect();
        let objects = self.sens.camera(&c, &self.setup.car, self.car.pose, &active, model);
        let d = Detections { stamp: self.at(now), width: 640, height: 480, inference_ms: if model { 80.0 } else { 0.0 }, objects };
        self.send(delay, Msg::Detections(d));
        if let Some(light) = self.setup.light {
            let (b, e, iso) = exposure_for(light(now));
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
