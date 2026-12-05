//! The closed loop: a car with actuator lag, the sensors as the car will see them (late,
//! noisy, sometimes missing), and the node mirrors of `nodes.rs` on their own timers.
//!
//! Time advances in 5 ms ticks. Messages are delivered after a latency; every random
//! number comes from one seeded generator, so a run is reproducible from its `Setup`.

use crate::nodes::{DetectionMsg, LaserScanMsg, Motor, NavConfig, NavNode, SafetyConfig, SafetyNode, VescConfig, VescNode};
use crate::rng::Rng;
use crate::world::{ray_hit, Kind, Obstacle, Outline, Pose};
use robocar_autonomy::codes::nav as mode;
use robocar_autonomy::geo::{LatLon, LocalFrame};
use robocar_autonomy::pursuit::Path;
use robocar_autonomy::route::Route;
use robocar_autonomy::vision;
use std::collections::VecDeque;
use std::f64::consts::{PI, TAU};

pub const DT: f64 = 0.005;
/// Where the simulated world's (0, 0) is: a car park on the UCSD campus.
pub const ORIGIN: LatLon = LatLon { lat: 32.8801, lon: -117.2340 };

/// The physical car.
#[derive(Clone, Copy, Debug)]
pub struct CarModel {
    pub outline: Outline,
    pub wheelbase: f64,
    pub lidar_x: f64,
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
    /// Delay from `cmd_vel` to the VESC acting on it, ticks.
    pub cmd_latency: u64,
}

impl Default for CarModel {
    fn default() -> Self {
        CarModel {
            outline: Outline { half_width: 0.15, front_x: 0.45, rear_x: 0.10 },
            wheelbase: 0.33,
            lidar_x: 0.25,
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
    /// Fix and velocity rate, Hz (1 or 10 on the car's receiver).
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
}

impl Default for GnssModel {
    fn default() -> Self {
        GnssModel { rate_hz: 10.0, white_sigma: 0.5, bias_sigma: 1.0, bias_tau: 60.0, latency: 0.2, vel_sigma: 0.1 }
    }
}

impl GnssModel {
    pub fn perfect() -> Self {
        GnssModel { rate_hz: 10.0, white_sigma: 0.0, bias_sigma: 0.0, bias_tau: 60.0, latency: 0.0, vel_sigma: 0.0 }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct LidarModel {
    pub beams: usize,
    pub range_max: f64,
    pub range_sigma: f64,
    /// Probability that a beam with a target returns nothing.
    pub beam_dropout: f64,
    /// Probability that a whole revolution is lost.
    pub scan_dropout: f64,
    /// Returns from the car itself, in the lidar frame (a mast, a wheel arch).
    pub self_returns: &'static [(f64, f64)],
}

impl Default for LidarModel {
    fn default() -> Self {
        LidarModel { beams: 450, range_max: 12.0, range_sigma: 0.01, beam_dropout: 0.05, scan_dropout: 0.02, self_returns: &[] }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct CameraModel {
    pub enabled: bool,
    pub rate_hz: f64,
    /// Capture to `detections` / `scan/depth`, s (exposure, USB, inference).
    pub latency: f64,
    pub hfov_deg: f64,
    pub depth_max: f64,
    /// Relative error of the distances.
    pub range_noise: f64,
    /// Probability that an object is missed in a frame.
    pub miss: f64,
}

impl Default for CameraModel {
    fn default() -> Self {
        CameraModel { enabled: true, rate_hz: 14.3, latency: 0.15, hfov_deg: 69.0, depth_max: 4.0, range_noise: 0.03, miss: 0.1 }
    }
}

/// Things that happen during a run.
#[derive(Clone, Debug)]
pub enum Event {
    /// A string on `nav/command`.
    Command(&'static str),
    Estop(bool),
    /// The navigator process dies (stops publishing) / the governor process dies.
    KillNav,
    KillSafety,
    /// The GNSS position jumps by this much (multipath), m.
    GnssJump(f64, f64),
}

#[derive(Clone, Debug)]
pub struct Setup {
    pub seed: u64,
    pub start: Pose,
    pub car: CarModel,
    pub gnss: GnssModel,
    pub lidar: LidarModel,
    pub camera: CameraModel,
    pub nav: NavConfig,
    pub safety: SafetyConfig,
    pub vesc: VescConfig,
    pub obstacles: Vec<Obstacle>,
    /// Routes the navigator can load, as polylines in world metres.
    pub routes: Vec<(&'static str, Vec<(f64, f64)>)>,
    pub events: Vec<(f64, Event)>,
    /// Windows (from, until) in which a sensor delivers nothing.
    pub lidar_off: Vec<(f64, f64)>,
    pub gnss_off: Vec<(f64, f64)>,
    pub camera_off: Vec<(f64, f64)>,
    /// Windows in which the detector's model does not see the frames (not loaded yet,
    /// failed): the cones are still found, by their colour, and nobody looks for people.
    pub model_off: Vec<(f64, f64)>,
    /// The joystick: Some((speed, steering)) while the dead-man button is held.
    pub teleop: Option<fn(f64) -> Option<(f64, f64)>>,
}

impl Default for Setup {
    fn default() -> Self {
        Setup {
            seed: 1,
            start: Pose::default(),
            car: CarModel::default(),
            gnss: GnssModel::default(),
            lidar: LidarModel::default(),
            camera: CameraModel::default(),
            nav: NavConfig::default(),
            safety: SafetyConfig::default(),
            vesc: VescConfig::default(),
            obstacles: Vec::new(),
            routes: Vec::new(),
            events: Vec::new(),
            lidar_off: Vec::new(),
            gnss_off: Vec::new(),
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
    pub cmd_speed: f64,
    pub gap: f64,
    pub yaw_err: f64,
}

/// What happened, in physical terms.
#[derive(Clone, Debug)]
pub struct Outcome {
    /// Smallest gap between the car's outline and anything, m, and when.
    pub min_gap: f64,
    pub min_gap_t: f64,
    /// Smallest gap while moving faster than 0.05 m/s.
    pub min_gap_moving: f64,
    /// Speed at the moment of the first contact, m/s (None: never touched).
    pub contact_speed: Option<f64>,
    pub max_speed: f64,
    pub distance: f64,
    /// Distance driven backwards, m.
    pub reversed: f64,
    /// When the navigator reported ARRIVED.
    pub arrived_at: Option<f64>,
    pub trace: Vec<Sample>,
}

enum Msg {
    Fix(f64, f64, bool),
    Vel(f64, f64),
    Odom(f64, f64),
    Scan(LaserScanMsg),
    DepthScan(LaserScanMsg),
    /// The frame's detections, and whether the model saw the frame.
    Detections(Vec<DetectionMsg>, bool),
    NavCmd(f64, f64),
    TeleopCmd(f64, f64),
    CmdVel(f64, f64),
    SafetyStatus(u8),
}

pub struct Sim {
    pub setup: Setup,
    pub tick: u64,
    pub pose: Pose,
    pub v: f64,
    pub steer: f64,
    pub nav: NavNode,
    pub safety: SafetyNode,
    pub vesc: VescNode,
    pub out: Outcome,
    rng: Rng,
    world: LocalFrame,
    queue: Vec<(u64, Msg)>,
    history: VecDeque<(Pose, f64)>,
    bias: (f64, f64),
    jump: (f64, f64),
    scan_ranges: Vec<f32>,
    teleop_active: bool,
    nav_alive: bool,
    safety_alive: bool,
    events: Vec<(f64, Event)>,
    last_safety_state: u8,
    last_cmd_speed: f64,
}

fn within(windows: &[(f64, f64)], t: f64) -> bool {
    windows.iter().any(|&(a, b)| t >= a && t < b)
}

impl Sim {
    pub fn new(setup: Setup) -> Self {
        let world = LocalFrame::new(ORIGIN);
        let mut rng = Rng::new(setup.seed);
        let mut nav = NavNode::new(setup.nav);
        for (name, pts) in &setup.routes {
            let wps = pts.iter().map(|&(x, y)| world.to_global(x, y)).collect();
            nav.routes.insert(name.to_string(), Route::new(name, wps).cleaned(0.05));
        }
        let bias = (setup.gnss.bias_sigma * rng.gauss(), setup.gnss.bias_sigma * rng.gauss());
        let mut events = setup.events.clone();
        events.sort_by(|a, b| a.0.total_cmp(&b.0));
        Sim {
            tick: 0,
            pose: setup.start,
            v: 0.0,
            steer: setup.car.steer_offset,
            nav,
            safety: SafetyNode::new(setup.safety),
            vesc: VescNode::new(setup.vesc),
            out: Outcome {
                min_gap: f64::INFINITY,
                min_gap_t: 0.0,
                min_gap_moving: f64::INFINITY,
                contact_speed: None,
                max_speed: 0.0,
                distance: 0.0,
                reversed: 0.0,
                arrived_at: None,
                trace: Vec::new(),
            },
            rng,
            world,
            queue: Vec::new(),
            history: VecDeque::new(),
            bias,
            jump: (0.0, 0.0),
            scan_ranges: vec![f32::INFINITY; setup.lidar.beams],
            teleop_active: false,
            nav_alive: true,
            safety_alive: true,
            events,
            last_safety_state: 0,
            last_cmd_speed: 0.0,
            setup,
        }
    }

    pub fn t(&self) -> f64 {
        self.tick as f64 * DT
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
        self.setup.obstacles.iter().filter(|o| o.active(t)).map(|o| self.setup.car.outline.gap(&self.pose, &o.shape)).fold(f64::INFINITY, f64::min)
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
            if self.nav.mode == mode::ARRIVED && self.v.abs() < 0.01 {
                break;
            }
        }
    }

    pub fn step(&mut self) {
        let now = self.t();

        // Scripted events.
        while self.events.first().is_some_and(|(t, _)| *t <= now) {
            let (_, e) = self.events.remove(0);
            match e {
                Event::Command(c) => {
                    if self.nav_alive {
                        let _ = self.nav.on_command(c);
                    }
                }
                Event::Estop(on) => self.safety.on_estop(on, now),
                Event::KillNav => self.nav_alive = false,
                Event::KillSafety => self.safety_alive = false,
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
                Msg::Fix(lat, lon, ok) => {
                    if self.nav_alive {
                        self.nav.on_fix(lat, lon, ok, now)
                    }
                }
                Msg::Vel(e, n) => {
                    if self.nav_alive {
                        self.nav.on_vel(e, n, now)
                    }
                }
                Msg::Odom(v, w) => {
                    if self.nav_alive {
                        self.nav.on_odom(v, w, now)
                    }
                }
                Msg::Scan(s) => {
                    self.nav.on_scan(&s, now);
                    self.safety.on_scan(&s, now);
                }
                Msg::DepthScan(s) => {
                    self.nav.on_depth_scan(&s, now);
                    self.safety.on_depth_scan(&s, now);
                }
                Msg::Detections(d, seen) => {
                    self.nav.on_detections(&d, if seen { 30.0 } else { 0.0 }, now);
                    // As the node: a frame the model did not see is no frame for the person latch.
                    if seen {
                        self.safety.on_detections(&d, now);
                    }
                }
                Msg::NavCmd(v, s) => self.safety.on_nav((v, s), now),
                Msg::TeleopCmd(v, s) => self.safety.on_teleop((v, s), now),
                Msg::CmdVel(v, s) => self.vesc.on_cmd_vel(v, s, now),
                Msg::SafetyStatus(s) => {
                    if self.nav_alive {
                        self.nav.on_safety(s, now)
                    }
                }
            }
        }

        // robocar-teleop: 20 Hz while the dead-man button is held, one zero on release.
        if self.every(20.0, 1) {
            match self.setup.teleop.and_then(|f| f(now)) {
                Some((v, s)) => {
                    self.teleop_active = true;
                    self.send(1, Msg::TeleopCmd(v, s));
                }
                None if self.teleop_active => {
                    self.teleop_active = false;
                    self.send(1, Msg::TeleopCmd(0.0, 0.0));
                }
                None => {}
            }
        }
        // robocar-navigator, 20 Hz.
        if self.nav_alive && self.every(20.0, 0) {
            if let Some((v, s)) = self.nav.timer(now) {
                self.send(1, Msg::NavCmd(v, s));
            }
            if self.nav.mode == mode::ARRIVED && self.out.arrived_at.is_none() {
                self.out.arrived_at = Some(now);
            }
        }
        // robocar-safety, 20 Hz, not in phase with the navigator.
        if self.safety_alive && self.every(20.0, 7) {
            let o = self.safety.timer(now);
            if let Some((v, s)) = o.cmd_vel {
                self.last_cmd_speed = v;
                let lat = self.setup.car.cmd_latency;
                self.send(lat, Msg::CmdVel(v, s));
            }
            if let Some(state) = o.status {
                self.last_safety_state = state;
                self.send(1, Msg::SafetyStatus(state));
            }
        }
        // robocar-vesc: command timeout every loop, telemetry (odom) at 20 Hz.
        self.vesc.tick(now);
        if self.every(20.0, 4) {
            let (v, w) = self.vesc.odom(self.v * self.setup.car.odom_scale);
            self.send(1, Msg::Odom(v, w));
        }

        self.sense(now);
        self.drive();
        self.measure(now);
        self.tick += 1;
    }

    /// The car moves for one tick.
    fn drive(&mut self) {
        let car = self.setup.car;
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
        let target = self.vesc.steer_angle() + car.steer_offset;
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
        if self.v.abs() > 0.05 {
            self.out.min_gap_moving = self.out.min_gap_moving.min(gap);
        }
        if gap <= 0.0 && self.out.contact_speed.is_none() {
            self.out.contact_speed = Some(self.v.abs());
        }
        self.out.max_speed = self.out.max_speed.max(self.v.abs());
        self.out.distance += self.v.abs() * DT;
        if self.v < 0.0 {
            self.out.reversed += -self.v * DT;
        }
        if self.tick % 10 == 0 {
            let yaw_err = self.nav.heading.yaw().map(|y| robocar_autonomy::wrap_pi(y - self.pose.yaw)).unwrap_or(f64::NAN);
            self.out.trace.push(Sample {
                t: now,
                pose: self.pose,
                v: self.v,
                steer: self.steer,
                nav_mode: self.nav.mode,
                safety_state: self.last_safety_state,
                cmd_speed: self.last_cmd_speed,
                gap,
                yaw_err,
            });
        }
    }

    fn sense(&mut self, now: f64) {
        self.sense_gnss(now);
        self.sense_lidar(now);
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
        if within(&self.setup.gnss_off, now) {
            return;
        }
        let (pose, v) = self.pose_at(g.latency);
        let p = self.world.to_global(pose.x + self.bias.0 + self.jump.0 + wx, pose.y + self.bias.1 + self.jump.1 + wy);
        self.send(0, Msg::Fix(p.lat, p.lon, true));
        // RMC: speed and course over ground (the node turns them into ENU east/north).
        self.send(0, Msg::Vel(v * pose.yaw.cos() + vx, v * pose.yaw.sin() + vy));
    }

    fn sense_lidar(&mut self, now: f64) {
        let l = self.setup.lidar;
        // One revolution takes 0.1 s = 20 ticks. The LD06 turns clockwise from its 0 mark
        // (straight ahead), so the beams just right of ahead are the oldest of a scan.
        let ticks_per_rev = 20u64;
        let phase = self.tick % ticks_per_rev;
        let t = self.t();
        let lidar = self.pose.to_world((self.setup.car.lidar_x, 0.0));
        let first = (phase as usize * l.beams) / ticks_per_rev as usize;
        let last = ((phase as usize + 1) * l.beams) / ticks_per_rev as usize;
        for k in first..last {
            let device_angle = TAU * k as f64 / l.beams as f64; // clockwise
            let a = -device_angle; // counter-clockwise, as robocar-ld06 publishes
            let world_angle = self.pose.yaw + a;
            let mut r = f64::INFINITY;
            for o in self.setup.obstacles.iter().filter(|o| o.tall && o.active(t)) {
                if let Some(d) = ray_hit(lidar, world_angle, &o.shape) {
                    r = r.min(d);
                }
            }
            let idx = (((a + PI).rem_euclid(TAU) / TAU) * l.beams as f64).round() as usize % l.beams;
            let seen = r <= l.range_max && r >= 0.02 && self.rng.uniform() >= l.beam_dropout;
            self.scan_ranges[idx] = if seen { (r + l.range_sigma * self.rng.gauss()).max(0.02) as f32 } else { f32::INFINITY };
        }
        if phase == ticks_per_rev - 1 {
            let mut ranges = std::mem::replace(&mut self.scan_ranges, vec![f32::INFINITY; l.beams]);
            for &(x, y) in l.self_returns {
                let a = y.atan2(x);
                let idx = (((a + PI).rem_euclid(TAU) / TAU) * l.beams as f64).round() as usize % l.beams;
                ranges[idx] = ranges[idx].min(x.hypot(y) as f32);
            }
            let lost = self.rng.uniform() < l.scan_dropout || within(&self.setup.lidar_off, now);
            if !lost {
                let msg = LaserScanMsg { angle_min: -PI as f32, angle_increment: (TAU / l.beams as f64) as f32, scan_time: (ticks_per_rev as f64 * DT) as f32, range_min: 0.02, range_max: l.range_max as f32, ranges };
                self.send(2, Msg::Scan(msg));
            }
        }
    }

    fn sense_camera(&mut self, now: f64) {
        let c = self.setup.camera;
        if !c.enabled || !self.every(c.rate_hz, 5) || within(&self.setup.camera_off, now) {
            return;
        }
        let car = self.setup.car;
        let t = self.t();
        let half_fov = c.hfov_deg.to_radians() / 2.0;
        let delay = (c.latency / DT).round() as u64;
        let pose = self.pose;

        // robocar-detector: one Detection per person and cone in view. Without its model
        // it finds the cones only.
        let seen = !within(&self.setup.model_off, now);
        let mut dets = Vec::new();
        for o in self.setup.obstacles.iter().filter(|o| o.active(t) && o.kind != Kind::Wall && (seen || o.kind != Kind::Person)) {
            let (cx, cy) = pose.to_car(o.centre());
            let fwd = cx - car.camera_x;
            if fwd < 0.3 || (cy.atan2(fwd)).abs() > half_fov || fwd.hypot(cy) > 8.0 || self.rng.uniform() < c.miss {
                continue;
            }
            let scale = 1.0 + c.range_noise * self.rng.gauss();
            // The detector reports the surface it sees, not the centre.
            let (cx, cy) = (car.camera_x + (fwd - o.radius()).max(0.1) * scale, cy * scale);
            let fwd = cx - car.camera_x;
            let person = o.kind == Kind::Person;
            // As robocar-detector: person_margin 0.45, path_margin 0.15, in_path_range 4.
            let band = 0.15 + if person { 0.45 } else { 0.15 };
            let in_path = vision::in_path(fwd, (cy.abs() - o.radius()).max(0.0), band, 4.0);
            dets.push(DetectionMsg { class_name: if person { "person" } else { "traffic cone" }, distance: fwd.hypot(cy) as f32, x: cx as f32, y: cy as f32, in_path });
        }
        self.send(delay, Msg::Detections(dets, seen));

        // scan/depth: 1 degree sectors from the rear axle, -90..90 degrees, for whatever
        // the stereo depth sees (tall or low) inside its field of view and range.
        let mut ranges = vec![f32::INFINITY; 180];
        let origin = (pose.x, pose.y);
        for (b, slot) in ranges.iter_mut().enumerate() {
            let a = (b as f64 - 90.0 + 0.5).to_radians();
            let mut r = f64::INFINITY;
            for o in self.setup.obstacles.iter().filter(|o| o.active(t)) {
                if let Some(d) = ray_hit(origin, pose.yaw + a, &o.shape) {
                    r = r.min(d);
                }
            }
            if !r.is_finite() {
                continue;
            }
            let hit = (origin.0 + r * (pose.yaw + a).cos(), origin.1 + r * (pose.yaw + a).sin());
            let (hx, hy) = pose.to_car(hit);
            let fwd = hx - car.camera_x;
            if fwd > 0.2 && fwd <= c.depth_max && (hy.atan2(fwd)).abs() <= half_fov {
                *slot = (r * (1.0 + c.range_noise * self.rng.gauss())) as f32;
            }
        }
        let msg = LaserScanMsg { angle_min: (-90f64).to_radians() as f32, angle_increment: 1f64.to_radians() as f32, scan_time: 0.0, range_min: 0.05, range_max: (c.depth_max + car.camera_x + 0.5) as f32, ranges };
        self.send(delay, Msg::DepthScan(msg));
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
                    "t={:6.2} x={:7.2} y={:7.2} yaw={:6.1} v={:5.2} steer={:6.3} mode={} safety={} cmd={:5.2} gap={:6.2} yaw_err={:6.1}",
                    s.t,
                    s.pose.x,
                    s.pose.y,
                    s.pose.yaw.to_degrees(),
                    s.v,
                    s.steer,
                    s.nav_mode,
                    s.safety_state,
                    s.cmd_speed,
                    s.gap.min(99.0),
                    s.yaw_err.to_degrees()
                );
            }
        }
    }
}
