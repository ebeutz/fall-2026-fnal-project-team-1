//! The closed loop: a car with actuator lag, the sensors as the car will see them (late,
//! noisy, sometimes missing), and the nodes of `nodes.rs` on their own timers.
//!
//! The line camera stands in for robocar-detector's line finding: from the painted track
//! (dashes, worn stretches) it reports what the finder reports, the line from the
//! nearest paint in view onwards in the car's frame, with the gaps it bridges filled
//! and with noise; `track_line`'s own tests show the finder does that on images. The
//! simulator in `crates/robocar_sim` runs the real finder on rendered images.
//!
//! Time advances in 5 ms ticks. Messages are delivered after a latency; every random
//! number comes from one seeded generator, so a run is reproducible from its `Setup`.

use crate::nodes::{nav_config, DetectionMsg, LaserScanMsg, Motor, NavNode, SafetyConfig, SafetyNode, SafetyStatusMsg, VescConfig, VescNode};
use crate::rng::Rng;
use crate::world::{ray_hit, Kind, Obstacle, Outline, Pose};
use robocar_autonomy::codes::nav as mode;
use robocar_autonomy::follow::{FollowParams, LineObs};
use robocar_autonomy::track_line::describe;
use robocar_autonomy::vision;
use std::collections::VecDeque;
use std::f64::consts::{PI, TAU};

pub const DT: f64 = 0.005;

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

/// The track's centre line: a polyline resampled every `STEP` m, and the paint on it.
#[derive(Clone, Debug)]
pub struct Track {
    pub points: Vec<(f64, f64)>,
    pub closed: bool,
    /// Paint marks this long, with gaps this long between them (m): a dashed line.
    pub dash: f64,
    pub gap: f64,
    /// Stretches (from, until along the line, m) where the paint is worn away.
    pub worn: Vec<(f64, f64)>,
}

/// Spacing of the track's points, m.
pub const STEP: f64 = 0.05;

impl Track {
    /// Through `corners` (a closed track ends where it starts; give the start once).
    pub fn new(corners: &[(f64, f64)], closed: bool) -> Track {
        let mut c = corners.to_vec();
        if closed {
            c.push(corners[0]);
        }
        let mut points = Vec::new();
        for w in c.windows(2) {
            let (a, b) = (w[0], w[1]);
            let len = (b.0 - a.0).hypot(b.1 - a.1);
            let n = (len / STEP).round().max(1.0) as usize;
            for k in 0..n {
                let f = k as f64 / n as f64;
                points.push((a.0 + (b.0 - a.0) * f, a.1 + (b.1 - a.1) * f));
            }
        }
        if !closed {
            points.push(*c.last().unwrap());
        }
        Track { points, closed, dash: 0.6, gap: 0.4, worn: Vec::new() }
    }

    pub fn length(&self) -> f64 {
        self.points.len() as f64 * STEP
    }

    fn s(&self, i: usize) -> f64 {
        i as f64 * STEP
    }

    fn painted(&self, i: usize) -> bool {
        let s = self.s(i);
        s.rem_euclid(self.dash + self.gap) < self.dash && !self.worn.iter().any(|&(a, b)| s >= a && s < b)
    }

    /// The point `i` steps on from `from`, around a closed track.
    fn at(&self, i: isize) -> (f64, f64) {
        let n = self.points.len() as isize;
        if self.closed {
            self.points[i.rem_euclid(n) as usize]
        } else {
            self.points[i.clamp(0, n - 1) as usize]
        }
    }

    /// Distance from `p` to the line, and the index of the nearest point.
    pub fn nearest(&self, p: (f64, f64)) -> (f64, usize) {
        self.nearest_within(p, 0, self.points.len())
    }

    /// As `nearest`, among the points `from..from + count` (around a closed track).
    pub fn nearest_within(&self, p: (f64, f64), from: isize, count: usize) -> (f64, usize) {
        let n = self.points.len() as isize;
        let mut best = (f64::INFINITY, 0usize);
        for k in 0..count as isize {
            let i = if self.closed { (from + k).rem_euclid(n) } else { (from + k).clamp(0, n - 1) } as usize;
            let q = self.points[i];
            let d = (q.0 - p.0).hypot(q.1 - p.1);
            if d < best.0 {
                best = (d, i);
            }
        }
        // Between the nearest point and its neighbours.
        let i = best.1 as isize;
        let seg = |a: (f64, f64), b: (f64, f64)| crate::world::point_segment_dist(p, a, b);
        let d = seg(self.at(i - 1), self.at(i)).min(seg(self.at(i), self.at(i + 1)));
        (d.min(best.0), best.1)
    }

    /// Where the car starts: on the line at its beginning, facing along it.
    pub fn start(&self) -> Pose {
        let (a, b) = (self.points[0], self.points[4]);
        Pose { x: a.0, y: a.1, yaw: (b.1 - a.1).atan2(b.0 - a.0) }
    }
}

/// An oval: two straights of `straight` m joined by half circles of radius `r`,
/// starting at the beginning of the bottom straight, counter-clockwise.
pub fn oval(straight: f64, r: f64) -> Track {
    let mut c = vec![(0.0, 0.0), (straight, 0.0)];
    for k in 1..36 {
        let a = k as f64 / 36.0 * PI;
        c.push((straight + r * a.sin(), r - r * a.cos()));
    }
    c.push((straight, 2.0 * r));
    c.push((0.0, 2.0 * r));
    for k in 1..36 {
        let a = k as f64 / 36.0 * PI;
        c.push((-r * a.sin(), r + r * a.cos()));
    }
    Track::new(&c, true)
}

/// A figure eight of two circles of radius `r` that touch at the start, which is where
/// the line crosses itself.
pub fn figure_eight(r: f64) -> Track {
    let mut c = Vec::new();
    // Counter-clockwise round the left circle (centre (0, r)) from the crossing, then
    // clockwise round the right one (centre (0, -r)).
    for k in 0..72 {
        let a = k as f64 / 72.0 * TAU;
        c.push((r * a.sin(), r - r * a.cos()));
    }
    for k in 0..72 {
        let a = k as f64 / 72.0 * TAU;
        c.push((r * a.sin(), -r + r * a.cos()));
    }
    Track::new(&c, true)
}

/// Sharp bends: a zig-zag of straights joined by tight turns of radius `r` (left, right,
/// left, ...) that turn the car by `turn` rad each, open at both ends.
pub fn bends(r: f64, turn: f64, n: usize) -> Track {
    let mut c = vec![(0.0, 0.0)];
    let (mut x, mut y, mut th) = (4.0, 0.0, 0.0f64);
    c.push((x, y));
    for b in 0..n {
        let left = b % 2 == 0;
        let sign = if left { 1.0 } else { -1.0 };
        // Centre of the turn, to the side.
        let (cx, cy) = (x - sign * r * th.sin(), y + sign * r * th.cos());
        let steps = 24;
        for k in 1..=steps {
            let a = th + sign * turn * k as f64 / steps as f64;
            c.push((cx + sign * r * a.sin(), cy - sign * r * a.cos()));
        }
        th += sign * turn;
        let p = *c.last().unwrap();
        x = p.0 + 3.0 * th.cos();
        y = p.1 + 3.0 * th.sin();
        c.push((x, y));


    }
    Track::new(&c, false)
}

/// robocar-detector's line finding, as far as the navigator sees it.
#[derive(Clone, Copy, Debug)]
pub struct LineCamModel {
    pub rate_hz: f64,
    /// Capture to `track/line`, s.
    pub latency: f64,
    /// The floor is in view from this far ahead of the camera to `range`, m.
    pub near: f64,
    pub range: f64,
    pub hfov_deg: f64,
    /// Gaps in the paint the finder bridges, m.
    pub max_gap: f64,
    /// Sideways noise: per frame (the whole line) and per point, m.
    pub frame_sigma: f64,
    pub point_sigma: f64,
    /// Probability that the finder finds nothing in a frame (glare, motion blur).
    pub miss: f64,
}

impl Default for LineCamModel {
    fn default() -> Self {
        LineCamModel { rate_hz: 15.0, latency: 0.12, near: 0.3, range: 4.0, hfov_deg: 69.0, max_gap: 1.0, frame_sigma: 0.015, point_sigma: 0.004, miss: 0.03 }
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
}

#[derive(Clone, Debug)]
pub struct Setup {
    pub seed: u64,
    /// Where the car starts; None: at the start of the track (or at the origin).
    pub start: Option<Pose>,
    pub car: CarModel,
    pub track: Option<Track>,
    pub line_cam: LineCamModel,
    pub lidar: LidarModel,
    pub camera: CameraModel,
    pub nav: FollowParams,
    /// The steering calibration robocar-navigator loaded (trim, lookahead scale).
    pub saved_steering: Option<(f64, f64)>,
    pub safety: SafetyConfig,
    pub vesc: VescConfig,
    pub obstacles: Vec<Obstacle>,
    pub events: Vec<(f64, Event)>,
    /// Windows (from, until) in which a sensor delivers nothing.
    pub lidar_off: Vec<(f64, f64)>,
    pub camera_off: Vec<(f64, f64)>,
    /// Windows in which the line finder finds nothing (glare; the line painted over).
    pub line_off: Vec<(f64, f64)>,
    /// Windows in which the camera does not know the floor (calibrating).
    pub floor_unknown: Vec<(f64, f64)>,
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
            start: None,
            car: CarModel::default(),
            track: None,
            line_cam: LineCamModel::default(),
            lidar: LidarModel::default(),
            camera: CameraModel::default(),
            nav: nav_config(),
            saved_steering: None,
            safety: SafetyConfig::default(),
            vesc: VescConfig::default(),
            obstacles: Vec::new(),
            events: Vec::new(),
            lidar_off: Vec::new(),
            camera_off: Vec::new(),
            line_off: Vec::new(),
            floor_unknown: Vec::new(),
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
    /// Distance of the rear axle from the line, m (NaN without a track).
    pub lateral: f64,
    /// The navigator's steering trim, rad.
    pub trim: f64,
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
    /// Distance along the track, m (laps times its length on a closed one).
    pub progress: f64,
    /// When each lap was completed.
    pub laps: Vec<f64>,
    pub trace: Vec<Sample>,
}

enum Msg {
    Odom(f64),
    Line(LineObs),
    Scan(LaserScanMsg),
    DepthScan(LaserScanMsg),
    /// The frame's detections, and whether the model saw the frame.
    Detections(Vec<DetectionMsg>, bool),
    NavCmd(f64, f64),
    TeleopCmd(f64, f64),
    CmdVel(f64, f64),
    SafetyStatus(SafetyStatusMsg),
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
    queue: Vec<(u64, Msg)>,
    history: VecDeque<(Pose, f64)>,
    scan_ranges: Vec<f32>,
    teleop_active: bool,
    nav_alive: bool,
    safety_alive: bool,
    events: Vec<(f64, Event)>,
    last_safety_state: u8,
    last_cmd_speed: f64,
    /// Index of the track point nearest the car, followed along the track.
    track_index: Option<usize>,
}

fn within(windows: &[(f64, f64)], t: f64) -> bool {
    windows.iter().any(|&(a, b)| t >= a && t < b)
}

impl Sim {
    pub fn new(setup: Setup) -> Self {
        let rng = Rng::new(setup.seed);
        let nav = NavNode::new(setup.nav, setup.saved_steering);
        let mut events = setup.events.clone();
        events.sort_by(|a, b| a.0.total_cmp(&b.0));
        let start = setup.start.or_else(|| setup.track.as_ref().map(Track::start)).unwrap_or_default();
        let track_index = setup.track.as_ref().map(|t| t.nearest((start.x, start.y)).1);
        Sim {
            tick: 0,
            pose: start,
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
                progress: 0.0,
                laps: Vec::new(),
                trace: Vec::new(),
            },
            rng,
            queue: Vec::new(),
            history: VecDeque::new(),
            scan_ranges: vec![f32::INFINITY; setup.lidar.beams],
            teleop_active: false,
            nav_alive: true,
            safety_alive: true,
            events,
            last_safety_state: 0,
            last_cmd_speed: 0.0,
            track_index,
            setup,
        }
    }

    pub fn t(&self) -> f64 {
        self.tick as f64 * DT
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

    /// Run until `laps` laps are done, or `t_end`.
    pub fn run_laps(&mut self, laps: usize, t_end: f64) {
        while self.t() < t_end && self.out.laps.len() < laps {
            self.step();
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
                Msg::Odom(v) => {
                    if self.nav_alive {
                        self.nav.on_odom(v, now)
                    }
                }
                Msg::Line(obs) => {
                    if self.nav_alive {
                        self.nav.on_line(obs, now)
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
                let estop = self.safety.estop;
                self.send(1, Msg::SafetyStatus(SafetyStatusMsg { state, estop }));
            }
        }
        // robocar-vesc: command timeout every loop, telemetry (odom) at 20 Hz.
        self.vesc.tick(now);
        if self.every(20.0, 4) {
            let (v, _) = self.vesc.odom(self.v * self.setup.car.odom_scale);
            self.send(1, Msg::Odom(v));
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
            let lateral = self.follow_track();
            self.out.trace.push(Sample {
                t: now,
                pose: self.pose,
                v: self.v,
                steer: self.steer,
                nav_mode: self.nav.mode(),
                safety_state: self.last_safety_state,
                cmd_speed: self.last_cmd_speed,
                gap,
                lateral,
                trim: self.nav.follow.steer.trim,
            });
        }
    }

    /// Progress along the track (searching near where the car was, so that a figure
    /// eight's crossing does not confuse it), laps, and the distance from the line.
    fn follow_track(&mut self) -> f64 {
        let (Some(track), Some(prev)) = (&self.setup.track, self.track_index) else {
            return f64::NAN;
        };
        let window = (1.5 / STEP) as usize;
        let (d, i) = track.nearest_within((self.pose.x, self.pose.y), prev as isize - window as isize, 2 * window + 1);
        let n = track.points.len() as isize;
        let mut di = i as isize - prev as isize;
        if track.closed {
            if di > n / 2 {
                di -= n;
            } else if di < -n / 2 {
                di += n;
            }
        }
        self.track_index = Some(i);
        self.out.progress += di as f64 * STEP;
        if track.closed {
            let len = track.length();
            while self.out.progress >= len * (self.out.laps.len() + 1) as f64 {
                self.out.laps.push(self.t());
            }
        }
        d
    }

    fn sense(&mut self, now: f64) {
        self.sense_line(now);
        self.sense_lidar(now);
        self.sense_camera(now);
    }

    /// robocar-detector's `track/line`.
    fn sense_line(&mut self, now: f64) {
        let c = self.setup.line_cam;
        if !self.every(c.rate_hz, 3) || within(&self.setup.camera_off, now) {
            return;
        }
        let camera_ready = !within(&self.setup.floor_unknown, now);
        let delay = (c.latency / DT).round() as u64;
        let missed = self.rng.uniform() < c.miss || within(&self.setup.line_off, now) || !camera_ready;
        let frame_shift = c.frame_sigma * self.rng.gauss();
        let (pose, _) = self.pose_at(c.latency);
        // Taken out for the call (it borrows the generator), and put back.
        let track = self.setup.track.take();
        let points = match (&track, missed) {
            (Some(track), false) => self.line_in_view(track, &pose, frame_shift),
            _ => Vec::new(),
        };
        self.setup.track = track;
        let range: f64 = points.windows(2).map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1)).sum();
        let found = points.len() >= 2 && range >= 0.25;
        let curvature = if found { describe(&points).2 } else { 0.0 };
        let obs = LineObs { found, points: if found { points } else { Vec::new() }, confidence: if found { (0.4 + range / 5.0).min(0.95) } else { 0.0 }, camera_ready, curvature, age: c.latency };
        self.send(delay, Msg::Line(obs));
    }

    /// The line from the nearest paint in view onwards, in the car frame of `pose`, every
    /// 0.1 m, with the gaps up to `max_gap` bridged.
    fn line_in_view(&mut self, track: &Track, pose: &Pose, shift: f64) -> Vec<(f64, f64)> {
        let c = self.setup.line_cam;
        let cam_x = self.setup.car.camera_x;
        let half_fov = c.hfov_deg.to_radians() / 2.0;
        let n = track.points.len();
        let visible: Vec<usize> = (0..n)
            .filter(|&i| track.painted(i))
            .filter(|&i| {
                let (x, y) = pose.to_car(track.points[i]);
                let fwd = x - cam_x;
                fwd >= c.near && fwd.hypot(y) <= c.range && y.atan2(fwd).abs() <= half_fov
            })
            .collect();
        if visible.is_empty() {
            return Vec::new();
        }
        // Runs of paint with gaps of at most max_gap between them.
        let max_steps = (c.max_gap / STEP).round() as usize + 1;
        let mut runs: Vec<(usize, usize)> = Vec::new();
        for &i in &visible {
            match runs.last_mut() {
                Some(r) if i - r.1 <= max_steps => r.1 = i,
                _ => runs.push((i, i)),
            }
        }
        // Around the end of a closed track.
        if track.closed && runs.len() > 1 {
            let (first, last) = (runs[0], *runs.last().unwrap());
            if first.0 + n - last.1 <= max_steps {
                runs.pop();
                runs[0] = (last.0, first.1 + n);
            }
        }
        // As the finder: the longest run along the car's direction, nearest first.
        let point = |i: usize| pose.to_car(track.points[i % n]);
        let mut best: Option<(f64, Vec<(f64, f64)>)> = None;
        for &(a, b) in &runs {
            let (pa, pb) = (point(a), point(b));
            let forward = pb.0 >= pa.0;
            let idx: Vec<usize> = if forward { (a..=b).step_by(2).collect() } else { (a..=b).rev().step_by(2).collect() };
            let pts: Vec<(f64, f64)> = idx.iter().map(|&i| point(i)).collect();
            if pts.len() < 2 {
                continue;
            }
            // Its direction near the car: not across the car's way (the other loop of a
            // figure eight, seen at the crossing).
            let k = pts.len().min(6) - 1;
            let dir = (pts[k].1 - pts[0].1).atan2(pts[k].0 - pts[0].0);
            if dir.abs() > 1.2 {
                continue;
            }
            let len = (b - a) as f64 * STEP;
            let score = len - 2.0 * pts[0].1.abs();
            if best.as_ref().is_none_or(|(s, _)| score > *s) {
                best = Some((score, pts));
            }
        }
        let Some((_, pts)) = best else { return Vec::new() };
        pts.into_iter().map(|(x, y)| (x, y + shift + c.point_sigma * self.rng.gauss())).collect()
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

    /// Largest and RMS distance of the rear axle from the line, over the samples taken
    /// while the navigator was following (not avoiding) from `after` s.
    pub fn lateral(&self, after: f64) -> (f64, f64) {
        let (mut max, mut sq, mut n) = (0f64, 0.0, 0usize);
        for s in self.out.trace.iter().filter(|s| s.t >= after && s.nav_mode == mode::FOLLOWING && s.lateral.is_finite()) {
            max = max.max(s.lateral);
            sq += s.lateral * s.lateral;
            n += 1;
        }
        (max, if n > 0 { (sq / n as f64).sqrt() } else { 0.0 })
    }

    /// Seconds spent in a navigator mode.
    pub fn time_in(&self, m: u8) -> f64 {
        self.out.trace.iter().filter(|s| s.nav_mode == m).count() as f64 * 10.0 * DT
    }

    /// The first time the navigator was in a mode at or after `after`.
    pub fn first(&self, m: u8, after: f64) -> Option<f64> {
        self.out.trace.iter().find(|s| s.t >= after && s.nav_mode == m).map(|s| s.t)
    }

    /// Print the run, one line per `every` s, for debugging a scenario.
    #[allow(dead_code)]
    pub fn dump(&self, every: f64) {
        let mut next = 0.0;
        for s in &self.out.trace {
            if s.t + 1e-9 >= next {
                next += every;
                println!(
                    "t={:6.2} x={:7.2} y={:7.2} yaw={:6.1} v={:5.2} steer={:6.3} mode={} safety={} cmd={:5.2} gap={:6.2} lat={:5.2} trim={:6.3}",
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
                    s.lateral,
                    s.trim
                );
            }
        }
    }
}
