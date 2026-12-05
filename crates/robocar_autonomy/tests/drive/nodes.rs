//! What the ROS nodes do around the library, so the library can be driven in a closed
//! loop without ROS.
//!
//! robocar-navigator's decisions are all `robocar_autonomy::follow::TrackFollower`'s: the
//! navigator below is only how the node feeds it (`NavNode`, from
//! `crates/robocar_nodes/src/bin/navigator.rs`). robocar-safety's command mux, freshness
//! checks and person latch, and robocar-vesc's command timeout, live in their nodes
//! (`safety.rs`, `vesc.rs`), which need ROS to compile, so they are repeated here
//! statement by statement, with wall-clock `Instant`s replaced by simulated seconds and
//! ROS parameters by plain fields. KEEP THEM IN STEP WITH THE NODES: a change to either
//! file must be made in both.

use robocar_autonomy::commands;
use robocar_autonomy::follow::{FollowParams, Inputs, LineObs, TrackFollower};
use robocar_autonomy::lidar::{self, CarGeometry, Scan};
use robocar_autonomy::safety::{govern, Decision, PersonLatch, SafetyParams, Situation};
use robocar_autonomy::steer_cal::SteerCal;
use robocar_autonomy::watch::PeopleWatch;

/// sensor_msgs/LaserScan, as far as the nodes read it.
#[derive(Clone, Debug)]
pub struct LaserScanMsg {
    pub angle_min: f32,
    pub angle_increment: f32,
    pub scan_time: f32,
    pub range_min: f32,
    pub range_max: f32,
    pub ranges: Vec<f32>,
}

impl LaserScanMsg {
    fn scan(&self) -> Scan<'_> {
        Scan { angle_min: self.angle_min, angle_increment: self.angle_increment, range_min: self.range_min, range_max: self.range_max, ranges: &self.ranges }
    }
}

/// robocar_interfaces/Detection, as far as the nodes read it.
#[derive(Clone, Debug)]
pub struct DetectionMsg {
    pub class_name: &'static str,
    pub distance: f32,
    pub x: f32,
    pub y: f32,
    pub in_path: bool,
}

// ------------------------------------------------------------------------------------
// robocar-safety

/// `[nodes.safety.params]` of config/robocar.toml over the node's declared defaults.
#[derive(Clone, Copy, Debug)]
pub struct SafetyConfig {
    pub geo: CarGeometry,
    pub wheelbase: f64,
    pub max_steering: f64,
    pub params: SafetyParams,
    pub max_range: f64,
    pub scan_timeout: f64,
    pub use_depth: bool,
    pub cmd_timeout: f64,
    pub person_stop: f64,
    pub person_hold: f64,
    pub estop_at_start: bool,
}

impl Default for SafetyConfig {
    fn default() -> Self {
        SafetyConfig {
            geo: CarGeometry { half_width: 0.15, margin: 0.10, lidar_x: 0.25, front_x: 0.45, rear_x: 0.10 },
            wheelbase: 0.33,
            max_steering: 0.26,
            params: SafetyParams { stop_distance: 0.35, decel: 1.0, reaction_time: 0.5, max_speed: 3.0, max_reverse: 1.0, blind_speed: 0.0, min_speed: 0.2 },
            max_range: 10.0,
            scan_timeout: 0.5,
            use_depth: true,
            cmd_timeout: 0.5,
            person_stop: 3.0,
            person_hold: 1.0,
            estop_at_start: false,
        }
    }
}

/// The camera counts as stopped after this long without a detections message (s).
const CAMERA_QUIET: f64 = 1.0;

/// What one cycle of the governor's timer did.
#[derive(Clone, Debug)]
pub struct SafetyOut {
    /// The Twist published on `cmd_vel` (speed, steering angle), if any.
    pub cmd_vel: Option<(f64, f64)>,
    pub decision: Decision,
    pub source: &'static str,
    /// `safety/status` is published at 10 Hz: the state, when it was.
    pub status: Option<u8>,
    /// Free distance along the commanded arc, as the governor saw it.
    pub arc: Option<f64>,
}

pub struct SafetyNode {
    pub cfg: SafetyConfig,
    teleop: Option<((f64, f64), f64)>,
    nav: Option<((f64, f64), f64)>,
    points: Option<(Vec<(f64, f64)>, f64)>,
    scan_time: f64,
    depth_points: Option<(Vec<(f64, f64)>, f64)>,
    person: PersonLatch,
    detections_at: Option<f64>,
    pub estop: bool,
    last_source: &'static str,
    last_status: Option<f64>,
}

impl SafetyNode {
    pub fn new(cfg: SafetyConfig) -> Self {
        SafetyNode {
            cfg,
            teleop: None,
            nav: None,
            points: None,
            scan_time: 0.0,
            depth_points: None,
            person: PersonLatch::default(),
            detections_at: None,
            estop: cfg.estop_at_start,
            last_source: "",
            last_status: None,
        }
    }

    /// `cmd_vel/teleop` subscription.
    pub fn on_teleop(&mut self, cmd: (f64, f64), now: f64) {
        self.teleop = Some((cmd, now));
    }

    /// `cmd_vel/nav` subscription.
    pub fn on_nav(&mut self, cmd: (f64, f64), now: f64) {
        self.nav = Some((cmd, now));
    }

    /// `scan` subscription.
    pub fn on_scan(&mut self, s: &LaserScanMsg, now: f64) {
        let pts = lidar::scan_points(&s.scan(), &self.cfg.geo);
        self.points = Some((pts, now));
        self.scan_time = if s.scan_time.is_finite() { (s.scan_time as f64).clamp(0.0, 1.0) } else { 0.1 };
    }

    /// `scan/depth` subscription.
    pub fn on_depth_scan(&mut self, s: &LaserScanMsg, now: f64) {
        if !self.cfg.use_depth {
            return;
        }
        // Centred on the rear axle, not on the lidar.
        let pts = lidar::scan_points(&s.scan(), &CarGeometry { lidar_x: 0.0, ..self.cfg.geo });
        self.depth_points = Some((pts, now));
    }

    /// `detections` subscription, for a frame the detector's GPU model saw. The node
    /// passes only those to the person latch (`inference_ms` > 0): a frame with the cones
    /// alone does not show the path clear of people, and is to the latch no frame at all.
    pub fn on_detections(&mut self, d: &[DetectionMsg], now: f64) {
        let nearest = d
            .iter()
            .filter(|o| o.class_name == "person" && o.in_path && o.distance.is_finite())
            .map(|o| o.distance as f64)
            .fold(f64::INFINITY, f64::min);
        self.detections_at = Some(now);
        self.person.frame(nearest.is_finite().then_some(nearest), now);
    }

    /// `safety/estop` subscription.
    pub fn on_estop(&mut self, on: bool, now: f64) {
        if self.estop && !on && self.person.waiting_for_camera(now, CAMERA_QUIET) {
            self.person.clear();
        }
        self.estop = on;
    }

    /// The 20 Hz timer.
    pub fn timer(&mut self, now: f64) -> SafetyOut {
        let c = self.cfg;
        let fresh = |t: f64, timeout: f64| now - t <= timeout;
        let geo = c.geo;
        let range = c.max_range;

        let (mut cmd, source) = match (&self.teleop, &self.nav) {
            (Some((t, at)), _) if fresh(*at, c.cmd_timeout) => (Some(*t), "teleop"),
            (_, Some((t, at))) if fresh(*at, c.cmd_timeout) => (Some(*t), "nav"),
            _ => (None, ""),
        };
        if let Some(c) = &mut cmd {
            if !c.0.is_finite() || !c.1.is_finite() {
                *c = (0.0, 0.0);
            }
        }

        let depth_fresh = self.depth_points.as_ref().filter(|(_, at)| fresh(*at, c.scan_timeout));
        let depth: &[(f64, f64)] = depth_fresh.map(|(p, _)| p.as_slice()).unwrap_or(&[]);
        let merged: Option<Vec<(f64, f64)>> =
            self.points.as_ref().filter(|(_, at)| fresh(*at, c.scan_timeout)).map(|(p, _)| p.iter().chain(depth).copied().collect());
        let points = merged.as_ref();
        let since = |at: f64| now - at;
        let age = self.points.as_ref().map_or(0.0, |(_, at)| since(*at) + self.scan_time).max(depth_fresh.map_or(0.0, |(_, at)| since(*at)));
        let steer = cmd.map(|c| c.1).unwrap_or(0.0);
        let circles = lidar::curvatures(steer, c.max_steering, c.wheelbase);
        let _clearance = points.map(|p| lidar::clearance(p, &geo, range));
        let arc = points.map(|p| circles.iter().map(|&k| lidar::free_along_arc(p, k, &geo, range)).fold(range, f64::min));
        // Backing up, the car follows the same circle the other way.
        let behind = points.map(|p| circles.iter().map(|&k| lidar::free_behind_arc(p, k, &geo, range)).fold(range, f64::min));

        let person = self.person.person(c.person_hold);
        let person_unconfirmed = self.person.waiting_for_camera(now, CAMERA_QUIET);
        let situation = Situation {
            free_ahead: arc,
            free_behind: behind,
            person_in_path: if person_unconfirmed { Some(0.0) } else { person },
            estop: self.estop,
            age,
            person_age: self.person.age(now),
        };
        let requested = cmd.map(|c| c.0).unwrap_or(0.0);
        let d = govern(requested, &situation, &c.params, c.person_stop);

        let cmd_vel = match (&cmd, self.estop) {
            (Some(c), _) => {
                self.last_source = source;
                Some((d.speed, c.1))
            }
            (None, true) => Some((0.0, 0.0)),
            (None, false) => {
                if !self.last_source.is_empty() {
                    // The driver went quiet: one zero, then silence (VESC timeout).
                    self.last_source = "";
                    Some((0.0, 0.0))
                } else {
                    None
                }
            }
        };

        // Status at 10 Hz.
        let status = if self.last_status.is_some_and(|t| now - t < 0.1 - 1e-9) {
            None
        } else {
            self.last_status = Some(now);
            Some(d.state)
        };
        SafetyOut { cmd_vel, decision: d, source, status, arc }
    }
}

// ------------------------------------------------------------------------------------
// robocar-navigator (crates/robocar_nodes/src/bin/navigator.rs): the decisions are the
// library's `TrackFollower`; what is repeated here is only how the node feeds it.

/// `[nodes.navigator.params]` of config/robocar.toml over the node's declared defaults.
pub fn nav_config() -> FollowParams {
    FollowParams::default()
}

/// The camera-detected cones are kept this long (s), as the node does.
const CONE_KEEP: f64 = 0.6;
/// Obstacle points older than this are not used (s).
const FRESH: f64 = 0.5;

pub struct NavNode {
    pub follow: TrackFollower,
    pub cone_radius: f64,
    odom_at: Option<f64>,
    points: Option<(Vec<(f64, f64)>, f64)>,
    depth_points: Option<(Vec<(f64, f64)>, f64)>,
    cones: Vec<(f64, f64, f64)>,
    safety: Option<(SafetyStatusMsg, f64)>,
    people: PeopleWatch,
    sent_stop: bool,
    last_cycle: Option<f64>,
}

/// robocar_interfaces/SafetyStatus, as far as the navigator reads it.
#[derive(Clone, Copy, Debug)]
pub struct SafetyStatusMsg {
    pub state: u8,
    pub estop: bool,
}

impl NavNode {
    pub fn new(params: FollowParams, saved_steering: Option<(f64, f64)>) -> Self {
        NavNode {
            follow: TrackFollower::new(params, SteerCal::new(saved_steering)),
            cone_radius: 0.2,
            odom_at: None,
            points: None,
            depth_points: None,
            cones: Vec::new(),
            safety: None,
            people: PeopleWatch::default(),
            sent_stop: true,
            last_cycle: None,
        }
    }

    pub fn mode(&self) -> u8 {
        self.follow.mode()
    }

    /// `track/line` subscription.
    pub fn on_line(&mut self, obs: LineObs, now: f64) {
        self.follow.line(obs, now);
    }

    /// `odom` subscription.
    pub fn on_odom(&mut self, speed: f64, now: f64) {
        let dt = self.odom_at.map(|t| now - t).unwrap_or(0.0).min(0.5);
        self.odom_at = Some(now);
        self.follow.odom(speed, dt);
    }

    /// `scan` subscription.
    pub fn on_scan(&mut self, s: &LaserScanMsg, now: f64) {
        let pts = lidar::scan_points(&s.scan(), &self.follow.params.geometry);
        self.points = Some((pts, now));
    }

    /// `scan/depth` subscription.
    pub fn on_depth_scan(&mut self, s: &LaserScanMsg, now: f64) {
        let pts = lidar::scan_points(&s.scan(), &CarGeometry { lidar_x: 0.0, ..self.follow.params.geometry });
        self.depth_points = Some((pts, now));
    }

    /// `detections` subscription. `inference_ms` is 0 on a frame the model did not see.
    pub fn on_detections(&mut self, d: &[DetectionMsg], inference_ms: f32, now: f64) {
        self.people.frame(inference_ms, now);
        self.cones.retain(|c| now - c.2 < CONE_KEEP);
        for o in d {
            if (o.class_name == "traffic cone" || o.class_name == "cone") && o.x.is_finite() && o.y.is_finite() && o.distance < 8.0 {
                self.cones.push((o.x as f64, o.y as f64, now));
            }
        }
    }

    /// `safety/status` subscription.
    pub fn on_safety(&mut self, s: SafetyStatusMsg, now: f64) {
        self.safety = Some((s, now));
    }

    /// `nav/command` subscription.
    pub fn on_command(&mut self, text: &str) -> Result<String, String> {
        commands::parse(text).and_then(|c| self.follow.command(c))
    }

    /// The 20 Hz timer: the command for `cmd_vel/nav`, if any.
    pub fn timer(&mut self, now: f64) -> Option<(f64, f64)> {
        let dt = self.last_cycle.map_or(0.05, |t| now - t).clamp(0.01, 0.2);
        self.last_cycle = Some(now);
        let fresh = |t: f64| now - t < FRESH;
        let mut points: Vec<(f64, f64)> = self.points.as_ref().filter(|(_, t)| fresh(*t)).map(|(p, _)| p.clone()).unwrap_or_default();
        if let Some((d, _)) = self.depth_points.as_ref().filter(|(_, t)| fresh(*t)) {
            points.extend_from_slice(d);
        }
        for &(x, y, _) in self.cones.iter().filter(|c| now - c.2 < CONE_KEEP) {
            points.extend(lidar::obstacle_points(x, y, self.cone_radius));
        }
        let safety = self.safety.as_ref().filter(|(_, t)| fresh(*t)).map(|(s, _)| *s);
        let inputs = Inputs {
            obstacles: &points,
            governor: safety.map(|s| s.state),
            estop: safety.is_some_and(|s| s.estop),
            people_looking: self.people.looking(now),
            people_why_not: self.people.why_not(),
        };
        match self.follow.step(&inputs, dt, now) {
            Some(cmd) => {
                self.sent_stop = false;
                Some(cmd)
            }
            None if !self.sent_stop => {
                self.sent_stop = true;
                Some((0.0, 0.0))
            }
            None => None,
        }
    }
}

// ------------------------------------------------------------------------------------
// robocar-vesc (crates/robocar_nodes/src/bin/vesc.rs), as far as the car's motion goes.

/// What the VESC is told to do with the motor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Motor {
    /// COMM_SET_RPM: closed-loop speed, m/s. At 0 the VESC brakes and holds the motor:
    /// this is what a zero speed command, the command timeout and the shutdown produce
    /// (`vesc::STOP`).
    Speed(f64),
    /// COMM_SET_CURRENT 0: the motor freewheels. What vesc.rs sent for a stop before it
    /// braked, and what the VESC does by itself 1 s after the last command.
    Coast,
}

#[derive(Clone, Copy, Debug)]
pub struct VescConfig {
    pub speed_to_erpm_gain: f64,
    pub max_erpm: f64,
    pub steer_gain: f64,
    pub steer_offset: f64,
    pub servo_min: f64,
    pub servo_max: f64,
    pub cmd_timeout: f64,
    pub wheelbase: f64,
    /// As vesc.rs: a zero speed (and the timeout) hold the motor at 0 rpm, which brakes.
    /// false switches the current off instead, which coasts (what the node did before).
    pub brake_on_zero: bool,
}

impl VescConfig {
    fn stop(&self) -> Motor {
        if self.brake_on_zero {
            Motor::Speed(0.0)
        } else {
            Motor::Coast
        }
    }
}

impl Default for VescConfig {
    fn default() -> Self {
        VescConfig { speed_to_erpm_gain: 4614.0, max_erpm: 20000.0, steer_gain: -1.2135, steer_offset: 0.5304, servo_min: 0.15, servo_max: 0.85, cmd_timeout: 0.5, wheelbase: 0.33, brake_on_zero: true }
    }
}

pub struct VescNode {
    pub cfg: VescConfig,
    pub motor: Motor,
    /// Last servo position sent (0..1).
    pub servo: Option<f64>,
    last_motor: Option<f64>,
}

impl VescNode {
    pub fn new(cfg: VescConfig) -> Self {
        VescNode { cfg, motor: Motor::Coast, servo: None, last_motor: None }
    }

    /// `cmd_vel` subscription.
    pub fn on_cmd_vel(&mut self, speed: f64, steer: f64, now: f64) {
        let c = &self.cfg;
        let m = c.max_erpm.abs() / c.speed_to_erpm_gain;
        self.motor = if speed == 0.0 { c.stop() } else { Motor::Speed(speed.clamp(-m, m)) };
        self.last_motor = Some(now);
        self.servo = Some((c.steer_gain * steer + c.steer_offset).clamp(c.servo_min, c.servo_max));
    }

    /// The I/O loop's timeout check.
    pub fn tick(&mut self, now: f64) {
        if self.last_motor.is_some_and(|t| now - t > self.cfg.cmd_timeout) {
            self.motor = self.cfg.stop();
            self.last_motor = None;
        }
    }

    /// The steering angle the servo position stands for, rad.
    pub fn steer_angle(&self) -> f64 {
        self.servo.map(|s| (s - self.cfg.steer_offset) / self.cfg.steer_gain).unwrap_or(0.0)
    }

    /// `odom`: (speed, yaw rate) from the measured speed and the commanded servo position.
    pub fn odom(&self, measured_speed: f64) -> (f64, f64) {
        (measured_speed, measured_speed * self.steer_angle().tan() / self.cfg.wheelbase.max(0.01))
    }
}
