//! Mirrors of the ROS nodes' glue, so the library can be driven in a closed loop without
//! ROS.
//!
//! The decisions of `robocar-safety` and `robocar-navigator` are not all in
//! `robocar_autonomy`: the command mux, the freshness checks and the person latch live in
//! `crates/robocar_nodes/src/bin/safety.rs`, and the navigator's state machine (heading
//! acquisition, avoiding, waiting, arriving) in `crates/robocar_nodes/src/bin/navigator.rs`.
//! That code needs ROS to compile, so it cannot be called from here. The types below repeat
//! it statement by statement, with wall-clock `Instant`s replaced by simulated seconds and
//! ROS parameters by plain fields. Each method names the callback it mirrors. KEEP THEM IN
//! STEP WITH THE NODES: a change to either file must be made in both.
//!
//! Not mirrored: route files and recording (file I/O), status messages for the website.

use robocar_autonomy::codes::{nav as mode, safety as sst};
use robocar_autonomy::commands::{self, NavCommand};
use robocar_autonomy::geo::{LatLon, LocalFrame};
use robocar_autonomy::lidar::{self, CarGeometry, Scan};
use robocar_autonomy::pursuit::{filter_position, gain_over, HeadingEstimator, Path, PursuitParams, Tracker};
use robocar_autonomy::route::Route;
use robocar_autonomy::watch::{Leaving, PeopleWatch};
use robocar_autonomy::safety::{govern, Decision, PersonLatch, SafetyParams, Situation};
use std::collections::HashMap;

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

/// A fix this far from the navigator's position estimate replaces it (m).
const POSITION_JUMP: f64 = 10.0;
/// Driving straight to find the heading is given up after this long (s).
const ACQUIRE_TIMEOUT: f64 = 15.0;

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
// robocar-navigator

/// `[nodes.navigator.params]` of config/robocar.toml over the node's declared defaults.
#[derive(Clone, Copy, Debug)]
pub struct NavConfig {
    pub cruise_speed: f64,
    pub min_speed: f64,
    pub wheelbase: f64,
    pub max_steer: f64,
    pub lookahead_min: f64,
    pub lookahead_gain: f64,
    pub lookahead_max: f64,
    pub decel: f64,
    pub lateral_accel: f64,
    pub goal_tolerance: f64,
    pub fix_timeout: f64,
    pub heading_min_speed: f64,
    pub heading_gain: f64,
    pub position_filter: f64,
    pub acquire_speed: f64,
    pub max_route_distance: f64,
    pub avoid_distance: f64,
    pub avoid_speed: f64,
    pub avoid_horizon: f64,
    pub avoid_min_free: f64,
    pub avoid_max_offset: f64,
    pub avoid_margin: f64,
    pub off_route_distance: f64,
    pub require_people_check: bool,
    pub cone_radius: f64,
    pub geo: CarGeometry,
}

impl Default for NavConfig {
    fn default() -> Self {
        NavConfig {
            cruise_speed: 1.2,
            min_speed: 0.4,
            wheelbase: 0.33,
            max_steer: 0.26,
            lookahead_min: 2.0,
            lookahead_gain: 1.0,
            lookahead_max: 6.0,
            decel: 0.8,
            lateral_accel: 1.5,
            goal_tolerance: 2.0,
            fix_timeout: 2.0,
            heading_min_speed: 0.3,
            heading_gain: 0.3,
            position_filter: 1.5,
            acquire_speed: 0.7,
            max_route_distance: 500.0,
            avoid_distance: 2.0,
            avoid_speed: 0.6,
            avoid_horizon: 4.0,
            avoid_min_free: 1.0,
            avoid_max_offset: 2.0,
            avoid_margin: 0.30,
            off_route_distance: 10.0,
            require_people_check: true,
            cone_radius: 0.2,
            geo: CarGeometry { half_width: 0.15, margin: 0.15, lidar_x: 0.25, front_x: 0.45, rear_x: 0.10 },
        }
    }
}

pub struct NavNode {
    pub cfg: NavConfig,
    /// Stands in for the files in `routes_dir`.
    pub routes: HashMap<String, Route>,
    pub mode: u8,
    pub route: Option<Route>,
    frame: Option<LocalFrame>,
    pub tracker: Option<Tracker>,
    pub heading: HeadingEstimator,
    fix: Option<(LatLon, f64)>,
    pub pos: Option<(f64, f64)>,
    odom_speed: f64,
    odom_at: Option<f64>,
    vel_at: Option<f64>,
    /// How far the car has moved (by odometry) while the navigator was not driving.
    idle_travel: f64,
    /// Since when the car has been driving straight to find its heading.
    acquire_since: Option<f64>,
    check_distance: bool,
    points: Option<(Vec<(f64, f64)>, f64)>,
    depth_points: Option<(Vec<(f64, f64)>, f64)>,
    cones: Vec<(f64, f64, f64)>,
    safety: Option<(u8, f64)>,
    speed_override: Option<f64>,
    avoid_clear_since: Option<f64>,
    /// The steering angle chosen in the last cycle of going around.
    avoid_steer: Option<f64>,
    /// The detour has gone as far from the route as it may.
    avoid_far: bool,
    pub last_cmd: (f64, f64),
    sent_stop: bool,
    pub message: String,
    pub remaining: f64,
    pub cross_track: f64,
    /// Whether the car is going away from the route instead of along it.
    leaving: Leaving,
    /// Whether the detector's model is looking for people in the camera's frames.
    people: PeopleWatch,
    /// The route is held because it is not.
    unwatched: bool,
}

impl NavNode {
    pub fn new(cfg: NavConfig) -> Self {
        NavNode {
            cfg,
            routes: HashMap::new(),
            mode: mode::IDLE,
            route: None,
            frame: None,
            tracker: None,
            heading: HeadingEstimator::default(),
            fix: None,
            pos: None,
            odom_speed: 0.0,
            odom_at: None,
            vel_at: None,
            idle_travel: 0.0,
            acquire_since: None,
            check_distance: false,
            points: None,
            depth_points: None,
            cones: Vec::new(),
            safety: None,
            speed_override: None,
            avoid_clear_since: None,
            avoid_steer: None,
            avoid_far: false,
            last_cmd: (0.0, 0.0),
            sent_stop: true,
            message: String::new(),
            remaining: f64::NAN,
            cross_track: f64::NAN,
            leaving: Leaving::default(),
            people: PeopleWatch::default(),
            unwatched: false,
        }
    }

    pub fn active(&self) -> bool {
        matches!(self.mode, mode::FOLLOWING | mode::WAITING | mode::AVOIDING | mode::NO_FIX)
    }

    /// The car's position as the navigator believes it, in its local frame.
    pub fn frame(&self) -> Option<LocalFrame> {
        self.frame
    }

    fn set_route(&mut self, r: Route) {
        let frame = LocalFrame::new(r.waypoints[0]);
        let pts = r.waypoints.iter().map(|p| frame.to_local(*p)).collect();
        self.tracker = Some(Tracker::new(Path::new(pts)));
        self.pos = self.fix.map(|(p, _)| frame.to_local(p));
        self.frame = Some(frame);
        self.message = format!("route '{}': {} waypoints, {:.0} m", r.name, r.waypoints.len(), r.length_m());
        self.route = Some(r);
    }

    fn restart(&mut self) -> Result<(), String> {
        let r = self.route.clone().ok_or("no route loaded")?;
        // Not driving until now: the car may have been driven by hand, carried or turned
        // round since its heading was last corrected. Find it again.
        if !self.active() {
            self.heading.reset();
        }
        self.idle_travel = 0.0;
        self.acquire_since = None;
        self.check_distance = true;
        self.leaving.reset();
        self.set_route(r);
        self.mode = mode::FOLLOWING;
        self.avoid_clear_since = None;
        self.avoid_far = false;
        Ok(())
    }

    fn load_route(&self, name: &str) -> Result<Route, String> {
        self.routes.get(name).cloned().ok_or_else(|| format!("no route '{name}'"))
    }

    /// `fix` subscription. `has_fix` is `status.status >= STATUS_FIX`.
    pub fn on_fix(&mut self, lat: f64, lon: f64, has_fix: bool, now: f64) {
        let p = LatLon::new(lat, lon);
        if !has_fix || !p.is_valid() {
            return;
        }
        let since_last = self.fix.map(|(_, t)| now - t);
        self.fix = Some((p, now));
        if let Some(frame) = self.frame {
            let local = frame.to_local(p);
            // Between fixes the odometry carries the position, once there is a heading to
            // carry it along: then a fix corrects the estimate instead of replacing it.
            self.pos = Some(match (self.pos, since_last, self.heading.yaw()) {
                (Some(est), Some(dt), Some(_)) => filter_position(est, local, dt, self.cfg.position_filter, POSITION_JUMP),
                _ => local,
            });
            // Course from successive positions: only while driving forward, and only from
            // a receiver that reports no velocity (they are much the worse measurement).
            let has_vel = self.vel_at.is_some_and(|t| now - t < 2.0);
            if self.odom_speed > self.cfg.heading_min_speed && self.last_cmd.0 > 0.0 && !has_vel {
                self.heading.gps_position(local, 1.5, self.cfg.heading_gain);
            } else {
                self.heading.break_track();
            }
        }
    }

    /// `vel` subscription (ENU: east, north).
    pub fn on_vel(&mut self, east: f64, north: f64, now: f64) {
        let dt = self.vel_at.map_or(0.1, |t| (now - t).clamp(0.0, 2.0));
        self.vel_at = Some(now);
        if self.odom_speed > self.cfg.heading_min_speed && self.last_cmd.0 > 0.0 {
            self.heading.gps_velocity(east, north, self.cfg.heading_min_speed, gain_over(self.cfg.heading_gain, dt));
        }
    }

    /// `odom` subscription.
    pub fn on_odom(&mut self, speed: f64, yaw_rate: f64, now: f64) {
        let dt = self.odom_at.map(|t| now - t).unwrap_or(0.0).min(0.5);
        self.odom_at = Some(now);
        self.odom_speed = if speed.is_finite() { speed } else { 0.0 };
        self.heading.predict(yaw_rate, dt);
        if let (Some(yaw), Some(pos)) = (self.heading.yaw(), self.pos) {
            self.pos = Some((pos.0 + self.odom_speed * yaw.cos() * dt, pos.1 + self.odom_speed * yaw.sin() * dt));
        }
        if !self.active() {
            self.idle_travel += self.odom_speed.abs() * dt;
        }
    }

    /// `scan` subscription.
    pub fn on_scan(&mut self, s: &LaserScanMsg, now: f64) {
        let pts = lidar::scan_points(&s.scan(), &self.cfg.geo);
        self.points = Some((pts, now));
    }

    /// `scan/depth` subscription.
    pub fn on_depth_scan(&mut self, s: &LaserScanMsg, now: f64) {
        let pts = lidar::scan_points(&s.scan(), &CarGeometry { lidar_x: 0.0, ..self.cfg.geo });
        self.depth_points = Some((pts, now));
    }

    /// `detections` subscription. `inference_ms` is 0 on a frame the model did not see.
    pub fn on_detections(&mut self, d: &[DetectionMsg], inference_ms: f32, now: f64) {
        self.people.frame(inference_ms, now);
        self.cones.retain(|c| now - c.2 < 0.6);
        for o in d {
            if (o.class_name == "traffic cone" || o.class_name == "cone") && o.x.is_finite() && o.y.is_finite() && o.distance < 8.0 {
                self.cones.push((o.x as f64, o.y as f64, now));
            }
        }
    }

    /// `safety/status` subscription.
    pub fn on_safety(&mut self, state: u8, now: f64) {
        self.safety = Some((state, now));
    }

    /// `nav/command` subscription.
    pub fn on_command(&mut self, text: &str) -> Result<String, String> {
        let result = match commands::parse(text) {
            Err(e) => Err(e),
            Ok(c) => self.handle(c),
        };
        self.message = match &result {
            Ok(m) => m.clone(),
            Err(e) => e.clone(),
        };
        result
    }

    fn handle(&mut self, c: NavCommand) -> Result<String, String> {
        match c {
            NavCommand::Start(name) => {
                if let Some(name) = name {
                    let r = self.load_route(&name)?;
                    self.set_route(r);
                }
                self.restart()?;
                Ok(format!("following '{}'", self.route.as_ref().unwrap().name))
            }
            NavCommand::Load(name) => {
                let r = self.load_route(&name)?;
                self.set_route(r);
                if self.active() {
                    self.restart()?;
                } else {
                    self.mode = mode::IDLE;
                }
                Ok(self.message.clone())
            }
            NavCommand::Goto(p) => {
                let mut pts = vec![p];
                if let Some((here, _)) = self.fix {
                    pts.insert(0, here);
                } else {
                    return Err("goto needs a GPS fix".into());
                }
                let far = robocar_autonomy::geo::distance_m(pts[0], p);
                if !(far <= self.cfg.max_route_distance) {
                    return Err(format!("goto: that is {far:.0} m away (latitude and longitude swapped?)"));
                }
                self.set_route(Route::new("goto", pts).cleaned(0.05));
                self.restart()?;
                Ok(format!("driving to {:.6}, {:.6}", p.lat, p.lon))
            }
            NavCommand::Reverse => {
                let r = self.route.as_ref().ok_or("no route loaded")?.reversed();
                let active = self.active();
                self.set_route(r);
                if active {
                    self.restart()?;
                }
                Ok("route reversed".into())
            }
            NavCommand::Pause => {
                if !self.active() {
                    return Err("not driving".into());
                }
                self.mode = mode::PAUSED;
                Ok("paused".into())
            }
            NavCommand::Resume => {
                if self.mode != mode::PAUSED {
                    return Err("not paused".into());
                }
                // Moved while paused (with the controller): the heading is no longer known.
                if self.idle_travel > 0.3 {
                    self.heading.reset();
                }
                self.idle_travel = 0.0;
                self.acquire_since = None;
                self.leaving.reset();
                self.avoid_far = false;
                self.mode = mode::FOLLOWING;
                Ok("resumed".into())
            }
            NavCommand::Stop => {
                self.mode = mode::IDLE;
                Ok("stopped".into())
            }
            NavCommand::Speed(v) => {
                self.speed_override = Some(v);
                Ok(format!("cruise speed {v:.1} m/s"))
            }
            NavCommand::Record(_) | NavCommand::Mark | NavCommand::RecordStop | NavCommand::RecordCancel => Err("recording is not simulated".into()),
        }
    }

    /// The 20 Hz timer. Returns the Twist published on `cmd_vel/nav` (speed, steering
    /// angle), if one was.
    pub fn timer(&mut self, now: f64) -> Option<(f64, f64)> {
        let c = self.cfg;
        let fix_ok = self.fix.is_some_and(|(_, t)| now - t <= c.fix_timeout);
        let pp = PursuitParams {
            wheelbase: c.wheelbase,
            lookahead_min: c.lookahead_min,
            lookahead_gain: c.lookahead_gain,
            lookahead_max: c.lookahead_max,
            max_steer: c.max_steer,
            cruise_speed: self.speed_override.unwrap_or(c.cruise_speed),
            min_speed: c.min_speed,
            decel: c.decel,
            max_lateral_accel: c.lateral_accel,
            goal_tolerance: c.goal_tolerance,
        };

        // The emergency stop ends the drive: releasing it must not set the car off again.
        let estop = self.safety.as_ref().filter(|(_, t)| now - *t < 0.5).is_some_and(|(s, _)| *s == sst::ESTOP);
        if estop && self.active() {
            self.mode = mode::PAUSED;
            self.message = "emergency stop: paused ('resume' to go on once it is released)".into();
        }

        // A route the car is nowhere near: the wrong file, or latitude and longitude swapped.
        if self.active() && self.check_distance && fix_ok {
            let far = match (self.pos, self.tracker.as_ref()) {
                (Some(pos), Some(t)) => Some(t.path.project(pos, 0.0, f64::INFINITY).offset.abs()),
                _ => None,
            };
            if let Some(far) = far {
                self.check_distance = false;
                if !(far <= c.max_route_distance) {
                    self.mode = mode::IDLE;
                    self.message = format!("not started: the car is {far:.0} m from the route (the wrong route, or latitude and longitude swapped?)");
                }
            }
        }

        let cmd = if !self.active() {
            None
        } else if !fix_ok || self.pos.is_none() {
            self.mode = mode::NO_FIX;
            Some((0.0, 0.0))
        } else if c.require_people_check && !self.people.looking(now) {
            // Nobody is looking for people: a route waits until somebody does.
            self.mode = mode::WAITING;
            self.unwatched = true;
            self.message = self.people.why_not().into();
            self.acquire_since = None;
            // Keep the wheels where they are: the car may still be rolling.
            Some((0.0, self.last_cmd.1))
        } else {
            let watched_again = std::mem::take(&mut self.unwatched);
            if self.mode == mode::NO_FIX || (watched_again && self.mode == mode::WAITING) {
                self.mode = mode::FOLLOWING;
            }
            let geo = c.geo;
            let mut points: Vec<(f64, f64)> = self.points.as_ref().filter(|(_, t)| now - *t < 0.5).map(|(p, _)| p.clone()).unwrap_or_default();
            if let Some((d, _)) = self.depth_points.as_ref().filter(|(_, t)| now - *t < 0.5) {
                points.extend_from_slice(d);
            }
            for &(x, y, _) in self.cones.iter().filter(|c| now - c.2 < 0.6) {
                points.extend(lidar::obstacle_points(x, y, c.cone_radius));
            }
            let governor = self.safety.as_ref().filter(|(_, t)| now - *t < 0.5).map(|(s, _)| *s);
            let held = governor.is_some_and(|s| matches!(s, sst::STOP_PERSON | sst::ESTOP));
            let stopped = governor.is_some_and(|s| !matches!(s, sst::CLEAR | sst::SLOW));
            let pos = self.pos.unwrap();
            match self.heading.yaw() {
                None => {
                    // Heading unknown: drive straight until GPS shows which way the car points.
                    self.message = "finding the heading: driving straight ahead".into();
                    let free = lidar::free_along_arc(&points, 0.0, &geo, 10.0);
                    let speed = if free > c.avoid_distance { c.acquire_speed } else { 0.0 };
                    if speed == 0.0 {
                        self.message = "finding the heading: blocked ahead, waiting".into();
                    }
                    // Not for ever: without a GPS course or without odometry no heading
                    // comes, and the car would drive straight on until something stops it.
                    if speed == 0.0 || stopped {
                        self.acquire_since = None;
                        Some((speed, 0.0))
                    } else if now - *self.acquire_since.get_or_insert(now) > ACQUIRE_TIMEOUT {
                        self.acquire_since = None;
                        self.mode = mode::IDLE;
                        self.message = "stopped: no heading after driving straight for 15 s (does the GPS report speed and course, does the VESC report odometry?)".into();
                        Some((0.0, 0.0))
                    } else {
                        Some((speed, 0.0))
                    }
                }
                Some(yaw) => {
                    self.acquire_since = None;
                    let speed_now = self.odom_speed;
                    let pc = self.tracker.as_mut().unwrap().update(pos, yaw, speed_now, &pp);
                    self.remaining = pc.remaining;
                    self.cross_track = pc.cross_track;
                    // Going away from the route instead of along it: the steering does not
                    // answer. Only while the navigator drives (not held for a person).
                    let left = if matches!(self.mode, mode::FOLLOWING | mode::AVOIDING) { self.leaving.update(pc.cross_track, c.off_route_distance, now) } else { None };
                    if pc.arrived {
                        self.mode = mode::ARRIVED;
                        self.message = "arrived".into();
                        Some((0.0, 0.0))
                    } else if let Some(off) = left {
                        self.mode = mode::PAUSED;
                        self.message = format!("paused: the car is {off:.0} m from the route and getting no nearer (does the steering work? 'resume' to go on)");
                        Some((0.0, 0.0))
                    } else {
                        let k = pc.steer.tan() / pp.wheelbase.max(0.05);
                        let free_path = lidar::free_along_arc(&points, k, &geo, 10.0);
                        let blocked = free_path < c.avoid_distance;
                        // A detour keeps `avoid_margin` beside the car, and is over when
                        // the way along the route is clear by as much.
                        let around = CarGeometry { margin: geo.margin.max(c.avoid_margin), ..geo };
                        let clear_again = lidar::free_along_arc(&points, k, &around, 10.0) >= c.avoid_distance + 0.5;
                        if self.mode == mode::AVOIDING {
                            if clear_again {
                                let since = *self.avoid_clear_since.get_or_insert(now);
                                if now - since > 1.0 {
                                    self.mode = mode::FOLLOWING;
                                    self.message = "back on the route".into();
                                    self.avoid_far = false;
                                }
                            } else {
                                self.avoid_clear_since = None;
                            }
                        } else if blocked && !held && !points.is_empty() {
                            self.mode = mode::AVOIDING;
                            self.avoid_steer = None;
                            self.avoid_clear_since = None;
                            self.message = format!("obstacle {free_path:.1} m ahead: going around");
                        }
                        if held {
                            self.mode = mode::WAITING;
                            self.message = "waiting: person in the path".into();
                            Some((pp.min_speed, pc.steer))
                        } else if self.mode == mode::AVOIDING {
                            // A detour stays near the route. This far from it the car waits
                            // until the way back to the route is clear (which ends the
                            // detour, above), and for nothing else. The position the GPS
                            // gives wanders by more than half a metre while the car stands:
                            // a car that set off again each time it seemed nearer to the
                            // route would creep along a wall for good.
                            if pc.cross_track.abs() > c.avoid_max_offset {
                                self.avoid_far = true;
                            }
                            let choice = if self.avoid_far {
                                None
                            } else {
                                lidar::best_steering(&points, &around, pp.wheelbase, pc.steer, self.avoid_steer, pp.max_steer, c.avoid_horizon, c.avoid_min_free)
                            };
                            match choice {
                                Some(s) => {
                                    self.avoid_steer = Some(s.angle);
                                    Some((c.avoid_speed, s.angle))
                                }
                                None => {
                                    self.avoid_steer = None;
                                    self.message = "blocked: no way around near the route, waiting".into();
                                    // Keep the wheels where they are: the car is still rolling.
                                    Some((0.0, self.last_cmd.1))
                                }
                            }
                        } else {
                            if self.mode == mode::WAITING {
                                self.mode = mode::FOLLOWING;
                            }
                            // The way along the route is clear: whatever blocked a detour
                            // that was interrupted (by a person, a lost fix) has gone.
                            if !blocked {
                                self.avoid_far = false;
                            }
                            Some((pc.speed, pc.steer))
                        }
                    }
                }
            }
        };

        match cmd {
            Some((speed, steer)) => {
                self.last_cmd = (speed, steer);
                self.sent_stop = false;
                Some((speed, steer))
            }
            None => {
                let out = if !self.sent_stop {
                    self.sent_stop = true;
                    Some((0.0, 0.0))
                } else {
                    None
                };
                self.last_cmd = (0.0, 0.0);
                out
            }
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
