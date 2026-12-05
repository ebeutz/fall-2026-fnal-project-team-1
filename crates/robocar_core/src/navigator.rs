//! The navigator (was `robocar-navigator`): drive a GPS route, going around traffic cones
//! and waiting for people.
//!
//! Commands (from the website, [`Navigator::command`]): `start [route]`, `stop`, `pause`,
//! `resume`, `load <route>`, `goto <lat>,<lon>`, `reverse`, `record <name>`,
//! `record stop`, `record cancel`, `mark`, `speed <m/s>` (see robocar_autonomy::commands).
//!
//! Routes are files in the routes folder: GPX, KML (Google My Maps / Google Earth),
//! GeoJSON, Google Maps links or `lat,lon` lists (see robocar_autonomy::route). Recordings
//! are saved there as GPX.
//!
//! Following is pure pursuit on the route in a local east-north plane. Position is the GPS
//! fix, carried forward between fixes with the odometry; heading is the GPS course over
//! ground while moving, carried by the yaw rate. At the start the heading is unknown, so
//! the car first drives straight ahead slowly until GPS gives one.
//!
//! Obstacles: when something within `avoid_distance` is on the pursuit arc, the car takes
//! the open steering circle nearest the route's at `avoid_speed`, no further than
//! `avoid_max_offset` from the route, and rejoins the route once the way to it is clear.
//! People are not driven around: the governor holds the car while a person is in the path,
//! and the route resumes when they leave. While nobody looks for people (no frame the
//! camera's model saw for a second) a route waits, unless `require_people_check` is off.
//!
//! Changes from the Pi: the obstacles are the camera's objects of its latest frame
//! ([`crate::obstacles`]) instead of the lidar scan, the stereo depth and the cones kept
//! for 600 ms; what the camera does not see (walls, kerbs, anything beside the car) is not
//! driven around. Because an object leaves the picture before the car has passed it, a
//! detour now lasts until the car has driven (by odometry) past where the object was last
//! seen, and until then it does not steer towards the object's side; on the Pi the detour
//! ended once the way along the route was clear for a second, as the lidar kept seeing the
//! object beside the car. The odometry's yaw rate is the phone's gyroscope while it reports. A GPS
//! fix carries its velocity (`msgs::Fix`) instead of a separate `vel` message. Times are
//! seconds on any clock that only moves forward, given by the caller, so the whole state
//! machine runs on simulated time in the tests.

use crate::config::NavConfig;
use crate::msgs::{Cmd, Fix};
use robocar_autonomy::codes::{nav as mode, safety as sst};
use robocar_autonomy::commands::{self, NavCommand};
use robocar_autonomy::geo::{yaw_to_course, LatLon, LocalFrame};
use robocar_autonomy::lidar::{self, CarGeometry};
use robocar_autonomy::estimator::{Estimator, EstimatorParams, FixVerdict};
use robocar_autonomy::pursuit::{Path, PursuitParams, Tracker};
use robocar_autonomy::route::{self, Route};
use robocar_autonomy::watch::{Leaving, PeopleWatch};
use std::path::{Path as FsPath, PathBuf};

/// Longest drive straight ahead to find the heading (s).
const ACQUIRE_TIMEOUT: f64 = 15.0;
/// Obstacles and the governor's state count for this long, s.
const INPUT_TIMEOUT: f64 = 0.5;
/// How deep (along the car's way) an object may be beyond the nearest of its points that
/// blocks the route, m: a parked car end-on. Only these points count towards where a
/// detour has passed the object.
const OBJECT_DEPTH: f64 = 2.0;

/// What the navigator is doing (was robocar_interfaces/NavStatus).
#[derive(Clone, Debug, PartialEq)]
pub struct NavStatus {
    /// `robocar_autonomy::codes::nav`.
    pub mode: u8,
    pub route: String,
    pub recording: bool,
    pub recorded_points: u32,
    pub waypoint_index: u32,
    pub waypoint_count: u32,
    pub route_length: f64,
    pub distance_remaining: f64,
    pub cross_track: f64,
    /// The latest fix, NaN without a recent one.
    pub latitude: f64,
    pub longitude: f64,
    /// How well the car's position is known (68 %, m; infinite before the first fix).
    pub position_error: f64,
    /// Course, degrees clockwise from north; NaN while not known.
    pub heading: f64,
    /// The navigator's own command.
    pub speed: f64,
    pub steering: f64,
    pub fix: bool,
    pub message: String,
}

struct Recording {
    name: String,
    points: Vec<LatLon>,
}

pub struct Navigator {
    pub cfg: NavConfig,
    dir: PathBuf,
    pub mode: u8,
    route: Option<Route>,
    /// The local plane of positions: set by the first fix or route, kept from then on.
    frame: Option<LocalFrame>,
    tracker: Option<Tracker>,
    /// Position and heading.
    est: Estimator,
    /// 'start' or 'goto' waits for good fixes in a row.
    settling: bool,
    /// Fixes the estimator took, in a row, since the last 'start' or 'goto': fixes from
    /// before it do not count, the car may have been carried since.
    settled: u32,
    /// The heading was good enough to follow by (it is kept from then on, even when its
    /// uncertainty grows).
    have_heading: bool,
    /// The yaw rate comes from the gyroscope, which also sees the car turned by hand.
    gyro: bool,
    /// Why a route must wait for the light ("too dark for the camera"), if it must.
    dark: Option<String>,
    /// The steering angles the car really reaches (right, negative; left), rad, as the
    /// gyroscope's steering loop has learnt them.
    reach: Option<(f64, f64)>,
    /// Latest fix (position, time).
    fix: Option<(LatLon, f64)>,
    odom_speed: f64,
    odom_at: Option<f64>,
    /// How far the car has moved (by odometry) while the navigator was not driving it.
    idle_travel: f64,
    /// Since when the car has been driving straight to find its heading.
    acquire_since: Option<f64>,
    /// The route was just (re)started: is the car anywhere near it?
    check_distance: bool,
    /// The camera's latest frame.
    points: Option<Frame>,
    /// How far the car has driven (by odometry, forwards or back) since the navigator
    /// started, m.
    travelled: f64,
    /// During a detour: the `travelled` at which the car is past what it goes around, and
    /// the side that is on (+1 left, -1 right). The camera loses an object before the car
    /// is past it: this is what the detour still knows of it then (not its points).
    avoid_pass: Option<(f64, f64)>,
    /// The governor's state, whether its emergency stop is on, and when.
    safety: Option<(u8, bool, f64)>,
    recording: Option<Recording>,
    speed_override: Option<f64>,
    avoid_clear_since: Option<f64>,
    /// The steering angle chosen in the last cycle of going around.
    avoid_steer: Option<f64>,
    /// The detour has gone as far from the route as it may.
    avoid_far: bool,
    last_cmd: (f64, f64),
    sent_stop: bool,
    message: String,
    /// `message` tells of something that holds the car up for now (no heading yet, no
    /// fix, a person, no way around): it has to go when that is over.
    held_up: bool,
    /// Whether the car is going away from the route instead of along it.
    leaving: Leaving,
    /// Whether the camera's model is looking for people in its frames.
    people: PeopleWatch,
    /// The route is held because it is not.
    unwatched: bool,
    remaining: f64,
    cross_track: f64,
}

/// What the navigator keeps of the camera's latest frame.
struct Frame {
    points: Vec<(f64, f64)>,
    /// When it arrived, s.
    at: f64,
    /// `Navigator::travelled` then.
    travelled: f64,
}

/// The estimator's settings from the navigator's.
fn estimator_params(c: &NavConfig) -> EstimatorParams {
    EstimatorParams { gps_bias: c.gps_bias, gps_bias_time: c.gps_bias_time, reacquire_time: c.reacquire_time, course_min_speed: c.heading_min_speed, ..EstimatorParams::default() }
}

/// A distance for a message: "730 m", "2800 km".
fn far_away(m: f64) -> String {
    if m < 10_000.0 {
        format!("{m:.0} m")
    } else {
        format!("{:.0} km", m / 1000.0)
    }
}

fn route_file(dir: &FsPath, name: &str) -> Option<PathBuf> {
    let stem = route::sanitize_name(name)?;
    let entries = std::fs::read_dir(dir).ok()?;
    let mut found: Vec<PathBuf> = entries
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.is_file() && p.file_stem().and_then(|s| s.to_str()) == Some(stem.as_str()))
        .collect();
    found.sort();
    found.into_iter().next()
}

/// Read the route called `name` from `dir`, whatever its format.
pub fn load_route(dir: &FsPath, name: &str) -> Result<Route, String> {
    let path = route_file(dir, name).ok_or_else(|| format!("no route '{name}' in {}", dir.display()))?;
    let text = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or(name).to_string();
    let mut r = route::parse(&text, &stem)?;
    r.name = stem;
    Ok(r)
}

impl Navigator {
    /// A navigator reading routes from and saving recordings to `routes_dir`. The route
    /// named in the configuration is loaded (not started).
    pub fn new(cfg: NavConfig, routes_dir: PathBuf) -> Navigator {
        if let Err(e) = std::fs::create_dir_all(&routes_dir) {
            log::warn!("routes folder {}: {e}", routes_dir.display());
        }
        let initial = cfg.route.clone();
        let cfg_copy = cfg.clone();
        let mut n = Navigator {
            cfg,
            dir: routes_dir,
            mode: mode::IDLE,
            route: None,
            frame: None,
            tracker: None,
            est: Estimator::new(estimator_params(&cfg_copy)),
            settling: false,
            settled: 0,
            have_heading: false,
            gyro: false,
            dark: None,
            reach: None,
            fix: None,
            odom_speed: 0.0,
            odom_at: None,
            idle_travel: 0.0,
            acquire_since: None,
            check_distance: false,
            points: None,
            travelled: 0.0,
            avoid_pass: None,
            safety: None,
            recording: None,
            speed_override: None,
            avoid_clear_since: None,
            avoid_steer: None,
            avoid_far: false,
            last_cmd: (0.0, 0.0),
            sent_stop: true,
            message: String::new(),
            held_up: false,
            leaving: Leaving::default(),
            people: PeopleWatch::default(),
            unwatched: false,
            remaining: f64::NAN,
            cross_track: f64::NAN,
        };
        if !initial.is_empty() {
            match load_route(&n.dir, &initial) {
                Ok(r) => n.set_route(r),
                Err(e) => log::warn!("route: {e}"),
            }
        }
        n
    }

    pub fn active(&self) -> bool {
        matches!(self.mode, mode::FOLLOWING | mode::WAITING | mode::AVOIDING | mode::NO_FIX)
    }

    pub fn message(&self) -> &str {
        &self.message
    }

    /// The heading estimate, rad counter-clockwise from east (None: not known yet).
    pub fn yaw(&self) -> Option<f64> {
        self.est.yaw()
    }

    /// The position estimate in the navigator's local plane (m), if any.
    pub fn position(&self) -> Option<(f64, f64)> {
        self.est.position()
    }

    /// The estimator, for the status lines and the tests.
    pub fn estimator(&self) -> &Estimator {
        &self.est
    }

    /// The navigator's local plane (set by the first fix or route).
    pub fn frame(&self) -> Option<LocalFrame> {
        self.frame
    }

    /// Say what holds the car up for now.
    fn hold_up(&mut self, why: &str) {
        if self.message != why {
            self.message = why.into();
        }
        self.held_up = true;
    }

    /// The car drives again. True if the message still tells of what held it up: it has
    /// to be replaced, or the status goes on saying "waiting: person in the path" all the
    /// way to the end of the route.
    fn under_way(&mut self) -> bool {
        std::mem::take(&mut self.held_up)
    }

    fn following(&self) -> String {
        format!("following '{}'", self.route.as_ref().map(|r| r.name.as_str()).unwrap_or(""))
    }

    fn set_route(&mut self, r: Route) {
        let frame = *self.frame.get_or_insert_with(|| LocalFrame::new(r.waypoints[0]));
        let pts = r.waypoints.iter().map(|p| frame.to_local(*p)).collect();
        self.tracker = Some(Tracker::new(Path::new(pts)));
        self.message = format!("route '{}': {} waypoints, {:.0} m", r.name, r.waypoints.len(), r.length_m());
        log::info!("{}", self.message);
        self.route = Some(r);
        // How far it is to the end is known again once this route is being driven.
        self.remaining = f64::NAN;
    }

    /// Restart following the loaded route from wherever the car is.
    fn restart(&mut self) -> Result<(), String> {
        let r = self.route.clone().ok_or("no route loaded")?;
        // Not driving until now: the car may have been driven by hand, carried or turned
        // round since its heading was last corrected by the GPS. The gyroscope (on the
        // phone, on the car) saw any turning; without it, find the heading again.
        if !self.active() && !self.gyro {
            self.est.forget_heading();
        }
        self.settling = true;
        self.settled = 0;
        self.have_heading = false;
        self.idle_travel = 0.0;
        self.acquire_since = None;
        self.held_up = false;
        self.check_distance = true;
        self.leaving.reset();
        self.set_route(r);
        self.mode = mode::FOLLOWING;
        self.avoid_clear_since = None;
        self.avoid_far = false;
        self.avoid_pass = None;
        Ok(())
    }

    /// A GPS fix (was `fix` and `vel`), measured at `measured` and arrived at `now`.
    pub fn on_fix(&mut self, f: &Fix, measured: f64, now: f64) {
        let p = LatLon::new(f.lat, f.lon);
        if !p.is_valid() {
            return;
        }
        self.fix = Some((p, now));
        let frame = *self.frame.get_or_insert_with(|| LocalFrame::new(p));
        let local = frame.to_local(p);
        match self.est.gps_position(measured, local, f.accuracy) {
            FixVerdict::Used => self.settled += 1,
            FixVerdict::Reacquired => {
                self.settled = 1;
                log::warn!("GPS: the position estimate was off; moved to the fixes of the last {:.0} s", self.cfg.reacquire_time)
            }
            FixVerdict::Rejected => {
                self.settled = 0;
                log::info!("GPS: a fix {:.0} m (±{:.0} m) from the estimate was not used", self.est.position().map_or(f64::NAN, |q| (q.0 - local.0).hypot(q.1 - local.1)), f.accuracy)
            }
            FixVerdict::TooOld => {}
        }
        if let Some((east, north)) = f.velocity {
            self.est.gps_velocity(measured, east, north, f.speed_accuracy, f.course_accuracy);
        }
        if let Some(rec) = &mut self.recording {
            if rec.points.last().is_none_or(|&q| robocar_autonomy::geo::distance_m(q, p) >= self.cfg.record_spacing) {
                rec.points.push(p);
            }
        }
    }

    /// Odometry: speed (m/s) and yaw rate (rad/s, counter-clockwise).
    pub fn on_odom(&mut self, speed: f64, yaw_rate: f64, gyro: bool, slip: bool, now: f64) {
        let dt = self.odom_at.map(|t| now - t).unwrap_or(0.0).clamp(0.0, 0.5);
        self.odom_at = Some(now);
        // A speed that is not a number would stay in the position for good.
        self.odom_speed = if speed.is_finite() { speed } else { 0.0 };
        self.gyro = gyro;
        self.est.odometry(now, self.odom_speed, if yaw_rate.is_finite() { yaw_rate } else { 0.0 }, gyro, slip);
        if !self.active() {
            self.idle_travel += self.odom_speed.abs() * dt;
        }
        self.travelled += self.odom_speed.abs() * dt;
    }

    /// A camera frame: its obstacle points and how long the model took on it (0: the
    /// model did not see it, nobody looked for people in it).
    pub fn on_frame(&mut self, points: Vec<(f64, f64)>, inference_ms: f32, now: f64) {
        self.people.frame(inference_ms, now);
        self.points = Some(Frame { points, at: now, travelled: self.travelled });
    }

    /// A compass heading measured at `t` (rad, counter-clockwise from east) with its
    /// variance; the estimator decides whether it fits.
    pub fn on_compass(&mut self, t: f64, yaw: f64, var: f64) {
        if self.cfg.compass {
            self.est.compass(t, yaw, var);
        }
    }

    /// The car stood still up to `t`: the gyroscope's mean reading is its bias.
    pub fn on_standing(&mut self, t: f64, mean_rate: f64, var: f64) {
        self.est.standing(t, mean_rate, var);
    }

    /// Whether routes must wait for the light, and why (None: they need not).
    pub fn set_dark(&mut self, why: Option<String>) {
        self.dark = why;
    }

    /// The steering angles the car really reaches either way (from the learnt trim and
    /// gain): pure pursuit asks for no more than the smaller, a detour for no more than
    /// each side's. The steering loop makes the car drive the angle asked, so the
    /// navigator's curvature-to-angle mapping stays tan(δ)/L; only the reach changes.
    pub fn set_steering_reach(&mut self, reach: Option<(f64, f64)>) {
        self.reach = reach.filter(|(r, l)| r.is_finite() && l.is_finite() && *r < 0.0 && *l > 0.0);
    }

    /// The configured lock, limited by the learnt reach: (right, left).
    fn steering_limits(&self) -> (f64, f64) {
        let max = self.cfg.max_steering.abs();
        match self.reach {
            Some((r, l)) => (r.max(-max), l.min(max)),
            None => (-max, max),
        }
    }

    /// Pause the route for a reason found elsewhere (the car stalled).
    pub fn pause_for(&mut self, why: &str) {
        if self.active() {
            self.mode = mode::PAUSED;
            self.message = why.into();
            log::warn!("{why}");
        }
    }

    /// The governor's state (was `safety/status`).
    pub fn on_safety(&mut self, state: u8, estop: bool, now: f64) {
        self.safety = Some((state, estop, now));
    }

    /// A command (was `nav/command`). The message, or what is wrong with the command,
    /// becomes the status message.
    pub fn command(&mut self, text: &str) -> Result<String, String> {
        let result = commands::parse(text).and_then(|c| self.handle(c));
        match &result {
            Ok(msg) => {
                log::info!("{}: {msg}", text.trim());
                self.message = msg.clone();
            }
            Err(e) => {
                log::warn!("{}: {e}", text.trim());
                self.message = e.clone();
            }
        }
        result
    }

    fn handle(&mut self, c: NavCommand) -> Result<String, String> {
        match c {
            NavCommand::Start(name) => {
                if let Some(name) = name {
                    self.set_route(load_route(&self.dir, &name)?);
                }
                self.restart()?;
                Ok(self.following())
            }
            NavCommand::Load(name) => {
                self.set_route(load_route(&self.dir, &name)?);
                if self.active() {
                    self.restart()?;
                } else {
                    self.mode = mode::IDLE;
                }
                Ok(self.message.clone())
            }
            NavCommand::Goto(p) => {
                let Some((here, _)) = self.fix else {
                    return Err("goto needs a GPS fix".into());
                };
                let far = robocar_autonomy::geo::distance_m(here, p);
                if !(far <= self.cfg.max_route_distance) {
                    return Err(format!("goto: that is {} away (latitude and longitude swapped?)", far_away(far)));
                }
                self.set_route(Route::new("goto", vec![here, p]).cleaned(0.05));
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
                // Moved while paused (with the controller): without the gyroscope's record of
                // the turns the heading is no longer known.
                if self.idle_travel > 0.3 && !self.gyro {
                    self.est.forget_heading();
                    self.have_heading = false;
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
            NavCommand::Record(name) => {
                let name = route::sanitize_name(&name).ok_or("invalid route name")?;
                self.recording = Some(Recording { name: name.clone(), points: Vec::new() });
                Ok(format!("recording '{name}': drive the route (with the controller), then 'record stop'"))
            }
            NavCommand::Mark => {
                let (p, _) = self.fix.ok_or("no GPS fix")?;
                let rec = self.recording.as_mut().ok_or("not recording")?;
                rec.points.push(p);
                Ok(format!("waypoint {} marked", rec.points.len()))
            }
            NavCommand::RecordStop => {
                let rec = self.recording.take().ok_or("not recording")?;
                let r = Route::new(&rec.name, rec.points).cleaned(0.05);
                if r.waypoints.len() < 2 {
                    return Err("recording discarded: fewer than 2 waypoints (no GPS fix?)".into());
                }
                let path = self.dir.join(format!("{}.gpx", rec.name));
                std::fs::write(&path, r.to_gpx()).map_err(|e| format!("{}: {e}", path.display()))?;
                let msg = format!("saved '{}': {} waypoints, {:.0} m", r.name, r.waypoints.len(), r.length_m());
                // Not while a route is running or paused: 'resume' must go on with that route.
                if matches!(self.mode, mode::IDLE | mode::ARRIVED) {
                    self.set_route(r);
                }
                Ok(msg)
            }
            NavCommand::RecordCancel => {
                self.recording.take().ok_or("not recording")?;
                Ok("recording cancelled".into())
            }
            NavCommand::Speed(v) => {
                self.speed_override = Some(v);
                Ok(format!("cruise speed {v:.1} m/s"))
            }
        }
    }

    /// Why a route must wait for the GPS, if it must: before the first good fixes after
    /// 'start' or 'goto', and while the position is worse than `max_position_error`.
    fn gps_wait(&mut self) -> Option<String> {
        let c = &self.cfg;
        let err = self.est.position_error();
        if self.settling {
            let n = self.settled;
            if n >= c.settle_fixes && err <= c.max_position_error {
                self.settling = false;
                return None;
            }
            if n < c.settle_fixes {
                return Some(format!("waiting for GPS to settle: {} of {} good fixes, ±{:.0} m", n, c.settle_fixes, err.min(999.0)));
            }
        }
        (err > c.max_position_error).then(|| format!("waiting for GPS: ±{:.0} m (needs {:.0} m)", err.min(999.0), c.max_position_error))
    }

    fn geometry(&self) -> CarGeometry {
        let c = &self.cfg;
        CarGeometry { half_width: c.half_width, margin: c.margin, lidar_x: 0.0, front_x: c.front_x, rear_x: c.rear_x }
    }

    /// One control cycle: the command to give the governor, if any (after the last one
    /// the navigator gave, a zero).
    pub fn tick(&mut self, now: f64) -> Option<Cmd> {
        let c = self.cfg.clone();
        let fix_ok = self.fix.is_some_and(|(_, t)| now - t <= c.fix_timeout);
        let pp = PursuitParams {
            wheelbase: c.wheelbase,
            lookahead_min: c.lookahead_min,
            lookahead_gain: c.lookahead_gain,
            lookahead_max: c.lookahead_max,
            max_steer: {
                let (r, l) = self.steering_limits();
                (-r).min(l)
            },
            cruise_speed: self.speed_override.unwrap_or(c.cruise_speed),
            min_speed: c.min_speed,
            decel: c.decel,
            max_lateral_accel: c.max_lateral_accel,
            goal_tolerance: c.goal_tolerance,
        };
        let governor = self.safety.filter(|(_, _, t)| now - *t < INPUT_TIMEOUT);

        // The emergency stop ends the drive: releasing it must not set the car off again
        // (it has to be released before the controller can move the car out of the way).
        let estop = governor.is_some_and(|(s, e, _)| e || s == sst::ESTOP);
        if estop && self.active() {
            self.mode = mode::PAUSED;
            self.message = "emergency stop: paused ('resume' to go on once it is released)".into();
            log::warn!("{}", self.message);
        }

        // A route the car is nowhere near is the wrong file, or one with latitude and
        // longitude the wrong way round (still valid coordinates, on another continent).
        // "From the nearest point" would be a straight line towards it, for ever.
        // Asked first: the distance is measured from a settled position.
        let gps_wait = if self.active() && fix_ok { self.gps_wait() } else { None };
        if self.active() && self.check_distance && fix_ok && gps_wait.is_none() {
            let far = match (self.est.position(), self.tracker.as_ref()) {
                (Some(pos), Some(t)) => Some(t.path.project(pos, 0.0, f64::INFINITY).offset.abs()),
                _ => None,
            };
            if let Some(far) = far {
                self.check_distance = false;
                // Written so that a distance that is not a number does not pass either.
                if !(far <= c.max_route_distance) {
                    self.mode = mode::IDLE;
                    self.message = format!("not started: the car is {} from the route (the wrong route, or latitude and longitude swapped?)", far_away(far));
                    log::warn!("{}", self.message);
                }
            }
        }

        let cmd = if !self.active() {
            None
        } else if !fix_ok || self.est.position().is_none() {
            self.mode = mode::NO_FIX;
            self.hold_up("no GPS fix: waiting for one");
            Some((0.0, 0.0))
        } else if let Some(why) = gps_wait {
            // A position worse than the route can be followed by: stand until the GPS is
            // good again (the car drives on by itself then). The wheels stay where they
            // are: the car may still be rolling.
            self.mode = mode::NO_FIX;
            self.hold_up(&why);
            Some((0.0, self.last_cmd.1))
        } else if let Some(why) = self.dark.clone() {
            self.mode = mode::WAITING;
            self.unwatched = true;
            self.hold_up(&why);
            self.acquire_since = None;
            Some((0.0, self.last_cmd.1))
        } else if c.require_people_check && !self.people.looking(now) {
            // Nobody is looking for people: the camera's model has not loaded yet, or has
            // failed, or the camera has stopped. Without the model a person is not even an
            // obstacle (only the cones are found, by their colour). A route waits until
            // somebody looks again.
            self.mode = mode::WAITING;
            self.unwatched = true;
            let why = self.people.why_not();
            self.hold_up(why);
            self.acquire_since = None;
            // Keep the wheels where they are: the car may still be rolling.
            Some((0.0, self.last_cmd.1))
        } else {
            let watched_again = std::mem::take(&mut self.unwatched);
            if self.mode == mode::NO_FIX || (watched_again && self.mode == mode::WAITING) {
                self.mode = mode::FOLLOWING;
            }
            let geo = self.geometry();
            // The latest frame's obstacles, while frames come: a camera that stops would
            // otherwise leave its last ones in front of the car for good.
            let latest = self.points.as_ref().filter(|f| now - f.at < INPUT_TIMEOUT);
            let points: Vec<(f64, f64)> = latest.map(|f| f.points.clone()).unwrap_or_default();
            let travelled_at_frame = latest.map_or(self.travelled, |f| f.travelled);
            let held = governor.is_some_and(|(s, _, _)| matches!(s, sst::STOP_PERSON | sst::ESTOP));
            // Held by the governor: not driving, so not looking for the heading either.
            let stopped = governor.is_some_and(|(s, _, _)| !matches!(s, sst::CLEAR | sst::SLOW));
            let pos = self.est.position().unwrap_or_default();
            let good_enough = self.est.yaw_sigma() <= c.start_heading_error.to_radians();
            let yaw = self.est.yaw().filter(|_| self.have_heading || good_enough);
            self.have_heading = yaw.is_some();
            match yaw {
                None => {
                    // Heading unknown: drive straight until GPS shows which way the car points.
                    let free = lidar::free_along_arc(&points, 0.0, &geo, 10.0);
                    let speed = if free > c.avoid_distance { c.acquire_speed } else { 0.0 };
                    self.hold_up(if speed == 0.0 { "finding the heading: blocked ahead, waiting" } else { "finding the heading: driving straight ahead" });
                    // Not for ever: without a GPS course or without odometry no heading
                    // comes, and the car would drive straight on until something stops it.
                    if speed == 0.0 || stopped {
                        self.acquire_since = None;
                        Some((speed, 0.0))
                    } else if now - *self.acquire_since.get_or_insert(now) > ACQUIRE_TIMEOUT {
                        self.acquire_since = None;
                        self.mode = mode::IDLE;
                        self.message = "stopped: no heading after driving straight for 15 s (does the GPS report speed and course, does the VESC report odometry?)".into();
                        log::warn!("{}", self.message);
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
                        self.message = format!("arrived at the end of '{}'", self.route.as_ref().map(|r| r.name.as_str()).unwrap_or(""));
                        log::info!("{}", self.message);
                        Some((0.0, 0.0))
                    } else if let Some(off) = left {
                        self.mode = mode::PAUSED;
                        self.message = format!("paused: the car is {off:.0} m from the route and getting no nearer (does the steering work? 'resume' to go on)");
                        log::warn!("{}", self.message);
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
                            // Where the car is past what blocks the route, from this frame
                            // (the latest that still sees it).
                            // Only what ends it: the points blocking the route within
                            // `avoid_distance + 0.5`, and those up to an object's depth
                            // behind the nearest of them.
                            let reach = c.avoid_distance + 0.5 + OBJECT_DEPTH;
                            let blocking: Vec<((f64, f64), f64)> = points.iter().map(|p| (*p, lidar::free_along_arc(&[*p], k, &around, reach))).filter(|(_, f)| *f < reach).collect();
                            let nearest = blocking.iter().map(|(_, f)| *f).fold(f64::INFINITY, f64::min);
                            let near: Vec<(f64, f64)> = blocking.iter().filter(|(_, f)| nearest < c.avoid_distance + 0.5 && *f <= nearest + OBJECT_DEPTH).map(|(p, _)| *p).collect();
                            if let Some(far_x) = near.iter().map(|p| p.0).reduce(f64::max) {
                                // The side is chosen once per object (until it is passed):
                                // an object straight ahead has points on both sides, and a
                                // side that followed their sum from frame to frame flipped
                                // with the noise and left only "straight on" between the
                                // two halves.
                                let side = match self.avoid_pass {
                                    Some((at, side)) if self.travelled < at => side,
                                    _ => near.iter().map(|p| p.1).sum::<f64>().signum(),
                                };
                                let at = travelled_at_frame + far_x.max(0.0) + c.rear_x + c.avoid_margin;
                                self.avoid_pass = Some((at, if side == 0.0 { 1.0 } else { side }));
                            }
                        }
                        let unpassed = self.mode == mode::AVOIDING && self.avoid_pass.is_some_and(|(at, _)| self.travelled < at);
                        if self.mode == mode::AVOIDING {
                            if clear_again && !unpassed {
                                let since = *self.avoid_clear_since.get_or_insert(now);
                                if now - since > 1.0 {
                                    self.mode = mode::FOLLOWING;
                                    self.message = "back on the route".into();
                                    self.held_up = false;
                                    self.avoid_far = false;
                                }
                            } else {
                                self.avoid_clear_since = None;
                            }
                        } else if blocked && !held && !points.is_empty() {
                            self.mode = mode::AVOIDING;
                            self.avoid_steer = None;
                            self.avoid_clear_since = None;
                            self.avoid_pass = None;
                            self.message = format!("obstacle {free_path:.1} m ahead: going around");
                            self.held_up = false;
                            log::info!("{}", self.message);
                        }
                        if held {
                            self.mode = mode::WAITING;
                            self.hold_up("waiting: person in the path");
                            Some((pp.min_speed, pc.steer))
                        } else if self.mode == mode::AVOIDING {
                            // A detour stays near the route. This far from it the car waits
                            // until the way back to the route is clear (which ends the
                            // detour, above), and for nothing else. The position the GPS
                            // gives wanders by more than half a metre while the car stands:
                            // a car that set off again each time it seemed nearer to the
                            // route would creep along an obstacle for good.
                            // Not while the car is still beside what it goes around: it would
                            // stand there for good, as the camera no longer sees it.
                            if pc.cross_track.abs() > c.avoid_max_offset && !unpassed {
                                self.avoid_far = true;
                            }
                            // The circle to drive, judged the way the governor checks it,
                            // with more room beside the car than the route needs: the
                            // points are a frame old and the car does not drive the circle
                            // exactly.
                            let choice = if self.avoid_far {
                                None
                            } else {
                                // Not towards an object the car has not passed: once out
                                // of the picture nothing would stop that.
                                let (right, left) = self.steering_limits();
                                let (lo, hi) = match self.avoid_pass.filter(|_| unpassed) {
                                    Some((_, side)) if side > 0.0 => (right, 0.0),
                                    Some(_) => (0.0, left),
                                    None => (right, left),
                                };
                                lidar::best_steering_between(&points, &around, pp.wheelbase, pc.steer, self.avoid_steer, (lo, hi), c.avoid_horizon, c.avoid_min_free)
                            };
                            match choice {
                                Some(s) => {
                                    if self.under_way() {
                                        self.message = "going around an obstacle".into();
                                    }
                                    self.avoid_steer = Some(s.angle);
                                    Some((c.avoid_speed, s.angle))
                                }
                                None => {
                                    self.avoid_steer = None;
                                    self.hold_up("blocked: no way around near the route, waiting");
                                    // Keep the wheels where they are: the car is still rolling.
                                    Some((0.0, self.last_cmd.1))
                                }
                            }
                        } else {
                            if self.mode == mode::WAITING {
                                self.mode = mode::FOLLOWING;
                            }
                            if self.under_way() {
                                self.message = self.following();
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
                Some(Cmd { speed, steer })
            }
            None => {
                self.last_cmd = (0.0, 0.0);
                if self.sent_stop {
                    None
                } else {
                    self.sent_stop = true;
                    Some(Cmd::default())
                }
            }
        }
    }

    /// What it is doing (was `nav/status`, 5 Hz).
    pub fn status(&self, now: f64) -> NavStatus {
        let fix_ok = self.fix.is_some_and(|(_, t)| now - t <= self.cfg.fix_timeout);
        let pos = self.fix.filter(|_| fix_ok).map(|(p, _)| p);
        let (count, idx, len) = match (&self.route, &self.tracker) {
            (Some(r), Some(t)) => (r.waypoints.len() as u32, t.waypoint_index() as u32, t.path.length()),
            _ => (0, 0, 0.0),
        };
        NavStatus {
            mode: self.mode,
            route: self.route.as_ref().map(|r| r.name.clone()).unwrap_or_default(),
            recording: self.recording.is_some(),
            recorded_points: self.recording.as_ref().map(|r| r.points.len() as u32).unwrap_or(0),
            waypoint_index: idx,
            waypoint_count: count,
            route_length: len,
            // Paused (by the emergency stop, too) the car is where it was on the route.
            distance_remaining: if (self.active() || matches!(self.mode, mode::ARRIVED | mode::PAUSED)) && self.remaining.is_finite() { self.remaining } else { len },
            cross_track: self.cross_track,
            latitude: pos.map(|p| p.lat).unwrap_or(f64::NAN),
            longitude: pos.map(|p| p.lon).unwrap_or(f64::NAN),
            position_error: self.est.position_error(),
            heading: self.est.yaw().map(yaw_to_course).unwrap_or(f64::NAN),
            speed: self.last_cmd.0,
            steering: self.last_cmd.1,
            fix: fix_ok,
            message: self.message.clone(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    fn fix(lat: f64, lon: f64) -> Fix {
        Fix { accuracy: 3.0, ..Fix::new(Instant::now(), lat, lon) }
    }

    #[test]
    fn commands_drive_the_state() {
        let dir = tempfile::tempdir().unwrap();
        let dir = dir.path().to_path_buf();
        std::fs::write(dir.join("loop.kml"), "<kml><LineString><coordinates>-117.234,32.880 -117.235,32.881</coordinates></LineString></kml>").unwrap();
        let mut n = Navigator::new(NavConfig::default(), dir.clone());
        assert!(n.command("start").is_err(), "no route yet");
        assert_eq!(n.message(), "no route loaded");
        n.command("start loop").unwrap();
        assert_eq!(n.mode, mode::FOLLOWING);
        assert_eq!(n.route.as_ref().unwrap().name, "loop");
        n.command("pause").unwrap();
        assert_eq!(n.mode, mode::PAUSED);
        n.command("resume").unwrap();
        n.command("stop").unwrap();
        assert_eq!(n.mode, mode::IDLE);

        n.command("record walk").unwrap();
        assert!(n.command("record stop").is_err(), "no fixes");
        n.command("record walk").unwrap();
        n.on_fix(&fix(32.88, -117.23), 0.0, 0.0);
        n.on_fix(&fix(32.8801, -117.23), 1.0, 1.0);
        n.on_fix(&fix(32.8802, -117.23), 2.0, 2.0);
        assert_eq!(n.status(2.0).recorded_points, 3);
        n.command("record stop").unwrap();
        let r = load_route(&dir, "walk").unwrap();
        assert_eq!(r.waypoints.len(), 3);
        assert_eq!(n.status(2.0).route, "walk", "loaded once saved, while idle");

        // "goto" with latitude and longitude the wrong way round is a valid position
        // (88° south) 14 000 km away: not a place to set off for.
        n.on_fix(&fix(41.8401, -88.2573), 3.0, 3.0);
        let e = n.command("goto -88.2573,41.8401").unwrap_err();
        assert!(e.contains("km away"), "{e}");
        assert_eq!(n.mode, mode::IDLE);
        n.command("goto 41.8405,-88.2573").unwrap();
        assert_eq!(n.mode, mode::FOLLOWING);
        assert!(n.check_distance, "a start asks whether the car is near the route");

        // The configured route is loaded at start.
        let n = Navigator::new(NavConfig { route: "walk".into(), ..Default::default() }, dir.clone());
        assert_eq!((n.mode, n.status(0.0).waypoint_count), (mode::IDLE, 3));
    }

    #[test]
    fn a_route_waits_until_somebody_looks_for_people() {
        let dir = tempfile::tempdir().unwrap();
        std::fs::write(dir.path().join("r.txt"), "32.8800,-117.2340\n32.8804,-117.2340\n").unwrap();
        let mut n = Navigator::new(NavConfig::default(), dir.path().to_path_buf());
        n.on_fix(&fix(32.8800, -117.2340), 0.0, 0.0);
        n.command("start r").unwrap();
        // The GPS settles first: three good fixes after the 'start'.
        n.on_frame(Vec::new(), 80.0, 0.1);
        n.on_safety(sst::CLEAR, false, 0.1);
        assert_eq!(n.tick(0.1), Some(Cmd::default()));
        assert_eq!(n.mode, mode::NO_FIX);
        assert!(n.message().starts_with("waiting for GPS to settle: 0 of 3"), "{}", n.message());
        for t in [1.0, 2.0, 3.0] {
            n.on_fix(&fix(32.8800, -117.2340), t, t);
        }
        // Frames without the model.
        n.on_frame(Vec::new(), 0.0, 3.1);
        assert_eq!(n.tick(3.1), Some(Cmd::default()));
        assert_eq!(n.mode, mode::WAITING);
        assert!(robocar_autonomy::watch::nobody_looking(n.message()), "{}", n.message());
        // The model sees a frame: off it goes, straight ahead to find the heading.
        n.on_frame(Vec::new(), 80.0, 3.2);
        n.on_safety(sst::CLEAR, false, 3.2);
        let c = n.tick(3.2).unwrap();
        assert_eq!((c.speed, n.mode), (0.7, mode::FOLLOWING));
        assert_eq!(n.status(3.2).message, "finding the heading: driving straight ahead");
        // The emergency stop pauses it.
        n.on_safety(sst::ESTOP, true, 3.25);
        n.tick(3.25);
        assert_eq!(n.mode, mode::PAUSED);
    }
}
