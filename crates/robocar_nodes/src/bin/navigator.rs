//! `robocar-navigator`: drive a GPS route, going around traffic cones and waiting for
//! people.
//!
//! Subscribes:
//! - `fix` (sensor_msgs/NavSatFix), `vel` (geometry_msgs/TwistStamped, ENU): robocar-gps
//! - `odom` (nav_msgs/Odometry): robocar-vesc (speed and yaw rate between GPS fixes)
//! - `scan` (sensor_msgs/LaserScan), `detections` (robocar_interfaces/Detections)
//! - `scan/depth` (sensor_msgs/LaserScan): obstacles the single-plane lidar misses (curbs,
//!   low cones, steps down), from the OAK-D Lite stereo depth; merged with `scan`
//! - `safety/status` (robocar_interfaces/SafetyStatus)
//! - `nav/command` (std_msgs/String): `start [route]`, `stop`, `pause`, `resume`,
//!   `load <route>`, `goto <lat>,<lon>`, `reverse`, `record <name>`, `record stop`,
//!   `record cancel`, `mark`, `speed <m/s>`
//!
//! Publishes:
//! - `cmd_vel/nav` (geometry_msgs/Twist; robocar-safety checks it before the VESC)
//! - `nav/status` (robocar_interfaces/NavStatus), 5 Hz
//!
//! Routes are files in `routes_dir`: GPX, KML (Google My Maps / Google Earth), GeoJSON,
//! Google Maps links or `lat,lon` lists (see robocar_autonomy::route). Recordings are
//! saved there as GPX.
//!
//! Following is pure pursuit on the route in a local east-north plane. Position is the
//! GPS fix, carried forward between fixes with the VESC odometry; heading is the GPS
//! course over ground while moving, carried by the odometry yaw rate. At the start the
//! heading is unknown, so the car first drives straight ahead slowly until GPS gives one.
//!
//! Obstacles: when the lidar (plus the camera's traffic cones, which a low lidar can
//! miss) shows something within `avoid_distance` on the pursuit arc, the car takes the
//! open steering circle nearest the route's at `avoid_speed`, no further than
//! `avoid_max_offset` from the route, and rejoins the
//! route once the way to it is clear. People are not driven around: robocar-safety holds
//! the car while a person is in the path, and the route resumes when they leave. While
//! nobody looks for people (`detections` without a frame the model saw for a second) a
//! route waits, unless `require_people_check` is off.

use anyhow::Result;
use rclrs::*;
use robocar_autonomy::codes::{nav as mode, safety as sst};
use robocar_autonomy::commands::{self, NavCommand};
use robocar_autonomy::geo::{yaw_to_course, LatLon, LocalFrame};
use robocar_autonomy::lidar::{self, CarGeometry, Scan};
use robocar_autonomy::pursuit::{filter_position, gain_over, HeadingEstimator, Path, PursuitParams, Tracker};
use robocar_autonomy::route::{self, Route};
use robocar_autonomy::watch::{Leaving, PeopleWatch};
use robocar_nodes::{header, init_logging, params};
use ros_env::geometry_msgs::msg::{Twist, TwistStamped};
use ros_env::nav_msgs::msg::Odometry;
use ros_env::robocar_interfaces::msg::{Detections, NavStatus, SafetyStatus};
use ros_env::sensor_msgs::msg::{LaserScan, NavSatFix, NavSatStatus};
use ros_env::std_msgs::msg::String as StringMsg;
use std::path::{Path as FsPath, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// A fix this far (m) from the dead-reckoned position replaces it instead of correcting it.
const POSITION_JUMP: f64 = 10.0;
/// Longest drive straight ahead to find the heading (s).
const ACQUIRE_TIMEOUT: f64 = 15.0;

struct Recording {
    name: String,
    points: Vec<LatLon>,
}

struct Nav {
    mode: u8,
    route: Option<Route>,
    frame: Option<LocalFrame>,
    tracker: Option<Tracker>,
    heading: HeadingEstimator,
    /// Latest fix (position, time) and its local coordinates once a route is loaded.
    fix: Option<(LatLon, Instant)>,
    /// Dead-reckoned local position.
    pos: Option<(f64, f64)>,
    odom_speed: f64,
    odom_at: Option<Instant>,
    /// When the GPS last reported a velocity.
    vel_at: Option<Instant>,
    /// How far the car has moved (by odometry) while the navigator was not driving it.
    idle_travel: f64,
    /// Since when the car has been driving straight to find its heading.
    acquire_since: Option<Instant>,
    /// The route was just (re)started: is the car anywhere near it?
    check_distance: bool,
    /// `max_route_distance`, for the commands.
    max_distance: f64,
    points: Option<(Vec<(f64, f64)>, Instant)>,
    depth_points: Option<(Vec<(f64, f64)>, Instant)>,
    cones: Vec<(f64, f64, Instant)>,
    safety: Option<(SafetyStatus, Instant)>,
    recording: Option<Recording>,
    speed_override: Option<f64>,
    avoid_clear_since: Option<Instant>,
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
    /// Whether the detector's model is looking for people in the camera's frames.
    people: PeopleWatch,
    /// The route is held because it is not.
    unwatched: bool,
    remaining: f64,
    cross_track: f64,
}

impl Nav {
    fn new() -> Self {
        Nav {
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
            max_distance: 500.0,
            points: None,
            depth_points: None,
            cones: Vec::new(),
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
        }
    }

    fn active(&self) -> bool {
        matches!(self.mode, mode::FOLLOWING | mode::WAITING | mode::AVOIDING | mode::NO_FIX)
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
        let frame = LocalFrame::new(r.waypoints[0]);
        let pts = r.waypoints.iter().map(|p| frame.to_local(*p)).collect();
        self.tracker = Some(Tracker::new(Path::new(pts)));
        self.pos = self.fix.map(|(p, _)| frame.to_local(p));
        self.frame = Some(frame);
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
        // round since its heading was last corrected by the GPS. Find it again.
        if !self.active() {
            self.heading.reset();
        }
        self.idle_travel = 0.0;
        self.acquire_since = None;
        self.held_up = false;
        self.check_distance = true;
        self.leaving.reset();
        self.set_route(r);
        self.mode = mode::FOLLOWING;
        self.avoid_clear_since = None;
        self.avoid_far = false;
        Ok(())
    }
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

fn load_route(dir: &FsPath, name: &str) -> Result<Route, String> {
    let path = route_file(dir, name).ok_or_else(|| format!("no route '{name}' in {}", dir.display()))?;
    let text = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or(name).to_string();
    let mut r = route::parse(&text, &stem)?;
    r.name = stem;
    Ok(r)
}

fn main() -> Result<()> {
    init_logging();
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("navigator")?;

    let routes_dir = params::string(&node, "routes_dir", "/var/lib/robocar/routes", "where routes are read and recordings saved")?;
    let initial_route = params::string(&node, "route", "", "route to load at start (not started until 'start')")?;
    let cruise_speed = params::declare(&node, "cruise_speed", 1.2, "speed on the open route (m/s)")?;
    let min_speed = params::declare(&node, "min_speed", 0.4, "lowest speed while following (m/s)")?;
    let wheelbase = params::declare(&node, "wheelbase", 0.33, "wheelbase (m)")?;
    let max_steer = params::declare(&node, "max_steering", 0.26, "steering limit (rad): what the servo reaches at full lock")?;
    let lookahead_min = params::declare(&node, "lookahead_min", 2.0, "shortest pure-pursuit lookahead (m)")?;
    let lookahead_gain = params::declare(&node, "lookahead_gain", 1.0, "lookahead added per m/s of speed (s)")?;
    let lookahead_max = params::declare(&node, "lookahead_max", 6.0, "longest lookahead (m)")?;
    let decel = params::declare(&node, "decel", 0.8, "deceleration when arriving (m/s^2)")?;
    let lateral_accel = params::declare(&node, "max_lateral_accel", 1.5, "speed limit in turns (m/s^2)")?;
    let goal_tolerance = params::declare(&node, "goal_tolerance", 2.0, "arrived within this distance of the end (m; GPS is +-2 m)")?;
    let fix_timeout = params::declare(&node, "fix_timeout", 2.0, "fix older than this counts as lost (s)")?;
    let heading_min_speed = params::declare(&node, "heading_min_speed", 0.3, "GPS course is used above this speed (m/s; below min_speed, or the heading is never corrected)")?;
    let heading_gain = params::declare(&node, "heading_gain", 0.3, "weight of one GPS course measurement at 10 Hz (0..1); more at a lower rate")?;
    let position_filter = params::declare(&node, "position_filter", 1.5, "time constant with which a GPS fix corrects the dead-reckoned position (s; 0: jump to each fix)")?;
    let acquire_speed = params::declare(&node, "acquire_speed", 0.7, "speed while driving straight to find the heading (m/s)")?;
    let max_route_distance = params::declare(&node, "max_route_distance", 500.0, "do not drive to a route or a point further away than this (m): the wrong file, or latitude and longitude swapped")?;
    let off_route_distance = params::declare(&node, "off_route_distance", 10.0, "pause the route when the car is this much further from it than the nearest it has been since the start (m; 0: never)")?;
    let require_people_check = params::declare(&node, "require_people_check", true, "hold a route while the detector's model is not looking for people (not loaded yet, failed, camera stopped)")?;
    let avoid_distance = params::declare(&node, "avoid_distance", 2.0, "start going around obstacles this close on the path (m)")?;
    let avoid_speed = params::declare(&node, "avoid_speed", 0.6, "speed while going around (m/s)")?;
    let avoid_max_offset = params::declare(&node, "avoid_max_offset", 2.0, "a detour goes no further from the route than this (m, by GPS)")?;
    let avoid_horizon = params::declare(&node, "avoid_horizon", 4.0, "how far ahead detour circles are judged (m)")?;
    let avoid_min_free = params::declare(&node, "avoid_min_free", 1.0, "a detour circle must be free this far (m)")?;
    let cone_radius = params::declare(&node, "cone_radius", 0.2, "radius of a camera-detected cone (m)")?;
    let record_spacing = params::declare(&node, "record_spacing", 2.0, "spacing of recorded waypoints (m)")?;
    let half_width = params::declare(&node, "half_width", 0.15, "half the car's width (m)")?;
    let margin = params::declare(&node, "margin", 0.15, "clearance either side within which something on the route counts as in the way (m)")?;
    let avoid_margin = params::declare(&node, "avoid_margin", 0.30, "clearance kept either side on the way around it (m; not less than margin)")?;
    let lidar_x = params::declare(&node, "lidar_x", 0.25, "lidar position ahead of the rear axle (m)")?;
    let front_x = params::declare(&node, "front_x", 0.45, "front bumper ahead of the rear axle (m)")?;
    let rear_x = params::declare(&node, "rear_x", 0.10, "rear bumper behind the rear axle (m)")?;

    let cmd_pub = node.create_publisher::<Twist>("cmd_vel/nav")?;
    let status_pub = node.create_publisher::<NavStatus>("nav/status")?;

    let nav = Arc::new(Mutex::new(Nav::new()));
    let dir = PathBuf::from(routes_dir.get().to_string());
    if let Err(e) = std::fs::create_dir_all(&dir) {
        log::warn!("routes_dir {}: {e}", dir.display());
    }
    if !initial_route.get().is_empty() {
        match load_route(&dir, &initial_route.get()) {
            Ok(r) => nav.lock().unwrap().set_route(r),
            Err(e) => log::warn!("route: {e}"),
        }
    }
    let geometry = {
        let (half_width, margin, lidar_x, front_x, rear_x) = (half_width.clone(), margin.clone(), lidar_x.clone(), front_x.clone(), rear_x.clone());
        move || CarGeometry { half_width: half_width.get(), margin: margin.get(), lidar_x: lidar_x.get(), front_x: front_x.get(), rear_x: rear_x.get() }
    };

    // The clock of the two watches (robocar_autonomy::watch).
    let started = Instant::now();

    let _fix = {
        let nav = nav.clone();
        let (spacing, hmin, hgain, filter) = (record_spacing.clone(), heading_min_speed.clone(), heading_gain.clone(), position_filter.clone());
        node.create_subscription("fix", move |f: NavSatFix| {
            let p = LatLon::new(f.latitude, f.longitude);
            if f.status.status < NavSatStatus::STATUS_FIX || !p.is_valid() {
                return;
            }
            let mut n = nav.lock().unwrap();
            let now = Instant::now();
            let since_last = n.fix.map(|(_, t)| now.duration_since(t).as_secs_f64());
            n.fix = Some((p, now));
            if let Some(frame) = n.frame {
                let local = frame.to_local(p);
                // Between fixes the odometry carries the position, once there is a heading to
                // carry it along: then a fix corrects the estimate instead of replacing it.
                // Each raw fix is off by a metre or more in a new direction; steering by it
                // swings the car about and runs the route progress ahead of the car.
                n.pos = Some(match (n.pos, since_last, n.heading.yaw()) {
                    (Some(est), Some(dt), Some(_)) => filter_position(est, local, dt, filter.get(), POSITION_JUMP),
                    _ => local,
                });
                // Course from successive positions: only while driving forward, and only from
                // a receiver that reports no velocity (the direction between two fixes a
                // metre apart, each a metre off, is much the worse measurement).
                let has_vel = n.vel_at.is_some_and(|t| now.duration_since(t) < Duration::from_secs(2));
                if n.odom_speed > hmin.get() && n.last_cmd.0 > 0.0 && !has_vel {
                    n.heading.gps_position(local, 1.5, hgain.get());
                } else {
                    // Stopped, reversing or not driving: the next course starts afresh.
                    n.heading.break_track();
                }
            }
            if let Some(rec) = &mut n.recording {
                if rec.points.last().is_none_or(|&q| robocar_autonomy::geo::distance_m(q, p) >= spacing.get()) {
                    rec.points.push(p);
                }
            }
        })?
    };
    let _vel = {
        let nav = nav.clone();
        let (hmin, hgain) = (heading_min_speed.clone(), heading_gain.clone());
        node.create_subscription("vel", move |v: TwistStamped| {
            let mut n = nav.lock().unwrap();
            let now = Instant::now();
            let dt = n.vel_at.map_or(0.1, |t| now.duration_since(t).as_secs_f64().min(2.0));
            n.vel_at = Some(now);
            if n.odom_speed > hmin.get() && n.last_cmd.0 > 0.0 {
                // A course a second counts for more than one of ten a second: see gain_over.
                n.heading.gps_velocity(v.twist.linear.x, v.twist.linear.y, hmin.get(), gain_over(hgain.get(), dt));
            }
        })?
    };
    let _odom = {
        let nav = nav.clone();
        node.create_subscription("odom", move |o: Odometry| {
            let mut n = nav.lock().unwrap();
            let now = Instant::now();
            let dt = n.odom_at.map(|t| now.duration_since(t).as_secs_f64()).unwrap_or(0.0).min(0.5);
            n.odom_at = Some(now);
            // A speed that is not a number would stay in the position for good.
            n.odom_speed = if o.twist.twist.linear.x.is_finite() { o.twist.twist.linear.x } else { 0.0 };
            n.heading.predict(o.twist.twist.angular.z, dt);
            if let (Some(yaw), Some(pos)) = (n.heading.yaw(), n.pos) {
                n.pos = Some((pos.0 + n.odom_speed * yaw.cos() * dt, pos.1 + n.odom_speed * yaw.sin() * dt));
            }
            if !n.active() {
                n.idle_travel += n.odom_speed.abs() * dt;
            }
        })?
    };
    let _scan = {
        let nav = nav.clone();
        let geometry = geometry.clone();
        node.create_subscription("scan".keep_last(2), move |s: LaserScan| {
            let scan = Scan { angle_min: s.angle_min, angle_increment: s.angle_increment, range_min: s.range_min, range_max: s.range_max, ranges: &s.ranges };
            let pts = lidar::scan_points(&scan, &geometry());
            nav.lock().unwrap().points = Some((pts, Instant::now()));
        })?
    };
    let _depth_scan = {
        let nav = nav.clone();
        let geometry = geometry.clone();
        node.create_subscription("scan/depth".keep_last(2), move |s: LaserScan| {
            let scan = Scan { angle_min: s.angle_min, angle_increment: s.angle_increment, range_min: s.range_min, range_max: s.range_max, ranges: &s.ranges };
            // Centred on the rear axle, not on the lidar.
            let pts = lidar::scan_points(&scan, &CarGeometry { lidar_x: 0.0, ..geometry() });
            nav.lock().unwrap().depth_points = Some((pts, Instant::now()));
        })?
    };
    let _det = {
        let nav = nav.clone();
        node.create_subscription("detections", move |d: Detections| {
            let now = Instant::now();
            let mut n = nav.lock().unwrap();
            // `inference_ms` is 0 on a frame the model did not see: nobody looked for
            // people in it.
            n.people.frame(d.inference_ms, now.duration_since(started).as_secs_f64());
            n.cones.retain(|c| now.duration_since(c.2) < Duration::from_millis(600));
            for o in &d.detections {
                if (o.class_name == "traffic cone" || o.class_name == "cone") && o.x.is_finite() && o.y.is_finite() && o.distance < 8.0 {
                    n.cones.push((o.x as f64, o.y as f64, now));
                }
            }
        })?
    };
    let _safety = {
        let nav = nav.clone();
        node.create_subscription("safety/status", move |s: SafetyStatus| nav.lock().unwrap().safety = Some((s, Instant::now())))?
    };
    let _cmd = {
        let nav = nav.clone();
        let dir = dir.clone();
        node.create_subscription("nav/command", move |m: StringMsg| {
            let mut n = nav.lock().unwrap();
            let result = match commands::parse(&m.data) {
                Err(e) => Err(e),
                Ok(c) => handle(&mut n, c, &dir),
            };
            match result {
                Ok(msg) => {
                    log::info!("{}: {msg}", m.data.trim());
                    n.message = msg;
                }
                Err(e) => {
                    log::warn!("{}: {e}", m.data.trim());
                    n.message = e;
                }
            }
        })?
    };

    let mut last_status = Instant::now() - Duration::from_secs(1);
    let _timer = node.create_timer_repeating(Duration::from_millis(50), move || {
        let now = Instant::now();
        let mut n = nav.lock().unwrap();
        let fix_ok = n.fix.is_some_and(|(_, t)| now.duration_since(t).as_secs_f64() <= fix_timeout.get());
        let pp = PursuitParams {
            wheelbase: wheelbase.get(),
            lookahead_min: lookahead_min.get(),
            lookahead_gain: lookahead_gain.get(),
            lookahead_max: lookahead_max.get(),
            max_steer: max_steer.get(),
            cruise_speed: n.speed_override.unwrap_or_else(|| cruise_speed.get()),
            min_speed: min_speed.get(),
            decel: decel.get(),
            max_lateral_accel: lateral_accel.get(),
            goal_tolerance: goal_tolerance.get(),
        };

        // The emergency stop ends the drive: releasing it must not set the car off again
        // (it has to be released before the controller can move the car out of the way).
        let estop = n.safety.as_ref().filter(|(_, t)| now.duration_since(*t) < Duration::from_millis(500)).is_some_and(|(s, _)| s.estop || s.state == sst::ESTOP);
        if estop && n.active() {
            n.mode = mode::PAUSED;
            n.message = "emergency stop: paused ('resume' to go on once it is released)".into();
            log::warn!("{}", n.message);
        }

        // A route the car is nowhere near is the wrong file, or one with latitude and
        // longitude the wrong way round (still valid coordinates, on another continent).
        // "From the nearest point" would be a straight line towards it, for ever.
        n.max_distance = max_route_distance.get();
        if n.active() && n.check_distance && fix_ok {
            let far = match (n.pos, n.tracker.as_ref()) {
                (Some(pos), Some(t)) => Some(t.path.project(pos, 0.0, f64::INFINITY).offset.abs()),
                _ => None,
            };
            if let Some(far) = far {
                n.check_distance = false;
                // Written so that a distance that is not a number does not pass either.
                if !(far <= n.max_distance) {
                    n.mode = mode::IDLE;
                    n.message = format!("not started: the car is {} from the route (the wrong route, or latitude and longitude swapped?)", far_away(far));
                    log::warn!("{}", n.message);
                }
            }
        }

        let cmd = if !n.active() {
            None
        } else if !fix_ok || n.pos.is_none() {
            n.mode = mode::NO_FIX;
            n.hold_up("no GPS fix: waiting for one");
            Some((0.0, 0.0))
        } else if require_people_check.get() && !n.people.looking(now.duration_since(started).as_secs_f64()) {
            // Nobody is looking for people: the detector's model has not loaded yet, or
            // has failed, or the camera has stopped. robocar-safety holds for a person the
            // camera reports; one it cannot report would be an obstacle like a cone, to
            // be driven around as closely as one. A route waits until somebody looks again.
            n.mode = mode::WAITING;
            n.unwatched = true;
            let why = n.people.why_not();
            n.hold_up(why);
            n.acquire_since = None;
            // Keep the wheels where they are: the car may still be rolling.
            Some((0.0, n.last_cmd.1))
        } else {
            let watched_again = std::mem::take(&mut n.unwatched);
            if n.mode == mode::NO_FIX || (watched_again && n.mode == mode::WAITING) {
                n.mode = mode::FOLLOWING;
            }
            let geo = geometry();
            let mut points: Vec<(f64, f64)> = n
                .points
                .as_ref()
                .filter(|(_, t)| now.duration_since(*t) < Duration::from_millis(500))
                .map(|(p, _)| p.clone())
                .unwrap_or_default();
            if let Some((d, _)) = n.depth_points.as_ref().filter(|(_, t)| now.duration_since(*t) < Duration::from_millis(500)) {
                points.extend_from_slice(d);
            }
            // Cones are dropped when the next frame arrives, so a camera that stops would
            // leave its last ones in front of the car for good, wherever the car goes.
            for &(x, y, _) in n.cones.iter().filter(|c| now.duration_since(c.2) < Duration::from_millis(600)) {
                points.extend(lidar::obstacle_points(x, y, cone_radius.get()));
            }
            let governor = n.safety.as_ref().filter(|(_, t)| now.duration_since(*t) < Duration::from_millis(500)).map(|(s, _)| s.state);
            let held = governor.is_some_and(|s| matches!(s, sst::STOP_PERSON | sst::ESTOP));
            // Held by the governor: not driving, so not looking for the heading either.
            let stopped = governor.is_some_and(|s| !matches!(s, sst::CLEAR | sst::SLOW));
            let pos = n.pos.unwrap();
            match n.heading.yaw() {
                None => {
                    // Heading unknown: drive straight until GPS shows which way the car points.
                    let free = lidar::free_along_arc(&points, 0.0, &geo, 10.0);
                    let speed = if free > avoid_distance.get() { acquire_speed.get() } else { 0.0 };
                    n.hold_up(if speed == 0.0 { "finding the heading: blocked ahead, waiting" } else { "finding the heading: driving straight ahead" });
                    // Not for ever: without a GPS course or without odometry no heading
                    // comes, and the car would drive straight on until something stops it.
                    if speed == 0.0 || stopped {
                        n.acquire_since = None;
                        Some((speed, 0.0))
                    } else if now.duration_since(*n.acquire_since.get_or_insert(now)).as_secs_f64() > ACQUIRE_TIMEOUT {
                        n.acquire_since = None;
                        n.mode = mode::IDLE;
                        n.message = "stopped: no heading after driving straight for 15 s (does the GPS report speed and course, does the VESC report odometry?)".into();
                        log::warn!("{}", n.message);
                        Some((0.0, 0.0))
                    } else {
                        Some((speed, 0.0))
                    }
                }
                Some(yaw) => {
                    n.acquire_since = None;
                    let speed_now = n.odom_speed;
                    let c = n.tracker.as_mut().unwrap().update(pos, yaw, speed_now, &pp);
                    n.remaining = c.remaining;
                    n.cross_track = c.cross_track;
                    // Going away from the route instead of along it: the steering does not
                    // answer. Only while the navigator drives (not held for a person).
                    let left = if matches!(n.mode, mode::FOLLOWING | mode::AVOIDING) { n.leaving.update(c.cross_track, off_route_distance.get(), now.duration_since(started).as_secs_f64()) } else { None };
                    if c.arrived {
                        n.mode = mode::ARRIVED;
                        n.message = format!("arrived at the end of '{}'", n.route.as_ref().map(|r| r.name.as_str()).unwrap_or(""));
                        log::info!("{}", n.message);
                        Some((0.0, 0.0))
                    } else if let Some(off) = left {
                        n.mode = mode::PAUSED;
                        n.message = format!("paused: the car is {off:.0} m from the route and getting no nearer (does the steering work? 'resume' to go on)");
                        log::warn!("{}", n.message);
                        Some((0.0, 0.0))
                    } else {
                        let k = c.steer.tan() / pp.wheelbase.max(0.05);
                        let free_path = lidar::free_along_arc(&points, k, &geo, 10.0);
                        let blocked = free_path < avoid_distance.get();
                        // A detour keeps `avoid_margin` beside the car, and is over when
                        // the way along the route is clear by as much.
                        let around = CarGeometry { margin: geo.margin.max(avoid_margin.get()), ..geo };
                        let clear_again = lidar::free_along_arc(&points, k, &around, 10.0) >= avoid_distance.get() + 0.5;
                        if n.mode == mode::AVOIDING {
                            if clear_again {
                                let since = *n.avoid_clear_since.get_or_insert(now);
                                if now.duration_since(since) > Duration::from_secs(1) {
                                    n.mode = mode::FOLLOWING;
                                    n.message = "back on the route".into();
                                    n.held_up = false;
                                    n.avoid_far = false;
                                }
                            } else {
                                n.avoid_clear_since = None;
                            }
                        } else if blocked && !held && !points.is_empty() {
                            n.mode = mode::AVOIDING;
                            n.avoid_steer = None;
                            n.avoid_clear_since = None;
                            n.message = format!("obstacle {free_path:.1} m ahead: going around");
                            n.held_up = false;
                            log::info!("{}", n.message);
                        }
                        if held {
                            n.mode = mode::WAITING;
                            n.hold_up("waiting: person in the path");
                            Some((pp.min_speed, c.steer))
                        } else if n.mode == mode::AVOIDING {
                            // A detour stays near the route. This far from it the car waits
                            // until the way back to the route is clear (which ends the
                            // detour, above), and for nothing else. The position the GPS
                            // gives wanders by more than half a metre while the car stands:
                            // a car that set off again each time it seemed nearer to the
                            // route would creep along a wall for good.
                            if c.cross_track.abs() > avoid_max_offset.get() {
                                n.avoid_far = true;
                            }
                            // The circle to drive, judged the way robocar-safety checks it,
                            // with more room beside the car than the route needs: the
                            // points are a revolution old and the car does not drive the
                            // circle exactly.
                            let choice = if n.avoid_far {
                                None
                            } else {
                                lidar::best_steering(&points, &around, pp.wheelbase, c.steer, n.avoid_steer, pp.max_steer, avoid_horizon.get(), avoid_min_free.get())
                            };
                            match choice {
                                Some(s) => {
                                    if n.under_way() {
                                        n.message = "going around an obstacle".into();
                                    }
                                    n.avoid_steer = Some(s.angle);
                                    Some((avoid_speed.get(), s.angle))
                                }
                                None => {
                                    n.avoid_steer = None;
                                    n.hold_up("blocked: no way around near the route, waiting");
                                    // Keep the wheels where they are: the car is still rolling.
                                    Some((0.0, n.last_cmd.1))
                                }
                            }
                        } else {
                            if n.mode == mode::WAITING {
                                n.mode = mode::FOLLOWING;
                            }
                            if n.under_way() {
                                n.message = n.following();
                            }
                            // The way along the route is clear: whatever blocked a detour
                            // that was interrupted (by a person, a lost fix) has gone.
                            if !blocked {
                                n.avoid_far = false;
                            }
                            Some((c.speed, c.steer))
                        }
                    }
                }
            }
        };

        match cmd {
            Some((speed, steer)) => {
                let mut t = Twist::default();
                t.linear.x = speed;
                t.angular.z = steer;
                let _ = cmd_pub.publish(&t);
                n.last_cmd = (speed, steer);
                n.sent_stop = false;
            }
            None => {
                if !n.sent_stop {
                    let _ = cmd_pub.publish(Twist::default());
                    n.sent_stop = true;
                }
                n.last_cmd = (0.0, 0.0);
            }
        }

        if now.duration_since(last_status) >= Duration::from_millis(200) {
            last_status = now;
            let pos = n.fix.filter(|_| fix_ok).map(|(p, _)| p);
            let (count, idx, len) = match (&n.route, &n.tracker) {
                (Some(r), Some(t)) => (r.waypoints.len() as u32, t.waypoint_index() as u32, t.path.length()),
                _ => (0, 0, 0.0),
            };
            let _ = status_pub.publish(&NavStatus {
                header: header("map"),
                mode: n.mode,
                route: n.route.as_ref().map(|r| r.name.clone()).unwrap_or_default(),
                recording: n.recording.is_some(),
                recorded_points: n.recording.as_ref().map(|r| r.points.len() as u32).unwrap_or(0),
                waypoint_index: idx,
                waypoint_count: count,
                route_length: len,
                // Paused (by the emergency stop, too) the car is where it was on the route.
                distance_remaining: if (n.active() || matches!(n.mode, mode::ARRIVED | mode::PAUSED)) && n.remaining.is_finite() { n.remaining } else { len },
                cross_track: n.cross_track,
                latitude: pos.map(|p| p.lat).unwrap_or(f64::NAN),
                longitude: pos.map(|p| p.lon).unwrap_or(f64::NAN),
                heading: n.heading.yaw().map(yaw_to_course).unwrap_or(f64::NAN),
                speed: n.last_cmd.0,
                steering: n.last_cmd.1,
                fix: fix_ok,
                message: n.message.clone(),
            });
        }
    })?;

    robocar_nodes::exit_on_signal(|| {});
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

fn handle(n: &mut Nav, c: NavCommand, dir: &FsPath) -> Result<String, String> {
    match c {
        NavCommand::Start(name) => {
            if let Some(name) = name {
                n.set_route(load_route(dir, &name)?);
            }
            n.restart()?;
            Ok(format!("following '{}'", n.route.as_ref().unwrap().name))
        }
        NavCommand::Load(name) => {
            n.set_route(load_route(dir, &name)?);
            if n.active() {
                n.restart()?;
            } else {
                n.mode = mode::IDLE;
            }
            Ok(n.message.clone())
        }
        NavCommand::Goto(p) => {
            let mut pts = vec![p];
            if let Some((here, _)) = n.fix {
                pts.insert(0, here);
            } else {
                return Err("goto needs a GPS fix".into());
            }
            let far = robocar_autonomy::geo::distance_m(pts[0], p);
            if !(far <= n.max_distance) {
                return Err(format!("goto: that is {} away (latitude and longitude swapped?)", far_away(far)));
            }
            n.set_route(Route::new("goto", pts).cleaned(0.05));
            n.restart()?;
            Ok(format!("driving to {:.6}, {:.6}", p.lat, p.lon))
        }
        NavCommand::Reverse => {
            let r = n.route.as_ref().ok_or("no route loaded")?.reversed();
            let active = n.active();
            n.set_route(r);
            if active {
                n.restart()?;
            }
            Ok("route reversed".into())
        }
        NavCommand::Pause => {
            if !n.active() {
                return Err("not driving".into());
            }
            n.mode = mode::PAUSED;
            Ok("paused".into())
        }
        NavCommand::Resume => {
            if n.mode != mode::PAUSED {
                return Err("not paused".into());
            }
            // Moved while paused (with the controller): the heading is no longer known.
            if n.idle_travel > 0.3 {
                n.heading.reset();
            }
            n.idle_travel = 0.0;
            n.acquire_since = None;
            n.leaving.reset();
            n.avoid_far = false;
            n.mode = mode::FOLLOWING;
            Ok("resumed".into())
        }
        NavCommand::Stop => {
            n.mode = mode::IDLE;
            Ok("stopped".into())
        }
        NavCommand::Record(name) => {
            let name = route::sanitize_name(&name).ok_or("invalid route name")?;
            n.recording = Some(Recording { name: name.clone(), points: Vec::new() });
            Ok(format!("recording '{name}': drive the route (with the controller), then 'record stop'"))
        }
        NavCommand::Mark => {
            let (p, _) = n.fix.ok_or("no GPS fix")?;
            let rec = n.recording.as_mut().ok_or("not recording")?;
            rec.points.push(p);
            Ok(format!("waypoint {} marked", rec.points.len()))
        }
        NavCommand::RecordStop => {
            let rec = n.recording.take().ok_or("not recording")?;
            let r = Route::new(&rec.name, rec.points).cleaned(0.05);
            if r.waypoints.len() < 2 {
                return Err("recording discarded: fewer than 2 waypoints (no GPS fix?)".into());
            }
            let path = dir.join(format!("{}.gpx", rec.name));
            std::fs::write(&path, r.to_gpx()).map_err(|e| format!("{}: {e}", path.display()))?;
            let msg = format!("saved '{}': {} waypoints, {:.0} m", r.name, r.waypoints.len(), r.length_m());
            // Not while a route is running or paused: 'resume' must go on with that route.
            if matches!(n.mode, mode::IDLE | mode::ARRIVED) {
                n.set_route(r);
            }
            Ok(msg)
        }
        NavCommand::RecordCancel => {
            n.recording.take().ok_or("not recording")?;
            Ok("recording cancelled".into())
        }
        NavCommand::Speed(v) => {
            n.speed_override = Some(v);
            Ok(format!("cruise speed {v:.1} m/s"))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_match_the_message() {
        assert_eq!(NavStatus::MODE_IDLE, mode::IDLE);
        assert_eq!(NavStatus::MODE_FOLLOWING, mode::FOLLOWING);
        assert_eq!(NavStatus::MODE_WAITING, mode::WAITING);
        assert_eq!(NavStatus::MODE_AVOIDING, mode::AVOIDING);
        assert_eq!(NavStatus::MODE_ARRIVED, mode::ARRIVED);
        assert_eq!(NavStatus::MODE_NO_FIX, mode::NO_FIX);
        assert_eq!(NavStatus::MODE_PAUSED, mode::PAUSED);
    }

    #[test]
    fn commands_drive_the_state() {
        let dir = std::env::temp_dir().join(format!("robocar-nav-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("loop.kml"), "<kml><LineString><coordinates>-117.234,32.880 -117.235,32.881</coordinates></LineString></kml>").unwrap();
        let mut n = Nav::new();
        assert!(handle(&mut n, NavCommand::Start(None), &dir).is_err(), "no route yet");
        handle(&mut n, NavCommand::Start(Some("loop".into())), &dir).unwrap();
        assert_eq!(n.mode, mode::FOLLOWING);
        assert_eq!(n.route.as_ref().unwrap().name, "loop");
        handle(&mut n, NavCommand::Pause, &dir).unwrap();
        assert_eq!(n.mode, mode::PAUSED);
        handle(&mut n, NavCommand::Resume, &dir).unwrap();
        handle(&mut n, NavCommand::Stop, &dir).unwrap();
        assert_eq!(n.mode, mode::IDLE);

        handle(&mut n, NavCommand::Record("walk".into()), &dir).unwrap();
        assert!(handle(&mut n, NavCommand::RecordStop, &dir).is_err(), "no fixes");
        handle(&mut n, NavCommand::Record("walk".into()), &dir).unwrap();
        n.recording.as_mut().unwrap().points = vec![LatLon::new(32.88, -117.23), LatLon::new(32.8802, -117.23)];
        handle(&mut n, NavCommand::RecordStop, &dir).unwrap();
        let r = load_route(&dir, "walk").unwrap();
        assert_eq!(r.waypoints.len(), 2);

        // "goto" with latitude and longitude the wrong way round is a valid position
        // (88° south) 14 000 km away: not a place to set off for.
        n.fix = Some((LatLon::new(41.8401, -88.2573), Instant::now()));
        let e = handle(&mut n, NavCommand::Goto(LatLon::new(-88.2573, 41.8401)), &dir).unwrap_err();
        assert!(e.contains("km away"), "{e}");
        assert_eq!(n.mode, mode::IDLE);
        handle(&mut n, NavCommand::Goto(LatLon::new(41.8405, -88.2573)), &dir).unwrap();
        assert_eq!(n.mode, mode::FOLLOWING);
        assert!(n.check_distance, "a start asks whether the car is near the route");
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
