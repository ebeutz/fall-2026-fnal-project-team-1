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
//! `[safety] people` and `cones` change that ([`NavObstacles`]): with `people = "around"`
//! the governor no longer holds the car for a person and the navigator goes around them
//! as around a cone, with `avoid_person_margin` more room. A person who keeps stepping
//! into the car's way does not make it weave for ever: the third time within
//! [`PERSON_TRY_WINDOW`], or a detour with a person in its way for [`PERSON_DETOUR_TIME`],
//! and the car stops and waits until no person has been in its way for [`PERSON_CLEAR`]
//! ("A person keeps stepping into the way. Waiting for them."). What is only an obstacle
//! (`"obstacle"`) is not driven around: the car waits behind it, the governor stopping it
//! `stop_distance` short.
//!
//! Turning: the governor counts the part of a turn the camera does not see as no room
//! (`[safety] blind_turns` off, as shipped), and stops the car from about 13° of steering.
//! So the navigator asks for no more steering than leaves `avoid_min_free` of its circle
//! in the camera's view ([`Navigator::set_view`]; about 10.6°, a circle of 1.8 m), on the
//! route and on a detour alike: tight corners are driven wider, at the speed the governor
//! allows for what the camera sees (about 0.65 m/s), instead of standing at full lock.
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
use crate::safety::{visible_along_arc, CameraView};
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

/// Going around starts at most this much earlier than `avoid_distance` for a turning circle
/// widened by what the camera sees, m.
const MAX_EARLIER: f64 = 2.0;

/// A person (`[safety] people = "around"`) who steps into the car's way this many times
/// within `PERSON_TRY_WINDOW` (s), or is in the way of a detour for `PERSON_DETOUR_TIME`
/// (s), stops the car going around: it waits until no person has been in its way for
/// `PERSON_CLEAR` (s). A person out of the way for less than `PERSON_GONE` (s) has not
/// left it (the detector misses one now and then).
pub const PERSON_TRIES: usize = 3;
pub const PERSON_TRY_WINDOW: f64 = 60.0;
pub const PERSON_DETOUR_TIME: f64 = 30.0;
pub const PERSON_CLEAR: f64 = 3.0;
pub const PERSON_GONE: f64 = 1.5;

/// What the navigator says (and the car with it) when it gives up going around a person.
pub const PERSON_WAIT_ALERT: &str = "A person keeps stepping into the way. Waiting for them.";
pub const PERSON_WAIT_MESSAGE: &str = "waiting: a person keeps stepping into the way; going on once they are clear";
/// Waiting behind what is not driven around (`[safety] people` or `cones` = "obstacle").
pub const WAIT_BEHIND_MESSAGE: &str = "waiting: obstacle in the way, not driven around";
/// How long the wait behind it lasts after it was last in the way, s.
const BEHIND_HOLD: f64 = 1.0;

/// The objects of the camera's latest frame, as the navigator takes them
/// ([`crate::obstacles::sort`]): what it goes around, the people it goes around (with
/// `[safety] people = "around"`, their discs already `avoid_person_margin` wider) and what
/// it waits behind. A detour keeps clear of all three.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct NavObstacles {
    pub around: Vec<(f64, f64)>,
    pub people: Vec<(f64, f64)>,
    pub wait: Vec<(f64, f64)>,
}

/// Steering given up after a cycle stopped for turning blind, and at most, rad.
const BLIND_MARGIN_STEP: f64 = 0.0087;
const BLIND_MARGIN_MAX: f64 = 0.1;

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
    /// When the last point was added, s.
    last_at: f64,
}

/// A recorded point further from the last one than this speed (m/s) allows is a fix that
/// jumped (multipath, 10-40 m off for a few seconds), not the car: it is left out. The
/// car drives at `[safety] max_speed` at most (2 m/s as shipped) and is carried at walking
/// pace.
const RECORD_MAX_SPEED: f64 = 5.0;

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
    /// The latest time any input or cycle came with, s: how old the latest fix is when a
    /// command needs it.
    clock: f64,
    odom_speed: f64,
    odom_at: Option<f64>,
    /// How far the car has moved (by odometry) while the navigator was not driving it.
    idle_travel: f64,
    /// Since when the car has been driving straight to find its heading (moved on by the
    /// time it stood without a fix since).
    acquire_since: Option<f64>,
    /// The time of the last cycle, s.
    last_tick: Option<f64>,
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
    /// What the camera sees of the way ahead, while turns it does not see are no room for
    /// the governor (None: `blind_turns`, any steering).
    view: Option<CameraView>,
    /// The steering angles (right, left) whose circles the camera sees enough of, and what
    /// they were worked out for (view, front_x, wheelbase, room).
    seen_limits: Option<(SeenKey, (f64, f64))>,
    /// Steering given up on each side (right, left), rad, because the governor stopped the
    /// car for turning blind on it: the car turns tighter than asked (a trim the steering
    /// has not learnt yet, which it only corrects from `gyro_steering_min_speed`, faster
    /// than the governor lets it go on that circle). It comes back slowly.
    blind_margin: (f64, f64),
    /// When a person stepped into the car's way (`[safety] people = "around"`), within
    /// `PERSON_TRY_WINDOW`; when one was last in it; since when the current detour has had
    /// one in its way.
    person_tries: Vec<f64>,
    person_in_way: Option<f64>,
    person_detour: Option<f64>,
    /// Waiting for a person who kept stepping into the way: since when none has been in it
    /// (None inside: one still is).
    person_wait: Option<Option<f64>>,
    /// When something to wait behind was last in the way.
    behind_at: Option<f64>,
    /// What the car should say ([`Navigator::take_alerts`]).
    alerts: Vec<String>,
}

/// What the seen steering limits were worked out for: the camera, front_x, wheelbase and
/// the room asked for.
type SeenKey = (CameraView, f64, f64, f64);

/// What the navigator keeps of the camera's latest frame.
struct Frame {
    obstacles: NavObstacles,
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

/// Every file of the route called `name` in `dir` (whatever its format), sorted. The
/// letter case and the Unicode form of the name do not count ([`route::same_name`]): the
/// phone's shared storage does not tell "Loop.gpx" from "loop.gpx" either.
fn route_files(dir: &FsPath, name: &str) -> Vec<PathBuf> {
    let Some(stem) = route::sanitize_name(name) else { return Vec::new() };
    let Ok(entries) = std::fs::read_dir(dir) else { return Vec::new() };
    let mut found: Vec<PathBuf> = entries
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.is_file() && p.file_stem().and_then(|s| s.to_str()).is_some_and(|s| route::same_name(s, &stem)))
        .collect();
    found.sort();
    found
}

fn route_file(dir: &FsPath, name: &str) -> Option<PathBuf> {
    route_files(dir, name).into_iter().next()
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
            clock: f64::NEG_INFINITY,
            odom_speed: 0.0,
            odom_at: None,
            idle_travel: 0.0,
            acquire_since: None,
            last_tick: None,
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
            view: Some(CameraView::default()),
            seen_limits: None,
            blind_margin: (0.0, 0.0),
            person_tries: Vec::new(),
            person_in_way: None,
            person_detour: None,
            person_wait: None,
            behind_at: None,
            alerts: Vec::new(),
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

    /// The folder route files are read from and recordings saved to.
    pub fn routes_dir(&self) -> &FsPath {
        &self.dir
    }

    /// The navigator's local plane (set by the first fix or route).
    pub fn frame(&self) -> Option<LocalFrame> {
        self.frame
    }

    /// Say what holds the car up for now.
    /// The route's speed: `speed N` if given, else `cruise_speed`.
    fn cruise(&self, c: &NavConfig) -> f64 {
        self.speed_override.unwrap_or(c.cruise_speed)
    }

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
        self.forget_people();
        Ok(())
    }

    /// A GPS fix (was `fix` and `vel`), measured at `measured` and arrived at `now`.
    pub fn on_fix(&mut self, f: &Fix, measured: f64, now: f64) {
        let p = LatLon::new(f.lat, f.lon);
        if !p.is_valid() || !now.is_finite() {
            return;
        }
        self.clock = self.clock.max(now);
        // Measured after it arrived, or at no time: it was measured on arrival at the
        // latest. (A fix stamped in the future put the estimator's clock ahead, and every
        // fix after it was "too old" to use until the real time caught up.)
        let measured = if measured.is_finite() { measured.min(now) } else { now };
        let frame = *self.frame.get_or_insert_with(|| LocalFrame::new(p));
        let local = frame.to_local(p);
        let verdict = self.est.gps_position(measured, local, f.accuracy);
        match verdict {
            FixVerdict::Used => self.settled += 1,
            FixVerdict::Reacquired => {
                self.settled = 1;
                log::warn!("GPS: the position estimate was off; moved to the fixes of the last {:.0} s", self.cfg.reacquire_time)
            }
            FixVerdict::Rejected => {
                self.settled = 0;
                log::info!("GPS: a fix {:.0} m (±{:.0} m) from the estimate was not used", self.est.position().map_or(f64::NAN, |q| (q.0 - local.0).hypot(q.1 - local.1)), f.accuracy)
            }
            // A fix measured seconds ago (delivered late, a cached position) is not where
            // the car is now: it neither counts as a fix nor is recorded.
            FixVerdict::TooOld => return,
        }
        self.fix = Some((p, now));
        if let Some((east, north)) = f.velocity {
            self.est.gps_velocity(measured, east, north, f.speed_accuracy, f.course_accuracy);
        }
        // Not a fix that jumped further than the car can go: multipath (10-40 m off for a
        // few seconds) was recorded as it came, and the route driven later went out to it
        // and back. (Not the estimator's verdict: a recording may be carried, without
        // odometry, and the estimator rejects such fixes until it reacquires.)
        if let Some(rec) = &mut self.recording {
            let spacing = self.cfg.record_spacing;
            let far = rec.points.last().map_or(f64::INFINITY, |&q| robocar_autonomy::geo::distance_m(q, p));
            if far >= spacing && (rec.points.is_empty() || far <= spacing.max(RECORD_MAX_SPEED * (now - rec.last_at))) {
                rec.points.push(p);
                rec.last_at = now;
            }
        }
    }

    /// The latest fix, if it is no older than `fix_timeout`.
    fn recent_fix(&self) -> Option<LatLon> {
        self.fix.filter(|(_, t)| self.clock - t <= self.cfg.fix_timeout).map(|(p, _)| p)
    }

    /// Odometry: speed (m/s) and yaw rate (rad/s, counter-clockwise).
    pub fn on_odom(&mut self, speed: f64, yaw_rate: f64, gyro: bool, slip: bool, now: f64) {
        if now.is_finite() {
            self.clock = self.clock.max(now);
        }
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

    /// A camera frame: its obstacle points, all to be gone around, and how long the model
    /// took on it (0: the model did not see it, nobody looked for people in it).
    pub fn on_frame(&mut self, points: Vec<(f64, f64)>, inference_ms: f32, now: f64) {
        self.on_obstacles(NavObstacles { around: points, ..NavObstacles::default() }, inference_ms, now);
    }

    /// A camera frame: its objects sorted by what to do about them ([`NavObstacles`]).
    pub fn on_obstacles(&mut self, obstacles: NavObstacles, inference_ms: f32, now: f64) {
        self.people.frame(inference_ms, now);
        self.points = Some(Frame { obstacles, at: now, travelled: self.travelled });
    }

    /// What the car should say since the last call (giving up going around a person).
    pub fn take_alerts(&mut self) -> Vec<String> {
        std::mem::take(&mut self.alerts)
    }

    /// Forget the people who stepped into the way (a new start, the wait over).
    fn forget_people(&mut self) {
        self.person_tries.clear();
        self.person_in_way = None;
        self.person_detour = None;
        self.person_wait = None;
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

    /// What the camera sees of the way ahead, while the governor counts the part of a
    /// turn it does not see as no room; None when it does not (`[safety] blind_turns`):
    /// then any steering up to the lock.
    pub fn set_view(&mut self, view: Option<CameraView>) {
        self.view = view;
    }

    /// The room along its circle that the camera must see for the navigator to steer that
    /// tight, m: `avoid_min_free`, at least half a metre (the governor needs that much
    /// for a crawl) and at most 3 m.
    fn seen_room(&self) -> f64 {
        let r = self.cfg.avoid_min_free;
        if r.is_nan() {
            1.0
        } else {
            r.clamp(0.5, 3.0)
        }
    }

    /// The steering limits (right, left) for driving: the lock and the learnt reach, and
    /// no tighter than leaves [`Self::seen_room`] of the circle in the camera's view. A
    /// car stopped at full lock never straightens: the governor would stop it in a corner
    /// for good, the pursuit still asking for full lock.
    fn turn_limits(&mut self) -> (f64, f64) {
        let (right, left) = self.steering_limits();
        let Some(view) = self.view else { return (right, left) };
        let c = &self.cfg;
        let key = (view, c.front_x, c.wheelbase, self.seen_room());
        let seen = match self.seen_limits {
            Some((k, limits)) if k == key => limits,
            _ => {
                let (front_x, wheelbase, room) = (key.1, key.2.max(0.05), key.3);
                // Turning more sees less: the largest angle each way that still sees
                // `room`, in steps of a seventh of a degree.
                let widest = |side: f64| {
                    let mut ok = 0.0;
                    let mut a: f64 = 0.0025;
                    while a <= 1.0 && visible_along_arc(side * a.tan() / wheelbase, &view, front_x, 10.0) >= room {
                        ok = a;
                        a += 0.0025;
                    }
                    ok
                };
                let limits = (-widest(-1.0), widest(1.0));
                self.seen_limits = Some((key, limits));
                limits
            }
        };
        let (right, left) = (right.max(seen.0), left.min(seen.1));
        ((right + self.blind_margin.0).min(0.0), (left - self.blind_margin.1).max(0.0))
    }

    /// The governor's word on the last command: whether it stopped the car because the
    /// camera does not see enough of the circle the car drives (not only slowed it, as it
    /// does on every circle at the limit). While it does, the side
    /// steered to is given up a little more each cycle (half a degree, up to
    /// `BLIND_MARGIN_MAX`); otherwise it comes back slowly (a tenth of a degree a second: the
    /// steering loop needs a while at speed to learn the trim).
    pub fn on_turn_blind(&mut self, blind: bool) {
        let driving = self.active() && self.last_cmd.0 > 0.0;
        let (r, l) = &mut self.blind_margin;
        if blind && driving {
            let side = if self.last_cmd.1 < 0.0 { r } else { l };
            *side = (*side + BLIND_MARGIN_STEP).min(BLIND_MARGIN_MAX);
        } else {
            *r = (*r - BLIND_MARGIN_STEP / 100.0).max(0.0);
            *l = (*l - BLIND_MARGIN_STEP / 100.0).max(0.0);
        }
    }

    /// The car is another one, somewhere else (the simulator turned on or off): where the
    /// last one was and which way it faced are forgotten, as at the start. Not doing so,
    /// a route started on the simulated car steered by the heading the previous one ended
    /// with (5 m off the route before the GPS course corrected it), and the real car after
    /// a simulation by the simulated car's.
    pub fn relocated(&mut self) {
        self.est.reset();
        self.fix = None;
        self.settled = 0;
        self.have_heading = false;
        self.idle_travel = 0.0;
        self.acquire_since = None;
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
                // A fix from minutes ago (lost under a bridge since) is not where the car is.
                let Some(here) = self.recent_fix() else {
                    return Err("goto needs a GPS fix".into());
                };
                let far = robocar_autonomy::geo::distance_m(here, p);
                if !(far <= self.cfg.max_route_distance) {
                    return Err(format!("goto: that is {} away (latitude and longitude swapped?)", far_away(far)));
                }
                self.set_route(Route::new(route::GOTO_ROUTE, vec![here, p]).cleaned(0.05));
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
                // A second 'record' (the button pressed twice) threw the recording away.
                if let Some(rec) = &self.recording {
                    return Err(format!("already recording '{}': 'record stop' or 'record cancel' first", rec.name));
                }
                self.recording = Some(Recording { name: name.clone(), points: Vec::new(), last_at: self.clock });
                Ok(format!("recording '{name}': drive the route (with the controller), then 'record stop'"))
            }
            NavCommand::Mark => {
                // Not the last fix from before the GPS was lost: that is somewhere else.
                let p = self.recent_fix().ok_or("no GPS fix")?;
                let rec = self.recording.as_mut().ok_or("not recording")?;
                rec.points.push(p);
                rec.last_at = self.clock;
                Ok(format!("waypoint {} marked", rec.points.len()))
            }
            NavCommand::RecordStop => {
                let rec = self.recording.take().ok_or("not recording")?;
                let r = Route::new(&rec.name, rec.points).cleaned(0.05);
                if r.waypoints.len() < 2 {
                    return Err("recording discarded: fewer than 2 waypoints (no GPS fix?)".into());
                }
                let path = self.dir.join(format!("{}.gpx", rec.name));
                // It replaces any route of that name, as an upload does: a `lap.csv` left
                // there was the one 'start lap' loaded (the first by name), not the recording.
                for old in route_files(&self.dir, &rec.name).into_iter().filter(|f| *f != path) {
                    if let Err(e) = std::fs::remove_file(&old) {
                        log::warn!("{}: {e}", old.display());
                    }
                }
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

    /// The people the car goes around (`[safety] people = "around"`), each cycle of a
    /// route: count each time one steps into the circle the car drives (the route's, of
    /// curvature `k`, or the detour's), and stop going around once they keep doing it; the
    /// wait ends once none has been in the way (the route's circle or straight ahead) for
    /// `PERSON_CLEAR`.
    fn watch_people(&mut self, people: &[(f64, f64)], k: f64, avoid_distance: f64, held: bool, now: f64) {
        let geo = self.geometry();
        let wheelbase = self.cfg.wheelbase.max(0.05);
        let driving = match self.avoid_steer {
            Some(a) if self.mode == mode::AVOIDING => a.tan() / wheelbase,
            _ => k,
        };
        let in_way = !people.is_empty() && lidar::free_along_arc(people, driving, &geo, 10.0) < avoid_distance;
        if in_way {
            if self.person_in_way.is_none_or(|t| now - t > PERSON_GONE || now < t) {
                self.person_tries.push(now);
            }
            self.person_in_way = Some(now);
            if self.mode == mode::AVOIDING {
                self.person_detour.get_or_insert(now);
            }
        }
        if self.mode != mode::AVOIDING {
            self.person_detour = None;
        }
        self.person_tries.retain(|t| (0.0..=PERSON_TRY_WINDOW).contains(&(now - t)));
        match self.person_wait {
            Some(clear_since) => {
                let room = avoid_distance + 1.0;
                let clear = people.is_empty() || (lidar::free_along_arc(people, k, &geo, 10.0) >= room && lidar::free_along_arc(people, 0.0, &geo, 10.0) >= room);
                let since = clear.then(|| clear_since.unwrap_or(now));
                if since.is_some_and(|t| now - t >= PERSON_CLEAR) {
                    log::info!("the way is clear of people again: going on");
                    self.forget_people();
                    self.mode = mode::FOLLOWING;
                } else {
                    self.person_wait = Some(since);
                }
            }
            None if !held && (self.person_tries.len() >= PERSON_TRIES || self.person_detour.is_some_and(|t| now - t >= PERSON_DETOUR_TIME)) => {
                log::warn!("{} ({} times in the way, a detour with a person in its way for {:.0} s)", PERSON_WAIT_MESSAGE, self.person_tries.len(), self.person_detour.map_or(0.0, |t| now - t));
                self.person_wait = Some(None);
                self.alerts.push(PERSON_WAIT_ALERT.to_string());
                // The detour is over: from here the route again, once the way is clear.
                self.mode = mode::WAITING;
                self.avoid_steer = None;
                self.avoid_pass = None;
                self.avoid_clear_since = None;
                self.avoid_far = false;
            }
            None => {}
        }
    }

    /// One control cycle: the command to give the governor, if any (after the last one
    /// the navigator gave, a zero).
    pub fn tick(&mut self, now: f64) -> Option<Cmd> {
        if now.is_finite() {
            self.clock = self.clock.max(now);
        }
        let dt = self.last_tick.map_or(0.0, |t| (now - t).clamp(0.0, 1.0));
        self.last_tick = Some(now).filter(|t| t.is_finite()).or(self.last_tick);
        let c = self.cfg.clone();
        let fix_ok = self.fix.is_some_and(|(_, t)| now - t <= c.fix_timeout);
        let turn = self.turn_limits();
        // Going around starts as much earlier as the tightest circle the camera sees enough
        // of is wider than the lock's: 0.5 m with the shipped settings. (At `avoid_distance`
        // a parked car half a metre into the route could no longer be got round.)
        let avoid_distance = {
            let lock = { let (r, l) = self.steering_limits(); (-r).min(l) };
            let seen = (-turn.0).min(turn.1);
            let radius = |a: f64| if a > 1e-3 { c.wheelbase.max(0.05) / a.tan() } else { 0.0 };
            c.avoid_distance + if seen > 1e-3 && lock > seen { (radius(seen) - radius(lock)).min(MAX_EARLIER) } else { 0.0 }
        };
        let pp = PursuitParams {
            wheelbase: c.wheelbase,
            lookahead_min: c.lookahead_min,
            lookahead_gain: c.lookahead_gain,
            lookahead_max: c.lookahead_max,
            max_steer: {
                let (r, l) = turn;
                (-r).min(l)
            },
            cruise_speed: self.cruise(&c),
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
            // Standing for the GPS is no time spent finding the heading: a fix lost for
            // a few seconds while the car drove straight to find it made it give up
            // "after driving straight for 15 s" when it had driven for less.
            self.acquire_since = self.acquire_since.map(|t| t + dt);
            Some((0.0, 0.0))
        } else if let Some(why) = gps_wait {
            // A position worse than the route can be followed by: stand until the GPS is
            // good again (the car drives on by itself then). The wheels stay where they
            // are: the car may still be rolling.
            self.mode = mode::NO_FIX;
            self.hold_up(&why);
            self.acquire_since = self.acquire_since.map(|t| t + dt);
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
            if self.mode == mode::NO_FIX {
                // The position is known again after a wait for the GPS. Where the car was
                // while it was not known is no measure of leaving the route: a bad stretch
                // that ends 9 m off the route (the trim turned the car while the estimate
                // did not know it) paused it "getting no nearer" while it was still turning
                // back. From here on it is the nearest since the position came back.
                self.leaving.reset();
            }
            if self.mode == mode::NO_FIX || (watched_again && self.mode == mode::WAITING) {
                self.mode = mode::FOLLOWING;
            }
            let geo = self.geometry();
            // The latest frame's obstacles, while frames come: a camera that stops would
            // otherwise leave its last ones in front of the car for good.
            let latest = self.points.as_ref().filter(|f| now - f.at < INPUT_TIMEOUT);
            let obstacles = latest.map(|f| f.obstacles.clone()).unwrap_or_default();
            let points: Vec<(f64, f64)> = obstacles.around.iter().chain(&obstacles.people).chain(&obstacles.wait).copied().collect();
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
                        let blocked = free_path < avoid_distance;
                        // The nearest thing in the way is one to wait behind, not to go
                        // around (`[safety] people` or `cones` = "obstacle").
                        // Kept while the governor holds the car short of it, and for a
                        // moment after it was last seen (the detector misses it now and
                        // then): the status does not flicker to "following".
                        let wait_first = lidar::free_along_arc(&obstacles.wait, k, &geo, 10.0) <= free_path;
                        let behind_now = blocked && self.mode != mode::AVOIDING && wait_first;
                        // (Not when something to go around is nearer now.)
                        let still_behind = (!blocked || wait_first)
                            && self.mode == mode::WAITING
                            && self.message == WAIT_BEHIND_MESSAGE
                            && (governor.is_some_and(|(s, _, _)| s == sst::STOP_OBSTACLE) || self.behind_at.is_some_and(|t| (0.0..BEHIND_HOLD).contains(&(now - t))));
                        if behind_now {
                            self.behind_at = Some(now);
                        }
                        let behind = behind_now || still_behind;
                        self.watch_people(&obstacles.people, k, avoid_distance, held, now);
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
                        // Beside something not yet passed the detour does not wait for the
                        // way back (below): standing, the car would never pass it, and the
                        // detour never end. (A detour that had gone as far as it may, and
                        // then met something new, stood there for good.)
                        if unpassed {
                            self.avoid_far = false;
                        }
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
                        } else if blocked && !held && !behind && self.person_wait.is_none() && !points.is_empty() {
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
                        } else if self.person_wait.is_some() {
                            self.mode = mode::WAITING;
                            self.hold_up(PERSON_WAIT_MESSAGE);
                            Some((0.0, self.last_cmd.1))
                        } else if behind {
                            // On towards it, slowly: the governor stops the car
                            // `stop_distance` short of it.
                            self.mode = mode::WAITING;
                            self.hold_up(WAIT_BEHIND_MESSAGE);
                            Some((c.avoid_speed.min(pc.speed), pc.steer))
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
                                let (right, left) = turn;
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
                                    Some((c.avoid_speed.min(self.cruise(&c)), s.angle))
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
        // Walking pace: 2.2 m a second (record_spacing 2 m).
        n.on_fix(&fix(32.88, -117.23), 0.0, 0.0);
        n.on_fix(&fix(32.88002, -117.23), 1.0, 1.0);
        n.on_fix(&fix(32.88004, -117.23), 2.0, 2.0);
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

    // ---------------------------------------------------------------------------------
    // Every command in every state, and inputs as they may come (TEST-NAV's matrix).
    // A car that does at once what the navigator asks, with a perfect gyroscope and
    // odometry, a fix every `period` s, and the camera's model looking.

    const HOME: LatLon = LatLon { lat: 32.8801, lon: -117.2340 };

    struct Car {
        n: Navigator,
        _dir: tempfile::TempDir,
        dir: PathBuf,
        world: LocalFrame,
        t: f64,
        x: f64,
        y: f64,
        yaw: f64,
        v: f64,
        steer: f64,
        /// Fixes: how often, whether at all, and how late.
        period: f64,
        gps: bool,
        latency: f64,
        next_fix: f64,
        frames: bool,
        governor: u8,
        /// Largest speed asked while the newest fix was older than `fix_timeout`.
        blind: f64,
        driven: f64,
        /// The fixes carry a velocity (speed and course).
        velocity: bool,
        /// The car's past poses (t, x, y, yaw, v), for late fixes.
        past: std::collections::VecDeque<(f64, f64, f64, f64, f64)>,
    }

    impl Car {
        fn new(cfg: NavConfig, routes: &[(&str, Vec<(f64, f64)>)]) -> Car {
            let dir = tempfile::tempdir().unwrap();
            let world = LocalFrame::new(HOME);
            for (name, pts) in routes {
                let text: String = pts.iter().map(|&(x, y)| world.to_global(x, y)).map(|p| format!("{:.9},{:.9}\n", p.lat, p.lon)).collect();
                std::fs::write(dir.path().join(format!("{name}.txt")), text).unwrap();
            }
            let path = dir.path().to_path_buf();
            Car {
                n: Navigator::new(cfg, path.clone()),
                _dir: dir,
                dir: path,
                world,
                t: 0.0,
                x: 0.0,
                y: 0.0,
                yaw: 0.0,
                v: 0.0,
                steer: 0.0,
                period: 1.0,
                gps: true,
                latency: 0.0,
                next_fix: 0.0,
                frames: true,
                governor: sst::CLEAR,
                blind: 0.0,
                driven: 0.0,
                velocity: true,
                past: std::collections::VecDeque::new(),
            }
        }

        fn at(mut self, x: f64, y: f64, yaw: f64) -> Car {
            (self.x, self.y, self.yaw) = (x, y, yaw);
            self
        }

        fn fix_here(&self) -> Fix {
            self.fix_of(self.t, self.x, self.y, self.yaw, self.v)
        }

        fn fix_of(&self, _t: f64, x: f64, y: f64, yaw: f64, v: f64) -> Fix {
            let p = self.world.to_global(x, y);
            let moving = v.abs() > 0.3;
            Fix {
                accuracy: 3.0,
                velocity: (moving && self.velocity).then(|| (v * yaw.cos(), v * yaw.sin())),
                speed_accuracy: 0.1,
                course_accuracy: if moving { 0.05 } else { f64::NAN },
                ..Fix::new(Instant::now(), p.lat, p.lon)
            }
        }

        fn step(&mut self) {
            const DT: f64 = 0.05;
            self.t += DT;
            let rate = self.v * self.steer.tan() / 0.33;
            self.yaw = robocar_autonomy::wrap_pi(self.yaw + rate * DT);
            self.x += self.v * self.yaw.cos() * DT;
            self.y += self.v * self.yaw.sin() * DT;
            self.driven += self.v.abs() * DT;
            let t = self.t;
            self.past.push_back((t, self.x, self.y, self.yaw, self.v));
            while self.past.front().is_some_and(|p| p.0 < t - 5.0) {
                self.past.pop_front();
            }
            self.n.on_odom(self.v, rate, true, false, t);
            if self.frames {
                self.n.on_frame(Vec::new(), 80.0, t);
            }
            self.n.on_safety(self.governor, false, t);
            if self.gps && t + 1e-9 >= self.next_fix {
                self.next_fix = t + self.period;
                // Where the car was `latency` ago.
                let &(tm, x, y, yaw, v) = self.past.iter().rev().find(|p| p.0 <= t - self.latency + 1e-9).unwrap_or(&self.past[0]);
                let f = self.fix_of(tm, x, y, yaw, v);
                self.n.on_fix(&f, tm, t);
            }
            if let Some(c) = self.n.tick(t) {
                assert!(c.speed.is_finite() && c.steer.is_finite(), "{c:?} at {t}");
                (self.v, self.steer) = (c.speed, c.steer);
            }
            let fresh = self.n.fix.is_some_and(|(_, at)| t - at <= self.n.cfg.fix_timeout);
            if !fresh {
                self.blind = self.blind.max(self.v.abs());
            }
        }

        fn run(&mut self, secs: f64) {
            let end = self.t + secs;
            while self.t < end {
                self.step();
            }
        }

        /// Run until the navigator is in `m` (and the car stands, for ARRIVED), at most `secs`.
        fn run_to(&mut self, m: u8, secs: f64) -> bool {
            let end = self.t + secs;
            while self.t < end {
                self.step();
                if self.n.mode == m && (m != mode::ARRIVED || self.v == 0.0) {
                    return true;
                }
            }
            false
        }

        fn command(&mut self, c: &str) -> Result<String, String> {
            self.n.command(c)
        }

        fn dist_to(&self, p: (f64, f64)) -> f64 {
            (self.x - p.0).hypot(self.y - p.1)
        }
    }

    fn straight() -> Vec<(f64, f64)> {
        vec![(0.0, 0.0), (30.0, 0.0)]
    }

    /// A `goto` command to the world point (x, y).
    fn goto(c: &Car, x: f64, y: f64) -> String {
        let p = c.world.to_global(x, y);
        format!("goto {:.8},{:.8}", p.lat, p.lon)
    }

    /// Every command in every state the navigator can be in: what it answers, and what it
    /// does next. The car is driven on for a few seconds after each: never a command that
    /// is not a number.
    #[test]
    fn every_command_in_every_state() {
        const STATES: [&str; 7] = ["idle, no route", "idle, route loaded", "following", "no fix", "waiting", "paused", "arrived"];
        fn build(state: &str) -> Car {
            let mut c = Car::new(NavConfig::default(), &[("r", straight())]);
            c.run(2.0);
            match state {
                "idle, no route" => {}
                "idle, route loaded" => {
                    c.command("load r").unwrap();
                }
                _ => {
                    c.command("start r").unwrap();
                    assert!(c.run_to(mode::FOLLOWING, 10.0));
                    c.run(5.0);
                    assert!(c.v > 0.3, "{state}: {}", c.n.message());
                }
            }
            match state {
                "no fix" => {
                    c.gps = false;
                    assert!(c.run_to(mode::NO_FIX, 5.0), "{}", c.n.message());
                    c.run(1.0);
                }
                "waiting" => {
                    c.frames = false;
                    assert!(c.run_to(mode::WAITING, 3.0), "{}", c.n.message());
                }
                "paused" => {
                    c.command("pause").unwrap();
                }
                "arrived" => assert!(c.run_to(mode::ARRIVED, 60.0), "{}", c.n.message()),
                _ => {}
            }
            c
        }
        let active = |s: &str| matches!(s, "following" | "no fix" | "waiting");
        for state in STATES {
            let has_route = state != "idle, no route";
            let has_fix = state != "no fix";
            let before = build(state).n.mode;
            let probe = build(state);
            let near = goto(&probe, 10.0, 5.0);
            let far = goto(&probe, 600.0, 0.0);
            drop(probe);
            let cases: Vec<(String, bool, Option<u8>)> = vec![
                ("start".into(), has_route, Some(if has_route { mode::FOLLOWING } else { before })),
                ("start r".into(), true, Some(mode::FOLLOWING)),
                ("start nowhere".into(), false, Some(before)),
                ("load r".into(), true, Some(if active(state) { mode::FOLLOWING } else { mode::IDLE })),
                ("load nowhere".into(), false, Some(before)),
                ("reverse".into(), has_route, Some(if has_route && active(state) { mode::FOLLOWING } else { before })),
                ("pause".into(), active(state), Some(if active(state) { mode::PAUSED } else { before })),
                ("resume".into(), state == "paused", Some(if state == "paused" { mode::FOLLOWING } else { before })),
                ("stop".into(), true, Some(mode::IDLE)),
                (near, has_fix, Some(if has_fix { mode::FOLLOWING } else { before })),
                (far, false, Some(before)),
                ("speed 2".into(), true, Some(before)),
                ("speed 0".into(), false, Some(before)),
                ("record x".into(), true, Some(before)),
                ("mark".into(), false, Some(before)),
                ("record stop".into(), false, Some(before)),
                ("record cancel".into(), false, Some(before)),
                ("calibrate compass".into(), false, Some(before)),
                ("".into(), false, Some(before)),
            ];
            for (cmd, ok, after) in cases {
                let mut c = build(state);
                let r = c.command(&cmd);
                assert_eq!(r.is_ok(), ok, "{state}: '{cmd}' -> {r:?}");
                // The answer is the status message.
                assert_eq!(c.n.message(), r.as_ref().map_or_else(|e| e.as_str(), |m| m.as_str()), "{state}: '{cmd}'");
                if let Some(m) = after {
                    assert_eq!(c.n.mode, m, "{state}: '{cmd}' -> {r:?}");
                }
                c.run(3.0);
                let st = c.n.status(c.t);
                assert!(st.route_length.is_finite() && st.distance_remaining.is_finite() && st.position_error.is_finite(), "{state}: '{cmd}': {st:?}");
                assert!(st.speed.is_finite() && st.steering.is_finite());
            }
        }
    }

    /// Recording: twice, marks, too few points, cancelling, saving over a route of the same
    /// name in another format, and while a route is driven.
    #[test]
    fn recording_in_every_way() {
        let mut c = Car::new(NavConfig::default(), &[("r", straight())]);
        std::fs::write(c.dir.join("lap.csv"), "32.0,-117.0\n32.001,-117.0\n").unwrap();
        c.run(1.5);
        assert!(c.command("record stop").is_err() && c.command("mark").is_err() && c.command("record cancel").is_err());
        assert_eq!(c.command("record").unwrap_err(), "'record' needs a route name");
        assert_eq!(c.command("record ...").unwrap_err(), "invalid route name");
        c.command("record lap").unwrap();
        // A second 'record' does not throw the first away.
        assert!(c.command("record other").unwrap_err().contains("already recording 'lap'"));
        // The first point is the next fix.
        assert_eq!(c.n.status(c.t).recorded_points, 0);
        c.run(1.1);
        assert_eq!(c.command("mark").unwrap(), "waypoint 2 marked");
        assert_eq!(c.n.status(c.t).recorded_points, 2, "the first fix, and the mark");
        // Standing: no more points (the fix does not move).
        c.run(5.0);
        assert_eq!(c.n.status(c.t).recorded_points, 2);
        // Both points at the same place: fewer than two once cleaned.
        assert!(c.command("record stop").unwrap_err().contains("fewer than 2"));
        assert!(!c.n.status(c.t).recording, "discarded");
        assert!(c.dir.join("lap.csv").exists());
        // Driving along the route, recorded every 2 m.
        c.command("record lap").unwrap();
        c.command("start r").unwrap();
        c.run(15.0);
        let n = c.n.status(c.t).recorded_points;
        assert!(n >= 3, "{n}");
        let msg = c.command("record stop").unwrap();
        assert!(msg.starts_with("saved 'lap'"), "{msg}");
        assert_eq!(c.n.status(c.t).route, "r", "the route driven stays loaded");
        assert_eq!(c.n.mode, mode::FOLLOWING);
        // The old lap.csv is gone: 'lap' is the recording now.
        assert!(!c.dir.join("lap.csv").exists() && c.dir.join("lap.gpx").exists());
        let lap = load_route(&c.dir, "lap").unwrap();
        assert_eq!(lap.waypoints.len(), n as usize);
        assert!(lap.waypoints.windows(2).all(|w| robocar_autonomy::geo::distance_m(w[0], w[1]) >= 1.99));
        // Cancelled: nothing saved.
        c.command("record gone").unwrap();
        c.run(5.0);
        assert_eq!(c.command("record cancel").unwrap(), "recording cancelled");
        assert!(route_file(&c.dir, "gone").is_none());
        // While idle, the recording saved is the route loaded.
        c.command("stop").unwrap();
        c.command("record back").unwrap();
        c.command("reverse").unwrap();
        c.command("start").unwrap();
        c.run(10.0);
        c.command("stop").unwrap();
        c.run(2.0);
        c.command("record stop").unwrap();
        assert_eq!(c.n.status(c.t).route, "back");
    }

    /// A route's name in any script, case or Unicode form names the same file: the phone's
    /// shared storage does not tell "Ünï.gpx" from "ünï.gpx", and a recording called
    /// "ünï" replaced "Ünï.csv" there but sat next to it elsewhere, which of the two
    /// 'start' loaded depending on the phone. A file that is no route (a bad line, one
    /// point) is refused with what is wrong, not driven as the rest of it.
    #[test]
    fn route_names_in_any_language_case_and_form() {
        let mut c = Car::new(NavConfig::default(), &[]);
        let nfd = "u\u{308}ni\u{308}";
        std::fs::write(c.dir.join("\u{dc}n\u{ef}.csv"), "32.0,-117.0\n32.001,-117.0\n").unwrap();
        for name in ["Ünï", "ünï", nfd] {
            assert_eq!(load_route(&c.dir, name).unwrap().name, "\u{dc}n\u{ef}", "{name:?}");
        }
        c.run(1.5);
        c.command(&format!("record {nfd}")).unwrap();
        c.run(1.1);
        c.command("mark").unwrap();
        c.x = 5.0;
        c.run(1.1);
        c.command("mark").unwrap();
        assert!(c.command("record stop").unwrap().starts_with("saved 'ünï'"));
        let files: Vec<String> = std::fs::read_dir(&c.dir).unwrap().flatten().map(|e| e.file_name().to_string_lossy().into_owned()).collect();
        assert_eq!(files, vec!["ünï.gpx".to_string()]);
        // Not a route: refused, and the message says why.
        std::fs::write(c.dir.join("bad.csv"), "32.0,-117.0\nNaN,NaN\n32.001,-117.0\n").unwrap();
        assert_eq!(c.command("start bad").unwrap_err(), "line 2: 'NaN,NaN': latitude and longitude must be numbers");
        std::fs::write(c.dir.join("one.csv"), "32.0,-117.0\n").unwrap();
        assert!(c.command("start one").unwrap_err().contains("at least 2 different points"));
        assert_eq!(c.n.mode, mode::IDLE);
    }

    /// 'mark' and 'goto' need a fix of now, not the last one from before the GPS was lost.
    #[test]
    fn a_lost_fix_is_no_position() {
        let mut c = Car::new(NavConfig::default(), &[]);
        c.run(2.0);
        c.command("record r").unwrap();
        c.gps = false;
        c.run(5.0);
        assert_eq!(c.command("mark").unwrap_err(), "no GPS fix");
        let g = goto(&c, 10.0, 0.0);
        assert_eq!(c.command(&g).unwrap_err(), "goto needs a GPS fix");
        c.gps = true;
        c.run(1.5);
        assert!(c.command("mark").is_ok());
        assert!(c.command(&g).is_ok());
    }

    /// Fixes as they may come: not numbers, at (0, 0), stamped in the future, at no time,
    /// long ago, twice, out of order, without accuracy or velocity. The car drives the
    /// route all the same, and never drives on a fix older than `fix_timeout`.
    #[test]
    fn fixes_as_they_may_come() {
        let mut c = Car::new(NavConfig::default(), &[("r", straight())]);
        c.run(2.0);
        c.command("start r").unwrap();
        let mut held: Option<(Fix, f64)> = None;
        let end = c.t + 90.0;
        let mut k = 0;
        c.gps = false;
        while c.t < end && !(c.n.mode == mode::ARRIVED && c.v == 0.0) {
            c.step();
            k += 1;
            if k % 20 != 0 {
                continue;
            }
            let t = c.t;
            let good = c.fix_here();
            let bad = [
                Fix { lat: f64::NAN, ..good },
                Fix { lon: f64::INFINITY, ..good },
                Fix { lat: 0.0, lon: 0.0, ..good },
                Fix { lat: 91.0, ..good },
                Fix { velocity: Some((f64::NAN, f64::INFINITY)), ..good },
            ];
            for b in bad {
                c.n.on_fix(&b, t, t);
            }
            match (k / 20) % 6 {
                // Stamped in the future and at no time: taken as measured on arrival.
                0 => c.n.on_fix(&good, t + 100.0, t),
                1 => c.n.on_fix(&Fix { accuracy: f64::NAN, speed_accuracy: f64::NAN, course_accuracy: f64::NAN, ..good }, f64::NAN, t),
                // Twice.
                2 => {
                    c.n.on_fix(&good, t, t);
                    c.n.on_fix(&good, t, t);
                }
                // Held back, given after the next.
                3 => held = Some((good, t)),
                4 => {
                    c.n.on_fix(&Fix { accuracy: 0.0, velocity: None, ..good }, t, t);
                    if let Some((f, at)) = held.take() {
                        c.n.on_fix(&f, at, t);
                    }
                }
                // A position from a minute ago (Android's last known location).
                _ => {
                    c.n.on_fix(&good, t - 60.0, t);
                    c.n.on_fix(&Fix { accuracy: -1.0, ..good }, t - 0.5, t);
                }
            }
        }
        assert_eq!(c.n.mode, mode::ARRIVED, "{}", c.n.message());
        assert!(c.dist_to((30.0, 0.0)) < 3.0, "{} {}", c.x, c.y);
        let (x, y) = c.n.position().unwrap();
        assert!(x.is_finite() && y.is_finite());
        // Only fixes from long ago: no position now, the car stands.
        let mut c = Car::new(NavConfig::default(), &[("r", straight())]);
        c.gps = false;
        c.command("start r").unwrap();
        for k in 0..200 {
            c.step();
            if k % 20 == 0 {
                let f = c.fix_here();
                c.n.on_fix(&f, c.t - 60.0, c.t);
            }
        }
        assert!(c.n.position().is_none() || c.n.estimator().fixes_in_a_row() <= 1, "{:?}", c.n.position());
        assert_eq!(c.driven, 0.0, "{}", c.n.message());
        // They are not "a fix" either: the status says there is none.
        assert!(!c.n.status(c.t).fix, "{:?}", c.n.status(c.t));
        assert_eq!(c.n.mode, mode::NO_FIX);
    }

    /// Recording through multipath: fixes 25 m off for three seconds are not recorded,
    /// and the recording goes on along the car's path after them. Carried (no odometry),
    /// the fixes are recorded all the same.
    #[test]
    fn multipath_is_not_recorded() {
        let mut c = Car::new(NavConfig::default(), &[("r", vec![(0.0, 0.0), (40.0, 0.0)])]);
        c.run(2.0);
        c.command("record rec").unwrap();
        c.command("start r").unwrap();
        c.gps = false;
        let mut k = 0;
        while !(c.n.mode == mode::ARRIVED && c.v == 0.0) && c.t < 90.0 {
            c.step();
            k += 1;
            if k % 20 == 0 {
                let mut f = c.fix_here();
                if (20.0..23.0).contains(&c.t) {
                    let p = c.world.to_global(c.x, c.y + 25.0);
                    (f.lat, f.lon) = (p.lat, p.lon);
                }
                c.n.on_fix(&f, c.t, c.t);
            }
        }
        assert_eq!(c.n.mode, mode::ARRIVED);
        c.command("record stop").unwrap();
        let r = load_route(&c.dir, "rec").unwrap();
        let off = r.waypoints.iter().map(|p| c.world.to_local(*p).1.abs()).fold(0.0, f64::max);
        assert!(off < 0.5, "a recorded point {off:.1} m off the path");
        assert!(r.length_m() > 30.0 && r.length_m() < 45.0, "{}", r.length_m());
        // Carried at walking pace (1.4 m a fix), the wheels still: every second fix
        // (2.8 m) is at least record_spacing from the last point.
        let mut c = Car::new(NavConfig::default(), &[]);
        c.gps = false;
        c.command("record walk").unwrap();
        for k in 0..30 {
            let p = c.world.to_global(1.4 * k as f64, 0.0);
            c.n.on_odom(0.0, 0.0, true, false, k as f64);
            c.n.on_fix(&Fix { accuracy: 3.0, ..Fix::new(Instant::now(), p.lat, p.lon) }, k as f64, k as f64);
        }
        assert_eq!(c.n.status(30.0).recorded_points, 15);
    }

    /// The steering the navigator asks for leaves `avoid_min_free` of its circle in the
    /// camera's view: about 10.6° either way with the phone's 65° (the governor stops the car
    /// from 13.1°); a wider camera, or `blind_turns` (no view), allows the lock; a camera
    /// aimed to one side allows more that way. Never more than the lock or the learnt reach.
    #[test]
    fn it_steers_no_tighter_than_the_camera_sees() {
        let mut n = Navigator::new(NavConfig::default(), std::env::temp_dir());
        let (r, l) = n.turn_limits();
        assert!((r + l).abs() < 1e-9 && (10.0..11.0).contains(&l.to_degrees()), "{r} {l}");
        assert!(visible_along_arc(l.tan() / 0.33, &CameraView::default(), 0.45, 10.0) >= 1.0);
        assert!(visible_along_arc((l + 0.01).tan() / 0.33, &CameraView::default(), 0.45, 10.0) < 1.0);
        n.set_view(Some(CameraView::new(120.0, 0.40, 0.0)));
        assert_eq!(n.turn_limits(), (-0.26, 0.26));
        n.set_view(None);
        assert_eq!(n.turn_limits(), (-0.26, 0.26));
        n.set_view(Some(CameraView::new(65.0, 0.40, 10.0)));
        let (r, l) = n.turn_limits();
        assert!(l > -r, "{r} {l}");
        n.set_view(Some(CameraView::default()));
        n.set_steering_reach(Some((-0.1, 0.3)));
        let (r, l) = n.turn_limits();
        assert!(r == -0.1 && (10.0..11.0).contains(&l.to_degrees()), "{r} {l}");
        // More room asked for, less steering; nonsense is 1 m.
        n.cfg.avoid_min_free = 2.0;
        assert!(n.turn_limits().1 < l);
        n.cfg.avoid_min_free = f64::NAN;
        assert_eq!(n.turn_limits().1, l);
    }

    /// A receiver at 10 Hz, at 1 Hz, and one whose fixes are 2.5 s late: each arrives. One
    /// with a fix every 5 s (slower than `fix_timeout`) drives in stops and starts, and only
    /// with the compass's heading: by the GPS course alone (only while it moves) it never
    /// finds one, and stops after 15 s of driving straight. None drives on a fix older than
    /// `fix_timeout`.
    #[test]
    fn receivers_fast_slow_and_late() {
        for (name, period, latency, compass) in [("10 Hz", 0.1, 0.0, false), ("1 Hz", 1.0, 0.3, false), ("0.2 Hz, compass", 5.0, 0.0, true), ("1 Hz, 2.5 s late", 1.0, 2.5, false)] {
            let mut c = Car::new(NavConfig::default(), &[("r", vec![(0.0, 0.0), (30.0, 0.0), (30.0, 20.0)])]);
            c.period = period;
            c.latency = latency;
            c.run(6.0);
            if compass {
                c.n.on_compass(c.t, 0.0, 4f64.to_radians().powi(2));
            }
            c.command("start r").unwrap();
            let arrived = c.run_to(mode::ARRIVED, 200.0);
            assert!(arrived && c.dist_to((30.0, 20.0)) < 3.0, "{name}: {} at ({:.1}, {:.1})", c.n.message(), c.x, c.y);
            assert_eq!(c.blind, 0.0, "{name}");
        }
        let mut c = Car::new(NavConfig::default(), &[("r", vec![(0.0, 0.0), (30.0, 0.0)])]);
        c.period = 5.0;
        c.run(6.0);
        c.command("start r").unwrap();
        c.run(60.0);
        assert_eq!(c.n.mode, mode::IDLE);
        assert!(c.n.message().starts_with("stopped: no heading"), "{}", c.n.message());
        assert_eq!(c.blind, 0.0);
        // 15 s of driving at acquire_speed, not 15 s of standing and driving.
        assert!((c.driven - 15.0 * 0.7).abs() < 1.5, "{:.1} m", c.driven);
    }

    /// The fix lost for 6 s while the car drives straight to find its heading: the time it
    /// stood does not count towards giving up.
    #[test]
    fn a_dropout_while_finding_the_heading() {
        let mut c = Car::new(NavConfig::default(), &[("r", vec![(0.0, 0.0), (60.0, 0.0)])]).at(0.0, 0.0, 0.3);
        // No course in the fixes at first: the heading is not found.
        c.velocity = false;
        c.run(2.0);
        c.command("start r").unwrap();
        c.run(9.0);
        assert!(c.n.message().starts_with("finding the heading"), "{}", c.n.message());
        assert!(c.driven > 3.0, "{}", c.driven);
        c.gps = false;
        c.run(12.0);
        assert_eq!(c.n.mode, mode::NO_FIX);
        c.gps = true;
        c.velocity = true;
        assert!(c.run_to(mode::ARRIVED, 120.0), "{}", c.n.message());
    }

    /// Odometry, compass, gyroscope bias, camera points, the governor's state and the
    /// steering's reach that are not numbers (or not codes): the car drives on.
    #[test]
    fn other_inputs_that_are_not_numbers() {
        let mut c = Car::new(NavConfig::default(), &[("r", straight())]);
        c.run(2.0);
        c.command("start r").unwrap();
        let (n, i) = (f64::NAN, f64::INFINITY);
        for k in 0..1500 {
            c.step();
            let t = c.t;
            if k % 10 == 0 {
                c.n.on_odom(n, 0.0, true, false, t);
                c.n.on_odom(1.0, n, true, false, t);
                c.n.on_odom(i, -i, false, true, t);
                c.n.on_odom(c.v, 0.0, true, false, n);
                c.n.on_compass(t, n, 0.01);
                c.n.on_compass(n, 0.0, 0.01);
                c.n.on_compass(t, 0.0, i);
                c.n.on_standing(t, n, 1e-6);
                c.n.on_standing(t, 0.0, i);
                c.n.on_frame(vec![(n, 0.0), (1.0, i), (n, n)], f32::NAN, t);
                c.n.on_frame(Vec::new(), 80.0, t);
                c.n.set_steering_reach(Some((n, 0.2)));
                c.n.set_steering_reach(Some((0.2, -0.2)));
                c.n.set_steering_reach(Some((-i, i)));
                c.n.on_safety(250, false, t - 1.0);
            }
            if c.n.mode == mode::ARRIVED && c.v == 0.0 {
                break;
            }
        }
        assert_eq!(c.n.mode, mode::ARRIVED, "{}", c.n.message());
        assert!(c.dist_to((30.0, 0.0)) < 3.0);
        assert_eq!(c.n.steering_limits(), (-c.n.cfg.max_steering, c.n.cfg.max_steering));
    }

    /// Where the car is at 'start': at the beginning, beside it, half way along, at the end,
    /// past the end facing away, 400 m away (driven to) and 600 m away (refused).
    #[test]
    fn starting_from_anywhere() {
        let route = vec![(0.0, 0.0), (40.0, 0.0)];
        for (name, x, y, yaw, most) in [
            ("at the start", 0.0, 0.0, 0.0, 45.0),
            ("3 m beside it", 5.0, 3.0, 0.0, 42.0),
            ("half way along", 20.0, 0.0, 0.0, 25.0),
            ("half way, facing back", 20.0, 0.5, std::f64::consts::PI, 35.0),
            ("at the end", 40.0, 0.0, 0.0, 3.0),
            ("past the end, facing away", 44.0, 0.0, 0.0, 15.0),
        ] {
            let mut c = Car::new(NavConfig::default(), &[("r", route.clone())]).at(x, y, yaw);
            c.run(2.0);
            c.command("start r").unwrap();
            assert!(c.run_to(mode::ARRIVED, 120.0), "{name}: {}", c.n.message());
            // Past the end counts as arrived within goal_tolerance + the lookahead (by
            // design: turning back for a passed end would circle it).
            let tolerance = if name.starts_with("past") { 2.0 + 2.0 + 1.0 * 0.7 + 0.1 } else { 3.0 };
            assert!(c.dist_to((40.0, 0.0)) < tolerance, "{name}: ({:.1}, {:.1})", c.x, c.y);
            assert!(c.driven < most, "{name}: drove {:.1} m", c.driven);
        }
        // 400 m away: within max_route_distance, set off towards it.
        let mut c = Car::new(NavConfig::default(), &[("r", route.clone())]).at(-400.0, 0.0, 0.0);
        c.run(2.0);
        c.command("start r").unwrap();
        c.run(10.0);
        assert_eq!(c.n.mode, mode::FOLLOWING, "{}", c.n.message());
        assert!(c.driven > 1.0);
        // 600 m away: refused, the car does not move.
        let mut c = Car::new(NavConfig::default(), &[("r", route)]).at(600.0, 0.0, 0.0);
        c.run(2.0);
        c.command("start r").unwrap();
        c.run(10.0);
        assert_eq!(c.n.mode, mode::IDLE);
        assert!(c.n.message().contains("560 m from the route"), "{}", c.n.message());
        assert_eq!(c.driven, 0.0);
    }

    /// A loop (its end at its start): a whole lap from the start, and another on 'start'
    /// after arriving. A route that is not a loop is not driven again from its end.
    #[test]
    fn loops_and_starting_again_at_the_end() {
        let square = vec![(0.0, 0.0), (15.0, 0.0), (15.0, 15.0), (0.0, 15.0), (0.0, 0.0)];
        let mut c = Car::new(NavConfig::default(), &[("sq", square), ("r", straight())]);
        c.run(2.0);
        c.command("start sq").unwrap();
        assert!(c.run_to(mode::ARRIVED, 150.0), "{}", c.n.message());
        assert!(c.driven > 50.0 && c.dist_to((0.0, 0.0)) < 3.0, "{:.1} m, ({:.1}, {:.1})", c.driven, c.x, c.y);
        let lap = c.driven;
        c.command("start").unwrap();
        assert!(c.run_to(mode::ARRIVED, 150.0));
        assert!(c.driven - lap > 50.0, "a second lap: {:.1} m", c.driven - lap);
        // Not a loop: at its end, 'start' arrives again where the car stands.
        c.command("start r").unwrap();
        assert!(c.run_to(mode::ARRIVED, 150.0));
        let there = c.driven;
        c.command("start").unwrap();
        assert!(c.run_to(mode::ARRIVED, 30.0));
        assert!(c.driven - there < 1.0, "{:.1} m", c.driven - there);
    }

    /// 'goto' a point: where the car stands (arrived at once), 499 m (accepted) and 501 m
    /// (refused) away.
    #[test]
    fn goto_near_and_far() {
        let mut c = Car::new(NavConfig::default(), &[]);
        c.run(2.0);
        let here = goto(&c, 0.0, 0.0);
        c.command(&here).unwrap();
        assert!(c.run_to(mode::ARRIVED, 20.0), "{}", c.n.message());
        assert!(c.driven < 1.0);
        let g = goto(&c, 499.0, 0.0);
        assert!(c.command(&g).is_ok());
        let g = goto(&c, 0.0, -501.0);
        assert!(c.command(&g).unwrap_err().contains("m away"));
        let g = goto(&c, 20.0, 0.0);
        c.command(&g).unwrap();
        assert!(c.run_to(mode::ARRIVED, 60.0));
        assert!(c.dist_to((20.0, 0.0)) < 3.0);
    }

    /// Without frames from the camera's model: waits with `require_people_check`, drives
    /// without it.
    #[test]
    fn the_people_check_on_and_off() {
        for check in [true, false] {
            let mut c = Car::new(NavConfig { require_people_check: check, ..Default::default() }, &[("r", straight())]);
            c.frames = false;
            c.run(2.0);
            c.command("start r").unwrap();
            c.run(20.0);
            if check {
                assert_eq!(c.n.mode, mode::WAITING);
                assert!(robocar_autonomy::watch::nobody_looking(c.n.message()), "{}", c.n.message());
                assert_eq!(c.driven, 0.0);
            } else {
                assert!(c.driven > 10.0, "{}", c.n.message());
            }
        }
    }

    /// The governor holds the car for a person: WAITING, the car creeps no faster than
    /// min_speed, and the route goes on alone once it lets go. An emergency stop pauses.
    #[test]
    fn held_by_the_governor() {
        let mut c = Car::new(NavConfig::default(), &[("r", straight())]);
        c.run(2.0);
        c.command("start r").unwrap();
        c.run(8.0);
        c.governor = sst::STOP_PERSON;
        c.run(2.0);
        assert_eq!(c.n.mode, mode::WAITING);
        assert_eq!(c.n.message(), "waiting: person in the path");
        c.governor = sst::CLEAR;
        c.run(1.0);
        assert_eq!(c.n.mode, mode::FOLLOWING);
        assert_eq!(c.n.message(), "following 'r'");
        c.governor = sst::ESTOP;
        c.run(1.0);
        assert_eq!(c.n.mode, mode::PAUSED);
        assert!(c.n.message().starts_with("emergency stop"));
        // The governor's state stops coming (its thread stalled): taken as nothing known,
        // the estop no longer counts, the route stays paused until 'resume'.
        c.governor = sst::CLEAR;
        c.run(2.0);
        assert_eq!(c.n.mode, mode::PAUSED);
        c.command("resume").unwrap();
        assert!(c.run_to(mode::ARRIVED, 60.0));
    }

    /// A route of a two days' recording (200 000 points): loaded, and each cycle quick.
    #[test]
    fn a_huge_route_is_followed_in_time() {
        let pts: Vec<(f64, f64)> = (0..200_000).map(|k| (k as f64 * 0.1, 0.0)).collect();
        let mut c = Car::new(NavConfig::default(), &[("big", pts)]);
        c.run(2.0);
        c.command("start big").unwrap();
        let t0 = std::time::Instant::now();
        c.run(30.0);
        let per_cycle = t0.elapsed().as_secs_f64() / 600.0;
        assert!(c.driven > 20.0, "{}", c.n.message());
        // 50 ms a cycle is all there is; unoptimised, a fiftieth of it. (Each cycle looked at
        // all 200 000 segments, twice: 3.7 ms, and a busy machine made it fail. Now only
        // those in the tracker's window: 0.06 ms.)
        assert!(per_cycle < 0.001, "{:.1} ms a cycle", per_cycle * 1000.0);
        let st = c.n.status(c.t);
        assert_eq!(st.waypoint_count, 200_000);
        assert!(st.waypoint_index > 100);
    }
}
