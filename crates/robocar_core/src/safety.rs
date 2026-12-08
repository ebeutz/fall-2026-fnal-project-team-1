//! The safety governor (was `robocar-safety`): command mux and collision guard, between
//! every driver and the VESC.
//!
//! Each control cycle it takes the controller's command while that is fresh, else the
//! navigator's, and passes it on with its speed limited (never its steering) so the car
//! can stop before the nearest obstacle along its steering arc; zero while a person is in
//! the path or the emergency stop is on. With nobody commanding it gives nothing, so the
//! VESC driver's own timeout stops the motor; the emergency stop holds the car (zero
//! speed, sent continuously) until it is released.
//!
//! Changes from the Pi: the obstacles are the camera's objects ([`crate::obstacles`]), not
//! the lidar scan and the stereo depth. A camera that has sent no frame for
//! `scan_timeout` is what a missing scan was: `blind_speed` (0: no driving), and the
//! status says that the camera is not running. The age of the obstacles is the age of the
//! frame they come from (capture to now, which includes the time the model took on it)
//! instead of the lidar's revolution time. Reversing is checked only against what the
//! camera sees ahead (the nose swinging out), not against anything behind the car.
//!
//! New on the phone: downhill (the slope from the barometer and the tilt, see
//! `robocar_autonomy::grade`) the braking assumed is the share of `decel` that gravity
//! leaves of `brake_capacity`, and the top speed is lowered by the square root of that
//! share, so the car keeps its stopping distance on a hill; uphill it is not counted on. In
//! the dark ([`Governor::set_light`]) the speed is limited for the camera's motion blur
//! and the reaction time is longer.
//!
//! The circles it checks are what the car really drives ([`Governor::set_steering`]): the
//! one asked for, the one the car reaches when that is beyond its lock as the steering has
//! learnt it (the servo's stops through the learnt trim and gain, so a car with a trim
//! turns tighter one way than the other), and the one the gyroscope says it is driving
//! now (a loose linkage, a slide), each checked for room.
//!
//! Turning, the camera sees less of the car's way (about 65° ahead, [`CameraView`]): from
//! about 13° of steering it sees none of the circle the car drives. Unless `blind_turns`
//! is on, the room along each circle is also no more than the part of it the camera sees
//! ([`visible_along_arc`]): what has not been looked at is not counted as free. The speed
//! then fits that room as it fits the room to an obstacle (about 1.8 m/s at 5°, 0.7 m/s at
//! 10°, stopped from 13-15°), and the status says to straighten the wheels.

use crate::config::SafetyConfig;
use crate::msgs::Cmd;
use std::f64::consts::{PI, TAU};
use robocar_autonomy::codes::safety as st;
use robocar_autonomy::lidar::{self, CarGeometry};
use robocar_autonomy::safety::{govern, Decision, PersonLatch, SafetyParams, Situation};

/// The camera counts as stopped after this long without a frame (s); also for the person
/// latch.
pub const CAMERA_QUIET: f64 = 1.0;

/// A command older than this is never followed, whatever `cmd_timeout` says, s. Twice the
/// shipped timeout: a source that has gone quiet for longer has stopped.
pub const MAX_CMD_AGE: f64 = 1.0;

/// After a stop for something in the way, the car sets off again (in the same direction)
/// only once the camera has shown this much more room than the stop needed, s and m, for
/// this long. Without it the distance noise (a few percent, independent frame to frame)
/// lifted the limit above `min_speed` for single frames: a car stopped with the stick held
/// crept towards what it had stopped for, 25 cm in three minutes towards a parked car, and
/// up to a cone until the cone was below the lens, out of the picture, and the car drove
/// over it. And for this many camera frames: with a slow camera (5 Hz) two or three frames
/// in which the detector missed the cone grew the room (`free_growth_rate`) for long
/// enough, and each such miss moved the stopped car a few centimetres on before the next
/// frame found the cone again, until the cone was below the lens.
pub const RESTART_AFTER: f64 = 0.3;
pub const RESTART_ROOM: f64 = 0.05;
pub const RESTART_FRAMES: u64 = 5;

/// The car's outline and wheelbase beyond this are a typo, not this car, m.
const MAX_OUTLINE: f64 = 5.0;

/// What the camera sees of the ground ahead: its horizontal field of view, where it sits
/// and where it looks. The governor and the navigator count only this part of the car's
/// way as looked at (see [`visible_along_arc`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CameraView {
    /// The horizontal field of view, rad.
    pub hfov: f64,
    /// The camera's position ahead of the rear axle, m (on the car's centre line).
    pub x: f64,
    /// Where it looks, rad (+ = left of straight ahead).
    pub yaw: f64,
}

impl Default for CameraView {
    /// The phone as shipped: about 65° wide (the narrower end of what phones report;
    /// `[detector] hfov_deg` is 66), 0.40 m ahead of the rear axle, looking straight ahead.
    fn default() -> Self {
        CameraView { hfov: 65f64.to_radians(), x: 0.40, yaw: 0.0 }
    }
}

impl CameraView {
    /// A view from the camera's field of view (degrees), its position ahead of the rear
    /// axle (m) and its aim (degrees, + = left). A value that is not a number, or makes no
    /// sense (a field of view of 0 or of 180° and more, an aim beyond 80°, a position
    /// further than the car's outline can be) is the shipped one, and said in the log.
    pub fn new(hfov_deg: f64, x: f64, yaw_deg: f64) -> CameraView {
        let d = CameraView::default();
        let ok = |name: &str, v: f64, good: bool, shipped: f64| {
            if good {
                v
            } else {
                log::warn!("camera {name} = {v} makes no sense: using {shipped}");
                shipped
            }
        };
        CameraView {
            hfov: ok("field of view", hfov_deg, hfov_deg > 0.0 && hfov_deg < 180.0, d.hfov.to_degrees()).to_radians(),
            x: ok("position", x, x.is_finite() && x.abs() <= MAX_OUTLINE, d.x),
            yaw: ok("aim", yaw_deg, yaw_deg.abs() <= 80.0, d.yaw.to_degrees()).to_radians(),
        }
    }
}

/// The ground nearer the lens than this is below the picture (m), straight ahead as much
/// as in a turn: those points of the car's way are not asked to be in view. (The phone
/// 0.2 m up, tilted a little down, sees the ground from about 0.3 m on; the simulated
/// detector finds nothing nearer.)
pub const CAMERA_NEAR: f64 = 0.3;

/// How much of the circle of `curvature` (1/m, + = left) the car can drive with every
/// point of it in the camera's view: the room ahead of the front bumper (`front_x`) along
/// the circle the car's centre line drives at the rear axle (the inner of its two centre
/// tracks), up to where that circle leaves the picture. Capped at `range` (returned when it
/// stays in view all the way). Points nearer the lens than [`CAMERA_NEAR`] are not asked
/// to be in view.
///
/// Only the centre line: asking for the car's whole width would allow nothing beyond
/// about 5° of steering (the inner side of the band leaves the 65° at once), and the cones
/// that are a hazard on a turn are those on the circle the car drives.
pub fn visible_along_arc(curvature: f64, view: &CameraView, front_x: f64, range: f64) -> f64 {
    let half = view.hfov / 2.0;
    let point = |s: f64| {
        let (px, py) = if curvature.abs() < 1e-9 {
            (s, 0.0)
        } else {
            let a = curvature * s;
            (a.sin() / curvature, (1.0 - a.cos()) / curvature)
        };
        (px - view.x, py)
    };
    // Below the picture, and in it.
    let near = |s: f64| {
        let (dx, dy) = point(s);
        dx.hypot(dy) < CAMERA_NEAR
    };
    let framed = |s: f64| {
        let (dx, dy) = point(s);
        let bearing = (dy.atan2(dx) - view.yaw + PI).rem_euclid(TAU) - PI;
        bearing.abs() <= half
    };
    let seen = |s: f64| near(s) || framed(s);
    // A range that is not a number is no room (it came back as NaN, which `f64::min`
    // ignores: no cap at all).
    let range = if range.is_nan() { 0.0 } else { range.max(0.0) };
    if !(half > 0.0) || !curvature.is_finite() {
        return 0.0;
    }
    // Straight ahead with the camera looking ahead: all of it, unless the lens is further
    // ahead of the bumper than `CAMERA_NEAR` (the ground between is behind it).
    if curvature.abs() < 1e-9 && view.yaw.abs() <= half && front_x > view.x - CAMERA_NEAR {
        return range;
    }
    let limit = if range.is_finite() { range } else { 50.0 };
    // The circle crosses each edge of the picture at most twice: samples 5 cm apart, then
    // the crossing between two of them to a millimetre. It also leaves the ground below
    // the lens (`CAMERA_NEAR`) once, and may do so outside the picture and come into it a
    // few centimetres on (a camera ahead of the bumper, aimed aside): between two samples
    // in view, that sliver is looked for where it leaves.
    const STEP: f64 = 0.05;
    let bisect = |mut lo: f64, mut hi: f64, inside: &dyn Fn(f64) -> bool, n: usize| {
        for _ in 0..n {
            let mid = 0.5 * (lo + hi);
            if inside(front_x + mid) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        (lo, hi)
    };
    let mut seen_to = 0.0;
    let mut i = 0;
    loop {
        let room = (i as f64 * STEP).min(limit);
        if !seen(front_x + room) {
            if i == 0 {
                return 0.0;
            }
            // Where between the last sample in view and this one it leaves the picture.
            return bisect(seen_to, room, &seen, 6).0;
        }
        if i > 0 && near(front_x + seen_to) && !near(front_x + room) {
            let (lo, hi) = bisect(seen_to, room, &near, 16);
            if !framed(front_x + hi) {
                return lo;
            }
        }
        if room >= limit {
            return range;
        }
        seen_to = room;
        i += 1;
    }
}

/// The largest radius given to an object, m. `obstacle_points` keeps its outline's points
/// 0.1 m apart up to about 16 m; a bigger circle would leave gaps the car fits through.
pub const MAX_RADIUS: f64 = 10.0;

impl SafetyConfig {
    /// These settings with every value that would take a limit away replaced by the
    /// shipped one (and said in the log). `robocar.toml` can hold anything, `nan` and `inf`
    /// included. Before this an outline that was not a number made every obstacle "beside"
    /// the car, a front of 1e9 m put every obstacle inside it, a negative `person_hold` let
    /// the car set off the moment one frame missed the person, and a `scan_timeout` or
    /// `cmd_timeout` of `inf` kept a dead camera's last frame or a dead driver's last
    /// command in force. Values the documentation gives a meaning to (0 to switch
    /// something off, a `blind_speed` above 0) stay as they are; so do values the governor
    /// already treats as a stop (a NaN `stop_distance`, an infinite `reaction_time`).
    pub fn checked(&self) -> SafetyConfig {
        let d = SafetyConfig::default();
        let mut c = self.clone();
        fn fix(name: &str, value: &mut f64, ok: impl Fn(f64) -> bool, shipped: f64) {
            if !ok(*value) {
                log::warn!("[safety] {name} = {value} makes no sense: using {shipped}");
                *value = shipped;
            }
        }
        let outline = |v: f64| v.is_finite() && v > 0.0 && v <= MAX_OUTLINE;
        let outline_or_0 = |v: f64| v == 0.0 || outline(v);
        fix("half_width", &mut c.half_width, outline, d.half_width);
        fix("margin", &mut c.margin, outline_or_0, d.margin);
        fix("front_x", &mut c.front_x, outline, d.front_x);
        fix("rear_x", &mut c.rear_x, outline_or_0, d.rear_x);
        fix("wheelbase", &mut c.wheelbase, outline, d.wheelbase);
        fix("person_stop_distance", &mut c.person_stop_distance, |v| v >= 0.0, d.person_stop_distance);
        fix("person_hold", &mut c.person_hold, |v| v >= 0.0, d.person_hold);
        fix("cmd_timeout", &mut c.cmd_timeout, |v| v >= 0.0, d.cmd_timeout);
        fix("scan_timeout", &mut c.scan_timeout, |v| !v.is_nan(), d.scan_timeout);
        // A negative delay would cancel the frame's age; a negative stop distance the
        // margin.
        fix("reaction_time", &mut c.reaction_time, |v| v >= 0.0, d.reaction_time);
        fix("night_reaction_time", &mut c.night_reaction_time, |v| v >= 0.0, d.night_reaction_time);
        fix("stop_distance", &mut c.stop_distance, |v| !(v < 0.0), d.stop_distance);
        // NaN would switch these off (0 does, on purpose).
        fix("free_growth_rate", &mut c.free_growth_rate, |v| !v.is_nan(), d.free_growth_rate);
        fix("stall_time", &mut c.stall_time, |v| !v.is_nan(), d.stall_time);
        // Not a positive number, the night's speed limit or the downhill braking is gone.
        let positive = |v: f64| v.is_finite() && v > 0.0;
        fix("blur_px", &mut c.blur_px, positive, d.blur_px);
        fix("blur_distance", &mut c.blur_distance, positive, d.blur_distance);
        fix("focal_px", &mut c.focal_px, positive, d.focal_px);
        fix("brake_capacity", &mut c.brake_capacity, positive, d.brake_capacity);
        for (name, v, shipped) in [
            ("person_radius", &mut c.person_radius, d.person_radius),
            ("vehicle_radius", &mut c.vehicle_radius, d.vehicle_radius),
            ("cone_radius", &mut c.cone_radius, d.cone_radius),
            ("other_radius", &mut c.other_radius, d.other_radius),
        ] {
            fix(name, v, |v| v >= 0.0 && v.is_finite(), shipped);
            *v = v.min(MAX_RADIUS);
        }
        // Longer than this, a source or a camera has stopped: what it said last is not
        // followed however the file puts it.
        c.cmd_timeout = c.cmd_timeout.min(MAX_CMD_AGE);
        c.scan_timeout = c.scan_timeout.min(CAMERA_QUIET);
        c
    }
}

/// What the governor is doing and why (was robocar_interfaces/SafetyStatus).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SafetyStatus {
    /// `robocar_autonomy::codes::safety`.
    pub state: u8,
    /// Who is driving: "teleop" (the controller), "web" (the website's drive page), "nav"
    /// or "".
    pub source: &'static str,
    pub requested_speed: f64,
    pub speed: f64,
    pub speed_limit: f64,
    /// m; NaN with nobody in the path.
    pub person_distance: f64,
    pub estop: bool,
    pub reason: String,
}

/// One cycle's result.
#[derive(Clone, Debug)]
pub struct SafetyOut {
    /// The command for the VESC, if any.
    pub cmd: Option<Cmd>,
    pub decision: Decision,
    pub status: SafetyStatus,
    /// Free distance along the commanded arc, as the governor saw it (None: no camera).
    pub arc: Option<f64>,
    /// How much of the arc ahead the camera sees (None: no camera, or `blind_turns`).
    pub visible: Option<f64>,
    /// The speed is limited (or the car stopped) because the camera does not see enough
    /// of the turn, not by an obstacle or a person.
    pub blind: bool,
}

/// The obstacles of the latest camera frame.
struct Frame {
    points: Vec<(f64, f64)>,
    /// When it arrived and when it was captured, s.
    arrived: f64,
    captured: f64,
}

pub struct Governor {
    pub cfg: SafetyConfig,
    teleop: Option<(Cmd, f64)>,
    nav: Option<(Cmd, f64)>,
    frame: Option<Frame>,
    /// The person in the path to stop for: the latest sighting.
    person: PersonLatch,
    /// The nearest sighting not yet released: a frame that shows only a person further
    /// away has not shown the nearer one leave (the detector misses one in ten or so).
    nearest: PersonLatch,
    detections_at: Option<f64>,
    /// When the camera's model last looked for people: a frame it saw.
    people_checked_at: Option<f64>,
    estop: bool,
    /// Last source that commanded, to send one zero when it goes quiet.
    last_source: &'static str,
    /// When a command that is not a number was last reported.
    last_bad_cmd: Option<f64>,
    /// The free distances ahead and behind used in the last cycle, and when.
    free_used: Option<(f64, f64, f64)>,
    /// Stopped for something in the way.
    stopped: Option<Stopped>,
    /// Camera frames received.
    frames: u64,
    /// The road's slope (rise over run, + uphill ahead), if known.
    grade: Option<f64>,
    /// The light's speed limit (m/s), added reaction time (s) and why.
    light: (f64, f64, String),
    /// The steering angles the car really reaches (right, left), rad, and the curvature it
    /// is driving now by the gyroscope (1/m), if known.
    reach: Option<(f64, f64)>,
    driven: Option<f64>,
    /// What the camera sees of the way ahead.
    view: CameraView,
    /// The optional lidar: its latest scan, added to the camera's obstacles while fresh,
    /// and whether one that was there is gone (`crate::lidar`).
    pub lidar: crate::lidar::LidarFeed,
}

/// Stopped for something in the way.
#[derive(Clone, Copy, Debug)]
struct Stopped {
    /// +1 forward, -1 back.
    direction: f64,
    /// The state it was stopped in.
    state: u8,
    /// Since when (time, frames received) the room would let it go, if it would.
    free_since: Option<(f64, u64)>,
}

impl Governor {
    pub fn new(cfg: SafetyConfig) -> Governor {
        let cfg = cfg.checked();
        let estop = cfg.estop_at_start;
        Governor {
            cfg,
            teleop: None,
            nav: None,
            frame: None,
            person: PersonLatch::default(),
            nearest: PersonLatch::default(),
            detections_at: None,
            people_checked_at: None,
            estop,
            last_source: "",
            last_bad_cmd: None,
            free_used: None,
            stopped: None,
            frames: 0,
            grade: None,
            reach: None,
            driven: None,
            light: (f64::INFINITY, 0.0, String::new()),
            view: CameraView::default(),
            lidar: crate::lidar::LidarFeed::default(),
        }
    }

    /// The camera's field of view, position and aim (see [`CameraView::new`]).
    pub fn set_camera(&mut self, view: CameraView) {
        self.view = view;
    }

    pub fn camera(&self) -> CameraView {
        self.view
    }

    /// The road's slope ahead (rise over run, + uphill), None when not known.
    pub fn set_grade(&mut self, grade: Option<f64>) {
        self.grade = grade.filter(|g| g.is_finite());
    }

    /// The light's speed limit (m/s; infinite: none), the reaction time to add (s), and
    /// what to say when the limit holds the car back.
    pub fn set_light(&mut self, limit: f64, extra_reaction: f64, why: &str) {
        self.light = (if limit > 0.0 { limit } else { f64::INFINITY }, extra_reaction.max(0.0), why.to_string());
    }

    /// What the steering really does: the angles it reaches either way (right negative,
    /// left positive; None: `max_steering` both ways) and the curvature the car is driving
    /// now by the gyroscope (None: not known or standing).
    pub fn set_steering(&mut self, reach: Option<(f64, f64)>, driven: Option<f64>) {
        self.reach = reach.filter(|(r, l)| r.is_finite() && l.is_finite() && *r <= 0.0 && *l >= 0.0);
        self.driven = driven.filter(|k| k.is_finite());
    }

    /// The braking the car can count on for a command of `speed` on the slope, m/s².
    pub fn braking(&self, speed: f64) -> f64 {
        self.cfg.decel * self.downhill_share(speed)
    }

    /// The share of the level ground's braking left for a command of `speed` on the slope:
    /// 1 on the level and uphill. Going downhill (forwards with the slope down ahead, or
    /// backwards with it up ahead) gravity pulls with g sin(slope) against the brakes;
    /// never less than a fifth (a slope that steep is not driven anyway).
    fn downhill_share(&self, speed: f64) -> f64 {
        let c = &self.cfg;
        match self.grade {
            Some(g) if g * speed.signum() < 0.0 && c.brake_capacity > 0.0 => {
                let sin = (g / (1.0 + g * g).sqrt()).abs();
                (1.0 - robocar_autonomy::inertial::G * sin / c.brake_capacity).max(0.2)
            }
            _ => 1.0,
        }
    }

    fn geometry(&self) -> CarGeometry {
        let c = &self.cfg;
        // The points are in the car frame already: no sensor offset.
        CarGeometry { half_width: c.half_width, margin: c.margin, lidar_x: 0.0, front_x: c.front_x, rear_x: c.rear_x }
    }

    /// The controller's command (was `cmd_vel/teleop`).
    pub fn on_teleop(&mut self, cmd: Cmd, now: f64) {
        self.teleop = Some((cmd, now));
    }

    /// The navigator's command (was `cmd_vel/nav`).
    pub fn on_nav(&mut self, cmd: Cmd, now: f64) {
        self.nav = Some((cmd, now));
    }

    /// A camera frame arrived at `now`, captured at `captured`: its obstacle points, the
    /// nearest person in the path, and whether the model saw it.
    pub fn on_frame(&mut self, points: Vec<(f64, f64)>, person: Option<f64>, people_checked: bool, captured: f64, now: f64) {
        let captured = captured.min(now);
        self.frame = Some(Frame { points, arrived: now, captured });
        self.detections_at = Some(now);
        self.frames += 1;
        // The detector sends every frame, also while its model is loading or has failed:
        // only the cone colours were looked at then. Such a frame does not show the path
        // clear of people. For the person latch it is no frame at all, so a person seen
        // before stays held, as with a camera that stopped.
        if people_checked {
            self.people_checked_at = Some(now);
            self.person.frame(person, captured);
            // A frame in which only somebody further away is found does not release the
            // nearer person for `person_hold`: it used to replace them, and a person 2.5 m
            // ahead whom the detector missed in one frame let the car set off at full speed
            // because somebody else stood 8 m away.
            self.nearest.frame(None, captured);
            let held = self.nearest.person(self.cfg.person_hold);
            if let Some(d) = person.filter(|&d| held.is_none_or(|h| d <= h)) {
                self.nearest.frame(Some(d), captured);
            }
        }
    }

    pub fn estop(&self) -> bool {
        self.estop
    }

    /// Engage (true) or release (false) the emergency stop (was `safety/estop`).
    pub fn set_estop(&mut self, on: bool, now: f64) {
        if self.estop != on {
            if on {
                log::warn!("EMERGENCY STOP engaged");
            } else {
                log::info!("emergency stop released");
                // The way out when the camera died with a person in view: whoever releases
                // the stop has looked. A camera that still runs and still sees them keeps
                // the car stopped.
                if self.person.waiting_for_camera(now, CAMERA_QUIET) {
                    log::warn!("releasing the stop for a person the camera can no longer confirm");
                    self.person.clear();
                    self.nearest.clear();
                }
                // And when the lidar went: the car drives on without it.
                self.lidar.release(now);
            }
        }
        self.estop = on;
    }

    /// One control cycle.
    pub fn tick(&mut self, now: f64) -> SafetyOut {
        let c = self.cfg.clone();
        let fresh = |t: f64, timeout: f64| now - t <= timeout;
        let geo = self.geometry();
        let range = c.max_range;

        let (mut cmd, source) = match (&self.teleop, &self.nav) {
            (Some((t, at)), _) if fresh(*at, c.cmd_timeout) => (Some(*t), "teleop"),
            (_, Some((t, at))) if fresh(*at, c.cmd_timeout) => (Some(*t), "nav"),
            _ => (None, ""),
        };
        // A speed or steering angle that is not a number (a bug upstream) is nothing to
        // follow: a NaN steering angle has no arc to check and would put the servo at one
        // end. Stop instead.
        if let Some(cm) = &mut cmd {
            if !cm.speed.is_finite() || !cm.steer.is_finite() {
                if self.last_bad_cmd.is_none_or(|t| now - t >= 2.0) {
                    log::warn!("{source} commanded speed {} and steering {}: not numbers, stopping", cm.speed, cm.steer);
                    self.last_bad_cmd = Some(now);
                }
                *cm = Cmd::default();
            }
        }

        // The camera's obstacles while its frames keep coming. Without them there is
        // nothing to judge the way by.
        let frame = self.frame.as_ref().filter(|f| fresh(f.arrived, c.scan_timeout));
        // The lidar's points with them while its scan is fresh (`crate::lidar`): it adds
        // obstacles, it never stands in for the camera.
        self.lidar.update(now);
        let lidar = frame.and(self.lidar.fresh(now));
        let merged: Option<std::borrow::Cow<[(f64, f64)]>> = frame.map(|f| match lidar {
            Some((l, _)) => f.points.iter().chain(l).copied().collect::<Vec<_>>().into(),
            None => f.points.as_slice().into(),
        });
        let points = merged.as_deref();
        // How long ago the frame (and the scan) was captured: the car has driven on since,
        // so the obstacles are nearer than the points say.
        let age = frame.map_or(0.0, |f| now - f.captured).max(lidar.map_or(0.0, |(_, captured)| now - captured));
        let steer = cmd.map(|c| c.steer).unwrap_or(0.0);
        // The circle asked for, and the one the car will drive if the servo cannot turn
        // that far: free on both, or not free.
        let [asked, reached] = lidar::curvatures(steer, c.max_steering, c.wheelbase);
        let reached = match self.reach {
            // The learnt reach either way, within the configured lock.
            Some((right, left)) => {
                let lock = if c.max_steering > 0.0 { c.max_steering } else { f64::INFINITY };
                steer.clamp(right.max(-lock), left.min(lock)).tan() / c.wheelbase.max(0.05)
            }
            None => reached,
        };
        let mut circles = vec![asked, reached];
        circles.extend(self.driven);
        let arc = points.map(|p| circles.iter().map(|&k| lidar::free_along_arc(p, k, &geo, range)).fold(range, f64::min));
        // Ahead, no more room than the camera sees of each circle (unless `blind_turns`).
        let visible = points.filter(|_| !c.blind_turns).map(|_| {
            let mut v = range;
            for (i, &k) in circles.iter().enumerate() {
                if !circles[..i].contains(&k) {
                    v = v.min(visible_along_arc(k, &self.view, c.front_x, range));
                }
            }
            v
        });
        // Backing up, the car follows the same circle the other way.
        let behind = points.map(|p| circles.iter().map(|&k| lidar::free_behind_arc(p, k, &geo, range)).fold(range, f64::min));
        // Not more room than a moment ago plus `free_growth_rate`: an object missing from
        // one frame has not gone. (New on the phone; a frame never lost what a lidar saw.)
        let (arc, behind) = match (arc, behind) {
            (Some(a), Some(b)) => {
                let (a, b) = match self.free_used {
                    Some((pa, pb, t)) if c.free_growth_rate > 0.0 => {
                        let grow = c.free_growth_rate * (now - t).max(0.0);
                        (a.min(pa + grow), b.min(pb + grow))
                    }
                    _ => (a, b),
                };
                self.free_used = Some((a, b, now));
                (Some(a), Some(b))
            }
            _ => {
                self.free_used = None;
                (None, None)
            }
        };

        // Held until the camera shows the path clear for `person_hold`: a camera that
        // stops sending frames has not seen the person leave.
        let (latest, nearest) = (self.person.person(c.person_hold), self.nearest.person(c.person_hold));
        let (person, person_age) = match (latest, nearest) {
            (Some(l), Some(n)) if n < l => (Some(n), self.nearest.age(now)),
            (None, Some(n)) => (Some(n), self.nearest.age(now)),
            _ => (latest, self.person.age(now)),
        };
        let person_unconfirmed = self.person.waiting_for_camera(now, CAMERA_QUIET);
        let situation = Situation {
            free_ahead: arc,
            free_behind: behind,
            // Seen in the path and then not at all: they can be anywhere by now.
            person_in_path: if person_unconfirmed { Some(0.0) } else { person },
            estop: self.estop,
            age,
            person_age,
        };
        let requested_now = cmd.map(|c| c.speed).unwrap_or(0.0);
        // Downhill: less braking, and a top speed that stops in the level ground's distance.
        let share = self.downhill_share(requested_now);
        let p = SafetyParams {
            stop_distance: c.stop_distance,
            decel: c.decel * share,
            reaction_time: c.reaction_time + self.light.1,
            max_speed: (c.max_speed * share.sqrt()).min(self.light.0),
            max_reverse: (c.max_reverse * share.sqrt()).min(self.light.0),
            blind_speed: c.blind_speed,
            min_speed: c.min_speed,
        };
        let requested = cmd.map(|c| c.speed).unwrap_or(0.0);
        let direction = if requested < 0.0 { -1.0 } else { 1.0 };
        // Stopped for something in the way, and asked to go on the same way: the room must
        // be RESTART_ROOM more than the stop needed, for RESTART_AFTER and RESTART_FRAMES.
        let held = self.stopped.filter(|s| s.direction == direction);
        let situation = match held {
            Some(_) => Situation {
                free_ahead: situation.free_ahead.map(|f| f - RESTART_ROOM),
                free_behind: situation.free_behind.map(|f| f - RESTART_ROOM),
                person_in_path: situation.person_in_path.map(|d| d - RESTART_ROOM),
                ..situation
            },
            None => situation,
        };
        // The part of the turn the camera does not see is no room. Not part of the room
        // that grows at `free_growth_rate` or of the restart above: it is geometry, not a
        // detection that comes and goes, and it is back the moment the wheels straighten.
        let unseen = Situation { free_ahead: situation.free_ahead.map(|f| visible.map_or(f, |v| f.min(v))), ..situation };
        let mut d = govern(requested, &unseen, &p, c.person_stop_distance);
        // Whether that is what holds the car back: with all of the turn in view it could go
        // faster.
        let blind = requested >= 0.0
            && unseen.free_ahead < situation.free_ahead
            && matches!(d.state, st::STOP_OBSTACLE | st::SLOW)
            && govern(requested, &situation, &p, c.person_stop_distance).limit > d.limit;
        if let Some(Stopped { state, free_since, .. }) = held {
            if d.limit > 0.0 && matches!(d.state, st::CLEAR | st::SLOW | st::IDLE) {
                let since = free_since.unwrap_or((now, self.frames));
                if now - since.0 < RESTART_AFTER || self.frames - since.1 < RESTART_FRAMES {
                    self.stopped = Some(Stopped { direction, state, free_since: Some(since) });
                    d = Decision { speed: 0.0, state, limit: 0.0 };
                } else {
                    self.stopped = None;
                }
            } else if let Some(s) = &mut self.stopped {
                s.free_since = None;
            }
        }
        if matches!(d.state, st::STOP_OBSTACLE | st::STOP_PERSON) && !blind && self.stopped.is_none_or(|s| s.direction != direction || s.free_since.is_none()) {
            self.stopped = Some(Stopped { direction, state: d.state, free_since: None });
        }
        // A lidar that was there and is gone: no faster than `[lidar] lost_speed`, as a
        // camera that stops is no faster than `blind_speed`.
        let lidar_lost = self.lidar.limit(now);
        let lidar_holds = match lidar_lost {
            Some(l) if d.limit > l && matches!(d.state, st::CLEAR | st::SLOW | st::IDLE | st::STOP_OBSTACLE) => {
                let floor = if c.min_speed.is_nan() { f64::INFINITY } else { c.min_speed.max(0.0) };
                let l = if l <= floor { 0.0 } else { l };
                let speed = d.speed.abs().min(l).copysign(d.speed);
                let state = match d.state {
                    st::IDLE => st::IDLE,
                    _ if l == 0.0 => st::STOP_OBSTACLE,
                    _ if speed.abs() < d.speed.abs() => st::SLOW,
                    s => s,
                };
                d = Decision { speed, state, limit: l };
                true
            }
            _ => false,
        };

        let out = match (&cmd, self.estop) {
            (Some(cm), _) => {
                self.last_source = source;
                Some(Cmd { speed: d.speed, steer: cm.steer })
            }
            (None, true) => Some(Cmd::default()),
            (None, false) if !self.last_source.is_empty() => {
                // The driver went quiet: one zero, then silence (VESC timeout).
                self.last_source = "";
                Some(Cmd::default())
            }
            (None, false) => None,
        };

        let camera_ok = self.detections_at.is_some_and(|t| fresh(t, CAMERA_QUIET));
        let people_ok = self.people_checked_at.is_some_and(|t| fresh(t, CAMERA_QUIET));
        let reason = match d.state {
            _ if lidar_holds => self.lidar.reason(d.limit),
            st::STOP_PERSON if person_unconfirmed => format!(
                "person last seen {:.1} m ahead, then the camera stopped: holding (engage and release the emergency stop to go on)",
                person.unwrap_or(f64::NAN)
            ),
            st::STOP_PERSON => match person {
                Some(p) => format!("person {p:.1} m ahead in the path"),
                // Gone from the path, held for RESTART_AFTER and RESTART_FRAMES before going
                // on: there is no distance to show (it said "person NaN m ahead").
                None => "person no longer in the path: going on once it stays clear".to_string(),
            },
            st::STOP_OBSTACLE if requested < 0.0 => format!("obstacle {:.2} m behind", behind.unwrap_or(0.0)),
            st::SLOW if requested < 0.0 => format!("obstacle {:.1} m behind: limited to {:.2} m/s", behind.unwrap_or(0.0), d.limit),
            st::STOP_OBSTACLE if blind => format!("turning blind: straighten the wheels (the camera sees {:.1} m of this turn)", visible.unwrap_or(0.0)),
            st::STOP_OBSTACLE => format!("obstacle {:.2} m ahead", arc.unwrap_or(0.0)),
            // The light's limit is what holds the car back, not the obstacle.
            st::SLOW if requested.abs() > self.light.0 + 1e-9 && (d.limit - self.light.0).abs() < 1e-6 => format!("{}: limited to {:.1} m/s", self.light.2, self.light.0),
            st::SLOW if person.is_some() => {
                format!("person {:.1} m and obstacle {:.1} m ahead: limited to {:.2} m/s", person.unwrap_or(f64::NAN), arc.unwrap_or(0.0), d.limit)
            }
            st::SLOW if blind => format!("turning: the camera sees {:.1} m of this turn: limited to {:.2} m/s", visible.unwrap_or(0.0), d.limit),
            st::SLOW => format!("obstacle {:.1} m ahead: limited to {:.2} m/s", arc.unwrap_or(0.0), d.limit),
            st::NO_SCAN if d.limit > 0.0 => format!("the camera is not running: obstacles are not seen, limited to {:.2} m/s", d.limit),
            st::NO_SCAN => "the camera is not running: obstacles are not seen, not driving".to_string(),
            st::ESTOP => "emergency stop".to_string(),
            _ if self.light.0 < c.max_speed && requested.abs() > self.light.0 + 1e-9 => format!("{}: limited to {:.1} m/s", self.light.2, self.light.0),
            _ if !camera_ok => "camera detections unavailable: people are not checked".to_string(),
            _ if !people_ok => "the camera's model is not running: only traffic cones are seen, not people or vehicles".to_string(),
            _ => String::new(),
        };
        let status = SafetyStatus {
            state: d.state,
            source,
            requested_speed: requested,
            speed: d.speed,
            speed_limit: d.limit,
            person_distance: person.unwrap_or(f64::NAN),
            estop: self.estop,
            reason,
        };
        SafetyOut { cmd: out, decision: d, status, arc, visible, blind }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gov() -> Governor {
        Governor::new(SafetyConfig::default())
    }

    #[test]
    fn downhill_brakes_earlier_and_drives_slower() {
        let mut g = Governor::new(SafetyConfig { max_speed: 3.0, ..SafetyConfig::default() });
        assert_eq!(g.braking(1.0), 1.0);
        // 10 % down ahead: gravity takes 0.98 of the 3 m/s², a third.
        g.set_grade(Some(-0.10));
        assert!((g.braking(1.0) - 0.674).abs() < 0.01, "{}", g.braking(1.0));
        // Reversing on it is uphill.
        assert_eq!(g.braking(-1.0), 1.0);
        // Uphill: not counted on.
        g.set_grade(Some(0.10));
        assert_eq!(g.braking(1.0), 1.0);
        // The top speed: 3 m/s times the root of the share, with a clear path.
        g.set_grade(Some(-0.10));
        for i in 0..=10 {
            let t = i as f64 * 0.1;
            g.on_frame(Vec::new(), None, true, t, t);
        }
        g.on_teleop(Cmd { speed: 3.0, steer: 0.0 }, 1.0);
        let o = g.tick(1.0);
        assert!((o.cmd.unwrap().speed - 3.0 * 0.674f64.sqrt()).abs() < 0.05, "{:?}", o.cmd);
    }

    /// A car that can steer only 3° left (a worn servo, as learnt) cannot turn away from
    /// something 2 m ahead however hard it is told to: the governor checks the circle it
    /// can drive, and the one the gyroscope says it drives, not only the one asked for.
    /// (With `blind_turns`: the camera sees none of the full-lock circle, which alone would
    /// stop the car; that is `the_speed_in_a_turn_is_what_the_camera_sees_of_it`.)
    #[test]
    fn the_circles_are_what_the_car_really_drives() {
        let points: Vec<(f64, f64)> = (-3..=3).map(|i| (2.0, i as f64 * 0.05)).collect();
        let speed = |reach: Option<(f64, f64)>, driven: Option<f64>| {
            let mut g = Governor::new(SafetyConfig { blind_turns: true, ..SafetyConfig::default() });
            for i in 0..=10 {
                let t = i as f64 * 0.1;
                g.on_frame(points.clone(), None, true, t, t);
            }
            g.set_steering(reach, driven);
            g.on_teleop(Cmd { speed: 2.0, steer: 0.26 }, 1.0);
            g.tick(1.0).cmd.unwrap().speed
        };
        let free = speed(None, None);
        let worn = speed(Some((-0.26, 0.05)), None);
        let sliding = speed(None, Some(0.0));
        assert!(free > 1.5, "a full-lock turn misses it: {free}");
        assert!(worn < 1.2 && sliding < 1.2, "{worn} {sliding}");
        // The steering is never changed.
        let mut g = gov();
        g.set_steering(Some((-0.26, 0.05)), None);
        g.on_frame(Vec::new(), None, true, 0.0, 0.0);
        g.on_teleop(Cmd { speed: 1.0, steer: 0.26 }, 0.0);
        assert_eq!(g.tick(0.0).cmd.unwrap().steer, 0.26);
    }

    #[test]
    fn the_light_limits_speed_and_adds_reaction_time() {
        let mut g = gov();
        for i in 0..=10 {
            let t = i as f64 * 0.1;
            g.on_frame(Vec::new(), None, true, t, t);
        }
        g.set_light(1.0, 0.3, "dark");
        g.on_teleop(Cmd { speed: 2.0, steer: 0.0 }, 1.0);
        let o = g.tick(1.0);
        assert_eq!(o.cmd.unwrap().speed, 1.0);
        assert_eq!(o.status.reason, "dark: limited to 1.0 m/s");
        // No limit again (an infinite or a zero limit is none).
        g.set_light(0.0, 0.0, "");
        g.on_teleop(Cmd { speed: 2.0, steer: 0.0 }, 1.05);
        assert_eq!(g.tick(1.05).cmd.unwrap().speed, 2.0);
    }

    #[test]
    fn a_frame_the_model_did_not_see_does_not_show_the_path_clear() {
        let mut g = gov();
        g.on_frame(Vec::new(), Some(2.0), true, 0.0, 0.0);
        // The model fails: frames keep coming at 15 Hz, with the cones only.
        for i in 1..=45 {
            let t = i as f64 / 15.0;
            g.on_frame(Vec::new(), None, false, t, t);
        }
        assert_eq!(g.person.person(1.0), Some(2.0), "nobody has looked for the person since");
        assert!(g.person.waiting_for_camera(3.0, CAMERA_QUIET));
        g.on_nav(Cmd { speed: 1.0, steer: 0.0 }, 3.0);
        let o = g.tick(3.0);
        assert_eq!((o.status.state, o.cmd.unwrap().speed), (st::STOP_PERSON, 0.0));
        assert!(o.status.reason.contains("then the camera stopped"), "{}", o.status.reason);
        // The model is back and sees the path clear for longer than person_hold (the
        // control loop ticking all the while: a car that was stopped sets off once the room
        // has been there for RESTART_AFTER).
        for i in 0..=20 {
            let t = 3.0 + i as f64 / 15.0;
            g.on_frame(Vec::new(), None, true, t, t);
            g.on_nav(Cmd { speed: 1.0, steer: 0.0 }, t);
            g.tick(t);
        }
        assert_eq!(g.person.person(1.0), None);
        g.on_nav(Cmd { speed: 1.0, steer: 0.0 }, 4.4);
        assert_eq!(g.tick(4.4).status.state, st::CLEAR);
    }

    #[test]
    fn no_camera_no_driving_and_the_status_says_why() {
        let mut g = gov();
        g.on_teleop(Cmd { speed: 1.0, steer: 0.1 }, 0.0);
        let o = g.tick(0.0);
        assert_eq!((o.status.state, o.cmd, o.status.source), (st::NO_SCAN, Some(Cmd { speed: 0.0, steer: 0.1 }), "teleop"));
        assert!(o.status.reason.contains("camera is not running"), "{}", o.status.reason);
        // Frames come: driving, with nothing in the way.
        g.on_frame(Vec::new(), None, true, 0.9, 1.0);
        g.on_teleop(Cmd { speed: 1.0, steer: 0.1 }, 1.0);
        assert_eq!(g.tick(1.0).cmd.unwrap().speed, 1.0);
        // Then they stop for longer than scan_timeout.
        g.on_teleop(Cmd { speed: 1.0, steer: 0.1 }, 1.6);
        assert_eq!(g.tick(1.6).status.state, st::NO_SCAN);
        // A cone 0.35 m ahead of the bumper in a fresh frame.
        g.on_frame(lidar::obstacle_points(1.0, 0.0, 0.2), None, true, 1.6, 1.7);
        let o = g.tick(1.7);
        assert_eq!(o.status.state, st::STOP_OBSTACLE, "{}", o.status.reason);
        // A frame without it (missed, or gone): the room grows back at free_growth_rate,
        // not at once.
        g.on_frame(Vec::new(), None, true, 1.75, 1.8);
        g.on_teleop(Cmd { speed: 1.0, steer: 0.1 }, 1.8);
        let o = g.tick(1.8);
        assert!(o.status.state != st::CLEAR && o.cmd.unwrap().speed < 0.3, "{o:?}");
        let mut t = 1.8;
        while t < 4.0 {
            t += 0.05;
            g.on_frame(Vec::new(), None, true, t - 0.05, t);
            g.on_teleop(Cmd { speed: 1.0, steer: 0.1 }, t);
            g.tick(t);
        }
        g.on_teleop(Cmd { speed: 1.0, steer: 0.1 }, 4.0);
        assert_eq!(g.tick(4.0).status.state, st::CLEAR, "{}", g.tick(4.0).status.reason);
    }

    #[test]
    fn one_zero_when_the_driver_goes_quiet_and_the_stop_holds() {
        let mut g = gov();
        g.on_frame(Vec::new(), None, true, 0.0, 0.0);
        g.on_nav(Cmd { speed: 1.0, steer: 0.0 }, 0.0);
        assert!(g.tick(0.0).cmd.is_some());
        g.on_frame(Vec::new(), None, true, 0.6, 0.6);
        assert_eq!(g.tick(0.6).cmd, Some(Cmd::default()));
        assert_eq!(g.tick(0.65).cmd, None);
        g.set_estop(true, 0.7);
        let o = g.tick(0.7);
        assert_eq!((o.cmd, o.status.state, o.status.estop), (Some(Cmd::default()), st::ESTOP, true));
        g.on_nav(Cmd { speed: f64::NAN, steer: 0.0 }, 0.75);
        g.set_estop(false, 0.75);
        assert_eq!(g.tick(0.75).cmd, Some(Cmd::default()), "NaN is a stop");
    }

    // ---------------------------------------------------------------------------------
    // The situations of the safety matrix (README, "Safety governor"), one by one.

    /// Frames from a camera that runs: every 50 ms from 0 to `until`, captured as they
    /// arrive, with these obstacle points and this person in the path.
    fn seen(g: &mut Governor, points: &[(f64, f64)], person: Option<f64>, until: f64) {
        let mut i = 0;
        while i as f64 * 0.05 <= until + 1e-9 {
            let t = i as f64 * 0.05;
            g.on_frame(points.to_vec(), person, true, t, t);
            i += 1;
        }
    }

    /// The speed the governor sends when the controller asks for `speed` and `steer` at
    /// `now` (0 when it sends nothing).
    fn sent(g: &mut Governor, speed: f64, steer: f64, now: f64) -> f64 {
        g.on_teleop(Cmd { speed, steer }, now);
        g.tick(now).cmd.map_or(0.0, |c| c.speed)
    }

    /// A cone (radius 0.2 m) whose near side is `gap` m ahead of the bumper, `y` m left.
    fn cone(gap: f64, y: f64) -> Vec<(f64, f64)> {
        lidar::obstacle_points(SafetyConfig::default().front_x + gap + 0.2, y, 0.2)
    }

    /// The emergency stop from every source the governor hears (the screen, the website,
    /// the app going to the background, the controller's B: all `set_estop(true)`; the
    /// start: `estop_at_start`) holds the car at zero in both
    /// directions, by controller and by route, with or without a camera, and sends that
    /// zero every cycle even when nobody commands. Only `set_estop(false)` lets go.
    #[test]
    fn the_emergency_stop_holds_whatever_asks_and_only_a_release_ends_it() {
        type Engage = fn(&mut Governor, f64);
        let engage: [(&str, Engage); 2] = [
            ("set_estop", |g, t| g.set_estop(true, t)),
            ("estop_at_start", |_, _| {}),
        ];
        for (how, engage) in engage {
            let mut g = Governor::new(SafetyConfig { estop_at_start: how == "estop_at_start", ..SafetyConfig::default() });
            seen(&mut g, &[], None, 1.0);
            engage(&mut g, 1.0);
            assert!(g.estop(), "{how}");
            for (i, (speed, steer)) in [(1.0, 0.0), (-1.0, 0.0), (3.0, 0.3), (f64::NAN, 0.0)].into_iter().enumerate() {
                let t = 1.0 + i as f64 * 0.05;
                g.on_frame(Vec::new(), None, true, t, t);
                g.on_nav(Cmd { speed, steer }, t);
                let o = g.tick(t);
                assert_eq!((o.cmd.map(|c| c.speed), o.status.state, o.status.estop), (Some(0.0), st::ESTOP, true), "{how}: nav {speed}");
                assert_eq!(sent(&mut g, speed, steer, t), 0.0, "{how}: controller {speed}");
            }
            // Nobody commands: the zero still goes out, every cycle (the VESC brakes).
            for t in [3.0, 3.05, 10.0] {
                g.on_frame(Vec::new(), None, true, t, t);
                assert_eq!(g.tick(t).cmd, Some(Cmd::default()), "{how} at {t}");
            }
            // Engaging again changes nothing.
            g.set_estop(true, 10.0);
            assert!(g.estop());
            assert_eq!(g.tick(10.0).status.reason, "emergency stop");
            g.set_estop(false, 10.05);
            g.on_frame(Vec::new(), None, true, 10.05, 10.05);
            assert_eq!(sent(&mut g, 1.0, 0.0, 10.05), 1.0, "{how}: released");
            assert_eq!(g.tick(10.05).status.reason, "");
        }
    }

    /// The command that is followed: the controller's while it is fresh, else the
    /// navigator's; a command older than `cmd_timeout` is none, and the one that went quiet
    /// gets exactly one zero.
    #[test]
    fn the_controller_wins_and_old_commands_are_none() {
        let mut g = gov();
        seen(&mut g, &[], None, 3.0);
        g.on_nav(Cmd { speed: 1.2, steer: 0.1 }, 1.0);
        g.on_teleop(Cmd { speed: 0.5, steer: -0.1 }, 1.0);
        let o = g.tick(1.0);
        assert_eq!((o.cmd, o.status.source), (Some(Cmd { speed: 0.5, steer: -0.1 }), "teleop"));
        // The controller's command at exactly cmd_timeout is fresh; just past it, the
        // navigator's (newer) is followed.
        g.on_nav(Cmd { speed: 1.2, steer: 0.1 }, 1.5);
        assert_eq!(g.tick(1.5).status.source, "teleop");
        g.on_nav(Cmd { speed: 1.2, steer: 0.1 }, 1.51);
        let o = g.tick(1.51);
        assert_eq!((o.cmd, o.status.source), (Some(Cmd { speed: 1.2, steer: 0.1 }), "nav"));
        // Both quiet: one zero, then nothing at all (the VESC driver's own timeout).
        assert_eq!(g.tick(2.05).cmd, Some(Cmd::default()));
        for t in [2.1, 2.5, 3.0] {
            assert_eq!(g.tick(t).cmd, None, "{t}");
        }
    }

    /// No camera frame for `scan_timeout`: `blind_speed` (0: not even by controller). A
    /// camera that delivers frames with nothing in them is a camera that sees an open road.
    /// Frames that come in bursts are fine while the gaps stay under `scan_timeout`.
    #[test]
    fn no_camera_no_driving_and_bursty_frames() {
        for (blind, want) in [(0.0, 0.0), (0.1, 0.0), (0.5, 0.5), (f64::NAN, 0.0), (-1.0, 0.0)] {
            let mut g = Governor::new(SafetyConfig { blind_speed: blind, ..SafetyConfig::default() });
            assert_eq!(sent(&mut g, 1.0, 0.0, 0.0), want, "never a frame, blind_speed {blind}");
            assert_eq!(g.tick(0.0).status.state, st::NO_SCAN);
            assert_eq!(sent(&mut g, -1.0, 0.0, 0.0), -want, "backwards, blind_speed {blind}");
            seen(&mut g, &[], None, 1.0);
            assert_eq!(sent(&mut g, 1.0, 0.0, 1.0), 1.0, "frames without objects: clear");
            assert_eq!(sent(&mut g, 1.0, 0.0, 1.5), 1.0, "0.5 s after the last frame");
            assert_eq!(sent(&mut g, 1.0, 0.0, 1.51), want, "past scan_timeout");
        }
        // Bursts: five frames at once, then 0.45 s of nothing, over and over.
        let mut g = gov();
        let mut t = 0.0;
        while t < 5.0 {
            for k in 0..5 {
                g.on_frame(Vec::new(), None, true, t - 0.2 + k as f64 * 0.04, t);
            }
            for dt in [0.0, 0.2, 0.45] {
                assert_eq!(sent(&mut g, 1.0, 0.0, t + dt), 1.0, "{t} + {dt}");
            }
            t += 0.45;
        }
    }

    /// The frame's age (capture to now: exposure, the model, the queue) is reaction time:
    /// the older the obstacles, the slower the car, never faster. A frame stamped in the
    /// future (another clock) is as old as one taken now, and one stamped NaN too.
    #[test]
    fn older_frames_mean_slower_driving() {
        let points = cone(2.0, 0.0);
        let speed_for_age = |age: f64| {
            let mut g = gov();
            g.on_frame(points.clone(), None, true, 1.0 - age, 1.0);
            g.on_teleop(Cmd { speed: 3.0, steer: 0.0 }, 1.0);
            let o = g.tick(1.0);
            (o.cmd.unwrap().speed, o.arc.unwrap())
        };
        let mut last = f64::INFINITY;
        for age in [0.0, 0.05, 0.1, 0.2, 0.3, 0.45, 1.0, 5.0, 100.0] {
            let (v, free) = speed_for_age(age);
            assert!(v <= last + 1e-12, "{age} s old: {v} after {last}");
            // From this speed the car stops 0.35 m short of the cone: the reaction time
            // and the age at the speed, then the braking. (The free distance is the
            // cone's outline, points 0.1 m apart: a few millimetres more than 2 m.)
            assert!((2.0..2.01).contains(&free), "{free}");
            let room = v * (0.5 + age) + v * v / 2.0;
            assert!(room <= free - 0.35 + 1e-9, "{age} s: {v} m/s needs {room} m");
            last = v;
        }
        assert_eq!(speed_for_age(100.0).0, 0.0);
        assert_eq!(speed_for_age(-5.0), speed_for_age(0.0), "stamped in the future");
        let fresh = speed_for_age(0.0).0;
        let mut g = gov();
        g.on_frame(points, None, true, f64::NAN, 1.0);
        assert_eq!(sent(&mut g, 3.0, 0.0, 1.0), fresh, "stamped NaN");
    }

    /// v·(reaction + age) + v²/(2·decel) = room - stop_distance, for every room and every
    /// speed asked, forward and back (reversing judged by the same points behind): the
    /// governor's speed never needs more room than there is, is the asked speed when that
    /// fits, and is zero rather than below `min_speed`.
    #[test]
    fn the_speed_always_fits_the_room() {
        let c = SafetyConfig { max_speed: 3.0, ..SafetyConfig::default() };
        for k in 0..=120 {
            let gap = k as f64 * 0.05;
            for ask in [0.1, 0.3, 0.6, 1.0, 1.5, 2.0, 2.5, 3.0, 5.0] {
                let mut g = Governor::new(c.clone());
                seen(&mut g, &cone(gap, 0.0), None, 1.0);
                g.on_teleop(Cmd { speed: ask, steer: 0.0 }, 1.0);
                let o = g.tick(1.0);
                let v = o.cmd.unwrap().speed;
                // The outline's points are up to 0.1 m apart: the nearest is a few
                // millimetres behind the cone's edge.
                let free = o.arc.unwrap();
                assert!(free >= gap && free < gap + 0.01, "gap {gap}: {free}");
                let room = free - c.stop_distance;
                let fits = |v: f64| v == 0.0 || v * c.reaction_time + v * v / (2.0 * c.decel) <= room + 1e-9;
                assert!(v >= 0.0 && v <= ask.min(c.max_speed) && fits(v), "gap {gap}, ask {ask}: {v}");
                // Never cut to a speed the motor does not turn at (a gentle stick that is
                // within the limit passes as it is).
                assert!(v == 0.0 || v > c.min_speed || v == ask, "gap {gap}, ask {ask}: {v} is below min_speed");
                // What fits is passed on, unless the room allows no more than min_speed:
                // then it is a stop, however little is asked (the VESC would brake).
                let floor = stopping(room, c.decel, c.reaction_time) <= c.min_speed;
                if fits(ask.min(c.max_speed)) && !floor {
                    assert_eq!(v, ask.min(c.max_speed), "gap {gap}: {ask} fits");
                }
                if floor {
                    assert_eq!((v, o.status.state), (0.0, st::STOP_OBSTACLE), "gap {gap}: {ask}");
                }
                // The same cone behind the car, reversing.
                let mut g = Governor::new(c.clone());
                let behind: Vec<(f64, f64)> = cone(gap, 0.0).into_iter().map(|(x, y)| (-(x - c.front_x) - c.rear_x, y)).collect();
                seen(&mut g, &behind, None, 1.0);
                let v = sent(&mut g, -ask, 0.0, 1.0);
                assert!(v <= 0.0 && -v <= ask.min(c.max_reverse) && fits(-v), "behind {gap}, ask {ask}: {v}");
            }
        }
    }

    /// Objects of each class at every distance sideways: the car slows for those whose
    /// outline (the class's radius around where the camera puts them) reaches into the band
    /// it sweeps (half the car's width plus `margin`), and drives past the others.
    #[test]
    fn each_class_blocks_the_band_its_radius_reaches() {
        use crate::msgs::{Detection, Detections};
        use crate::obstacles::{points, Radii};
        let c = SafetyConfig { max_speed: 3.0, ..SafetyConfig::default() };
        let radii = Radii::from(&c);
        let band = c.half_width + c.margin;
        for class in ["person", "car", "truck", "bicycle", "traffic cone", "dog", "stop sign", ""] {
            let r = radii.of(class);
            for k in 0..=60 {
                let y = k as f64 * 0.05;
                for side in [1.0, -1.0] {
                    let d = Detections {
                        stamp: std::time::Instant::now(),
                        width: 640,
                        height: 480,
                        inference_ms: 50.0,
                        objects: vec![Detection { class_name: class.into(), score: 0.9, x1: 0.0, y1: 0.0, x2: 1.0, y2: 1.0, distance: 4.0, bearing: 0.0, x: 4.0, y: (side * y) as f32, in_path: false, distance_sigma: f32::NAN, range_method: Default::default(), ground_distance: f32::NAN }],
                    };
                    let mut g = Governor::new(c.clone());
                    seen(&mut g, &points(&d, &radii), None, 1.0);
                    let o = {
                        g.on_teleop(Cmd { speed: 3.0, steer: 0.0 }, 1.0);
                        g.tick(1.0)
                    };
                    // Into the band by more than the outline's sagitta (a few millimetres
                    // between two of its points 0.1 m apart), or clear of it.
                    let reaches = y - r < band - 0.01;
                    let clear = y - r > band + 0.01;
                    let free = o.arc.unwrap();
                    if reaches {
                        assert!(free < 4.0 - c.front_x + 1e-9, "{class} {y} m aside: {free} m free");
                        assert!(o.cmd.unwrap().speed < 3.0, "{class} {y} m aside");
                    } else if clear {
                        assert_eq!(free, c.max_range, "{class} {y} m aside: {free} m free");
                    }
                }
            }
        }
    }

    /// A person in the path: slowed for from afar, stopped `person_stop_distance` from
    /// them, held until the camera has shown the path clear for `person_hold`, then free.
    /// A person beside the path (not in it) is an obstacle and nothing more.
    #[test]
    fn a_person_in_the_path_latches_and_one_beside_it_does_not() {
        let c = SafetyConfig::default();
        let mut g = gov();
        let person = |d: f64| lidar::obstacle_points(d + 0.4, 0.0, c.person_radius);
        seen(&mut g, &person(2.5), Some(2.5), 1.0);
        let o = {
            g.on_teleop(Cmd { speed: 1.0, steer: 0.0 }, 1.0);
            g.tick(1.0)
        };
        assert_eq!((o.cmd.unwrap().speed, o.status.state), (0.0, st::STOP_PERSON));
        assert_eq!(o.status.person_distance, 2.5);
        // They step out of the path: frames without them, the car waits person_hold.
        let mut t = 1.0;
        while t < 1.0 + c.person_hold - 0.05 {
            t += 0.05;
            g.on_frame(Vec::new(), None, true, t, t);
            assert_eq!(sent(&mut g, 1.0, 0.0, t), 0.0, "{t}: {}", g.tick(t).status.reason);
        }
        // Past the hold the room grows back at free_growth_rate: driving again within it.
        while t < 1.0 + c.person_hold + 1.0 {
            t += 0.05;
            g.on_frame(Vec::new(), None, true, t, t);
            sent(&mut g, 1.0, 0.0, t);
        }
        assert_eq!(sent(&mut g, 1.0, 0.0, t), 1.0);
        // Beside the path: their outline 0.5 m from the car's side, not in the path.
        let mut g = gov();
        let beside = lidar::obstacle_points(2.9, 0.15 + 0.5 + c.person_radius, c.person_radius);
        seen(&mut g, &beside, None, 1.0);
        assert_eq!(sent(&mut g, 2.0, 0.0, 1.0), 2.0);
        // Turning towards them (the circle through them is 0.07 rad), slower.
        assert!(sent(&mut g, 2.0, 0.07, 1.05) < 2.0);
    }

    /// The detector misses people now and then (one frame in ten). Two people in the path,
    /// one 2.5 m away and one 8 m: a frame in which only the far one was found must not let
    /// the car go towards the near one, whom nobody has seen leave.
    #[test]
    fn a_far_person_does_not_cancel_the_hold_on_a_near_one() {
        let c = SafetyConfig::default();
        let near = lidar::obstacle_points(2.5 + 0.4, 0.0, c.person_radius);
        let far = lidar::obstacle_points(8.0 + 0.4, 0.0, c.person_radius);
        let both: Vec<(f64, f64)> = near.iter().chain(far.iter()).copied().collect();
        let mut g = gov();
        seen(&mut g, &both, Some(2.5), 1.0);
        assert_eq!(sent(&mut g, 1.0, 0.0, 1.0), 0.0);
        // One frame without the near person.
        g.on_frame(far.clone(), Some(8.0), true, 1.05, 1.05);
        let o = {
            g.on_teleop(Cmd { speed: 1.0, steer: 0.0 }, 1.05);
            g.tick(1.05)
        };
        assert_eq!((o.cmd.unwrap().speed, o.status.state), (0.0, st::STOP_PERSON), "{}", o.status.reason);
        // And after person_hold without them, the far one is what counts: slowed for, not
        // stopped for.
        let mut t = 1.05;
        while t < 4.0 {
            t += 0.05;
            g.on_frame(far.clone(), Some(8.0), true, t, t);
            sent(&mut g, 1.0, 0.0, t);
        }
        let o = g.tick(t);
        assert_eq!(o.status.person_distance, 8.0);
        assert!(sent(&mut g, 1.0, 0.0, t) > 0.9, "{}", o.status.reason);
    }

    /// Something appears suddenly close in front (a child from between parked cars): the
    /// very next cycle sends zero. The room grows back no faster than `free_growth_rate`.
    #[test]
    fn a_sudden_object_close_ahead_stops_the_next_cycle() {
        for gap in [0.0, 0.1, 0.3, 0.5, 0.8] {
            for ask in [0.5, 1.0, 2.5, 3.0] {
                let mut g = Governor::new(SafetyConfig { max_speed: 3.0, ..SafetyConfig::default() });
                seen(&mut g, &[], None, 1.0);
                assert_eq!(sent(&mut g, ask, 0.0, 1.0), ask);
                g.on_frame(cone(gap, 0.0), None, true, 1.02, 1.05);
                g.on_teleop(Cmd { speed: ask, steer: 0.0 }, 1.05);
                let o = g.tick(1.05);
                let v = o.cmd.unwrap().speed;
                let room = o.arc.unwrap() - 0.35;
                assert!(v == 0.0 || v * (0.5 + 0.03) + v * v / 2.0 <= room + 1e-9, "{gap} m, {ask} m/s: {v}");
                // Less room than the reaction time at min_speed needs: a stop.
                if gap <= 0.45 {
                    assert_eq!(v, 0.0, "{gap} m, {ask} m/s");
                }
            }
        }
    }

    /// The camera reports nothing beyond `max_range` as room: an object at 9.9 m and one at
    /// 30 m (or none) give the same speed when the road is open, and the speed with no
    /// objects is what `max_range` of room allows.
    #[test]
    fn room_beyond_max_range_is_max_range() {
        for max_range in [10.0, 4.0, 2.0] {
            let c = SafetyConfig { max_range, max_speed: 3.0, ..SafetyConfig::default() };
            let speed = |points: Vec<(f64, f64)>| {
                let mut g = Governor::new(c.clone());
                seen(&mut g, &points, None, 1.0);
                sent(&mut g, 3.0, 0.0, 1.0)
            };
            let open = speed(Vec::new());
            let want = stopping(max_range - c.stop_distance, c.decel, c.reaction_time).min(c.max_speed);
            assert!((open - want).abs() < 1e-9, "{max_range}: {open} {want}");
            assert_eq!(speed(cone(30.0, 0.0)), open);
            assert_eq!(speed(cone(max_range + 0.01, 0.0)), open);
            assert!(speed(cone(max_range - 0.5, 0.0)) <= open);
        }
    }

    fn stopping(room: f64, decel: f64, reaction: f64) -> f64 {
        robocar_autonomy::safety::stopping_speed(room, decel, reaction)
    }

    /// Reversing: never faster than `max_reverse`, not limited by what is ahead (not even
    /// a person: the car moves away), limited by the camera only for the nose swinging out,
    /// and not at all without frames when `blind_speed` is 0.
    #[test]
    fn reversing_limits() {
        let c = SafetyConfig::default();
        let mut g = gov();
        seen(&mut g, &cone(0.4, 0.0), Some(1.0), 1.0);
        assert_eq!(sent(&mut g, -3.0, 0.0, 1.0), -c.max_reverse);
        assert_eq!(sent(&mut g, -0.5, 0.0, 1.0), -0.5);
        assert_eq!(sent(&mut g, 0.5, 0.0, 1.0), 0.0, "forwards into them");
        // Full lock backwards with a cone just beside the nose: the nose swings into it.
        let mut g = gov();
        seen(&mut g, &lidar::obstacle_points(0.4, -0.45, 0.2), None, 1.0);
        assert_eq!(sent(&mut g, -0.8, 0.0, 1.0), -0.8, "straight back, the cone stays beside");
        assert!(sent(&mut g, -0.8, 0.26, 1.05) > -0.8, "the nose swings right into it");
    }

    /// The governor never steers: the steering angle passes as asked, whatever happens to
    /// the speed (it is not a number only when the command is broken, and then nothing is
    /// followed).
    #[test]
    fn the_steering_is_never_changed() {
        for steer in [-1.0, -0.4, -0.26, -0.01, 0.0, 0.01, 0.26, 0.4, 1.0] {
            for points in [Vec::new(), cone(0.2, 0.0), cone(1.0, 0.3)] {
                for estop in [false, true] {
                    let mut g = gov();
                    seen(&mut g, &points, None, 1.0);
                    g.set_estop(estop, 1.0);
                    g.on_teleop(Cmd { speed: 1.0, steer }, 1.0);
                    assert_eq!(g.tick(1.0).cmd.unwrap().steer, steer);
                }
            }
        }
    }

    /// Clocks: ticks at the same instant, a tick before the last frame or command (another
    /// thread stamped it a moment later), time running backwards. Nothing panics, nothing
    /// becomes faster than the room allows, and a frame from "the future" is not taken as
    /// lasting longer.
    #[test]
    fn clock_edge_cases() {
        let mut g = gov();
        seen(&mut g, &cone(1.0, 0.0), None, 1.0);
        let v = sent(&mut g, 3.0, 0.0, 1.0);
        for t in [1.0, 1.0, 0.99, 0.5, 1.0] {
            let w = sent(&mut g, 3.0, 0.0, t);
            assert!(w <= v + 1e-12, "{t}: {w} > {v}");
        }
        // A frame stamped after the tick that reads it.
        g.on_frame(Vec::new(), None, true, 1.2, 1.2);
        let w = sent(&mut g, 3.0, 0.0, 1.1);
        assert!(w <= v + 2.0 * 0.1 + 1e-9 || w <= stopping(1.0 - 0.35 + 0.2, 1.0, 0.5) + 1e-9, "{w}");
        // A command stamped after the tick: fresh. Then nothing for a long time.
        g.on_nav(Cmd { speed: 0.5, steer: 0.0 }, 1.3);
        assert!(g.tick(1.25).cmd.is_some());
        assert_eq!(g.tick(100.0).cmd, Some(Cmd::default()));
        assert_eq!(g.tick(100.0).cmd, None);
    }

    type Set = fn(&mut SafetyConfig, f64);

    /// Every number in `[safety]`, to be set to anything.
    pub(crate) const FIELDS: [(&str, Set); 29] = [
        ("half_width", |c, v| c.half_width = v),
        ("margin", |c, v| c.margin = v),
        ("front_x", |c, v| c.front_x = v),
        ("rear_x", |c, v| c.rear_x = v),
        ("wheelbase", |c, v| c.wheelbase = v),
        ("max_steering", |c, v| c.max_steering = v),
        ("stop_distance", |c, v| c.stop_distance = v),
        ("decel", |c, v| c.decel = v),
        ("reaction_time", |c, v| c.reaction_time = v),
        ("max_speed", |c, v| c.max_speed = v),
        ("max_reverse", |c, v| c.max_reverse = v),
        ("blind_speed", |c, v| c.blind_speed = v),
        ("min_speed", |c, v| c.min_speed = v),
        ("person_stop_distance", |c, v| c.person_stop_distance = v),
        ("person_hold", |c, v| c.person_hold = v),
        ("scan_timeout", |c, v| c.scan_timeout = v),
        ("cmd_timeout", |c, v| c.cmd_timeout = v),
        ("max_range", |c, v| c.max_range = v),
        ("free_growth_rate", |c, v| c.free_growth_rate = v),
        ("person_radius", |c, v| c.person_radius = v),
        ("vehicle_radius", |c, v| c.vehicle_radius = v),
        ("cone_radius", |c, v| c.cone_radius = v),
        ("other_radius", |c, v| c.other_radius = v),
        ("stall_time", |c, v| c.stall_time = v),
        ("blur_px", |c, v| c.blur_px = v),
        ("blur_distance", |c, v| c.blur_distance = v),
        ("focal_px", |c, v| c.focal_px = v),
        ("night_reaction_time", |c, v| c.night_reaction_time = v),
        ("brake_capacity", |c, v| c.brake_capacity = v),
    ];

    /// What a settings file can hold that is no sensible number (TOML has `nan` and `inf`).
    pub(crate) const NONSENSE: [f64; 7] = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1.0, 0.0, 1e9, -1e9];

    /// `robocar.toml` can say anything. Whatever one `[safety]` number is set to, the
    /// governor still: holds the emergency stop; stops for a cone at the bumper (straight,
    /// turning, and backing up onto one behind); stops for a person a metre ahead and holds
    /// a person for the shipped `person_hold` after they leave; does not drive without
    /// camera frames; ignores a command 2 s old; never drives faster than the car could
    /// stop in the room there is with all the braking it has and the frame's age as its only
    /// delay; and passes the steering unchanged, with a finite speed no larger than asked.
    /// The only exceptions are values that are a documented choice: `blind_speed` above 0
    /// (driving blind on purpose), `person_hold` and `person_stop_distance` of 0.
    #[test]
    fn no_nonsense_setting_removes_a_limit() {
        let d = SafetyConfig::default();
        let at_bumper = cone(0.02, 0.0);
        let behind: Vec<(f64, f64)> = at_bumper.iter().map(|&(x, y)| (-(x - d.front_x) - d.rear_x, y)).collect();
        let person = |at: f64| lidar::obstacle_points(at + 0.4, 0.0, d.person_radius);
        for (name, set) in FIELDS {
            for v in NONSENSE {
                let mut cfg = SafetyConfig::default();
                set(&mut cfg, v);
                let what = format!("{name} = {v}");
                let new = || Governor::new(cfg.clone());
                // The emergency stop.
                let mut g = new();
                seen(&mut g, &[], None, 1.0);
                g.set_estop(true, 1.0);
                assert_eq!(sent(&mut g, 1.0, 0.0, 1.0), 0.0, "{what}: emergency stop");
                // A cone at the bumper.
                for steer in [0.0, 0.1, -0.1] {
                    let mut g = new();
                    seen(&mut g, &at_bumper, None, 1.0);
                    assert_eq!(sent(&mut g, 1.0, steer, 1.0), 0.0, "{what}: a cone at the bumper, steering {steer}");
                    let mut g = new();
                    seen(&mut g, &behind, None, 1.0);
                    assert_eq!(sent(&mut g, -1.0, steer, 1.0), 0.0, "{what}: a cone at the rear bumper, steering {steer}");
                }
                // A person a metre ahead, and one held after leaving.
                if !(name == "person_stop_distance" && v == 0.0) {
                    let mut g = new();
                    seen(&mut g, &person(1.0), Some(1.0), 1.0);
                    assert_eq!(sent(&mut g, 1.0, 0.0, 1.0), 0.0, "{what}: a person 1 m ahead");
                    let mut g = new();
                    seen(&mut g, &person(2.5), Some(2.5), 1.0);
                    let mut t = 1.0;
                    while t < 1.0 + 0.9 * d.person_hold {
                        t += 0.05;
                        g.on_frame(Vec::new(), None, true, t, t);
                        if !(name == "person_hold" && v == 0.0) {
                            assert_eq!(sent(&mut g, 1.0, 0.0, t), 0.0, "{what}: a person who left {:.2} s ago", t - 1.0);
                        }
                    }
                }
                // No camera.
                let mut g = new();
                seen(&mut g, &[], None, 1.0);
                let blind = sent(&mut g, 1.0, 0.0, 3.0);
                if !(name == "blind_speed" && v > 0.0) {
                    assert_eq!(blind, 0.0, "{what}: no frame for 2 s");
                }
                // A command 2 s old.
                let mut g = new();
                seen(&mut g, &[], None, 3.0);
                g.on_nav(Cmd { speed: 1.0, steer: 0.0 }, 1.0);
                assert!(g.tick(3.0).cmd.is_none_or(|c| c.speed == 0.0), "{what}: a command 2 s old");
                // The physics: a cone 1 m ahead, in a frame 0.3 s old.
                for ask in [0.5, 1.0, 2.0, 3.0, 10.0] {
                    for steer in [0.0, 0.05] {
                        let mut g = new();
                        g.on_frame(cone(1.0, 0.0), None, true, 0.7, 1.0);
                        g.on_teleop(Cmd { speed: ask, steer }, 1.0);
                        let o = g.tick(1.0);
                        let c = o.cmd.unwrap();
                        assert!(c.speed.is_finite() && c.speed >= 0.0 && c.speed <= ask, "{what}: {ask} m/s asked, {} sent", c.speed);
                        assert_eq!(c.steer, steer, "{what}");
                        let needs = c.speed * 0.3 + c.speed * c.speed / (2.0 * d.brake_capacity);
                        assert!(needs <= 1.0, "{what}: {ask} m/s asked, {} sent, which needs {needs} m to stop", c.speed);
                    }
                }
            }
        }
    }

    /// Stopped for a cone, the stick held: frames whose distance is a few centimetres
    /// longer (noise) do not move the car; only room that stays for RESTART_AFTER does. The
    /// same for a person. Backing away needs no wait.
    #[test]
    fn a_stopped_car_does_not_creep_on_noise() {
        let mut g = gov();
        seen(&mut g, &cone(0.4, 0.0), None, 1.0);
        assert_eq!(sent(&mut g, 1.0, 0.0, 1.0), 0.0);
        // Noise: every other frame 10 cm further, for ten seconds.
        let mut t: f64 = 1.0;
        while t < 11.0 {
            t += 0.05;
            let gap = if ((t * 20.0).round() as i64) % 2 == 0 { 0.5 } else { 0.4 };
            g.on_frame(cone(gap, 0.0), None, true, t, t);
            assert_eq!(sent(&mut g, 1.0, 0.0, t), 0.0, "{t}");
        }
        // Backing away: at once.
        assert!(sent(&mut g, -0.5, 0.0, t) < 0.0);
        // The cone is taken away: the room grows (at free_growth_rate) and the car goes on
        // once it has had room for RESTART_AFTER.
        let mut first = None;
        while t < 14.0 {
            t += 0.05;
            g.on_frame(Vec::new(), None, true, t, t);
            if sent(&mut g, 1.0, 0.0, t) > 0.0 && first.is_none() {
                first = Some(t);
            }
        }
        let first = first.expect("never set off");
        assert!(first > 11.0 + RESTART_AFTER && first < 12.0, "{first}");
        // A person: the same.
        let c = SafetyConfig::default();
        let mut g = gov();
        let person = |d: f64| lidar::obstacle_points(d + 0.4, 0.0, c.person_radius);
        seen(&mut g, &person(3.6), Some(3.0), 1.0);
        assert_eq!(sent(&mut g, 1.0, 0.0, 1.0), 0.0);
        let mut t: f64 = 1.0;
        while t < 5.0 {
            t += 0.05;
            let d = if ((t * 20.0).round() as i64) % 3 == 0 { 3.2 } else { 3.0 };
            g.on_frame(person(d), Some(d), true, t, t);
            assert_eq!(sent(&mut g, 1.0, 0.0, t), 0.0, "{t}");
        }
    }
    /// A slow camera (5 Hz), stopped at a cone with the stick held: three frames in a row in
    /// which the detector missed the cone (the room grows 0.4 m a frame) do not move the car;
    /// RESTART_FRAMES empty frames do, at 5 Hz after a second.
    #[test]
    fn missed_frames_of_a_slow_camera_do_not_restart_a_stopped_car() {
        let mut g = gov();
        seen(&mut g, &cone(0.3, 0.0), None, 1.0);
        assert_eq!(sent(&mut g, 1.0, 0.0, 1.0), 0.0);
        let mut first = None;
        for k in 1..=20u32 {
            let frame = 1.0 + 0.2 * k as f64;
            // Misses in frames 3 to 5; from frame 10 on the cone is gone.
            let found = !(3..=5).contains(&k) && k < 10;
            g.on_frame(if found { cone(0.3, 0.0) } else { Vec::new() }, None, true, frame, frame);
            for i in 0..4 {
                let t = frame + 0.05 * i as f64;
                if sent(&mut g, 1.0, 0.0, t) > 0.0 && first.is_none() {
                    first = Some(k);
                }
            }
        }
        let first = first.expect("never set off once the cone was gone");
        assert!(first >= 10 + RESTART_FRAMES as u32 - 1, "set off at frame {first}");
    }
}

#[cfg(test)]
mod turning_blind {
    //! The part of a turn the camera does not see is no room (`blind_turns` off, shipped).
    use super::*;
    use crate::config::Config;

    /// Frames from a camera that runs, every 50 ms up to 1 s, each 0.2 s old when it
    /// arrives (the simulated camera's latency and frame interval), with these points.
    fn seen(g: &mut Governor, points: &[(f64, f64)]) {
        for i in 0..=20 {
            let t = i as f64 * 0.05;
            g.on_frame(points.to_vec(), None, true, t - 0.2, t);
        }
    }

    /// What the governor makes of the controller asking `speed` at `deg` of steering at 1 s.
    fn ask(g: &mut Governor, speed: f64, deg: f64) -> SafetyOut {
        g.on_teleop(Cmd { speed, steer: deg.to_radians() }, 1.0);
        g.tick(1.0)
    }

    fn speed_at(cfg: SafetyConfig, view: CameraView, deg: f64) -> SafetyOut {
        let mut g = Governor::new(cfg);
        g.set_camera(view);
        seen(&mut g, &[]);
        ask(&mut g, 3.0, deg)
    }

    /// The table the team agreed to (README, "Safety governor"): about 1.8 m/s at 5° of
    /// steering, 0.7 m/s at 10°, stopped from 13.1° (the speed reaches `min_speed`; the
    /// camera's 65° see none of the path from 13.3°), the same turning either way, slower
    /// the more the wheels are turned; and straight ahead nothing changes. The status says
    /// why. The steering is never changed.
    #[test]
    fn the_speed_in_a_turn_is_what_the_camera_sees_of_it() {
        let c = SafetyConfig { max_speed: 3.0, ..SafetyConfig::default() };
        let view = CameraView::default();
        let mut last = f64::INFINITY;
        for tenth in 0..=250 {
            let deg = tenth as f64 * 0.1;
            let left = speed_at(c.clone(), view, deg);
            let right = speed_at(c.clone(), view, -deg);
            let (vl, vr) = (left.cmd.unwrap().speed, right.cmd.unwrap().speed);
            assert!((vl - vr).abs() < 1e-9, "{deg}°: {vl} left, {vr} right");
            assert!(vl <= last + 1e-9, "{deg}°: {vl} after {last}");
            assert_eq!(left.cmd.unwrap().steer, deg.to_radians());
            last = vl;
            // The room is the part of the circle in view: the speed fits it as it fits the
            // room to an obstacle (0.2 s of frame age on top of the reaction time).
            let room = left.visible.unwrap();
            let fits = robocar_autonomy::safety::stopping_speed(room - c.stop_distance, c.decel, c.reaction_time + 0.2);
            assert!(vl <= fits + 1e-9, "{deg}°: {vl} for {room} m");
            if tenth % 10 == 0 {
                println!("{deg:4.1}°: the camera sees {room:5.2} m of the circle, {vl:.2} m/s: \"{}\"", left.status.reason);
            }
        }
        let at = |deg: f64| speed_at(c.clone(), view, deg);
        assert_eq!(at(0.0).cmd.unwrap().speed, 3.0);
        assert_eq!(at(0.0).visible, Some(c.max_range));
        let five = at(5.0);
        assert!((3.2..3.6).contains(&five.visible.unwrap()), "{five:?}");
        assert!((1.65..2.0).contains(&five.cmd.unwrap().speed), "{five:?}");
        assert_eq!(five.status.state, st::SLOW);
        assert!(five.blind && five.status.reason.starts_with("turning: the camera sees 3.4 m of this turn: limited to"), "{}", five.status.reason);
        let ten = at(10.0);
        assert!((1.0..1.3).contains(&ten.visible.unwrap()), "{ten:?}");
        assert!((0.6..0.85).contains(&ten.cmd.unwrap().speed), "{ten:?}");
        for deg in [14.0, 15.0, 18.0, 23.0, 45.0, -14.0, -15.0, -18.0] {
            let o = at(deg);
            assert_eq!((o.cmd.unwrap().speed, o.status.state), (0.0, st::STOP_OBSTACLE), "{deg}°");
            assert!(o.blind && o.status.reason.starts_with("turning blind: straighten the wheels"), "{deg}°: {}", o.status.reason);
        }
    }

    /// The angle is the one the car will have: a stick asking for little while the
    /// gyroscope says the car is turning hard (a slide, a loose linkage) is limited for the
    /// circle driven; one asking for more than the servo reaches, for what it reaches.
    #[test]
    fn the_angle_is_the_one_the_car_really_has() {
        let mut g = gov_seen();
        g.set_steering(None, Some(20f64.to_radians().tan() / 0.33));
        assert_eq!(ask(&mut g, 2.0, 2.0).cmd.unwrap().speed, 0.0, "driving a 20° circle");
        // Asked 40°, the servo reaches 9° that way: the limit of 9°, not of 40°.
        let mut g = gov_seen();
        g.set_steering(Some((-0.26, 9f64.to_radians())), None);
        let v = ask(&mut g, 3.0, 40.0).cmd.unwrap().speed;
        let nine = speed_at(SafetyConfig::default(), CameraView::default(), 9.0).cmd.unwrap().speed;
        // The circle asked for (40°) is checked too: none of it in view.
        assert_eq!(v, 0.0);
        assert!(nine > 0.8);
    }

    fn gov_seen() -> Governor {
        let mut g = Governor::new(SafetyConfig::default());
        seen(&mut g, &[]);
        g
    }

    /// Another camera, or one mounted otherwise: a wider picture sees more of the turn (at
    /// 90° the car still drives at 15°), a narrower one less; a camera aimed to the left
    /// sees more of a left turn than of a right one. Changing it changes the limit at once.
    #[test]
    fn another_camera_sees_another_part_of_the_turn() {
        let c = SafetyConfig { max_speed: 3.0, ..SafetyConfig::default() };
        let v = |view: CameraView, deg: f64| speed_at(c.clone(), view, deg).cmd.unwrap().speed;
        let normal = CameraView::default();
        let wide = CameraView::new(90.0, 0.40, 0.0);
        let narrow = CameraView::new(40.0, 0.40, 0.0);
        for deg in [3.0, 5.0, 8.0, 10.0, 12.0] {
            assert!(v(wide, deg) > v(normal, deg) && v(normal, deg) > v(narrow, deg) || v(narrow, deg) == 0.0, "{deg}°: {} {} {}", v(wide, deg), v(normal, deg), v(narrow, deg));
        }
        assert!(v(wide, 15.0) > 0.5, "{}", v(wide, 15.0));
        assert_eq!(v(narrow, 10.0), 0.0, "{}", v(narrow, 8.0));
        let aimed_left = CameraView::new(65.0, 0.40, 10.0);
        assert!(v(aimed_left, 10.0) > v(aimed_left, -10.0), "{} {}", v(aimed_left, 10.0), v(aimed_left, -10.0));
        // Set on a running governor: the next cycle.
        let mut g = gov_seen();
        assert_eq!(ask(&mut g, 2.0, 15.0).cmd.unwrap().speed, 0.0);
        g.set_camera(wide);
        assert!(ask(&mut g, 2.0, 15.0).cmd.unwrap().speed > 0.5);
        assert_eq!(g.camera(), wide);
        // Further back on the car the camera looks along the circle from behind and sees
        // more of it; further forward, less.
        assert!(v(CameraView::new(65.0, 0.0, 0.0), 10.0) > v(normal, 10.0));
        assert!(v(CameraView::new(65.0, 0.45, 0.0), 10.0) < v(normal, 10.0));
    }

    /// Full lock by hand, the stick held: the car stands and says to straighten the
    /// wheels; it is not "stopped for an obstacle", so it goes in the very cycle the
    /// steering is reduced (no wait for the room to stay clear), and stops again at full
    /// lock. Reversing at full lock is not limited by it (the camera sees nothing behind
    /// either way, as before).
    #[test]
    fn full_lock_stops_and_straightening_goes_at_once() {
        let mut g = gov_seen();
        let o = ask(&mut g, 1.0, 23.0);
        assert_eq!((o.cmd.unwrap().speed, o.cmd.unwrap().steer), (0.0, 23f64.to_radians()));
        assert_eq!(o.status.reason, "turning blind: straighten the wheels (the camera sees 0.2 m of this turn)");
        assert!(g.stopped.is_none());
        let mut t = 1.0;
        for (deg, moving) in [(23.0, false), (8.0, true), (8.0, true), (-23.0, false), (-3.0, true), (15.0, false), (0.0, true)] {
            t += 0.05;
            g.on_frame(Vec::new(), None, true, t - 0.2, t);
            g.on_teleop(Cmd { speed: 1.0, steer: f64::to_radians(deg) }, t);
            let v = g.tick(t).cmd.unwrap().speed;
            assert_eq!(v > 0.0, moving, "{deg}° at {t}: {v}");
        }
        // Backing up at full lock: max_reverse, as before.
        assert_eq!(ask(&mut g, -0.8, 23.0).cmd.unwrap().speed, -0.8);
    }

    /// Something on the circle nearer than the part the camera sees: the obstacle is what
    /// limits, and the status says so; the turn's limit and the obstacle's never add up to
    /// more than either allows.
    #[test]
    fn an_obstacle_nearer_than_the_turn_seen_is_what_limits() {
        let c = SafetyConfig::default();
        let deg: f64 = 5.0;
        let k = deg.to_radians().tan() / c.wheelbase;
        // A cone on the circle, its near side about 1.2 m ahead of the bumper.
        let a = (c.front_x + 1.2 + 0.2) * k;
        let cone = lidar::obstacle_points(a.sin() / k, (1.0 - a.cos()) / k, 0.2);
        let speed = |blind_turns: bool| {
            let mut g = Governor::new(SafetyConfig { blind_turns, ..c.clone() });
            seen(&mut g, &cone);
            ask(&mut g, 3.0, deg)
        };
        let (on, off) = (speed(false), speed(true));
        assert!(on.arc.unwrap() < on.visible.unwrap() && on.arc.unwrap() < 1.3, "{on:?}");
        assert_eq!(on.cmd.unwrap().speed, off.cmd.unwrap().speed);
        assert!(!on.blind && on.status.reason.starts_with("obstacle"), "{}", on.status.reason);
        // The cone further round than the camera sees: the turn limits.
        let a = (c.front_x + 5.0) * k;
        let far = lidar::obstacle_points(a.sin() / k, (1.0 - a.cos()) / k, 0.2);
        let mut g = Governor::new(c.clone());
        seen(&mut g, &far);
        let o = ask(&mut g, 3.0, deg);
        assert!(o.blind && o.visible.unwrap() < o.arc.unwrap(), "{o:?}");
        let fits = robocar_autonomy::safety::stopping_speed(o.visible.unwrap() - c.stop_distance, c.decel, c.reaction_time + 0.2);
        assert!(o.cmd.unwrap().speed <= fits + 1e-9);
    }

    /// `blind_turns = true` is the governor as it was: full speed on a full-lock circle the
    /// camera does not see, limited only by what it does see.
    #[test]
    fn blind_turns_on_restores_the_old_behaviour() {
        let c = SafetyConfig { blind_turns: true, max_speed: 3.0, ..SafetyConfig::default() };
        for deg in [0.0, 5.0, 10.0, 15.0, 23.0, -15.0] {
            let o = speed_at(c.clone(), CameraView::default(), deg);
            assert_eq!((o.cmd.unwrap().speed, o.visible, o.blind), (3.0, None, false), "{deg}°");
        }
        let mut g = Governor::new(c.clone());
        seen(&mut g, &[]);
        assert_eq!(ask(&mut g, 1.0, 23.0).status.reason, "");
        let (cfg, errors) = Config::from_toml_tables("[safety]\nblind_turns = true\n");
        assert!(errors.is_empty() && cfg.safety.blind_turns);
        assert!(!Config::from_toml("").unwrap().safety.blind_turns, "shipped off");
    }

    /// Nonsense for the setting is an error naming it, and `[safety]` runs on its defaults
    /// (`blind_turns` off: the unseen part of a turn is no room). Nonsense for the camera's
    /// view is the shipped view (said in the log): never a view that sees all of a turn.
    #[test]
    fn nonsense_for_the_turn_settings() {
        for bad in ["1", "0", "\"yes\"", "\"false\"", "nan", "inf", "[true]", "{ on = true }"] {
            let text = format!("[safety]\ndecel = 1.5\nblind_turns = {bad}\n");
            let (cfg, errors) = Config::from_toml_tables(&text);
            assert!(errors.len() == 1 && errors[0].contains("blind_turns"), "{bad}: {errors:?}");
            assert!(!cfg.safety.blind_turns && cfg.safety.decel == SafetyConfig::default().decel, "{bad}");
        }
        let d = CameraView::default();
        for v in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1.0, 0.0, 180.0, 1e9, -1e9] {
            assert_eq!(CameraView::new(v, 0.40, 0.0).hfov, d.hfov, "field of view {v}");
            if !(v.is_finite() && v.abs() <= MAX_OUTLINE) {
                assert_eq!(CameraView::new(65.0, v, 0.0).x, d.x, "position {v}");
            }
            if !(v.abs() <= 80.0) {
                assert_eq!(CameraView::new(65.0, 0.40, v).yaw, d.yaw, "aim {v}");
            }
            // (A camera 1 m behind the rear axle is a camera there: it sees the start of a
            // tight circle from behind.)
            let views = [CameraView::new(v, 0.40, 0.0), CameraView::new(65.0, v, 0.0), CameraView::new(65.0, 0.40, v)];
            for view in views.into_iter().filter(|w| w.x >= 0.0) {
                let o = speed_at(SafetyConfig::default(), view, 23.0);
                assert_eq!(o.cmd.unwrap().speed, 0.0, "{view:?} at full lock");
                let straight = speed_at(SafetyConfig::default(), view, 0.0).cmd.unwrap().speed;
                assert!(straight.is_finite() && straight <= SafetyConfig::default().max_speed, "{view:?}");
            }
        }
        // A curvature or range that is not a number: no room, or the range as it is.
        assert_eq!(visible_along_arc(f64::NAN, &d, 0.45, 10.0), 0.0);
        assert_eq!(visible_along_arc(0.0, &d, 0.45, 10.0), 10.0);
        assert!(visible_along_arc(0.5, &d, 0.45, f64::INFINITY) < 2.0);
        assert!(visible_along_arc(0.5, &CameraView { hfov: f64::NAN, ..d }, 0.45, 10.0) == 0.0);
    }
}

/// `[safety] people` and `cones` (`crate::obstacles::sort`), as the governor sees them: the
/// car driven by hand at one object, on simulated time, frames at 20 Hz.
#[cfg(test)]
mod modes {
    use super::*;
    use crate::config::{ConeMode, PeopleMode};
    use crate::msgs::{Detection, Detections};
    use crate::obstacles::{sort, Radii, Sorted};

    /// A frame with one object of `class` at (x, y) in the car frame, in the path.
    fn frame(class: &str, x: f64, y: f64) -> Detections {
        let (x, y) = (x as f32, y as f32);
        let o = Detection { class_name: class.into(), score: 0.9, x1: 0.0, y1: 0.0, x2: 1.0, y2: 1.0, distance: x.hypot(y), bearing: y.atan2(x), x, y, in_path: true, distance_sigma: f32::NAN, range_method: Default::default(), ground_distance: f32::NAN };
        Detections { stamp: std::time::Instant::now(), width: 640, height: 480, inference_ms: 50.0, objects: vec![o] }
    }

    fn sorted(class: &str, x: f64, y: f64, people: PeopleMode, cones: ConeMode) -> Sorted {
        sort(&frame(class, x, y), &Radii::from(&SafetyConfig::default()), people, cones, 0.3)
    }

    /// What happened driving at the object.
    struct Run {
        /// The gap between the front bumper and the object's disc (along the circle) where
        /// the car came to stand, or below 0: it drove into it.
        gap: f64,
        /// The speed with the object `person_stop_distance` (3 m) away.
        speed_at_3m: f64,
        stop_person: bool,
    }

    /// Asked for `ask` m/s at steering `steer` by hand, with the object's centre `along` m
    /// along the circle the rear axle drives; the car does what the governor sends.
    fn drive_at(class: &str, along: f64, ask: f64, steer: f64, people: PeopleMode, cones: ConeMode) -> Run {
        let c = SafetyConfig { people, cones, ..SafetyConfig::default() };
        let r = Radii::from(&c).of(class);
        let k = steer.tan() / c.wheelbase;
        // The circle is the same everywhere along itself: the object `d` m further on is at
        // this point in the car frame.
        let at = |d: f64| if k.abs() < 1e-9 { (d, 0.0) } else { ((k * d).sin() / k, (1.0 - (k * d).cos()) / k) };
        let mut g = Governor::new(c.clone());
        let mut s = 0.0;
        let (mut speed_at_3m, mut stop_person) = (f64::NAN, false);
        for i in 0..1200 {
            let t = i as f64 * 0.05;
            let (x, y) = at(along - s);
            let d = sorted(class, x, y, people, cones);
            g.on_frame(d.points, d.person, true, t, t);
            g.on_teleop(Cmd { speed: ask, steer }, t);
            let o = g.tick(t);
            stop_person |= o.status.state == st::STOP_PERSON;
            let v = o.cmd.map_or(0.0, |c| c.speed);
            let gap = along - s - c.front_x - r;
            if gap <= c.person_stop_distance && speed_at_3m.is_nan() {
                speed_at_3m = v;
            }
            s += v * 0.05;
            if along - s - c.front_x - r < 0.0 || (v == 0.0 && t > 2.0) {
                break;
            }
        }
        Run { gap: along - s - c.front_x - r, speed_at_3m, stop_person }
    }

    /// "stop" (shipped): the person in the path stops the car 3 m short, as always.
    #[test]
    fn people_stop_is_as_before() {
        let r = drive_at("person", 10.0, 1.2, 0.0, PeopleMode::Stop, ConeMode::Around);
        assert!(r.stop_person, "a stop for the person");
        // `person_stop_distance` is to where the camera puts the person: 3 m less the
        // bumper's 0.45 m ahead of the rear axle and the person's radius.
        assert!(r.gap > 2.0, "stood {:.2} m from them", r.gap);
        let s = sorted("person", 4.0, 0.0, PeopleMode::Stop, ConeMode::Around);
        assert_eq!(s.person, Some(4.0));
        assert!(!s.around.is_empty() && s.people.is_empty() && s.wait.is_empty(), "the navigator goes around them, as before");
    }

    /// "obstacle" and "around": no stop at 3 m, at cruise there, and stood about
    /// `stop_distance` short of the person: straight, and on a circle.
    #[test]
    fn people_as_an_obstacle_brake_before_contact_only() {
        let c = SafetyConfig::default();
        for mode in [PeopleMode::Obstacle, PeopleMode::Around] {
            for (steer, along) in [(0.0, 10.0), (0.03, 8.0), (-0.03, 8.0)] {
                let r = drive_at("person", along, 1.2, steer, mode, ConeMode::Around);
                let case = format!("{mode:?}, steering {steer}");
                assert!(!r.stop_person, "{case}: stopped for the person");
                assert!(r.speed_at_3m >= 1.0, "{case}: {:.2} m/s 3 m from the person", r.speed_at_3m);
                assert!(r.gap > 0.5 * c.stop_distance && r.gap < c.stop_distance + 0.25, "{case}: stood {:.2} m from them", r.gap);
            }
        }
        // The navigator: waits behind them ("obstacle"), or goes around a wider disc.
        let o = sorted("person", 4.0, 0.0, PeopleMode::Obstacle, ConeMode::Around);
        assert!(o.person.is_none() && o.around.is_empty() && o.people.is_empty() && !o.wait.is_empty());
        let a = sorted("person", 4.0, 0.0, PeopleMode::Around, ConeMode::Around);
        assert!(a.person.is_none() && a.around.is_empty() && a.wait.is_empty());
        let widest = |p: &[(f64, f64)]| p.iter().map(|q| (q.0 - 4.0).hypot(q.1)).fold(0.0, f64::max);
        assert!((widest(&a.people) - (c.person_radius + 0.3)).abs() < 1e-6 && (widest(&a.points) - c.person_radius).abs() < 1e-6);
    }

    /// "ignore": nothing slows the car for a person, nothing goes around them.
    #[test]
    fn people_ignored_are_not_braked_for() {
        for steer in [0.0, 0.03] {
            let r = drive_at("person", 8.0, 1.2, steer, PeopleMode::Ignore, ConeMode::Around);
            assert!(!r.stop_person && r.gap < 0.0 && r.speed_at_3m == 1.2, "steering {steer}: stood {:.2} m away", r.gap);
        }
        assert_eq!(sorted("person", 4.0, 0.0, PeopleMode::Ignore, ConeMode::Around), Sorted::default());
        // Other classes are as they were.
        assert!(drive_at("car", 10.0, 1.2, 0.0, PeopleMode::Ignore, ConeMode::Ignore).gap > 0.0);
        assert!(drive_at("dog", 10.0, 1.2, 0.0, PeopleMode::Ignore, ConeMode::Ignore).gap > 0.0);
    }

    /// Cones: braked for "around" (driven around on a route) and "obstacle" (waited
    /// behind), and not at all "ignore" (nor driven around).
    #[test]
    fn cones_by_mode() {
        let c = SafetyConfig::default();
        for mode in [ConeMode::Around, ConeMode::Obstacle] {
            let r = drive_at("traffic cone", 10.0, 1.2, 0.0, PeopleMode::Stop, mode);
            assert!(r.gap > 0.5 * c.stop_distance && r.gap < c.stop_distance + 0.25, "{mode:?}: stood {:.2} m away", r.gap);
        }
        let a = sorted("traffic cone", 4.0, 0.0, PeopleMode::Stop, ConeMode::Around);
        assert!(!a.around.is_empty() && a.wait.is_empty());
        let o = sorted("traffic cone", 4.0, 0.0, PeopleMode::Stop, ConeMode::Obstacle);
        assert!(o.around.is_empty() && !o.wait.is_empty());
        for class in ["traffic cone", "cone"] {
            let r = drive_at(class, 8.0, 1.2, 0.0, PeopleMode::Stop, ConeMode::Ignore);
            assert!(r.gap < 0.0 && r.speed_at_3m == 1.2, "{class}: stood {:.2} m away", r.gap);
            assert_eq!(sorted(class, 4.0, 0.0, PeopleMode::Stop, ConeMode::Ignore), Sorted::default(), "{class}: no braking, no detour");
        }
        // A person is still stopped for with cones ignored.
        assert!(drive_at("person", 10.0, 1.2, 0.0, PeopleMode::Stop, ConeMode::Ignore).stop_person);
    }
}
