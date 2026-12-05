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
//! and the reaction time is longer. An emergency stop can carry its reason (an impact).
//!
//! The circles it checks are what the car really drives ([`Governor::set_steering`]): the
//! one asked for, the one the car reaches when that is beyond its lock as the steering has
//! learnt it (the servo's stops through the learnt trim and gain, so a car with a trim
//! turns tighter one way than the other), and the one the gyroscope says it is driving
//! now (a loose linkage, a slide), each checked for room.

use crate::config::SafetyConfig;
use crate::msgs::Cmd;
use robocar_autonomy::codes::safety as st;
use robocar_autonomy::lidar::{self, CarGeometry};
use robocar_autonomy::safety::{govern, Decision, PersonLatch, SafetyParams, Situation};

/// The camera counts as stopped after this long without a frame (s); also for the person
/// latch.
pub const CAMERA_QUIET: f64 = 1.0;

/// What the governor is doing and why (was robocar_interfaces/SafetyStatus).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SafetyStatus {
    /// `robocar_autonomy::codes::safety`.
    pub state: u8,
    /// Who is driving: "teleop", "nav" or "".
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
    /// The person in the path to stop for.
    person: PersonLatch,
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
    /// The road's slope (rise over run, + uphill ahead), if known.
    grade: Option<f64>,
    /// The light's speed limit (m/s), added reaction time (s) and why.
    light: (f64, f64, String),
    /// Why the emergency stop is on, if it was not a person's choice.
    estop_why: String,
    /// The steering angles the car really reaches (right, left), rad, and the curvature it
    /// is driving now by the gyroscope (1/m), if known.
    reach: Option<(f64, f64)>,
    driven: Option<f64>,
}

impl Governor {
    pub fn new(cfg: SafetyConfig) -> Governor {
        let estop = cfg.estop_at_start;
        Governor {
            cfg,
            teleop: None,
            nav: None,
            frame: None,
            person: PersonLatch::default(),
            detections_at: None,
            people_checked_at: None,
            estop,
            last_source: "",
            last_bad_cmd: None,
            free_used: None,
            grade: None,
            reach: None,
            driven: None,
            light: (f64::INFINITY, 0.0, String::new()),
            estop_why: String::new(),
        }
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

    /// Engage the emergency stop for a reason the car found itself (an impact).
    pub fn estop_because(&mut self, why: &str, now: f64) {
        self.set_estop(true, now);
        self.estop_why = why.to_string();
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
        // The detector sends every frame, also while its model is loading or has failed:
        // only the cone colours were looked at then. Such a frame does not show the path
        // clear of people. For the person latch it is no frame at all, so a person seen
        // before stays held, as with a camera that stopped.
        if people_checked {
            self.people_checked_at = Some(now);
            self.person.frame(person, captured);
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
                }
            }
        }
        self.estop = on;
        if !on {
            self.estop_why.clear();
        }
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
        let points = frame.map(|f| f.points.as_slice());
        // How long ago the frame was captured: the car has driven on since, so the
        // obstacles are nearer than the points say.
        let age = frame.map_or(0.0, |f| now - f.captured);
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
        let person = self.person.person(c.person_hold);
        let person_unconfirmed = self.person.waiting_for_camera(now, CAMERA_QUIET);
        let situation = Situation {
            free_ahead: arc,
            free_behind: behind,
            // Seen in the path and then not at all: they can be anywhere by now.
            person_in_path: if person_unconfirmed { Some(0.0) } else { person },
            estop: self.estop,
            age,
            person_age: self.person.age(now),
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
        let d = govern(requested, &situation, &p, c.person_stop_distance);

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
            st::STOP_PERSON if person_unconfirmed => format!(
                "person last seen {:.1} m ahead, then the camera stopped: holding (engage and release the emergency stop to go on)",
                person.unwrap_or(f64::NAN)
            ),
            st::STOP_PERSON => format!("person {:.1} m ahead in the path", person.unwrap_or(f64::NAN)),
            st::STOP_OBSTACLE if requested < 0.0 => format!("obstacle {:.2} m behind", behind.unwrap_or(0.0)),
            st::SLOW if requested < 0.0 => format!("obstacle {:.1} m behind: limited to {:.2} m/s", behind.unwrap_or(0.0), d.limit),
            st::STOP_OBSTACLE => format!("obstacle {:.2} m ahead", arc.unwrap_or(0.0)),
            // The light's limit is what holds the car back, not the obstacle.
            st::SLOW if requested.abs() > self.light.0 + 1e-9 && (d.limit - self.light.0).abs() < 1e-6 => format!("{}: limited to {:.1} m/s", self.light.2, self.light.0),
            st::SLOW if person.is_some() => {
                format!("person {:.1} m and obstacle {:.1} m ahead: limited to {:.2} m/s", person.unwrap_or(f64::NAN), arc.unwrap_or(0.0), d.limit)
            }
            st::SLOW => format!("obstacle {:.1} m ahead: limited to {:.2} m/s", arc.unwrap_or(0.0), d.limit),
            st::NO_SCAN if d.limit > 0.0 => format!("the camera is not running: obstacles are not seen, limited to {:.2} m/s", d.limit),
            st::NO_SCAN => "the camera is not running: obstacles are not seen, not driving".to_string(),
            st::ESTOP if !self.estop_why.is_empty() => format!("emergency stop: {}", self.estop_why),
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
        SafetyOut { cmd: out, decision: d, status, arc }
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
        let mut g = gov();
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
    #[test]
    fn the_circles_are_what_the_car_really_drives() {
        let points: Vec<(f64, f64)> = (-3..=3).map(|i| (2.0, i as f64 * 0.05)).collect();
        let speed = |reach: Option<(f64, f64)>, driven: Option<f64>| {
            let mut g = gov();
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
        // An impact's emergency stop says why.
        g.estop_because("impact at 1.2 m/s", 1.1);
        g.on_teleop(Cmd { speed: 2.0, steer: 0.0 }, 1.1);
        let o = g.tick(1.1);
        assert_eq!((o.status.state, o.cmd.unwrap().speed), (st::ESTOP, 0.0));
        assert_eq!(o.status.reason, "emergency stop: impact at 1.2 m/s");
        g.set_estop(false, 1.2);
        g.on_teleop(Cmd { speed: 2.0, steer: 0.0 }, 1.2);
        assert_eq!(g.tick(1.2).status.reason, "");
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
        // The model is back and sees the path clear for longer than person_hold.
        for i in 0..=20 {
            let t = 3.0 + i as f64 / 15.0;
            g.on_frame(Vec::new(), None, true, t, t);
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
}
