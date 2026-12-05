//! Following the track's yellow centre line: everything robocar-navigator decides, without
//! ROS. The node feeds in what arrives (`line`, `odom`, the obstacles, the governor's
//! state, whether anybody looks for people) and publishes what `step` returns.
//!
//! **The line.** Each `track/line` message is the line as the camera saw it, in the car's
//! frame. It is kept in a frame fixed to the ground (dead reckoning from the odometry's
//! speed and the steering the car was given, less the learnt trim: the odometry's yaw
//! rate is that same command, so it cannot tell more), together with the stretch of line
//! the car has already passed. So the line is still there between frames, across the gap
//! between two dashes, a worn stretch or a frame with glare, and while the camera looks
//! away going around a cone.
//!
//! **Driving.** Pure pursuit on that line: aim at the point of the line `lookahead` m from
//! the rear axle, with a lookahead that grows with speed (and that `steer_cal` lengthens
//! when the car weaves). Speed: the cruise speed, lower in curves (`max_lateral_accel`),
//! lower when little of the line is in view (stop before its end at `decel`), and lower
//! when the finder is unsure, never below `min_speed` while following.
//!
//! **Line out of sight.** For `gap_time` s nothing changes (dead reckoning). Then
//! SEARCHING: on along the remembered line at `search_speed`, for `search_distance` m
//! past where it was last seen. Then LOST: the car stops and says so, and goes on by
//! itself once the line has been seen in `found_frames` frames in a row.
//!
//! **Held.** The emergency stop pauses (`resume` to go on). A person in the path (the
//! governor's STOP_PERSON) holds the car, which asks for `min_speed` so that it goes on
//! when they leave. Nobody looking for people (`require_people_check`) or a camera that
//! does not know the floor yet holds it too.
//!
//! **Obstacles.** Something within `avoid_distance` on the pursuit arc (a cone on the
//! line): the car takes the free steering circle nearest the line's (`lidar::best_steering`)
//! at `avoid_speed`, never more than `avoid_max_offset` from the line, and rejoins the line
//! once the way along it is clear. Too far out, or no way around: it stays blocked, until
//! the way along the line is clear (or stop, pause, resume, start).

use crate::codes::{nav as mode, safety as sst};
use crate::commands::NavCommand;
use crate::lidar::{self, CarGeometry};
use crate::steer_cal::{SteerCal, SteerSample};
use crate::track_line::dist_to_polyline;

#[derive(Clone, Copy, Debug)]
pub struct FollowParams {
    pub cruise_speed: f64,
    pub min_speed: f64,
    pub search_speed: f64,
    pub wheelbase: f64,
    pub max_steer: f64,
    pub lookahead_min: f64,
    pub lookahead_gain: f64,
    pub lookahead_max: f64,
    pub decel: f64,
    pub accel: f64,
    pub max_lateral_accel: f64,
    /// Line out of sight this long (s): searching.
    pub gap_time: f64,
    /// Searching this far (m) past where the line was last seen: lost.
    pub search_distance: f64,
    /// Frames in a row with the line to go on after it was lost.
    pub found_frames: usize,
    /// No `track/line` message for this long (s): the camera is not working.
    pub line_timeout: f64,
    /// Line fixes with less confidence than this are not used.
    pub min_confidence: f64,
    pub require_people_check: bool,
    /// Learn the steering trim and lookahead on straight line (`steer_cal`).
    pub learn_steering: bool,
    pub avoid_distance: f64,
    pub avoid_speed: f64,
    pub avoid_max_offset: f64,
    pub avoid_horizon: f64,
    pub avoid_min_free: f64,
    pub avoid_margin: f64,
    pub geometry: CarGeometry,
}

impl Default for FollowParams {
    fn default() -> Self {
        FollowParams {
            cruise_speed: 1.0,
            min_speed: 0.4,
            search_speed: 0.4,
            wheelbase: 0.33,
            max_steer: 0.26,
            lookahead_min: 0.9,
            lookahead_gain: 0.4,
            lookahead_max: 2.5,
            decel: 0.8,
            accel: 0.8,
            max_lateral_accel: 1.2,
            gap_time: 0.3,
            search_distance: 1.5,
            found_frames: 3,
            line_timeout: 0.6,
            min_confidence: 0.25,
            require_people_check: true,
            learn_steering: true,
            avoid_distance: 1.2,
            avoid_speed: 0.5,
            avoid_max_offset: 1.0,
            avoid_horizon: 3.0,
            avoid_min_free: 0.8,
            avoid_margin: 0.25,
            geometry: CarGeometry { half_width: 0.15, margin: 0.15, lidar_x: 0.25, front_x: 0.45, rear_x: 0.10 },
        }
    }
}

/// One `track/line` message.
#[derive(Clone, Debug, Default)]
pub struct LineObs {
    pub found: bool,
    /// Car frame, nearest first.
    pub points: Vec<(f64, f64)>,
    pub confidence: f64,
    pub camera_ready: bool,
    pub curvature: f64,
    /// Seconds from the camera's capture of the frame to now (0 if not known). The line
    /// is placed where the car was then: at 1 m/s in a tight bend 0.1 s turns it by 4°.
    pub age: f64,
}

/// What else the navigator knows in a cycle.
#[derive(Clone, Copy, Debug)]
pub struct Inputs<'a> {
    /// Lidar, depth and cone points, car frame (fresh ones only).
    pub obstacles: &'a [(f64, f64)],
    /// The governor's state, if its status is fresh.
    pub governor: Option<u8>,
    pub estop: bool,
    pub people_looking: bool,
    /// Why nobody looks for people (`watch::PeopleWatch::why_not`).
    pub people_why_not: &'static str,
}

/// For `nav/status`.
#[derive(Clone, Debug)]
pub struct Status {
    pub mode: u8,
    pub line_seen: bool,
    pub line_offset: f64,
    pub line_heading: f64,
    pub line_curvature: f64,
    pub line_range: f64,
    pub distance: f64,
    pub speed: f64,
    pub steering: f64,
    pub cruise_speed: f64,
    pub lookahead: f64,
    pub steering_trim: f64,
    pub steering_state: u8,
    pub steering_progress: f64,
    pub steering_calibration: String,
    pub message: String,
}

/// The car's pose in the frame fixed to the ground.
#[derive(Clone, Copy, Debug, Default)]
struct Pose {
    x: f64,
    y: f64,
    th: f64,
}

impl Pose {
    fn to_car(&self, p: (f64, f64)) -> (f64, f64) {
        let (s, c) = self.th.sin_cos();
        let (dx, dy) = (p.0 - self.x, p.1 - self.y);
        (dx * c + dy * s, -dx * s + dy * c)
    }

    fn to_ground(&self, q: (f64, f64)) -> (f64, f64) {
        let (s, c) = self.th.sin_cos();
        (self.x + q.0 * c - q.1 * s, self.y + q.0 * s + q.1 * c)
    }
}

/// How long the way around has to be clear before the car rejoins the line, s.
const CLEAR_TIME: f64 = 1.0;
/// While going around, the line may be out of sight for this far, m.
const AVOID_SEARCH: f64 = 5.0;
/// Line passed that is kept behind the car, m.
const KEEP_BEHIND: f64 = 2.0;
/// Remembered line beyond the end of a new sighting is kept when the sighting ends this
/// near it (m), and as far as this from the car (m).
const AHEAD_JOIN: f64 = 0.35;
const MEMORY_AHEAD: f64 = 5.0;
/// ... and when both run the same way there (the cosine between them, at least).
const AHEAD_ALIGN: f64 = 0.8;
/// Poses kept for placing late frames, s.
const POSE_HISTORY: f64 = 0.6;
/// The line's direction near the car is measured over this much of it, m.
const HEADING_SPAN: f64 = 0.6;
/// A bend that runs out of sight is taken to go on as its last `BEND_SPAN` m went, for
/// `BEND_CARRY` m, if it turns at least `BEND_MIN_CURVATURE` (1/m) (`carry_bend`).
const BEND_SPAN: f64 = 0.6;
const BEND_CARRY: f64 = 1.2;
const BEND_MIN_CURVATURE: f64 = 0.25;

pub struct TrackFollower {
    pub params: FollowParams,
    pub steer: SteerCal,
    mode: u8,
    message: String,
    pose: Pose,
    /// Odometry time (the sum of its intervals) and the poses over the last
    /// `POSE_HISTORY` s of it, oldest first.
    clock: f64,
    history: std::collections::VecDeque<(f64, Pose)>,
    /// The line in the ground frame, in driving order (behind the car first).
    memory: Vec<(f64, f64)>,
    last_obs: Option<(LineObs, f64)>,
    line_seen_at: f64,
    /// Odometry travel since the line was last seen, m.
    since_seen: f64,
    found_streak: usize,
    curvature: f64,
    speed_override: Option<f64>,
    last_cmd: (f64, f64),
    distance: f64,
    lookahead: f64,
    /// Travel while not driving: the car may have been carried or driven by hand.
    idle_travel: f64,
    avoid_clear_since: Option<f64>,
    avoid_steer: Option<f64>,
    avoid_far: bool,
    /// Line description for the status (car frame, from the memory).
    offset: f64,
    heading: f64,
    range: f64,
}

impl TrackFollower {
    pub fn new(params: FollowParams, steer: SteerCal) -> TrackFollower {
        TrackFollower {
            params,
            steer,
            mode: mode::IDLE,
            message: "ready: put the car on the track and press start".into(),
            pose: Pose::default(),
            clock: 0.0,
            history: std::collections::VecDeque::new(),
            memory: Vec::new(),
            last_obs: None,
            line_seen_at: f64::NEG_INFINITY,
            since_seen: f64::INFINITY,
            found_streak: 0,
            curvature: 0.0,
            speed_override: None,
            last_cmd: (0.0, 0.0),
            distance: 0.0,
            lookahead: params.lookahead_min,
            idle_travel: 0.0,
            avoid_clear_since: None,
            avoid_steer: None,
            avoid_far: false,
            offset: f64::NAN,
            heading: f64::NAN,
            range: 0.0,
        }
    }

    pub fn mode(&self) -> u8 {
        self.mode
    }

    pub fn message(&self) -> &str {
        &self.message
    }

    fn set(&mut self, m: u8, msg: impl Into<String>) {
        self.mode = m;
        self.message = msg.into();
    }

    fn cruise(&self) -> f64 {
        self.speed_override.unwrap_or(self.params.cruise_speed)
    }

    /// A `track/line` message arrived.
    pub fn line(&mut self, obs: LineObs, now: f64) {
        let usable = obs.found && obs.points.len() >= 2 && obs.confidence >= self.params.min_confidence;
        if usable {
            self.found_streak += 1;
            self.line_seen_at = now;
            self.since_seen = 0.0;
            self.curvature = obs.curvature;
            // Where the car was when the frame was taken, and the line from there.
            let then = self.pose_ago(obs.age);
            let seen: Vec<(f64, f64)> = obs.points.iter().map(|&q| self.pose.to_car(then.to_ground(q))).collect();
            // The new line, and the part of the remembered line behind its first point.
            let first = seen[0];
            let k = seen.len().min(4) - 1;
            let dir = unit((seen[k].0 - first.0, seen[k].1 - first.1));
            let mut kept: Vec<(f64, f64)> = self
                .memory
                .iter()
                .copied()
                .filter(|&p| {
                    let q = self.pose.to_car(p);
                    (q.0 - first.0) * dir.0 + (q.1 - first.1) * dir.1 < -0.05 && q.0 > -KEEP_BEHIND && q.0.hypot(q.1) < KEEP_BEHIND + 1.0
                })
                .collect();
            // Remembered line that does not lead to the new line (it is another line, or
            // the old one was wrong) is dropped.
            if let Some(&last) = kept.last() {
                let q = self.pose.to_car(last);
                if (q.0 - first.0).hypot(q.1 - first.1) > 0.6 {
                    kept.clear();
                }
            }
            kept.extend(seen.iter().map(|&q| self.pose.to_ground(q)));
            // And the remembered line beyond the end of the new one, where the new one
            // runs into it: in a tight bend the camera sees only the start of the bend,
            // and what it saw of the rest from further back still holds. Dead reckoning
            // drifts a little between the two sightings, so the rest is moved to carry on
            // from the new line's end (no step, and no fold back).
            let end = *kept.last().unwrap();
            let end_dir = {
                let k = seen.len().saturating_sub(4);
                let a = self.pose.to_ground(seen[k]);
                unit((end.0 - a.0, end.1 - a.1))
            };
            let nearest_to_end = self
                .memory
                .iter()
                .enumerate()
                .map(|(i, p)| (i, (p.0 - end.0).hypot(p.1 - end.1)))
                .min_by(|a, b| a.1.total_cmp(&b.1));
            if let Some((j, d)) = nearest_to_end {
                let mem_dir = self.memory.get(j + 1).map(|q| unit((q.0 - self.memory[j].0, q.1 - self.memory[j].1)));
                let along = mem_dir.is_some_and(|m| m.0 * end_dir.0 + m.1 * end_dir.1 > AHEAD_ALIGN);
                if d < AHEAD_JOIN && along {
                    let shift = (end.0 - self.memory[j].0, end.1 - self.memory[j].1);
                    let car = self.pose;
                    let rest: Vec<(f64, f64)> = self.memory[j + 1..]
                        .iter()
                        .map(|p| (p.0 + shift.0, p.1 + shift.1))
                        .skip_while(|p| (p.0 - end.0) * end_dir.0 + (p.1 - end.1) * end_dir.1 < 0.02)
                        .take_while(|p| {
                            let q = car.to_car(*p);
                            q.0.hypot(q.1) < MEMORY_AHEAD
                        })
                        .collect();
                    kept.extend(rest);
                }
            }
            self.memory = kept;
        } else {
            self.found_streak = 0;
        }
        self.last_obs = Some((obs, now));
    }

    /// Odometry: the car's speed (m/s) over the last `dt` s.
    pub fn odom(&mut self, speed: f64, dt: f64) {
        if !speed.is_finite() || !(dt > 0.0) {
            return;
        }
        let ds = speed * dt.min(0.5);
        // The steering the wheels have: the command less the trim that makes up for the
        // servo's error.
        let steer = if mode::active(self.mode) { self.last_cmd.1 - self.steer.trim } else { 0.0 };
        let dth = ds * steer.tan() / self.params.wheelbase.max(0.05);
        let mid = self.pose.th + dth / 2.0;
        self.pose.x += ds * mid.cos();
        self.pose.y += ds * mid.sin();
        self.pose.th = crate::wrap_pi(self.pose.th + dth);
        self.clock += dt.min(0.5);
        self.history.push_back((self.clock, self.pose));
        while self.history.front().is_some_and(|(t, _)| self.clock - t > POSE_HISTORY) {
            self.history.pop_front();
        }
        self.since_seen += ds.abs();
        if mode::active(self.mode) {
            self.distance += ds.max(0.0);
        } else {
            self.idle_travel += ds.abs();
        }
    }

    /// Where the car was `age` s ago, by odometry (now if not known that far back).
    fn pose_ago(&self, age: f64) -> Pose {
        if !(age > 0.0) {
            return self.pose;
        }
        let t = self.clock - age.min(POSE_HISTORY);
        self.history.iter().rev().find(|(ti, _)| *ti <= t).or(self.history.front()).map_or(self.pose, |(_, p)| *p)
    }

    pub fn command(&mut self, c: NavCommand) -> Result<String, String> {
        match c {
            NavCommand::Start => {
                self.restart();
                self.distance = 0.0;
                Ok("following the line".into())
            }
            NavCommand::Pause => {
                if !mode::active(self.mode) {
                    return Err("not driving".into());
                }
                self.set(mode::PAUSED, "paused ('resume' to go on)");
                Ok("paused".into())
            }
            NavCommand::Resume => {
                if self.mode != mode::PAUSED {
                    return Err("not paused".into());
                }
                self.restart();
                Ok("resumed".into())
            }
            NavCommand::Stop => {
                self.set(mode::IDLE, "stopped");
                Ok("stopped".into())
            }
            NavCommand::Speed(v) => {
                self.speed_override = Some(v);
                Ok(format!("cruise speed {v:.1} m/s"))
            }
            NavCommand::SteeringReset => {
                self.steer.reset();
                Ok("steering trim reset: it is learnt again on the next straight stretches".into())
            }
        }
    }

    fn restart(&mut self) {
        // Moved while not driving (carried, or driven with the controller): what was
        // remembered of the line is not where it was.
        if self.idle_travel > 0.3 {
            self.memory.clear();
        }
        self.idle_travel = 0.0;
        self.avoid_far = false;
        self.avoid_clear_since = None;
        self.avoid_steer = None;
        self.since_seen = if self.found_streak > 0 { 0.0 } else { f64::INFINITY };
        self.set(mode::FOLLOWING, "following the line");
    }

    /// The remembered line in the car frame (for tests and diagnostics).
    pub fn line_car(&self) -> Vec<(f64, f64)> {
        self.memory.iter().map(|&p| self.pose.to_car(p)).collect()
    }

    /// One control cycle of `dt` s. None: not driving (the node sends one stop).
    pub fn step(&mut self, inp: &Inputs, dt: f64, now: f64) -> Option<(f64, f64)> {
        let p = self.params;
        let line = self.line_car();
        self.describe_line(&line);

        // The emergency stop ends the drive: releasing it must not set the car off again.
        if (inp.estop || inp.governor == Some(sst::ESTOP)) && mode::active(self.mode) {
            self.set(mode::PAUSED, "emergency stop: paused ('resume' to go on once it is released)");
        }
        if !mode::active(self.mode) {
            self.last_cmd = (0.0, 0.0);
            return None;
        }
        // The camera: no line data at all, or no floor to place the line on. And
        // somebody has to look for people.
        let why = match self.last_obs.as_ref().filter(|(_, t)| now - t <= p.line_timeout) {
            None => Some("waiting: no line data from the camera (is robocar-detector running?)"),
            Some((o, _)) if !o.camera_ready => Some("waiting: the camera has not found the floor yet (it needs the floor in view to place the line)"),
            _ if p.require_people_check && !inp.people_looking => Some(inp.people_why_not),
            _ => None,
        };
        if let Some(why) = why {
            self.set(mode::WAITING, why);
            // Keep the wheels where they are: the car may still be rolling.
            return Some(self.cmd(0.0, self.last_cmd.1, dt));
        }

        let seen_recently = now - self.line_seen_at <= p.gap_time;
        let lookahead = ((p.lookahead_min + p.lookahead_gain * self.last_cmd.0.max(0.0)).clamp(p.lookahead_min, p.lookahead_max.max(p.lookahead_min))) * self.steer.scale;
        self.lookahead = lookahead;
        let target = pursuit_target(&carry_bend(&line, lookahead + 0.3), lookahead);

        // Line found again after it was lost.
        if self.mode == mode::LOST {
            if self.found_streak >= p.found_frames && target.is_some() {
                self.set(mode::FOLLOWING, "found the line again: following it");
            } else {
                let msg = if self.found_streak == 0 && self.line_seen_at.is_infinite() {
                    "stopped: no line in view (put the car on the track with the line ahead of it)".to_string()
                } else {
                    "stopped: the line is gone; going on when it is seen again".to_string()
                };
                self.set(mode::LOST, msg);
                return Some(self.cmd(0.0, self.last_cmd.1, dt));
            }
        }
        let Some((tx, ty)) = target else {
            let msg = if self.line_seen_at.is_infinite() { "stopped: no line in view (put the car on the track with the line ahead of it)" } else { "stopped: the line is gone; going on when it is seen again" };
            self.set(mode::LOST, msg);
            return Some(self.cmd(0.0, self.last_cmd.1, dt));
        };
        let d2 = (tx * tx + ty * ty).max(0.04);
        let pursuit = (2.0 * p.wheelbase * ty / d2).atan();
        let k_path = pursuit.tan() / p.wheelbase.max(0.05);

        // The person latch of the governor: wait, asking for the slowest speed so the car
        // goes on when they leave.
        let held = inp.governor.is_some_and(|s| s == sst::STOP_PERSON);

        // Obstacles on the way along the line.
        let geo = p.geometry;
        let around = CarGeometry { margin: geo.margin.max(p.avoid_margin), ..geo };
        let free_path = lidar::free_along_arc(inp.obstacles, k_path, &geo, 10.0);
        let blocked = free_path < p.avoid_distance;
        let clear_again = lidar::free_along_arc(inp.obstacles, k_path, &around, 10.0) >= p.avoid_distance + 0.5;
        if self.mode == mode::AVOIDING {
            if clear_again {
                let since = *self.avoid_clear_since.get_or_insert(now);
                if now - since > CLEAR_TIME {
                    self.set(mode::FOLLOWING, "back on the line");
                    self.avoid_far = false;
                }
            } else {
                self.avoid_clear_since = None;
            }
        } else if blocked && !held && !inp.obstacles.is_empty() {
            self.avoid_steer = None;
            self.avoid_clear_since = None;
            self.set(mode::AVOIDING, format!("obstacle {free_path:.1} m ahead on the line: going around"));
        }

        if held {
            let m = if self.mode == mode::AVOIDING { mode::AVOIDING } else { mode::WAITING };
            self.set(m, "waiting: person in the path");
            return Some(self.cmd(p.min_speed, pursuit + self.steer.trim, dt));
        }

        if self.mode == mode::AVOIDING {
            if self.since_seen > AVOID_SEARCH {
                self.set(mode::LOST, "stopped: lost the line going around an obstacle; going on when it is seen again");
                return Some(self.cmd(0.0, self.last_cmd.1, dt));
            }
            if self.offset.abs() > p.avoid_max_offset {
                self.avoid_far = true;
            }
            let choice = if self.avoid_far { None } else { lidar::best_steering(inp.obstacles, &around, p.wheelbase, pursuit, self.avoid_steer, p.max_steer, p.avoid_horizon, p.avoid_min_free) };
            return Some(match choice {
                Some(s) => {
                    if self.message.starts_with("blocked") {
                        self.set(mode::AVOIDING, "going around an obstacle");
                    }
                    self.avoid_steer = Some(s.angle);
                    self.cmd(p.avoid_speed, s.angle + self.steer.trim, dt)
                }
                None => {
                    self.avoid_steer = None;
                    let msg = if self.avoid_far { "blocked: no way around within reach of the line, waiting" } else { "blocked: no way around, waiting" };
                    self.set(mode::AVOIDING, msg);
                    self.cmd(0.0, self.last_cmd.1, dt)
                }
            });
        }
        // The way along the line is clear: whatever blocked a detour has gone.
        if !blocked {
            self.avoid_far = false;
        }

        // Following or searching.
        if seen_recently {
            if self.mode != mode::FOLLOWING {
                let msg = if self.mode == mode::SEARCHING { "found the line again: following it" } else { "following the line" };
                self.set(mode::FOLLOWING, msg);
            }
        } else if self.since_seen > p.search_distance {
            self.set(mode::LOST, "stopped: the line is gone; going on when it is seen again");
            return Some(self.cmd(0.0, self.last_cmd.1, dt));
        } else if self.mode != mode::SEARCHING {
            self.set(mode::SEARCHING, "the line is out of sight: going on slowly where it was");
        }

        // Speed: curves, how much line is ahead, how sure the finder is.
        let ahead = ahead_length(&line);
        let kappa = self.curvature.abs().max(k_path.abs() * 0.7);
        let v_curve = (p.max_lateral_accel / kappa.max(1e-3)).sqrt();
        let v_range = (2.0 * p.decel * (ahead - 0.3).max(0.0)).sqrt();
        let conf = self.last_obs.as_ref().map(|(o, _)| if o.found { o.confidence } else { 0.5 }).unwrap_or(0.5);
        let mut v = self.cruise().min(v_curve).min(v_range) * (0.6 + 0.4 * conf.clamp(0.0, 1.0));
        if self.mode == mode::SEARCHING {
            v = v.min(p.search_speed);
        }
        v = v.max(p.min_speed.min(self.cruise()));
        // Learn the trim on straight line: where the line is, as the camera saw it last
        // (not the remembered line: dead reckoning turns with the very trim error that
        // is being learnt, and turns the remembered line with it).
        let sighted = self.last_obs.as_ref().filter(|(o, t)| o.found && o.points.len() >= 2 && now - t <= p.gap_time).map(|(o, _)| crate::track_line::describe(&o.points));
        if let (true, true, Some((offset, heading, _))) = (self.mode == mode::FOLLOWING, p.learn_steering, sighted) {
            let s = SteerSample { steer: pursuit, speed: self.last_cmd.0, offset, heading, curvature: self.curvature, range: ahead, confidence: conf };
            if s.offset.is_finite() && s.heading.is_finite() {
                self.steer.observe(&s, dt, now);
            }
        }
        Some(self.cmd(v, pursuit + self.steer.trim, dt))
    }

    /// A command, with the speed raised no faster than `accel` and the steering limited.
    fn cmd(&mut self, speed: f64, steer: f64, dt: f64) -> (f64, f64) {
        let p = self.params;
        let v = if speed > self.last_cmd.0 { speed.min(self.last_cmd.0.max(p.min_speed.min(speed)) + p.accel * dt) } else { speed };
        let s = steer.clamp(-p.max_steer, p.max_steer);
        self.last_cmd = (v, s);
        (v, s)
    }

    fn describe_line(&mut self, line: &[(f64, f64)]) {
        if line.len() < 2 {
            self.offset = f64::NAN;
            self.heading = f64::NAN;
            self.range = 0.0;
            return;
        }
        // The segment beside the rear axle (or the first one, extended back).
        let i = line.windows(2).position(|s| s[1].0 >= 0.0).unwrap_or(line.len() - 2);
        // Its direction over the next `HEADING_SPAN` m: one 0.1 m step between two
        // frames' points would make the noise of a frame a turn of the line.
        let a = line[i];
        let mut j = i + 1;
        let mut along = (line[j].0 - a.0).hypot(line[j].1 - a.1);
        while j + 1 < line.len() && along < HEADING_SPAN {
            along += (line[j + 1].0 - line[j].0).hypot(line[j + 1].1 - line[j].1);
            j += 1;
        }
        let b = line[j];
        let d = unit((b.0 - a.0, b.1 - a.1));
        // Where the line crosses x = 0, measured across it.
        self.offset = a.1 * d.0 - a.0 * d.1;
        self.heading = d.1.atan2(d.0);
        self.range = ahead_length(line);
        if !(dist_to_polyline((0.0, 0.0), line) < 5.0) {
            self.offset = f64::NAN;
        }
    }

    pub fn status(&self, now: f64) -> Status {
        Status {
            mode: self.mode,
            line_seen: self.last_obs.as_ref().is_some_and(|(o, t)| o.found && now - t <= self.params.line_timeout),
            line_offset: self.offset,
            line_heading: self.heading,
            line_curvature: self.curvature,
            line_range: self.range,
            distance: self.distance,
            speed: self.last_cmd.0,
            steering: self.last_cmd.1,
            cruise_speed: self.cruise(),
            lookahead: self.lookahead,
            steering_trim: self.steer.trim,
            steering_state: self.steer.state as u8,
            steering_progress: self.steer.progress(),
            steering_calibration: self.steer.describe(),
            message: self.message.clone(),
        }
    }
}

fn unit(v: (f64, f64)) -> (f64, f64) {
    let n = v.0.hypot(v.1);
    if n < 1e-12 {
        (1.0, 0.0)
    } else {
        (v.0 / n, v.1 / n)
    }
}

/// The point to aim at: where the line, from its point nearest the car on, first gets
/// `ld` m from the rear axle; the end of the line if it ends sooner (and is ahead).
pub fn pursuit_target(line: &[(f64, f64)], ld: f64) -> Option<(f64, f64)> {
    if line.len() < 2 {
        return None;
    }
    let i0 = (0..line.len()).min_by(|&a, &b| line[a].0.hypot(line[a].1).total_cmp(&line[b].0.hypot(line[b].1)))?;
    for i in i0..line.len() - 1 {
        let (a, b) = (line[i], line[i + 1]);
        let (ra, rb) = (a.0.hypot(a.1), b.0.hypot(b.1));
        if rb >= ld && b.0 > 0.0 {
            if ra >= ld {
                // The line begins beyond the lookahead: its nearest point.
                return Some(if a.0 > 0.0 { a } else { b });
            }
            // Solve |a + t (b - a)| = ld for t in [0, 1].
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            let (qa, qb, qc) = (dx * dx + dy * dy, 2.0 * (a.0 * dx + a.1 * dy), ra * ra - ld * ld);
            let disc = (qb * qb - 4.0 * qa * qc).max(0.0);
            let t = ((-qb + disc.sqrt()) / (2.0 * qa.max(1e-12))).clamp(0.0, 1.0);
            return Some((a.0 + t * dx, a.1 + t * dy));
        }
    }
    let last = *line.last()?;
    (last.0 > 0.2).then_some(last)
}

/// The line, and if it ends in a bend less than `want` m ahead, the bend carried on as it
/// went (its last `BEND_SPAN` m: a circle), for at most `BEND_CARRY` m. In a bend tighter
/// than about 2 m radius the camera sees only a short piece of it (it looks straight
/// ahead from in front of the axle); what it saw before the bend runs out, and the dashes
/// leave gaps. A line that ends straight is not carried on: it may really end there.
pub fn carry_bend(line: &[(f64, f64)], want: f64) -> Vec<(f64, f64)> {
    let mut out = line.to_vec();
    let ahead = ahead_length(line);
    let n = line.len();
    if ahead >= want || n < 3 {
        return out;
    }
    let (mut j, mut span) = (n - 1, 0.0);
    while j > 0 && span < BEND_SPAN {
        span += (line[j].0 - line[j - 1].0).hypot(line[j].1 - line[j - 1].1);
        j -= 1;
    }
    if span < BEND_SPAN / 2.0 {
        return out;
    }
    let (a, m, c) = (line[j], line[(j + n - 1) / 2], line[n - 1]);
    let (u, v, w) = ((m.0 - a.0, m.1 - a.1), (c.0 - m.0, c.1 - m.1), (c.0 - a.0, c.1 - a.1));
    let cross = u.0 * w.1 - u.1 * w.0;
    let k = 2.0 * cross / (u.0.hypot(u.1) * v.0.hypot(v.1) * w.0.hypot(w.1)).max(1e-9);
    if !(k.abs() >= BEND_MIN_CURVATURE) {
        return out;
    }
    let k = k.clamp(-1.0, 1.0);
    // The direction at the end of the arc: the chord's turned by half the arc.
    let mut th = w.1.atan2(w.0) + k * span / 2.0;
    let (mut p, mut s, step) = (c, 0.0, 0.1);
    while s < (want - ahead).min(BEND_CARRY) {
        let mid = th + k * step / 2.0;
        p = (p.0 + step * mid.cos(), p.1 + step * mid.sin());
        th += k * step;
        out.push(p);
        s += step;
    }
    out
}

/// Length of line ahead of the point nearest the rear axle, m.
pub fn ahead_length(line: &[(f64, f64)]) -> f64 {
    if line.len() < 2 {
        return 0.0;
    }
    let i0 = (0..line.len()).min_by(|&a, &b| line[a].0.hypot(line[a].1).total_cmp(&line[b].0.hypot(line[b].1))).unwrap_or(0);
    line[i0..].windows(2).map(|s| (s[1].0 - s[0].0).hypot(s[1].1 - s[0].1)).sum()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::steer_cal::SteerState;

    const LOOKING: &str = "waiting: the camera is not looking for people";

    fn inputs(obstacles: &[(f64, f64)]) -> Inputs<'_> {
        Inputs { obstacles, governor: Some(sst::CLEAR), estop: false, people_looking: true, people_why_not: LOOKING }
    }

    /// A small world: a line on the ground as a function, and a bicycle-model car whose
    /// servo is `bias` off. The camera sees the line from 0.75 m to 3.5 m ahead of the
    /// rear axle, within 35° either side.
    struct World {
        line: Box<dyn Fn(f64) -> (f64, f64)>,
        length: f64,
        x: f64,
        y: f64,
        th: f64,
        bias: f64,
        gaps: Vec<(f64, f64)>,
        t: f64,
    }

    impl World {
        fn see(&self, visible: bool) -> LineObs {
            let mut pts = Vec::new();
            // From the point of the line nearest the car on, 5 m along it.
            let n = (self.length / 0.05) as usize;
            let dist = |s: f64| {
                let p = (self.line)(s);
                (p.0 - self.x).hypot(p.1 - self.y)
            };
            let near = (0..n).map(|i| i as f64 * 0.05).min_by(|a, b| dist(*a).total_cmp(&dist(*b))).unwrap_or(0.0);
            for i in 0..100 {
                let s = near + i as f64 * 0.05;
                if s > self.length {
                    break;
                }
                if self.gaps.iter().any(|&(a, b)| s >= a && s <= b) {
                    continue;
                }
                let (gx, gy) = (self.line)(s);
                let (dx, dy) = (gx - self.x, gy - self.y);
                let (c, sn) = (self.th.cos(), self.th.sin());
                let q = (dx * c + dy * sn, -dx * sn + dy * c);
                if q.0 > 0.75 && q.0.hypot(q.1) < 3.5 && q.1.atan2(q.0 - 0.4).abs() < 0.6 {
                    pts.push((q, s));
                }
            }
            // The near end first; a continuous stretch around the nearest point.
            pts.sort_by(|a, b| a.1.total_cmp(&b.1));
            let points: Vec<(f64, f64)> = pts.iter().step_by(2).map(|p| p.0).collect();
            let found = visible && points.len() >= 4;
            LineObs { found, points: if found { points } else { Vec::new() }, confidence: 0.9, camera_ready: true, curvature: 0.0, age: 0.0 }
        }

        /// Lateral distance from the car's rear axle to the line.
        fn error(&self) -> f64 {
            let n = (self.length / 0.02) as usize;
            (0..n).map(|i| (self.line)(i as f64 * 0.02)).map(|(gx, gy)| (gx - self.x).hypot(gy - self.y)).fold(f64::INFINITY, f64::min)
        }

        fn drive(&mut self, cmd: (f64, f64), dt: f64) {
            let real = cmd.1 + self.bias;
            self.th += cmd.0 * real.tan() / 0.33 * dt;
            self.x += cmd.0 * self.th.cos() * dt;
            self.y += cmd.0 * self.th.sin() * dt;
        }
    }

    fn run(w: &mut World, f: &mut TrackFollower, secs: f64, visible: &dyn Fn(f64) -> bool, obstacles: &dyn Fn(&World) -> Vec<(f64, f64)>) -> Vec<(f64, u8, f64, f64, f64)> {
        let dt = 0.05;
        let mut log = Vec::new();
        let mut t = w.t;
        let end = w.t + secs;
        let mut cmd = f.last_cmd;
        while t < end {
            let o = w.see(visible(t));
            f.line(o, t);
            let obs = obstacles(w);
            let c = f.step(&inputs(&obs), dt, t).unwrap_or((0.0, 0.0));
            // The odometry reports the speed the car drove.
            w.drive(cmd, dt);
            f.odom(cmd.0, dt);
            cmd = c;
            log.push((t, f.mode(), w.error(), cmd.0, w.x));
            t += dt;
        }
        w.t = t;
        log
    }

    fn straight_world(bias: f64) -> World {
        World { line: Box::new(|s| (s, 0.0)), length: 60.0, x: 0.0, y: 0.1, th: 0.0, bias, gaps: Vec::new(), t: 0.0 }
    }

    #[test]
    fn follows_a_straight_line_and_learns_the_trim() {
        let mut w = straight_world(0.05);
        let mut f = TrackFollower::new(FollowParams::default(), SteerCal::new(None));
        f.command(NavCommand::Start).unwrap();
        let log = run(&mut w, &mut f, 40.0, &|_| true, &|_| Vec::new());
        assert_eq!(f.steer.state, SteerState::Learnt, "{}", f.steer.describe());
        assert!((f.steer.trim + 0.05).abs() < 0.01, "trim {}", f.steer.trim);
        let late: Vec<f64> = log.iter().filter(|l| l.0 > 30.0).map(|l| l.2).collect();
        assert!(late.iter().all(|e| *e < 0.03), "max {}", late.iter().cloned().fold(0.0, f64::max));
        assert!(log.last().unwrap().3 > 0.9, "cruising");
    }

    #[test]
    fn follows_a_circle_both_ways() {
        for (r, side) in [(2.0, 1.0), (1.6, -1.0)] {
            let mut w = World { line: Box::new(move |s| ((s / r).sin() * r, side * r * (1.0 - (s / r).cos()))), length: 40.0, x: 0.0, y: 0.0, th: 0.0, bias: 0.0, gaps: Vec::new(), t: 0.0 };
            let mut f = TrackFollower::new(FollowParams::default(), SteerCal::new(None));
            f.command(NavCommand::Start).unwrap();
            let log = run(&mut w, &mut f, 25.0, &|_| true, &|_| Vec::new());
            let worst = log.iter().filter(|l| l.0 > 5.0).map(|l| l.2).fold(0.0, f64::max);
            assert!(worst < 0.12, "r {r}: {worst} m off");
            assert!(log.iter().all(|l| l.1 == mode::FOLLOWING), "r {r}");
            // Slower in the curve: sqrt(1.2 * r).
            let v = log.last().unwrap().3;
            assert!(v <= (1.2f64 * r).sqrt() + 0.05, "r {r}: {v} m/s");
        }
    }

    #[test]
    fn bridges_a_gap_searches_and_stops_when_the_line_is_gone() {
        let mut w = straight_world(0.0);
        w.gaps = vec![(8.0, 8.8), (20.0, 60.0)];
        let mut f = TrackFollower::new(FollowParams::default(), SteerCal::new(None));
        f.command(NavCommand::Start).unwrap();
        let log = run(&mut w, &mut f, 30.0, &|_| true, &|_| Vec::new());
        // Through the short gap without leaving the line.
        let before_end: Vec<_> = log.iter().filter(|l| l.4 < 18.0 && l.0 > 4.0).collect();
        assert!(before_end.iter().all(|l| l.2 < 0.05));
        // Then searching, then lost and stopped, past the end by no more than the search.
        assert!(log.iter().any(|l| l.1 == mode::SEARCHING));
        assert_eq!(f.mode(), mode::LOST);
        assert!(f.message().contains("line is gone"), "{}", f.message());
        assert!(w.x < 20.0 + 1.5 + 0.6, "stopped at {}", w.x);
        assert_eq!(log.last().unwrap().3, 0.0);
        // The line comes back: on again by itself.
        w.gaps = vec![];
        run(&mut w, &mut f, 3.0, &|_| true, &|_| Vec::new());
        assert_eq!(f.mode(), mode::FOLLOWING);
    }

    #[test]
    fn goes_around_a_cone_on_the_line_and_rejoins_it() {
        let mut w = straight_world(0.0);
        w.y = 0.0;
        let cone = (6.0, 0.0);
        let mut f = TrackFollower::new(FollowParams::default(), SteerCal::new(None));
        f.command(NavCommand::Start).unwrap();
        let obstacles = |w: &World| -> Vec<(f64, f64)> {
            let (dx, dy) = (cone.0 - w.x, cone.1 - w.y);
            let (c, s) = (w.th.cos(), w.th.sin());
            let q = (dx * c + dy * s, -dx * s + dy * c);
            if q.0 > 0.0 && q.0 < 8.0 {
                lidar::obstacle_points(q.0, q.1, 0.15)
            } else {
                Vec::new()
            }
        };
        // The camera does not see the line behind the cone.
        let log = run(&mut w, &mut f, 20.0, &|_| true, &obstacles);
        assert!(log.iter().any(|l| l.1 == mode::AVOIDING), "went around");
        assert_eq!(f.mode(), mode::FOLLOWING, "{}", f.message());
        assert!(w.x > 12.0, "got past: {}", w.x);
        assert!(w.error() < 0.05, "back on the line: {}", w.error());
        let widest = log.iter().map(|l| l.2).fold(0.0, f64::max);
        assert!(widest < 1.0 && widest > 0.3, "{widest}");
    }

    #[test]
    fn holds_for_people_the_camera_and_the_emergency_stop() {
        let mut w = straight_world(0.0);
        let mut f = TrackFollower::new(FollowParams::default(), SteerCal::new(None));
        f.command(NavCommand::Start).unwrap();
        run(&mut w, &mut f, 3.0, &|_| true, &|_| Vec::new());
        let o = w.see(true);
        f.line(o.clone(), 3.0);
        // A person: wait asking for the slowest speed.
        let inp = Inputs { governor: Some(sst::STOP_PERSON), ..inputs(&[]) };
        let c = f.step(&inp, 0.05, 3.05).unwrap();
        assert_eq!(f.mode(), mode::WAITING);
        assert_eq!(c.0, FollowParams::default().min_speed);
        // Gone: on again.
        let c = f.step(&inputs(&[]), 0.05, 3.1).unwrap();
        assert_eq!(f.mode(), mode::FOLLOWING);
        assert!(c.0 > 0.0);
        // Nobody looking for people.
        let inp = Inputs { people_looking: false, ..inputs(&[]) };
        let c = f.step(&inp, 0.05, 3.15).unwrap();
        assert_eq!((f.mode(), c.0), (mode::WAITING, 0.0));
        assert_eq!(f.message(), LOOKING);
        // The camera without the floor.
        f.line(LineObs { camera_ready: false, ..LineObs::default() }, 3.2);
        let c = f.step(&inputs(&[]), 0.05, 3.2).unwrap();
        assert_eq!((f.mode(), c.0), (mode::WAITING, 0.0));
        assert!(f.message().contains("floor"));
        // No line data at all.
        assert!(f.step(&inputs(&[]), 0.05, 5.0).is_some());
        assert!(f.message().contains("robocar-detector"));
        // The emergency stop pauses; releasing it does not set off.
        f.line(o, 5.0);
        let inp = Inputs { estop: true, ..inputs(&[]) };
        assert_eq!(f.step(&inp, 0.05, 5.05), None);
        assert_eq!(f.mode(), mode::PAUSED);
        assert_eq!(f.step(&inputs(&[]), 0.05, 5.1), None);
        assert!(f.command(NavCommand::Resume).is_ok());
        assert!(mode::active(f.mode()));
        assert!(f.command(NavCommand::Stop).is_ok());
        assert_eq!(f.step(&inputs(&[]), 0.05, 5.2), None);
        assert!(f.command(NavCommand::Resume).is_err());
    }

    #[test]
    fn blocked_stays_blocked_until_the_way_along_the_line_is_clear() {
        let mut w = straight_world(0.0);
        w.y = 0.0;
        let mut f = TrackFollower::new(FollowParams::default(), SteerCal::new(None));
        f.command(NavCommand::Start).unwrap();
        // A wall across the track 4 m ahead.
        let wall = |w: &World| -> Vec<(f64, f64)> {
            (-30..=30)
                .map(|i| {
                    let (gx, gy) = (4.0, i as f64 * 0.1);
                    let (dx, dy) = (gx - w.x, gy - w.y);
                    let (c, s) = (w.th.cos(), w.th.sin());
                    (dx * c + dy * s, -dx * s + dy * c)
                })
                .collect()
        };
        run(&mut w, &mut f, 15.0, &|_| true, &wall);
        assert_eq!(f.mode(), mode::AVOIDING);
        assert!(f.message().starts_with("blocked"), "{}", f.message());
        assert!(w.x < 4.0 - 0.45);
        // Cleared: on along the line.
        run(&mut w, &mut f, 6.0, &|_| true, &|_| Vec::new());
        assert_eq!(f.mode(), mode::FOLLOWING, "{}", f.message());
        assert!(w.x > 5.0);
    }

    #[test]
    fn pursuit_target_and_the_line_ahead() {
        let line: Vec<(f64, f64)> = (0..30).map(|i| (-1.0 + i as f64 * 0.1, 0.2)).collect();
        let t = pursuit_target(&line, 1.0).unwrap();
        assert!((t.0.hypot(t.1) - 1.0).abs() < 1e-6 && t.0 > 0.0);
        assert!((ahead_length(&line) - 1.9).abs() < 0.11);
        // A line that begins beyond the lookahead: its first point.
        let far: Vec<(f64, f64)> = (0..10).map(|i| (2.0 + i as f64 * 0.1, 0.0)).collect();
        assert_eq!(pursuit_target(&far, 1.0), Some((2.0, 0.0)));
        // Behind the car only: nothing to aim at.
        let behind: Vec<(f64, f64)> = (0..10).map(|i| (-2.0 + i as f64 * 0.1, 0.0)).collect();
        assert_eq!(pursuit_target(&behind, 1.0), None);
    }

    #[test]
    fn a_bend_out_of_sight_goes_on_as_it_went() {
        // A left bend of radius 1.6 m around (0, 1.6), seen for 0.9 m.
        let r = 1.6;
        let arc: Vec<(f64, f64)> = (0..10).map(|i| i as f64 * 0.1 / r).map(|a| (r * a.sin(), r - r * a.cos())).collect();
        let carried = carry_bend(&arc, 2.0);
        assert!(carried.len() > arc.len() + 8, "{}", carried.len());
        for p in &carried {
            assert!((p.0.hypot(p.1 - r) - r).abs() < 0.03, "{p:?} is off the bend");
        }
        // Enough line ahead, or a line that ends straight: as it is.
        assert_eq!(carry_bend(&arc, 0.5).len(), arc.len());
        let straight: Vec<(f64, f64)> = (0..10).map(|i| (i as f64 * 0.1, 0.0)).collect();
        assert_eq!(carry_bend(&straight, 2.0).len(), straight.len());
    }
}
