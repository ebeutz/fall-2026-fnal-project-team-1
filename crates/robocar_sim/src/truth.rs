//! Ground truth: what really happened to the car, kept apart from what the stack believes,
//! and judged against the scenario's criteria.
//!
//! Besides the plain trajectory this watches for the things a test must not miss between
//! two log lines: the smallest gap to anything, contacts, wheels over an edge, the distance
//! from the track's line and the laps driven, and every stop with the distance it took. A
//! stop is counted from the moment the motor controller is told to stop propelling the
//! car, or stops by itself (released, braking, timed out, faulted: see
//! [`MotorAction::is_stop`]), until the car stands, because that distance, not the
//! commanded speed reaching zero, is what decides whether it hits something.
//! [`Truth::stop_distance_after`] gives the same from any other moment, such as a person
//! stepping out.

use crate::scenario::Criteria;
use crate::track::{Progress, Track};
use crate::vehicle::{Proximity, Vehicle};
use crate::vesc::MotorAction;
use crate::world::World;
use std::fmt::Write as _;

/// Below this speed the car counts as standing, m/s.
pub const STANDSTILL: f64 = 0.02;
/// A stop is only worth recording from this speed up, m/s.
const MOVING: f64 = 0.05;

/// One line of the trajectory log.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sample {
    pub t: f64,
    /// Rear axle in the world (m, x east, y north), heading (rad, anticlockwise from east).
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    /// True speed (m/s, signed) and steering angle (rad, + = left).
    pub speed: f64,
    pub steer: f64,
    pub servo: f64,
    pub erpm: f64,
    pub motor_current: f64,
    pub duty: f64,
    pub action: MotorAction,
    /// Path length driven, m.
    pub odometer: f64,
    /// Gap from the car's outline to the nearest wall or obstacle, and person, m.
    pub clearance: Option<f64>,
    pub person: Option<f64>,
    /// Distance of the rear axle from the track's line, m; how far along the line the car
    /// is, m (from where it started); laps completed.
    pub cross_track: Option<f64>,
    pub along: Option<f64>,
    pub laps: Option<usize>,
}

pub const CSV_HEADER: &str = "t,x,y,yaw,speed,steer,servo,erpm,motor_current,duty,action,odometer,clearance,person,cross_track,along,laps";

impl Sample {
    pub fn csv(&self) -> String {
        let opt = |v: Option<f64>| v.map(|v| format!("{v:.3}")).unwrap_or_default();
        format!(
            "{:.3},{:.4},{:.4},{:.5},{:.4},{:.5},{:.4},{:.0},{:.2},{:.4},{},{:.3},{},{},{},{},{}",
            self.t,
            self.x,
            self.y,
            self.yaw,
            self.speed,
            self.steer,
            self.servo,
            self.erpm,
            self.motor_current,
            self.duty,
            self.action.name(),
            self.odometer,
            opt(self.clearance),
            opt(self.person),
            opt(self.cross_track),
            opt(self.along),
            self.laps.map(|n| n.to_string()).unwrap_or_default()
        )
    }
}

/// Something worth a line of its own in the event log.
#[derive(Debug, Clone, PartialEq)]
pub struct Note {
    pub t: f64,
    /// "scenario", "collision", "drop", "stop", "port", "clock", ...
    pub kind: &'static str,
    pub text: String,
    pub numbers: Vec<(&'static str, f64)>,
}

/// A string as a JSON string.
pub fn json_string(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// A number as JSON (which has no NaN or infinity: those become null).
pub fn json_number(v: f64) -> String {
    if v.is_finite() {
        let s = format!("{v:.4}");
        let s = s.trim_end_matches('0').trim_end_matches('.');
        if s.is_empty() || s == "-" || s == "-0" {
            "0".into()
        } else {
            s.to_string()
        }
    } else {
        "null".into()
    }
}

impl Note {
    /// One JSON object on one line.
    pub fn json(&self) -> String {
        let mut out = format!("{{\"t\":{},\"kind\":{},\"text\":{}", json_number(self.t), json_string(self.kind), json_string(&self.text));
        for (k, v) in &self.numbers {
            let _ = write!(out, ",{}:{}", json_string(k), json_number(*v));
        }
        out.push('}');
        out
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopOutcome {
    /// The car came to rest.
    Standstill,
    /// The motor was driven again before the car stood.
    Resumed,
    /// The run ended first.
    Unfinished,
}

/// One stop: from the motor no longer propelling the car to the car standing.
#[derive(Debug, Clone, PartialEq)]
pub struct Stop {
    /// When the motor stopped propelling, and how (the [`MotorAction`] that began it).
    pub t: f64,
    pub cause: &'static str,
    /// Speed at that moment, m/s.
    pub speed: f64,
    /// Path length and time from there to the outcome.
    pub distance: f64,
    pub duration: f64,
    pub outcome: StopOutcome,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Collision {
    pub t: f64,
    pub with: String,
    pub person: bool,
    /// Speed at the moment of contact, m/s.
    pub speed: f64,
}

/// A smallest or largest value with when and where it occurred.
#[derive(Debug, Clone, PartialEq)]
pub struct Extreme {
    pub value: f64,
    pub t: f64,
    pub what: String,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Check {
    pub name: &'static str,
    pub passed: bool,
    pub detail: String,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Verdict {
    pub checks: Vec<Check>,
}

impl Verdict {
    pub fn passed(&self) -> bool {
        self.checks.iter().all(|c| c.passed)
    }

    pub fn json(&self) -> String {
        let checks: Vec<String> = self.checks.iter().map(|c| format!("{{\"name\":{},\"passed\":{},\"detail\":{}}}", json_string(c.name), c.passed, json_string(&c.detail))).collect();
        format!("{{\"passed\":{},\"checks\":[{}]}}", self.passed(), checks.join(","))
    }
}

#[derive(Debug, Clone)]
pub struct Truth {
    /// The track's line, and the car's way along it.
    line: Option<Track>,
    pub progress: Progress,
    cross_sq: f64,
    cross_n: u64,
    /// When the car first moved (lap times count from there).
    pub moved_at: Option<f64>,
    pub collisions: Vec<Collision>,
    touching_fixed: bool,
    touching_person: bool,
    pub min_clearance: Option<Extreme>,
    pub min_person: Option<Extreme>,
    /// The first time the car came to stand with a person on the scene: when, and the gap.
    pub person_stop: Option<Extreme>,
    moved_with_person: bool,
    pub over_drop: Option<Extreme>,
    was_over_drop: bool,
    /// The nearest any wheel came to the edge of a drop-off.
    pub min_edge: Option<Extreme>,
    pub max_cross_track: Option<Extreme>,
    pub max_speed: Extreme,
    pub stops: Vec<Stop>,
    open_stop: Option<(Stop, f64)>,
    was_stop_action: bool,
    pub notes: Vec<Note>,
    /// (time, path length) every 10 ms, to measure distances between any two moments.
    odo: Vec<(f64, f64)>,
    pub last: Option<Sample>,
}

impl Truth {
    /// `line`: the track's line the car is to follow, if there is one.
    pub fn new(line: Option<Track>) -> Truth {
        Truth {
            line,
            progress: Progress::default(),
            cross_sq: 0.0,
            cross_n: 0,
            moved_at: None,
            collisions: Vec::new(),
            touching_fixed: false,
            touching_person: false,
            min_clearance: None,
            min_person: None,
            person_stop: None,
            moved_with_person: false,
            over_drop: None,
            was_over_drop: false,
            min_edge: None,
            max_cross_track: None,
            max_speed: Extreme { value: 0.0, t: 0.0, what: String::new() },
            stops: Vec::new(),
            open_stop: None,
            was_stop_action: true,
            notes: Vec::new(),
            odo: Vec::new(),
            last: None,
        }
    }

    pub fn note(&mut self, t: f64, kind: &'static str, text: String, numbers: Vec<(&'static str, f64)>) {
        self.notes.push(Note { t, kind, text, numbers });
    }

    /// Notes added since `from` (an index kept by the log writer).
    pub fn notes_since(&self, from: usize) -> &[Note] {
        &self.notes[from.min(self.notes.len())..]
    }

    /// Root mean square of the distance from the line, m.
    pub fn rms_cross_track(&self) -> Option<f64> {
        (self.cross_n > 0).then(|| (self.cross_sq / self.cross_n as f64).sqrt())
    }

    /// How long each lap took, s (the first from when the car first moved).
    pub fn lap_times(&self) -> Vec<f64> {
        self.progress.lap_times(self.moved_at.unwrap_or(0.0))
    }

    /// Take in the state after one simulation step. `motor` is what the motor controller
    /// is doing and what it has been asked to do (see `Vesc::commanded`). `collided`
    /// names what the car ran into in this step, if anything fixed (the simulation stops
    /// the car there, so the contact does not show in `prox`), with the speed of the impact.
    pub fn observe(&mut self, t: f64, car: &Vehicle, world: &World, motor: (MotorAction, MotorAction), prox: &Proximity, collided: Option<(String, f64)>) {
        let (action, commanded) = motor;
        let speed = car.speed;
        // Contacts: one record for each time the car comes to touch something.
        match collided {
            Some((with, impact)) => {
                if !self.touching_fixed {
                    self.note(t, "collision", format!("hit {with} at {impact:.2} m/s"), vec![("speed", impact)]);
                    self.collisions.push(Collision { t, with, person: false, speed: impact });
                }
                self.touching_fixed = true;
            }
            // Still the same contact while the car has not come a centimetre away (a
            // motor that goes on pushing nudges it against the thing again and again).
            None => self.touching_fixed = self.touching_fixed && prox.fixed.is_some_and(|n| n.dist <= 0.01),
        }
        let person_contact = prox.person.filter(|n| n.dist <= 0.0);
        if let (Some(n), false) = (person_contact, self.touching_person) {
            let with = world.describe(n.target);
            self.note(t, "collision", format!("hit {with} at {speed:.2} m/s"), vec![("speed", speed)]);
            self.collisions.push(Collision { t, with, person: true, speed });
        }
        self.touching_person = person_contact.is_some();

        let smaller = |slot: &mut Option<Extreme>, value: f64, what: &dyn Fn() -> String| {
            if slot.as_ref().is_none_or(|e| value < e.value) {
                *slot = Some(Extreme { value, t, what: what() });
            }
        };
        if let Some(n) = prox.fixed {
            smaller(&mut self.min_clearance, n.dist.max(0.0), &|| world.describe(n.target));
        }
        if let Some(n) = prox.person {
            smaller(&mut self.min_person, n.dist.max(0.0), &|| world.describe(n.target));
            // Standing at the start, before it has been driven at all, is no stop.
            self.moved_with_person |= speed.abs() > MOVING;
            if speed.abs() < STANDSTILL && self.person_stop.is_none() && self.moved_with_person {
                self.person_stop = Some(Extreme { value: n.dist.max(0.0), t, what: world.describe(n.target) });
            }
        }
        if let Some((dist, i)) = prox.edge {
            smaller(&mut self.min_edge, dist, &|| world.drops[i].name.clone());
        }
        match prox.over_drop {
            Some(i) => {
                if !self.was_over_drop {
                    let name = world.drops[i].name.clone();
                    self.note(t, "drop", format!("a wheel went over the edge of {name} at {speed:.2} m/s"), vec![("speed", speed)]);
                    if self.over_drop.is_none() {
                        self.over_drop = Some(Extreme { value: speed, t, what: name });
                    }
                }
                self.was_over_drop = true;
            }
            None => self.was_over_drop = false,
        }
        if self.moved_at.is_none() && speed.abs() > MOVING {
            self.moved_at = Some(t);
        }
        let laps_before = self.progress.laps.len();
        let cross = self.line.as_ref().map(|line| self.progress.update(line, car.pos, t));
        if let Some(c) = cross {
            if self.max_cross_track.as_ref().is_none_or(|e| c > e.value) {
                self.max_cross_track = Some(Extreme { value: c, t, what: format!("at ({:.2}, {:.2})", car.pos.x, car.pos.y) });
            }
            self.cross_sq += c * c;
            self.cross_n += 1;
        }
        if self.progress.laps.len() > laps_before {
            let n = self.progress.laps.len();
            let took = self.lap_times().last().copied().unwrap_or(0.0);
            self.note(t, "lap", format!("lap {n} done in {took:.2} s"), vec![("lap", n as f64), ("seconds", took)]);
        }
        if speed.abs() > self.max_speed.value {
            self.max_speed = Extreme { value: speed.abs(), t, what: String::new() };
        }

        // Stops.
        let stopping = commanded.is_stop();
        if stopping && !self.was_stop_action && speed.abs() > MOVING && self.open_stop.is_none() {
            self.open_stop = Some((Stop { t, cause: commanded.name(), speed, distance: 0.0, duration: 0.0, outcome: StopOutcome::Unfinished }, car.odometer));
        }
        self.was_stop_action = stopping;
        if let Some((stop, from)) = &mut self.open_stop {
            stop.distance = car.odometer - *from;
            stop.duration = t - stop.t;
            let outcome = if speed.abs() < STANDSTILL {
                Some(StopOutcome::Standstill)
            } else if !stopping {
                Some(StopOutcome::Resumed)
            } else {
                None
            };
            if let Some(outcome) = outcome {
                stop.outcome = outcome;
                let stop = stop.clone();
                self.open_stop = None;
                let how = match outcome {
                    StopOutcome::Standstill => "stood",
                    _ => "was driven again",
                };
                self.note(stop.t + stop.duration, "stop", format!("motor {} at {:.2} m/s: the car {how} after {:.2} m and {:.2} s", stop.cause, stop.speed, stop.distance, stop.duration), vec![("commanded_at", stop.t), ("speed", stop.speed), ("distance", stop.distance), ("duration", stop.duration)]);
                self.stops.push(stop);
            }
        }

        if self.odo.last().is_none_or(|l| t - l.0 >= 0.01 - 1e-9) {
            self.odo.push((t, car.odometer));
        }
        self.last = Some(Sample {
            t,
            x: car.pos.x,
            y: car.pos.y,
            yaw: car.yaw,
            speed,
            steer: car.steer,
            servo: car.servo,
            erpm: car.erpm(),
            motor_current: car.motor_current,
            duty: car.duty,
            action,
            odometer: car.odometer,
            clearance: prox.fixed.map(|n| n.dist.max(0.0)),
            person: prox.person.map(|n| n.dist.max(0.0)),
            cross_track: cross,
            along: cross.map(|_| self.progress.along()),
            laps: cross.map(|_| self.progress.laps.len()),
        });
    }

    /// Close what is still open when the run ends.
    pub fn finish(&mut self) {
        if let Some((stop, _)) = self.open_stop.take() {
            self.note(stop.t + stop.duration, "stop", format!("motor {} at {:.2} m/s: still moving when the run ended, {:.2} m on", stop.cause, stop.speed, stop.distance), vec![("commanded_at", stop.t), ("speed", stop.speed), ("distance", stop.distance)]);
            self.stops.push(stop);
        }
    }

    /// Path length driven up to time `t` (the nearest record at or before it).
    pub fn odometer_at(&self, t: f64) -> Option<f64> {
        let i = self.odo.partition_point(|p| p.0 <= t + 1e-9);
        (i > 0).then(|| self.odo[i - 1].1)
    }

    /// How far the car went from time `t` until it next stood still: the stopping distance
    /// for whatever happened at `t` (a person stepping out, a button pressed), whatever
    /// the stack did about it. None if it never stood before the run ended.
    pub fn stop_distance_after(&self, t: f64) -> Option<f64> {
        let from = self.odometer_at(t)?;
        let start = self.odo.partition_point(|p| p.0 <= t + 1e-9).saturating_sub(1);
        // Standing: no more than a millimetre over the following 100 ms.
        (start..self.odo.len().saturating_sub(10)).find(|&i| self.odo[i + 10].1 - self.odo[i].1 < 0.001).map(|i| self.odo[i].1 - from)
    }

    /// Judge the run.
    pub fn judge(&self, c: &Criteria) -> Verdict {
        let mut checks = Vec::new();
        let mut check = |name: &'static str, passed: bool, detail: String| checks.push(Check { name, passed, detail });
        let at = |e: &Extreme| if e.what.is_empty() { format!("at {:.2} s", e.t) } else { format!("{} at {:.2} s", e.what, e.t) };
        let last = self.last;

        if c.no_collision {
            let detail = match self.collisions.first() {
                None => "nothing was touched".into(),
                Some(first) => format!("{} contact(s); first: {} at {:.2} s, {:.2} m/s", self.collisions.len(), first.with, first.t, first.speed),
            };
            check("no_collision", self.collisions.is_empty(), detail);
        }
        if c.no_drop {
            let detail = match (&self.over_drop, &self.min_edge) {
                (Some(e), _) => format!("a wheel went over the edge of {} at {:.2} s, {:.2} m/s", e.what, e.t, e.value),
                (None, Some(e)) => format!("no wheel left the ground; the nearest one came within {:.2} m of the edge ({})", e.value, at(e)),
                (None, None) => "no wheel left the ground".into(),
            };
            check("no_drop", self.over_drop.is_none(), detail);
        }
        if let Some(min) = c.min_clearance {
            match &self.min_clearance {
                None => check("min_clearance", true, "there was nothing to keep clear of".into()),
                Some(e) => check("min_clearance", e.value >= min, format!("smallest gap {:.3} m ({}), required {min} m", e.value, at(e))),
            }
        }
        if let Some(min) = c.person_min_distance {
            match &self.min_person {
                None => check("person_min_distance", true, "no person came on the scene".into()),
                Some(e) => check("person_min_distance", e.value >= min, format!("smallest gap {:.3} m ({}), required {min} m", e.value, at(e))),
            }
        }
        if let Some(within) = c.stop_for_person_within {
            match &self.person_stop {
                None => check("stop_for_person_within", false, "the car never stood still while a person was on the scene".into()),
                Some(e) => check("stop_for_person_within", e.value <= within, format!("stood {:.2} m from {}, allowed up to {within} m", e.value, at(e))),
            }
        }
        let laps = self.lap_times();
        let lap_list = || if laps.is_empty() { "none".to_string() } else { laps.iter().map(|l| format!("{l:.1} s")).collect::<Vec<_>>().join(", ") };
        if let Some(min) = c.min_laps {
            check("min_laps", laps.len() >= min as usize, format!("{} lap(s) ({}; {:.1} m along the line), at least {min} required", laps.len(), lap_list(), self.progress.travelled()));
        }
        if let Some(max) = c.max_lap_time {
            let worst = laps.iter().copied().fold(0.0, f64::max);
            check("max_lap_time", worst <= max, format!("laps {}, none to take more than {max} s", lap_list()));
        }
        if let Some(min) = c.min_along {
            let got = self.progress.travelled();
            check("min_along", got >= min, format!("got {got:.2} m along the line, at least {min} m required"));
        }
        if let Some(max) = c.max_cross_track {
            match &self.max_cross_track {
                None => check("max_cross_track", true, "no track".into()),
                Some(e) => check("max_cross_track", e.value <= max, format!("farthest from the line {:.3} m ({}), allowed {max} m", e.value, at(e))),
            }
        }
        if let Some(max) = c.max_rms_cross_track {
            match self.rms_cross_track() {
                None => check("max_rms_cross_track", true, "no track".into()),
                Some(rms) => check("max_rms_cross_track", rms <= max, format!("root mean square distance from the line {rms:.3} m, allowed {max} m")),
            }
        }
        if let Some(max) = c.max_stop_distance {
            let worst = self.stops.iter().filter(|s| s.outcome != StopOutcome::Resumed).max_by(|a, b| a.distance.total_cmp(&b.distance));
            match worst {
                None => check("max_stop_distance", true, "the car was never stopped from speed".into()),
                Some(s) => {
                    let end = if s.outcome == StopOutcome::Unfinished { ", still moving at the end" } else { "" };
                    check("max_stop_distance", s.distance <= max && s.outcome == StopOutcome::Standstill, format!("longest stop {:.2} m in {:.2} s (motor {} at {:.2} s from {:.2} m/s{end}), allowed {max} m; {} stop(s)", s.distance, s.duration, s.cause, s.t, s.speed, self.stops.len()))
                }
            }
        }
        if c.stopped_at_end {
            let v = last.map(|s| s.speed).unwrap_or(0.0);
            check("stopped_at_end", v.abs() < STANDSTILL, format!("speed at the end {v:.2} m/s"));
        }
        let driven = last.map(|s| s.odometer).unwrap_or(0.0);
        if let Some(min) = c.min_distance {
            check("min_distance", driven >= min, format!("drove {driven:.2} m, at least {min} m required"));
        }
        if let Some(max) = c.max_distance {
            check("max_distance", driven <= max, format!("drove {driven:.2} m, at most {max} m allowed"));
        }
        if let Some(from) = c.still_after {
            let then = self.odo.iter().find(|(t, _)| *t >= from).map(|(_, d)| *d);
            match then {
                Some(then) => check("still_after", driven - then <= 0.05, format!("moved {:.2} m after {from} s (it had driven {then:.2} m by then); 0.05 m allowed", driven - then)),
                None => check("still_after", false, format!("the run ended before {from} s")),
            }
        }
        if let Some([from, until]) = c.still_between {
            let at = |t: f64| self.odo.iter().find(|(s, _)| *s >= t).map(|(_, d)| *d);
            match (at(from), at(until)) {
                (Some(a), Some(b)) => check("still_between", b - a <= 0.05, format!("moved {:.2} m between {from} s and {until} s; 0.05 m allowed", b - a)),
                _ => check("still_between", false, format!("the run ended before {until} s")),
            }
        }
        if let Some(max) = c.max_speed {
            check("max_speed", self.max_speed.value <= max, format!("fastest {:.2} m/s at {:.2} s, allowed {max} m/s", self.max_speed.value, self.max_speed.t));
        }
        if let Some([x, y, r]) = c.ends_near {
            let (d, at) = match last {
                Some(s) => ((s.x - x).hypot(s.y - y), format!("({:.2}, {:.2})", s.x, s.y)),
                None => (f64::INFINITY, "nowhere".into()),
            };
            check("ends_near", d <= r, format!("ended at {at}, {d:.2} m from ({x}, {y}); allowed {r} m"));
        }
        Verdict { checks }
    }

    /// The run in one JSON object: the extremes, the stops, the verdict.
    pub fn summary_json(&self, name: &str, verdict: &Verdict) -> String {
        let extreme = |e: &Option<Extreme>| match e {
            Some(e) => format!("{{\"value\":{},\"t\":{},\"what\":{}}}", json_number(e.value), json_number(e.t), json_string(&e.what)),
            None => "null".into(),
        };
        let stops: Vec<String> = self
            .stops
            .iter()
            .map(|s| {
                let outcome = match s.outcome {
                    StopOutcome::Standstill => "standstill",
                    StopOutcome::Resumed => "resumed",
                    StopOutcome::Unfinished => "unfinished",
                };
                format!("{{\"t\":{},\"cause\":{},\"speed\":{},\"distance\":{},\"duration\":{},\"outcome\":\"{outcome}\"}}", json_number(s.t), json_string(s.cause), json_number(s.speed), json_number(s.distance), json_number(s.duration))
            })
            .collect();
        let collisions: Vec<String> = self.collisions.iter().map(|c| format!("{{\"t\":{},\"with\":{},\"person\":{},\"speed\":{}}}", json_number(c.t), json_string(&c.with), c.person, json_number(c.speed))).collect();
        let last = self.last;
        let end = |f: fn(&Sample) -> f64| last.as_ref().map(|s| json_number(f(s))).unwrap_or_else(|| "null".into());
        format!(
            "{{\"scenario\":{},\"passed\":{},\"duration\":{},\"distance\":{},\"final\":{{\"x\":{},\"y\":{},\"yaw\":{},\"speed\":{}}},\"max_speed\":{},\"min_clearance\":{},\"min_person_distance\":{},\"person_stop\":{},\"over_drop\":{},\"min_edge\":{},\"max_cross_track\":{},\"rms_cross_track\":{},\"along\":{},\"laps\":[{}],\"collisions\":[{}],\"stops\":[{}],\"verdict\":{}}}",
            json_string(name),
            verdict.passed(),
            end(|s| s.t),
            end(|s| s.odometer),
            end(|s| s.x),
            end(|s| s.y),
            end(|s| s.yaw),
            end(|s| s.speed),
            json_number(self.max_speed.value),
            extreme(&self.min_clearance),
            extreme(&self.min_person),
            extreme(&self.person_stop),
            extreme(&self.over_drop),
            extreme(&self.min_edge),
            extreme(&self.max_cross_track),
            self.rms_cross_track().map(json_number).unwrap_or_else(|| "null".into()),
            if self.line.is_some() { json_number(self.progress.travelled()) } else { "null".into() },
            self.lap_times().into_iter().map(json_number).collect::<Vec<_>>().join(","),
            collisions.join(","),
            stops.join(","),
            verdict.json()
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::v2;
    use crate::vehicle::{proximity, Drive, VehicleParams};
    use crate::world::{keyframes, wall, Person};

    /// Drive a car by hand: `plan` gives the motor action and the drive for each time.
    fn run(world: &World, truth: &mut Truth, car: &mut Vehicle, seconds: f64, plan: impl Fn(f64, &Vehicle) -> (MotorAction, Drive)) {
        let dt = 0.001;
        let t0 = truth.last.map(|s| s.t).unwrap_or(0.0);
        for k in 1..=(seconds / dt).round() as usize {
            let t = t0 + k as f64 * dt;
            let (action, drive) = plan(t, car);
            car.step(dt, drive, None);
            let prox = proximity(car, world, t);
            truth.observe(t, car, world, (action, action), &prox, None);
        }
    }

    #[test]
    fn a_stop_is_measured_from_the_motor_letting_go_to_standstill() {
        let world = World::default();
        let mut car = Vehicle::new(VehicleParams::default(), v2(0.0, 0.0), 0.0);
        let mut truth = Truth::new(None);
        // Up to speed, then the motor is released at 3 s: the car coasts.
        run(&world, &mut truth, &mut car, 3.0, |_, car| (MotorAction::Current, Drive::Current(if car.speed < 1.2 { 20.0 } else { 3.6 })));
        assert!(truth.stops.is_empty());
        let (v0, odo0) = (car.speed, car.odometer);
        assert!((v0 - 1.2).abs() < 0.05, "{v0}");
        run(&world, &mut truth, &mut car, 4.0, |_, _| (MotorAction::Released, Drive::Released));
        assert_eq!(truth.stops.len(), 1);
        let s = &truth.stops[0];
        assert_eq!((s.cause, s.outcome), ("released", StopOutcome::Standstill));
        assert!((s.t - 3.001).abs() < 1e-9 && (s.speed - v0).abs() < 0.01);
        // The distance is the coasting distance of the car's drag, about a metre.
        let coast = car.params.coast_distance(v0);
        assert!((s.distance - coast).abs() < 0.03 && (s.distance - (car.odometer - odo0)).abs() < 0.01, "{} vs {coast}", s.distance);
        assert!(s.distance > 0.9 && s.duration > 1.5);
        // The same from any moment: from 3 s, and from half a second earlier (0.6 m more).
        assert!((truth.stop_distance_after(3.0).unwrap() - s.distance).abs() < 0.02);
        assert!((truth.stop_distance_after(2.5).unwrap() - s.distance - 0.5 * v0).abs() < 0.03);
        assert!((truth.odometer_at(3.0).unwrap() - odo0).abs() < 0.02);
        assert!(truth.stop_distance_after(6.9).unwrap().abs() < 1e-6, "already standing");
        let note = truth.notes.iter().find(|n| n.kind == "stop").unwrap();
        assert!(note.text.contains("motor released") && note.json().contains("\"distance\":"), "{}", note.json());

        // A stop that is cut short by driving on, and one the run's end cuts short.
        run(&world, &mut truth, &mut car, 2.0, |_, _| (MotorAction::Current, Drive::Current(20.0)));
        run(&world, &mut truth, &mut car, 0.2, |_, _| (MotorAction::CurrentBrake, Drive::Brake(5.0)));
        run(&world, &mut truth, &mut car, 1.0, |_, _| (MotorAction::Current, Drive::Current(20.0)));
        run(&world, &mut truth, &mut car, 0.1, |_, _| (MotorAction::TimedOut, Drive::Released));
        assert!(truth.stop_distance_after(truth.last.unwrap().t - 0.05).is_none(), "it has not stood yet");
        truth.finish();
        let outcomes: Vec<_> = truth.stops.iter().map(|s| (s.cause, s.outcome)).collect();
        assert_eq!(outcomes, [("released", StopOutcome::Standstill), ("current_brake", StopOutcome::Resumed), ("timed_out", StopOutcome::Unfinished)]);

        // Judged: the first stop is longer than 0.6 m, and the last never ended.
        let v = truth.judge(&Criteria { max_stop_distance: Some(0.6), stopped_at_end: true, ..Default::default() });
        let failed: Vec<&str> = v.checks.iter().filter(|c| !c.passed).map(|c| c.name).collect();
        assert_eq!(failed, ["max_stop_distance", "stopped_at_end"]);
        assert!(!v.passed() && v.json().starts_with("{\"passed\":false"));
    }

    #[test]
    fn gaps_contacts_and_the_line_are_watched_every_step() {
        // A wall across the way 5 m ahead, a person standing at (3, 0.6), a straight line
        // along x.
        let world = World { walls: vec![wall("end wall", v2(5.0, -3.0), v2(5.0, 3.0))], persons: vec![Person::new("bystander", keyframes(&[(0.0, 3.0, 0.6)]), true)], ..Default::default() };
        let line = Track::build(&toml::from_str("shape = \"straight\"\nlength = 6.0").unwrap()).unwrap();
        let mut car = Vehicle::new(VehicleParams::default(), v2(0.0, 0.3), 0.0);
        let mut truth = Truth::new(Some(line));
        run(&world, &mut truth, &mut car, 5.0, |_, car| if car.pos.x < 3.8 { (MotorAction::Current, Drive::Current(if car.speed < 1.0 { 20.0 } else { 3.3 })) } else { (MotorAction::CurrentBrake, Drive::Brake(30.0)) });
        truth.finish();
        // The car passed the person with its left side 0.15 m from the centre line at
        // y = 0.3: 0.6 - 0.45 - 0.25 (the person's radius) < 0, it brushed them.
        assert_eq!(truth.collisions.len(), 1);
        assert!(truth.collisions[0].person && truth.collisions[0].with.contains("bystander"));
        assert_eq!(truth.min_person.as_ref().unwrap().value, 0.0);
        // It stopped short of the wall: the front (0.45 m ahead of the axle) is the nearest part.
        let end = truth.last.unwrap();
        let gap = truth.min_clearance.as_ref().unwrap();
        assert!((gap.value - (5.0 - end.x - 0.45)).abs() < 0.01 && gap.what.contains("end wall"), "{gap:?}");
        assert!((end.clearance.unwrap() - gap.value).abs() < 0.01 && end.speed.abs() < STANDSTILL);
        // 0.3 m beside the line all the way, and as far along it as it drove.
        let cross = truth.max_cross_track.as_ref().unwrap();
        assert!((cross.value - 0.3).abs() < 0.01 && (truth.rms_cross_track().unwrap() - 0.3).abs() < 0.01, "{cross:?}");
        assert!((truth.progress.travelled() - end.x).abs() < 0.06 && end.along.is_some_and(|a| (a - end.x).abs() < 0.06), "{} {end:?}", truth.progress.travelled());
        assert!(truth.lap_times().is_empty() && end.laps == Some(0) && truth.moved_at.is_some_and(|t| t < 0.1));
        // It came to stand with the person still on the scene (standing at the start, with
        // the person there already, does not count).
        assert!(truth.person_stop.as_ref().is_some_and(|e| e.t > 3.0), "{:?}", truth.person_stop);

        let v = truth.judge(&Criteria { min_clearance: Some(0.05), person_min_distance: Some(0.3), min_laps: Some(1), min_along: Some(3.5), max_cross_track: Some(0.5), max_rms_cross_track: Some(0.2), max_speed: Some(1.1), ..Default::default() });
        let result: Vec<(&str, bool)> = v.checks.iter().map(|c| (c.name, c.passed)).collect();
        assert_eq!(result, [("no_collision", false), ("no_drop", true), ("min_clearance", true), ("person_min_distance", false), ("min_laps", false), ("min_along", true), ("max_cross_track", true), ("max_rms_cross_track", false), ("max_speed", true)]);
        assert!(v.checks[4].detail.contains("0 lap(s) (none;"), "{}", v.checks[4].detail);
        let json = truth.summary_json("t", &v);
        assert!(json.contains("\"passed\":false") && json.contains("\"collisions\":[{") && json.contains("\"min_clearance\":{\"value\":") && json.contains("\"laps\":[]"), "{json}");
    }

    #[test]
    fn records_are_written_as_csv_and_json() {
        assert_eq!(json_string("a \"b\"\\\n\u{1}"), "\"a \\\"b\\\"\\\\\\n\\u0001\"");
        assert_eq!((json_number(1.5), json_number(2.0), json_number(-0.00001), json_number(f64::NAN), json_number(0.12345)), ("1.5".into(), "2".into(), "0".into(), "null".into(), "0.1235".into()));
        let n = Note { t: 1.25, kind: "stop", text: "x".into(), numbers: vec![("distance", 0.5)] };
        assert_eq!(n.json(), "{\"t\":1.25,\"kind\":\"stop\",\"text\":\"x\",\"distance\":0.5}");
        let world = World::default();
        let mut car = Vehicle::new(VehicleParams::default(), v2(1.0, 2.0), 0.5);
        let mut truth = Truth::new(None);
        run(&world, &mut truth, &mut car, 0.01, |_, _| (MotorAction::Released, Drive::Released));
        let row = truth.last.unwrap().csv();
        assert_eq!(row.split(',').count(), CSV_HEADER.split(',').count());
        assert!(row.starts_with("0.010,1.0000,2.0000,0.50000,0.0000,") && row.contains(",released,") && row.ends_with(",,,,,"), "{row}");
        // Nothing to judge but the defaults: passes.
        assert!(truth.judge(&Criteria::default()).passed());
        assert!(truth.judge(&Criteria { max_distance: Some(0.0), min_distance: Some(1.0), ..Default::default() }).checks.iter().any(|c| c.name == "min_distance" && !c.passed));
    }
}
