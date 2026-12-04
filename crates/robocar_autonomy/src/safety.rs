//! The safety governor: the last word on every speed command before it reaches the VESC.
//!
//! It never steers; it only lowers the speed. Forward, the speed is capped so the car can
//! stop (after a reaction time, at `decel`) before the obstacle nearest along its current
//! steering arc, with `stop_distance` to spare. A person in the path stops the car
//! outright. Reversing is checked against the space behind.

use crate::codes::safety as state;

#[derive(Clone, Copy, Debug)]
pub struct SafetyParams {
    /// Distance always kept to an obstacle, m.
    pub stop_distance: f64,
    /// Braking deceleration assumed, m/s^2.
    pub decel: f64,
    /// Delay before braking starts (sensor age + control), s.
    pub reaction_time: f64,
    /// Highest speed allowed at all, m/s.
    pub max_speed: f64,
    /// Highest reverse speed, m/s.
    pub max_reverse: f64,
    /// Speed limit while no recent lidar scan is available, m/s (0 = stop).
    pub blind_speed: f64,
    /// Lowest speed the motor controller regulates, m/s. A limit at or below it is a
    /// stop: asked for less, the VESC brakes, and the car would stand a hand's width
    /// before the place where it is told to, under "slow" for as long as it takes.
    pub min_speed: f64,
}

impl Default for SafetyParams {
    fn default() -> Self {
        SafetyParams { stop_distance: 0.35, decel: 1.0, reaction_time: 0.5, max_speed: 3.0, max_reverse: 1.0, blind_speed: 0.0, min_speed: 0.2 }
    }
}

/// What the governor knows this cycle.
#[derive(Clone, Copy, Debug, Default)]
pub struct Situation {
    /// Free distance along the commanded steering arc ahead, m (None: no recent scan).
    pub free_ahead: Option<f64>,
    /// Free distance straight behind, m.
    pub free_behind: Option<f64>,
    /// Distance to the nearest person in the path, m.
    pub person_in_path: Option<f64>,
    pub estop: bool,
    /// How old the measurement behind `free_ahead` and `free_behind` is, s. The car has
    /// been driving since it was taken, so this adds to the reaction time.
    pub age: f64,
    /// How old the sighting behind `person_in_path` is, s.
    pub person_age: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Decision {
    pub speed: f64,
    /// SafetyStatus.STATE_*.
    pub state: u8,
    /// The speed the governor would allow right now in the commanded direction, m/s.
    pub limit: f64,
}

/// Highest speed from which the car stops within `room` metres. Zero for anything that is
/// not a usable number (a NaN distance or reaction time must never read as "no limit").
pub fn stopping_speed(room: f64, decel: f64, reaction: f64) -> f64 {
    if !(room > 0.0) || !reaction.is_finite() {
        return 0.0;
    }
    // v * t + v^2 / (2a) = room
    let a = decel.max(0.1);
    let t = reaction.max(0.0);
    let v = a * (-t + (t * t + 2.0 * room / a).sqrt());
    if v.is_nan() {
        0.0
    } else {
        v.max(0.0)
    }
}

/// The reaction time for a measurement that is `age` s old. An age that is not a number
/// leaves no time at all (the result is infinite, which `stopping_speed` answers with 0).
fn reaction_after(reaction: f64, age: f64) -> f64 {
    if age.is_nan() {
        f64::INFINITY
    } else {
        reaction + age.max(0.0)
    }
}

/// A speed limit parameter as a number that can be compared: NaN and negative mean 0.
fn sane_limit(v: f64) -> f64 {
    if v.is_nan() {
        0.0
    } else {
        v.max(0.0)
    }
}

/// Limit `speed` (m/s, negative = reverse).
pub fn govern(speed: f64, s: &Situation, p: &SafetyParams, person_stop_distance: f64) -> Decision {
    if s.estop {
        return Decision { speed: 0.0, state: state::ESTOP, limit: 0.0 };
    }
    if !speed.is_finite() {
        // A broken command source. NaN compares false with everything, so without this it
        // would count as "reverse" and come out as the reverse speed limit.
        return Decision { speed: 0.0, state: state::IDLE, limit: 0.0 };
    }
    let forward = speed >= 0.0;
    let free = if forward { s.free_ahead } else { s.free_behind };
    let max = sane_limit(if forward { p.max_speed } else { p.max_reverse });
    // A limit this low is a stop. Negative counts as none; NaN allows no speed at all.
    let floor = if p.min_speed.is_nan() { f64::INFINITY } else { p.min_speed.max(0.0) };
    let (limit, mut st) = match free {
        None => (sane_limit(p.blind_speed).min(max), state::NO_SCAN),
        Some(f) => {
            // A negative stop distance counts as none; NaN leaves no room at all.
            let stop = if p.stop_distance.is_nan() { f64::INFINITY } else { p.stop_distance.max(0.0) };
            let v = stopping_speed(f - stop, p.decel, reaction_after(p.reaction_time, s.age)).min(max);
            (v, if v <= floor { state::STOP_OBSTACLE } else { state::CLEAR })
        }
    };
    let mut limit = limit;
    if forward {
        if let Some(d) = s.person_in_path {
            // Slow down on the way in, to be standing by the time they are
            // `person_stop_distance` away: stopping only starts to matter there, and from
            // speed the car would still be rolling when it reaches them. Zero at and inside
            // that distance, and for a NaN distance or threshold.
            let v = stopping_speed(d - person_stop_distance, p.decel, reaction_after(p.reaction_time, s.person_age));
            if v <= limit {
                limit = v;
                if v <= floor {
                    st = state::STOP_PERSON;
                }
            }
        }
    }
    // The motor controller does not turn the motor that slowly: it brakes. Say stop, so
    // that the car stands because it was told to and everybody downstream knows it.
    if limit <= floor {
        limit = 0.0;
    }
    let magnitude = speed.abs();
    if magnitude == 0.0 {
        // Holding still is always allowed; report what would block a start.
        return Decision { speed: 0.0, state: if st == state::CLEAR { state::IDLE } else { st }, limit };
    }
    // What is asked for is passed on when it is within the limit, however little it is:
    // a gentle stick with nothing in the way is not an obstacle.
    let out = magnitude.min(limit);
    if st == state::CLEAR && out < magnitude - 1e-6 {
        st = state::SLOW;
    }
    Decision { speed: if forward { out } else { -out }, state: st, limit }
}

/// Remembers a person seen in the path until the camera has shown the path free of people
/// for the hold time. Times are seconds on any clock that only moves forward.
///
/// The release is counted in camera frames, not on the wall clock: if the camera stops
/// delivering frames while a person is in the path (unplugged, crashed, detector stalled),
/// nobody has seen them leave, and the car must not set off again a second later.
#[derive(Clone, Copy, Debug, Default)]
pub struct PersonLatch {
    /// Distance of the person last seen in the path, and when.
    seen: Option<(f64, f64)>,
    /// When the last camera frame arrived.
    frame_at: Option<f64>,
}

impl PersonLatch {
    /// A camera frame arrived at `now`: the nearest person in the path in it, if any.
    pub fn frame(&mut self, nearest: Option<f64>, now: f64) {
        self.frame_at = Some(now);
        if let Some(d) = nearest {
            self.seen = Some((d, now));
        }
    }

    /// The person to stop for: the last one seen, until frames without a person in the
    /// path have kept coming for `hold` s after that sighting.
    pub fn person(&mut self, hold: f64) -> Option<f64> {
        if let (Some((_, seen)), Some(frame)) = (self.seen, self.frame_at) {
            if frame - seen > hold.max(0.0) {
                self.seen = None;
            }
        }
        self.seen.map(|(d, _)| d)
    }

    /// How long ago the person held was last seen, s (0 with nobody held).
    pub fn age(&self, now: f64) -> f64 {
        self.seen.map_or(0.0, |(_, t)| (now - t).max(0.0))
    }

    /// True while a person is held only because the camera went quiet: no frame for
    /// `quiet` s at `now`.
    pub fn waiting_for_camera(&self, now: f64, quiet: f64) -> bool {
        self.seen.is_some() && self.frame_at.is_none_or(|t| now - t > quiet)
    }

    /// Forget the person: the operator has looked and released the car.
    pub fn clear(&mut self) {
        self.seen = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sit(ahead: f64) -> Situation {
        Situation { free_ahead: Some(ahead), free_behind: Some(5.0), ..Default::default() }
    }

    #[test]
    fn stopping_distance_formula() {
        let v = stopping_speed(1.0, 2.0, 0.25);
        assert!((v * 0.25 + v * v / 4.0 - 1.0).abs() < 1e-9);
        assert_eq!(stopping_speed(-1.0, 2.0, 0.25), 0.0);
    }

    #[test]
    fn open_road_passes_through() {
        let p = SafetyParams::default();
        let d = govern(1.5, &sit(20.0), &p, 3.0);
        assert_eq!((d.speed, d.state), (1.5, state::CLEAR));
        let d = govern(5.0, &sit(100.0), &p, 3.0);
        assert_eq!(d.speed, p.max_speed);
    }

    #[test]
    fn slows_then_stops_for_obstacles() {
        let p = SafetyParams::default();
        let d = govern(2.5, &sit(1.0), &p, 3.0);
        assert_eq!(d.state, state::SLOW);
        assert!(d.speed > 0.3 && d.speed < 2.5);
        let d = govern(1.0, &sit(0.3), &p, 3.0);
        assert_eq!((d.speed, d.state), (0.0, state::STOP_OBSTACLE));
        // Reversing away from a wall in front is fine.
        let d = govern(-0.5, &sit(0.1), &p, 3.0);
        assert_eq!((d.speed, d.state), (-0.5, state::CLEAR));
    }

    #[test]
    fn people_and_estop() {
        let p = SafetyParams::default();
        let mut s = sit(20.0);
        s.person_in_path = Some(2.0);
        let d = govern(1.0, &s, &p, 3.0);
        assert_eq!((d.speed, d.state), (0.0, state::STOP_PERSON));
        s.person_in_path = Some(6.0);
        assert_eq!(govern(1.0, &s, &p, 3.0).state, state::CLEAR);
        s.estop = true;
        assert_eq!(govern(-1.0, &s, &p, 3.0).state, state::ESTOP);
        assert_eq!(govern(0.0, &sit(20.0), &p, 3.0).state, state::IDLE);
    }

    /// The limit used to fall all the way to 0.05 m/s before it counted as a stop. The VESC
    /// regulates no speed below 0.2 m/s (900 ERPM) and brakes instead: the car stood 0.1 m
    /// before the line with the governor saying "slow", for as long as the wall or the
    /// person was there, and a person never became a stop that the latch could hold.
    #[test]
    fn a_limit_the_motor_cannot_turn_at_is_a_stop() {
        let p = SafetyParams::default();
        // 0.35 m stop distance; 0.12 m more room allows 0.2 m/s.
        let just_over = govern(1.0, &sit(0.35 + 0.13), &p, 3.0);
        assert_eq!(just_over.state, state::SLOW);
        assert!(just_over.speed > p.min_speed && just_over.speed < 0.25, "{}", just_over.speed);
        for room in [0.11, 0.05, 0.0] {
            let d = govern(1.0, &sit(0.35 + room), &p, 3.0);
            assert_eq!((d.speed, d.state, d.limit), (0.0, state::STOP_OBSTACLE, 0.0), "{room} m before the line");
            // Standing there, the reason is the same.
            assert_eq!(govern(0.0, &sit(0.35 + room), &p, 3.0).state, state::STOP_OBSTACLE);
        }
        let mut s = sit(20.0);
        s.person_in_path = Some(3.1);
        let d = govern(1.2, &s, &p, 3.0);
        assert_eq!((d.speed, d.state, d.limit), (0.0, state::STOP_PERSON, 0.0));
        // Reversing has the same floor.
        let s = Situation { free_ahead: Some(5.0), free_behind: Some(0.35 + 0.05), ..Default::default() };
        assert_eq!((govern(-0.5, &s, &p, 3.0).speed, govern(-0.5, &s, &p, 3.0).state), (0.0, state::STOP_OBSTACLE));
        // Without a scan a blind speed below the floor is no speed.
        let blind = SafetyParams { blind_speed: 0.1, ..p };
        let s = Situation::default();
        assert_eq!((govern(1.0, &s, &blind, 3.0).speed, govern(1.0, &s, &blind, 3.0).state), (0.0, state::NO_SCAN));
        let blind = SafetyParams { blind_speed: 0.3, ..p };
        assert_eq!(govern(1.0, &s, &blind, 3.0).speed, 0.3);
    }

    /// A gentle stick used to be reported as an obstacle: any command of 0.05 m/s or less
    /// came out as "stop_obstacle" on an open road.
    #[test]
    fn a_small_command_with_room_is_not_a_stop() {
        let p = SafetyParams::default();
        for v in [0.19, 0.1, 0.04, 0.001] {
            let d = govern(v, &sit(20.0), &p, 3.0);
            assert_eq!((d.speed, d.state), (v, state::CLEAR), "{v} m/s forward");
            let d = govern(-v, &sit(20.0), &p, 3.0);
            assert_eq!((d.speed, d.state), (-v, state::CLEAR), "{v} m/s back");
        }
        // With something in the way it is the limit that decides, not the command.
        assert_eq!(govern(0.1, &sit(0.4), &p, 3.0).state, state::STOP_OBSTACLE);
        assert_eq!(govern(0.1, &sit(0.4), &p, 3.0).speed, 0.0);
    }

    /// A parameter file can say anything. No value of `min_speed` lets the car go where the
    /// default would stop it for an obstacle's sake.
    #[test]
    fn no_min_speed_makes_the_car_less_safe() {
        for min_speed in [f64::NAN, -1.0, 0.0, 0.05, 0.2, 1.0, f64::INFINITY] {
            let p = SafetyParams { min_speed, ..SafetyParams::default() };
            let mut ahead = 0.0;
            while ahead < 6.0 {
                let d = govern(3.0, &sit(ahead), &p, 3.0);
                let plain = stopping_speed(ahead - p.stop_distance, p.decel, p.reaction_time);
                assert!(d.speed.is_finite() && d.speed >= 0.0 && d.speed <= plain + 1e-9, "min_speed {min_speed}, {ahead} m: {}", d.speed);
                assert!(d.speed == 0.0 || d.speed > min_speed.max(0.0), "min_speed {min_speed}, {ahead} m: {} is a speed the motor does not turn at", d.speed);
                if ahead <= p.stop_distance {
                    assert_eq!((d.speed, d.state), (0.0, state::STOP_OBSTACLE), "min_speed {min_speed}, {ahead} m");
                }
                ahead += 0.01;
            }
            // A person inside the stop distance is a stop whatever the parameter says.
            let mut s = sit(20.0);
            s.person_in_path = Some(2.0);
            assert_eq!((govern(1.0, &s, &p, 3.0).speed, govern(1.0, &s, &p, 3.0).state), (0.0, state::STOP_PERSON), "min_speed {min_speed}");
        }
        // Not a number: no speed at all.
        let p = SafetyParams { min_speed: f64::NAN, ..SafetyParams::default() };
        assert_eq!(govern(1.0, &sit(20.0), &p, 3.0).speed, 0.0);
    }

    /// The car used to keep its full speed until the person was `person_stop_distance`
    /// away and only then start to stop: from 3 m/s that takes more than the 3 m left.
    #[test]
    fn slows_down_on_the_way_to_a_person() {
        let p = SafetyParams::default();
        let mut s = sit(20.0);
        let mut last = f64::INFINITY;
        for d in [8.0, 6.0, 5.0, 4.0, 3.5, 3.2] {
            s.person_in_path = Some(d);
            let g = govern(3.0, &s, &p, 3.0);
            assert!(g.speed <= last, "never faster as they get nearer");
            // From this speed the car is standing 3 m from them.
            let room = g.speed * p.reaction_time + g.speed * g.speed / (2.0 * p.decel);
            assert!(room <= d - 3.0 + 1e-9, "{d} m: {} m/s needs {room} m", g.speed);
            assert_eq!(g.state, if g.speed < 3.0 { state::SLOW } else { state::CLEAR });
            last = g.speed;
        }
        assert!(last < 0.6, "nearly stopped when they are 3.2 m away: {last}");
        s.person_in_path = Some(3.01);
        assert_eq!(govern(3.0, &s, &p, 3.0), Decision { speed: 0.0, state: state::STOP_PERSON, limit: govern(3.0, &s, &p, 3.0).limit });
        // An old sighting: they may have come closer, and the car has.
        s.person_in_path = Some(5.0);
        let fresh = govern(3.0, &s, &p, 3.0).speed;
        s.person_age = 0.5;
        assert!(govern(3.0, &s, &p, 3.0).speed < fresh);
        // Reversing away from them is not limited.
        s.person_in_path = Some(1.0);
        assert_eq!(govern(-0.5, &s, &p, 3.0).speed, -0.5);
    }

    /// Lidar points are 0.1 to 0.3 s old when they are used, more after a lost revolution.
    #[test]
    fn old_measurements_leave_less_room() {
        let p = SafetyParams::default();
        let mut s = sit(3.0);
        let fresh = govern(3.0, &s, &p, 3.0).speed;
        s.age = 0.3;
        let old = govern(3.0, &s, &p, 3.0).speed;
        assert!(old < fresh);
        // The age counts as reaction time: the car drives on at its speed for that long.
        let room = old * (p.reaction_time + 0.3) + old * old / (2.0 * p.decel);
        assert!((room - (3.0 - p.stop_distance)).abs() < 1e-9);
        // Reversing uses the same points.
        let mut b = Situation { free_ahead: Some(5.0), free_behind: Some(1.0), ..Default::default() };
        let fresh = govern(-1.0, &b, &p, 3.0).speed;
        b.age = 0.3;
        assert!(govern(-1.0, &b, &p, 3.0).speed > fresh, "slower backwards");
        // Not numbers: no room.
        s.age = f64::NAN;
        assert_eq!(govern(3.0, &s, &p, 3.0).speed, 0.0);
        s.age = 0.0;
        s.person_in_path = Some(6.0);
        s.person_age = f64::NAN;
        assert_eq!(govern(3.0, &s, &p, 3.0).speed, 0.0);
    }

    /// A NaN command used to come out as the full reverse speed (NaN >= 0 is false, and
    /// f64::min drops the NaN): the car would back up at 1 m/s on a broken command.
    #[test]
    fn a_command_that_is_not_a_number_stops_the_car() {
        let p = SafetyParams::default();
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let d = govern(bad, &sit(20.0), &p, 3.0);
            assert_eq!(d.speed, 0.0, "{bad}");
        }
    }

    /// Parameters can be set live with `ros2 param set`: a NaN or a negative value must
    /// make the governor stricter, never switch a limit off.
    #[test]
    fn nonsense_parameters_never_remove_a_limit() {
        let ok = SafetyParams::default();
        let close = sit(0.5);
        for p in [
            SafetyParams { reaction_time: f64::NAN, ..ok },
            SafetyParams { reaction_time: f64::INFINITY, ..ok },
            SafetyParams { stop_distance: f64::NAN, ..ok },
            SafetyParams { max_speed: f64::NAN, ..ok },
            SafetyParams { max_speed: -1.0, ..ok },
        ] {
            let d = govern(2.0, &sit(20.0), &p, 3.0);
            assert!(d.speed == 0.0, "{p:?} let {} m/s through", d.speed);
        }
        // Negative values count as zero: no extra speed from a negative reaction time, no
        // driving into the obstacle with a negative stop distance, at least 0.1 m/s^2.
        let base = govern(2.0, &close, &SafetyParams { reaction_time: 0.0, ..ok }, 3.0).speed;
        assert_eq!(govern(2.0, &close, &SafetyParams { reaction_time: -1.0, ..ok }, 3.0).speed, base);
        let d = govern(2.0, &sit(0.0), &SafetyParams { stop_distance: -1.0, ..ok }, 3.0);
        assert_eq!(d.speed, 0.0);
        for decel in [0.0, -3.0, f64::NAN] {
            let d = govern(2.0, &sit(1.0), &SafetyParams { decel, ..ok }, 3.0);
            assert!(d.speed <= stopping_speed(1.0 - ok.stop_distance, 0.1, ok.reaction_time) + 1e-9, "decel {decel}: {}", d.speed);
        }
        // Without a scan, a NaN blind speed is no speed.
        let d = govern(1.0, &Situation::default(), &SafetyParams { blind_speed: f64::NAN, ..ok }, 3.0);
        assert_eq!(d.speed, 0.0);
        // A person whose distance, or whose stop distance, is NaN still stops the car.
        let mut s = sit(20.0);
        s.person_in_path = Some(f64::NAN);
        assert_eq!(govern(1.0, &s, &ok, 3.0).state, state::STOP_PERSON);
        s.person_in_path = Some(2.0);
        assert_eq!(govern(1.0, &s, &ok, f64::NAN).state, state::STOP_PERSON);
        assert_eq!(stopping_speed(f64::NAN, 2.0, 0.25), 0.0);
        assert_eq!(stopping_speed(f64::INFINITY, 2.0, 0.25), f64::INFINITY);
    }

    #[test]
    fn person_latch_releases_on_frames_without_the_person() {
        let mut l = PersonLatch::default();
        assert_eq!(l.person(1.0), None);
        l.frame(Some(2.5), 10.0);
        assert_eq!(l.person(1.0), Some(2.5));
        // They step out: frames keep coming without them. Held for the hold time.
        l.frame(None, 10.5);
        assert_eq!(l.person(1.0), Some(2.5));
        l.frame(None, 11.05);
        assert_eq!(l.person(1.0), None, "released by a frame more than 1 s after the last sighting");
        // Seen again: the nearest distance is the newest one.
        l.frame(Some(1.8), 12.0);
        l.frame(Some(2.2), 12.1);
        assert_eq!(l.person(1.0), Some(2.2));
    }

    /// The camera is unplugged (or the detector stalls) while a person stands in the path.
    /// The old latch timed out on the wall clock and let the car drive on after 1 s.
    #[test]
    fn person_latch_holds_while_the_camera_is_silent() {
        let mut l = PersonLatch::default();
        l.frame(Some(2.5), 10.0);
        // No frames for a minute.
        assert_eq!(l.person(1.0), Some(2.5));
        assert!(!l.waiting_for_camera(10.5, 1.0));
        assert!(l.waiting_for_camera(70.0, 1.0));
        assert_eq!(l.person(1.0), Some(2.5), "nobody saw them leave");
        // The camera comes back and shows the path clear: released by that frame.
        l.frame(None, 75.0);
        assert_eq!(l.person(1.0), None);
        // Or the operator releases it.
        l.frame(Some(2.0), 80.0);
        l.clear();
        assert_eq!(l.person(1.0), None);
    }

    #[test]
    fn no_scan() {
        let p = SafetyParams { blind_speed: 0.3, ..Default::default() };
        let d = govern(1.0, &Situation::default(), &p, 3.0);
        assert_eq!((d.speed, d.state), (0.3, state::NO_SCAN));
        let p = SafetyParams::default();
        let d = govern(1.0, &Situation::default(), &p, 3.0);
        assert_eq!((d.speed, d.state), (0.0, state::NO_SCAN));
    }
}
