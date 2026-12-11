//! Two things the navigator watches while it drives a route, apart from the route itself:
//! that the car is not leaving it, and that somebody is looking for people.
//!
//! Times are seconds on any clock that only moves forward.

/// The car has to be further from the route than allowed for this long before the
/// route is paused, s: a position fix can jump.
pub const LEAVING_TIME: f64 = 2.0;

/// Notices a car that is going away from its route instead of along it: the steering
/// does not answer (the VESC's servo output switched off, a linkage come loose), or the
/// heading estimate is wrong by more than the pursuit recovers from.
///
/// The measure is relative. `start` may begin hundreds of metres from the route and drive
/// to it, and a car that starts facing away swings 3.5 m out before it is round: what
/// counts is how much further from the route the car is than the nearest it has been
/// since it set off.
#[derive(Clone, Copy, Debug, Default)]
pub struct Leaving {
    nearest: Option<f64>,
    since: Option<f64>,
}

impl Leaving {
    /// The route was started or resumed: begin again from wherever the car is.
    pub fn reset(&mut self) {
        *self = Leaving::default();
    }

    /// `off` is the car's distance from the route now, m. Returns it once the car has
    /// been more than `allowed` m further away than the nearest it has been for longer
    /// than `LEAVING_TIME`. `allowed` of 0 (or less, or not a number) switches this off;
    /// a distance that is not a number is no measurement.
    pub fn update(&mut self, off: f64, allowed: f64, now: f64) -> Option<f64> {
        if !off.is_finite() {
            return None;
        }
        let off = off.abs();
        let nearest = self.nearest.map_or(off, |n| n.min(off));
        self.nearest = Some(nearest);
        if !(allowed > 0.0) || off <= nearest + allowed {
            self.since = None;
            return None;
        }
        let since = *self.since.get_or_insert(now);
        (now - since > LEAVING_TIME).then_some(off)
    }
}

/// The camera counts as not looking for people after this long without a frame its
/// model saw, s. The same as the governor's `CAMERA_QUIET` (`robocar_core::safety`).
pub const PEOPLE_QUIET: f64 = 1.0;

/// Whether somebody is looking for people in front of the car: the detector's model saw
/// a frame within the last `PEOPLE_QUIET` seconds. `detections` arrives for every camera
/// frame, with `inference_ms` above zero exactly when the model looked at it; without the
/// model (not loaded yet, failed, stopped) the frames still come, with obstacles from
/// the cones found by their colour and nobody in them.
#[derive(Clone, Copy, Debug, Default)]
pub struct PeopleWatch {
    seen_at: Option<f64>,
}

impl PeopleWatch {
    /// A `detections` message arrived.
    pub fn frame(&mut self, inference_ms: f32, now: f64) {
        if inference_ms > 0.0 {
            self.seen_at = Some(now);
        }
    }

    pub fn looking(&self, now: f64) -> bool {
        self.seen_at.is_some_and(|t| now - t <= PEOPLE_QUIET)
    }

    /// What to tell whoever watches the car while nobody is looking.
    pub fn why_not(&self) -> &'static str {
        match self.seen_at {
            None => "waiting: the camera's model has not loaded yet, nobody is looking for people",
            Some(_) => "waiting: the camera is not looking for people",
        }
    }
}

/// Whether a status message of the navigator is one of `PeopleWatch::why_not`'s: for
/// those who have the status only (the car's voice). The mode is the same as while a
/// person is in the way.
pub fn nobody_looking(message: &str) -> bool {
    message.ends_with("looking for people")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_messages_for_nobody_looking_are_recognised() {
        let mut w = PeopleWatch::default();
        assert!(nobody_looking(w.why_not()));
        w.frame(90.0, 0.0);
        assert!(nobody_looking(w.why_not()));
        assert!(!nobody_looking("waiting: person in the path"));
        assert!(!nobody_looking(""));
    }

    /// The VESC's servo output was off: the car drove straight at full lock for the rest
    /// of the route's time, 45 m from the route and still going.
    #[test]
    fn a_car_that_leaves_the_route_is_noticed_after_two_seconds() {
        let mut l = Leaving::default();
        // Along the route, a metre or two off it as the GPS has it.
        for i in 0..100 {
            assert_eq!(l.update(1.0 + (i % 3) as f64 * 0.5, 10.0, i as f64 * 0.05), None);
        }
        // Then away at 1.2 m/s.
        let mut noticed = None;
        for i in 0..400 {
            let (t, off) = (5.0 + i as f64 * 0.05, 1.0 + i as f64 * 0.06);
            if let Some(far) = l.update(off, 10.0, t) {
                noticed = Some((t, far));
                break;
            }
        }
        let (t, far) = noticed.expect("noticed");
        // 10 m beyond the nearest (1 m), and 2 s (2.4 m) more.
        assert!((13.3..13.6).contains(&far), "{far} m at {t} s");
    }

    #[test]
    fn it_is_how_much_further_away_that_counts_not_how_far() {
        // Started 300 m from the route and driving to it: never further than at the start.
        let mut l = Leaving::default();
        for i in 0..2000 {
            assert_eq!(l.update(300.0 - i as f64 * 0.06, 10.0, i as f64 * 0.05), None);
        }
        // Starting facing away: out to 3.5 m and back.
        let mut l = Leaving::default();
        for i in 0..200 {
            let off = 3.5 * (i as f64 / 200.0 * std::f64::consts::PI).sin();
            assert_eq!(l.update(off, 10.0, i as f64 * 0.05), None);
        }
        // Having come to the route, 10 m is counted from there, on either side.
        let mut l = Leaving::default();
        assert_eq!(l.update(40.0, 10.0, 0.0), None);
        assert_eq!(l.update(0.5, 10.0, 30.0), None);
        assert_eq!(l.update(-11.0, 10.0, 40.0), None);
        assert_eq!(l.update(-11.0, 10.0, 42.1), Some(11.0));
    }

    #[test]
    fn a_jump_of_the_position_is_not_leaving() {
        let mut l = Leaving::default();
        assert_eq!(l.update(0.5, 10.0, 0.0), None);
        // A fix 15 m off for a second and a half.
        assert_eq!(l.update(15.0, 10.0, 1.0), None);
        assert_eq!(l.update(15.0, 10.0, 2.5), None);
        assert_eq!(l.update(0.6, 10.0, 2.6), None);
        // The two seconds start afresh the next time.
        assert_eq!(l.update(15.0, 10.0, 3.0), None);
        assert_eq!(l.update(15.0, 10.0, 4.9), None);
        assert_eq!(l.update(15.0, 10.0, 5.1), Some(15.0));
        // Started or resumed: from where the car is now.
        l.reset();
        assert_eq!(l.update(15.0, 10.0, 6.0), None);
        assert_eq!(l.update(15.0, 10.0, 60.0), None);
    }

    #[test]
    fn zero_switches_it_off_and_nonsense_is_no_measurement() {
        for allowed in [0.0, -5.0, f64::NAN] {
            let mut l = Leaving::default();
            assert_eq!(l.update(0.0, allowed, 0.0), None);
            assert_eq!(l.update(1000.0, allowed, 100.0), None, "{allowed}");
        }
        let mut l = Leaving::default();
        assert_eq!(l.update(1.0, 10.0, 0.0), None);
        assert_eq!(l.update(f64::NAN, 10.0, 1.0), None);
        assert_eq!(l.update(f64::INFINITY, 10.0, 5.0), None);
        // The nearest was not replaced by them.
        assert_eq!(l.update(12.0, 10.0, 6.0), None);
        assert_eq!(l.update(12.0, 10.0, 8.1), Some(12.0));
    }

    #[test]
    fn somebody_looks_for_people_while_the_model_sees_the_frames() {
        let mut w = PeopleWatch::default();
        assert!(!w.looking(0.0));
        assert!(w.why_not().contains("not loaded yet"));
        // Frames without the model: the detector is up, its model is not.
        for i in 0..30 {
            w.frame(0.0, i as f64 / 15.0);
        }
        assert!(!w.looking(2.0));
        assert!(w.why_not().contains("not loaded yet"));
        // The model sees its first frame.
        w.frame(28.0, 2.0);
        assert!(w.looking(2.0) && w.looking(3.0));
        // Frames go on without it (the model failed) or stop altogether: one second.
        w.frame(0.0, 2.1);
        w.frame(f32::NAN, 2.2);
        assert!(w.looking(3.0) && !w.looking(3.01));
        assert_eq!(w.why_not(), "waiting: the camera is not looking for people");
        w.frame(31.0, 9.0);
        assert!(w.looking(9.5));
    }
}
