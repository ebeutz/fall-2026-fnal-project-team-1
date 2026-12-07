//! What the navigator watches besides the line: that somebody is looking for people, and
//! what its status says it waits for.
//!
//! Times are seconds on any clock that only moves forward.

/// The camera counts as not looking for people after this long without a frame its
/// model saw, s. The same as robocar-safety's CAMERA_QUIET.
pub const PEOPLE_QUIET: f64 = 1.0;

/// Whether somebody is looking for people in front of the car: the detector's model saw
/// a frame within the last `PEOPLE_QUIET` seconds. `detections` arrives for every camera
/// frame, with `inference_ms` above zero exactly when the model looked at it; without the
/// model (not loaded yet, no GPU, stopped) the frames still come, with obstacles from
/// the depth image and nobody in them.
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

/// Whether a status message of the navigator says it waits for the camera to place the
/// line (no line data, or the floor not found yet: `follow::TrackFollower`).
pub fn camera_not_ready(message: &str) -> bool {
    message.starts_with("waiting: no line data") || message.starts_with("waiting: the camera has not found the floor")
}

/// Waiting for the camera in either way: what the car's voice calls "waiting for the
/// camera".
pub fn waiting_for_camera(message: &str) -> bool {
    nobody_looking(message) || camera_not_ready(message)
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
        // Frames go on without it (the GPU failed) or stop altogether: one second.
        w.frame(0.0, 2.1);
        w.frame(f32::NAN, 2.2);
        assert!(w.looking(3.0) && !w.looking(3.01));
        assert_eq!(w.why_not(), "waiting: the camera is not looking for people");
        w.frame(31.0, 9.0);
        assert!(w.looking(9.5));
    }
}
