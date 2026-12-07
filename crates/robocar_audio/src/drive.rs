//! What the website needs from the rest of the car, without ROS types: the latest
//! navigator / safety / camera / line state, and a way to send commands. `main.rs`
//! implements it with ROS 2 topics; tests use a fake.

use std::time::{Duration, Instant};

/// One object the camera sees.
#[derive(Clone, Debug, Default)]
pub struct SeenObject {
    pub class: String,
    /// m; NaN if unknown.
    pub distance: f32,
    pub in_path: bool,
}

/// `TrackLine.colour_state` (robocar_interfaces).
pub mod colour_state {
    pub const PRIOR: u8 = 0;
    pub const LEARNING: u8 = 1;
    pub const LEARNT: u8 = 2;

    pub fn name(state: u8) -> &'static str {
        match state {
            PRIOR => "not learnt",
            LEARNING => "learning",
            LEARNT => "learnt",
            _ => "unknown",
        }
    }
}

/// `NavStatus.steering_state`.
pub mod steering_state {
    pub const LEARNING: u8 = 0;
    pub const LEARNT: u8 = 1;
}

/// The line as robocar-detector last reported it (`track/line`).
#[derive(Clone, Debug, Default)]
pub struct LineView {
    pub found: bool,
    pub confidence: f32,
    /// Points on the ground, car frame (x forward of the rear axle, y left), m.
    pub points: Vec<(f32, f32)>,
    pub offset: f32,
    pub heading: f32,
    pub curvature: f32,
    pub range: f32,
    pub segments: u32,
    /// The camera knows where the floor is (without it the line cannot be placed).
    pub camera_ready: bool,
    pub colour_state: u8,
    pub colour_progress: f32,
    pub colour_rgb: [u8; 3],
    pub frame_ms: f32,
    /// The colour calibration in words.
    pub calibration: String,
}

/// The car's state as last reported on its topics.
#[derive(Clone, Debug)]
pub struct DriveSnapshot {
    /// nav/status arrived recently (the navigator is running).
    pub nav_online: bool,
    pub mode: u8,
    pub line_seen: bool,
    pub line_offset: f64,
    pub distance: f64,
    pub speed: f64,
    pub cruise_speed: f64,
    pub steering: f64,
    pub steering_trim: f64,
    pub steering_state: u8,
    pub steering_progress: f64,
    pub steering_calibration: String,
    pub message: String,
    /// safety/status arrived recently.
    pub safety_online: bool,
    pub safety_state: u8,
    pub safety_reason: String,
    /// Who is driving: "teleop", "nav" or "".
    pub source: String,
    pub estop: bool,
    /// detections arrived recently.
    pub camera_online: bool,
    pub seen: Vec<SeenObject>,
    /// The camera's self-calibration, as robocar-detector reports it ("" = not heard).
    pub camera_calibration: String,
    /// track/line arrived recently.
    pub line_online: bool,
    pub line: LineView,
    /// The last press of "Recalibrate line colour", followed until it is done.
    pub line_recal: Option<RecalView>,
    /// The last press of "Recalibrate camera".
    pub camera_recal: Option<RecalView>,
}

impl Default for DriveSnapshot {
    fn default() -> Self {
        DriveSnapshot {
            nav_online: false,
            mode: 0,
            line_seen: false,
            line_offset: f64::NAN,
            distance: 0.0,
            speed: 0.0,
            cruise_speed: f64::NAN,
            steering: 0.0,
            steering_trim: 0.0,
            steering_state: steering_state::LEARNING,
            steering_progress: 0.0,
            steering_calibration: String::new(),
            message: String::new(),
            safety_online: false,
            safety_state: 0,
            safety_reason: String::new(),
            source: String::new(),
            estop: false,
            camera_online: false,
            seen: Vec::new(),
            camera_calibration: String::new(),
            line_online: false,
            line: LineView::default(),
            line_recal: None,
            camera_recal: None,
        }
    }
}

/// Where a recalibration asked for on the website is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RecalPhase {
    /// Asked; the detector has not reported learning yet.
    Sent,
    /// The detector forgot what it had learnt and is learning again.
    Learning,
    /// Learning, and nothing to learn from: no yellow line in view.
    NoLine,
    /// Learnt again.
    Done,
    /// No report from the detector since the press.
    Unanswered,
}

impl RecalPhase {
    pub fn code(self) -> &'static str {
        match self {
            RecalPhase::Sent => "sent",
            RecalPhase::Learning => "learning",
            RecalPhase::NoLine => "no line",
            RecalPhase::Done => "done",
            RecalPhase::Unanswered => "no answer",
        }
    }

    /// Still going: the page reloads itself to show how it goes on.
    pub fn in_progress(self) -> bool {
        matches!(self, RecalPhase::Sent | RecalPhase::Learning | RecalPhase::NoLine)
    }
}

/// A recalibration as the website shows it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RecalView {
    pub phase: RecalPhase,
    /// Seconds from the press: to now while going on, to the end when done.
    pub seconds: f64,
}

/// Without any report from the detector this long after a press: "no answer".
pub const RECAL_ANSWER_TIME: Duration = Duration::from_secs(3);
/// A press that never showed learning counts as done after this long when the detector
/// reports that it has what it needs (a camera with `auto_calibrate` off keeps its
/// configured calibration, and never learns).
pub const RECAL_SETTLE_TIME: Duration = Duration::from_secs(3);
/// The page stops reloading itself this long after a press, whatever the phase.
pub const RECAL_SHOW_TIME: Duration = Duration::from_secs(60);

/// Follows one press of a recalibrate button through the detector's reports: whether it
/// went back to learning, whether it found nothing to learn from, and how long it took
/// to have a calibration again.
#[derive(Clone, Copy, Debug)]
pub struct Recalibration {
    pressed: Instant,
    phase: RecalPhase,
    reported: bool,
    ended: Option<Instant>,
}

impl Recalibration {
    pub fn pressed(now: Instant) -> Recalibration {
        Recalibration { pressed: now, phase: RecalPhase::Sent, reported: false, ended: None }
    }

    /// A report from the detector at `now`: `learning` while it has no calibration,
    /// `no_line` when it says it has nothing to learn from.
    pub fn report(&mut self, now: Instant, learning: bool, no_line: bool) {
        if now < self.pressed {
            return;
        }
        self.reported = true;
        let next = match (self.phase, learning) {
            (RecalPhase::Done, _) => RecalPhase::Done,
            (RecalPhase::Sent | RecalPhase::Unanswered, false) if now.duration_since(self.pressed) < RECAL_SETTLE_TIME => RecalPhase::Sent,
            (_, false) => RecalPhase::Done,
            (_, true) if no_line => RecalPhase::NoLine,
            (_, true) => RecalPhase::Learning,
        };
        if next == RecalPhase::Done && self.phase != RecalPhase::Done {
            self.ended = Some(now);
        }
        self.phase = next;
    }

    pub fn view(&self, now: Instant) -> RecalView {
        let phase = if self.phase == RecalPhase::Sent && !self.reported && now.saturating_duration_since(self.pressed) >= RECAL_ANSWER_TIME {
            RecalPhase::Unanswered
        } else {
            self.phase
        };
        let end = self.ended.unwrap_or(now);
        RecalView { phase, seconds: end.saturating_duration_since(self.pressed).as_secs_f64() }
    }

    /// The page should reload itself to show progress.
    pub fn showing(&self, now: Instant) -> bool {
        self.view(now).phase.in_progress() && now.saturating_duration_since(self.pressed) < RECAL_SHOW_TIME
    }
}

pub trait Drive: Send + Sync {
    fn snapshot(&self) -> DriveSnapshot;
    /// Send a robocar-navigator command (`start`, `pause`, `speed 1.2`, `steering reset`).
    fn command(&self, cmd: &str) -> Result<(), String>;
    /// Engage (true) or release (false) the emergency stop.
    fn set_estop(&self, on: bool) -> Result<(), String>;
    /// Make the camera forget its calibration and learn it again.
    fn recalibrate_camera(&self) -> Result<(), String>;
    /// Make the line finder forget the colour of the line and learn it from what the
    /// camera sees now.
    fn recalibrate_line(&self) -> Result<(), String>;
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(t0: Instant, ms: u64) -> Instant {
        t0 + Duration::from_millis(ms)
    }

    #[test]
    fn a_recalibration_is_followed_until_it_has_learnt_again() {
        let t0 = Instant::now();
        let mut r = Recalibration::pressed(t0);
        // The detector still reports the old calibration for a frame or two.
        r.report(at(t0, 30), false, false);
        assert_eq!(r.view(at(t0, 40)).phase, RecalPhase::Sent);
        assert!(r.showing(at(t0, 40)));
        r.report(at(t0, 100), true, false);
        assert_eq!(r.view(at(t0, 500)).phase, RecalPhase::Learning);
        r.report(at(t0, 900), false, false);
        let v = r.view(at(t0, 5000));
        assert_eq!(v.phase, RecalPhase::Done);
        assert!((v.seconds - 0.9).abs() < 1e-6, "{v:?}");
        assert!(!r.showing(at(t0, 5000)));
        // Done stays done.
        r.report(at(t0, 6000), true, false);
        assert_eq!(r.view(at(t0, 6000)).phase, RecalPhase::Done);
    }

    #[test]
    fn no_line_in_view_is_said_and_learning_goes_on_when_it_comes() {
        let t0 = Instant::now();
        let mut r = Recalibration::pressed(t0);
        r.report(at(t0, 100), true, false);
        r.report(at(t0, 3200), true, true);
        assert_eq!(r.view(at(t0, 3300)).phase, RecalPhase::NoLine);
        assert!(r.showing(at(t0, 3300)));
        r.report(at(t0, 9000), true, false);
        assert_eq!(r.view(at(t0, 9000)).phase, RecalPhase::Learning);
        r.report(at(t0, 9800), false, false);
        assert_eq!(r.view(at(t0, 9900)), RecalView { phase: RecalPhase::Done, seconds: 9.8 });
        // The page stops reloading itself after a minute even if nothing comes.
        let mut stuck = Recalibration::pressed(t0);
        stuck.report(at(t0, 100), true, true);
        assert!(stuck.showing(at(t0, 59_000)) && !stuck.showing(at(t0, 61_000)));
    }

    #[test]
    fn a_detector_that_never_answers_or_never_learns() {
        let t0 = Instant::now();
        let r = Recalibration::pressed(t0);
        assert_eq!(r.view(at(t0, 2000)).phase, RecalPhase::Sent);
        assert_eq!(r.view(at(t0, 3500)).phase, RecalPhase::Unanswered);
        assert!(!r.showing(at(t0, 3500)));
        // A fixed calibration (auto_calibrate off): reports, never learning.
        let mut fixed = Recalibration::pressed(t0);
        for ms in (100..4000).step_by(100) {
            fixed.report(at(t0, ms), false, false);
        }
        assert_eq!(fixed.view(at(t0, 4000)).phase, RecalPhase::Done);
        // A report from before the press does not count.
        let mut late = Recalibration::pressed(at(t0, 1000));
        late.report(t0, true, false);
        assert_eq!(late.view(at(t0, 1000)).phase, RecalPhase::Sent);
    }
}
