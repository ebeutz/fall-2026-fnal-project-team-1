//! Learning the steering trim (and how far ahead to aim) while following the line.
//!
//! **Trim.** A servo that is not centred turns the car a little to one side when told to
//! go straight. Pure pursuit makes up for it by aiming off the line: on a straight
//! stretch the car then runs beside the line, and the steering it asks for (without the
//! trim) averages minus the servo's error. So on straight stretches — the line straight
//! for two metres, the car on it and pointing along it, at speed — the average of that
//! steering over a window of `WINDOW` seconds is added to the trim (times `GAIN`). A
//! few windows and the average is close to zero: learnt. On curves nothing is learnt;
//! a curve teaches nothing about the centre.
//!
//! A camera that is aimed a few degrees off straight does not fool this: the car still
//! has to drive straight on a straight line, so the steering's average is still the
//! servo's error. (The camera's aim only moves the car sideways a little, by the aim
//! times the lookahead; the lidar alignment of `camera_calib` takes it out when there
//! are objects to align on.)
//!
//! **Lookahead.** A car that weaves about the line aims too close: when the line is
//! crossed back and forth (`WEAVE_CROSSINGS` times within `WEAVE_TIME` s, more than
//! `WEAVE_AMPLITUDE` m out) the lookahead is lengthened by 15 % (at most `SCALE_MAX`
//! times the configured one); after `CALM_TIME` s of steady following it goes back a
//! little towards the configured one.

use serde_json::{json, Value};
use std::path::Path;

/// Seconds of straight line per estimate.
pub const WINDOW: f64 = 1.5;
/// Share of each window's average added to the trim while learning, and once learnt (when
/// it only follows slow change, and window noise should not move it).
pub const GAIN: f64 = 0.7;
pub const GAIN_LEARNT: f64 = 0.25;
/// Windows needed before the trim counts as learnt.
pub const LEARN_WINDOWS: usize = 5;
/// The trim is learnt when the last windows' averages are this small (rad).
pub const SETTLED: f64 = 0.012;
/// Largest trim (rad): beyond this the servo or the linkage needs fixing.
pub const MAX_TRIM: f64 = 0.15;
/// How far beside the line the car may run on a straight that teaches the trim (m). A
/// servo `MAX_TRIM` off makes pursuit run about 0.4 m beside the line (the error times
/// the lookahead squared over twice the wheelbase).
pub const OFFSET_MAX: f64 = 0.45;
pub const SCALE_MAX: f64 = 1.6;
pub const WEAVE_AMPLITUDE: f64 = 0.06;
pub const WEAVE_CROSSINGS: usize = 4;
pub const WEAVE_TIME: f64 = 4.0;
pub const CALM_TIME: f64 = 10.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SteerState {
    Learning = 0,
    Learnt = 1,
}

/// What one control cycle shows about the steering.
#[derive(Clone, Copy, Debug)]
pub struct SteerSample {
    /// The pursuit's steering without the trim (rad).
    pub steer: f64,
    /// m/s.
    pub speed: f64,
    /// The line near the car: offset (m), heading (rad), curvature (1/m), how much of it
    /// is in view (m), and the finder's confidence.
    pub offset: f64,
    pub heading: f64,
    pub curvature: f64,
    pub range: f64,
    pub confidence: f64,
}

#[derive(Clone, Debug)]
pub struct SteerCal {
    pub trim: f64,
    pub scale: f64,
    pub state: SteerState,
    windows: usize,
    acc: (f64, f64),
    last_means: [f64; 2],
    /// Weaving: when the car last crossed the line (time, side).
    crossings: Vec<f64>,
    side: f64,
    calm_since: f64,
    /// When (s) the trim was learnt in this run.
    pub learnt_at: Option<f64>,
    pub dirty: bool,
    pub reason: &'static str,
}

impl SteerCal {
    pub fn new(saved: Option<(f64, f64)>) -> SteerCal {
        let mut c = SteerCal {
            trim: 0.0,
            scale: 1.0,
            state: SteerState::Learning,
            windows: 0,
            acc: (0.0, 0.0),
            last_means: [f64::NAN; 2],
            crossings: Vec::new(),
            side: 0.0,
            calm_since: f64::NAN,
            learnt_at: None,
            dirty: false,
            reason: "not learnt yet",
        };
        if let Some((trim, scale)) = saved {
            c.trim = trim.clamp(-MAX_TRIM, MAX_TRIM);
            c.scale = scale.clamp(1.0, SCALE_MAX);
            c.state = SteerState::Learnt;
            c.reason = "loaded from the last run";
        }
        c
    }

    pub fn reset(&mut self) {
        *self = SteerCal::new(None);
        self.reason = "recalibrating";
        self.dirty = true;
    }

    pub fn progress(&self) -> f64 {
        match self.state {
            SteerState::Learnt => 1.0,
            SteerState::Learning => (self.windows as f64 / LEARN_WINDOWS as f64).min(0.95),
        }
    }

    /// True for a sample on a straight stretch, with the car on the line.
    pub fn straight(s: &SteerSample) -> bool {
        s.speed >= 0.4 && s.curvature.abs() < 0.08 && s.range >= 2.0 && s.offset.abs() < OFFSET_MAX && s.heading.abs() < 0.12 && s.confidence >= 0.5
    }

    /// One control cycle of `dt` s while following the line (not going around, not
    /// searching). `now`: seconds.
    pub fn observe(&mut self, s: &SteerSample, dt: f64, now: f64) {
        if self.calm_since.is_nan() {
            self.calm_since = now;
        }
        // Weaving, on any line.
        let side = if s.offset > WEAVE_AMPLITUDE {
            1.0
        } else if s.offset < -WEAVE_AMPLITUDE {
            -1.0
        } else {
            0.0
        };
        if side != 0.0 && side != self.side {
            if self.side != 0.0 {
                self.crossings.push(now);
            }
            self.side = side;
        }
        self.crossings.retain(|&t| now - t <= WEAVE_TIME);
        if self.crossings.len() >= WEAVE_CROSSINGS {
            self.scale = (self.scale * 1.15).min(SCALE_MAX);
            self.crossings.clear();
            self.calm_since = now;
            self.dirty = true;
        } else if now - self.calm_since >= CALM_TIME {
            self.calm_since = now;
            if self.scale > 1.0 {
                self.scale = (self.scale * 0.97).max(1.0);
                self.dirty = true;
            }
        }
        if s.offset.abs() > 2.0 * WEAVE_AMPLITUDE {
            self.calm_since = now;
        }

        if !SteerCal::straight(s) {
            // A window is of straight line only.
            self.acc = (0.0, 0.0);
            return;
        }
        self.acc.0 += s.steer * dt;
        self.acc.1 += dt;
        if self.acc.1 >= WINDOW {
            let mean = self.acc.0 / self.acc.1;
            self.acc = (0.0, 0.0);
            let gain = if self.state == SteerState::Learnt { GAIN_LEARNT } else { GAIN };
            self.trim = (self.trim + gain * mean).clamp(-MAX_TRIM, MAX_TRIM);
            self.windows += 1;
            self.last_means = [self.last_means[1], mean];
            self.dirty = true;
            if self.state == SteerState::Learning && self.windows >= LEARN_WINDOWS && self.last_means.iter().all(|m| m.abs() < SETTLED) {
                self.state = SteerState::Learnt;
                self.learnt_at = Some(now);
                self.reason = if self.reason == "recalibrating" { "recalibrated" } else { "learnt on the straights" };
            }
        }
    }

    pub fn describe(&self) -> String {
        let side = if self.trim.abs() < 0.0005 {
            "centred".to_string()
        } else {
            format!("{:.1}° {}", self.trim.abs().to_degrees(), if self.trim > 0.0 { "left" } else { "right" })
        };
        let at_limit = if self.trim.abs() >= MAX_TRIM - 1e-9 { " At the limit: check the servo horn and the linkage." } else { "" };
        match self.state {
            SteerState::Learnt => format!("Steering trim {side} ({}); lookahead x{:.2}.{at_limit}", self.reason, self.scale),
            SteerState::Learning => format!("Learning the steering trim on straight line ({} of {LEARN_WINDOWS}): now {side}.{at_limit}", self.windows),
        }
    }

    pub fn to_json(&self) -> Value {
        json!({ "trim": self.trim, "lookahead_scale": self.scale, "learnt": self.state == SteerState::Learnt })
    }

    /// (trim, lookahead scale) of a learnt calibration.
    pub fn from_json(v: &Value) -> Option<(f64, f64)> {
        let trim = v.get("trim")?.as_f64()?;
        let scale = v.get("lookahead_scale").and_then(Value::as_f64).unwrap_or(1.0);
        (v.get("learnt").and_then(Value::as_bool) == Some(true) && trim.is_finite() && trim.abs() <= MAX_TRIM && scale.is_finite()).then_some((trim, scale))
    }

    pub fn load(path: &Path) -> Option<(f64, f64)> {
        SteerCal::from_json(&serde_json::from_str(&std::fs::read_to_string(path).ok()?).ok()?)
    }

    pub fn save(&self, path: &Path) -> std::io::Result<()> {
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir)?;
        }
        let tmp = path.with_extension("json.tmp");
        std::fs::write(&tmp, serde_json::to_string_pretty(&self.to_json()).unwrap_or_default() + "\n")?;
        std::fs::rename(&tmp, path)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A car on a straight line whose servo is `bias` off, following with pure pursuit
    /// (lookahead `ld`), at 1 m/s: the trim it learns, and the time it takes.
    fn drive(bias: f64, ld: f64, secs: f64, cal: &mut SteerCal) -> (f64, f64) {
        let (wb, dt) = (0.33, 0.05);
        let (mut y, mut th) = (0.15f64, 0.0f64);
        let mut learnt_at = f64::NAN;
        let mut t = 0.0;
        while t < secs {
            // The line is y = 0: the target at ld along it.
            let (tx, ty) = (ld * th.cos() - y * th.sin(), -ld * th.sin() - y * th.cos());
            let d2 = tx * tx + ty * ty;
            let steer_p = (2.0 * wb * ty / d2).atan();
            let cmd = (steer_p + cal.trim).clamp(-0.26, 0.26);
            let real = cmd + bias;
            th += 1.0 * real.tan() / wb * dt;
            y += 1.0 * th.sin() * dt;
            let s = SteerSample { steer: steer_p, speed: 1.0, offset: -y, heading: -th, curvature: 0.0, range: 3.0, confidence: 0.9 };
            cal.observe(&s, dt, t);
            if cal.state == SteerState::Learnt && learnt_at.is_nan() {
                learnt_at = t;
            }
            t += dt;
        }
        (y, learnt_at)
    }

    #[test]
    fn learns_the_trim_of_a_servo_that_is_off_centre() {
        for bias in [0.06, -0.04, 0.0, 0.1] {
            let mut cal = SteerCal::new(None);
            let (y, at) = drive(bias, 1.2, 30.0, &mut cal);
            assert_eq!(cal.state, SteerState::Learnt, "bias {bias}: {}", cal.describe());
            assert!((cal.trim + bias).abs() < 0.01, "bias {bias}: trim {}", cal.trim);
            assert!(y.abs() < 0.02, "bias {bias}: still {y} m off the line");
            assert!(at < 15.0, "bias {bias}: learnt after {at} s");
            eprintln!("servo {bias:+.2} rad: trim {:+.3} learnt after {at:.1} s of straight line", cal.trim);
        }
    }

    #[test]
    fn curves_teach_nothing_and_the_trim_is_saved() {
        let mut cal = SteerCal::new(None);
        for i in 0..400 {
            let s = SteerSample { steer: 0.2, speed: 1.0, offset: 0.0, heading: 0.0, curvature: 0.5, range: 3.0, confidence: 0.9 };
            cal.observe(&s, 0.05, i as f64 * 0.05);
        }
        assert_eq!(cal.trim, 0.0);
        let dir = std::env::temp_dir().join(format!("robocar-steer-{}", std::process::id()));
        let path = dir.join("steering.json");
        drive(0.05, 1.2, 30.0, &mut cal);
        cal.save(&path).unwrap();
        let (trim, scale) = SteerCal::load(&path).unwrap();
        assert!((trim - cal.trim).abs() < 1e-12 && scale == cal.scale);
        cal.reset();
        assert_eq!(cal.trim, 0.0);
        assert_eq!(cal.state, SteerState::Learning);
        cal.save(&path).unwrap();
        assert!(SteerCal::load(&path).is_none(), "an unlearnt trim is not loaded");
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn weaving_lengthens_the_lookahead() {
        let mut cal = SteerCal::new(Some((0.0, 1.0)));
        for i in 0..200 {
            let t = i as f64 * 0.05;
            let s = SteerSample { steer: 0.0, speed: 1.0, offset: 0.12 * (t * 3.0).sin(), heading: 0.0, curvature: 0.0, range: 3.0, confidence: 0.9 };
            cal.observe(&s, 0.05, t);
        }
        assert!(cal.scale > 1.1, "{}", cal.scale);
        let weaving = cal.scale;
        for i in 0..1200 {
            let s = SteerSample { steer: 0.0, speed: 1.0, offset: 0.01, heading: 0.0, curvature: 0.0, range: 3.0, confidence: 0.9 };
            cal.observe(&s, 0.05, 10.0 + i as f64 * 0.05);
        }
        assert!(cal.scale < weaving && cal.scale >= 1.0);
    }
}
