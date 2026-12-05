//! Learning the colour of the track's line from what the camera sees, and keeping up
//! with the light ([`LineColour`]); and the line finding the detector runs on every
//! colour frame, which uses it ([`LineTracker`]).
//!
//! **One model, relative to the floor.** Colours are measured relative to the floor
//! around them (`track_line::Feature`), which takes out most of what the light does:
//! sun, shade, dusk, sodium and LED street lights, lamps, and the camera's exposure and
//! white balance. What is left (the paint looks a little different under a different
//! spectrum, the camera is noisier at night) is followed by a slow running average while
//! the line is in view, and a big change (the same track at night after calibrating by
//! day) is caught two ways:
//!
//! - automatically: when the learnt colour finds no line but the broad prior for yellow
//!   finds one clearly (at least a metre of it) for `MISMATCH_FRAMES` frames in a row, the
//!   colour is learnt again from what is seen now;
//! - by hand: the website's recalibrate button (`reset`) forgets the learnt colour and
//!   learns it from the next `LEARN_FRAMES` frames that show the line: about a second
//!   with the car standing on the track. With no line in view it says so after
//!   `NO_LINE_AFTER` seconds, and keeps looking.
//!
//! Why not a calibration per lighting condition, picked by image brightness and white
//! balance? Because the floor-relative colour already varies little between them, the
//! choice between stored profiles would itself be a fragile threshold (dusk, a lamp next
//! to a street light, the camera's own auto white balance moving), and a wrong profile
//! would look like a lost line. One model that relearns in a second, from a prior that
//! keeps out orange, white and the floor, is simpler and fails visibly.
//!
//! What can never be learnt: a colour outside the prior (hue 66 to 112°, at least a
//! little saturated), so the model cannot drift onto orange cones, white lines or the
//! floor however long it runs; and anything from marks that are not line-shaped and
//! flat on the floor (`track_line` keeps those out before they get here).

use crate::camera_calib::CameraCalibration;
use crate::track_line::{find_line, ColourModel, DepthImage, Feature, Gate, LineFix, LineParams, PRIOR};
use serde_json::{json, Value};
use std::path::Path;

/// Frames showing the line needed to learn its colour.
pub const LEARN_FRAMES: usize = 12;
/// Prior-only frames in a row that find a line the learnt colour does not: relearn.
pub const MISMATCH_FRAMES: usize = 8;
/// Seconds without a line after a reset before saying "no yellow line in view".
pub const NO_LINE_AFTER: f64 = 3.0;
/// Weight of each frame in the running average once learnt (15 frames a second: a
/// time constant of about 3 s).
pub const FOLLOW_RATE: f64 = 0.02;
/// The learnt hue is kept within this (deg): yellow, never orange or green.
pub const HUE_LIMITS: (f64, f64) = (66.0, 112.0);
/// How `LineColour::describe` begins when it has nothing to learn from: the website and
/// the car's voice look for it (`says_no_line`).
pub const NO_LINE_TEXT: &str = "No yellow line in view";

/// Whether a calibration text from `LineColour::describe` says no line is in view.
pub fn says_no_line(text: &str) -> bool {
    text.starts_with(NO_LINE_TEXT)
}
/// A frame teaches only when this much line (m) was seen in it.
const MIN_RANGE: f64 = 0.8;
const MIN_BLOCKS: usize = 40;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ColourState {
    Prior = 0,
    Learning = 1,
    Learnt = 2,
}

/// Mean and covariance of features, weighted.
#[derive(Clone, Copy, Debug, Default)]
struct Moments {
    w: f64,
    s: [f64; 3],
    ss: [[f64; 3]; 3],
}

impl Moments {
    fn add(&mut self, f: &Feature, w: f64) {
        let v = ColourModel::vector(f);
        self.w += w;
        for i in 0..3 {
            self.s[i] += w * v[i];
            for j in 0..3 {
                self.ss[i][j] += w * v[i] * v[j];
            }
        }
    }

    fn model(&self) -> Option<ColourModel> {
        if self.w <= 0.0 {
            return None;
        }
        let mean = self.s.map(|v| v / self.w);
        let mut cov = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                cov[i][j] = self.ss[i][j] / self.w - mean[i] * mean[j];
            }
        }
        Some(constrain(ColourModel { mean, cov }))
    }
}

fn constrain(mut m: ColourModel) -> ColourModel {
    m.mean[0] = m.mean[0].clamp(HUE_LIMITS.0, HUE_LIMITS.1);
    m.mean[1] = m.mean[1].max(PRIOR.sat_min + 0.02);
    m.bounded()
}

/// Features of the blocks of a line, without the edge blocks that are part floor (the
/// least saturated third, when there are enough).
fn core_features(fix: &LineFix) -> Vec<Feature> {
    let mut f = fix.features.clone();
    if f.len() >= 30 {
        f.sort_by(|a, b| b.sat.total_cmp(&a.sat));
        f.truncate(f.len() * 2 / 3);
    }
    f
}

/// The learnt colour of the line.
#[derive(Clone, Debug)]
pub struct LineColour {
    pub state: ColourState,
    model: Option<ColourModel>,
    learning: Moments,
    learnt_frames: usize,
    /// When the learning started (s), and when a line was last seen.
    started: f64,
    last_seen: f64,
    /// The last frame in which the camera had not found the floor (s), and whether the
    /// latest frame had it: without the floor no line can be placed, so that time does not
    /// count as "no line in view" (the camera's own recalibration drops the floor).
    blind_at: f64,
    floor_ready: bool,
    mismatch: usize,
    /// Why the colour was last (re)learnt, for the website.
    pub reason: &'static str,
    /// The floor colour (raw RGB) seen last, for the swatch.
    floor: [f64; 3],
    pub too_dark: bool,
    /// Set when the model changed in a way worth saving.
    pub dirty: bool,
}

impl LineColour {
    /// Start from a saved model if there is one, or from the prior.
    pub fn new(saved: Option<ColourModel>) -> LineColour {
        let mut c = LineColour {
            state: ColourState::Prior,
            model: None,
            learning: Moments::default(),
            learnt_frames: 0,
            started: f64::NAN,
            last_seen: f64::NAN,
            blind_at: f64::NAN,
            floor_ready: true,
            mismatch: 0,
            reason: "not learnt yet",
            floor: [128.0; 3],
            too_dark: false,
            dirty: false,
        };
        if let Some(m) = saved {
            c.model = Some(constrain(m));
            c.state = ColourState::Learnt;
            c.reason = "loaded from the last run";
        }
        c
    }

    /// Forget the learnt colour and learn it again from the next frames that show the line.
    pub fn reset(&mut self, now: f64) {
        self.model = None;
        self.state = ColourState::Learning;
        self.learning = Moments::default();
        self.learnt_frames = 0;
        self.started = now;
        self.mismatch = 0;
        self.reason = "recalibrating";
        self.dirty = true;
    }

    pub fn model(&self) -> Option<ColourModel> {
        self.model
    }

    /// The colours that count as line now.
    pub fn gate(&self) -> Gate {
        Gate { prior: PRIOR, model: if self.state == ColourState::Learnt { self.model } else { None } }
    }

    pub fn progress(&self) -> f64 {
        match self.state {
            ColourState::Learnt => 1.0,
            ColourState::Prior => 0.0,
            ColourState::Learning => self.learnt_frames as f64 / LEARN_FRAMES as f64,
        }
    }

    /// Take in one frame. `fix`: found with `gate()`. `prior_fix`: found with the prior
    /// alone, when the learnt colour found nothing (None otherwise).
    pub fn update(&mut self, fix: &LineFix, prior_fix: Option<&LineFix>, now: f64) {
        if fix.camera_ready {
            self.floor = fix.floor;
            self.too_dark = fix.floor.iter().sum::<f64>() < 12.0;
        } else {
            self.blind_at = now;
        }
        self.floor_ready = fix.camera_ready;
        if self.started.is_nan() {
            self.started = now;
        }
        let teaches = |f: &LineFix| f.found && f.range >= MIN_RANGE && f.features.len() >= MIN_BLOCKS;
        if fix.found {
            self.last_seen = now;
        }
        match self.state {
            ColourState::Learnt => {
                if teaches(fix) {
                    self.mismatch = 0;
                    self.follow(&core_features(fix));
                } else if let Some(p) = prior_fix.filter(|p| teaches(p) && p.range >= 1.0) {
                    self.last_seen = now;
                    self.mismatch += 1;
                    if self.mismatch >= MISMATCH_FRAMES {
                        // The light changed too much: learn from what is seen now.
                        self.reset(now);
                        self.reason = "the light changed: relearnt";
                        self.learn(p);
                    }
                } else {
                    self.mismatch = 0;
                }
            }
            ColourState::Prior | ColourState::Learning => {
                if teaches(fix) {
                    if self.state == ColourState::Prior {
                        self.state = ColourState::Learning;
                        self.reason = "learnt from the line in view";
                    }
                    self.learn(fix);
                }
            }
        }
    }

    fn learn(&mut self, fix: &LineFix) {
        let f = core_features(fix);
        let w = 1.0 / f.len().max(1) as f64;
        for x in &f {
            self.learning.add(x, w);
        }
        self.learnt_frames += 1;
        if self.learnt_frames >= LEARN_FRAMES {
            self.model = self.learning.model();
            self.state = ColourState::Learnt;
            if self.reason == "recalibrating" {
                self.reason = "recalibrated";
            }
            self.dirty = true;
        }
    }

    /// Follow slow changes: a running average of mean and covariance.
    fn follow(&mut self, f: &[Feature]) {
        let (Some(m), false) = (self.model, f.is_empty()) else { return };
        let mut now = Moments::default();
        for x in f {
            now.add(x, 1.0);
        }
        let Some(cur) = now.model() else { return };
        let a = FOLLOW_RATE;
        let mut out = m;
        for i in 0..3 {
            out.mean[i] = (1.0 - a) * m.mean[i] + a * cur.mean[i];
        }
        // Covariance about the new mean.
        for i in 0..3 {
            for j in 0..3 {
                let dm = (m.mean[i] - out.mean[i]) * (m.mean[j] - out.mean[j]);
                let dc = (cur.mean[i] - out.mean[i]) * (cur.mean[j] - out.mean[j]);
                out.cov[i][j] = (1.0 - a) * (m.cov[i][j] + dm) + a * (cur.cov[i][j] + dc);
            }
        }
        self.model = Some(constrain(out));
    }

    /// The line's colour as the camera sees it now (RGB), for the website.
    pub fn swatch(&self) -> [u8; 3] {
        let m = match (self.model, self.state) {
            (Some(m), ColourState::Learnt) => m.mean,
            _ => [80.0, 0.38, 0.4],
        };
        let bal = Feature { hue: m[0], sat: m[1], lnl: m[2] }.to_balanced();
        [0, 1, 2].map(|i| (bal[i] * self.floor[i]).clamp(0.0, 255.0) as u8)
    }

    /// The calibration in words.
    pub fn describe(&self, now: f64) -> String {
        let dark = if self.too_dark { " It is too dark to see colours: the camera needs more light." } else { "" };
        if self.state != ColourState::Learnt && !self.floor_ready {
            return format!(
                "{}: waiting for the camera to find the floor (the line cannot be placed without it).",
                if self.state == ColourState::Learning { "Learning the line colour" } else { "Not learnt yet" }
            );
        }
        match self.state {
            ColourState::Learnt => {
                let m = self.model.map(|m| m.mean).unwrap_or([0.0; 3]);
                format!(
                    "Line colour {} (hue {:.0}°, saturation {:.2}, {:.1} x as bright as the floor).{dark}",
                    self.reason,
                    m[0],
                    m[1],
                    m[2].exp()
                )
            }
            ColourState::Learning => {
                if self.learnt_frames == 0 && self.quiet(now) >= NO_LINE_AFTER {
                    format!("{NO_LINE_TEXT}: stand the car on the track with the line ahead of it.{dark}")
                } else {
                    format!("Learning the line colour ({} of {} frames).{dark}", self.learnt_frames, LEARN_FRAMES)
                }
            }
            ColourState::Prior => {
                if self.last_seen.is_nan() && self.quiet(now) >= NO_LINE_AFTER {
                    format!("{NO_LINE_TEXT} (the colour is not learnt yet): stand the car on the track with the line ahead of it.{dark}")
                } else {
                    format!("Not learnt yet: looking for a yellow line.{dark}")
                }
            }
        }
    }

    /// True when the last reset found nothing to learn from for `NO_LINE_AFTER` seconds.
    pub fn no_line_in_view(&self, now: f64) -> bool {
        self.state != ColourState::Learnt && self.learnt_frames == 0 && self.floor_ready && (self.last_seen.is_nan() || self.last_seen < self.started) && self.quiet(now) >= NO_LINE_AFTER
    }

    /// Seconds without a line since the learning started, the line was last seen, or the
    /// camera last had no floor, whichever was latest.
    fn quiet(&self, now: f64) -> f64 {
        let mut from = self.started;
        for t in [self.last_seen, self.blind_at] {
            if t > from {
                from = t;
            }
        }
        now - from
    }

    pub fn to_json(&self) -> Option<Value> {
        let m = self.model.filter(|_| self.state == ColourState::Learnt)?;
        Some(json!({ "hue": m.mean[0], "sat": m.mean[1], "lnl": m.mean[2], "cov": m.cov }))
    }

    pub fn from_json(v: &Value) -> Option<ColourModel> {
        let f = |k: &str| v.get(k).and_then(Value::as_f64);
        let mean = [f("hue")?, f("sat")?, f("lnl")?];
        let rows = v.get("cov")?.as_array()?;
        let mut cov = [[0.0; 3]; 3];
        for i in 0..3 {
            let r = rows.get(i)?.as_array()?;
            for j in 0..3 {
                cov[i][j] = r.get(j)?.as_f64()?;
            }
        }
        (mean.iter().all(|x| x.is_finite()) && (HUE_LIMITS.0..=HUE_LIMITS.1).contains(&mean[0])).then_some(ColourModel { mean, cov })
    }

    pub fn load(path: &Path) -> Option<ColourModel> {
        LineColour::from_json(&serde_json::from_str(&std::fs::read_to_string(path).ok()?).ok()?)
    }

    /// Write atomically; a colour not learnt removes the file.
    pub fn save(&self, path: &Path) -> std::io::Result<()> {
        let Some(v) = self.to_json() else {
            return match std::fs::remove_file(path) {
                Err(e) if e.kind() != std::io::ErrorKind::NotFound => Err(e),
                _ => Ok(()),
            };
        };
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir)?;
        }
        let tmp = path.with_extension("json.tmp");
        std::fs::write(&tmp, serde_json::to_string_pretty(&v).unwrap_or_default() + "\n")?;
        std::fs::rename(&tmp, path)
    }
}

/// The line finding of one camera: the colour, and the line of the frame before.
#[derive(Clone, Debug)]
pub struct LineTracker {
    pub colour: LineColour,
    pub params: LineParams,
    prev: Option<Vec<(f64, f64)>>,
    prev_at: f64,
}

impl LineTracker {
    pub fn new(saved: Option<ColourModel>, params: LineParams) -> LineTracker {
        LineTracker { colour: LineColour::new(saved), params, prev: None, prev_at: f64::NEG_INFINITY }
    }

    /// Find the line in one frame and learn from it. `now`: seconds (any origin).
    pub fn process(&mut self, rgb: &[u8], w: usize, h: usize, depth: Option<DepthImage>, cal: &CameraCalibration, now: f64) -> LineFix {
        // A line remembered from more than a second ago says nothing about this frame.
        if now - self.prev_at > 1.0 {
            self.prev = None;
        }
        let gate = self.colour.gate();
        let fix = find_line(rgb, w, h, depth, cal, &gate, self.prev.as_deref(), &self.params);
        let prior_fix = (!fix.found && gate.model.is_some() && fix.camera_ready).then(|| find_line(rgb, w, h, depth, cal, &Gate { prior: PRIOR, model: None }, self.prev.as_deref(), &self.params));
        self.colour.update(&fix, prior_fix.as_ref(), now);
        // While the colour is being relearnt after a change of light, the prior's line
        // is the line.
        let fix = match prior_fix {
            Some(p) if p.found && self.colour.state != ColourState::Learnt || p.found && p.range >= 1.5 => p,
            _ => fix,
        };
        if fix.found {
            self.prev = Some(fix.points.clone());
            self.prev_at = now;
        }
        fix
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::track_line::testimg::*;

    fn frame(paint: Paint, light: Light, seed: u64) -> Vec<u8> {
        render(&camera(), ASPHALT, paint, light, &no_shade, seed)
    }

    /// Frames until the colour is learnt (at 15 frames a second).
    fn learn(t: &mut LineTracker, paint: Paint, light: Light, start: f64) -> (usize, f64) {
        for i in 0..60 {
            let now = start + i as f64 / 15.0;
            t.process(&frame(paint, light, 100 + i as u64), W, H, None, &camera(), now);
            if t.colour.state == ColourState::Learnt {
                return (i + 1, now - start);
            }
        }
        panic!("not learnt in 60 frames: {}", t.colour.describe(start + 4.0));
    }

    #[test]
    fn learns_from_cold_by_day_and_relearns_at_night_when_asked() {
        let line = dashed(|_| 0.1, 0.05, 0.3, 0.3, YELLOW);
        let mut t = LineTracker::new(None, LineParams::default());
        assert_eq!(t.colour.state, ColourState::Prior);
        let (n, secs) = learn(&mut t, &line, DAY, 0.0);
        let day = t.colour.model().unwrap();
        assert!((75.0..90.0).contains(&day.mean[0]), "{day:?}");
        eprintln!("learnt by day from cold in {n} frames ({secs:.2} s): {}", t.colour.describe(secs));
        // Night: sodium light, dim and noisy. The button.
        for (name, light) in [("sodium", SODIUM), ("led", LED_NIGHT), ("lamp", LAMP)] {
            let night = Light { tint: light.tint.map(|c| c * 0.5), ..light };
            t.colour.reset(10.0);
            assert_eq!(t.colour.state, ColourState::Learning);
            let (n, secs) = learn(&mut t, &line, night, 10.0);
            assert!(secs < 2.0, "{name}: {secs} s");
            let fix = t.process(&frame(&line, night, 7), W, H, None, &camera(), 20.0);
            assert!(fix.found && (fix.offset - 0.1).abs() < 0.04, "{name}: {fix:?}");
            eprintln!("{name}: recalibrated in {n} frames ({secs:.2} s): {}", t.colour.describe(20.0));
        }
    }

    #[test]
    fn a_day_calibration_still_finds_the_line_at_night_or_relearns_by_itself() {
        let line = dashed(|_| -0.05, 0.05, 0.3, 0.3, YELLOW);
        let mut t = LineTracker::new(None, LineParams::default());
        learn(&mut t, &line, DAY, 0.0);
        let mut found = 0;
        for i in 0..30 {
            let night = Light { tint: SODIUM.tint.map(|c| c * 0.5), noise: 8.0, ..SODIUM };
            let fix = t.process(&frame(&line, night, 200 + i), W, H, None, &camera(), 10.0 + i as f64 / 15.0);
            found += fix.found as usize;
        }
        // Every frame either finds it with the day colour, or through the prior while
        // the colour is relearnt.
        assert_eq!(found, 30, "{}", t.colour.describe(12.0));
        assert_eq!(t.colour.state, ColourState::Learnt);
    }

    #[test]
    fn says_so_when_there_is_no_line_to_learn_from() {
        let mut t = LineTracker::new(None, LineParams::default());
        t.colour.reset(0.0);
        let empty = |_: f64, _: f64| None;
        for i in 0..60 {
            t.process(&frame(&empty, DAY, i), W, H, None, &camera(), i as f64 / 15.0);
        }
        assert!(t.colour.no_line_in_view(4.0));
        assert!(t.colour.describe(4.0).contains("No yellow line in view"), "{}", t.colour.describe(4.0));
        // An orange stripe is no line to learn from either.
        let orange = |x: f64, y: f64| (y.abs() < 0.03 && x < 4.0).then_some([250.0, 100.0, 10.0]);
        for i in 0..30 {
            t.process(&frame(&orange, DAY, i), W, H, None, &camera(), 4.0 + i as f64 / 15.0);
        }
        assert!(t.colour.no_line_in_view(6.0));
        // Then the car is put on the track.
        let line = dashed(|_| 0.0, 0.05, 0.3, 0.3, YELLOW);
        let (_, secs) = learn(&mut t, &line, DAY, 7.0);
        assert!(secs < 1.5 && !t.colour.no_line_in_view(9.0));
    }

    #[test]
    fn waiting_for_the_floor_is_not_no_line() {
        // Both recalibrate buttons pressed at once: the camera's drops the floor for a few
        // seconds, and the line colour must say it waits for the floor, not that there is
        // no line, and then learn as soon as the floor is back.
        let mut t = LineTracker::new(None, LineParams::default());
        t.colour.reset(0.0);
        let line = dashed(|_| 0.0, 0.05, 0.3, 0.3, YELLOW);
        let blind = CameraCalibration { ground_fits: 0, ..camera() };
        for i in 0..75 {
            t.process(&frame(&line, DAY, i), W, H, None, &blind, i as f64 / 15.0);
        }
        assert!(!t.colour.no_line_in_view(5.0));
        assert!(t.colour.describe(5.0).contains("waiting for the camera to find the floor"), "{}", t.colour.describe(5.0));
        let (_, secs) = learn(&mut t, &line, DAY, 5.0);
        assert!(secs < 1.5 && t.colour.state == ColourState::Learnt, "{secs}");
        // With the floor found and no line, "no line" comes NO_LINE_AFTER s after the floor.
        t.colour.reset(10.0);
        for i in 0..30 {
            t.process(&frame(&line, DAY, i), W, H, None, &blind, 10.0 + i as f64 / 15.0);
        }
        let empty = |_: f64, _: f64| None;
        for i in 0..60 {
            t.process(&frame(&empty, DAY, i), W, H, None, &camera(), 12.0 + i as f64 / 15.0);
        }
        assert!(!t.colour.no_line_in_view(14.5) && t.colour.no_line_in_view(15.9));
    }

    #[test]
    fn never_drifts_onto_orange_and_learning_a_shade_keeps_other_yellows_out() {
        // A mustard line learnt; then for a long time orange-ish light makes it look amber.
        let mustard = [200.0, 160.0, 40.0];
        let line = dashed(|_| 0.0, 0.05, 0.3, 0.3, mustard);
        let mut t = LineTracker::new(None, LineParams::default());
        learn(&mut t, &line, DAY, 0.0);
        let amber = dashed(|_| 0.0, 0.05, 0.3, 0.3, [235.0, 140.0, 20.0]);
        for i in 0..300 {
            t.process(&frame(&amber, DAY, i), W, H, None, &camera(), 5.0 + i as f64 / 15.0);
        }
        let m = t.colour.model().unwrap();
        assert!(m.mean[0] >= HUE_LIMITS.0, "{m:?}");
        // Learnt a pale line: a saturated yellow stripe beside it (a different paint,
        // a strap) is no longer line, though the prior would take it.
        let pale = [240.0, 228.0, 150.0];
        let both = move |x: f64, y: f64| -> Option<[f64; 3]> {
            if (y - 0.0).abs() < 0.025 && x.rem_euclid(0.6) < 0.3 {
                Some(pale)
            } else if (y + 0.5).abs() < 0.03 {
                Some([250.0, 210.0, 0.0])
            } else {
                None
            }
        };
        let pale_only = dashed(|_| 0.0, 0.05, 0.3, 0.3, pale);
        let mut t = LineTracker::new(None, LineParams::default());
        learn(&mut t, &pale_only, DAY, 0.0);
        let g = t.colour.gate();
        let saturated = Feature::from_balanced([250.0 / 95.0, 210.0 / 95.0, 0.5 / 100.0]).unwrap();
        assert!(PRIOR.admits(&saturated) && !g.admits(&saturated), "{:?} {saturated:?}", g.model);
        let fix = t.process(&frame(&both, DAY, 3), W, H, None, &camera(), 10.0);
        assert!(fix.found && fix.offset.abs() < 0.05, "{}", fix.offset);
    }

    #[test]
    fn follows_light_that_changes_slowly_without_a_press() {
        let line = dashed(|x| 0.03 * x, 0.05, 0.3, 0.3, YELLOW);
        let mut t = LineTracker::new(None, LineParams::default());
        learn(&mut t, &line, DAY, 0.0);
        // Dusk over 20 s: from daylight to dim sodium light.
        let n = 300;
        let mut found = 0;
        for i in 0..n {
            let k = i as f64 / n as f64;
            let tint = [0, 1, 2].map(|c| (1.0 - k) + k * SODIUM.tint[c] * 0.45);
            let light = Light { tint, noise: 2.0 + 7.0 * k, desat: SODIUM.desat * k };
            let fix = t.process(&frame(&line, light, 300 + i as u64), W, H, None, &camera(), 5.0 + i as f64 / 15.0);
            found += fix.found as usize;
        }
        assert!(found >= n - 2, "{found} of {n}");
        assert_eq!(t.colour.state, ColourState::Learnt);
        assert_eq!(t.colour.reason, "learnt from the line in view", "no relearning needed");
    }

    #[test]
    fn saved_and_loaded() {
        let line = dashed(|_| 0.0, 0.05, 0.3, 0.3, YELLOW);
        let mut t = LineTracker::new(None, LineParams::default());
        learn(&mut t, &line, DAY, 0.0);
        let dir = std::env::temp_dir().join(format!("robocar-line-colour-{}", std::process::id()));
        let path = dir.join("line.json");
        t.colour.save(&path).unwrap();
        let m = LineColour::load(&path).unwrap();
        assert!((m.mean[0] - t.colour.model().unwrap().mean[0]).abs() < 1e-9);
        let loaded = LineColour::new(Some(m));
        assert_eq!(loaded.state, ColourState::Learnt);
        let sw = loaded.swatch();
        assert!(sw[0] > sw[2] && sw[1] > sw[2], "{sw:?}");
        let mut c = loaded.clone();
        c.reset(0.0);
        c.save(&path).unwrap();
        assert!(!path.exists());
        let _ = std::fs::remove_dir_all(dir);
    }
}
