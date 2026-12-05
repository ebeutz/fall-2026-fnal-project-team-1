//! A heading from the phone's magnetometer, for when the GPS course cannot give one: before
//! the car has moved, and slow.
//!
//! The field is taken in the car's level frame (`inertial::LevelFrame`, which uses gravity:
//! tilt compensation) so only its horizontal part gives the heading. Three things make a
//! raw magnetometer on a car useless and are dealt with here:
//!
//! * **The car's and the phone's own magnetism** (hard iron: the motor's magnets, steel
//!   screws, the phone's speaker) adds a field that turns with the car. It is learned while
//!   the car turns a full circle (or several partial ones, any time): the readings, sorted
//!   by the gyroscope's heading, lie on a circle whose centre is that field. It is kept
//!   across restarts (`offset`/`set_offset`, saved by the app) and learned again by
//!   `restart_calibration` (the website's "calibrate compass"). Until it is known the
//!   compass gives no heading. Soft iron (the field bent
//!   into an ellipse) is not modelled: on a small car with the phone away from steel it is
//!   a few degrees, and the gate below catches worse.
//! * **Magnetic north is not true north**: the declination where the car is comes from the
//!   World Magnetic Model (Android's GeomagneticField, given as a [`Reference`]); it is
//!   11° east in San Diego.
//! * **Disturbances**: the motor's and the battery's currents, steel and rebar in the
//!   ground, parked cars. A reading counts only when its strength and its dip agree with
//!   the model's for the place, and when it turned as the gyroscope did over the last two
//!   seconds. Its weight falls with the motor current and with speed, where the GPS course
//!   is the better measurement anyway (the estimator gates it against the heading too).

use crate::wrap_pi;
use std::collections::VecDeque;
use std::f64::consts::{FRAC_PI_2, TAU};

/// The earth's field where the car is (from the World Magnetic Model).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reference {
    /// Magnetic north east of true north, rad.
    pub declination: f64,
    /// Angle below the horizontal, rad.
    pub inclination: f64,
    /// Total intensity, µT.
    pub strength: f64,
}

/// How a compass heading is judged.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CompassParams {
    /// A reading whose strength is off the model's by more than this fraction is disturbed.
    pub max_strength_error: f64,
    /// ... or whose horizontal part (the part that gives the heading) is off by more than
    /// this fraction ...
    pub max_horizontal_error: f64,
    /// ... or whose dip is off by more than this, rad.
    pub max_dip_error: f64,
    /// Heading error (1 sigma, rad) when calibrated and undisturbed.
    pub sigma: f64,
    /// Added per amp of motor current, rad.
    pub sigma_per_amp: f64,
    /// Added per m/s of speed, rad.
    pub sigma_per_speed: f64,
}

impl Default for CompassParams {
    fn default() -> Self {
        CompassParams { max_strength_error: 0.15, max_horizontal_error: 0.10, max_dip_error: 5f64.to_radians(), sigma: 4f64.to_radians(), sigma_per_amp: 1f64.to_radians(), sigma_per_speed: 3f64.to_radians() }
    }
}

/// Sectors of the gyroscope's heading in which readings are gathered for the calibration.
const BINS: usize = 36;
/// Sectors needed before a calibration is fitted (300°).
const BINS_NEEDED: usize = 30;
/// Readings are averaged over this long before they become a heading, s.
const AVERAGE: f64 = 0.2;

/// The state of the compass, for the screen and the website.
#[derive(Clone, Debug, PartialEq)]
pub enum Quality {
    /// No magnetometer readings.
    None,
    /// No reference field yet (no GPS fix).
    NoReference,
    /// Not calibrated: how much of a circle has been turned, 0..1.
    Uncalibrated(f64),
    /// Disturbed: the reason.
    Disturbed(String),
    /// Good, to this many radians (1 sigma).
    Good(f64),
}

impl Quality {
    pub fn describe(&self) -> String {
        match self {
            Quality::None => "compass: none".into(),
            Quality::NoReference => "compass: waiting for a GPS fix (declination)".into(),
            Quality::Uncalibrated(f) => format!("compass: not calibrated, turn a full circle ({:.0}% done)", 100.0 * f),
            Quality::Disturbed(why) => format!("compass: disturbed ({why})"),
            Quality::Good(s) => format!("compass: good, ±{:.0}°", s.to_degrees()),
        }
    }
}

#[derive(Clone, Debug)]
pub struct Compass {
    pub params: CompassParams,
    reference: Option<Reference>,
    /// The hard-iron field in the level frame, µT, once learned.
    offset: Option<[f64; 3]>,
    /// Whether `offset` was learned since the last call of `take_learned`.
    learned: bool,
    /// The heading by the gyroscope alone (rad, arbitrary zero).
    gyro_heading: f64,
    gyro_at: Option<f64>,
    /// Calibration: per sector the sum of the readings and their count.
    bins: [([f64; 3], u32); BINS],
    /// Readings of the current averaging window (t, field, gyro heading).
    window: Vec<(f64, [f64; 3], f64)>,
    /// Recent headings (t, compass heading, gyro heading) for the gyro check.
    recent: VecDeque<(f64, f64, f64)>,
    quality: Quality,
}

impl Compass {
    pub fn new(params: CompassParams) -> Compass {
        Compass {
            params,
            reference: None,
            offset: None,
            learned: false,
            gyro_heading: 0.0,
            gyro_at: None,
            bins: [([0.0; 3], 0); BINS],
            window: Vec::new(),
            recent: VecDeque::new(),
            quality: Quality::None,
        }
    }

    pub fn set_reference(&mut self, r: Reference) {
        if r.strength.is_finite() && r.strength > 0.0 && r.declination.is_finite() && r.inclination.is_finite() {
            self.reference = Some(r);
        }
    }

    pub fn reference(&self) -> Option<Reference> {
        self.reference
    }

    /// The hard-iron offset (level frame, µT), if known.
    pub fn offset(&self) -> Option<[f64; 3]> {
        self.offset
    }

    /// A saved offset (from a file).
    pub fn set_offset(&mut self, o: [f64; 3]) {
        if o.iter().all(|v| v.is_finite()) {
            self.offset = Some(o);
        }
    }

    /// The offset if it was learned since the last call (to be saved).
    pub fn take_learned(&mut self) -> Option<[f64; 3]> {
        if std::mem::take(&mut self.learned) {
            self.offset
        } else {
            None
        }
    }

    /// Forget the offset and learn it again (turn a full circle).
    pub fn restart_calibration(&mut self) {
        self.offset = None;
        self.bins = [([0.0; 3], 0); BINS];
    }

    pub fn quality(&self) -> &Quality {
        &self.quality
    }

    /// The gyroscope's yaw rate (rad/s, its bias removed if known) at `t`.
    pub fn on_gyro(&mut self, t: f64, rate: f64) {
        if let Some(t0) = self.gyro_at {
            let dt = (t - t0).clamp(0.0, 0.1);
            if rate.is_finite() {
                self.gyro_heading = wrap_pi(self.gyro_heading + rate * dt);
            }
        }
        self.gyro_at = Some(t);
    }

    /// A magnetometer reading in the level frame (µT) at `t`, with the motor current (A)
    /// and the car's speed (m/s) then. Every `AVERAGE` seconds: a heading (rad, counter-
    /// clockwise from east, true north) and its variance, when it can be trusted.
    pub fn on_field(&mut self, t: f64, field: [f64; 3], motor_current: f64, speed: f64) -> Option<(f64, f64)> {
        if !field.iter().all(|v| v.is_finite()) {
            return None;
        }
        // Learn the hard iron from readings with the motor (nearly) off.
        if motor_current.abs() < 2.0 && self.gyro_at.is_some() {
            let bin = (((self.gyro_heading + std::f64::consts::PI) / TAU * BINS as f64) as usize).min(BINS - 1);
            let b = &mut self.bins[bin];
            for (k, v) in field.iter().enumerate() {
                b.0[k] += v;
            }
            b.1 += 1;
            self.try_calibrate();
        }
        self.window.push((t, field, self.gyro_heading));
        if t - self.window[0].0 < AVERAGE {
            return None;
        }
        let n = self.window.len() as f64;
        let mut m = [0.0; 3];
        for (_, f, _) in &self.window {
            for k in 0..3 {
                m[k] += f[k] / n;
            }
        }
        let gyro = self.window.last().map_or(0.0, |w| w.2);
        self.window.clear();
        self.heading(t, m, gyro, motor_current, speed)
    }

    fn heading(&mut self, t: f64, raw: [f64; 3], gyro: f64, current: f64, speed: f64) -> Option<(f64, f64)> {
        let Some(r) = self.reference else {
            self.quality = Quality::NoReference;
            return None;
        };
        let calibrated = self.offset.is_some();
        let o = self.offset.unwrap_or([0.0; 3]);
        let m = [raw[0] - o[0], raw[1] - o[1], raw[2] - o[2]];
        let h = m[0].hypot(m[1]);
        let strength = (h * h + m[2] * m[2]).sqrt();
        let dip = (-m[2]).atan2(h);
        let p = self.params;
        let strength_err = (strength - r.strength).abs() / r.strength;
        // North in the car's frame is at atan2(left, forward), counter-clockwise from the
        // car's axis; magnetic north is at 90° minus the declination from east.
        let yaw = wrap_pi(FRAC_PI_2 - r.declination - m[1].atan2(m[0]));
        self.recent.push_back((t, yaw, gyro));
        while self.recent.front().is_some_and(|x| x.0 < t - 2.0) {
            self.recent.pop_front();
        }
        if strength_err > p.max_strength_error {
            self.quality = if calibrated {
                Quality::Disturbed(format!("field {strength:.0} µT, expected {:.0}", r.strength))
            } else {
                Quality::Uncalibrated(self.progress())
            };
            return None;
        }
        let h_ref = r.strength * r.inclination.cos();
        if (h - h_ref).abs() > p.max_horizontal_error * h_ref {
            self.quality = Quality::Disturbed(format!("horizontal field {h:.0} µT, expected {h_ref:.0}"));
            return None;
        }
        if (dip - r.inclination).abs() > p.max_dip_error {
            self.quality = Quality::Disturbed(format!("dip {:.0}°, expected {:.0}°", dip.to_degrees(), r.inclination.to_degrees()));
            return None;
        }
        // Turned as the gyroscope did over the last 2 s.
        if let Some(&(t0, y0, g0)) = self.recent.front() {
            if t - t0 > 1.0 && wrap_pi((yaw - y0) - (gyro - g0)).abs() > 8f64.to_radians() {
                self.quality = Quality::Disturbed("does not turn with the gyroscope".into());
                return None;
            }
        }
        // Not calibrated: not used, even within the gates. A phone's own hard iron is as
        // strong as the earth's horizontal field, and in some headings it leaves the
        // strength and the dip about right while turning the heading by tens of degrees.
        if !calibrated {
            self.quality = Quality::Uncalibrated(self.progress());
            return None;
        }
        let sigma = p.sigma + p.sigma_per_amp * current.abs().min(50.0) + p.sigma_per_speed * speed.abs();
        self.quality = Quality::Good(sigma);
        Some((yaw, sigma * sigma))
    }

    /// How much of a circle the calibration has seen, 0..1.
    pub fn progress(&self) -> f64 {
        self.bins.iter().filter(|b| b.1 > 0).count() as f64 / BINS_NEEDED as f64
    }

    /// With readings all round, fit the circle they lie on (Kåsa's algebraic fit of the
    /// sectors' means): its centre is the horizontal hard iron, and the vertical part is
    /// what the mean vertical reading has over the model's.
    fn try_calibrate(&mut self) {
        let means: Vec<[f64; 3]> = self.bins.iter().filter(|b| b.1 >= 3).map(|b| [b.0[0] / b.1 as f64, b.0[1] / b.1 as f64, b.0[2] / b.1 as f64]).collect();
        if means.len() < BINS_NEEDED {
            return;
        }
        // x² + y² = 2a x + 2b y + c: least squares for (a, b, c).
        let mut ata = [[0.0f64; 3]; 3];
        let mut atb = [0.0f64; 3];
        for m in &means {
            let row = [2.0 * m[0], 2.0 * m[1], 1.0];
            let rhs = m[0] * m[0] + m[1] * m[1];
            for i in 0..3 {
                for j in 0..3 {
                    ata[i][j] += row[i] * row[j];
                }
                atb[i] += row[i] * rhs;
            }
        }
        let Some(sol) = solve3(ata, atb) else { return };
        let (a, b) = (sol[0], sol[1]);
        let radius = (sol[2] + a * a + b * b).max(0.0).sqrt();
        let mean_up = means.iter().map(|m| m[2]).sum::<f64>() / means.len() as f64;
        let up = match self.reference {
            Some(r) => {
                // The circle's radius is the horizontal intensity, if this is the earth's
                // field and not a disturbance turned along.
                let h = r.strength * r.inclination.cos();
                if (radius - h).abs() > 0.25 * h {
                    self.bins = [([0.0; 3], 0); BINS];
                    return;
                }
                mean_up + r.strength * r.inclination.sin()
            }
            None => 0.0,
        };
        self.offset = Some([a, b, up]);
        self.learned = true;
        self.bins = [([0.0; 3], 0); BINS];
    }
}

fn solve3(a: [[f64; 3]; 3], b: [f64; 3]) -> Option<[f64; 3]> {
    let det = |m: &[[f64; 3]; 3]| m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    let d = det(&a);
    if !(d.abs() > 1e-9) {
        return None;
    }
    let mut out = [0.0; 3];
    for (k, o) in out.iter_mut().enumerate() {
        let mut m = a;
        for i in 0..3 {
            m[i][k] = b[i];
        }
        *o = det(&m) / d;
    }
    Some(out)
}

/// The field a calibrated magnetometer reads in the level frame of a car heading `yaw`
/// (counter-clockwise from east) in the reference field: for tests and the simulation.
pub fn field_for(r: &Reference, yaw: f64) -> [f64; 3] {
    let h = r.strength * r.inclination.cos();
    // Magnetic north's direction, counter-clockwise from the car's axis.
    let a = FRAC_PI_2 - r.declination - yaw;
    [h * a.cos(), h * a.sin(), -r.strength * r.inclination.sin()]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn san_diego() -> Reference {
        Reference { declination: 11f64.to_radians(), inclination: 58f64.to_radians(), strength: 45.0 }
    }

    /// Turn the car a full circle at 0.5 rad/s, readings at 50 Hz.
    fn turn(c: &mut Compass, t0: f64, yaw0: f64, offset: [f64; 3]) -> (f64, f64) {
        let r = san_diego();
        let mut t = t0;
        let mut yaw = yaw0;
        while t < t0 + TAU / 0.5 + 1.0 {
            c.on_gyro(t, 0.5);
            let f = field_for(&r, yaw);
            c.on_field(t, [f[0] + offset[0], f[1] + offset[1], f[2] + offset[2]], 0.0, 0.0);
            t += 0.02;
            yaw += 0.5 * 0.02;
        }
        (t, yaw)
    }

    #[test]
    fn a_calibrated_compass_gives_the_true_heading() {
        for yaw in [0.0, 1.0, -2.0, 3.0] {
            let mut c = Compass::new(CompassParams::default());
            c.set_reference(san_diego());
            c.set_offset([0.0; 3]);
            let mut got = None;
            for k in 0..20 {
                c.on_gyro(k as f64 * 0.02, 0.0);
                got = got.or(c.on_field(k as f64 * 0.02, field_for(&san_diego(), yaw), 0.0, 0.0));
            }
            let (h, var) = got.unwrap();
            assert!(wrap_pi(h - yaw).abs() < 1e-6, "{h} {yaw}");
            assert!((var.sqrt() - 4f64.to_radians()).abs() < 1e-9);
        }
    }

    #[test]
    fn the_hard_iron_is_learned_in_a_circle() {
        let mut c = Compass::new(CompassParams::default());
        c.set_reference(san_diego());
        let offset = [18.0, -7.0, 5.0];
        // Before: the offset makes the field too strong at times; not used or uncalibrated.
        let (t, yaw) = turn(&mut c, 0.0, 0.3, offset);
        let o = c.take_learned().expect("learned in one circle");
        assert!((0..3).all(|k| (o[k] - offset[k]).abs() < 0.5), "{o:?}");
        // After: a heading to a degree.
        let mut got = None;
        for k in 0..20 {
            let f = field_for(&san_diego(), yaw);
            c.on_gyro(t + k as f64 * 0.02, 0.0);
            got = got.or(c.on_field(t + k as f64 * 0.02, [f[0] + offset[0], f[1] + offset[1], f[2] + offset[2]], 0.0, 0.0));
        }
        let (h, _) = got.unwrap();
        assert!(wrap_pi(h - yaw).abs() < 1f64.to_radians(), "{} {}", h, yaw);
        assert!(matches!(c.quality(), Quality::Good(_)));
    }

    #[test]
    fn disturbances_are_not_used() {
        let mut c = Compass::new(CompassParams::default());
        c.set_reference(san_diego());
        c.set_offset([0.0; 3]);
        let f = field_for(&san_diego(), 0.5);
        // Steel nearby: 20 µT more along the car's axis.
        let mut got = None;
        for k in 0..20 {
            c.on_gyro(k as f64 * 0.02, 0.0);
            got = got.or(c.on_field(k as f64 * 0.02, [f[0] + 20.0, f[1], f[2]], 0.0, 0.0));
        }
        assert!(got.is_none());
        assert!(matches!(c.quality(), Quality::Disturbed(_)), "{:?}", c.quality());
        // A field that swings while the gyroscope says the car stands.
        let mut c = Compass::new(CompassParams::default());
        c.set_reference(san_diego());
        c.set_offset([0.0; 3]);
        let mut used_late = false;
        for k in 0..200 {
            let t = k as f64 * 0.02;
            c.on_gyro(t, 0.0);
            let yaw = 0.5 + 0.6 * (t / 4.0).min(1.0);
            if c.on_field(t, field_for(&san_diego(), yaw), 0.0, 0.0).is_some() {
                used_late |= t > 2.5 && t < 4.0;
            }
        }
        assert!(!used_late);
        // Motor current makes it less trusted.
        let mut c = Compass::new(CompassParams::default());
        c.set_reference(san_diego());
        c.set_offset([0.0; 3]);
        let mut var = 0.0;
        for k in 0..20 {
            c.on_gyro(k as f64 * 0.02, 0.0);
            if let Some((_, v)) = c.on_field(k as f64 * 0.02, field_for(&san_diego(), 0.0), 10.0, 0.0) {
                var = v;
            }
        }
        assert!((var.sqrt() - 14f64.to_radians()).abs() < 1e-6, "{}", var.sqrt().to_degrees());
    }

    #[test]
    fn nothing_without_a_reference() {
        let mut c = Compass::new(CompassParams::default());
        for k in 0..20 {
            assert!(c.on_field(k as f64 * 0.02, [20.0, 0.0, -38.0], 0.0, 0.0).is_none());
        }
        assert_eq!(c.quality(), &Quality::NoReference);
    }
}
