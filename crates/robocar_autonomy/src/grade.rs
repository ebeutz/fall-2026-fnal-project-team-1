//! The road's slope, from the phone's barometer and its tilt.
//!
//! Two measurements, each poor alone:
//!
//! * **The barometer** gives height: about 0.12 hPa per metre near sea level. A phone's
//!   sensor is noisy (±0.1 hPa, a metre) and drifts with the weather and with the air
//!   rushing past a moving car, but over a few seconds its changes are good to a few
//!   centimetres. The slope is the height gained over the last `WINDOW` metres driven
//!   (by odometry), taken only when those metres took less than half a minute. Slow, and
//!   only while driving, but it knows where level is.
//! * **The tilt** (the camera's pitch from gravity) changes at once with the slope, but
//!   it is the phone's tilt in its mount plus the slope, and nothing tells the two apart
//!   at rest. It is read only at steady speed (a car speeding up or braking tilts the
//!   measured gravity).
//!
//! Together: the mount's tilt is learned as the tilt minus the barometer's slope,
//! averaged over the distance driven, where the tilt stayed the same over the barometer's
//! whole window (on a slope that changes, the barometer's slope is the window's average and
//! the tilt the slope here); after that the slope is the tilt less the mount's tilt, at
//! once. Without a barometer the slope is not known (the screen says so): the
//! tilt alone cannot be trusted, it would take a phone mounted 5° down for a hill.
//!
//! The safety governor brakes earlier downhill (gravity takes from the brakes), the stall
//! watch waits longer uphill, and the odometry counts horizontal distance.

use std::collections::VecDeque;

/// The slope is the height change over this many metres of driving.
pub const WINDOW: f64 = 8.0;
/// Metres of barometer slopes needed before the mount's tilt is trusted.
const MOUNT_DISTANCE: f64 = 15.0;
/// The mount's tilt is averaged over about this many metres.
const MOUNT_AVERAGE: f64 = 40.0;

/// Height (m) above the level where the pressure is `p0` (hPa), by the international
/// barometric formula: only differences of it mean anything.
pub fn height(p: f64, p0: f64) -> f64 {
    44330.0 * (1.0 - (p / p0).powf(1.0 / 5.255))
}

#[derive(Clone, Debug, Default)]
pub struct Grade {
    p0: Option<f64>,
    /// Low-passed height and when.
    h: Option<(f64, f64)>,
    /// Distance driven (odometry), the height there, when, and the tilt then (NaN: not
    /// known), every half metre.
    profile: VecDeque<(f64, f64, f64, f64)>,
    travelled: f64,
    baro: Option<(f64, f64)>,
    /// Low-passed tilt (rad, camera down positive) and when; whether it is steady.
    tilt: Option<(f64, f64)>,
    steady: bool,
    /// The mount's tilt: the sums of tilt-plus-slope times distance and of the distance,
    /// both fading over `MOUNT_AVERAGE` m (a weighted mean of the last 40 m or so).
    mount_sum: (f64, f64),
    mount_distance: f64,
    have_barometer: bool,
}

impl Grade {
    pub fn new() -> Grade {
        Grade::default()
    }

    /// A pressure reading, hPa.
    pub fn on_pressure(&mut self, t: f64, hpa: f64) {
        if !(hpa > 300.0 && hpa < 1200.0) {
            return;
        }
        self.have_barometer = true;
        let p0 = *self.p0.get_or_insert(hpa);
        let h = height(hpa, p0);
        self.h = Some(match self.h {
            Some((old, t0)) => {
                let a = 1.0 - (-(t - t0).clamp(0.0, 1.0) / 1.0).exp();
                (old + a * (h - old), t)
            }
            None => (h, t),
        });
    }

    /// The camera's pitch (rad, down positive) at `t`.
    pub fn on_tilt(&mut self, t: f64, pitch: f64) {
        if !pitch.is_finite() {
            return;
        }
        self.tilt = Some(match self.tilt {
            Some((old, t0)) => {
                let a = 1.0 - (-(t - t0).clamp(0.0, 1.0) / 0.5).exp();
                (old + a * (pitch - old), t)
            }
            None => (pitch, t),
        });
    }

    /// The car drove `ds` m (odometry, + forwards) at `t`, accelerating at `accel` m/s².
    pub fn on_travel(&mut self, t: f64, ds: f64, accel: f64) {
        self.steady = accel.abs() < 0.3;
        if !ds.is_finite() || ds == 0.0 {
            return;
        }
        self.travelled += ds.abs();
        let Some((h, _)) = self.h else { return };
        if self.profile.back().is_none_or(|p| self.travelled - p.0 >= 0.5) {
            // Height per forward metre: reversing, the height comes the other way.
            let tilt = self.tilt.map_or(f64::NAN, |x| x.0);
            self.profile.push_back((self.travelled, h * ds.signum(), t, tilt));
        }
        while self.profile.len() > 2 && self.travelled - self.profile[1].0 >= WINDOW {
            self.profile.pop_front();
        }
        let (d0, h0, t0, _) = self.profile[0];
        let run = self.travelled - d0;
        if run >= WINDOW && t - t0 < 30.0 {
            let slope = (h * ds.signum() - h0) / run;
            self.baro = Some((slope.clamp(-0.4, 0.4), t));
            // Learn the mount's tilt: the camera looks down by the mount's tilt less the
            // slope (uphill raises the nose).
            // Only where the slope stayed the same over the window (within a degree).
            let tilts = self.profile.iter().map(|p| p.3);
            let (lo, hi) = tilts.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| (lo.min(x), hi.max(x)));
            let same = hi - lo < 1f64.to_radians();
            if let (Some((tilt, _)), true, true) = (self.tilt, self.steady, same) {
                let m = tilt + slope;
                let fade = (-ds.abs() / MOUNT_AVERAGE).exp();
                self.mount_sum = (self.mount_sum.0 * fade + m * ds.abs(), self.mount_sum.1 * fade + ds.abs());
                self.mount_distance += ds.abs();
            }
        } else if t - t0 >= 30.0 {
            self.profile.clear();
        }
    }

    pub fn have_barometer(&self) -> bool {
        self.have_barometer
    }

    /// The slope ahead (rise over run, + uphill), if known at `t`.
    pub fn grade(&self, t: f64) -> Option<f64> {
        if let (true, Some((tilt, at))) = (self.mount_sum.1 > 0.0, self.tilt) {
            let m = self.mount_sum.0 / self.mount_sum.1;
            if self.mount_distance >= MOUNT_DISTANCE && t - at < 1.0 {
                return Some((m - tilt).clamp(-0.4, 0.4));
            }
        }
        self.baro.filter(|(_, at)| t - at < 5.0).map(|(g, _)| g)
    }

    /// For the screen.
    pub fn describe(&self, t: f64) -> String {
        match (self.have_barometer, self.grade(t)) {
            (false, _) => "slope: not known (no barometer)".into(),
            (true, None) => "slope: learning (drive a few metres)".into(),
            (true, Some(g)) => format!("slope: {:+.0}%", 100.0 * g),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Pressure at height `h` above a sea-level 1013.25 hPa.
    fn pressure(h: f64) -> f64 {
        1013.25 * (1.0 - h / 44330.0).powf(5.255)
    }

    #[test]
    fn heights_from_pressure() {
        assert!((height(pressure(10.0), 1013.25) - 10.0).abs() < 1e-6);
        // About 0.12 hPa a metre.
        assert!(((pressure(0.0) - pressure(1.0)) - 0.12).abs() < 0.01);
    }

    /// Drive `dist` m at 1 m/s up a slope `g`, the phone mounted `mount` rad down, with a
    /// barometer that has 0.03 hPa of noise (a deterministic wobble here).
    fn drive(gr: &mut Grade, t0: f64, h0: f64, dist: f64, g: f64, mount: f64) -> (f64, f64) {
        let (mut t, mut h) = (t0, h0);
        let mut k = 0u64;
        while t < t0 + dist {
            t += 0.05;
            h += g * 0.05;
            k += 1;
            let wobble = 0.03 * ((k as f64) * 1.7).sin();
            gr.on_pressure(t, pressure(h) + wobble);
            gr.on_tilt(t, mount - g);
            gr.on_travel(t, 0.05, 0.0);
        }
        (t, h)
    }

    #[test]
    fn the_slope_from_the_barometer_and_the_mount_from_both() {
        let mut gr = Grade::new();
        assert_eq!(gr.grade(0.0), None);
        let mount = 6f64.to_radians();
        // 30 m level, then 20 m up 8 %: the mount is learned, the slope found.
        let (t, h) = drive(&mut gr, 0.0, 0.0, 30.0, 0.0, mount);
        let g = gr.grade(t).unwrap();
        assert!(g.abs() < 0.02, "{g}");
        let (t, h) = drive(&mut gr, t, h, 20.0, 0.08, mount);
        let g = gr.grade(t).unwrap();
        assert!((g - 0.08).abs() < 0.02, "{g}");
        // Down a 10 % hill: the tilt says so at once (within a second).
        let (t, _) = drive(&mut gr, t, h, 1.5, -0.10, mount);
        let g = gr.grade(t).unwrap();
        assert!((g + 0.10).abs() < 0.02, "{g}");
    }

    #[test]
    fn no_barometer_no_slope() {
        let mut gr = Grade::new();
        for k in 0..400 {
            let t = k as f64 * 0.05;
            gr.on_tilt(t, 0.1);
            gr.on_travel(t, 0.05, 0.0);
        }
        assert_eq!(gr.grade(20.0), None);
        assert_eq!(gr.describe(20.0), "slope: not known (no barometer)");
    }

    // ---------------------------------------------------------------------------------
    // Edges (TEST-NAV's matrix).

    /// Drive at `v` over ground of height `h(x)`, the barometer at 10 Hz with `baro`'s noise
    /// (hPa, from a fixed sequence) and drift (hPa/s), the tilt at 20 Hz: the grade at the end.
    fn drive_over(g: &mut Grade, t0: f64, secs: f64, v: f64, h: impl Fn(f64) -> f64, baro: (f64, f64), mount: f64) -> (f64, Option<f64>) {
        let (noise, drift) = baro;
        let mut seed = 12345u64;
        let mut x = 0.0;
        let mut t = t0;
        let n = (secs / 0.05) as usize;
        for k in 0..n {
            t = t0 + k as f64 * 0.05;
            x += v * 0.05;
            let slope = (h(x + 0.05) - h(x - 0.05)) / 0.1;
            g.on_tilt(t, mount - slope.atan());
            g.on_travel(t, v * 0.05, 0.0);
            if k % 2 == 0 {
                seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                let u = (seed >> 11) as f64 / (1u64 << 53) as f64 - 0.5;
                g.on_pressure(t, pressure(h(x)) + drift * t + noise * 3.4 * u);
            }
        }
        (t, g.grade(t))
    }

    /// Level ground: a storm front (3 hPa an hour) makes no slope; a sensor with a phone's
    /// usual noise (0.03 hPa, a quarter of a metre) under 3 %; a poor one (0.1 hPa, almost
    /// a metre) under 8 % (its height over the 8 m window is good to 0.2 m, 2.5 % rms:
    /// the slope it gives is that rough, a known limit).
    #[test]
    fn weather_and_noise_are_not_a_slope() {
        for (noise, drift, bound) in [(0.0, 3.0 / 3600.0, 0.01), (0.03, 0.0, 0.03), (0.03, -3.0 / 3600.0, 0.03), (0.1, 0.0, 0.08)] {
            let mut g = Grade::new();
            let mut worst = 0f64;
            let mut t = 0.0;
            for _ in 0..12 {
                let (t1, grade) = drive_over(&mut g, t, 10.0, 1.2, |_| 0.0, (noise, drift), 0.1);
                t = t1 + 0.05;
                worst = worst.max(grade.unwrap_or(0.0).abs());
            }
            assert!(worst < bound, "noise {noise}, drift {drift}: {worst}");
        }
    }

    /// Reversing down a 15 % slope: the slope ahead (where the car faces) is still uphill.
    #[test]
    fn reversing_down_a_slope() {
        let mut g = Grade::new();
        let (t, _) = drive_over(&mut g, 0.0, 20.0, -1.0, |x| 0.15 * x, (0.0, 0.0), 0.1);
        let grade = g.grade(t).expect("known");
        assert!((grade - 0.15).abs() < 0.03, "{grade}");
    }

    /// Pressures that cannot be (0, NaN, a sensor that reads 5000 hPa) are not a
    /// barometer; tilts and distances that are not numbers change nothing.
    #[test]
    fn readings_that_cannot_be() {
        let mut g = Grade::new();
        for p in [0.0, f64::NAN, f64::INFINITY, -1013.0, 5000.0, 299.0] {
            g.on_pressure(0.0, p);
        }
        assert!(!g.have_barometer());
        assert_eq!(g.describe(0.0), "slope: not known (no barometer)");
        g.on_tilt(0.0, f64::NAN);
        g.on_travel(0.0, f64::NAN, 0.0);
        g.on_travel(0.0, f64::INFINITY, f64::NAN);
        assert_eq!(g.grade(0.0), None);
        // With a barometer, a single wild reading among good ones is no 40 % slope.
        let mut g = Grade::new();
        let (t, _) = drive_over(&mut g, 0.0, 20.0, 1.2, |_| 0.0, (0.0, 0.0), 0.1);
        g.on_pressure(t + 0.05, f64::NAN);
        let (t, grade) = drive_over(&mut g, t + 0.1, 2.0, 1.2, |_| 0.0, (0.0, 0.0), 0.1);
        assert!(grade.unwrap_or(0.0).abs() < 0.03, "{grade:?} at {t}");
    }

    /// Standing for minutes, then off up a slope: the slope before the stop does not
    /// count, and the weather's drift while standing makes no slope.
    #[test]
    fn a_long_stop() {
        let mut g = Grade::new();
        let (t, _) = drive_over(&mut g, 0.0, 15.0, 1.2, |_| 0.0, (0.0, 0.0), 0.1);
        // Five minutes standing, the pressure falling 0.5 hPa (4 m of "height").
        let mut t2 = t;
        for k in 0..3000 {
            t2 = t + k as f64 * 0.1;
            g.on_pressure(t2, pressure(0.0) - 0.5 * k as f64 / 3000.0);
            g.on_tilt(t2, 0.1);
            g.on_travel(t2, 0.0, 0.0);
        }
        assert_eq!(g.grade(t2).filter(|g| g.abs() > 0.03), None, "{:?}", g.grade(t2));
        let (_, grade) = drive_over(&mut g, t2 + 0.1, 3.0, 1.2, |_| 0.0, (0.0, 0.0), 0.1);
        assert!(grade.unwrap_or(0.0).abs() < 0.03, "{grade:?}");
    }
}
