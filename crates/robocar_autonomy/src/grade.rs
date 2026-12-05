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
//! averaged over the distance driven; after that the slope is the tilt less the mount's
//! tilt, at once. Without a barometer the slope is not known (the screen says so): the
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
    /// Distance driven (odometry) and the height there, every half metre.
    profile: VecDeque<(f64, f64, f64)>,
    travelled: f64,
    baro: Option<(f64, f64)>,
    /// Low-passed tilt (rad, camera down positive) and when; whether it is steady.
    tilt: Option<(f64, f64)>,
    steady: bool,
    mount: Option<f64>,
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
            self.profile.push_back((self.travelled, h * ds.signum(), t));
        }
        while self.profile.len() > 2 && self.travelled - self.profile[1].0 >= WINDOW {
            self.profile.pop_front();
        }
        let (d0, h0, t0) = self.profile[0];
        let run = self.travelled - d0;
        if run >= WINDOW && t - t0 < 30.0 {
            let slope = (h * ds.signum() - h0) / run;
            self.baro = Some((slope.clamp(-0.4, 0.4), t));
            // Learn the mount's tilt: the camera looks down by the mount's tilt less the
            // slope (uphill raises the nose).
            if let (Some((tilt, _)), true) = (self.tilt, self.steady) {
                let m = tilt + slope;
                let w = (ds.abs() / MOUNT_AVERAGE).min(1.0);
                self.mount = Some(match self.mount {
                    Some(old) => old + w * (m - old),
                    None => m,
                });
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
        if let (Some(m), Some((tilt, at))) = (self.mount, self.tilt) {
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
}
