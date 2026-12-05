//! The phone's accelerometer and gyroscope in the car's frame, and what they tell that the
//! VESC's speed cannot.
//!
//! The phone sits in its mount with the back camera looking ahead. Its sensors measure in
//! the phone's own frame; [`LevelFrame`] turns that into the car's level frame: forward
//! (the camera's view, turned by the mount's yaw, made horizontal), left, and up (against
//! gravity). Level, not tilted with the car: forward and left stay horizontal on a slope,
//! so gravity never leaks into them, and a hill is not mistaken for braking.
//!
//! [`MotionWatch`] uses the acceleration for what really helps:
//!
//! * **Standing still**, for certain: the VESC reads 0 when the car is pushed slowly,
//!   carried or rolls below its lowest speed; a quiet accelerometer and gyroscope confirm
//!   the car does not move. Only then is the gyroscope's mean reading its bias (the
//!   heading between GPS courses is the integral of that reading).
//! * **Wheel slip**: the wheels speeding up (or locking) faster than the car does. The
//!   odometry is then trusted less until it grips again.
//! * **Impacts**: a sharp horizontal deceleration while moving that the wheels confirm
//!   (their speed falls with it). The camera does not see walls, kerbs or posts: hitting
//!   one is the first sign of it. The car stops (emergency stop) and says so.
//! * **Stalls**: the car is told to drive and does not move: blocked by something the
//!   camera cannot see (a kerb, a wall, a slope too steep). It stops trying and says so.
//!
//! The phone's vibration in its mount is the main noise: a single 100 Hz sample can read
//! several m/s² on a rough surface, so every decision here takes a few samples and, for an
//! impact, the wheels' agreement.

use std::collections::VecDeque;

/// Standard gravity, m/s².
pub const G: f64 = 9.80665;

/// The car's level axes in the phone's frame (Android: x right of the screen, y up the
/// screen, z out of the screen; the back camera looks along -z).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LevelFrame {
    pub forward: [f64; 3],
    pub left: [f64; 3],
    pub up: [f64; 3],
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn unit(a: [f64; 3]) -> Option<[f64; 3]> {
    let n = dot(a, a).sqrt();
    (n.is_finite() && n > 1e-9).then(|| [a[0] / n, a[1] / n, a[2] / n])
}

impl LevelFrame {
    /// From gravity (as the accelerometer reports it at rest: pointing up, device frame)
    /// and the mount's yaw (rad, + = the camera looks left of the car's axis). None when
    /// the camera looks nearly straight up or down: forward is then undefined.
    pub fn new(gravity: [f64; 3], mount_yaw: f64) -> Option<LevelFrame> {
        let up = unit(gravity)?;
        let cam = [0.0, 0.0, -1.0];
        let along = dot(cam, up);
        if along.abs() > 0.97 {
            return None;
        }
        let cam_h = unit([cam[0] - along * up[0], cam[1] - along * up[1], cam[2] - along * up[2]])?;
        // The car's forward is the camera's turned back by the mount's yaw about up. A yaw
        // that is not a number (`nan` is valid TOML) made every axis NaN, and with them
        // every reading: no impacts, no stalls, no standing still. Taken as 0 instead.
        let mount_yaw = if mount_yaw.is_finite() { mount_yaw } else { 0.0 };
        let (c, s) = (mount_yaw.cos(), (-mount_yaw).sin());
        let ux = cross(up, cam_h);
        let forward = [cam_h[0] * c + ux[0] * s, cam_h[1] * c + ux[1] * s, cam_h[2] * c + ux[2] * s];
        let left = cross(up, forward);
        Some(LevelFrame { forward, left, up })
    }

    /// A device-frame vector in the level frame: [forward, left, up].
    pub fn to_level(&self, v: [f64; 3]) -> [f64; 3] {
        [dot(v, self.forward), dot(v, self.left), dot(v, self.up)]
    }

    /// How far below the horizon the camera looks, rad.
    pub fn camera_pitch(&self) -> f64 {
        // -z is the camera; its upward component is -up_z.
        (self.up[2]).clamp(-1.0, 1.0).asin()
    }

    /// How far the phone leans about the camera's axis, rad, + = the car's left side up:
    /// its lean in the mount plus the road's slope across the car. The phone's sideways
    /// axis is the one of its screen's axes (x or y) nearest the horizontal, a fixed
    /// direction in the phone however the road tilts it: the screen axis nearest to up,
    /// crossed with the camera's direction, points to the car's left (portrait, y up:
    /// -x; landscape, x up: y).
    pub fn roll(&self) -> f64 {
        let up = self.up;
        let k = if up[0].abs() > up[1].abs() { 0 } else { 1 };
        let mut axis = [0.0; 3];
        axis[k] = up[k].signum();
        let left = cross(axis, [0.0, 0.0, -1.0]);
        dot(up, left).clamp(-1.0, 1.0).asin()
    }
}

/// Thresholds of [`MotionWatch`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionParams {
    /// Horizontal deceleration (m/s², over 30 ms) that counts as hitting something,
    /// when the wheels confirm it; 0 = never.
    pub impact_accel: f64,
    /// Driven for this long (s) at `min_speed` or more without moving: stalled; 0 = never.
    pub stall_time: f64,
    /// The lowest speed the VESC drives, m/s.
    pub min_speed: f64,
    /// Wheels and car differing in acceleration by more than this (m/s²): slipping.
    pub slip_accel: f64,
}

impl Default for MotionParams {
    fn default() -> Self {
        MotionParams { impact_accel: 8.0, stall_time: 2.0, min_speed: 0.2, slip_accel: 2.0 }
    }
}

/// Something [`MotionWatch`] noticed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Motion {
    /// Hit something at `speed` (m/s) with this deceleration (m/s²).
    Impact { speed: f64, accel: f64 },
    /// Told to drive, does not move.
    Stalled,
    /// Standing still since `since`, with the gyroscope's mean reading (rad/s) and its
    /// variance as a measurement of its bias.
    Standing { since: f64, mean_rate: f64, var: f64 },
}

/// Watches the accelerometer, the gyroscope and the wheels. Times are seconds.
#[derive(Clone, Debug, Default)]
pub struct MotionWatch {
    pub params: MotionParams,
    /// Recent level-frame accelerations and yaw rates (t, forward, left, yaw rate).
    imu: VecDeque<(f64, f64, f64, f64)>,
    /// Recent wheel speeds (t, m/s).
    wheels: VecDeque<(f64, f64)>,
    /// A jolt waiting for the wheels to confirm it: (t, speed before, accel).
    jolt: Option<(f64, f64, f64)>,
    still_since: Option<f64>,
    /// Gyro sum, sum of squares and count while standing.
    still_gyro: (f64, f64, u32),
    standing_reported: f64,
    slip_until: f64,
    /// Since when the car has been told to drive without moving.
    stall_since: Option<f64>,
    stalled: bool,
    /// The speed asked for, m/s.
    asked: f64,
    /// The road's grade ahead (rise over run, + uphill), if known.
    grade: Option<f64>,
}

impl MotionWatch {
    pub fn new(params: MotionParams) -> MotionWatch {
        MotionWatch { params, ..Default::default() }
    }

    /// One accelerometer/gyroscope sample in the level frame.
    pub fn on_imu(&mut self, t: f64, accel: [f64; 3], yaw_rate: f64) -> Option<Motion> {
        // A phone without a gyroscope (yaw_rate NaN) still has an accelerometer: impacts,
        // slip and standing still are seen; the gyroscope's bias is not measured then.
        if !accel.iter().all(|a| a.is_finite()) {
            return None;
        }
        self.imu.push_back((t, accel[0], accel[1], yaw_rate));
        while self.imu.front().is_some_and(|s| s.0 < t - 1.0) {
            self.imu.pop_front();
        }
        if self.still_since.is_some() && yaw_rate.is_finite() {
            let g = &mut self.still_gyro;
            g.0 += yaw_rate;
            g.1 += yaw_rate * yaw_rate;
            g.2 += 1;
        }
        // An impact: the mean of the last 30 ms against the direction of travel (or
        // sideways), while the wheels turned.
        let p = self.params;
        let speed = self.speed_at(t - 0.1);
        if p.impact_accel > 0.0 && speed.abs() > 0.3 && self.jolt.is_none() {
            let recent: Vec<_> = self.imu.iter().filter(|s| s.0 > t - 0.03).collect();
            if recent.len() >= 2 {
                let n = recent.len() as f64;
                let (f, l) = (recent.iter().map(|s| s.1).sum::<f64>() / n, recent.iter().map(|s| s.2).sum::<f64>() / n);
                let against = -f * speed.signum();
                let jolt = against.max(l.abs());
                if jolt > p.impact_accel {
                    self.jolt = Some((t, speed, jolt));
                }
            }
        }
        self.check_jolt(t)
    }

    /// The wheels' speed (VESC, m/s) at `t`, and the speed the car is asked to drive.
    pub fn on_wheels(&mut self, t: f64, speed: f64, asked: f64) -> Option<Motion> {
        if !speed.is_finite() {
            return None;
        }
        self.asked = if asked.is_finite() { asked } else { 0.0 };
        let prev = self.wheels.back().copied();
        self.wheels.push_back((t, speed));
        while self.wheels.front().is_some_and(|s| s.0 < t - 2.0) {
            self.wheels.pop_front();
        }
        // Slip: the wheels' acceleration over the last 0.2 s against the car's.
        if let Some(w0) = self.wheels.iter().find(|w| w.0 >= t - 0.2).copied().filter(|w| t - w.0 > 0.1) {
            let wheel_acc = (speed - w0.1) / (t - w0.0);
            let car: Vec<f64> = self.imu.iter().filter(|s| s.0 >= w0.0).map(|s| s.1).collect();
            if car.len() >= 5 {
                let car_acc = car.iter().sum::<f64>() / car.len() as f64;
                if (wheel_acc - car_acc).abs() > self.params.slip_accel {
                    self.slip_until = t + 1.0;
                }
            }
        }
        let _ = prev;
        // Standing: wheels at rest, nothing asked, the accelerometer and gyroscope quiet.
        let quiet = self.quiet(t);
        if speed.abs() < 0.02 && self.asked.abs() < 0.01 && quiet {
            if self.still_since.is_none() {
                self.still_since = Some(t);
                self.still_gyro = (0.0, 0.0, 0);
            }
        } else {
            self.still_since = None;
        }
        // Stall: asked to drive, the wheels not turning, for stall_time (twice as long
        // uphill, where the motor needs longer to get going).
        let p = self.params;
        let uphill = self.grade.is_some_and(|g| g * self.asked.signum() > 0.05);
        let stall_time = if uphill { 2.0 * p.stall_time } else { p.stall_time };
        if p.stall_time > 0.0 && self.asked.abs() >= p.min_speed && speed.abs() < 0.05 {
            let since = *self.stall_since.get_or_insert(t);
            if t - since >= stall_time && !self.stalled {
                self.stalled = true;
                return Some(Motion::Stalled);
            }
        } else {
            self.stall_since = None;
            if self.asked.abs() < 0.01 {
                self.stalled = false;
            }
        }
        if let Some(m) = self.check_jolt(t) {
            return Some(m);
        }
        // Standing for 2 s: the gyroscope's mean is its bias (once every 2 s).
        if let Some(since) = self.still_since {
            let (s, s2, n) = self.still_gyro;
            if t - since >= 2.0 && t - self.standing_reported >= 2.0 && n >= 50 {
                self.standing_reported = t;
                let mean = s / n as f64;
                let var_sample = (s2 / n as f64 - mean * mean).max(1e-8);
                return Some(Motion::Standing { since, mean_rate: mean, var: var_sample / n as f64 + 0.0005f64.powi(2) });
            }
        }
        None
    }

    /// The road's grade (rise over run in the direction the car faces), if known.
    pub fn set_grade(&mut self, grade: Option<f64>) {
        self.grade = grade;
    }

    /// The wheels slip (or did within the last second).
    pub fn slipping(&self, t: f64) -> bool {
        t < self.slip_until
    }

    pub fn standing(&self) -> bool {
        self.still_since.is_some()
    }

    /// The stall has been reported and the car not told to stop since.
    pub fn stalled(&self) -> bool {
        self.stalled
    }

    fn speed_at(&self, t: f64) -> f64 {
        self.wheels.iter().rev().find(|w| w.0 <= t).or(self.wheels.front()).map_or(0.0, |w| w.1)
    }

    /// The accelerometer's spread and the gyroscope over the last 0.5 s are what a phone
    /// on a car at rest reads.
    fn quiet(&self, t: f64) -> bool {
        let s: Vec<_> = self.imu.iter().filter(|s| s.0 >= t - 0.5).collect();
        if s.len() < 10 {
            // No accelerometer: the wheels alone have to do.
            return self.imu.is_empty();
        }
        let n = s.len() as f64;
        let (mf, ml) = (s.iter().map(|x| x.1).sum::<f64>() / n, s.iter().map(|x| x.2).sum::<f64>() / n);
        let var = s.iter().map(|x| (x.1 - mf).powi(2) + (x.2 - ml).powi(2)).sum::<f64>() / n;
        var.sqrt() < 0.3 && mf.hypot(ml) < 0.3 && s.iter().all(|x| !x.3.is_finite() || x.3.abs() < 0.05)
    }

    /// A jolt is an impact when the wheels lost half their speed (or 0.5 m/s) within
    /// 0.3 s of it: a bump in the road shakes the phone, a wall stops the car.
    fn check_jolt(&mut self, t: f64) -> Option<Motion> {
        let (at, before, accel) = self.jolt?;
        let now = self.wheels.back().map_or(before, |w| w.1);
        let lost = before.abs() - now.abs();
        if lost >= (0.5 * before.abs()).min(0.5) && self.wheels.back().is_some_and(|w| w.0 > at) {
            self.jolt = None;
            return Some(Motion::Impact { speed: before.abs(), accel });
        }
        if t - at > 0.3 {
            self.jolt = None;
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: [f64; 3], b: [f64; 3]) -> bool {
        (0..3).all(|i| (a[i] - b[i]).abs() < 1e-6)
    }

    #[test]
    fn level_frame_of_a_landscape_phone_tilted_down() {
        // Landscape, right edge up, camera 10° down: up = (cos 10°, 0, sin 10°).
        let p = 10f64.to_radians();
        let f = LevelFrame::new([9.8 * p.cos(), 0.0, 9.8 * p.sin()], 0.0).unwrap();
        // Forward is the camera's view made horizontal: -z turned up by 10°.
        assert!(close(f.forward, [p.sin(), 0.0, -p.cos()]), "{:?}", f.forward);
        assert!((f.camera_pitch() - p).abs() < 1e-9);
        // The camera's own axis is forward and 10° down.
        let v = f.to_level([0.0, 0.0, -1.0]);
        assert!((v[0] - p.cos()).abs() < 1e-9 && (v[2] + p.sin()).abs() < 1e-9 && v[1].abs() < 1e-9);
        // Gravity has nothing horizontal.
        let g = f.to_level([9.8 * p.cos(), 0.0, 9.8 * p.sin()]);
        assert!(g[0].abs() < 1e-9 && g[1].abs() < 1e-9 && (g[2] - 9.8).abs() < 1e-9);
        // Left: someone behind the phone looks the way the camera does, at the screen
        // turned with its right edge (+x) up, so the screen's top (+y) is on their left.
        assert!((f.left[1] - 1.0).abs() < 1e-9, "{:?}", f.left);
        // Flat face-down: the camera looks at the ground, no forward.
        assert!(LevelFrame::new([0.0, 0.0, -9.8], 0.0).is_none());
        assert!(f.roll().abs() < 1e-9);
        // The car leans with its left side 5° up: in this phone the screen's top (+y, the
        // car's left) points 5° above the horizontal.
        let r = 5f64.to_radians();
        let up = [p.cos() * r.cos(), r.sin(), p.sin() * r.cos()];
        let f = LevelFrame::new([9.8 * up[0], 9.8 * up[1], 9.8 * up[2]], 0.0).unwrap();
        assert!((f.roll() - r).abs() < 1e-3, "{}", f.roll().to_degrees());
        // Portrait (y up): the car's left is -x.
        let f = LevelFrame::new([-9.8 * r.sin(), 9.8 * r.cos(), 0.0], 0.0).unwrap();
        assert!((f.roll() - r).abs() < 1e-9, "{}", f.roll().to_degrees());
    }

    #[test]
    fn the_mount_yaw_turns_forward() {
        // Portrait upright, camera looks 90° left of the car: forward is the phone's +x...
        let f = LevelFrame::new([0.0, 9.8, 0.0], std::f64::consts::FRAC_PI_2).unwrap();
        let cam = f.to_level([0.0, 0.0, -1.0]);
        // ...so the camera's axis is to the car's left.
        assert!(cam[0].abs() < 1e-9 && (cam[1] - 1.0).abs() < 1e-9, "{cam:?}");
    }

    fn feed(w: &mut MotionWatch, from: f64, until: f64, speed: impl Fn(f64) -> f64, accel: impl Fn(f64) -> [f64; 3], asked: f64) -> Vec<Motion> {
        let mut out = Vec::new();
        let mut t = from;
        let mut k = 0u64;
        while t < until {
            out.extend(w.on_imu(t, accel(t), 0.001));
            if k % 5 == 0 {
                out.extend(w.on_wheels(t, speed(t), asked));
            }
            k += 1;
            t += 0.01;
        }
        out
    }

    #[test]
    fn a_wall_is_an_impact_a_bump_is_not() {
        let mut w = MotionWatch::new(MotionParams::default());
        // Driving at 1.5 m/s with vibration spikes of 12 m/s² on single samples.
        let ms = feed(&mut w, 0.0, 3.0, |_| 1.5, |t| [if (t * 100.0) as u64 % 37 == 0 { -12.0 } else { 0.0 }, 0.0, 0.0], 1.5);
        assert!(ms.iter().all(|m| !matches!(m, Motion::Impact { .. })), "{ms:?}");
        // A bump: 30 ms of -10 m/s², the wheels go on.
        let ms = feed(&mut w, 3.0, 4.0, |_| 1.5, |t| [if (3.5..3.53).contains(&t) { -10.0 } else { 0.0 }, 0.0, 0.0], 1.5);
        assert!(ms.iter().all(|m| !matches!(m, Motion::Impact { .. })), "{ms:?}");
        // A wall at 4.5 s: -40 m/s² for 40 ms and the wheels stop.
        let ms = feed(&mut w, 4.0, 5.0, |t| if t < 4.52 { 1.5 } else { 0.0 }, |t| [if (4.5..4.54).contains(&t) { -40.0 } else { 0.0 }, 0.0, 0.0], 1.5);
        assert!(ms.iter().any(|m| matches!(m, Motion::Impact { speed, .. } if (*speed - 1.5).abs() < 1e-9)), "{ms:?}");
    }

    #[test]
    fn stalled_when_told_to_drive_and_not_moving() {
        let mut w = MotionWatch::new(MotionParams::default());
        let ms = feed(&mut w, 0.0, 1.5, |_| 0.0, |_| [0.0; 3], 0.5);
        assert!(ms.is_empty(), "{ms:?}");
        let ms = feed(&mut w, 1.5, 3.0, |_| 0.0, |_| [0.0; 3], 0.5);
        assert_eq!(ms, vec![Motion::Stalled]);
        assert!(w.stalled());
        // Reported once; reset when the command goes to zero.
        assert!(feed(&mut w, 3.0, 5.0, |_| 0.0, |_| [0.0; 3], 0.5).is_empty());
        feed(&mut w, 5.0, 5.2, |_| 0.0, |_| [0.0; 3], 0.0);
        assert!(!w.stalled());
        // Uphill (8 %) it waits twice as long.
        w.set_grade(Some(0.08));
        let ms = feed(&mut w, 6.0, 9.0, |_| 0.0, |_| [0.0; 3], 0.5);
        assert!(ms.is_empty(), "{ms:?}");
        assert_eq!(feed(&mut w, 9.0, 10.5, |_| 0.0, |_| [0.0; 3], 0.5), vec![Motion::Stalled]);
    }

    #[test]
    fn standing_measures_the_gyro_bias_only_when_really_still() {
        let mut w = MotionWatch::new(MotionParams::default());
        // Wheels at 0 but the car is pushed (the accelerometer moves): not standing.
        let ms = feed(&mut w, 0.0, 3.0, |_| 0.0, |t| [0.8 * (t * 7.0).sin(), 0.0, 0.0], 0.0);
        assert!(ms.is_empty() && !w.standing(), "{ms:?}");
        let ms = feed(&mut w, 3.0, 6.0, |_| 0.0, |_| [0.0; 3], 0.0);
        let bias: Vec<_> = ms.iter().filter_map(|m| if let Motion::Standing { mean_rate, .. } = m { Some(*mean_rate) } else { None }).collect();
        assert!(!bias.is_empty() && (bias[0] - 0.001).abs() < 1e-6, "{ms:?}");
    }

    #[test]
    fn wheels_spinning_up_faster_than_the_car_is_slip() {
        let mut w = MotionWatch::new(MotionParams::default());
        // The wheels go from 0 to 2 m/s in 0.3 s, the car accelerates at 1 m/s².
        feed(&mut w, 0.0, 1.0, |t| (t / 0.3).min(1.0) * 2.0, |_| [1.0, 0.0, 0.0], 2.0);
        assert!(w.slipping(0.9));
        let mut w = MotionWatch::new(MotionParams::default());
        feed(&mut w, 0.0, 1.0, |t| t, |_| [1.0, 0.0, 0.0], 2.0);
        assert!(!w.slipping(0.9));
    }
    // ---------------------------------------------------------------------------------
    // Edges (TEST-NAV's matrix).

    /// A phone without a gyroscope (the yaw rate NaN): standing still is still seen, but
    /// no bias is measured (there is none to measure).
    #[test]
    fn without_a_gyroscope() {
        let mut w = MotionWatch::new(MotionParams::default());
        let mut out = Vec::new();
        for k in 0..400 {
            let t = k as f64 * 0.01;
            out.extend(w.on_imu(t, [0.0; 3], f64::NAN));
            if k % 5 == 0 {
                out.extend(w.on_wheels(t, 0.0, 0.0));
            }
        }
        assert!(w.standing(), "standing");
        assert!(out.is_empty(), "no bias from a gyroscope that is not there: {out:?}");
    }

    /// Readings that are not numbers are ignored; nothing panics, nothing is reported.
    #[test]
    fn numbers_that_are_not_numbers() {
        let mut w = MotionWatch::new(MotionParams::default());
        let (n, i) = (f64::NAN, f64::INFINITY);
        let mut out = Vec::new();
        for k in 0..300 {
            let t = k as f64 * 0.01;
            out.extend(w.on_imu(t, [n, 0.0, 0.0], 0.0));
            out.extend(w.on_imu(t, [0.0, i, 0.0], 0.0));
            out.extend(w.on_wheels(t, n, 1.0));
            out.extend(w.on_wheels(t, i, 1.0));
            out.extend(w.on_wheels(t, 0.0, n));
        }
        assert!(out.is_empty(), "{out:?}");
        assert!(!w.slipping(3.0) && !w.stalled());
        // Gravity that cannot be: no level frame, or a finite one.
        for g in [[0.0; 3], [n, 9.8, 0.0], [i, 0.0, 0.0], [1e-9, 0.0, 0.0]] {
            assert!(LevelFrame::new(g, 0.0).is_none_or(|f| f.forward.iter().chain(f.left.iter()).all(|v| v.is_finite())), "{g:?}");
        }
        // A mount yaw that is not a number is taken as 0.
        assert_eq!(LevelFrame::new([0.0, 9.8, 0.0], n), LevelFrame::new([0.0, 9.8, 0.0], 0.0));
        assert_eq!(LevelFrame::new([0.0, 9.8, 0.0], i), LevelFrame::new([0.0, 9.8, 0.0], 0.0));
    }

    /// The phone mounted turned (its forward is the car's left): a wall still stops the
    /// car, as a jolt sideways.
    #[test]
    fn an_impact_with_the_phone_turned_in_its_mount() {
        let mut w = MotionWatch::new(MotionParams::default());
        feed(&mut w, 0.0, 1.0, |_| 1.5, |_| [0.0; 3], 1.5);
        let ms = feed(&mut w, 1.0, 2.0, |t| if t < 1.52 { 1.5 } else { 0.0 }, |t| [0.0, if (1.5..1.54).contains(&t) { 40.0 } else { 0.0 }, 0.0], 1.5);
        assert!(ms.iter().any(|m| matches!(m, Motion::Impact { .. })), "{ms:?}");
    }

    /// A stall time of 0 switches the stall watch off; an impact threshold of 0 the impact
    /// watch.
    #[test]
    fn watches_switched_off() {
        let mut w = MotionWatch::new(MotionParams { stall_time: 0.0, impact_accel: 0.0, ..MotionParams::default() });
        feed(&mut w, 0.0, 1.0, |_| 1.5, |_| [0.0; 3], 1.5);
        let ms = feed(&mut w, 1.0, 10.0, |t| if t < 1.52 { 1.5 } else { 0.0 }, |t| [if (1.5..1.54).contains(&t) { -40.0 } else { 0.0 }, 0.0, 0.0], 1.5);
        assert!(ms.iter().all(|m| matches!(m, Motion::Standing { .. })), "{ms:?}");
    }
}
