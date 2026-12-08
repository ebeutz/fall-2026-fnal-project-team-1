//! The phone's sensors as the car will see them, generated from the true state: GNSS
//! (white noise, a wandering bias, bad reception, multipath, latency, a noisy course at
//! low speed), the gyroscope, the accelerometer, the magnetometer, the barometer and the
//! camera with its detector. Every random number comes from one seeded generator, drawn
//! in a fixed order, so a run is reproducible from its seed.

use crate::models::{BaroModel, CameraModel, CarModel, GnssModel, GyroModel, ImuModel, MagModel, PixelCamera};
use crate::physics::Physics;
use crate::rng::Rng;
use crate::world::{Kind, Obstacle, Pose};
use robocar_autonomy::camera_range::{self, Optics, RangeMethod, Seen};
use robocar_autonomy::compass::field_for;
use robocar_autonomy::geo::LocalFrame;
use robocar_autonomy::inertial::G;
use robocar_autonomy::vision;
use robocar_core::msgs::{Detection, Fix, Imu};
use std::time::Instant;

/// The generators' state: the random numbers and the GNSS's slowly changing errors.
pub struct SensorGen {
    pub rng: Rng,
    /// Where the world's (0, 0) is.
    pub world: LocalFrame,
    /// The GNSS's wandering bias now, m.
    pub bias: (f64, f64),
    /// A jump the position took for good (multipath that stays, a scripted event), m.
    pub jump: (f64, f64),
    /// The bad-reception error now, m.
    pub bad: (f64, f64),
    /// A multipath error and the number of fixes it lasts yet.
    pub multipath: ((f64, f64), u32),
}

impl SensorGen {
    /// The generators for a run with `seed`, the world around `world`; the GNSS's bias
    /// starts as `gnss` says.
    pub fn new(seed: u64, world: LocalFrame, gnss: &GnssModel) -> SensorGen {
        let mut rng = Rng::new(seed);
        let bias = (gnss.bias_sigma * rng.gauss(), gnss.bias_sigma * rng.gauss());
        SensorGen { rng, world, bias, jump: (0.0, 0.0), bad: (0.0, 0.0), multipath: ((0.0, 0.0), 0) }
    }

    /// The gyroscope's yaw rate for the true `yaw_rate`, as the phone measures it (NaN
    /// without one).
    pub fn gyro_rate(&mut self, g: &GyroModel, yaw_rate: f64) -> f64 {
        if !g.enabled {
            return f64::NAN;
        }
        yaw_rate + g.bias + g.noise * self.rng.gauss()
    }

    /// One GNSS fix, generated at `now` from the car's history (`dt` per entry): the
    /// errors move on whether or not it is delivered; None while the receiver is `off`.
    /// `bad_sigma` is the extra error of bad reception now (m per axis, 0: none). `at`
    /// gives the Instant of a simulated time.
    #[allow(clippy::too_many_arguments)]
    pub fn gnss(&mut self, g: &GnssModel, now: f64, phys: &Physics, dt: f64, bad_sigma: f64, off: bool, at: impl Fn(f64) -> Instant) -> Option<Fix> {
        // The bias wanders whether or not the fix is delivered.
        let period = 1.0 / g.rate_hz;
        let k = (period / g.bias_tau.max(1e-3)).min(1.0);
        self.bias.0 += -self.bias.0 * k + g.bias_sigma * (2.0 * k).sqrt() * self.rng.gauss();
        self.bias.1 += -self.bias.1 * k + g.bias_sigma * (2.0 * k).sqrt() * self.rng.gauss();
        let (wx, wy) = (g.white_sigma * self.rng.gauss(), g.white_sigma * self.rng.gauss());
        // Bad reception: its own error, wandering over 5 s, and a poor velocity.
        let vel_sigma = g.vel_sigma.hypot(bad_sigma / 10.0);
        let (vx, vy) = (vel_sigma * self.rng.gauss(), vel_sigma * self.rng.gauss());
        let kb = (period / 5.0).min(1.0);
        self.bad.0 += -self.bad.0 * kb + bad_sigma * (2.0 * kb).sqrt() * self.rng.gauss();
        self.bad.1 += -self.bad.1 * kb + bad_sigma * (2.0 * kb).sqrt() * self.rng.gauss();
        if bad_sigma == 0.0 {
            self.bad = (0.0, 0.0);
        }
        if self.multipath.1 == 0 && self.rng.uniform() < g.multipath {
            let (size, dir) = (10.0 + 30.0 * self.rng.uniform(), std::f64::consts::TAU * self.rng.uniform());
            self.multipath = ((size * dir.cos(), size * dir.sin()), 1 + (self.rng.uniform() * 3.0) as u32);
        }
        let mp = if self.multipath.1 > 0 {
            self.multipath.1 -= 1;
            self.multipath.0
        } else {
            (0.0, 0.0)
        };
        let jitter = g.latency_jitter * self.rng.uniform();
        let spread = self.rng.uniform();
        if off {
            return None;
        }
        let latency = g.latency + jitter;
        let (pose, v) = phys.pose_at(latency, dt);
        let p = self.world.to_global(pose.x + self.bias.0 + self.bad.0 + self.jump.0 + mp.0 + wx, pose.y + self.bias.1 + self.bad.1 + self.jump.1 + mp.1 + wy);
        // Android reports no bearing below about 0.5 m/s.
        let moving = v.abs() > 0.5 || g.vel_sigma == 0.0;
        let velocity = (g.velocity && moving).then(|| (v * pose.yaw.cos() + vx, v * pose.yaw.sin() + vy));
        // The receiver's own accuracy (68 %): it knows its noise and bad reception about
        // right (to 30 %), not multipath.
        let sigma = (g.white_sigma.powi(2) + g.bias_sigma.powi(2) + bad_sigma.powi(2)).sqrt();
        let accuracy = (1.51 * sigma * (0.7 + 0.6 * spread)).max(0.5);
        Some(Fix {
            accuracy,
            velocity,
            time: Some(at(now - latency)),
            speed_accuracy: vel_sigma.max(0.05),
            course_accuracy: if v.abs() > 0.1 { (vel_sigma / v.abs()).atan().max(0.02) } else { f64::NAN },
            ..Fix::new(at(now), p.lat, p.lon)
        })
    }

    /// The accelerometer with the gyroscope's yaw rate, stamped `stamp`: the car's
    /// acceleration without gravity in its level frame, with noise and the vibration of
    /// driving, and the camera's pitch (its tilt in the mount less the slope, and a little
    /// of the car's acceleration that Android's gravity estimate lets through).
    pub fn imu(&mut self, m: &ImuModel, g: &GyroModel, phys: &Physics, stamp: Instant) -> Imu {
        let theta = phys.slope.atan();
        let sigma = m.noise + m.vibration * phys.v.abs();
        let yaw_rate = self.gyro_rate(g, phys.yaw_rate);
        let true_rate = phys.yaw_rate;
        let accel = [
            phys.accel * theta.cos() + sigma * self.rng.gauss(),
            phys.v * true_rate + sigma * self.rng.gauss(),
            phys.accel * theta.sin() + sigma * self.rng.gauss(),
        ];
        // Speeding up tilts the gravity the phone measures backwards, as if the nose rose:
        // the camera seems to look up (less down).
        let pitch = m.mount_tilt - theta - 0.3 * phys.accel / G + 0.003 * self.rng.gauss();
        // Leaning with the side slope, and a little with the turn (as the pitch with the
        // acceleration).
        let roll = m.mount_roll + phys.side_slope.atan() + 0.3 * phys.v * true_rate / G + 0.003 * self.rng.gauss();
        Imu { stamp, accel, yaw_rate, pitch, roll }
    }

    /// The magnetometer at `pose` with the motor drawing `current` (A): the earth's field
    /// at the car's true heading, the hard iron, the motor's current and local
    /// disturbances, with noise (µT, the car's level frame).
    pub fn magnetic(&mut self, m: &MagModel, pose: Pose, current: f64) -> [f64; 3] {
        let earth = field_for(&m.reference, pose.yaw);
        let mut f = [0.0; 3];
        for (i, fi) in f.iter_mut().enumerate() {
            *fi = earth[i] + m.hard_iron[i] + m.per_amp[i] * current;
        }
        for (c, r, add) in &m.anomalies {
            let d = (pose.x - c.0).hypot(pose.y - c.1);
            if d < *r {
                let k = 1.0 - d / r;
                for i in 0..3 {
                    f[i] += add[i] * k;
                }
            }
        }
        for fi in f.iter_mut() {
            *fi += m.noise * self.rng.gauss();
        }
        f
    }

    /// The barometer at height `h` (m) at `now`, the car at speed `v`: hPa, with noise, the
    /// weather's drift and the airflow of driving.
    pub fn pressure(&mut self, b: &BaroModel, h: f64, v: f64, now: f64) -> f64 {
        1013.25 * (1.0 - h / 44330.0).powf(5.255) + b.drift * now - b.airflow * v * v + b.noise * self.rng.gauss()
    }

    /// What the camera's detector finds of `obstacles` from `pose`: people, cones and
    /// parked cars ahead within its view and range, with distance and bearing noise, some
    /// missed. Without its `model` it finds the cones only (by their colour); posts not at
    /// all.
    pub fn camera<'a>(&mut self, c: &CameraModel, car: &CarModel, pose: Pose, obstacles: impl IntoIterator<Item = &'a Obstacle>, model: bool) -> Vec<Detection> {
        let half_fov = c.hfov_deg.to_radians() / 2.0;
        let mut objects = Vec::new();
        for o in obstacles {
            if (!model && o.kind != Kind::Cone) || o.kind == Kind::Post {
                continue;
            }
            let (cx, cy) = pose.to_car(o.c);
            let fwd = cx - car.camera_x;
            let bearing = cy.atan2(fwd);
            // The detector places the object where its box meets the ground: the near side.
            let near = fwd.hypot(cy) - o.r;
            if fwd <= 0.0 || (bearing - c.yaw_deg.to_radians()).abs() > half_fov || near > c.range || near < c.min_range || self.rng.uniform() < c.miss {
                continue;
            }
            let (near, sigma, method, ground) = match &c.pixels {
                Some(p) => match placed(p, c.hfov_deg, near * (bearing - c.yaw_deg.to_radians()).cos(), o.kind.class()) {
                    Some((ahead, sigma, method, ground)) => {
                        let k = near / (near * (bearing - c.yaw_deg.to_radians()).cos());
                        (ahead * k, sigma * k, method, ground)
                    }
                    None => continue,
                },
                None => (near * (1.0 + c.range_noise * self.rng.gauss()), c.range_noise * near, RangeMethod::default(), f64::NAN),
            };
            let b = bearing + c.bearing_noise * self.rng.gauss();
            let (x, y) = (car.camera_x + near * b.cos(), near * b.sin());
            // As robocar-vision: half_width 0.15, path_margin 0.15, person_margin 0.45,
            // in_path_range 4.
            let band = 0.15 + if o.kind == Kind::Person { 0.45 } else { 0.15 };
            let in_path = vision::in_path(near * b.cos(), (y.abs() - o.r).max(0.0), band, 4.0);
            objects.push(Detection {
                class_name: o.kind.class().into(),
                score: 0.8,
                x1: 0.0,
                y1: 0.0,
                x2: 10.0,
                y2: 10.0,
                distance: near as f32,
                bearing: b as f32,
                x: x as f32,
                y: y as f32,
                in_path,
                distance_sigma: sigma as f32,
                range_method: method,
                ground_distance: ground as f32,
            });
        }
        objects
    }
}

/// The box an object of `class` `ahead` m in front of the lens makes in `p`, `hfov_deg`
/// wide, and where the detector places it: (ahead, σ, how, the ground's distance). None
/// out of the picture.
fn placed(p: &PixelCamera, hfov_deg: f64, ahead: f64, class: &str) -> Option<(f64, f64, RangeMethod, f64)> {
    let focal_px = p.width as f64 / 2.0 / (hfov_deg.to_radians() / 2.0).tan();
    let rows = p.rows as f64;
    let truth = Optics { focal_px, rows, height: p.height, pitch_deg: p.pitch_deg, sigma_pitch_deg: 0.0, sigma_height: 0.0, sigma_focal: 0.0 };
    let believed = Optics { pitch_deg: p.pitch_deg + p.tilt_error_deg, sigma_pitch_deg: p.sigma_tilt_deg, sigma_height: 0.012, sigma_focal: 0.02, ..truth };
    let prior = camera_range::class_prior(class, 0.45)?;
    let bottom = truth.row(ahead, 0.0)? + p.bottom_error_px;
    let top = truth.row(ahead, prior.height)?;
    if top >= rows || bottom <= 0.0 {
        return None;
    }
    let seen = Seen { top: top.max(0.0), bottom: bottom.min(rows), cut_top: top <= 0.0, cut_bottom: bottom >= rows, part: false };
    if p.ground_only {
        let ground = (!seen.cut_bottom).then(|| believed.ground_at(seen.bottom)).flatten().filter(|z| *z < 30.0);
        let ahead = ground.unwrap_or(focal_px * prior.height / (seen.bottom - seen.top));
        return Some((ahead, f64::NAN, if ground.is_some() { RangeMethod::Ground } else { RangeMethod::Size }, ground.unwrap_or(f64::NAN)));
    }
    let r = camera_range::estimate(&believed, &seen, Some(&prior))?;
    Some((r.ahead, r.sigma(), r.method, r.ground.unwrap_or(f64::NAN)))
}

/// What the camera's auto exposure makes of the scene's light (log10, in
/// `robocar_autonomy::lighting` units): brightness 0..1, exposure (ms, at most 33) and ISO
/// (100 to 3200). Out of exposure and ISO, the picture gets dark.
pub fn exposure_for(light: f64) -> (f64, f64, f64) {
    let wanted = 0.45 / 10f64.powf(light); // exposure (s) × ISO/100
    let exposure = wanted.min(0.033);
    let iso = (wanted / exposure * 100.0).clamp(100.0, 3200.0);
    let brightness = (10f64.powf(light) * exposure * iso / 100.0).min(0.45);
    (brightness, exposure * 1000.0, iso)
}

#[cfg(test)]
mod tests {
    use super::*;
    use robocar_autonomy::geo::LatLon;

    #[test]
    fn a_perfect_receiver_gives_the_true_position() {
        let world = LocalFrame::new(LatLon { lat: 32.88, lon: -117.23 });
        let g = GnssModel::perfect();
        let mut s = SensorGen::new(1, world, &g);
        let phys = Physics::new(Pose { x: 10.0, y: -5.0, yaw: 0.0 }, 0.0);
        let t0 = Instant::now();
        let f = s.gnss(&g, 1.0, &phys, 0.005, 0.0, false, |t| t0 + std::time::Duration::from_secs_f64(t)).unwrap();
        let (x, y) = world.to_local(LatLon::new(f.lat, f.lon));
        assert!((x - 10.0).abs() < 1e-6 && (y + 5.0).abs() < 1e-6, "{x} {y}");
        assert!(s.gnss(&g, 1.1, &phys, 0.005, 0.0, true, |_| t0).is_none(), "off");
    }

    #[test]
    fn the_camera_sees_ahead_only() {
        let world = LocalFrame::new(LatLon { lat: 32.88, lon: -117.23 });
        let mut s = SensorGen::new(3, world, &GnssModel::default());
        let cam = CameraModel { miss: 0.0, ..CameraModel::default() };
        let car = CarModel::default();
        let pose = Pose::default();
        let obstacles = [Obstacle::person((3.5, 0.0), f64::NEG_INFINITY, f64::INFINITY), Obstacle::cone((-5.0, 0.0), 0.15), Obstacle::post((3.0, 0.0), 0.2), Obstacle::vehicle((5.0, 30.0))];
        let seen = s.camera(&cam, &car, pose, &obstacles, true);
        assert_eq!(seen.len(), 1);
        assert_eq!(seen[0].class_name, "person");
        assert!(seen[0].in_path && (seen[0].distance - 2.85).abs() < 0.3);
        // Without the model: cones only.
        assert!(s.camera(&cam, &car, pose, &obstacles, false).is_empty());
        // A camera looking 45° left does not see straight ahead with 65°; with 120° it does.
        let left = CameraModel { yaw_deg: 45.0, ..cam };
        assert!(s.camera(&left, &car, pose, &obstacles, true).is_empty());
        assert_eq!(s.camera(&CameraModel { hfov_deg: 120.0, ..left }, &car, pose, &obstacles, true).len(), 1);
    }

    /// The pixel camera places a person as the app does: right with the tilt right, and
    /// with the tilt 2° too far down the ground (alone) brings one 12 m away into the
    /// path; the ground weighed against the size puts them at 8 m, out of it.
    #[test]
    fn the_pixel_camera_places_by_the_box() {
        let world = LocalFrame::new(LatLon { lat: 32.88, lon: -117.23 });
        let mut s = SensorGen::new(3, world, &GnssModel::default());
        let car = CarModel::default();
        let far = [Obstacle::person((car.camera_x + 12.25, 0.0), f64::NEG_INFINITY, f64::INFINITY)];
        let mut seen = |p: PixelCamera| {
            let cam = CameraModel { miss: 0.0, range: 30.0, pixels: Some(p), ..CameraModel::default() };
            s.camera(&cam, &car, Pose::default(), &far, true).remove(0)
        };
        let right = seen(PixelCamera::default());
        assert!((right.distance - 12.0).abs() < 1.0 && !right.in_path, "{right:?}");
        let tilted = PixelCamera { tilt_error_deg: 2.0, ..PixelCamera::default() };
        let new = seen(tilted);
        let old = seen(PixelCamera { ground_only: true, ..tilted });
        assert!(new.distance > 6.0 && !new.in_path, "{new:?}");
        assert!(old.distance < 4.0 && old.in_path, "{old:?}");
    }
}
