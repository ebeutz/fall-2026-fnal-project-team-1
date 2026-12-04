//! Automatic camera calibration: where the colour camera points and how wide it sees,
//! learnt while the car runs, with nothing to measure by hand.
//!
//! - **Height and tilt** from the floor: the stereo depth of the lower part of the image is
//!   fitted with a plane (RANSAC). The plane's normal gives the camera's pitch, its
//!   distance the camera's height. Walls and obstacles are rejected by the plane's
//!   orientation, and the median of many fits is kept.
//! - **Field of view, aim (yaw) and position** from the lidar: every object the camera
//!   sees with stereo depth (people, cones, cars, ...) is looked up in the lidar scan
//!   where the current calibration says it should be. Each match is a sample: image column
//!   and depth on one side, a lidar position in the car frame on the other. A robust
//!   least-squares fit (Gauss-Newton, Huber weights, weak priors at the configured values)
//!   then finds the field of view, the yaw and the distance ahead of the rear axle that
//!   make the camera agree with the lidar. Samples are spread over a grid of bearings and
//!   ranges so one person standing still cannot dominate.
//!
//! The result is saved as JSON and loaded at the next start, so the car starts calibrated
//! and keeps refining. The car frame is the lidar's: origin on the rear axle, x forward,
//! y left (see `lidar`).

use serde_json::{json, Value};
use std::collections::VecDeque;
use std::path::Path;

/// The camera's calibration. Angles in degrees, distances in metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CameraCalibration {
    /// Horizontal field of view of the colour image.
    pub hfov_deg: f64,
    /// Where the optical axis points: + = left of straight ahead.
    pub yaw_deg: f64,
    /// Camera position ahead of the rear axle.
    pub x: f64,
    /// Camera height above the ground.
    pub height: f64,
    /// Tilt: + = looking down.
    pub pitch_deg: f64,
    /// Lidar matches behind the last accepted fit (0 = field of view, yaw and x are the
    /// configured values).
    pub lidar_samples: usize,
    /// Horizontal disagreement between camera and lidar after the fit (m, RMS).
    pub lidar_rms: f64,
    /// Floor fits behind height and pitch (0 = configured values).
    pub ground_fits: usize,
}

impl CameraCalibration {
    /// Configured values, not yet calibrated.
    pub fn configured(hfov_deg: f64, x: f64, height: f64, pitch_deg: f64) -> CameraCalibration {
        CameraCalibration { hfov_deg, yaw_deg: 0.0, x, height, pitch_deg, lidar_samples: 0, lidar_rms: f64::NAN, ground_fits: 0 }
    }

    /// Focal length divided by the image width.
    pub fn focal_n(&self) -> f64 {
        focal_n(self.hfov_deg.to_radians())
    }

    /// Focal length in pixels for an image `width` pixels wide.
    pub fn focal_px(&self, width: u32) -> f64 {
        self.focal_n() * width as f64
    }

    /// Bearing in the car frame (rad, + = left) of image column `u`.
    pub fn bearing(&self, u: f64, width: u32) -> f64 {
        self.yaw_deg.to_radians() + ((width as f64 / 2.0 - u) / self.focal_px(width)).atan()
    }

    /// Car-frame (x, y) of the point at pixel (u, v) with depth `z` (m, along the optical
    /// axis, as the OAK-D stereo depth gives it).
    pub fn to_car(&self, u: f64, v: f64, z: f64, width: u32, height: u32) -> (f64, f64) {
        let w = width as f64;
        project(self.focal_n(), self.yaw_deg.to_radians(), self.x, self.pitch_deg.to_radians(), (u - w / 2.0) / w, (v - height as f64 / 2.0) / w, z)
    }

    /// Car-frame (x, y, height above the ground) of the point at pixel (u, v) with depth `z`.
    pub fn to_car_3d(&self, u: f64, v: f64, z: f64, width: u32, height: u32) -> (f64, f64, f64) {
        let w = width as f64;
        let (un, vn) = ((u - w / 2.0) / w, (v - height as f64 / 2.0) / w);
        let (x, y) = project(self.focal_n(), self.yaw_deg.to_radians(), self.x, self.pitch_deg.to_radians(), un, vn, z);
        let th = self.pitch_deg.to_radians();
        // up = -Y cos(th) - Z sin(th), relative to the camera.
        (x, y, self.height - vn * z / self.focal_n() * th.cos() - z * th.sin())
    }

    /// Depth (m, along the optical axis) of a point on the ground seen at row `v`: for
    /// the bottom of an object's box when the stereo depth has nothing (too far, no
    /// texture). None above the horizon or when height and tilt are not calibrated.
    pub fn ground_depth(&self, v: f64, width: u32, height: u32) -> Option<f64> {
        if self.ground_fits == 0 {
            return None;
        }
        let vn = (v - height as f64 / 2.0) / (self.focal_n() * width as f64);
        let th = self.pitch_deg.to_radians();
        // up = -Y cos(th) - Z sin(th) with Y = vn z, Z = z; the ground is at up = -height.
        let den = vn * th.cos() + th.sin();
        (den > 0.02).then(|| self.height / den).filter(|z| *z < 30.0)
    }

    /// One line for the logs and the website.
    pub fn summary(&self) -> String {
        let aim = if self.yaw_deg.abs() < 0.05 {
            "straight ahead".to_string()
        } else {
            format!("{:.1}° {}", self.yaw_deg.abs(), if self.yaw_deg > 0.0 { "left" } else { "right" })
        };
        let lidar = if self.lidar_samples > 0 {
            format!("aligned to the lidar from {} matches ({:.0} cm RMS)", self.lidar_samples, self.lidar_rms * 100.0)
        } else {
            "not yet aligned to the lidar (needs objects at several bearings)".to_string()
        };
        let ground = if self.ground_fits > 0 {
            format!("{:.2} m high, tilted {:.1}° {} (from the floor)", self.height, self.pitch_deg.abs(), if self.pitch_deg >= 0.0 { "down" } else { "up" })
        } else {
            "height and tilt not yet measured (needs the floor in view)".to_string()
        };
        format!("field of view {:.1}°, aimed {aim}, {:.2} m ahead of the rear axle; {ground}; {lidar}", self.hfov_deg, self.x)
    }

    pub fn to_json(&self) -> Value {
        json!({
            "hfov_deg": self.hfov_deg,
            "yaw_deg": self.yaw_deg,
            "x": self.x,
            "height": self.height,
            "pitch_deg": self.pitch_deg,
            "lidar_samples": self.lidar_samples,
            "lidar_rms": if self.lidar_rms.is_finite() { json!(self.lidar_rms) } else { Value::Null },
            "ground_fits": self.ground_fits,
        })
    }

    /// Values from `to_json`; None if a value is missing or out of range.
    pub fn from_json(v: &Value) -> Option<CameraCalibration> {
        let f = |k: &str| v.get(k).and_then(Value::as_f64);
        let c = CameraCalibration {
            hfov_deg: f("hfov_deg")?,
            yaw_deg: f("yaw_deg")?,
            x: f("x")?,
            height: f("height")?,
            pitch_deg: f("pitch_deg")?,
            lidar_samples: v.get("lidar_samples").and_then(Value::as_u64).unwrap_or(0) as usize,
            lidar_rms: f("lidar_rms").unwrap_or(f64::NAN),
            ground_fits: v.get("ground_fits").and_then(Value::as_u64).unwrap_or(0) as usize,
        };
        c.plausible().then_some(c)
    }

    pub fn load(path: &Path) -> Option<CameraCalibration> {
        let text = std::fs::read_to_string(path).ok()?;
        CameraCalibration::from_json(&serde_json::from_str(&text).ok()?)
    }

    /// Write atomically (temporary file, then rename).
    pub fn save(&self, path: &Path) -> std::io::Result<()> {
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir)?;
        }
        let tmp = path.with_extension("json.tmp");
        std::fs::write(&tmp, serde_json::to_string_pretty(&self.to_json()).unwrap_or_default() + "\n")?;
        std::fs::rename(&tmp, path)
    }

    fn plausible(&self) -> bool {
        (HFOV_RANGE.0..=HFOV_RANGE.1).contains(&self.hfov_deg)
            && self.yaw_deg.abs() <= MAX_YAW_DEG
            && (X_RANGE.0..=X_RANGE.1).contains(&self.x)
            && (HEIGHT_RANGE.0..=HEIGHT_RANGE.1).contains(&self.height)
            && (PITCH_RANGE.0..=PITCH_RANGE.1).contains(&self.pitch_deg)
    }
}

const HFOV_RANGE: (f64, f64) = (35.0, 120.0);
const MAX_YAW_DEG: f64 = 20.0;
const X_RANGE: (f64, f64) = (-0.3, 1.5);
const HEIGHT_RANGE: (f64, f64) = (0.03, 1.5);
const PITCH_RANGE: (f64, f64) = (-15.0, 50.0);

fn focal_n(hfov: f64) -> f64 {
    0.5 / (hfov / 2.0).tan()
}

fn hfov_of(fnorm: f64) -> f64 {
    2.0 * (0.5 / fnorm).atan()
}

/// Car-frame (x, y) of a pixel at normalised offsets (un, vn) from the image centre
/// (divided by the image width) with optical-axis depth z, for a camera with normalised
/// focal length `fnorm`, yaw `yaw` (rad, + = left), position `cam_x` and pitch `pitch`
/// (rad, + = down).
fn project(fnorm: f64, yaw: f64, cam_x: f64, pitch: f64, un: f64, vn: f64, z: f64) -> (f64, f64) {
    // Camera coordinates: X right, Y down, Z forward.
    let (xc, yc) = (un * z / fnorm, vn * z / fnorm);
    let forward = z * pitch.cos() - yc * pitch.sin();
    let left = -xc;
    let (s, c) = yaw.sin_cos();
    (cam_x + forward * c - left * s, forward * s + left * c)
}

// ---------------------------------------------------------------------------------------
// Floor fit: height and pitch

/// A floor plane found in one depth image.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ground {
    pub height: f64,
    pub pitch_deg: f64,
    pub roll_deg: f64,
    /// Share of the sampled points on the plane.
    pub inliers: f64,
}

/// Fit the floor in a 16UC1 depth image (millimetres, little-endian, 0 = no depth),
/// `dw` x `dh` pixels with rows `stride` pixels apart, using its lower part. `hfov_deg`
/// is the current field of view of that image. None if no floor-like plane covers most of
/// the lower image (an obstacle in front, a wall, too little depth).
pub fn fit_ground(depth_le: &[u8], dw: usize, dh: usize, stride: usize, hfov_deg: f64) -> Option<Ground> {
    if dw < 16 || dh < 16 || stride < dw || depth_le.len() < stride * dh * 2 {
        return None;
    }
    let f = focal_n(hfov_deg.to_radians()) * dw as f64;
    let (cx, cy) = (dw as f64 / 2.0, dh as f64 / 2.0);
    // The lower 40 % of the image, on a grid of about 40 x 30 points.
    let (y0, step_x) = (dh * 6 / 10, (dw / 40).max(1));
    let step_y = ((dh - y0) / 30).max(1);
    let mut pts = Vec::with_capacity(1300);
    for y in (y0..dh).step_by(step_y) {
        for x in (0..dw).step_by(step_x) {
            let i = (y * stride + x) * 2;
            let mm = u16::from_le_bytes([depth_le[i], depth_le[i + 1]]);
            if mm > 100 && mm < 8000 {
                let z = mm as f64 / 1000.0;
                pts.push([(x as f64 - cx) * z / f, (y as f64 - cy) * z / f, z]);
            }
        }
    }
    if pts.len() < 150 {
        return None;
    }
    // RANSAC: the plane with most points within 2.5 cm (plus 1 % of their depth).
    let mut rng = 0x2545_f491_4f6c_dd1du64;
    let mut next = |n: usize| {
        rng ^= rng << 13;
        rng ^= rng >> 7;
        rng ^= rng << 17;
        (rng % n as u64) as usize
    };
    let mut best: Option<([f64; 3], f64, usize)> = None;
    for _ in 0..150 {
        let (a, b, c) = (pts[next(pts.len())], pts[next(pts.len())], pts[next(pts.len())]);
        let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let mut n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        if len < 1e-9 {
            continue;
        }
        // Normal pointing up, towards the camera (-Y in camera coordinates).
        let sign = if n[1] > 0.0 { -1.0 } else { 1.0 };
        n = [n[0] * sign / len, n[1] * sign / len, n[2] * sign / len];
        let d = n[0] * a[0] + n[1] * a[1] + n[2] * a[2];
        if !floor_like(&n, -d) {
            continue;
        }
        let count = pts.iter().filter(|p| on_plane(&n, d, p)).count();
        if best.is_none_or(|(_, _, c)| count > c) {
            best = Some((n, d, count));
        }
    }
    let (mut n, mut d, mut count) = best?;
    // A plane through three noisy points is a rough answer (a few degrees off with the
    // noise of real stereo depth): fit the plane to all its inliers, twice. In inverse
    // depth the plane n·P = d is linear, 1/z = (n0 X/z + n1 Y/z + n2) / d, the stereo
    // noise is the same at every distance and the position in the image is exact.
    for _ in 0..2 {
        let (mut a, mut b) = ([[0.0; 3]; 3], [0.0; 3]);
        for p in pts.iter().filter(|p| on_plane(&n, d, p)) {
            let row = [p[0] / p[2], p[1] / p[2], 1.0];
            for i in 0..3 {
                for j in 0..3 {
                    a[i][j] += row[i] * row[j];
                }
                b[i] += row[i] / p[2];
            }
        }
        // q = n / d; d is negative for a normal that points up from a floor below.
        let Some(q) = solve3(a, b) else { break };
        let len = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2]).sqrt();
        let (n2, d2) = ([-q[0] / len, -q[1] / len, -q[2] / len], -1.0 / len);
        if !floor_like(&n2, -d2) {
            break;
        }
        (n, d) = (n2, d2);
        count = pts.iter().filter(|p| on_plane(&n, d, p)).count();
    }
    let share = count as f64 / pts.len() as f64;
    if share < 0.5 || count < 100 {
        return None;
    }
    // The up direction in camera coordinates is (0, -cos p, -sin p) for pitch p (down +).
    Some(Ground { height: -d, pitch_deg: (-n[2]).atan2(-n[1]).to_degrees(), roll_deg: n[0].asin().to_degrees(), inliers: share })
}

/// Is the point within 2.5 cm (plus 1 % of its depth) of the plane n·P = d?
fn on_plane(n: &[f64; 3], d: f64, p: &[f64; 3]) -> bool {
    (n[0] * p[0] + n[1] * p[1] + n[2] * p[2] - d).abs() < 0.025 + 0.01 * p[2]
}

/// A plane below the camera, roughly level across, tilted within the pitch range.
fn floor_like(n: &[f64; 3], height: f64) -> bool {
    let pitch = (-n[2]).atan2(-n[1]).to_degrees();
    (HEIGHT_RANGE.0..=HEIGHT_RANGE.1).contains(&height) && n[0].abs() < 0.26 && (PITCH_RANGE.0..=PITCH_RANGE.1).contains(&pitch)
}

// ---------------------------------------------------------------------------------------
// Camera to lidar: field of view, yaw, position

/// The lidar position of an object the camera sees, if the scan has one where the camera
/// puts it. `points` are the scan in the car frame; `predicted` the camera's estimate of
/// the object's position; `cam` the camera position; `half_angle` (rad) how far either
/// side of the predicted bearing to look (about half the box's width). The returns on the
/// object's near face (within 15 cm of the closest) are averaged.
pub fn match_lidar(points: &[(f64, f64)], predicted: (f64, f64), cam: (f64, f64), half_angle: f64) -> Option<(f64, f64)> {
    let (pdx, pdy) = (predicted.0 - cam.0, predicted.1 - cam.1);
    let (p_range, p_bearing) = (pdx.hypot(pdy), pdy.atan2(pdx));
    let gate = 0.3 + 0.2 * p_range;
    let near: Vec<(f64, f64, f64)> = points
        .iter()
        .filter_map(|&(x, y)| {
            let (dx, dy) = (x - cam.0, y - cam.1);
            let r = dx.hypot(dy);
            let db = crate::wrap_pi(dy.atan2(dx) - p_bearing).abs();
            (db <= half_angle && (r - p_range).abs() <= gate).then_some((r, x, y))
        })
        .collect();
    let closest = near.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let face: Vec<&(f64, f64, f64)> = near.iter().filter(|p| p.0 <= closest + 0.15).collect();
    if face.len() < 3 {
        return None;
    }
    let n = face.len() as f64;
    Some((face.iter().map(|p| p.1).sum::<f64>() / n, face.iter().map(|p| p.2).sum::<f64>() / n))
}

/// One camera/lidar correspondence.
#[derive(Clone, Copy, Debug)]
pub struct Sample {
    /// Pixel offsets from the image centre divided by the image width.
    pub un: f64,
    pub vn: f64,
    /// Stereo depth along the optical axis, m.
    pub z: f64,
    /// The object's lidar position in the car frame.
    pub lidar: (f64, f64),
}

impl Sample {
    pub fn new(u: f64, v: f64, width: u32, height: u32, z: f64, lidar: (f64, f64)) -> Sample {
        let w = width as f64;
        Sample { un: (u - w / 2.0) / w, vn: (v - height as f64 / 2.0) / w, z, lidar }
    }

    /// Grid cell (5° of bearing, 0.75 m of depth) used to keep the samples spread out.
    fn cell(&self, fnorm: f64) -> (i32, i32) {
        ((self.un / fnorm).atan().to_degrees().div_euclid(5.0) as i32, (self.z / 0.75) as i32)
    }
}

/// Result of a camera/lidar fit.
#[derive(Clone, Copy, Debug)]
pub struct LidarFit {
    pub hfov_deg: f64,
    pub yaw_deg: f64,
    pub x: f64,
    /// RMS of the inliers' residuals, m.
    pub rms: f64,
    pub inliers: usize,
    /// Spread (standard deviation) of the samples' bearings, deg.
    pub spread_deg: f64,
}

/// Fit field of view, yaw and x to the samples, starting from and weakly held to `prior`
/// (its hfov, yaw and x; its pitch is used as is). The field of view is only learnt when
/// the samples' bearings are spread (`min_spread_deg`); otherwise it stays at the prior.
pub fn fit_lidar(samples: &[Sample], prior: &CameraCalibration, start: &CameraCalibration, min_spread_deg: f64) -> Option<LidarFit> {
    if samples.len() < 8 {
        return None;
    }
    let pitch = start.pitch_deg.to_radians();
    let f0 = prior.focal_n();
    let bearings: Vec<f64> = samples.iter().map(|s| (s.un / f0).atan().to_degrees()).collect();
    let mean = bearings.iter().sum::<f64>() / bearings.len() as f64;
    let spread = (bearings.iter().map(|b| (b - mean).powi(2)).sum::<f64>() / bearings.len() as f64).sqrt();
    // Priors, as standard deviations: the field of view to 15 % of the configured one,
    // or held where it is (learnt earlier, or configured) when the samples cannot tell
    // it; yaw to 8°, position to 20 cm.
    let spread_ok = spread >= min_spread_deg;
    let sigma = [if spread_ok { 0.15 * f0 } else { 0.002 * f0 }, 8f64.to_radians(), 0.2];
    let prior_p = [if spread_ok { f0 } else { start.focal_n() }, prior.yaw_deg.to_radians(), prior.x];
    let mut p = [start.focal_n(), start.yaw_deg.to_radians(), start.x];
    // Residuals are scaled by this to weigh the priors against the samples.
    const MEAS_SIGMA: f64 = 0.05;
    const HUBER: f64 = 0.10;
    let residuals = |p: &[f64; 3], out: &mut Vec<f64>| {
        out.clear();
        for s in samples {
            let (x, y) = project(p[0], p[1], p[2], pitch, s.un, s.vn, s.z);
            out.push(x - s.lidar.0);
            out.push(y - s.lidar.1);
        }
        for i in 0..3 {
            out.push((p[i] - prior_p[i]) / sigma[i] * MEAS_SIGMA);
        }
    };
    let (mut r, mut rp) = (Vec::new(), Vec::new());
    for iter in 0..25 {
        residuals(&p, &mut r);
        // Huber weights per sample (on its 2-D residual), and once the fit has settled,
        // none for clear mismatches (another object, a person who moved); priors weigh 1.
        let mut w = vec![1.0; r.len()];
        for i in 0..samples.len() {
            let e = r[2 * i].hypot(r[2 * i + 1]);
            let wi = if e <= HUBER {
                1.0
            } else if iter >= 8 && e > 0.3 {
                0.0
            } else {
                HUBER / e
            };
            w[2 * i] = wi;
            w[2 * i + 1] = wi;
        }
        // Numerical Jacobian, then the normal equations JᵀWJ Δ = -JᵀWr.
        let mut jt = [[0.0; 3]; 3];
        let mut g = [0.0; 3];
        let mut cols = [Vec::new(), Vec::new(), Vec::new()];
        for (k, col) in cols.iter_mut().enumerate() {
            let h = 1e-6 * p[k].abs().max(1.0);
            let mut q = p;
            q[k] += h;
            residuals(&q, &mut rp);
            *col = rp.iter().zip(&r).map(|(a, b)| (a - b) / h).collect();
        }
        for a in 0..3 {
            for b in 0..3 {
                jt[a][b] = (0..r.len()).map(|i| w[i] * cols[a][i] * cols[b][i]).sum();
            }
            g[a] = -(0..r.len()).map(|i| w[i] * cols[a][i] * r[i]).sum::<f64>();
        }
        let delta = solve3(jt, g)?;
        for k in 0..3 {
            p[k] += delta[k];
        }
        p[0] = p[0].max(0.05);
        if iter >= 9 && delta[0].abs() < 1e-7 && delta[1].abs() < 1e-7 && delta[2].abs() < 1e-6 {
            break;
        }
    }
    residuals(&p, &mut r);
    let errs: Vec<f64> = (0..samples.len()).map(|i| r[2 * i].hypot(r[2 * i + 1])).collect();
    let inl: Vec<f64> = errs.iter().copied().filter(|e| *e < 0.3).collect();
    if inl.is_empty() {
        return None;
    }
    let rms = (inl.iter().map(|e| e * e).sum::<f64>() / inl.len() as f64).sqrt();
    Some(LidarFit { hfov_deg: hfov_of(p[0]).to_degrees(), yaw_deg: p[1].to_degrees(), x: p[2], rms, inliers: inl.len(), spread_deg: spread })
}

/// Solve a 3x3 linear system (Gaussian elimination with partial pivoting).
fn solve3(mut a: [[f64; 3]; 3], mut b: [f64; 3]) -> Option<[f64; 3]> {
    for c in 0..3 {
        let piv = (c..3).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))?;
        if a[piv][c].abs() < 1e-15 {
            return None;
        }
        a.swap(c, piv);
        b.swap(c, piv);
        for r in c + 1..3 {
            let (pivot, f) = (a[c], a[r][c] / a[c][c]);
            for (v, p) in a[r].iter_mut().zip(pivot).skip(c) {
                *v -= f * p;
            }
            b[r] -= f * b[c];
        }
    }
    let mut x = [0.0; 3];
    for r in (0..3).rev() {
        x[r] = (b[r] - (r + 1..3).map(|k| a[r][k] * x[k]).sum::<f64>()) / a[r][r];
    }
    Some(x)
}

// ---------------------------------------------------------------------------------------
// The running calibrator

/// What changed after new data.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Update {
    None,
    Ground,
    Lidar,
}

/// Collects floor fits and lidar matches and keeps the calibration current.
pub struct AutoCalibrator {
    pub cal: CameraCalibration,
    prior: CameraCalibration,
    samples: VecDeque<Sample>,
    new_samples: usize,
    grounds: VecDeque<Ground>,
    /// Samples needed before the first lidar fit.
    pub min_samples: usize,
    /// Bearing spread (deg) needed to learn the field of view.
    pub min_spread_deg: f64,
}

const MAX_SAMPLES: usize = 600;
const PER_CELL: usize = 6;
const GROUND_WINDOW: usize = 25;
const REFIT_EVERY: usize = 15;
const MAX_FIT_RMS: f64 = 0.15;

impl AutoCalibrator {
    /// `prior`: the configured values. `saved`: a calibration from an earlier run.
    pub fn new(prior: CameraCalibration, saved: Option<CameraCalibration>) -> AutoCalibrator {
        AutoCalibrator {
            cal: saved.unwrap_or(prior),
            prior,
            samples: VecDeque::new(),
            new_samples: 0,
            grounds: VecDeque::new(),
            min_samples: 30,
            min_spread_deg: 8.0,
        }
    }

    /// Forget everything learnt: back to the configured values.
    pub fn reset(&mut self) {
        self.cal = self.prior;
        self.samples.clear();
        self.grounds.clear();
        self.new_samples = 0;
    }

    pub fn sample_count(&self) -> usize {
        self.samples.len()
    }

    /// A floor fit from the depth image. Height and pitch follow the median of the
    /// recent fits.
    pub fn add_ground(&mut self, g: Ground) -> Update {
        self.grounds.push_back(g);
        if self.grounds.len() > GROUND_WINDOW {
            self.grounds.pop_front();
        }
        if self.grounds.len() < 5 {
            return Update::None;
        }
        let med = |f: fn(&Ground) -> f64| {
            let mut v: Vec<f64> = self.grounds.iter().map(f).collect();
            v.sort_by(f64::total_cmp);
            v[v.len() / 2]
        };
        let (h, p) = (med(|g| g.height), med(|g| g.pitch_deg));
        let changed = (h - self.cal.height).abs() > 0.005 || (p - self.cal.pitch_deg).abs() > 0.2 || self.cal.ground_fits == 0;
        self.cal.height = h;
        self.cal.pitch_deg = p;
        self.cal.ground_fits = self.cal.ground_fits.saturating_add(1);
        if changed {
            Update::Ground
        } else {
            Update::None
        }
    }

    /// A camera/lidar match. Refits every few new samples once there are enough.
    pub fn add_sample(&mut self, s: Sample) -> Update {
        // (One sample that is not a number would spoil every fit it is part of.)
        if !(0.3..=8.0).contains(&s.z) || ![s.un, s.vn, s.lidar.0, s.lidar.1].iter().all(|v| v.is_finite()) {
            return Update::None;
        }
        let f = self.prior.focal_n();
        let cell = s.cell(f);
        let in_cell: Vec<usize> = (0..self.samples.len()).filter(|&i| self.samples[i].cell(f) == cell).collect();
        if in_cell.len() >= PER_CELL {
            self.samples.remove(in_cell[0]);
        } else if self.samples.len() >= MAX_SAMPLES {
            self.samples.pop_front();
        }
        self.samples.push_back(s);
        self.new_samples += 1;
        if self.samples.len() < self.min_samples || self.new_samples < REFIT_EVERY {
            return Update::None;
        }
        self.new_samples = 0;
        self.refit()
    }

    fn refit(&mut self) -> Update {
        let samples: Vec<Sample> = self.samples.iter().copied().collect();
        let cells: std::collections::HashSet<(i32, i32)> = samples.iter().map(|s| s.cell(self.prior.focal_n())).collect();
        if cells.len() < 4 {
            return Update::None;
        }
        let Some(fit) = fit_lidar(&samples, &self.prior, &self.cal, self.min_spread_deg) else {
            return Update::None;
        };
        let mut next = self.cal;
        next.hfov_deg = fit.hfov_deg;
        next.yaw_deg = fit.yaw_deg;
        next.x = fit.x;
        next.lidar_samples = fit.inliers;
        next.lidar_rms = fit.rms;
        if fit.rms > MAX_FIT_RMS || fit.inliers * 2 < samples.len() || !next.plausible() {
            return Update::None;
        }
        self.cal = next;
        Update::Lidar
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const W: u32 = 640;
    const H: u32 = 400;

    fn truth() -> CameraCalibration {
        CameraCalibration { hfov_deg: 62.0, yaw_deg: 3.0, x: 0.33, height: 0.22, pitch_deg: 9.0, lidar_samples: 0, lidar_rms: f64::NAN, ground_fits: 1 }
    }

    /// The image column and depth at which a camera with calibration `c` sees the car-frame
    /// point (x, y) at the height of the image's centre row.
    fn observe(c: &CameraCalibration, x: f64, y: f64) -> (f64, f64) {
        let (dx, dy) = (x - c.x, y);
        let yaw = c.yaw_deg.to_radians();
        let (fwd, left) = (dx * yaw.cos() + dy * yaw.sin(), -dx * yaw.sin() + dy * yaw.cos());
        // Centre row: vn = 0, so forward = z cos(pitch).
        let z = fwd / c.pitch_deg.to_radians().cos();
        let u = W as f64 / 2.0 - left / z * c.focal_px(W);
        (u, z)
    }

    #[test]
    fn projection_round_trips() {
        let c = truth();
        let (u, z) = observe(&c, 2.5, -0.6);
        let (x, y) = c.to_car(u, H as f64 / 2.0, z, W, H);
        assert!((x - 2.5).abs() < 1e-9 && (y + 0.6).abs() < 1e-9, "{x} {y}");
        assert!((c.bearing(W as f64 / 2.0, W) - 3f64.to_radians()).abs() < 1e-12);
    }

    #[test]
    fn learns_fov_yaw_and_position_from_lidar_matches() {
        let t = truth();
        let prior = CameraCalibration::configured(69.0, 0.40, 0.22, 9.0);
        let mut cal = AutoCalibrator::new(prior, None);
        let mut rng = 7u64;
        let mut noise = || {
            rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((rng >> 33) as f64 / (1u64 << 31) as f64) - 0.5
        };
        let mut updated = false;
        for i in 0..400 {
            let bearing = (-25.0 + 50.0 * ((i * 37) % 100) as f64 / 100.0).to_radians();
            let range = 0.8 + 4.0 * ((i * 53) % 100) as f64 / 100.0;
            let (x, y) = (t.x + range * bearing.cos(), range * bearing.sin());
            let (u, z) = observe(&t, x, y);
            if !(0.0..W as f64).contains(&u) {
                continue;
            }
            // Depth noise 1 %, lidar noise 2 cm, and one wrong match in ten.
            let z = z * (1.0 + 0.02 * noise());
            let lidar = if i % 10 == 3 { (x + 0.8, y - 0.5) } else { (x + 0.04 * noise(), y + 0.04 * noise()) };
            updated |= cal.add_sample(Sample::new(u, H as f64 / 2.0, W, H, z, lidar)) == Update::Lidar;
        }
        assert!(updated);
        let c = cal.cal;
        assert!((c.hfov_deg - 62.0).abs() < 1.0, "hfov {}", c.hfov_deg);
        assert!((c.yaw_deg - 3.0).abs() < 0.5, "yaw {}", c.yaw_deg);
        assert!((c.x - 0.33).abs() < 0.04, "x {}", c.x);
        assert!(c.lidar_rms < 0.05, "rms {}", c.lidar_rms);
        assert!(c.summary().contains("aligned to the lidar"));
    }

    #[test]
    fn keeps_the_field_of_view_when_everything_is_straight_ahead() {
        let t = truth();
        let prior = CameraCalibration::configured(69.0, 0.40, 0.22, 9.0);
        let mut cal = AutoCalibrator::new(prior, None);
        for i in 0..200 {
            let range = 1.0 + 3.0 * (i % 50) as f64 / 50.0;
            let bearing = ((i % 3) as f64 - 1.0).to_radians();
            let (x, y) = (t.x + range * bearing.cos(), range * bearing.sin());
            let (u, z) = observe(&t, x, y);
            cal.add_sample(Sample::new(u, H as f64 / 2.0, W, H, z, (x, y)));
        }
        // Too few distinct cells, or no spread: the field of view is not guessed.
        assert!((cal.cal.hfov_deg - 69.0).abs() < 0.5, "{}", cal.cal.hfov_deg);
        // Nor is a field of view learnt in an earlier run forgotten.
        let saved = CameraCalibration { hfov_deg: 62.0, lidar_samples: 100, ..prior };
        let mut cal = AutoCalibrator::new(prior, Some(saved));
        for i in 0..200 {
            let range = 1.0 + 3.0 * (i % 50) as f64 / 50.0;
            let bearing = ((i % 3) as f64 - 1.0).to_radians();
            let (x, y) = (t.x + range * bearing.cos(), range * bearing.sin());
            let (u, z) = observe(&t, x, y);
            cal.add_sample(Sample::new(u, H as f64 / 2.0, W, H, z, (x, y)));
        }
        assert!((cal.cal.hfov_deg - 62.0).abs() < 0.5, "{}", cal.cal.hfov_deg);
    }

    /// A depth image of a flat floor seen by a camera at `height`, tilted down `pitch`.
    fn floor_image(hfov_deg: f64, height: f64, pitch_deg: f64, wall_from_col: Option<usize>) -> Vec<u8> {
        let f = focal_n(hfov_deg.to_radians()) * W as f64;
        let th = pitch_deg.to_radians();
        let mut out = vec![0u8; (W * H * 2) as usize];
        for v in 0..H as usize {
            for u in 0..W as usize {
                let vn = (v as f64 - H as f64 / 2.0) / f;
                let den = vn * th.cos() + th.sin();
                let mut z = if den > 0.0 { height / den } else { 0.0 };
                if wall_from_col.is_some_and(|c| u >= c) {
                    z = 0.9;
                }
                let mm = if z > 0.0 && z < 10.0 { (z * 1000.0) as u16 } else { 0 };
                let i = (v * W as usize + u) * 2;
                out[i..i + 2].copy_from_slice(&mm.to_le_bytes());
            }
        }
        out
    }

    #[test]
    fn finds_height_and_tilt_from_the_floor() {
        let img = floor_image(69.0, 0.22, 9.0, None);
        let g = fit_ground(&img, W as usize, H as usize, W as usize, 69.0).unwrap();
        assert!((g.height - 0.22).abs() < 0.01, "{g:?}");
        assert!((g.pitch_deg - 9.0).abs() < 0.7, "{g:?}");
        assert!(g.roll_deg.abs() < 1.0);
        // An obstacle filling a third of the view does not move the floor.
        let img = floor_image(69.0, 0.22, 9.0, Some(420));
        let g = fit_ground(&img, W as usize, H as usize, W as usize, 69.0).unwrap();
        assert!((g.height - 0.22).abs() < 0.01 && (g.pitch_deg - 9.0).abs() < 0.7, "{g:?}");
        // A wall across the whole view is not a floor.
        let wall = floor_image(69.0, 0.22, 9.0, Some(0));
        assert!(fit_ground(&wall, W as usize, H as usize, W as usize, 69.0).is_none());
    }

    #[test]
    fn ground_fits_set_height_pitch_and_ground_depth() {
        let mut cal = AutoCalibrator::new(CameraCalibration::configured(69.0, 0.4, 0.15, 0.0), None);
        assert_eq!(cal.cal.ground_depth(380.0, W, H), None);
        for i in 0..6 {
            let g = Ground { height: 0.20 + 0.001 * i as f64, pitch_deg: 10.0, roll_deg: 0.0, inliers: 0.9 };
            cal.add_ground(g);
        }
        assert!((cal.cal.height - 0.203).abs() < 0.002 && (cal.cal.pitch_deg - 10.0).abs() < 1e-9);
        // The bottom row of the image is close, the horizon has no ground.
        let near = cal.cal.ground_depth(399.0, W, H).unwrap();
        assert!(near > 0.25 && near < 0.6, "{near}");
        let f = cal.cal.focal_px(W);
        let horizon = H as f64 / 2.0 - f * 10f64.to_radians().tan();
        assert_eq!(cal.cal.ground_depth(horizon - 5.0, W, H), None);
    }

    #[test]
    fn matches_the_near_face_of_the_object() {
        // A person's legs 2 m ahead, a wall behind them and a pole off to the side.
        let mut pts = vec![(2.40, 0.05), (2.42, 0.10), (2.41, 0.0), (2.45, 0.12)];
        pts.extend((0..20).map(|i| (4.0, -1.0 + i as f64 * 0.1)));
        pts.push((2.4, 1.5));
        let m = match_lidar(&pts, (2.3, 0.0), (0.4, 0.0), 4f64.to_radians()).unwrap();
        assert!((m.0 - 2.42).abs() < 0.02 && (m.1 - 0.06).abs() < 0.03, "{m:?}");
        assert!(match_lidar(&pts, (1.0, -1.0), (0.4, 0.0), 3f64.to_radians()).is_none());
    }

    #[test]
    fn saves_and_loads() {
        let c = truth();
        let path = std::env::temp_dir().join(format!("robocar-camcal-{}.json", std::process::id()));
        c.save(&path).unwrap();
        let back = CameraCalibration::load(&path).unwrap();
        assert!((back.hfov_deg - c.hfov_deg).abs() < 1e-12 && back.ground_fits == 1 && back.lidar_rms.is_nan());
        std::fs::write(&path, r#"{"hfov_deg": 300, "yaw_deg": 0, "x": 0, "height": 0.2, "pitch_deg": 0}"#).unwrap();
        assert!(CameraCalibration::load(&path).is_none());
        std::fs::remove_file(&path).unwrap();
    }

    /// Objects around the car as the detector sees them, for `frames` frames: a camera
    /// that really is `truth`, a lidar, and the node's own matching (`match_lidar` around
    /// where the current calibration puts each object). `width` is the objects' width (m):
    /// about 0.45 for people, 0.1 for posts. `moved` of them have moved up to 30 cm
    /// sideways between the camera frame and the scan. Returns how many matches were found.
    fn watch_objects(truth: &CameraCalibration, cal: &mut AutoCalibrator, frames: usize, width: f64, seed: u64, moved: f64) -> usize {
        let mut rng = seed;
        let mut random = || {
            rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (rng >> 11) as f64 / (1u64 << 53) as f64
        };
        let mut matched = 0;
        for _ in 0..frames {
            // Three objects in view, a wall 7 m ahead, and what the lidar returns from them.
            let objects: Vec<(f64, f64)> = (0..3)
                .map(|_| {
                    let (bearing, range) = ((-26.0 + 52.0 * random()).to_radians(), 1.0 + 3.5 * random());
                    (truth.x + range * bearing.cos(), range * bearing.sin())
                })
                .collect();
            let mut scan: Vec<(f64, f64)> = (0..160).map(|i| (7.0, -4.0 + 0.05 * i as f64)).collect();
            for &(x, y) in &objects {
                let n = (width / 0.03).ceil() as usize + 1;
                let y = if random() < moved { y + 0.6 * (random() - 0.5) } else { y };
                scan.extend((0..n).map(|i| (x + 0.02 * (random() - 0.5), y - width / 2.0 + width * i as f64 / (n - 1) as f64)));
            }
            for &(x, y) in &objects {
                let (u, z) = observe(truth, x, y);
                if !(20.0..W as f64 - 20.0).contains(&u) {
                    continue;
                }
                let z = z * (1.0 + 0.04 * (random() - 0.5));
                let c = cal.cal;
                let focal = c.focal_px(W);
                let half_angle = (0.6 * (width * truth.focal_px(W) / z / 2.0 / focal).atan()).clamp(1.5f64.to_radians(), 8f64.to_radians());
                let v = H as f64 / 2.0;
                if let Some(l) = match_lidar(&scan, c.to_car(u, v, z, W, H), (c.x, 0.0), half_angle) {
                    matched += 1;
                    cal.add_sample(Sample::new(u, v, W, H, z, l));
                }
            }
        }
        matched
    }

    #[test]
    fn learns_from_its_own_matching_whatever_the_objects_are() {
        // The whole loop as the detector runs it: the matches are looked for where the
        // calibration so far puts the objects, starting from the configured values.
        let t = truth();
        for (width, yaw_tol, hfov_tol) in [(0.10, 0.5, 1.0), (0.45, 2.0, 2.0)] {
            let mut cal = AutoCalibrator::new(CameraCalibration::configured(69.0, 0.40, 0.22, 9.0), None);
            let matched = watch_objects(&t, &mut cal, 600, width, 5, 0.0);
            let c = cal.cal;
            assert!(matched > 1000 && c.lidar_samples > 100, "{matched} matches: {}", c.summary());
            assert!((c.yaw_deg - 3.0).abs() < yaw_tol && (c.hfov_deg - 62.0).abs() < hfov_tol && (c.x - 0.33).abs() < 0.05, "width {width}: {}", c.summary());
        }
    }

    #[test]
    fn people_who_move_between_the_frame_and_the_scan_do_not_bend_it() {
        let t = truth();
        let mut cal = AutoCalibrator::new(CameraCalibration::configured(69.0, 0.40, 0.22, 9.0), None);
        watch_objects(&t, &mut cal, 600, 0.45, 6, 0.4);
        let c = cal.cal;
        assert!((c.yaw_deg - 3.0).abs() < 2.5 && (c.hfov_deg - 62.0).abs() < 3.0 && (c.x - 0.33).abs() < 0.08, "{}", c.summary());
    }

    #[test]
    fn recovers_from_a_saved_calibration_that_is_wrong() {
        // The camera was turned 10° and given another lens since the last run.
        let t = truth();
        let saved = CameraCalibration { yaw_deg: 13.0, hfov_deg: 80.0, lidar_samples: 200, lidar_rms: 0.03, ..t };
        let mut cal = AutoCalibrator::new(CameraCalibration::configured(69.0, 0.40, 0.22, 9.0), Some(saved));
        watch_objects(&t, &mut cal, 2500, 0.45, 9, 0.0);
        let c = cal.cal;
        assert!((c.yaw_deg - 3.0).abs() < 2.5 && (c.hfov_deg - 62.0).abs() < 3.5, "{}", c.summary());
        // And back to the configured values at once on a reset.
        cal.reset();
        assert!(cal.cal.yaw_deg == 0.0 && cal.cal.hfov_deg == 69.0 && cal.cal.lidar_samples == 0 && cal.sample_count() == 0);
    }

    #[test]
    fn samples_that_are_not_numbers_are_dropped() {
        let mut cal = AutoCalibrator::new(CameraCalibration::configured(69.0, 0.40, 0.22, 9.0), None);
        let good = Sample { un: 0.1, vn: 0.0, z: 2.0, lidar: (2.4, -0.3) };
        for bad in [
            Sample { un: f64::NAN, ..good },
            Sample { vn: f64::INFINITY, ..good },
            Sample { z: f64::NAN, ..good },
            Sample { z: -1.0, ..good },
            Sample { lidar: (f64::NAN, 0.0), ..good },
            Sample { lidar: (2.0, f64::NEG_INFINITY), ..good },
        ] {
            assert_eq!(cal.add_sample(bad), Update::None);
        }
        assert_eq!(cal.sample_count(), 0);
        cal.add_sample(good);
        assert_eq!(cal.sample_count(), 1);
        // Nor does the matching make anything of points that are not numbers.
        let pts = vec![(f64::NAN, 0.0), (2.4, f64::INFINITY), (2.4, 0.0)];
        assert!(match_lidar(&pts, (2.4, 0.0), (0.4, 0.0), 0.1).is_none());
        assert!(match_lidar(&[], (f64::NAN, f64::NAN), (0.4, 0.0), f64::NAN).is_none());
    }

    #[test]
    fn odd_calibration_files_are_not_loaded() {
        let path = std::env::temp_dir().join(format!("robocar-camcal-odd-{}.json", std::process::id()));
        assert!(CameraCalibration::load(&path).is_none(), "no file");
        let rest = r#""x": 0.3, "height": 0.2, "pitch_deg": 0"#;
        for text in [
            String::new(),
            "{".into(),
            "null".into(),
            "[1, 2]".into(),
            "\u{0}\u{1} not json".into(),
            format!(r#"{{"hfov_deg": "wide", "yaw_deg": 0, {rest}}}"#),
            format!(r#"{{"hfov_deg": NaN, "yaw_deg": 0, {rest}}}"#),
            format!(r#"{{"hfov_deg": 69, "yaw_deg": null, {rest}}}"#),
            format!(r#"{{"hfov_deg": 69, "yaw_deg": 45, {rest}}}"#),
            format!(r#"{{"hfov_deg": 1e999, "yaw_deg": 0, {rest}}}"#),
            r#"{"hfov_deg": 69, "yaw_deg": 0, "x": 0.3, "height": -0.2, "pitch_deg": 0}"#.into(),
            r#"{"hfov_deg": 69, "yaw_deg": 0, "x": 0.3, "height": 0.2}"#.into(),
        ] {
            std::fs::write(&path, &text).unwrap();
            assert!(CameraCalibration::load(&path).is_none(), "{text}");
        }
        std::fs::write(&path, [0xffu8, 0xfe, 0x00, 0x80]).unwrap();
        assert!(CameraCalibration::load(&path).is_none(), "not text");
        // Counts that are not counts mean "not calibrated yet"; the largest count does not
        // overflow at the next floor fit.
        std::fs::write(&path, format!(r#"{{"hfov_deg": 69, "yaw_deg": 0, {rest}, "lidar_samples": -3, "lidar_rms": "x", "ground_fits": 18446744073709551615}}"#)).unwrap();
        let c = CameraCalibration::load(&path).unwrap();
        assert!(c.lidar_samples == 0 && c.lidar_rms.is_nan() && c.ground_fits == usize::MAX);
        let mut cal = AutoCalibrator::new(c, Some(c));
        for _ in 0..6 {
            cal.add_ground(Ground { height: 0.2, pitch_deg: 5.0, roll_deg: 0.0, inliers: 0.9 });
        }
        assert!(cal.cal.ground_fits > 0 && cal.cal.pitch_deg == 5.0);
        std::fs::remove_file(&path).unwrap();
    }

    #[test]
    fn one_noisy_frame_gives_a_floor_good_enough_for_the_depth_scan() {
        use crate::depth_scan::{depth_scan, tests::stereo, DepthScanParams};
        // The floor as the OAK-D Lite measures it: disparities in whole pixels (or
        // eighths), with noise and holes. A plane through three such points was up to
        // 2.6° and 3 cm off, and with it the depth scan saw the floor itself as a wall in
        // one frame of seven.
        for subpixel in [false, true] {
            for seed in 1..=12u64 {
                let mut img = floor_image(69.0, 0.22, 9.0, None);
                stereo(&mut img, subpixel, 0.2, seed);
                let g = fit_ground(&img, W as usize, H as usize, W as usize, 69.0).unwrap();
                assert!((g.height - 0.22).abs() < 0.005 && (g.pitch_deg - 9.0).abs() < 0.3 && g.roll_deg.abs() < 0.3, "subpixel {subpixel}, seed {seed}: {g:?}");
                let c = CameraCalibration { height: g.height, pitch_deg: g.pitch_deg, ..CameraCalibration::configured(69.0, 0.33, 0.0, 0.0) };
                let s = depth_scan(&img, W as usize, H as usize, W as usize, &c, &DepthScanParams::default()).unwrap();
                assert!(s.ranges.iter().all(|r| r.is_infinite()), "subpixel {subpixel}, seed {seed}: {} obstacle and {} drop points on a bare floor", s.obstacle_points, s.drop_points);
            }
        }
    }

    #[test]
    fn finds_the_floor_through_stereo_noise_and_refuses_odd_images() {
        use crate::depth_scan::tests::stereo;
        // With a box in the way on one side.
        for subpixel in [false, true] {
            let mut img = floor_image(69.0, 0.22, 9.0, Some(480));
            stereo(&mut img, subpixel, 0.3, 21);
            let g = fit_ground(&img, W as usize, H as usize, W as usize, 69.0).unwrap();
            assert!((g.height - 0.22).abs() < 0.01 && (g.pitch_deg - 9.0).abs() < 0.5, "subpixel {subpixel}: {g:?}");
        }
        let (w, h) = (W as usize, H as usize);
        let floor = floor_image(69.0, 0.22, 9.0, None);
        assert!(fit_ground(&[], 0, 0, 0, 69.0).is_none());
        assert!(fit_ground(&floor[..1000], w, h, w, 69.0).is_none(), "fewer bytes than the size says");
        assert!(fit_ground(&floor, w, h, w / 2, 69.0).is_none(), "rows shorter than the width");
        assert!(fit_ground(&vec![0; w * h * 2], w, h, w, 69.0).is_none(), "no depth at all");
        assert!(fit_ground(&vec![0xff; w * h * 2], w, h, w, 69.0).is_none(), "nothing in range");
        assert!(fit_ground(&floor, w, h, w, f64::NAN).is_none(), "a field of view that is not a number");
        // Noise without any plane in it.
        let mut rng = 3u64;
        let noise: Vec<u8> = (0..w * h * 2)
            .map(|_| {
                rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                (rng >> 33) as u8
            })
            .collect();
        assert!(fit_ground(&noise, w, h, w, 69.0).is_none());
    }
}
