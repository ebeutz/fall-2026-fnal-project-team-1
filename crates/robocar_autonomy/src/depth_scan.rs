//! Obstacles from the OAK-D Lite stereo depth, as a virtual laser scan. (The Raspberry Pi's;
//! the phone has no depth image and does not use this.)
//!
//! The LD06 lidar scans a single horizontal plane at its own height. It does not see what
//! is lower (curbs, low traffic cones, wheel stops, a step down, a ditch) or higher (a
//! table top, a branch, the underside of a barrier). The stereo depth sees the whole
//! volume in front of the car (about 70° wide, reliably to about 4 m), so it fills those
//! gaps:
//!
//! - every depth pixel (on a grid) is placed in the car frame with the camera calibration,
//!   including its height above the floor;
//! - a point higher than `min_height` above the floor (more far away, where stereo depth
//!   is noisier) and lower than `max_height` (what the car could hit) is an obstacle;
//! - a point well below the floor (`drop_depth`) is a drop: the floor ends where the
//!   camera's ray crosses the floor level, and that edge is an obstacle;
//! - per 1° of bearing, the third-nearest obstacle point is the range, so a few noisy
//!   pixels do not stop the car.
//!
//! The result has the shape of a sensor_msgs/LaserScan centred on the rear axle (x forward,
//! y left), so robocar-safety and robocar-navigator merge it with the lidar points.

use crate::camera_calib::CameraCalibration;

#[derive(Clone, Copy, Debug)]
pub struct DepthScanParams {
    /// Lowest obstacle above the floor, m (at the camera; grows with `slope` per metre).
    pub min_height: f64,
    /// Added to `min_height` and `drop_depth` per metre of distance (stereo noise).
    pub slope: f64,
    /// Highest point that counts, m above the floor (the car's height plus margin).
    pub max_height: f64,
    /// Report drops (steps down, ditches): points this far below the floor, m.
    pub detect_drops: bool,
    pub drop_depth: f64,
    /// Depth range used for obstacles, m along the optical axis.
    pub min_range: f64,
    pub max_range: f64,
    /// Depth range used for drops: past a step down the camera sees the lower ground far
    /// beyond the edge.
    pub drop_max_range: f64,
    /// Sample every `step`-th pixel in each direction.
    pub step: usize,
    /// Points needed in a 1° sector before it counts.
    pub min_points: usize,
}

impl Default for DepthScanParams {
    fn default() -> Self {
        DepthScanParams {
            min_height: 0.05,
            slope: 0.01,
            max_height: 0.6,
            detect_drops: true,
            drop_depth: 0.12,
            min_range: 0.2,
            max_range: 4.0,
            drop_max_range: 10.0,
            step: 4,
            min_points: 3,
        }
    }
}

/// A virtual laser scan in the car frame (origin on the rear axle).
#[derive(Clone, Debug, PartialEq)]
pub struct DepthScan {
    pub angle_min: f32,
    pub angle_increment: f32,
    pub range_max: f32,
    /// Per bearing: distance from the rear axle, m; infinity = nothing seen.
    pub ranges: Vec<f32>,
    /// Obstacle and drop points found (before the per-sector filter).
    pub obstacle_points: usize,
    pub drop_points: usize,
}

const BINS: usize = 180;
const BIN_DEG: f64 = 1.0;
const ANGLE_MIN_DEG: f64 = -90.0;

/// Obstacles in a 16UC1 depth image (millimetres, little-endian, 0 = no depth) of
/// `dw` x `dh` pixels, rows `stride` pixels apart, seen by a camera with calibration `cal`.
/// The depth must be aligned to the colour image (same field of view), as robocar-oakd
/// publishes it.
pub fn depth_scan(depth_le: &[u8], dw: usize, dh: usize, stride: usize, cal: &CameraCalibration, p: &DepthScanParams) -> Option<DepthScan> {
    if dw == 0 || dh == 0 || stride < dw || depth_le.len() < stride * dh * 2 {
        return None;
    }
    let (w, h) = (dw as u32, dh as u32);
    // The three nearest ranges in each sector.
    let mut nearest = vec![[f64::INFINITY; 3]; BINS];
    let mut counts = vec![0usize; BINS];
    let (mut n_obst, mut n_drop) = (0, 0);
    let mut add = |x: f64, y: f64| {
        let bin = ((y.atan2(x).to_degrees() - ANGLE_MIN_DEG) / BIN_DEG).floor();
        if !(0.0..BINS as f64).contains(&bin) {
            return;
        }
        let (b, r) = (bin as usize, x.hypot(y));
        counts[b] += 1;
        let n = &mut nearest[b];
        if r < n[2] {
            n[2] = r;
            n.sort_by(f64::total_cmp);
        }
    };
    let step = p.step.max(1);
    for v in (0..dh).step_by(step) {
        for u in (0..dw).step_by(step) {
            let i = (v * stride + u) * 2;
            let mm = u16::from_le_bytes([depth_le[i], depth_le[i + 1]]);
            if mm == 0 {
                continue;
            }
            let z = mm as f64 / 1000.0;
            if z < p.min_range || z > p.max_range.max(p.drop_max_range) {
                continue;
            }
            let (x, y, up) = cal.to_car_3d(u as f64, v as f64, z, w, h);
            let dist = (x - cal.x).hypot(y);
            if z <= p.max_range && up > p.min_height + p.slope * dist && up < p.max_height {
                n_obst += 1;
                add(x, y);
            } else if p.detect_drops && z <= p.drop_max_range && up < -(p.drop_depth + p.slope * dist) {
                // The ray from the camera crosses the floor level at this fraction of the
                // way: the floor ends there at the latest.
                let f = cal.height / (cal.height - up);
                n_drop += 1;
                add(cal.x + (x - cal.x) * f, y * f);
            }
        }
    }
    let ranges = nearest
        .iter()
        .zip(&counts)
        .map(|(n, &c)| if c >= p.min_points.max(1) { n[p.min_points.clamp(1, 3) - 1] as f32 } else { f32::INFINITY })
        .collect();
    Some(DepthScan {
        angle_min: ANGLE_MIN_DEG.to_radians() as f32,
        angle_increment: BIN_DEG.to_radians() as f32,
        range_max: (p.max_range + cal.x.abs() + 0.5) as f32,
        ranges,
        obstacle_points: n_obst,
        drop_points: n_drop,
    })
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    const W: usize = 640;
    const H: usize = 400;

    fn cal() -> CameraCalibration {
        CameraCalibration { hfov_deg: 69.0, yaw_deg: 0.0, x: 0.33, height: 0.22, pitch_deg: 9.0, lidar_samples: 0, lidar_rms: f64::NAN, ground_fits: 5 }
    }

    /// A box (car-frame x from `x0`, y in `y0..y1`, `bh` tall) on a floor that ends at
    /// `floor_end` (beyond it the ground is 0.5 m lower), rendered as a depth image.
    pub(crate) fn scene(c: &CameraCalibration, obstacle: Option<(f64, f64, f64, f64)>, floor_end: f64) -> Vec<u8> {
        let f = c.focal_px(W as u32);
        let th = c.pitch_deg.to_radians();
        let mut out = vec![0u8; W * H * 2];
        for v in 0..H {
            for u in 0..W {
                let (xn, yn) = ((u as f64 - W as f64 / 2.0) / f, (v as f64 - H as f64 / 2.0) / f);
                // Per metre of optical depth: forward, left and up from the camera.
                let (fwd, left, up) = (th.cos() - yn * th.sin(), -xn, -yn * th.cos() - th.sin());
                let mut best = f64::INFINITY;
                if up < 0.0 {
                    let z = -c.height / up;
                    if c.x + fwd * z < floor_end {
                        best = z;
                    } else {
                        let z2 = -(c.height + 0.5) / up;
                        if c.x + fwd * z2 >= floor_end {
                            best = z2;
                        }
                    }
                }
                if let Some((x0, y0, y1, bh)) = obstacle {
                    let z = (x0 - c.x) / fwd;
                    let (yy, hh) = (left * z, c.height + up * z);
                    if z > 0.0 && (y0..=y1).contains(&yy) && (0.0..=bh).contains(&hh) && z < best {
                        best = z;
                    }
                }
                let mm = if best.is_finite() && best < 20.0 { (best * 1000.0) as u16 } else { 0 };
                let i = (v * W + u) * 2;
                out[i..i + 2].copy_from_slice(&mm.to_le_bytes());
            }
        }
        out
    }

    fn bin_of(deg: f64) -> usize {
        ((deg - ANGLE_MIN_DEG) / BIN_DEG) as usize
    }

    #[test]
    fn a_flat_floor_is_not_an_obstacle() {
        let c = cal();
        let s = depth_scan(&scene(&c, None, 100.0), W, H, W, &c, &DepthScanParams::default()).unwrap();
        assert!(s.ranges.iter().all(|r| r.is_infinite()), "{} points", s.obstacle_points);
    }

    #[test]
    fn sees_a_low_obstacle_the_lidar_would_miss() {
        // A 10 cm curb across the path 2 m ahead of the rear axle.
        let c = cal();
        let s = depth_scan(&scene(&c, Some((2.0, -0.6, 0.6, 0.10)), 100.0), W, H, W, &c, &DepthScanParams::default()).unwrap();
        let r = s.ranges[bin_of(0.0)];
        assert!((r - 2.0).abs() < 0.08, "range ahead {r}");
        // Off to the sides of the curb: nothing.
        assert!(s.ranges[bin_of(25.0)].is_infinite());
    }

    #[test]
    fn sees_where_the_floor_ends() {
        let c = cal();
        let s = depth_scan(&scene(&c, None, 2.5), W, H, W, &c, &DepthScanParams::default()).unwrap();
        let r = s.ranges[bin_of(0.0)];
        assert!(s.drop_points > 0 && r > 2.35 && r < 2.8, "drop at {r}");
        let off = DepthScanParams { detect_drops: false, ..Default::default() };
        let s = depth_scan(&scene(&c, None, 2.5), W, H, W, &c, &off).unwrap();
        assert!(s.ranges.iter().all(|r| r.is_infinite()));
    }

    #[test]
    fn needs_several_points_per_sector() {
        let c = cal();
        // Floor depth, then a few speckles of noise high up.
        let mut img = scene(&c, None, 100.0);
        for k in 0..2 {
            let i = (100 * W + 320 + 4 * k) * 2;
            img[i..i + 2].copy_from_slice(&1500u16.to_le_bytes());
        }
        let s = depth_scan(&img, W, H, W, &c, &DepthScanParams::default()).unwrap();
        assert!(s.ranges.iter().all(|r| r.is_infinite()));
    }

    /// What an OAK-D Lite's stereo makes of an ideal depth image. Depth comes from a
    /// disparity (focal length x baseline is about 32.5 px m at 640 px): it has matching
    /// noise, is rounded to whole pixels (to eighths with `subpixel`), exists only between
    /// 1 and 95 px (nothing nearer than 0.35 m), and `holes` of the pixels have no match.
    pub(crate) fn stereo(img: &mut [u8], subpixel: bool, holes: f64, seed: u64) {
        const FB: f64 = 32.5;
        let mut rng = seed;
        let mut random = || {
            rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (rng >> 11) as f64 / (1u64 << 53) as f64
        };
        let q = if subpixel { 8.0 } else { 1.0 };
        for px in img.chunks_exact_mut(2) {
            let mm = u16::from_le_bytes([px[0], px[1]]);
            let mut out = 0u16;
            if mm > 0 && random() >= holes {
                let d = ((FB / (mm as f64 / 1000.0) + 0.6 * (random() - 0.5)) * q).round() / q;
                if (1.0..=95.0).contains(&d) {
                    out = (FB / d * 1000.0).min(65535.0) as u16;
                }
            }
            px.copy_from_slice(&out.to_le_bytes());
        }
    }

    #[test]
    fn stereo_noise_and_holes_do_not_make_the_floor_an_obstacle() {
        let c = cal();
        for subpixel in [false, true] {
            let mut img = scene(&c, None, 100.0);
            stereo(&mut img, subpixel, 0.3, 11);
            let s = depth_scan(&img, W, H, W, &c, &DepthScanParams::default()).unwrap();
            assert!(s.ranges.iter().all(|r| r.is_infinite()), "subpixel {subpixel}: {} obstacle and {} drop points", s.obstacle_points, s.drop_points);
        }
    }

    #[test]
    fn sees_a_curb_and_a_drop_through_stereo_noise() {
        let c = cal();
        let mut img = scene(&c, Some((2.0, -0.6, 0.6, 0.10)), 100.0);
        stereo(&mut img, false, 0.3, 12);
        let s = depth_scan(&img, W, H, W, &c, &DepthScanParams::default()).unwrap();
        let r = s.ranges[bin_of(0.0)];
        assert!((r - 2.0).abs() < 0.15, "curb at {r}");
        assert!(s.ranges[bin_of(25.0)].is_infinite());

        let mut img = scene(&c, None, 2.5);
        stereo(&mut img, false, 0.3, 13);
        let s = depth_scan(&img, W, H, W, &c, &DepthScanParams::default()).unwrap();
        let r = s.ranges[bin_of(0.0)];
        assert!(r > 2.3 && r < 2.9, "drop at {r}");
    }

    #[test]
    fn a_degree_of_pitch_does_not_raise_or_sink_the_floor() {
        // Braking and accelerating tilt the car, while the calibration holds the tilt at
        // rest. (At about 1.5° the far floor starts to look like an obstacle or a drop.)
        let c = cal();
        for tilt in [-1.0, 1.0] {
            let tilted = CameraCalibration { pitch_deg: c.pitch_deg + tilt, ..c };
            let s = depth_scan(&scene(&tilted, None, 100.0), W, H, W, &c, &DepthScanParams::default()).unwrap();
            assert!(s.ranges.iter().all(|r| r.is_infinite()), "tilt {tilt}: {} obstacle and {} drop points", s.obstacle_points, s.drop_points);
        }
    }

    #[test]
    fn odd_images_and_values_are_refused_or_ignored() {
        let c = cal();
        let p = DepthScanParams::default();
        assert!(depth_scan(&[], 0, 0, 0, &c, &p).is_none());
        assert!(depth_scan(&[0; 100], W, H, W, &c, &p).is_none(), "fewer bytes than the size says");
        assert!(depth_scan(&[0; 64], 8, 4, 4, &c, &p).is_none(), "rows shorter than the width");
        // Padded rows, the largest values and a grid step of 0.
        let s = depth_scan(&[0xff; 12 * 4 * 2], 8, 4, 12, &c, &DepthScanParams { step: 0, ..p }).unwrap();
        assert!(s.ranges.iter().all(|r| r.is_infinite()));
        // A calibration or limits that are not numbers: nothing is an obstacle, nothing panics.
        let img = scene(&c, Some((2.0, -0.6, 0.6, 0.10)), 2.5);
        let nan = CameraCalibration { hfov_deg: f64::NAN, height: f64::NAN, pitch_deg: f64::NAN, ..c };
        assert!(depth_scan(&img, W, H, W, &nan, &p).unwrap().ranges.iter().all(|r| r.is_infinite()));
        let odd = DepthScanParams { min_height: f64::NAN, max_range: f64::NAN, drop_depth: f64::NAN, min_points: 0, ..p };
        assert!(depth_scan(&img, W, H, W, &c, &odd).is_some());
    }
}
