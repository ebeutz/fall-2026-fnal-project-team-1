//! Lidar geometry: how far the car can drive before it hits something, and which way is
//! open.
//!
//! Points are moved into the car's frame with its origin at the middle of the rear axle
//! (x forward, y left), which is where the bicycle model turns about. The car sweeps a
//! band of `half_width + margin` either side of its path; `free_along_arc` is the
//! distance the front bumper can travel along a circle of a given curvature (a straight
//! line for 0) before something enters that band.

use std::f64::consts::{PI, TAU};

/// The car's footprint and where the lidar sits.
#[derive(Clone, Copy, Debug)]
pub struct CarGeometry {
    /// Half the car's width, m.
    pub half_width: f64,
    /// Extra clearance kept on each side, m.
    pub margin: f64,
    /// The lidar's position ahead of the rear axle, m.
    pub lidar_x: f64,
    /// The front bumper's position ahead of the rear axle, m.
    pub front_x: f64,
    /// How far the rear bumper is behind the rear axle, m (positive).
    pub rear_x: f64,
}

impl Default for CarGeometry {
    /// A 1/10-scale robocar (F1TENTH-like): 0.30 m wide, 0.33 m wheelbase.
    fn default() -> Self {
        CarGeometry { half_width: 0.15, margin: 0.10, lidar_x: 0.25, front_x: 0.45, rear_x: 0.10 }
    }
}

impl CarGeometry {
    fn band(&self) -> f64 {
        self.half_width + self.margin
    }

    /// True for points inside the car's own outline (the lidar seeing the car itself).
    fn is_self(&self, x: f64, y: f64) -> bool {
        x > -self.rear_x && x < self.front_x && y.abs() < self.half_width
    }
}

/// The part of a sensor_msgs/LaserScan this needs.
#[derive(Clone, Copy, Debug)]
pub struct Scan<'a> {
    pub angle_min: f32,
    pub angle_increment: f32,
    pub range_min: f32,
    pub range_max: f32,
    pub ranges: &'a [f32],
}

/// The valid returns of a scan as (x, y) in the car frame, without self-hits.
pub fn scan_points(scan: &Scan, g: &CarGeometry) -> Vec<(f64, f64)> {
    let lo = scan.range_min.max(0.01);
    scan.ranges
        .iter()
        .enumerate()
        .filter(|(_, r)| r.is_finite() && **r >= lo && **r <= scan.range_max)
        .map(|(i, &r)| {
            let a = (scan.angle_min + i as f32 * scan.angle_increment) as f64;
            (g.lidar_x + r as f64 * a.cos(), r as f64 * a.sin())
        })
        .filter(|&(x, y)| !g.is_self(x, y))
        .collect()
}

/// Points outlining a round obstacle seen by another sensor (a traffic cone found by the
/// camera), to add to the lidar points: centre (x, y) in the car frame, radius in m.
pub fn obstacle_points(x: f64, y: f64, radius: f64) -> Vec<(f64, f64)> {
    let mut pts = vec![(x, y)];
    pts.extend((0..8).map(|k| {
        let a = k as f64 * TAU / 8.0;
        (x + radius * a.cos(), y + radius * a.sin())
    }));
    pts
}

/// Distance the front bumper can drive along a circle of `curvature` (1/m, positive =
/// turning left; 0 = straight ahead) before an obstacle enters the swept band. Capped at
/// `max_dist`. Points beside the car (already passed by the bumper) are ignored.
pub fn free_along_arc(points: &[(f64, f64)], curvature: f64, g: &CarGeometry, max_dist: f64) -> f64 {
    let band = g.band();
    let mut free = max_dist;
    if curvature.abs() < 1e-3 {
        for &(x, y) in points {
            if y.abs() <= band && x > g.front_x - 0.05 {
                free = free.min((x - g.front_x).max(0.0));
            }
        }
        return free;
    }
    let r = 1.0 / curvature;
    // The turning centre is at (0, r); the car starts at angle -pi/2 (left turn, r > 0)
    // or +pi/2 (right turn) as seen from it, and sweeps counter-clockwise or clockwise.
    let start = if r > 0.0 { -PI / 2.0 } else { PI / 2.0 };
    for &(x, y) in points {
        let (dx, dy) = (x, y - r);
        let d = dx.hypot(dy);
        if (d - r.abs()).abs() > band {
            continue;
        }
        let phi = dy.atan2(dx);
        let swept = if r > 0.0 { phi - start } else { start - phi }.rem_euclid(TAU);
        if swept > PI {
            continue; // behind the car
        }
        let s = r.abs() * swept;
        if s > g.front_x - 0.05 {
            free = free.min((s - g.front_x).max(0.0));
        }
    }
    free
}

/// Distance the rear bumper can back up in a straight line.
pub fn free_behind(points: &[(f64, f64)], g: &CarGeometry, max_dist: f64) -> f64 {
    let band = g.band();
    points
        .iter()
        .filter(|&&(x, y)| y.abs() <= band && x < -g.rear_x + 0.05)
        .map(|&(x, _)| (-g.rear_x - x).max(0.0))
        .fold(max_dist, f64::min)
}

/// A summary of the space around the car (what robocar-safety publishes as `clearance`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Clearance {
    /// Free distance straight ahead of the front bumper, m.
    pub front: f64,
    /// Free distance straight behind the rear bumper, m.
    pub rear: f64,
    /// Gap between the car's left / right side and the nearest point beside it, m.
    pub left: f64,
    pub right: f64,
    /// Nearest return and its direction in the car frame (rad, 0 = ahead, + = left).
    pub nearest: f64,
    pub nearest_angle: f64,
}

pub fn clearance(points: &[(f64, f64)], g: &CarGeometry, max_dist: f64) -> Clearance {
    let mut c = Clearance {
        front: free_along_arc(points, 0.0, g, max_dist),
        rear: free_behind(points, g, max_dist),
        left: max_dist,
        right: max_dist,
        nearest: max_dist,
        nearest_angle: 0.0,
    };
    for &(x, y) in points {
        if x >= -g.rear_x && x <= g.front_x {
            let gap = (y.abs() - g.half_width).max(0.0);
            if y > 0.0 {
                c.left = c.left.min(gap);
            } else {
                c.right = c.right.min(gap);
            }
        }
        // Distance from the car's outline (a box), so the nearest point is the one that
        // matters for a collision, not the one nearest the axle.
        let ex = (x - g.front_x).max(-g.rear_x - x).max(0.0);
        let ey = (y.abs() - g.half_width).max(0.0);
        let d = ex.hypot(ey);
        if d < c.nearest {
            c.nearest = d;
            c.nearest_angle = y.atan2(x - g.lidar_x);
        }
    }
    c
}

/// A direction to drive in and how far it is free.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Heading {
    /// Relative to the car's heading, rad (+ = left).
    pub angle: f64,
    /// Free distance along that direction, m.
    pub free: f64,
}

/// Free distance along a straight line at `angle` from the car's heading.
pub fn free_along_ray(points: &[(f64, f64)], angle: f64, g: &CarGeometry, max_dist: f64) -> f64 {
    let (c, s) = (angle.cos(), angle.sin());
    let band = g.band();
    let mut free = max_dist;
    for &(x, y) in points {
        let along = x * c + y * s;
        let lateral = -x * s + y * c;
        if lateral.abs() <= band && along > g.front_x - 0.05 {
            free = free.min((along - g.front_x).max(0.0));
        }
    }
    free
}

/// The open direction closest to `desired` (follow-the-gap): every direction within
/// `max_angle` is scored by how far it is free (up to `horizon`) minus how far it turns
/// away from `desired`. Directions free for less than `min_free` are never chosen.
pub fn best_heading(points: &[(f64, f64)], g: &CarGeometry, desired: f64, max_angle: f64, horizon: f64, min_free: f64) -> Option<Heading> {
    let steps = 45;
    let mut best: Option<(f64, Heading)> = None;
    for k in 0..=2 * steps {
        let angle = -max_angle + max_angle * k as f64 / steps as f64;
        let free = free_along_ray(points, angle, g, horizon);
        if free < min_free {
            continue;
        }
        let score = free / horizon - 0.6 * (angle - desired).abs() / max_angle.max(1e-3);
        if best.is_none_or(|(s, _)| score > s) {
            best = Some((score, Heading { angle, free }));
        }
    }
    best.map(|(_, h)| h)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn g() -> CarGeometry {
        CarGeometry::default()
    }

    /// A scan of 360 beams that sees only the given (x, y) points in the lidar frame.
    fn scan_with(points: &[(f64, f64)]) -> Vec<f32> {
        let mut r = vec![f32::INFINITY; 360];
        for &(x, y) in points {
            let a = y.atan2(x);
            let i = (((a + PI) / TAU * 360.0).round() as usize) % 360;
            r[i] = x.hypot(y) as f32;
        }
        r
    }

    fn pts(ranges: &[f32]) -> Vec<(f64, f64)> {
        let scan = Scan { angle_min: -PI as f32, angle_increment: (TAU / 360.0) as f32, range_min: 0.05, range_max: 12.0, ranges };
        scan_points(&scan, &g())
    }

    #[test]
    fn straight_corridor() {
        // A wall 2 m ahead of the lidar: the bumper is 0.2 m behind the lidar.
        let p = pts(&scan_with(&[(2.0, 0.0)]));
        let f = free_along_arc(&p, 0.0, &g(), 10.0);
        assert!((f - 1.8).abs() < 0.02, "{f}");
        // Off to the side, outside the band: free.
        let p = pts(&scan_with(&[(2.0, 0.6)]));
        assert_eq!(free_along_arc(&p, 0.0, &g(), 10.0), 10.0);
    }

    #[test]
    fn arc_sees_what_the_turn_hits() {
        // Obstacle ahead-left. Straight: clear. Turning left at 2 m radius: hit.
        let p = vec![(1.13, 0.35)]; // 0.6 rad along a 2 m circle
        assert_eq!(free_along_arc(&p, 0.0, &g(), 10.0), 10.0);
        let f = free_along_arc(&p, 0.5, &g(), 10.0);
        assert!(f < 1.0, "{f}");
        // Turning right instead: clear.
        assert_eq!(free_along_arc(&p, -0.5, &g(), 10.0), 10.0);
    }

    #[test]
    fn clearance_summary() {
        let p = vec![(3.0, 0.0), (-1.0, 0.0), (0.2, 0.5), (0.2, -0.3)];
        let c = clearance(&p, &g(), 10.0);
        assert!((c.front - 2.55).abs() < 1e-9);
        assert!((c.rear - 0.9).abs() < 1e-9);
        assert!((c.left - 0.35).abs() < 1e-9);
        assert!((c.right - 0.15).abs() < 1e-9);
        assert!((c.nearest - 0.15).abs() < 1e-9);
        assert!(c.nearest_angle < 0.0);
    }

    #[test]
    fn self_hits_are_ignored() {
        // A return 0.1 m from the lidar, inside the car's outline.
        let p = pts(&scan_with(&[(-0.1, 0.05)]));
        assert!(p.is_empty());
    }

    #[test]
    fn gap_goes_around_a_cone() {
        // Cone 2 m ahead, slightly right: the open direction is to the left of it.
        let mut p = obstacle_points(2.0, -0.1, 0.15);
        // A wall far on the right as well.
        p.extend((0..20).map(|k| (k as f64 * 0.3, -1.5)));
        let h = best_heading(&p, &g(), 0.0, 0.6, 6.0, 1.0).unwrap();
        assert!(h.angle > 0.1, "{h:?}");
        assert!(h.free >= 1.0);
        // Nothing in the way: straight on.
        let h = best_heading(&[], &g(), 0.1, 0.6, 6.0, 1.0).unwrap();
        assert!((h.angle - 0.1).abs() < 0.02, "{h:?}");
        // Boxed in: no heading.
        let wall: Vec<_> = (-30..=30).map(|k| (0.8, k as f64 * 0.05)).collect();
        assert!(best_heading(&wall, &g(), 0.0, 0.6, 6.0, 1.0).is_none());
    }
}
