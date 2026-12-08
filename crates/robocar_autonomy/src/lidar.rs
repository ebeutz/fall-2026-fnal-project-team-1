//! Lidar geometry: how far the car can drive before it hits something, and which way is
//! open. On the phone the points are the rings `obstacle_points` makes around the camera's
//! objects, and the optional LD06's scan points (`robocar_core::lidar`).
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

/// Points outlining a round obstacle seen by another sensor (an object found by the
/// camera): centre (x, y) in the car frame, radius in m. At least eight, and no more than
/// `OUTLINE_SPACING` apart, so that the band the car sweeps cannot pass between two of
/// them however big the obstacle is (on the phone a parked car is one of these).
pub fn obstacle_points(x: f64, y: f64, radius: f64) -> Vec<(f64, f64)> {
    let n = if radius.is_finite() { ((TAU * radius.abs() / OUTLINE_SPACING).ceil() as usize).clamp(8, 1000) } else { 8 };
    let mut pts = vec![(x, y)];
    pts.extend((0..n).map(|k| {
        let a = k as f64 * TAU / n as f64;
        (x + radius * a.cos(), y + radius * a.sin())
    }));
    pts
}

/// Largest gap between two points of an `obstacle_points` outline, m.
pub const OUTLINE_SPACING: f64 = 0.1;

/// The circles to check for a steering command of `steer` rad on a car that reaches
/// `lock` rad at full lock: the commanded one, and the one the car will drive if the
/// command is beyond the lock (the servo stops there, so the car turns wider than asked).
/// Curvatures in 1/m, positive = left. A `lock` that is not a positive number means it is
/// not known: only the commanded circle.
pub fn curvatures(steer: f64, lock: f64, wheelbase: f64) -> [f64; 2] {
    let l = wheelbase.max(0.05);
    // tan() changes sign past a quarter turn: no steering angle is anywhere near that.
    let asked = steer.clamp(-1.3, 1.3);
    let reached = if lock > 0.0 { asked.clamp(-lock, lock) } else { asked };
    [asked.tan() / l, reached.tan() / l]
}

/// Distance the car can drive along a circle of `curvature` (1/m, positive = turning
/// left; 0 = straight ahead) before an obstacle enters the band it sweeps: its outline,
/// `margin` wider on each side. Capped at `max_dist`. Points beside the car that it has
/// passed, or that stay in the margin without the car turning into them, are ignored.
pub fn free_along_arc(points: &[(f64, f64)], curvature: f64, g: &CarGeometry, max_dist: f64) -> f64 {
    sweep(points, 1.0, curvature, g.front_x, g.rear_x, g, max_dist)
}

/// The same for reversing along that circle (the steering angle kept, the car backing
/// up): the rear bumper leads, and the nose swings out behind it.
pub fn free_behind_arc(points: &[(f64, f64)], curvature: f64, g: &CarGeometry, max_dist: f64) -> f64 {
    // Seen front to back, reversing is driving forward with the bumpers swapped.
    sweep(points, -1.0, curvature, g.rear_x, g.front_x, g, max_dist)
}

/// A point this far behind the leading bumper's line still counts as touching it, m.
const BUMPER_TOLERANCE: f64 = 0.05;

/// `free_along_arc` for a car whose leading bumper is `lead` ahead of the rear axle and
/// whose other end is `tail` behind it, with every point's x multiplied by `flip`.
fn sweep(points: &[(f64, f64)], flip: f64, curvature: f64, lead: f64, tail: f64, g: &CarGeometry, max_dist: f64) -> f64 {
    let band = g.band();
    let mut free = max_dist;
    if curvature.abs() < 1e-3 {
        for &(x, y) in points {
            let x = flip * x;
            if y.abs() <= band && x > lead - BUMPER_TOLERANCE {
                free = free.min((x - lead).max(0.0));
            }
        }
        return free;
    }
    // Mirrored into a left turn: the turning centre is at (0, r), and seen from the car
    // every point moves clockwise around it, at a constant distance d from it.
    let r = 1.0 / curvature.abs();
    let side = curvature.signum();
    for &(x, y) in points {
        let (dx, dy) = (flip * x, side * y - r);
        let d = dx.hypot(dy);
        // How far round the circle the point is ahead of the rear axle's line, rad.
        let mut at = (dy.atan2(dx) + PI / 2.0).rem_euclid(TAU);
        if at > 1.5 * PI {
            at -= TAU; // up to a quarter turn behind that line
        }
        if let Some(enter) = entry(d, r, band, lead, tail) {
            let ahead = r * (at - enter);
            if ahead >= -BUMPER_TOLERANCE {
                free = free.min(ahead.max(0.0));
                continue;
            }
        }
        // Beside the car, inside the margin. Driving straight it would stay there; on a
        // circle the inner side, and the tail on the outside, can swing into it.
        if let Some(touch) = entry(d, r, g.half_width, lead, tail) {
            let ahead = r * (at - touch);
            if ahead >= 0.0 {
                free = free.min(ahead);
            }
        }
    }
    free
}

/// Where a point at distance `d` from the centre of a left turn of radius `r` meets a car
/// `half` wide either side of its axis, reaching from `tail` behind the rear axle to
/// `lead` ahead of it: the angle round the turning centre, from the rear axle's line, at
/// which the point crosses into that outline as the car drives on. None if it never does.
fn entry(d: f64, r: f64, half: f64, lead: f64, tail: f64) -> Option<f64> {
    let inner = (r - half).max(0.0);
    let outer = r + half;
    if d < inner {
        None // inside the turn
    } else if d < lead.hypot(inner) {
        Some((inner / d).min(1.0).acos()) // into the inner side
    } else if d <= lead.hypot(outer) {
        Some((lead / d).min(1.0).asin()) // into the leading bumper
    } else if d <= tail.hypot(outer) {
        Some(-(outer / d).min(1.0).acos()) // into the outer side, behind the axle: the tail swings out
    } else {
        None // outside the turn
    }
}

/// Distance the rear bumper can back up in a straight line.
pub fn free_behind(points: &[(f64, f64)], g: &CarGeometry, max_dist: f64) -> f64 {
    free_behind_arc(points, 0.0, g, max_dist)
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

/// A steering angle to drive at and how far its circle is free.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Steering {
    /// Rad (+ = left).
    pub angle: f64,
    /// Free distance along that circle, m.
    pub free: f64,
}

/// The steering angle to go around an obstacle with. Every angle within `max_steer` is
/// scored by how far its circle is free (`free_along_arc`, judged up to `horizon` or a
/// quarter turn) minus how far it is from `desired`, the angle that follows the route, and
/// from `previous`, the angle chosen last time, so that the choice does not flip from one
/// side of an obstacle to the other between two cycles. Angles whose circle is free for
/// less than `min_free` are never chosen.
///
/// `best_heading` judges straight lines, but the car drives circles and robocar-safety
/// checks circles: a line can be open while the circle that turns towards it clips the
/// obstacle, and then the governor holds the car in front of it for good.
#[allow(clippy::too_many_arguments)]
pub fn best_steering(points: &[(f64, f64)], g: &CarGeometry, wheelbase: f64, desired: f64, previous: Option<f64>, max_steer: f64, horizon: f64, min_free: f64) -> Option<Steering> {
    let max = max_steer.abs();
    best_steering_between(points, g, wheelbase, desired, previous, (-max, max), horizon, min_free)
}

/// [`best_steering`] among the angles from `range.0` to `range.1` (rad, + = left) only:
/// for a detour that must not turn towards an object it has lost sight of beside the car.
#[allow(clippy::too_many_arguments)]
pub fn best_steering_between(points: &[(f64, f64)], g: &CarGeometry, wheelbase: f64, desired: f64, previous: Option<f64>, range: (f64, f64), horizon: f64, min_free: f64) -> Option<Steering> {
    let steps = 20;
    let (lo, hi) = (range.0.clamp(-1.3, 1.3), range.1.clamp(-1.3, 1.3));
    // The scores weigh a change of angle against the whole steering range.
    let max = lo.abs().max(hi.abs()).max(1e-3);
    let mut best: Option<(f64, Steering)> = None;
    for k in 0..=2 * steps {
        let angle = -max + max * k as f64 / steps as f64;
        if angle < lo - 1e-9 || angle > hi + 1e-9 {
            continue;
        }
        let curvature = angle.tan() / wheelbase.max(0.05);
        // Beyond a quarter turn the car is no longer going where this circle started.
        let reach = if curvature.abs() > 1e-3 { horizon.min(std::f64::consts::FRAC_PI_2 / curvature.abs()) } else { horizon };
        let free = free_along_arc(points, curvature, g, reach);
        if free < min_free.min(reach) {
            continue;
        }
        let score = free / reach.max(1e-3) - 0.6 * (angle - desired).abs() / max - 0.25 * previous.map_or(0.0, |p| (angle - p).abs() / max);
        if best.is_none_or(|(s, _)| score > s) {
            best = Some((score, Steering { angle, free }));
        }
    }
    best.map(|(_, s)| s)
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

    /// Where the point is in the car's frame after the car has driven `s` m (negative:
    /// backed up) along a circle of `curvature`.
    fn seen_after(p: (f64, f64), curvature: f64, s: f64) -> (f64, f64) {
        let th = s * curvature;
        let (cx, cy) = if curvature == 0.0 { (s, 0.0) } else { (th.sin() / curvature, (1.0 - th.cos()) / curvature) };
        let (dx, dy) = (p.0 - cx, p.1 - cy);
        (dx * th.cos() + dy * th.sin(), -dx * th.sin() + dy * th.cos())
    }

    /// The distance driven (in 1 mm steps, up to `max`) at which the point is first inside
    /// the car's outline widened by `pad` each side.
    fn first_inside(p: (f64, f64), curvature: f64, direction: f64, pad: f64, max: f64) -> Option<f64> {
        let g = g();
        (0..=(max * 1000.0) as usize).map(|k| k as f64 * 0.001).find(|s| {
            let (x, y) = seen_after(p, curvature, direction * s);
            x >= -g.rear_x && x <= g.front_x && y.abs() <= g.half_width + pad
        })
    }

    /// `free_along_arc` and `free_behind_arc` against the car's outline moved along the
    /// circle step by step, for points all around it and turns up to full lock (and
    /// beyond: a curvature of 1.6 is a steering angle of 0.49 rad).
    #[test]
    fn arcs_agree_with_the_outline_swept_step_by_step() {
        let g = g();
        let mut seed = 0x2545F4914F6CDD1Du64;
        let mut rnd = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let max = 2.0;
        let mut checked = 0;
        for _ in 0..4000 {
            let p = (-2.0 + 4.0 * rnd(), -2.0 + 4.0 * rnd());
            let curvature = [-1.6, -1.28, -0.7, -0.2, 0.0, 0.2, 0.7, 1.28, 1.6][(rnd() * 9.0) as usize % 9];
            for direction in [1.0, -1.0] {
                let got = if direction > 0.0 { free_along_arc(&[p], curvature, &g, max) } else { free_behind_arc(&[p], curvature, &g, max) };
                let enters = |pad: f64| first_inside(p, curvature, direction, pad, max);
                if enters(0.0) == Some(0.0) {
                    continue; // inside the car: never a scan point
                }
                // A point that only grazes a corner is in or out by a hair, and the steps
                // are 1 mm: compare with outlines 4 mm wider and narrower.
                let (wide, narrow) = (enters(g.margin + 0.004), enters(g.margin - 0.004));
                if wide == Some(0.0) {
                    // Starts in the margin beside the car (or within the tolerance behind
                    // the bumper's line): what counts is whether the car turns into it.
                    if let Some(hit) = enters(-0.004) {
                        assert!(got <= hit + 0.01, "{p:?} k={curvature} dir={direction}: the car touches it after {hit} m, free says {got}");
                    }
                } else {
                    let (early, late) = (wide.unwrap_or(max), narrow.unwrap_or(max));
                    assert!(got >= early - 0.01 && got <= late + 0.01, "{p:?} k={curvature} dir={direction}: enters the band after {early} to {late} m, free says {got}");
                }
                checked += 1;
            }
        }
        assert!(checked > 7800, "{checked}");
    }

    /// The old band was `half_width + margin` either side of the rear axle's circle, with
    /// the distance measured along that circle. At full lock (curvature 1.28) that missed
    /// what the bumper's outer corner runs into, and the inside of the turn cutting in.
    #[test]
    fn full_lock_sees_what_the_corners_hit() {
        let g = g();
        // 5 cm ahead of the bumper, in front of its right half, turning hard left: the
        // right corner sweeps through it. The old code called it "beside the car".
        let f = free_along_arc(&[(0.50, -0.12)], 1.28, &g, 10.0);
        assert!(f < 0.10, "{f}");
        assert_eq!(first_inside((0.50, -0.12), 1.28, 1.0, 0.0, 2.0).map(|s| s < 0.10), Some(true));
        // 5 cm off the left side by the front wheel, turning hard left: the side comes
        // round into it within 20 cm.
        let f = free_along_arc(&[(0.30, 0.20)], 1.28, &g, 10.0);
        assert!(f < 0.20, "{f}");
        assert!(first_inside((0.30, 0.20), 1.28, 1.0, 0.0, 2.0).is_some());
        // The same point is no reason to stop when driving straight, or turning away.
        assert_eq!(free_along_arc(&[(0.30, 0.20)], 0.0, &g, 10.0), 10.0);
        assert_eq!(free_along_arc(&[(0.30, 0.20)], -1.28, &g, 10.0), 10.0);
    }

    /// config/robocar.toml lets the navigator and the controller ask for 0.4 rad, and its
    /// servo limits stop the wheels at 0.31 rad left and 0.26 rad right. The governor
    /// checked the 0.4 rad circle (radius 0.78 m) while the car drove a 1.2 m one.
    #[test]
    fn a_command_beyond_the_lock_is_checked_where_the_car_will_go() {
        let g = g();
        let [asked, reached] = curvatures(-0.4, 0.26, 0.33);
        assert!((asked - (-0.4f64).tan() / 0.33).abs() < 1e-12);
        assert!((reached - (-0.26f64).tan() / 0.33).abs() < 1e-12);
        // A post the 0.4 rad circle swings clear of, on the circle the car really drives.
        let post = [(1.2, -0.3)];
        assert_eq!(free_along_arc(&post, asked, &g, 10.0), 10.0);
        assert!(free_along_arc(&post, reached, &g, 10.0) < 1.0);
        // Within the lock both are the command.
        assert_eq!(curvatures(0.2, 0.26, 0.33)[0], curvatures(0.2, 0.26, 0.33)[1]);
        // Lock unknown or nonsense: the command alone. Never a NaN, never a flipped sign.
        for lock in [0.0, -1.0, f64::NAN] {
            let c = curvatures(0.4, lock, 0.33);
            assert_eq!(c[0], c[1]);
        }
        assert!(curvatures(2.0, 0.26, 0.33)[0] > 0.0, "tan(2.0) is negative");
        assert!(curvatures(-2.0, f64::NAN, 0.33)[1] < 0.0);
    }

    /// Reversing used to look straight behind only, whatever the steering.
    #[test]
    fn reversing_follows_the_steering() {
        let g = g();
        // Behind and to the left: clear straight back, in the way when backing up with
        // the wheels turned left (the rear swings left).
        let p = [(-0.8, 0.5)];
        assert_eq!(free_behind_arc(&p, 0.0, &g, 10.0), 10.0);
        let f = free_behind_arc(&p, 1.28, &g, 10.0);
        assert!(f < 1.0, "{f}");
        assert!((f - first_inside(p[0], 1.28, -1.0, g.margin, 2.0).unwrap()).abs() < 0.01);
        assert_eq!(free_behind_arc(&p, -1.28, &g, 10.0), 10.0);
        // Straight back is what it was.
        assert_eq!(free_behind_arc(&[(-1.0, 0.1)], 0.0, &g, 10.0), free_behind(&[(-1.0, 0.1)], &g, 10.0));
        assert!((free_behind(&[(-1.0, 0.1)], &g, 10.0) - 0.9).abs() < 1e-9);
        // 2 cm off the right side by the nose, backing up with the wheels turned left: the
        // nose swings right into it within 10 cm.
        let f = free_behind_arc(&[(0.40, -0.17)], 1.28, &g, 10.0);
        assert!(f < 0.10, "{f}");
        assert!(first_inside((0.40, -0.17), 1.28, -1.0, 0.0, 2.0).is_some_and(|s| s < 0.10));
        // Backing up straight, or with the wheels the other way, it stays beside the car.
        assert_eq!(free_behind_arc(&[(0.40, -0.17)], 0.0, &g, 10.0), 10.0);
        assert_eq!(free_behind_arc(&[(0.40, -0.17)], -1.28, &g, 10.0), 10.0);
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

    /// The navigator steered for an open straight line; the governor checks the circle
    /// that steering drives. With a cone 0.45 m ahead of the bumper there is an open line
    /// to one side, the gentle circle the navigator turned it into runs into the cone, and
    /// the governor held the car there for good while the navigator reported going around.
    #[test]
    fn steering_goes_around_on_a_circle_that_is_free() {
        let nav = CarGeometry { margin: 0.15, ..g() };
        let close = obstacle_points(0.9, 0.0, 0.15);
        let h = best_heading(&close, &nav, 0.0, 0.7, 4.0, 1.0).unwrap();
        let old_steer = (2.0 * 0.33 * h.angle.sin() / h.free.clamp(1.0, 2.5)).atan();
        let old_free = free_along_arc(&close, old_steer.tan() / 0.33, &g(), 10.0);
        assert!(old_free < 0.5, "the old choice: open line at {} rad, steering {old_steer}, free for {old_free} m", h.angle);
        // No circle the car can drive gets past from there, and that is what is said.
        assert!(best_steering(&close, &nav, 0.33, 0.0, None, 0.26, 4.0, 1.0).is_none());
        // From further back the circle chosen is free for the governor as well, which
        // keeps a narrower margin.
        let cone = obstacle_points(1.65, 0.0, 0.15);
        let s = best_steering(&cone, &nav, 0.33, 0.0, None, 0.26, 4.0, 1.0).unwrap();
        assert!(s.angle.abs() > 0.1, "{s:?}");
        assert!(free_along_arc(&cone, s.angle.tan() / 0.33, &g(), 10.0) >= 1.0);
        // Once a side is chosen it is kept: dead ahead, both sides score the same.
        let left = best_steering(&cone, &nav, 0.33, 0.0, Some(0.2), 0.26, 4.0, 1.0).unwrap();
        let right = best_steering(&cone, &nav, 0.33, 0.0, Some(-0.2), 0.26, 4.0, 1.0).unwrap();
        assert!(left.angle > 0.1 && right.angle < -0.1, "{left:?} {right:?}");
        // Nothing in the way: the route's own steering.
        let s = best_steering(&[], &nav, 0.33, 0.13, None, 0.26, 4.0, 1.0).unwrap();
        assert!((s.angle - 0.13).abs() < 1e-9, "{s:?}");
        // A wall across, close: no circle is free for 1 m.
        let wall: Vec<_> = (-60..=60).map(|k| (1.0, k as f64 * 0.05)).collect();
        assert!(best_steering(&wall, &nav, 0.33, 0.0, None, 0.26, 4.0, 1.0).is_none());
    }
}
