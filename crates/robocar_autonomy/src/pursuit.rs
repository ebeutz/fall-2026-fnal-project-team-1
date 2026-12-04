//! Route following: pure pursuit on the route's polyline in the local ENU plane, and the
//! heading estimate it needs.
//!
//! The car's position comes from GPS; its heading from GPS course over ground while it
//! moves, carried between fixes (and while stopped) by the VESC odometry's yaw rate.

use crate::wrap_pi;

/// A polyline in the local plane with its cumulative arc length.
#[derive(Clone, Debug)]
pub struct Path {
    pts: Vec<(f64, f64)>,
    cum: Vec<f64>,
}

/// Where a position projects onto the path.
#[derive(Clone, Copy, Debug)]
pub struct Projection {
    /// Arc length along the path, m.
    pub s: f64,
    /// Signed distance from the path, m (+ = the car is left of it).
    pub offset: f64,
}

impl Path {
    pub fn new(pts: Vec<(f64, f64)>) -> Self {
        let mut cum = Vec::with_capacity(pts.len());
        let mut total = 0.0;
        for (i, p) in pts.iter().enumerate() {
            if i > 0 {
                total += (p.0 - pts[i - 1].0).hypot(p.1 - pts[i - 1].1);
            }
            cum.push(total);
        }
        Path { pts, cum }
    }

    pub fn len(&self) -> usize {
        self.pts.len()
    }

    pub fn is_empty(&self) -> bool {
        self.pts.is_empty()
    }

    pub fn length(&self) -> f64 {
        self.cum.last().copied().unwrap_or(0.0)
    }

    /// Index of the waypoint at or after arc length `s`.
    pub fn index_at(&self, s: f64) -> usize {
        self.cum.partition_point(|&c| c < s - 1e-6).min(self.pts.len().saturating_sub(1))
    }

    pub fn point_at(&self, s: f64) -> (f64, f64) {
        if self.pts.len() == 1 {
            return self.pts[0];
        }
        let s = s.clamp(0.0, self.length());
        let i = self.cum.partition_point(|&c| c <= s).clamp(1, self.pts.len() - 1);
        let (a, b) = (self.pts[i - 1], self.pts[i]);
        let seg = self.cum[i] - self.cum[i - 1];
        let t = if seg > 1e-9 { (s - self.cum[i - 1]) / seg } else { 0.0 };
        (a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1))
    }

    /// The nearest point of the path to `p` with arc length in `[s_min, s_max]`.
    pub fn project(&self, p: (f64, f64), s_min: f64, s_max: f64) -> Projection {
        if self.pts.len() == 1 {
            let d = (p.0 - self.pts[0].0).hypot(p.1 - self.pts[0].1);
            return Projection { s: 0.0, offset: d };
        }
        let mut best = Projection { s: s_min.max(0.0), offset: f64::INFINITY };
        let mut best_d = f64::INFINITY;
        for i in 1..self.pts.len() {
            if self.cum[i] < s_min || self.cum[i - 1] > s_max {
                continue;
            }
            let (a, b) = (self.pts[i - 1], self.pts[i]);
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            let len2 = dx * dx + dy * dy;
            let mut t = if len2 > 1e-12 { ((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2 } else { 0.0 };
            let seg = len2.sqrt();
            // Keep the projection inside the allowed window.
            let t_min = if seg > 0.0 { ((s_min - self.cum[i - 1]) / seg).max(0.0) } else { 0.0 };
            let t_max = if seg > 0.0 { ((s_max - self.cum[i - 1]) / seg).min(1.0) } else { 1.0 };
            t = t.clamp(t_min, t_max.max(t_min));
            let q = (a.0 + t * dx, a.1 + t * dy);
            let d = (p.0 - q.0).hypot(p.1 - q.1);
            if d < best_d {
                best_d = d;
                let cross = dx * (p.1 - a.1) - dy * (p.0 - a.0);
                best = Projection { s: self.cum[i - 1] + t * seg, offset: d.copysign(if cross == 0.0 { 1.0 } else { cross }) };
            }
        }
        best
    }
}

#[derive(Clone, Copy, Debug)]
pub struct PursuitParams {
    pub wheelbase: f64,
    /// Lookahead distance = clamp(min + gain * speed, min, max), m.
    pub lookahead_min: f64,
    pub lookahead_gain: f64,
    pub lookahead_max: f64,
    pub max_steer: f64,
    pub cruise_speed: f64,
    pub min_speed: f64,
    /// Comfortable deceleration for arriving and curves, m/s^2.
    pub decel: f64,
    /// Highest lateral acceleration in curves, m/s^2.
    pub max_lateral_accel: f64,
    /// The route is done when the car is this close to its end, m.
    pub goal_tolerance: f64,
}

impl Default for PursuitParams {
    fn default() -> Self {
        PursuitParams {
            wheelbase: 0.33,
            lookahead_min: 1.5,
            lookahead_gain: 0.8,
            lookahead_max: 5.0,
            max_steer: 0.4,
            cruise_speed: 1.5,
            min_speed: 0.4,
            decel: 0.8,
            max_lateral_accel: 1.5,
            goal_tolerance: 1.5,
        }
    }
}

/// What to do next.
#[derive(Clone, Copy, Debug)]
pub struct PursuitCommand {
    /// Steering angle, rad (+ = left).
    pub steer: f64,
    /// Speed, m/s.
    pub speed: f64,
    /// The lookahead point's direction relative to the car's heading, rad.
    pub target_angle: f64,
    pub target: (f64, f64),
    /// Distance left along the route, m.
    pub remaining: f64,
    /// Distance from the route, m (+ = left of it).
    pub cross_track: f64,
    pub arrived: bool,
}

/// Follows one path. Progress only moves forward (within a window), so a route that
/// crosses itself or comes back along the same street is followed in order.
#[derive(Clone, Debug)]
pub struct Tracker {
    pub path: Path,
    progress: f64,
    started: bool,
}

/// How far ahead of the current progress the projection may jump in one step, m.
const SEARCH_AHEAD: f64 = 15.0;

impl Tracker {
    pub fn new(path: Path) -> Self {
        Tracker { path, progress: 0.0, started: false }
    }

    pub fn progress(&self) -> f64 {
        self.progress
    }

    pub fn waypoint_index(&self) -> usize {
        self.path.index_at(self.progress)
    }

    pub fn update(&mut self, pos: (f64, f64), yaw: f64, speed: f64, p: &PursuitParams) -> PursuitCommand {
        let len = self.path.length();
        let proj = if self.started {
            self.path.project(pos, self.progress - 1.0, self.progress + SEARCH_AHEAD)
        } else {
            // First update: join the route where it is nearest, but never skip more than
            // the first SEARCH_AHEAD m unless the start is far away.
            self.started = true;
            let near = self.path.project(pos, 0.0, SEARCH_AHEAD);
            let any = self.path.project(pos, 0.0, f64::INFINITY);
            if any.offset.abs() + 5.0 < near.offset.abs() { any } else { near }
        };
        self.progress = self.progress.max(proj.s);
        let remaining = (len - self.progress).max(0.0);
        let end = self.path.point_at(len);
        let to_end = (end.0 - pos.0).hypot(end.1 - pos.1);

        let lookahead = (p.lookahead_min + p.lookahead_gain * speed.abs()).clamp(p.lookahead_min, p.lookahead_max.max(p.lookahead_min));
        let target = self.path.point_at(self.progress + lookahead);
        let (tx, ty) = (target.0 - pos.0, target.1 - pos.1);
        let dist = tx.hypot(ty).max(0.3);
        let alpha = wrap_pi(ty.atan2(tx) - yaw);
        let arrived = to_end < p.goal_tolerance && remaining < p.goal_tolerance + lookahead;

        let curvature = 2.0 * alpha.sin() / dist;
        let mut steer = (p.wheelbase * curvature).atan();
        if alpha.abs() > std::f64::consts::FRAC_PI_2 {
            // Target behind: turn as tightly as possible towards it.
            steer = p.max_steer.copysign(alpha);
        }
        steer = steer.clamp(-p.max_steer, p.max_steer);

        let mut speed_cmd = p.cruise_speed;
        let k = steer.tan().abs() / p.wheelbase.max(1e-3);
        if k > 1e-3 {
            speed_cmd = speed_cmd.min((p.max_lateral_accel / k).sqrt());
        }
        speed_cmd = speed_cmd.min((2.0 * p.decel * to_end.min(remaining.max(to_end))).sqrt());
        speed_cmd = speed_cmd.max(p.min_speed);
        if arrived {
            speed_cmd = 0.0;
            steer = 0.0;
        }
        PursuitCommand { steer, speed: speed_cmd, target_angle: alpha, target, remaining, cross_track: proj.offset, arrived }
    }
}

/// Heading from GPS course over ground and odometry yaw rate.
#[derive(Clone, Debug, Default)]
pub struct HeadingEstimator {
    yaw: Option<f64>,
    last_fix: Option<(f64, f64)>,
}

impl HeadingEstimator {
    pub fn yaw(&self) -> Option<f64> {
        self.yaw
    }

    pub fn reset(&mut self) {
        *self = HeadingEstimator::default();
    }

    /// Carry the heading forward with the odometry's yaw rate (rad/s).
    pub fn predict(&mut self, yaw_rate: f64, dt: f64) {
        if let Some(y) = &mut self.yaw {
            *y = wrap_pi(*y + yaw_rate * dt);
        }
    }

    /// A GPS velocity (east, north, m/s), trusted above `min_speed` while driving forward.
    /// `gain` (0..1) is how far one measurement pulls the estimate.
    pub fn gps_velocity(&mut self, east: f64, north: f64, min_speed: f64, gain: f64) {
        if east.hypot(north) < min_speed {
            return;
        }
        self.blend(north.atan2(east), gain);
    }

    /// A GPS position (local plane): the direction of travel since the last position
    /// used, once the car has moved `min_dist` m. Only call it while driving forward.
    pub fn gps_position(&mut self, pos: (f64, f64), min_dist: f64, gain: f64) {
        match self.last_fix {
            None => self.last_fix = Some(pos),
            Some(prev) => {
                let (dx, dy) = (pos.0 - prev.0, pos.1 - prev.1);
                if dx.hypot(dy) >= min_dist {
                    self.blend(dy.atan2(dx), gain);
                    self.last_fix = Some(pos);
                }
            }
        }
    }

    /// Forget the last position (after stopping or reversing), keep the heading.
    pub fn break_track(&mut self) {
        self.last_fix = None;
    }

    fn blend(&mut self, measured: f64, gain: f64) {
        self.yaw = Some(match self.yaw {
            None => wrap_pi(measured),
            Some(y) => wrap_pi(y + gain.clamp(0.0, 1.0) * wrap_pi(measured - y)),
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn l_path() -> Path {
        // 20 m east, then 20 m north.
        Path::new(vec![(0.0, 0.0), (20.0, 0.0), (20.0, 20.0)])
    }

    #[test]
    fn path_geometry() {
        let p = l_path();
        assert_eq!(p.length(), 40.0);
        assert_eq!(p.point_at(25.0), (20.0, 5.0));
        assert_eq!(p.index_at(0.0), 0);
        assert_eq!(p.index_at(10.0), 1);
        assert_eq!(p.index_at(20.0), 1);
        assert_eq!(p.index_at(21.0), 2);
        let pr = p.project((5.0, 1.0), 0.0, 100.0);
        assert!((pr.s - 5.0).abs() < 1e-9 && (pr.offset - 1.0).abs() < 1e-9);
        let pr = p.project((5.0, -2.0), 0.0, 100.0);
        assert!((pr.offset + 2.0).abs() < 1e-9, "right of the path is negative");
    }

    /// Drive a kinematic bicycle along the path from an offset start; it must arrive.
    #[test]
    fn simulated_drive_arrives() {
        let params = PursuitParams::default();
        let mut t = Tracker::new(l_path());
        let (mut x, mut y, mut yaw, mut v) = (0.0, -2.0, 0.3, 0.0);
        let dt = 0.05;
        let mut arrived = false;
        let mut max_offset: f64 = 0.0;
        for step in 0..3000 {
            let c = t.update((x, y), yaw, v, &params);
            if step > 100 {
                max_offset = max_offset.max(c.cross_track.abs());
            }
            if c.arrived {
                arrived = true;
                break;
            }
            v = c.speed;
            x += v * yaw.cos() * dt;
            y += v * yaw.sin() * dt;
            yaw += v * c.steer.tan() / params.wheelbase * dt;
        }
        assert!(arrived, "did not arrive; at ({x:.1}, {y:.1})");
        assert!((x - 20.0).abs() < 2.0 && (y - 20.0).abs() < 2.0, "ended at ({x:.1}, {y:.1})");
        assert!(max_offset < 2.5, "strayed {max_offset:.2} m from the route");
    }

    #[test]
    fn progress_does_not_jump_back() {
        // Out and back along the same street: on the way back the car must not snap to
        // the outbound leg.
        let mut t = Tracker::new(Path::new(vec![(0.0, 0.0), (10.0, 0.0), (10.0, 0.5), (0.0, 0.5)]));
        let p = PursuitParams::default();
        for x in [1.0, 4.0, 7.0, 9.5] {
            t.update((x, 0.0), 0.0, 1.0, &p);
        }
        t.update((9.5, 0.5), std::f64::consts::PI, 1.0, &p);
        t.update((6.0, 0.5), std::f64::consts::PI, 1.0, &p);
        assert!(t.progress() > 13.0, "{}", t.progress());
    }

    #[test]
    fn heading_estimator() {
        let mut h = HeadingEstimator::default();
        assert!(h.yaw().is_none());
        h.gps_velocity(0.1, 0.0, 0.5, 0.5); // too slow
        assert!(h.yaw().is_none());
        h.gps_velocity(0.0, 1.0, 0.5, 0.5); // north
        assert!((h.yaw().unwrap() - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        h.predict(-0.5, 1.0);
        assert!((h.yaw().unwrap() - (std::f64::consts::FRAC_PI_2 - 0.5)).abs() < 1e-9);
        h.gps_position((0.0, 0.0), 1.0, 1.0);
        h.gps_position((0.5, 0.0), 1.0, 1.0); // not far enough yet
        h.gps_position((2.0, 0.0), 1.0, 1.0); // east
        assert!(h.yaw().unwrap().abs() < 1e-9);
    }
}
