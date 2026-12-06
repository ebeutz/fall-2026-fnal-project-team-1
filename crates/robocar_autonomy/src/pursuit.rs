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
        // Only the segments in the window (the arc lengths only grow): a cycle on a route of a
        // two days' recording looked at all its 200 000 segments, twice.
        let first = self.cum.partition_point(|&c| c < s_min).max(1);
        for i in first..self.pts.len() {
            if self.cum[i - 1] > s_max {
                break;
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
/// How far ahead of the current progress the car normally is in the next step, m. Further
/// ahead (up to `SEARCH_AHEAD`) only counts if the route is clearly nearer there.
const SEARCH_NEAR: f64 = 4.0;
/// "Clearly nearer", m: more than GPS error moves the position sideways.
const JUMP_ADVANTAGE: f64 = 3.0;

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
        if !(pos.0.is_finite() && pos.1.is_finite() && yaw.is_finite()) {
            // No position or heading to steer by (a NaN from upstream): stand still.
            let remaining = (len - self.progress).max(0.0);
            return PursuitCommand { steer: 0.0, speed: 0.0, target_angle: 0.0, target: self.path.point_at(self.progress), remaining, cross_track: f64::NAN, arrived: false };
        }
        let proj = if self.started {
            // Where the route comes back alongside itself (out and back on one path, a
            // hairpin), the other leg is within reach of GPS error. The car is on the leg
            // it was on, unless the route further on is nearer by more than that error.
            let near = self.path.project(pos, self.progress - 1.0, self.progress + SEARCH_NEAR);
            let far = self.path.project(pos, self.progress - 1.0, self.progress + SEARCH_AHEAD);
            if far.offset.abs() + JUMP_ADVANTAGE < near.offset.abs() { far } else { near }
        } else {
            // First update: join the route where it is nearest, but never skip more than
            // the first SEARCH_AHEAD m unless the start is far away.
            self.started = true;
            // A loop ends where it starts: joining it in its last metres would count as
            // having arrived, without a lap driven.
            let (first, last) = (self.path.point_at(0.0), self.path.point_at(len));
            let closed = (first.0 - last.0).hypot(first.1 - last.1) < p.goal_tolerance;
            let cap = if closed { (len - p.goal_tolerance - p.lookahead_max.max(p.lookahead_min) - 0.1).max(0.0) } else { f64::INFINITY };
            let near = self.path.project(pos, 0.0, SEARCH_AHEAD.min(cap));
            let any = self.path.project(pos, 0.0, cap);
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
        // Past the end counts as there, even beside it: turning back for a last waypoint
        // the car has passed by more than the tolerance (GPS error, or a tolerance smaller
        // than its turning circle) would circle it for good. Only close by, though: a
        // route of one point, or one started from beyond its end, is still driven to.
        let passed = remaining <= 1e-6 && alpha.abs() > std::f64::consts::FRAC_PI_2 && to_end < p.goal_tolerance + lookahead;
        let arrived = (to_end < p.goal_tolerance && remaining < p.goal_tolerance + lookahead) || passed;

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

/// The position to go on with when a GPS fix arrives: the dead-reckoned estimate `est`
/// pulled towards the fix with time constant `tau` s (`dt` s after the fix before).
///
/// Every fix is off by a metre or so in a new direction, while the odometry between two
/// fixes is good to centimetres: steering by each raw fix swings the car about, and the
/// route progress (which only moves forward) runs ahead of the car. A fix further than
/// `max_jump` m from the estimate is taken as it is: the estimate is lost. So is every fix
/// with `tau` 0.
pub fn filter_position(est: (f64, f64), fix: (f64, f64), dt: f64, tau: f64, max_jump: f64) -> (f64, f64) {
    let jump = (fix.0 - est.0).hypot(fix.1 - est.1);
    // Written so that a NaN anywhere takes the fix.
    if !(tau > 0.0) || !(jump <= max_jump) || !(dt >= 0.0) {
        return fix;
    }
    let k = 1.0 - (-dt / tau).exp();
    (est.0 + k * (fix.0 - est.0), est.1 + k * (fix.1 - est.1))
}

/// The weight of a GPS course that comes `dt` s after the one before, where `gain` is the
/// weight of one of ten a second.
///
/// Between two courses the heading is carried by the odometry's yaw rate, which is the
/// steering command and so is off by the steering trim: 2° of trim at 1.2 m/s turn the
/// heading by 7° every second. With the same weight for each course, a receiver at 1 Hz
/// leaves the heading 20° off where one at 10 Hz leaves it 2° off.
pub fn gain_over(gain: f64, dt: f64) -> f64 {
    let g = gain.clamp(0.0, 1.0);
    // Written so that a NaN interval gives the plain weight.
    if !(dt > 0.0) {
        return g;
    }
    1.0 - (1.0 - g).powf(dt / 0.1)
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
        // One NaN from the odometry would stay in the heading for good.
        if !(yaw_rate * dt).is_finite() {
            return;
        }
        if let Some(y) = &mut self.yaw {
            *y = wrap_pi(*y + yaw_rate * dt);
        }
    }

    /// A GPS velocity (east, north, m/s), trusted above `min_speed` while driving forward.
    /// `gain` (0..1) is how far one measurement pulls the estimate.
    pub fn gps_velocity(&mut self, east: f64, north: f64, min_speed: f64, gain: f64) {
        // Written so that a NaN speed is not used either.
        if !(east.hypot(north) >= min_speed) || !east.is_finite() || !north.is_finite() {
            return;
        }
        self.blend(north.atan2(east), gain);
    }

    /// A GPS position (local plane): the direction of travel since the last position
    /// used, once the car has moved `min_dist` m. Only call it while driving forward.
    pub fn gps_position(&mut self, pos: (f64, f64), min_dist: f64, gain: f64) {
        if !pos.0.is_finite() || !pos.1.is_finite() {
            return;
        }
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

    /// Out along a path and back half a metre beside it. 7 m before the far end the way
    /// back is within the 15 m the projection may jump, and as near as GPS error: that
    /// decided, and the car turned round up to 7 m early.
    #[test]
    fn out_and_back_goes_all_the_way_out() {
        let mut t = Tracker::new(Path::new(vec![(0.0, 0.0), (30.0, 0.0), (30.0, 0.5), (0.0, 0.5)]));
        let p = PursuitParams::default();
        let mut x = 0.0;
        let mut k = 0;
        while x < 27.0 {
            // The GPS position wanders a metre either side of the path.
            let y = [0.8, -1.0, 0.3, -0.6, 1.0, -0.2][k % 6];
            t.update((x, y), 0.0, 1.2, &p);
            assert!(t.progress() <= x + 0.5, "at {x} m out, progress is {} m", t.progress());
            x += 0.25;
            k += 1;
        }
        // And back: progress goes on past the far end.
        t.update((29.8, 0.3), 0.0, 1.2, &p);
        t.update((29.0, 0.9), std::f64::consts::PI, 1.2, &p);
        t.update((27.0, 0.5), std::f64::consts::PI, 1.2, &p);
        assert!((t.progress() - 33.5).abs() < 0.5, "{}", t.progress());
    }

    /// A real shortcut is still taken: the route is clearly nearer further on.
    #[test]
    fn a_corner_cut_far_from_the_route_catches_up() {
        // 12 m east, 12 m north; the car leaves the first leg early and crosses to the second.
        let mut t = Tracker::new(Path::new(vec![(0.0, 0.0), (12.0, 0.0), (12.0, 12.0)]));
        let p = PursuitParams::default();
        t.update((4.0, 0.0), 0.0, 1.0, &p);
        t.update((8.0, 4.0), 0.8, 1.0, &p);
        t.update((11.8, 7.0), 1.2, 1.0, &p);
        assert!(t.progress() > 18.0, "{}", t.progress());
    }

    /// Passing the last waypoint 3 m to the side (GPS error) with a 1.5 m tolerance: the
    /// car used to turn back for it and, with a turning circle wider than the tolerance,
    /// go round it for good.
    #[test]
    fn level_with_the_end_is_arrived() {
        let mut t = Tracker::new(Path::new(vec![(0.0, 0.0), (20.0, 0.0)]));
        let p = PursuitParams::default();
        assert!(!t.update((15.0, 3.0), 0.0, 1.0, &p).arrived);
        assert!(!t.update((19.5, 3.0), 0.0, 1.0, &p).arrived);
        let c = t.update((20.1, 3.0), 0.0, 1.0, &p);
        assert!(c.arrived && c.speed == 0.0, "{c:?}");
    }

    /// A route of one point (a single place from a map link) and a route started from
    /// beyond its end have no way left to go, but the car is not there yet.
    #[test]
    fn a_place_is_driven_to() {
        let p = PursuitParams::default();
        for path in [vec![(20.0, 0.0)], vec![(40.0, 0.0), (20.0, 0.0)]] {
            let mut t = Tracker::new(Path::new(path));
            let (mut x, mut y, mut yaw) = (0.0, 1.0, 0.4_f64);
            let mut arrived = false;
            for step in 0..2000 {
                let c = t.update((x, y), yaw, 1.0, &p);
                assert!(step > 0 || !c.arrived, "arrived 20 m from the place without moving");
                if c.arrived {
                    arrived = true;
                    break;
                }
                x += c.speed * yaw.cos() * 0.05;
                y += c.speed * yaw.sin() * 0.05;
                yaw += c.speed * c.steer.tan() / p.wheelbase * 0.05;
            }
            assert!(arrived && (x - 20.0).hypot(y) < p.goal_tolerance, "ended at ({x:.1}, {y:.1})");
        }
    }

    /// A lap of a short loop, set down just before the start/finish point: that is also
    /// the loop's last metre, and the car used to report "arrived" without moving.
    #[test]
    fn a_loop_is_driven_before_it_is_finished() {
        let tri = vec![(0.0, 0.0), (4.0, 0.0), (2.0, 3.46), (0.0, 0.0)];
        let mut t = Tracker::new(Path::new(tri));
        let p = PursuitParams::default();
        let c = t.update((0.3, 0.52), -2.1, 0.0, &p);
        assert!(!c.arrived, "{c:?}");
        assert!(t.progress() < 1.0);
        // Round it: arrives back at the start.
        for pos in [(2.0, 0.0), (3.9, 0.1), (3.0, 1.8), (2.1, 3.3), (1.0, 1.8)] {
            assert!(!t.update(pos, 0.0, 1.0, &p).arrived, "{pos:?}");
        }
        assert!(t.update((0.2, 0.3), 0.0, 1.0, &p).arrived);
        // An open route joined at its end is finished, as before.
        let mut t = Tracker::new(Path::new(vec![(0.0, 0.0), (10.0, 0.0)]));
        assert!(t.update((9.6, 0.2), 0.0, 0.0, &p).arrived);
    }

    #[test]
    fn position_filter() {
        // 10 Hz fixes scattered 2 m either side of a car standing at the origin: the raw
        // fixes swing by 4 m, the estimate stays within 0.3 m.
        let mut est = (0.0, 0.0);
        let mut worst: f64 = 0.0;
        for k in 0..200 {
            let fix = (if k % 2 == 0 { 2.0 } else { -2.0 }, if k % 3 == 0 { 2.0 } else { -1.0 });
            est = filter_position(est, fix, 0.1, 1.5, 10.0);
            worst = worst.max(est.0.abs());
        }
        assert!(worst < 0.3, "{worst}");
        // A steady offset (the estimate has drifted) is taken up within a few time constants.
        let mut est = (0.0, 0.0);
        for _ in 0..50 {
            est = filter_position(est, (3.0, 0.0), 0.1, 1.5, 10.0);
        }
        assert!((est.0 - 3.0).abs() < 0.15, "{est:?}");
        // The rate does not matter: 1 Hz for the same 5 s ends in the same place.
        let mut slow = (0.0, 0.0);
        for _ in 0..5 {
            slow = filter_position(slow, (3.0, 0.0), 1.0, 1.5, 10.0);
        }
        assert!((slow.0 - est.0).abs() < 1e-9);
        // Lost: far from the fix, no filter, or numbers that are not numbers.
        assert_eq!(filter_position((0.0, 0.0), (30.0, 0.0), 0.1, 1.5, 10.0), (30.0, 0.0));
        assert_eq!(filter_position((0.0, 0.0), (3.0, 1.0), 0.1, 0.0, 10.0), (3.0, 1.0));
        assert_eq!(filter_position((f64::NAN, 0.0), (3.0, 1.0), 0.1, 1.5, 10.0), (3.0, 1.0));
        assert_eq!(filter_position((0.0, 0.0), (3.0, 1.0), f64::NAN, 1.5, 10.0), (3.0, 1.0));
    }

    #[test]
    fn a_slow_receiver_still_holds_the_heading() {
        // The car drives straight (heading 0) with 2° of steering trim: the odometry's yaw
        // rate is off by 0.127 rad/s. The GPS course is right, every `period` s.
        let settle = |period: f64, weight: &dyn Fn(f64) -> f64| {
            let mut h = HeadingEstimator::default();
            h.gps_velocity(1.2, 0.0, 0.3, 1.0);
            let mut worst_after: f64 = 0.0;
            for k in 0..40 {
                for _ in 0..(period / 0.05).round() as usize {
                    h.predict(0.127, 0.05);
                }
                h.gps_velocity(1.2, 0.0, 0.3, weight(period));
                if k >= 20 {
                    worst_after = worst_after.max(h.yaw().unwrap().abs());
                }
            }
            worst_after.to_degrees()
        };
        let fast = settle(0.1, &|dt| gain_over(0.3, dt));
        let slow = settle(1.0, &|dt| gain_over(0.3, dt));
        let slow_plain = settle(1.0, &|_| 0.3);
        assert!((fast - 1.7).abs() < 0.2, "{fast}");
        assert!(slow < 1.0, "{slow}");
        assert!(slow_plain > 15.0, "with the same weight at 1 Hz the heading stays {slow_plain}° off");
        // The weight of one of ten a second is the parameter itself; bad intervals too.
        assert!((gain_over(0.3, 0.1) - 0.3).abs() < 1e-12);
        assert_eq!(gain_over(0.3, f64::NAN), 0.3);
        assert_eq!(gain_over(0.3, 0.0), 0.3);
        assert_eq!(gain_over(7.0, 1.0), 1.0);
    }

    /// One NaN (a bad odometry message, a broken fix) must not stay in the estimate.
    #[test]
    fn numbers_that_are_not_numbers_are_ignored() {
        let mut h = HeadingEstimator::default();
        h.gps_velocity(1.0, 0.0, 0.5, 1.0);
        h.predict(f64::NAN, 0.05);
        h.predict(0.1, f64::NAN);
        h.gps_velocity(f64::NAN, 1.0, 0.5, 0.3);
        h.gps_velocity(1.0, f64::INFINITY, 0.5, 0.3);
        h.gps_position((f64::NAN, 0.0), 1.0, 0.3);
        assert_eq!(h.yaw(), Some(0.0));
        let mut t = Tracker::new(l_path());
        let p = PursuitParams::default();
        for (pos, yaw) in [((f64::NAN, 0.0), 0.0), ((1.0, 0.0), f64::NAN)] {
            let c = t.update(pos, yaw, 1.0, &p);
            assert!(c.speed == 0.0 && c.steer == 0.0 && !c.arrived, "{c:?}");
        }
        // And the next good position carries on.
        let c = t.update((1.0, 0.0), 0.0, 1.0, &p);
        assert!(c.speed > 0.0 && c.steer.is_finite());
    }
}
