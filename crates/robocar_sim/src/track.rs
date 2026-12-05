//! The track: a dashed yellow centre line painted on the floor, which the car follows.
//!
//! A track is a polyline resampled every [`STEP`] m, open or closed, built from a shape
//! (a straight, an oval, a figure eight, a run of bends, or corner points) that starts at
//! the world's origin heading east, so that a car at the default start stands on it,
//! looking along it. The paint is `width` wide, in dashes of `dash` m with gaps of `gap`
//! m, in the colour given (a scenario can use another shade of yellow), and missing
//! where it is worn away.
//!
//! The camera asks [`Track::paint_at`] for every pixel of floor it draws, so the real
//! line finder in robocar-detector finds the line in the images as it would on the car;
//! the ground truth measures how far the car is from the line and counts its laps
//! ([`Progress`]); and with `line = "oracle"` the simulator publishes what an ideal line
//! finder would report ([`Track::seen_from`]).

use crate::geom::{closest_on_segment, v2, Vec2};
use crate::world::Color;
use serde::Deserialize;
use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// Spacing of the track's points, m.
pub const STEP: f64 = 0.05;
/// Traffic yellow road paint.
pub const LINE_YELLOW: Color = [232, 186, 26];
/// Cells of the lookup grid for the paint, m.
const CELL: f64 = 0.5;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TrackShape {
    /// `length` m straight east.
    Straight,
    /// Two straights of `length` m joined by half circles of `radius` m (anticlockwise).
    Oval,
    /// A figure eight whose two lobes cross at right angles; its tightest bends (at the
    /// ends of the lobes) have a radius of `radius` m. It starts at the middle of a lobe's
    /// side, half way between the crossing and the end of the lobe.
    FigureEight,
    /// `count` bends of `radius` m turning `turn_deg` each, alternately left and right,
    /// with `length` m of straight before each and after the last. Open.
    Bends,
    /// Through the `points` given, with sharp corners; `closed` joins the last to the first.
    Points,
}

fn dash() -> f64 {
    0.6
}
fn gap() -> f64 {
    0.4
}
fn width() -> f64 {
    0.05
}
fn yellow() -> Color {
    LINE_YELLOW
}
fn length() -> f64 {
    10.0
}
fn radius() -> f64 {
    3.0
}
fn turn() -> f64 {
    90.0
}
fn count() -> usize {
    4
}

/// `[track]` of a scenario.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TrackSpec {
    pub shape: TrackShape,
    #[serde(default = "length")]
    pub length: f64,
    #[serde(default = "radius")]
    pub radius: f64,
    #[serde(default = "turn")]
    pub turn_deg: f64,
    #[serde(default = "count")]
    pub count: usize,
    #[serde(default)]
    pub points: Vec<[f64; 2]>,
    #[serde(default)]
    pub closed: bool,
    /// Paint marks this long, with gaps this long between them, m (`gap = 0`: a solid line).
    #[serde(default = "dash")]
    pub dash: f64,
    #[serde(default = "gap")]
    pub gap: f64,
    /// Width of the paint, m.
    #[serde(default = "width")]
    pub width: f64,
    /// Colour of the paint, in daylight.
    #[serde(default = "yellow")]
    pub color: Color,
    /// Stretches without paint: `[from, until]` in metres along the line from its start.
    #[serde(default)]
    pub worn: Vec<[f64; 2]>,
}

impl TrackSpec {
    pub fn validate(&self) -> Result<(), String> {
        let positive = |what: &str, v: f64| if v > 0.0 && v.is_finite() { Ok(()) } else { Err(format!("track: `{what}` must be a positive number")) };
        positive("width", self.width)?;
        positive("dash", self.dash)?;
        if !(self.gap >= 0.0) {
            return Err("track: `gap` must not be negative".into());
        }
        match self.shape {
            TrackShape::Straight => positive("length", self.length)?,
            TrackShape::Oval => {
                positive("length", self.length)?;
                positive("radius", self.radius)?;
            }
            TrackShape::FigureEight => positive("radius", self.radius)?,
            TrackShape::Bends => {
                positive("radius", self.radius)?;
                positive("length", self.length)?;
                if self.count == 0 || !(self.turn_deg.abs() > 0.0 && self.turn_deg.abs() <= 180.0) {
                    return Err("track: bends need `count` > 0 and `turn_deg` between 0 and 180".into());
                }
            }
            TrackShape::Points => {
                if self.points.len() < 2 {
                    return Err("track: `points` needs two points at least".into());
                }
            }
        }
        for w in &self.worn {
            if !(w[1] > w[0]) {
                return Err(format!("track: worn stretch {w:?} must end after it begins"));
            }
        }
        Ok(())
    }
}

/// The track as built.
#[derive(Debug, Clone)]
pub struct Track {
    pub points: Vec<Vec2>,
    /// Distance along the line of each point, m.
    pub s: Vec<f64>,
    pub closed: bool,
    pub dash: f64,
    pub gap: f64,
    pub width: f64,
    pub color: Color,
    pub worn: Vec<[f64; 2]>,
    length: f64,
    /// Segment indices (from point i to the next) by grid cell.
    grid: HashMap<(i32, i32), Vec<u32>>,
}

impl PartialEq for Track {
    fn eq(&self, o: &Track) -> bool {
        self.points == o.points && self.closed == o.closed && self.dash == o.dash && self.gap == o.gap && self.width == o.width && self.color == o.color && self.worn == o.worn
    }
}

/// A path drawn like a turtle: straight runs and arcs, from the origin heading east.
struct Turtle {
    pos: Vec2,
    heading: f64,
    out: Vec<Vec2>,
}

impl Turtle {
    fn new() -> Turtle {
        Turtle { pos: v2(0.0, 0.0), heading: 0.0, out: vec![v2(0.0, 0.0)] }
    }

    fn straight(&mut self, length: f64) {
        let n = (length / STEP).ceil().max(1.0) as usize;
        let d = Vec2::from_angle(self.heading) * (length / n as f64);
        for _ in 0..n {
            self.pos = self.pos + d;
            self.out.push(self.pos);
        }
    }

    /// An arc of `radius`, turning `turn` rad (+ = left).
    fn arc(&mut self, radius: f64, turn: f64) {
        let n = (radius * turn.abs() / STEP).ceil().max(1.0) as usize;
        let side = turn.signum();
        let center = self.pos + Vec2::from_angle(self.heading + side * FRAC_PI_2) * radius;
        let a0 = self.heading - side * FRAC_PI_2;
        for k in 1..=n {
            let a = a0 + turn * k as f64 / n as f64;
            self.out.push(center + Vec2::from_angle(a) * radius);
        }
        self.heading += turn;
        self.pos = *self.out.last().unwrap();
    }
}

/// Points every `STEP` m along a polyline.
fn resample(corners: &[Vec2], closed: bool) -> Vec<Vec2> {
    let mut path = corners.to_vec();
    if closed {
        path.push(corners[0]);
    }
    let mut out = vec![path[0]];
    let mut carry = 0.0;
    for w in path.windows(2) {
        let (a, b) = (w[0], w[1]);
        let len = a.dist(b);
        if len <= 0.0 {
            continue;
        }
        let dir = (b - a) * (1.0 / len);
        let mut at = STEP - carry;
        while at <= len + 1e-9 {
            out.push(a + dir * at);
            at += STEP;
        }
        carry = len - (at - STEP);
    }
    if closed {
        // The last point is the first again (or nearly): drop it.
        while out.len() > 2 && out.last().unwrap().dist(out[0]) < STEP * 0.5 {
            out.pop();
        }
    } else if out.last().unwrap().dist(*path.last().unwrap()) > 1e-6 {
        out.push(*path.last().unwrap());
    }
    out
}

impl Track {
    pub fn build(spec: &TrackSpec) -> Result<Track, String> {
        spec.validate()?;
        let (corners, closed) = match spec.shape {
            TrackShape::Straight => (vec![v2(-1.0, 0.0), v2(spec.length, 0.0)], false),
            TrackShape::Oval => {
                let mut t = Turtle::new();
                t.straight(spec.length);
                t.arc(spec.radius, PI);
                t.straight(spec.length);
                t.arc(spec.radius, PI);
                t.out.pop();
                (t.out, true)
            }
            TrackShape::FigureEight => {
                // Bernoulli's lemniscate, a = 3 r: its tightest radius is a / 3. It starts
                // where a lobe is widest (its side runs parallel to the lobe's axis), moved
                // to the origin and turned to head east: not at the crossing, where the
                // two passes of the line could not be told apart from where the car is.
                let a = 3.0 * spec.radius;
                let n = 4000;
                let at = |k: usize| {
                    let t = TAU * k as f64 / n as f64;
                    let d = 1.0 + t.sin().powi(2);
                    v2(a * t.cos() / d, a * t.sin() * t.cos() / d)
                };
                let start = (0..n / 4).max_by(|&i, &j| at(i).y.total_cmp(&at(j).y)).unwrap_or(0);
                let heading = (at(start + 1) - at(start)).angle();
                let pts = (0..n).map(|k| (at((start + k) % n) - at(start)).rotated(-heading)).collect::<Vec<_>>();
                (pts, true)
            }
            TrackShape::Bends => {
                let mut t = Turtle::new();
                for k in 0..spec.count {
                    t.straight(spec.length);
                    let side = if k % 2 == 0 { 1.0 } else { -1.0 };
                    t.arc(spec.radius, side * spec.turn_deg.to_radians());
                }
                t.straight(spec.length);
                (t.out, false)
            }
            TrackShape::Points => (spec.points.iter().map(|p| v2(p[0], p[1])).collect(), spec.closed),
        };
        let points = resample(&corners, closed);
        let mut s = Vec::with_capacity(points.len());
        let mut acc = 0.0;
        for (i, p) in points.iter().enumerate() {
            if i > 0 {
                acc += p.dist(points[i - 1]);
            }
            s.push(acc);
        }
        let length = acc + if closed { points.last().unwrap().dist(points[0]) } else { 0.0 };
        let mut track = Track { points, s, closed, dash: spec.dash, gap: spec.gap, width: spec.width, color: spec.color, worn: spec.worn.clone(), length, grid: HashMap::new() };
        track.index();
        Ok(track)
    }

    fn segments(&self) -> usize {
        if self.closed {
            self.points.len()
        } else {
            self.points.len() - 1
        }
    }

    fn segment(&self, i: usize) -> (Vec2, Vec2) {
        (self.points[i], self.points[(i + 1) % self.points.len()])
    }

    fn cell(p: Vec2) -> (i32, i32) {
        ((p.x / CELL).floor() as i32, (p.y / CELL).floor() as i32)
    }

    fn index(&mut self) {
        let pad = self.width.max(0.3);
        for i in 0..self.segments() {
            let (a, b) = self.segment(i);
            let (lo, hi) = (Track::cell(v2(a.x.min(b.x) - pad, a.y.min(b.y) - pad)), Track::cell(v2(a.x.max(b.x) + pad, a.y.max(b.y) + pad)));
            for cx in lo.0..=hi.0 {
                for cy in lo.1..=hi.1 {
                    self.grid.entry((cx, cy)).or_default().push(i as u32);
                }
            }
        }
    }

    pub fn length(&self) -> f64 {
        self.length
    }

    /// Whether there is paint `s` m along the line (dashes, worn stretches).
    pub fn painted(&self, s: f64) -> bool {
        let s = if self.closed { s.rem_euclid(self.length) } else { s };
        if self.worn.iter().any(|w| s >= w[0] && s < w[1]) {
            return false;
        }
        self.gap <= 0.0 || s.rem_euclid(self.dash + self.gap) < self.dash
    }

    /// The nearest point of the line among those within 0.3 m of `p` (the paint lookup's
    /// reach): distance and distance along the line. None farther away.
    fn near(&self, p: Vec2) -> Option<(f64, f64)> {
        let cell = self.grid.get(&Track::cell(p))?;
        let mut best: Option<(f64, f64)> = None;
        for &i in cell {
            let i = i as usize;
            let (a, b) = self.segment(i);
            let q = closest_on_segment(p, a, b);
            let d = p.dist(q);
            if best.is_none_or(|(bd, _)| d < bd) {
                best = Some((d, self.s[i] + a.dist(q)));
            }
        }
        best
    }

    /// Is the floor at `p` painted?
    pub fn paint_at(&self, p: Vec2) -> bool {
        // Where the line crosses itself (a figure eight) either pass may have paint there.
        let Some(cell) = self.grid.get(&Track::cell(p)) else { return false };
        let half = self.width / 2.0;
        cell.iter().any(|&i| {
            let i = i as usize;
            let (a, b) = self.segment(i);
            let q = closest_on_segment(p, a, b);
            p.dist(q) <= half && self.painted(self.s[i] + a.dist(q))
        })
    }

    /// The nearest point of the line to `p`: distance, and distance along the line.
    pub fn nearest(&self, p: Vec2) -> (f64, f64) {
        if let Some(n) = self.near(p).filter(|(d, _)| *d < 0.25) {
            return n;
        }
        let mut best = (f64::INFINITY, 0.0);
        for i in 0..self.segments() {
            let (a, b) = self.segment(i);
            let q = closest_on_segment(p, a, b);
            let d = p.dist(q);
            if d < best.0 {
                best = (d, self.s[i] + a.dist(q));
            }
        }
        best
    }

    /// The nearest point of the line to `p` within `window` m along it of `s_hint`
    /// (so that where the line crosses itself the pass being driven is the one found).
    pub fn nearest_near(&self, p: Vec2, s_hint: f64, window: f64) -> (f64, f64) {
        let n = self.points.len() as i64;
        let i0 = (s_hint / STEP).round() as i64;
        let k = (window / STEP).ceil() as i64;
        let mut best = (f64::INFINITY, s_hint);
        for j in (i0 - k)..=(i0 + k) {
            let i = if self.closed {
                j.rem_euclid(n) as usize
            } else if j < 0 || j >= n - 1 {
                continue;
            } else {
                j as usize
            };
            let (a, b) = self.segment(i);
            let q = closest_on_segment(p, a, b);
            let d = p.dist(q);
            if d < best.0 {
                // Keep `s` continuous across the start of a closed line.
                let mut s = self.s[i] + a.dist(q);
                if self.closed {
                    let laps = ((s_hint - s) / self.length).round();
                    s += laps * self.length;
                }
                best = (d, s);
            }
        }
        best
    }

    /// The line as an ideal finder in the camera would report it: the paint in view
    /// (from `near` to `far` m ahead of the camera, within half the field of view either
    /// side), from the nearest mark on, with gaps of up to `max_gap` m bridged, every
    /// 0.1 m, in the car frame of `pos`, `yaw` (x forward of the rear axle, y left).
    /// The camera at `cam` (car frame) looks along `cam_yaw` (rad, + = left).
    #[allow(clippy::too_many_arguments)]
    pub fn seen_from(&self, pos: Vec2, yaw: f64, cam: Vec2, cam_yaw: f64, hfov: f64, near: f64, far: f64, max_gap: f64) -> Vec<Vec2> {
        let to_car = |p: Vec2| (p - pos).rotated(-yaw);
        let visible = |i: usize| {
            let q = to_car(self.points[i]) - cam;
            let q = q.rotated(-cam_yaw);
            q.x >= near && q.norm() <= far && q.y.atan2(q.x).abs() <= hfov / 2.0 && self.painted(self.s[i])
        };
        let n = self.points.len();
        let idx: Vec<usize> = (0..n).filter(|&i| visible(i)).collect();
        if idx.is_empty() {
            return Vec::new();
        }
        let max_steps = (max_gap / STEP).round() as usize + 1;
        let mut runs: Vec<(usize, usize)> = Vec::new();
        for &i in &idx {
            match runs.last_mut() {
                Some(r) if i - r.1 <= max_steps => r.1 = i,
                _ => runs.push((i, i)),
            }
        }
        if self.closed && runs.len() > 1 {
            let (first, last) = (runs[0], *runs.last().unwrap());
            if first.0 + n - last.1 <= max_steps {
                runs.pop();
                runs[0] = (last.0, first.1 + n);
            }
        }
        // The longest run along the car's way, nearest first.
        let mut best: Option<(f64, Vec<Vec2>)> = None;
        for (a, b) in runs {
            let pa = to_car(self.points[a % n]);
            let pb = to_car(self.points[b % n]);
            let ids: Vec<usize> = if pb.x >= pa.x { (a..=b).step_by(2).collect() } else { (a..=b).rev().step_by(2).collect() };
            let pts: Vec<Vec2> = ids.iter().map(|&i| to_car(self.points[i % n])).collect();
            if pts.len() < 2 {
                continue;
            }
            let k = pts.len().min(6) - 1;
            if (pts[k] - pts[0]).angle().abs() > 1.2 {
                continue;
            }
            let score = (b - a) as f64 * STEP - 2.0 * pts[0].y.abs();
            if best.as_ref().is_none_or(|(s, _)| score > *s) {
                best = Some((score, pts));
            }
        }
        best.map(|b| b.1).unwrap_or_default()
    }
}

/// Following the car along the line: laps, and the distance from the line.
#[derive(Debug, Clone, Default)]
pub struct Progress {
    /// Distance along the line, m, continuous over laps (it grows by the line's length
    /// each lap of a closed line).
    pub s: f64,
    started: bool,
    lap_start: f64,
    /// Scenario times at which each lap ended.
    pub laps: Vec<f64>,
    lap_began: f64,
    /// Farthest along the line so far, m.
    pub max_s: f64,
}

impl Progress {
    /// The car's rear axle at `p` at time `t`: its distance from the line, m.
    pub fn update(&mut self, track: &Track, p: Vec2, t: f64) -> f64 {
        let (d, s) = if self.started { track.nearest_near(p, self.s, 1.5) } else { track.nearest(p) };
        if !self.started {
            self.started = true;
            self.lap_start = s;
            self.lap_began = t;
            self.max_s = s;
        }
        // Lost the pass (pushed off, carried): look along all of it again.
        let (d, s) = if d > 1.0 { track.nearest(p) } else { (d, s) };
        // Before the start or past the end of an open line: how far to the side of the
        // line carried straight on, not the distance to its end point (a car that stops
        // just past the end has not left the line).
        let n = track.points.len();
        let end = if track.closed || n < 2 {
            None
        } else if s <= 1e-9 {
            Some(track.segment(0))
        } else if s >= track.length() - 1e-9 {
            Some(track.segment(n - 2))
        } else {
            None
        };
        let d = match end {
            Some((a, b)) if a.dist(b) > 0.0 => {
                let dir = (b - a) * (1.0 / a.dist(b));
                let r = p - a;
                (r.x * dir.y - r.y * dir.x).abs()
            }
            _ => d,
        };
        self.s = s;
        self.max_s = self.max_s.max(s);
        if track.closed && s - self.lap_start >= track.length() * (self.laps.len() + 1) as f64 {
            self.laps.push(t);
            self.lap_began = t;
        }
        d
    }

    /// How long each lap took, s.
    pub fn lap_times(&self, started: f64) -> Vec<f64> {
        let mut prev = started;
        self.laps
            .iter()
            .map(|&t| {
                let d = t - prev;
                prev = t;
                d
            })
            .collect()
    }

    /// Metres along the line from the start to where the car is now.
    pub fn along(&self) -> f64 {
        self.s - self.lap_start
    }

    /// Metres along the line from the start to the farthest the car got.
    pub fn travelled(&self) -> f64 {
        self.max_s - self.lap_start
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spec(shape: &str) -> TrackSpec {
        toml::from_str(&format!("shape = \"{shape}\"")).unwrap()
    }

    #[test]
    fn every_shape_starts_at_the_origin_heading_east() {
        for shape in ["straight", "oval", "figure_eight", "bends"] {
            let t = Track::build(&spec(shape)).unwrap();
            let (d, s) = t.nearest(v2(0.0, 0.0));
            assert!(d < 0.01, "{shape}: {d}");
            let ahead = t.points.iter().position(|p| p.dist(v2(0.0, 0.0)) < 0.03).unwrap();
            let dir = t.points[(ahead + 4) % t.points.len()] - t.points[ahead];
            assert!(dir.angle().abs() < 0.05, "{shape}: heading {} at s {s}", dir.angle());
            // Evenly spaced.
            for w in t.points.windows(2) {
                assert!((w[0].dist(w[1]) - STEP).abs() < 0.01, "{shape}: {}", w[0].dist(w[1]));
            }
        }
        let oval = Track::build(&TrackSpec { length: 10.0, radius: 3.0, ..spec("oval") }).unwrap();
        assert!((oval.length() - (20.0 + 6.0 * PI)).abs() < 0.05, "{}", oval.length());
        assert!(oval.closed);
        // The figure eight crosses itself, away from the start.
        let eight = Track::build(&TrackSpec { radius: 2.5, ..spec("figure_eight") }).unwrap();
        let n = eight.points.len();
        let crossing = (0..n).find_map(|i| ((i + n / 4)..(i + 3 * n / 4)).map(|j| j % n).find(|&j| eight.points[i].dist(eight.points[j]) < 0.05).map(|_| eight.points[i]));
        assert!(crossing.is_some_and(|c| c.norm() > 3.0), "{crossing:?}");
    }

    #[test]
    fn dashes_gaps_and_worn_paint() {
        let t = Track::build(&TrackSpec { length: 20.0, worn: vec![[10.0, 12.0]], ..spec("straight") }).unwrap();
        // The straight begins 1 m behind the origin.
        let at = |x: f64, y: f64| t.paint_at(v2(x, y));
        assert!(at(-0.9, 0.0) && at(-0.5, 0.02) && !at(-0.5, 0.03), "on the dash, at its edge, beside it");
        assert!(!at(-0.3, 0.0), "in the gap after the first dash");
        assert!(at(0.05, 0.0));
        assert!(!at(9.05, 0.0) && !at(10.05, 0.0), "worn away");
        assert!(at(11.05, 0.0));
        let solid = Track::build(&TrackSpec { gap: 0.0, ..spec("straight") }).unwrap();
        assert!((0..100).all(|k| solid.paint_at(v2(k as f64 * 0.09, 0.0))));
    }

    #[test]
    fn laps_are_counted_and_the_crossing_does_not_confuse_them() {
        for shape in ["oval", "figure_eight"] {
            let t = Track::build(&spec(shape)).unwrap();
            let mut p = Progress::default();
            let n = t.points.len();
            for lap in 0..3 {
                for i in 0..n {
                    let d = p.update(&t, t.points[i] + v2(0.0, 0.02), (lap * n + i) as f64 * 0.05);
                    assert!(d < 0.03, "{shape}: {d}");
                }
            }
            p.update(&t, t.points[0], (3 * n) as f64 * 0.05);
            assert_eq!(p.laps.len(), 3, "{shape}");
            let times = p.lap_times(0.0);
            assert!(times.iter().all(|&x| (x - n as f64 * 0.05).abs() < 0.2), "{shape}: {times:?}");
        }
    }

    #[test]
    fn past_the_end_of_an_open_line_counts_only_the_sideways_error() {
        let t = Track::build(&TrackSpec { length: 20.0, ..spec("straight") }).unwrap();
        let end = *t.points.last().unwrap();
        let mut p = Progress::default();
        assert!(p.update(&t, v2(0.0, 0.05), 0.0) < 0.051);
        // Stopped 0.3 m past the end, 0.05 m to the side: 0.05 m off the line, not 0.3.
        let d = p.update(&t, end + v2(0.3, 0.05), 1.0);
        assert!((d - 0.05).abs() < 0.01, "{d}");
        // Before the start, likewise.
        let mut q = Progress::default();
        let d = q.update(&t, t.points[0] - v2(0.4, 0.1), 0.0);
        assert!((d - 0.1).abs() < 0.01, "{d}");
    }

    #[test]
    fn the_ideal_finder_sees_the_paint_ahead_in_the_car_frame() {
        let t = Track::build(&TrackSpec { length: 20.0, gap: 0.0, ..spec("straight") }).unwrap();
        let seen = t.seen_from(v2(2.0, 0.3), 0.0, v2(0.4, 0.0), 0.0, 69f64.to_radians(), 0.3, 4.0, 1.0);
        assert!(seen.len() > 20, "{}", seen.len());
        assert!(seen.iter().all(|p| (p.y + 0.3).abs() < 1e-9 && p.x >= 0.7 - 1e-9 && p.x <= 4.4));
        assert!(seen.windows(2).all(|w| w[1].x > w[0].x), "nearest first");
        // Turned away: nothing.
        assert!(t.seen_from(v2(2.0, 0.0), FRAC_PI_2, v2(0.4, 0.0), 0.0, 69f64.to_radians(), 0.3, 4.0, 1.0).is_empty());
    }
}
