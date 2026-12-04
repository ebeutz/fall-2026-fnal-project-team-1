//! Plane geometry for the world: vectors, ray intersections and distances between the
//! car's outline and obstacles. Units are metres and radians; angles are measured
//! counter-clockwise from +x.

use std::ops::{Add, Mul, Neg, Sub};

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Vec2 {
    pub x: f64,
    pub y: f64,
}

pub const fn v2(x: f64, y: f64) -> Vec2 {
    Vec2 { x, y }
}

impl Vec2 {
    pub fn from_angle(a: f64) -> Vec2 {
        v2(a.cos(), a.sin())
    }
    pub fn dot(self, o: Vec2) -> f64 {
        self.x * o.x + self.y * o.y
    }
    /// z component of the 3D cross product: positive when `o` is to the left of `self`.
    pub fn cross(self, o: Vec2) -> f64 {
        self.x * o.y - self.y * o.x
    }
    pub fn norm(self) -> f64 {
        self.x.hypot(self.y)
    }
    pub fn norm2(self) -> f64 {
        self.x * self.x + self.y * self.y
    }
    pub fn dist(self, o: Vec2) -> f64 {
        (self - o).norm()
    }
    /// Unit vector, or zero for the zero vector.
    pub fn unit(self) -> Vec2 {
        let n = self.norm();
        if n > 0.0 {
            self * (1.0 / n)
        } else {
            self
        }
    }
    pub fn angle(self) -> f64 {
        self.y.atan2(self.x)
    }
    /// Rotated counter-clockwise by `a`.
    pub fn rotated(self, a: f64) -> Vec2 {
        let (s, c) = a.sin_cos();
        v2(c * self.x - s * self.y, s * self.x + c * self.y)
    }
    /// Rotated by +90 degrees.
    pub fn perp(self) -> Vec2 {
        v2(-self.y, self.x)
    }
}

impl Add for Vec2 {
    type Output = Vec2;
    fn add(self, o: Vec2) -> Vec2 {
        v2(self.x + o.x, self.y + o.y)
    }
}
impl Sub for Vec2 {
    type Output = Vec2;
    fn sub(self, o: Vec2) -> Vec2 {
        v2(self.x - o.x, self.y - o.y)
    }
}
impl Mul<f64> for Vec2 {
    type Output = Vec2;
    fn mul(self, k: f64) -> Vec2 {
        v2(self.x * k, self.y * k)
    }
}
impl Neg for Vec2 {
    type Output = Vec2;
    fn neg(self) -> Vec2 {
        v2(-self.x, -self.y)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

pub const fn v3(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}

impl Vec3 {
    pub fn dot(self, o: Vec3) -> f64 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }
    pub fn norm(self) -> f64 {
        self.dot(self).sqrt()
    }
    pub fn unit(self) -> Vec3 {
        let n = self.norm();
        if n > 0.0 {
            self * (1.0 / n)
        } else {
            self
        }
    }
    pub fn xy(self) -> Vec2 {
        v2(self.x, self.y)
    }
}

impl Add for Vec3 {
    type Output = Vec3;
    fn add(self, o: Vec3) -> Vec3 {
        v3(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}
impl Sub for Vec3 {
    type Output = Vec3;
    fn sub(self, o: Vec3) -> Vec3 {
        v3(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}
impl Mul<f64> for Vec3 {
    type Output = Vec3;
    fn mul(self, k: f64) -> Vec3 {
        v3(self.x * k, self.y * k, self.z * k)
    }
}

/// Wrap an angle to (-pi, pi].
pub fn wrap_pi(a: f64) -> f64 {
    let t = std::f64::consts::TAU;
    let mut a = a % t;
    if a <= -std::f64::consts::PI {
        a += t;
    } else if a > std::f64::consts::PI {
        a -= t;
    }
    a
}

/// Distance along the ray `origin + t * dir` (`dir` need not be a unit vector; `t` is in
/// units of `dir`) to the segment `a`-`b`, if it is hit at `t >= 0`.
pub fn ray_segment(origin: Vec2, dir: Vec2, a: Vec2, b: Vec2) -> Option<f64> {
    let e = b - a;
    let denom = dir.cross(e);
    if denom.abs() < 1e-12 {
        return None; // parallel: a grazing hit along the wall is not a return
    }
    let w = a - origin;
    let t = w.cross(e) / denom;
    let s = w.cross(dir) / denom;
    (t >= 0.0 && (0.0..=1.0).contains(&s)).then_some(t)
}

/// Both intersections `(t_near, t_far)` of the line `origin + t * dir` with a circle.
/// `t_near` may be negative when the origin is inside the circle.
pub fn line_circle(origin: Vec2, dir: Vec2, center: Vec2, radius: f64) -> Option<(f64, f64)> {
    let a = dir.norm2();
    if a == 0.0 {
        return None;
    }
    let oc = origin - center;
    let b = oc.dot(dir);
    let c = oc.norm2() - radius * radius;
    let disc = b * b - a * c;
    if disc < 0.0 {
        return None;
    }
    let sq = disc.sqrt();
    Some(((-b - sq) / a, (-b + sq) / a))
}

/// Distance along a ray to the outside surface of a circle: the nearest intersection with
/// `t >= 0`. None when the ray starts inside the circle (a sensor inside an obstacle sees
/// nothing of it) or misses.
pub fn ray_circle(origin: Vec2, dir: Vec2, center: Vec2, radius: f64) -> Option<f64> {
    let (t0, _) = line_circle(origin, dir, center, radius)?;
    (t0 >= 0.0).then_some(t0)
}

/// Nearest point to `p` on the segment `a`-`b`.
pub fn closest_on_segment(p: Vec2, a: Vec2, b: Vec2) -> Vec2 {
    let e = b - a;
    let l2 = e.norm2();
    if l2 == 0.0 {
        return a;
    }
    let s = ((p - a).dot(e) / l2).clamp(0.0, 1.0);
    a + e * s
}

pub fn point_segment_distance(p: Vec2, a: Vec2, b: Vec2) -> f64 {
    p.dist(closest_on_segment(p, a, b))
}

/// Do the segments `a`-`b` and `c`-`d` cross or touch?
pub fn segments_intersect(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool {
    let d1 = (b - a).cross(c - a);
    let d2 = (b - a).cross(d - a);
    let d3 = (d - c).cross(a - c);
    let d4 = (d - c).cross(b - c);
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0)) {
        return true;
    }
    let on = |p: Vec2, q: Vec2, r: Vec2, cr: f64| cr == 0.0 && point_segment_distance(r, p, q) < 1e-12;
    on(a, b, c, d1) || on(a, b, d, d2) || on(c, d, a, d3) || on(c, d, b, d4)
}

pub fn segment_segment_distance(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> f64 {
    if segments_intersect(a, b, c, d) {
        return 0.0;
    }
    point_segment_distance(a, c, d)
        .min(point_segment_distance(b, c, d))
        .min(point_segment_distance(c, a, b))
        .min(point_segment_distance(d, a, b))
}

/// A convex polygon with its corners in counter-clockwise order (the car's outline, a box).
#[derive(Debug, Clone, PartialEq)]
pub struct Polygon {
    pub pts: Vec<Vec2>,
}

impl Polygon {
    /// A rectangle centred on `center`, `length` along its own x axis and `width` along
    /// its y axis, turned by `yaw`.
    pub fn rect(center: Vec2, length: f64, width: f64, yaw: f64) -> Polygon {
        let (hl, hw) = (length / 2.0, width / 2.0);
        let pts = [v2(-hl, -hw), v2(hl, -hw), v2(hl, hw), v2(-hl, hw)].iter().map(|p| center + p.rotated(yaw)).collect();
        Polygon { pts }
    }

    pub fn edges(&self) -> impl Iterator<Item = (Vec2, Vec2)> + '_ {
        let n = self.pts.len();
        (0..n).map(move |i| (self.pts[i], self.pts[(i + 1) % n]))
    }

    pub fn contains(&self, p: Vec2) -> bool {
        self.edges().all(|(a, b)| (b - a).cross(p - a) >= 0.0)
    }

    /// Distance from the polygon (0 inside it) to a point.
    pub fn distance_to_point(&self, p: Vec2) -> f64 {
        if self.contains(p) {
            return 0.0;
        }
        self.edges().map(|(a, b)| point_segment_distance(p, a, b)).fold(f64::INFINITY, f64::min)
    }

    /// Distance to a disc; 0 when they overlap.
    pub fn distance_to_circle(&self, center: Vec2, radius: f64) -> f64 {
        (self.distance_to_point(center) - radius).max(0.0)
    }

    /// Distance to a segment; 0 when they touch or the segment is inside.
    pub fn distance_to_segment(&self, a: Vec2, b: Vec2) -> f64 {
        if self.contains(a) || self.contains(b) {
            return 0.0;
        }
        self.edges().map(|(p, q)| segment_segment_distance(p, q, a, b)).fold(f64::INFINITY, f64::min)
    }

    /// Distance to another convex polygon; 0 when they overlap.
    pub fn distance_to_polygon(&self, o: &Polygon) -> f64 {
        if o.pts.iter().any(|&p| self.contains(p)) || self.pts.iter().any(|&p| o.contains(p)) {
            return 0.0;
        }
        o.edges().map(|(a, b)| self.distance_to_segment(a, b)).fold(f64::INFINITY, f64::min)
    }

    /// Nearest hit of a ray on the polygon's outline, from outside.
    pub fn ray_hit(&self, origin: Vec2, dir: Vec2) -> Option<f64> {
        if self.contains(origin) {
            return None;
        }
        self.edges().filter_map(|(a, b)| ray_segment(origin, dir, a, b)).fold(None, |m, t| Some(m.map_or(t, |v: f64| v.min(t))))
    }

    /// The parameter range `(t_in, t_out)` over which the line `origin + t * dir` is inside
    /// the polygon (Cyrus-Beck clipping).
    pub fn line_span(&self, origin: Vec2, dir: Vec2) -> Option<(f64, f64)> {
        let (mut t0, mut t1) = (f64::NEG_INFINITY, f64::INFINITY);
        for (a, b) in self.edges() {
            let n = (b - a).perp(); // inward normal for a counter-clockwise polygon
            let denom = n.dot(dir);
            let num = n.dot(a - origin);
            if denom.abs() < 1e-12 {
                if num > 0.0 {
                    return None; // parallel and outside this edge
                }
                continue;
            }
            let t = num / denom;
            if denom > 0.0 {
                t0 = t0.max(t);
            } else {
                t1 = t1.min(t);
            }
        }
        (t0 <= t1).then_some((t0, t1))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    #[test]
    fn vectors() {
        let a = v2(3.0, 4.0);
        assert!(close(a.norm(), 5.0));
        assert!(close(a.unit().norm(), 1.0));
        let r = v2(1.0, 0.0).rotated(FRAC_PI_2);
        assert!(close(r.x, 0.0) && close(r.y, 1.0));
        assert!(v2(1.0, 0.0).cross(v2(0.0, 1.0)) > 0.0, "y is to the left of x");
        assert!(close(wrap_pi(3.0 * PI), PI));
        assert!(close(wrap_pi(-PI), PI));
        assert!(close(wrap_pi(-0.5), -0.5));
    }

    #[test]
    fn rays_hit_segments() {
        let o = v2(0.0, 0.0);
        // A wall across x = 2.
        assert!(close(ray_segment(o, v2(1.0, 0.0), v2(2.0, -1.0), v2(2.0, 1.0)).unwrap(), 2.0));
        // Behind the origin: no hit.
        assert!(ray_segment(o, v2(-1.0, 0.0), v2(2.0, -1.0), v2(2.0, 1.0)).is_none());
        // Past the end of the wall.
        assert!(ray_segment(o, v2(2.0, 1.0), v2(2.0, -1.0), v2(2.0, 1.0)).is_some());
        assert!(ray_segment(o, v2(2.0, 1.01), v2(2.0, -1.0), v2(2.0, 1.0)).is_none());
        // 45 degrees: the distance is along the ray.
        let t = ray_segment(o, Vec2::from_angle(PI / 4.0), v2(2.0, -5.0), v2(2.0, 5.0)).unwrap();
        assert!(close(t, 2.0 * 2f64.sqrt()));
        // Parallel.
        assert!(ray_segment(o, v2(0.0, 1.0), v2(2.0, -1.0), v2(2.0, 1.0)).is_none());
    }

    #[test]
    fn rays_hit_circles() {
        let o = v2(0.0, 0.0);
        assert!(close(ray_circle(o, v2(1.0, 0.0), v2(3.0, 0.0), 0.5).unwrap(), 2.5));
        assert!(ray_circle(o, v2(-1.0, 0.0), v2(3.0, 0.0), 0.5).is_none());
        assert!(ray_circle(o, v2(1.0, 0.0), v2(3.0, 0.6), 0.5).is_none());
        // Tangent-ish: just inside the edge.
        assert!(ray_circle(o, v2(1.0, 0.0), v2(3.0, 0.499), 0.5).is_some());
        // From inside the circle: nothing.
        assert!(ray_circle(o, v2(1.0, 0.0), v2(0.1, 0.0), 0.5).is_none());
        let (t0, t1) = line_circle(o, v2(1.0, 0.0), v2(0.1, 0.0), 0.5).unwrap();
        assert!(close(t0, -0.4) && close(t1, 0.6));
    }

    #[test]
    fn distances() {
        assert!(close(point_segment_distance(v2(0.0, 1.0), v2(-1.0, 0.0), v2(1.0, 0.0)), 1.0));
        assert!(close(point_segment_distance(v2(3.0, 0.0), v2(-1.0, 0.0), v2(1.0, 0.0)), 2.0));
        assert!(segments_intersect(v2(-1.0, 0.0), v2(1.0, 0.0), v2(0.0, -1.0), v2(0.0, 1.0)));
        assert!(!segments_intersect(v2(-1.0, 0.0), v2(1.0, 0.0), v2(2.0, -1.0), v2(2.0, 1.0)));
        assert!(close(segment_segment_distance(v2(-1.0, 0.0), v2(1.0, 0.0), v2(2.0, -1.0), v2(2.0, 1.0)), 1.0));
        assert!(close(segment_segment_distance(v2(-1.0, 0.0), v2(1.0, 0.0), v2(0.0, -1.0), v2(0.0, 1.0)), 0.0));
    }

    #[test]
    fn polygons() {
        // A car-like box: 0.55 long, 0.30 wide, centred 0.175 ahead of the origin, heading +y.
        let p = Polygon::rect(v2(0.0, 0.175), 0.55, 0.30, FRAC_PI_2);
        assert!(p.contains(v2(0.0, 0.0)));
        assert!(p.contains(v2(0.14, 0.44)));
        assert!(!p.contains(v2(0.16, 0.0)));
        assert!(close(p.distance_to_point(v2(0.0, 1.45)), 1.0));
        assert!(close(p.distance_to_circle(v2(0.0, 1.45), 0.25), 0.75));
        assert!(close(p.distance_to_circle(v2(0.0, 0.5), 0.25), 0.0));
        assert!(close(p.distance_to_segment(v2(-5.0, 2.45), v2(5.0, 2.45)), 2.0));
        assert!(close(p.distance_to_segment(v2(-5.0, 0.2), v2(5.0, 0.2)), 0.0), "wall through the car");
        assert!(close(p.distance_to_segment(v2(-0.05, 0.1), v2(0.05, 0.1)), 0.0), "segment inside the car");
        let q = Polygon::rect(v2(1.15, 0.0), 2.0, 1.0, 0.0);
        assert!(close(p.distance_to_polygon(&q), 0.0));
        let q = Polygon::rect(v2(2.15, 0.0), 2.0, 1.0, 0.0);
        assert!(close(p.distance_to_polygon(&q), 1.0));
        // Ray from the left hits the box's left side.
        assert!(close(q.ray_hit(v2(0.0, 0.0), v2(1.0, 0.0)).unwrap(), 1.15));
        assert!(q.ray_hit(v2(2.0, 0.0), v2(1.0, 0.0)).is_none(), "from inside");
        let (t0, t1) = q.line_span(v2(0.0, 0.0), v2(1.0, 0.0)).unwrap();
        assert!(close(t0, 1.15) && close(t1, 3.15));
        assert!(q.line_span(v2(0.0, 2.0), v2(1.0, 0.0)).is_none());
    }
}
