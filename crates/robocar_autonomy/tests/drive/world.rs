//! The simulated world: walls, cones and people on a flat plane (metres, x east, y north),
//! ray casting for the lidar and the camera, and the true distance between the car's
//! outline and everything in it.

#[derive(Clone, Copy, Debug)]
pub enum Shape {
    Circle { c: (f64, f64), r: f64 },
    Segment { a: (f64, f64), b: (f64, f64) },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Kind {
    Wall,
    Cone,
    Person,
}

#[derive(Clone, Copy, Debug)]
pub struct Obstacle {
    pub shape: Shape,
    pub kind: Kind,
    /// Crosses the lidar's scan plane. A low cone or a curb does not: only the camera's
    /// depth sees it.
    pub tall: bool,
    /// Present from `from` to `until` (s).
    pub from: f64,
    pub until: f64,
}

impl Obstacle {
    pub fn wall(a: (f64, f64), b: (f64, f64)) -> Self {
        Obstacle { shape: Shape::Segment { a, b }, kind: Kind::Wall, tall: true, from: f64::NEG_INFINITY, until: f64::INFINITY }
    }

    pub fn cone(c: (f64, f64), r: f64) -> Self {
        Obstacle { shape: Shape::Circle { c, r }, kind: Kind::Cone, tall: true, from: f64::NEG_INFINITY, until: f64::INFINITY }
    }

    pub fn person(c: (f64, f64), from: f64, until: f64) -> Self {
        Obstacle { shape: Shape::Circle { c, r: 0.25 }, kind: Kind::Person, tall: true, from, until }
    }

    pub fn low(mut self) -> Self {
        self.tall = false;
        self
    }

    pub fn active(&self, t: f64) -> bool {
        t >= self.from && t < self.until
    }

    pub fn centre(&self) -> (f64, f64) {
        match self.shape {
            Shape::Circle { c, .. } => c,
            Shape::Segment { a, b } => ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0),
        }
    }

    pub fn radius(&self) -> f64 {
        match self.shape {
            Shape::Circle { r, .. } => r,
            Shape::Segment { .. } => 0.0,
        }
    }
}

/// Distance along the ray from `o` in direction `angle` to the shape, if it hits.
pub fn ray_hit(o: (f64, f64), angle: f64, s: &Shape) -> Option<f64> {
    let (dx, dy) = (angle.cos(), angle.sin());
    match *s {
        Shape::Circle { c, r } => {
            let (fx, fy) = (o.0 - c.0, o.1 - c.1);
            let b = fx * dx + fy * dy;
            let q = fx * fx + fy * fy - r * r;
            let disc = b * b - q;
            if disc < 0.0 {
                return None;
            }
            let t = -b - disc.sqrt();
            // Inside the circle: the sensor is touching it.
            if t >= 0.0 {
                Some(t)
            } else if -b + disc.sqrt() >= 0.0 {
                Some(0.0)
            } else {
                None
            }
        }
        Shape::Segment { a, b } => {
            let (ex, ey) = (b.0 - a.0, b.1 - a.1);
            let den = dx * ey - dy * ex;
            if den.abs() < 1e-12 {
                return None;
            }
            let (ax, ay) = (a.0 - o.0, a.1 - o.1);
            let t = (ax * ey - ay * ex) / den;
            let u = (ax * dy - ay * dx) / den;
            (t >= 0.0 && (0.0..=1.0).contains(&u)).then_some(t)
        }
    }
}

/// A pose in the world: position of the middle of the rear axle and heading (rad,
/// counter-clockwise from east).
#[derive(Clone, Copy, Debug, Default)]
pub struct Pose {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

impl Pose {
    /// A world point in the car frame (x forward, y left).
    pub fn to_car(&self, p: (f64, f64)) -> (f64, f64) {
        let (dx, dy) = (p.0 - self.x, p.1 - self.y);
        let (c, s) = (self.yaw.cos(), self.yaw.sin());
        (dx * c + dy * s, -dx * s + dy * c)
    }

    /// A car-frame point in the world.
    pub fn to_world(&self, p: (f64, f64)) -> (f64, f64) {
        let (c, s) = (self.yaw.cos(), self.yaw.sin());
        (self.x + p.0 * c - p.1 * s, self.y + p.0 * s + p.1 * c)
    }
}

/// The car's true outline: a box around the rear axle.
#[derive(Clone, Copy, Debug)]
pub struct Outline {
    pub half_width: f64,
    pub front_x: f64,
    pub rear_x: f64,
}

impl Outline {
    fn point_dist(&self, p: (f64, f64)) -> f64 {
        let ex = (p.0 - self.front_x).max(-self.rear_x - p.0).max(0.0);
        let ey = (p.1.abs() - self.half_width).max(0.0);
        ex.hypot(ey)
    }

    fn corners(&self) -> [(f64, f64); 4] {
        [(self.front_x, self.half_width), (self.front_x, -self.half_width), (-self.rear_x, -self.half_width), (-self.rear_x, self.half_width)]
    }

    /// Gap between the outline at `pose` and the shape, m (0 = touching or overlapping).
    pub fn gap(&self, pose: &Pose, s: &Shape) -> f64 {
        match *s {
            Shape::Circle { c, r } => (self.point_dist(pose.to_car(c)) - r).max(0.0),
            Shape::Segment { a, b } => {
                let (a, b) = (pose.to_car(a), pose.to_car(b));
                let corners = self.corners();
                // Crossing an edge of the box: touching.
                if (0..4).any(|i| segments_cross(a, b, corners[i], corners[(i + 1) % 4])) {
                    return 0.0;
                }
                let ends = self.point_dist(a).min(self.point_dist(b));
                corners.iter().map(|&c| point_segment_dist(c, a, b)).fold(ends, f64::min)
            }
        }
    }
}

pub fn point_segment_dist(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 1e-12 { (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
    (p.0 - a.0 - t * dx).hypot(p.1 - a.1 - t * dy)
}

fn segments_cross(p1: (f64, f64), p2: (f64, f64), q1: (f64, f64), q2: (f64, f64)) -> bool {
    let o = |a: (f64, f64), b: (f64, f64), c: (f64, f64)| (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0);
    let (d1, d2, d3, d4) = (o(q1, q2, p1), o(q1, q2, p2), o(p1, p2, q1), o(p1, p2, q2));
    (d1 * d2 < 0.0) && (d3 * d4 < 0.0)
}

#[test]
fn geometry_checks() {
    let o = Outline { half_width: 0.15, front_x: 0.45, rear_x: 0.10 };
    let pose = Pose { x: 1.0, y: 2.0, yaw: std::f64::consts::FRAC_PI_2 }; // facing north
    // A cone 1 m ahead of the bumper (north of the car).
    let cone = Shape::Circle { c: (1.0, 2.0 + 0.45 + 1.0 + 0.2), r: 0.2 };
    assert!((o.gap(&pose, &cone) - 1.0).abs() < 1e-9);
    // A wall across, 0.5 m ahead of the bumper.
    let wall = Shape::Segment { a: (-5.0, 2.95), b: (5.0, 2.95) };
    assert!((o.gap(&pose, &wall) - 0.5).abs() < 1e-9);
    // A wall through the car.
    let through = Shape::Segment { a: (-5.0, 2.2), b: (5.0, 2.2) };
    assert_eq!(o.gap(&pose, &through), 0.0);
    // Rays: from the car's position north to the wall, east to nothing.
    assert!((ray_hit((1.0, 2.0), std::f64::consts::FRAC_PI_2, &wall).unwrap() - 0.95).abs() < 1e-9);
    assert!(ray_hit((1.0, 2.0), 0.0, &wall).is_none());
    assert!((ray_hit((1.0, 2.0), std::f64::consts::FRAC_PI_2, &cone).unwrap() - 1.45).abs() < 1e-9);
    let (cx, cy) = pose.to_car((1.0, 3.0));
    assert!((cx - 1.0).abs() < 1e-9 && cy.abs() < 1e-9);
    let (cx, cy) = pose.to_car((0.0, 2.0)); // west of a north-facing car = its left
    assert!(cx.abs() < 1e-9 && (cy - 1.0).abs() < 1e-9);
    let w = pose.to_world((1.0, 0.5));
    assert!((w.0 - 0.5).abs() < 1e-9 && (w.1 - 3.0).abs() < 1e-9);
}
