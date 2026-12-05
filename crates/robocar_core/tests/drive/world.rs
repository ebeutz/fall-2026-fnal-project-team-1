//! The simulated world: cones, people and parked cars on a flat plane (metres, x east, y
//! north), and the true distance between the car's outline and each of them.
//!
//! Everything is a circle: the camera reports objects, not surfaces. A post (or a piece of
//! wall) is one the camera does not see: the car hits it, and the accelerometer finds out.
//! Posts are solid: the car stops at them. The others are not (a scenario measures how
//! close the car came, or how fast it touched).

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Kind {
    Cone,
    Person,
    /// A parked car.
    Vehicle,
    /// A post, a wall: not seen by the camera, solid.
    Post,
}

impl Kind {
    /// The class name the camera reports.
    pub fn class(self) -> &'static str {
        match self {
            Kind::Cone => "traffic cone",
            Kind::Person => "person",
            Kind::Vehicle => "car",
            Kind::Post => "post",
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Obstacle {
    pub c: (f64, f64),
    pub r: f64,
    pub kind: Kind,
    /// Present from `from` to `until` (s).
    pub from: f64,
    pub until: f64,
}

impl Obstacle {
    pub fn cone(c: (f64, f64), r: f64) -> Self {
        Obstacle { c, r, kind: Kind::Cone, from: f64::NEG_INFINITY, until: f64::INFINITY }
    }

    pub fn person(c: (f64, f64), from: f64, until: f64) -> Self {
        Obstacle { c, r: 0.25, kind: Kind::Person, from, until }
    }

    /// A parked car seen end-on: a circle as wide as the car.
    pub fn vehicle(c: (f64, f64)) -> Self {
        Obstacle { c, r: 0.9, kind: Kind::Vehicle, from: f64::NEG_INFINITY, until: f64::INFINITY }
    }

    /// A post (or a short piece of wall) the camera does not see.
    pub fn post(c: (f64, f64), r: f64) -> Self {
        Obstacle { c, r, kind: Kind::Post, from: f64::NEG_INFINITY, until: f64::INFINITY }
    }

    pub fn active(&self, t: f64) -> bool {
        t >= self.from && t < self.until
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
    pub fn to_car(self, p: (f64, f64)) -> (f64, f64) {
        let (dx, dy) = (p.0 - self.x, p.1 - self.y);
        let (c, s) = (self.yaw.cos(), self.yaw.sin());
        (dx * c + dy * s, -dx * s + dy * c)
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
    /// Gap between the outline at `pose` and the obstacle, m (0 = touching or overlapping).
    pub fn gap(&self, pose: &Pose, o: &Obstacle) -> f64 {
        let p = pose.to_car(o.c);
        let ex = (p.0 - self.front_x).max(-self.rear_x - p.0).max(0.0);
        let ey = (p.1.abs() - self.half_width).max(0.0);
        (ex.hypot(ey) - o.r).max(0.0)
    }
}

#[test]
fn geometry_checks() {
    let o = Outline { half_width: 0.15, front_x: 0.45, rear_x: 0.10 };
    let pose = Pose { x: 1.0, y: 2.0, yaw: std::f64::consts::FRAC_PI_2 }; // facing north
    // A cone 1 m ahead of the bumper (north of the car).
    let cone = Obstacle::cone((1.0, 2.0 + 0.45 + 1.0 + 0.2), 0.2);
    assert!((o.gap(&pose, &cone) - 1.0).abs() < 1e-9);
    // One beside the car, touching it.
    assert_eq!(o.gap(&pose, &Obstacle::cone((0.7, 2.2), 0.2)), 0.0);
    let (cx, cy) = pose.to_car((1.0, 3.0));
    assert!((cx - 1.0).abs() < 1e-9 && cy.abs() < 1e-9);
    let (cx, cy) = pose.to_car((0.0, 2.0)); // west of a north-facing car = its left
    assert!(cx.abs() < 1e-9 && (cy - 1.0).abs() < 1e-9);
}
