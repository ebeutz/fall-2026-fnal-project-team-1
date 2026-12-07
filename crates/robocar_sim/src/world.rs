//! The simulated world: a flat ground plane in metres (x east, y north, z up) carrying
//! walls, round and box-shaped obstacles with a height range, people that follow a
//! scripted timeline, and drop-offs (regions where the ground is lower).
//!
//! Every object has a height range, because the sensors differ in what they can see: the
//! LD06 scans one plane at its mounting height, so [`World::cast_planar`] only returns an
//! object where that plane cuts it (a curb below the plane or an overhang above it is
//! invisible), while the camera sees the whole volume ([`World::cast_ray`]).

use crate::geom::{line_circle, ray_segment, v2, v3, Polygon, Vec2, Vec3};
use crate::track::Track;

pub type Color = [u8; 3];

/// Traffic-cone orange ("safety orange").
pub const CONE_ORANGE: Color = [255, 103, 0];
pub const CONCRETE: Color = [172, 168, 160];
pub const ASPHALT: Color = [98, 98, 102];

/// A vertical wall between two points.
#[derive(Debug, Clone, PartialEq)]
pub struct Wall {
    pub name: String,
    pub a: Vec2,
    pub b: Vec2,
    pub z_min: f64,
    pub z_max: f64,
    pub color: Color,
    /// False for a blank surface (a painted wall, glass): stereo depth finds nothing on it.
    pub textured: bool,
    /// Diffuse reflectivity for the lidar, 0..1.
    pub reflectivity: f64,
}

/// The horizontal outline of an obstacle.
#[derive(Debug, Clone, PartialEq)]
pub enum Shape {
    /// Round, `radius` at `z_min` tapering linearly to `top_radius` at `z_max` (a cone;
    /// equal radii make a cylinder).
    Round { radius: f64, top_radius: f64 },
    /// A box `length` (along its own x) by `width`, turned by `yaw`.
    Box { length: f64, width: f64, yaw: f64 },
}

#[derive(Debug, Clone, PartialEq)]
pub struct Obstacle {
    pub name: String,
    /// What it stands for: "cone", "curb", "box", "overhang", "pole", ... (for the logs).
    pub kind: String,
    pub center: Vec2,
    pub shape: Shape,
    pub z_min: f64,
    pub z_max: f64,
    pub color: Color,
    pub textured: bool,
    pub reflectivity: f64,
}

impl Obstacle {
    /// A traffic cone: orange, 0.30 m tall, 0.15 m across at the base.
    pub fn cone(name: &str, center: Vec2) -> Obstacle {
        Obstacle {
            name: name.into(),
            kind: "cone".into(),
            center,
            shape: Shape::Round { radius: 0.075, top_radius: 0.015 },
            z_min: 0.0,
            z_max: 0.30,
            color: CONE_ORANGE,
            textured: true,
            reflectivity: 0.6,
        }
    }

    pub fn cylinder(name: &str, kind: &str, center: Vec2, radius: f64, z_min: f64, z_max: f64, color: Color) -> Obstacle {
        Obstacle {
            name: name.into(),
            kind: kind.into(),
            center,
            shape: Shape::Round { radius, top_radius: radius },
            z_min,
            z_max,
            color,
            textured: true,
            reflectivity: 0.7,
        }
    }

    /// A box, e.g. a curb (`z_min` 0, `z_max` 0.10) or an overhang (`z_min` above the car).
    #[allow(clippy::too_many_arguments)]
    pub fn boxed(name: &str, kind: &str, center: Vec2, length: f64, width: f64, yaw: f64, z_min: f64, z_max: f64, color: Color) -> Obstacle {
        Obstacle {
            name: name.into(),
            kind: kind.into(),
            center,
            shape: Shape::Box { length, width, yaw },
            z_min,
            z_max,
            color,
            textured: true,
            reflectivity: 0.7,
        }
    }

    /// Radius of a round obstacle at height `z` (None outside its height range or for boxes).
    pub fn radius_at(&self, z: f64) -> Option<f64> {
        let Shape::Round { radius, top_radius } = self.shape else { return None };
        if z < self.z_min || z > self.z_max {
            return None;
        }
        let h = self.z_max - self.z_min;
        let f = if h > 0.0 { (z - self.z_min) / h } else { 0.0 };
        Some(radius + (top_radius - radius) * f)
    }

    /// The widest horizontal extent, for collisions.
    pub fn max_radius(&self) -> f64 {
        match self.shape {
            Shape::Round { radius, top_radius } => radius.max(top_radius),
            Shape::Box { length, width, .. } => length.hypot(width) / 2.0,
        }
    }

    pub fn polygon(&self) -> Option<Polygon> {
        match self.shape {
            Shape::Box { length, width, yaw } => Some(Polygon::rect(self.center, length, width, yaw)),
            Shape::Round { .. } => None,
        }
    }
}

/// A point on a person's scripted path.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Keyframe {
    pub t: f64,
    pub pos: Vec2,
}

/// A person: a cylinder that appears at the first keyframe, walks in straight lines
/// between keyframes, and leaves after the last one (unless `stays`).
#[derive(Debug, Clone, PartialEq)]
pub struct Person {
    pub name: String,
    pub radius: f64,
    pub height: f64,
    pub path: Vec<Keyframe>,
    /// Remain at the last keyframe's position instead of leaving.
    pub stays: bool,
    pub shirt: Color,
}

impl Person {
    pub fn new(name: &str, path: Vec<Keyframe>, stays: bool) -> Person {
        Person { name: name.into(), radius: 0.25, height: 1.7, path, stays, shirt: [40, 80, 170] }
    }

    /// Where the person is at time `t`, or None while they are not in the world.
    pub fn position(&self, t: f64) -> Option<Vec2> {
        let (first, last) = (self.path.first()?, self.path.last()?);
        if t < first.t {
            return None;
        }
        if t >= last.t {
            return (self.stays || t == last.t).then_some(last.pos);
        }
        let i = self.path.iter().rposition(|k| k.t <= t)?;
        let (a, b) = (self.path[i], self.path[i + 1]);
        let f = if b.t > a.t { (t - a.t) / (b.t - a.t) } else { 1.0 };
        Some(a.pos + (b.pos - a.pos) * f)
    }
}

/// A region where the ground is `depth` metres lower: a step down, a ditch, a loading dock.
#[derive(Debug, Clone, PartialEq)]
pub struct DropOff {
    pub name: String,
    pub region: Polygon,
    pub depth: f64,
}

/// What a ray hit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Target {
    Ground,
    /// The lower ground inside a drop-off, or its side.
    Drop(usize),
    Wall(usize),
    Obstacle(usize),
    Person(usize),
}

/// A return of the planar (lidar) ray cast.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlanarHit {
    pub dist: f64,
    pub target: Target,
    pub reflectivity: f64,
    /// Cosine of the angle between the beam and the surface normal (1 = head on).
    pub incidence: f64,
}

/// A hit of the 3D (camera) ray cast.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hit {
    /// Distance along the ray, in units of the ray direction's length.
    pub t: f64,
    pub point: Vec3,
    pub normal: Vec3,
    pub target: Target,
    pub color: Color,
    pub textured: bool,
}

/// Something painted flat on the floor that is not the line: a yellowish floor tile, a
/// parking stripe, a puddle of other paint. A rectangle.
#[derive(Debug, Clone, PartialEq)]
pub struct Patch {
    pub name: String,
    pub region: Polygon,
    pub color: Color,
}

/// The light at one moment, as it reaches the image after the camera's auto exposure and
/// white balance (`robocar-oakd` leaves both automatic): `level` scales the brightness
/// (1 = daylight; the exposure brings a dark scene up only so far), `tint` is the colour
/// the white balance leaves (sodium street light stays orange), `noise` is the sensor
/// noise in grey levels (more at night, when the gain is up).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Light {
    pub t: f64,
    pub level: f64,
    pub tint: [f64; 3],
    pub noise: f64,
}

impl Light {
    pub const DAY: Light = Light { t: 0.0, level: 1.0, tint: [1.0, 1.0, 1.0], noise: 1.5 };
}

/// A part of the floor in shadow (`gain` < 1) or in glare (sunlight mirrored by the
/// floor: `add` washes the colours out towards white).
#[derive(Debug, Clone, PartialEq)]
pub struct LightPatch {
    pub region: Polygon,
    pub gain: f64,
    pub add: f64,
    /// Scenario times between which it is there.
    pub from: f64,
    pub until: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct World {
    pub walls: Vec<Wall>,
    pub obstacles: Vec<Obstacle>,
    pub persons: Vec<Person>,
    pub drops: Vec<DropOff>,
    pub ground_color: Color,
    /// False for a featureless floor (polished concrete indoors): stereo finds no depth on it.
    pub ground_textured: bool,
    /// The painted centre line.
    pub track: Option<Track>,
    pub patches: Vec<Patch>,
    /// The light over time (keyframes, linear in between; empty: daylight).
    pub light: Vec<Light>,
    pub light_patches: Vec<LightPatch>,
}

impl Default for World {
    fn default() -> Self {
        World {
            walls: Vec::new(),
            obstacles: Vec::new(),
            persons: Vec::new(),
            drops: Vec::new(),
            ground_color: ASPHALT,
            ground_textured: true,
            track: None,
            patches: Vec::new(),
            light: Vec::new(),
            light_patches: Vec::new(),
        }
    }
}

/// The smallest positive root of `a t^2 + 2 b t + c = 0` pairs, as `(t_near, t_far)`.
fn quadratic(a: f64, b: f64, c: f64) -> Option<(f64, f64)> {
    if a.abs() < 1e-12 {
        return None;
    }
    let disc = b * b - a * c;
    if disc < 0.0 {
        return None;
    }
    let sq = disc.sqrt();
    let (t0, t1) = ((-b - sq) / a, (-b + sq) / a);
    Some(if t0 <= t1 { (t0, t1) } else { (t1, t0) })
}

impl World {
    /// The colour of the floor at a point: the line's paint, a patch, or the ground.
    pub fn floor_color(&self, p: Vec2) -> Color {
        if let Some(track) = &self.track {
            if track.paint_at(p) {
                return track.color;
            }
        }
        self.patches.iter().rev().find(|s| s.region.contains(p)).map_or(self.ground_color, |s| s.color)
    }

    /// The light at scenario time `t`.
    pub fn light_at(&self, t: f64) -> Light {
        let keys = &self.light;
        let Some(first) = keys.first() else { return Light { t, ..Light::DAY } };
        if t <= first.t {
            return Light { t, ..*first };
        }
        let i = keys.iter().rposition(|k| k.t <= t).unwrap_or(0);
        let Some(b) = keys.get(i + 1) else { return Light { t, ..keys[i] } };
        let a = keys[i];
        let f = if b.t > a.t { (t - a.t) / (b.t - a.t) } else { 1.0 };
        let mix = |x: f64, y: f64| x + (y - x) * f;
        Light { t, level: mix(a.level, b.level), tint: [0, 1, 2].map(|c| mix(a.tint[c], b.tint[c])), noise: mix(a.noise, b.noise) }
    }

    /// Shadow or glare on the floor at `p` at time `t`: (gain, add).
    pub fn floor_light(&self, p: Vec2, t: f64) -> (f64, f64) {
        self.light_patches.iter().filter(|l| t >= l.from && t < l.until && l.region.contains(p)).fold((1.0, 0.0), |(g, a), l| (g * l.gain, a + l.add))
    }

    /// Ground height at a point: 0, or minus the depth of the drop-off it is in.
    pub fn ground_height(&self, p: Vec2) -> f64 {
        self.drops.iter().filter(|d| d.region.contains(p)).map(|d| -d.depth).fold(0.0, f64::min)
    }

    pub fn drop_at(&self, p: Vec2) -> Option<usize> {
        self.drops.iter().position(|d| d.region.contains(p))
    }

    /// What a lidar beam returns. The beam starts at `origin` at height `z0`, travels along
    /// the unit vector `dir`, and rises `slope` metres per metre (0 for a level lidar; the
    /// LD06's beam may be pitched by up to 2 degrees). Only objects whose height range
    /// contains the beam where it meets them are hit. `t` is the time (people move).
    pub fn cast_planar(&self, origin: Vec2, dir: Vec2, z0: f64, slope: f64, t: f64, max_range: f64) -> Option<PlanarHit> {
        let mut best: Option<PlanarHit> = None;
        let mut consider = |dist: f64, target: Target, reflectivity: f64, incidence: f64, z_min: f64, z_max: f64| {
            if dist < 0.0 || dist > max_range {
                return;
            }
            let z = z0 + slope * dist;
            if z < z_min || z > z_max {
                return;
            }
            if best.is_none_or(|b| dist < b.dist) {
                best = Some(PlanarHit { dist, target, reflectivity, incidence: incidence.abs().clamp(0.0, 1.0) });
            }
        };

        for (i, w) in self.walls.iter().enumerate() {
            if let Some(d) = ray_segment(origin, dir, w.a, w.b) {
                let n = (w.b - w.a).unit().perp();
                consider(d, Target::Wall(i), w.reflectivity, n.dot(dir), w.z_min, w.z_max);
            }
        }
        for (i, o) in self.obstacles.iter().enumerate() {
            match o.shape {
                Shape::Round { .. } => {
                    // The radius depends on the height the beam has when it arrives.
                    let d_center = (o.center - origin).dot(dir).max(0.0);
                    let Some(r) = o.radius_at(z0 + slope * d_center) else { continue };
                    if let Some((t0, _)) = line_circle(origin, dir, o.center, r) {
                        if t0 >= 0.0 {
                            let n = (origin + dir * t0 - o.center).unit();
                            consider(t0, Target::Obstacle(i), o.reflectivity, n.dot(dir), o.z_min, o.z_max);
                        }
                    }
                }
                Shape::Box { .. } => {
                    let poly = o.polygon().unwrap();
                    if poly.contains(origin) {
                        continue;
                    }
                    for (a, b) in poly.edges() {
                        if let Some(d) = ray_segment(origin, dir, a, b) {
                            let n = (b - a).unit().perp();
                            consider(d, Target::Obstacle(i), o.reflectivity, n.dot(dir), o.z_min, o.z_max);
                        }
                    }
                }
            }
        }
        for (i, p) in self.persons.iter().enumerate() {
            let Some(pos) = p.position(t) else { continue };
            if let Some((t0, _)) = line_circle(origin, dir, pos, p.radius) {
                if t0 >= 0.0 {
                    let n = (origin + dir * t0 - pos).unit();
                    // Clothing reflects less than a wall.
                    consider(t0, Target::Person(i), 0.4, n.dot(dir), 0.0, p.height);
                }
            }
        }
        // A beam pitched down reaches the ground.
        if slope < 0.0 {
            let d = z0 / -slope;
            consider(d, Target::Ground, 0.3, slope.atan().sin(), f64::NEG_INFINITY, f64::INFINITY);
        }
        best
    }

    /// What a camera ray sees: the nearest surface along `origin + t * dir`, `t > 0`.
    /// None is the sky.
    pub fn cast_ray(&self, origin: Vec3, dir: Vec3, t_now: f64) -> Option<Hit> {
        let mut best = self.ground_hit(origin, dir);
        let mut take = |h: Option<Hit>| {
            if let Some(h) = h {
                if best.is_none_or(|b| h.t < b.t) {
                    best = Some(h);
                }
            }
        };
        for i in 0..self.walls.len() {
            take(self.wall_hit(i, origin, dir));
        }
        for i in 0..self.obstacles.len() {
            take(self.obstacle_hit(i, origin, dir));
        }
        for i in 0..self.persons.len() {
            take(self.person_hit(i, origin, dir, t_now));
        }
        best
    }

    /// The ground plane, the lower ground inside drop-offs, and their side walls.
    pub fn ground_hit(&self, origin: Vec3, dir: Vec3) -> Option<Hit> {
        if dir.z >= -1e-12 {
            return None;
        }
        let t0 = -origin.z / dir.z;
        if t0 <= 0.0 {
            return None;
        }
        let p0 = origin + dir * t0;
        let ground = Hit { t: t0, point: p0, normal: v3(0.0, 0.0, 1.0), target: Target::Ground, color: self.floor_color(p0.xy()), textured: self.ground_textured };
        let Some(di) = self.drop_at(p0.xy()) else { return Some(ground) };
        let d = &self.drops[di];
        // The ray goes on below ground level until it meets the lower floor or leaves the
        // region through one of its sides.
        let t_floor = (-d.depth - origin.z) / dir.z;
        let t_exit = d.region.line_span(origin.xy(), dir.xy()).map(|(_, out)| out).unwrap_or(f64::INFINITY);
        // Darker down there: it is in shadow.
        let shade = |c: Color| [(c[0] as f64 * 0.6) as u8, (c[1] as f64 * 0.6) as u8, (c[2] as f64 * 0.6) as u8];
        if t_exit < t_floor {
            let p = origin + dir * t_exit;
            let h = dir.xy().unit();
            Some(Hit { t: t_exit, point: p, normal: v3(-h.x, -h.y, 0.0), target: Target::Drop(di), color: shade(self.ground_color), textured: true })
        } else {
            Some(Hit { t: t_floor, point: origin + dir * t_floor, normal: v3(0.0, 0.0, 1.0), target: Target::Drop(di), color: shade(self.ground_color), textured: self.ground_textured })
        }
    }

    pub fn wall_hit(&self, i: usize, origin: Vec3, dir: Vec3) -> Option<Hit> {
        let w = &self.walls[i];
        let t = ray_segment(origin.xy(), dir.xy(), w.a, w.b)?;
        if t <= 0.0 {
            return None;
        }
        let p = origin + dir * t;
        if p.z < w.z_min || p.z > w.z_max {
            return None;
        }
        let mut n = (w.b - w.a).unit().perp();
        if n.dot(dir.xy()) > 0.0 {
            n = -n;
        }
        Some(Hit { t, point: p, normal: v3(n.x, n.y, 0.0), target: Target::Wall(i), color: w.color, textured: w.textured })
    }

    pub fn obstacle_hit(&self, i: usize, origin: Vec3, dir: Vec3) -> Option<Hit> {
        let o = &self.obstacles[i];
        let hit = |t: f64, normal: Vec3| Hit { t, point: origin + dir * t, normal, target: Target::Obstacle(i), color: o.color, textured: o.textured };
        // The flat top (seen from above) or underside (seen from below).
        let cap = |z: f64, up: f64, inside: &dyn Fn(Vec2) -> bool| -> Option<Hit> {
            if dir.z.abs() < 1e-12 {
                return None;
            }
            let t = (z - origin.z) / dir.z;
            // Only the face that looks towards the ray.
            if t <= 0.0 || dir.z * up >= 0.0 {
                return None;
            }
            inside((origin + dir * t).xy()).then(|| hit(t, v3(0.0, 0.0, up)))
        };
        let nearest = |a: Option<Hit>, b: Option<Hit>| match (a, b) {
            (Some(x), Some(y)) => Some(if x.t <= y.t { x } else { y }),
            (x, y) => x.or(y),
        };
        match o.shape {
            Shape::Round { radius, top_radius } => {
                let h = (o.z_max - o.z_min).max(1e-9);
                let k = (top_radius - radius) / h;
                // |P_xy - C|^2 = (radius + k (P_z - z_min))^2 with P = origin + t dir.
                let (ox, oy) = (origin.x - o.center.x, origin.y - o.center.y);
                let r0 = radius + k * (origin.z - o.z_min);
                let a = dir.x * dir.x + dir.y * dir.y - k * k * dir.z * dir.z;
                let b = ox * dir.x + oy * dir.y - r0 * k * dir.z;
                let c = ox * ox + oy * oy - r0 * r0;
                let side = quadratic(a, b, c).and_then(|(t0, t1)| {
                    [t0, t1].into_iter().find(|&t| {
                        let z = origin.z + t * dir.z;
                        // The mirror half of the double cone is not part of the obstacle.
                        t > 0.0 && z >= o.z_min && z <= o.z_max && radius + k * (z - o.z_min) >= 0.0
                    })
                });
                let side = side.map(|t| {
                    let p = origin + dir * t;
                    let radial = (p.xy() - o.center).unit();
                    hit(t, v3(radial.x, radial.y, -k).unit())
                });
                let top = cap(o.z_max, 1.0, &|p| p.dist(o.center) <= top_radius);
                let bottom = if o.z_min > 0.0 { cap(o.z_min, -1.0, &|p| p.dist(o.center) <= radius) } else { None };
                nearest(nearest(side, top), bottom)
            }
            Shape::Box { .. } => {
                let poly = o.polygon().unwrap();
                let mut side = None;
                if !poly.contains(origin.xy()) {
                    for (a, b) in poly.edges() {
                        if let Some(t) = ray_segment(origin.xy(), dir.xy(), a, b) {
                            let z = origin.z + t * dir.z;
                            if t > 0.0 && z >= o.z_min && z <= o.z_max {
                                let n = -(b - a).unit().perp(); // outward
                                side = nearest(side, Some(hit(t, v3(n.x, n.y, 0.0))));
                            }
                        }
                    }
                }
                let top = cap(o.z_max, 1.0, &|p| poly.contains(p));
                let bottom = if o.z_min > 0.0 { cap(o.z_min, -1.0, &|p| poly.contains(p)) } else { None };
                nearest(nearest(side, top), bottom)
            }
        }
    }

    /// A person drawn as a body (a cylinder to the shoulders: trousers below the hips, a
    /// shirt above) and a head (a sphere).
    pub fn person_hit(&self, i: usize, origin: Vec3, dir: Vec3, t_now: f64) -> Option<Hit> {
        let p = &self.persons[i];
        let pos = p.position(t_now)?;
        let shoulder = p.height * 0.85;
        let body_r = p.radius * 0.8;
        let mut best: Option<Hit> = None;
        if let Some((t0, _)) = line_circle(origin.xy(), dir.xy(), pos, body_r) {
            let z = origin.z + t0 * dir.z;
            if t0 > 0.0 && (0.0..=shoulder).contains(&z) {
                let pt = origin + dir * t0;
                let n = (pt.xy() - pos).unit();
                let color = if z < p.height * 0.5 { [45, 45, 60] } else { p.shirt };
                best = Some(Hit { t: t0, point: pt, normal: v3(n.x, n.y, 0.0), target: Target::Person(i), color, textured: true });
            }
        }
        // Shoulders: the top of the body cylinder.
        if dir.z < -1e-12 && origin.z > shoulder {
            let t = (shoulder - origin.z) / dir.z;
            let pt = origin + dir * t;
            if t > 0.0 && pt.xy().dist(pos) <= body_r && best.is_none_or(|b| t < b.t) {
                best = Some(Hit { t, point: pt, normal: v3(0.0, 0.0, 1.0), target: Target::Person(i), color: p.shirt, textured: true });
            }
        }
        // Head.
        let head_r = p.height * 0.075;
        let c = v3(pos.x, pos.y, p.height - head_r);
        let oc = origin - c;
        if let Some((t0, _)) = quadratic(dir.dot(dir), oc.dot(dir), oc.dot(oc) - head_r * head_r) {
            if t0 > 0.0 && best.is_none_or(|b| t0 < b.t) {
                let pt = origin + dir * t0;
                best = Some(Hit { t: t0, point: pt, normal: (pt - c).unit(), target: Target::Person(i), color: [224, 172, 140], textured: true });
            }
        }
        best
    }

    /// Axis-aligned bounds `(min, max)` of everything a camera could see of obstacle `i`.
    pub fn obstacle_bounds(&self, i: usize) -> (Vec3, Vec3) {
        let o = &self.obstacles[i];
        let r = o.max_radius();
        (v3(o.center.x - r, o.center.y - r, o.z_min), v3(o.center.x + r, o.center.y + r, o.z_max))
    }

    pub fn wall_bounds(&self, i: usize) -> (Vec3, Vec3) {
        let w = &self.walls[i];
        (v3(w.a.x.min(w.b.x), w.a.y.min(w.b.y), w.z_min), v3(w.a.x.max(w.b.x), w.a.y.max(w.b.y), w.z_max))
    }

    pub fn person_bounds(&self, i: usize, t: f64) -> Option<(Vec3, Vec3)> {
        let p = &self.persons[i];
        let c = p.position(t)?;
        Some((v3(c.x - p.radius, c.y - p.radius, 0.0), v3(c.x + p.radius, c.y + p.radius, p.height)))
    }

    /// Name of a target, for logs and reports.
    pub fn describe(&self, target: Target) -> String {
        match target {
            Target::Ground => "ground".into(),
            Target::Drop(i) => format!("drop-off '{}'", self.drops[i].name),
            Target::Wall(i) => format!("wall '{}'", self.walls[i].name),
            Target::Obstacle(i) => format!("{} '{}'", self.obstacles[i].kind, self.obstacles[i].name),
            Target::Person(i) => format!("person '{}'", self.persons[i].name),
        }
    }
}

/// A plain wall, 2.5 m high, concrete with visible texture.
pub fn wall(name: &str, a: Vec2, b: Vec2) -> Wall {
    Wall { name: name.into(), a, b, z_min: 0.0, z_max: 2.5, color: CONCRETE, textured: true, reflectivity: 0.7 }
}

/// A rectangular drop-off between two corners.
pub fn drop_off(name: &str, min: Vec2, max: Vec2, depth: f64) -> DropOff {
    let center = (min + max) * 0.5;
    DropOff { name: name.into(), region: Polygon::rect(center, (max.x - min.x).abs(), (max.y - min.y).abs(), 0.0), depth }
}

/// Convenience for tests and the built-in scenes.
pub fn keyframes(points: &[(f64, f64, f64)]) -> Vec<Keyframe> {
    points.iter().map(|&(t, x, y)| Keyframe { t, pos: v2(x, y) }).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn world() -> World {
        World {
            walls: vec![wall("north", v2(-10.0, 5.0), v2(10.0, 5.0))],
            obstacles: vec![
                Obstacle::cone("c1", v2(2.0, 0.0)),
                Obstacle::boxed("curb", "curb", v2(4.0, 0.0), 0.3, 4.0, 0.0, 0.0, 0.10, CONCRETE),
                Obstacle::boxed("beam", "overhang", v2(6.0, 0.0), 0.2, 4.0, 0.0, 0.8, 1.0, CONCRETE),
                Obstacle::cylinder("pole", "pole", v2(8.0, 0.0), 0.1, 0.0, 3.0, CONCRETE),
            ],
            persons: vec![Person::new("p", keyframes(&[(10.0, 3.0, 3.0), (14.0, 3.0, -3.0)]), false)],
            drops: vec![drop_off("ditch", v2(-6.0, -1.0), v2(-4.0, 1.0), 0.3)],
            ..Default::default()
        }
    }

    #[test]
    fn lidar_plane_sees_only_what_it_cuts() {
        let w = world();
        let o = v2(0.0, 0.0);
        let east = v2(1.0, 0.0);
        // At 0.15 m: the cone (0.30 m tall) is hit, at its radius at that height.
        let h = w.cast_planar(o, east, 0.15, 0.0, 0.0, 12.0).unwrap();
        assert_eq!(h.target, Target::Obstacle(0));
        let r = w.obstacles[0].radius_at(0.15).unwrap();
        assert!((r - 0.045).abs() < 1e-9, "{r}");
        assert!((h.dist - (2.0 - r)).abs() < 1e-9);
        // At 0.35 m: above the cone and the curb, below the overhang: the pole at 8 m.
        let h = w.cast_planar(o, east, 0.35, 0.0, 0.0, 12.0).unwrap();
        assert_eq!(h.target, Target::Obstacle(3));
        assert!((h.dist - 7.9).abs() < 1e-9);
        // At 0.05 m: the cone first; without it, the curb.
        let mut w2 = w.clone();
        w2.obstacles.remove(0);
        let h = w2.cast_planar(o, east, 0.05, 0.0, 0.0, 12.0).unwrap();
        assert_eq!(w2.obstacles[0].kind, "curb");
        assert!((h.dist - 3.85).abs() < 1e-9);
        // At 0.9 m: the overhang.
        let h = w.cast_planar(o, east, 0.9, 0.0, 0.0, 12.0).unwrap();
        assert_eq!(h.target, Target::Obstacle(2));
        // North: the wall, head on.
        let h = w.cast_planar(o, v2(0.0, 1.0), 0.15, 0.0, 0.0, 12.0).unwrap();
        assert_eq!(h.target, Target::Wall(0));
        assert!((h.dist - 5.0).abs() < 1e-9 && (h.incidence - 1.0).abs() < 1e-9);
        // Out of range, and nothing to the south.
        assert!(w.cast_planar(o, v2(0.0, 1.0), 0.15, 0.0, 0.0, 4.0).is_none());
        assert!(w.cast_planar(o, v2(0.0, -1.0), 0.15, 0.0, 0.0, 12.0).is_none());
    }

    #[test]
    fn pitched_beam_misses_low_things_or_hits_the_ground() {
        let w = world();
        let o = v2(0.0, 0.0);
        let east = v2(1.0, 0.0);
        // Pitched up 2 degrees from 0.25 m: at the cone (2 m) the beam is at 0.32 m, over it.
        let slope = 2f64.to_radians().tan();
        let h = w.cast_planar(o, east, 0.25, slope, 0.0, 12.0).unwrap();
        assert_eq!(h.target, Target::Obstacle(3), "over the cone and curb, under the overhang");
        // Pitched down 2 degrees from 0.15 m: to the south it reaches the ground at 4.3 m.
        let h = w.cast_planar(o, v2(0.0, -1.0), 0.15, -slope, 0.0, 12.0).unwrap();
        assert_eq!(h.target, Target::Ground);
        assert!((h.dist - 0.15 / slope).abs() < 1e-9);
    }

    #[test]
    fn people_follow_their_timeline() {
        let w = world();
        let p = &w.persons[0];
        assert_eq!(p.position(9.9), None);
        assert_eq!(p.position(10.0), Some(v2(3.0, 3.0)));
        assert_eq!(p.position(12.0), Some(v2(3.0, 0.0)));
        assert_eq!(p.position(14.5), None, "left");
        let stays = Person::new("s", keyframes(&[(1.0, 0.0, 0.0), (2.0, 1.0, 0.0)]), true);
        assert_eq!(stays.position(99.0), Some(v2(1.0, 0.0)));
        // The lidar sees the person only while they are there. From (3, -6) looking north.
        let o = v2(3.0, -6.0);
        assert_eq!(w.cast_planar(o, v2(0.0, 1.0), 1.2, 0.0, 5.0, 12.0).unwrap().target, Target::Wall(0));
        let h = w.cast_planar(o, v2(0.0, 1.0), 1.2, 0.0, 12.0, 12.0).unwrap();
        assert_eq!(h.target, Target::Person(0));
        assert!((h.dist - 5.75).abs() < 1e-9);
    }

    #[test]
    fn camera_rays() {
        let w = world();
        let eye = v3(0.0, 0.0, 0.2);
        // Level and east: the cone (side), at its radius at 0.2 m.
        let h = w.cast_ray(eye, v3(1.0, 0.0, 0.0), 0.0).unwrap();
        assert_eq!(h.target, Target::Obstacle(0));
        assert!((h.t - (2.0 - w.obstacles[0].radius_at(0.2).unwrap())).abs() < 1e-9);
        assert_eq!(h.color, CONE_ORANGE);
        // Down at 45 degrees: the ground 0.2 m ahead.
        let h = w.cast_ray(eye, v3(1.0, 0.0, -1.0), 0.0).unwrap();
        assert_eq!(h.target, Target::Ground);
        assert!((h.point.x - 0.2).abs() < 1e-9 && h.point.z.abs() < 1e-12);
        // Up: sky.
        assert!(w.cast_ray(eye, v3(0.0, -1.0, 0.5), 0.0).is_none());
        // Over the cone (tip at 0.30 m): the top of the curb is seen from above.
        let mut w2 = w.clone();
        w2.obstacles.remove(0);
        let h = w2.cast_ray(v3(0.0, 0.0, 0.5), v3(4.0, 0.0, -0.4), 0.0).unwrap();
        assert_eq!(h.target, Target::Obstacle(0));
        assert!((h.point.z - 0.10).abs() < 1e-9 && h.normal.z > 0.99, "{h:?}");
        // The curb's near side from a low eye.
        let h = w2.cast_ray(v3(0.0, 0.0, 0.05), v3(1.0, 0.0, 0.0), 0.0).unwrap();
        assert!((h.t - 3.85).abs() < 1e-9 && h.normal.x < -0.99);
        // The overhang's underside from below.
        let h = w2.cast_ray(v3(5.0, 0.0, 0.2), v3(1.0, 0.0, 0.65), 0.0).unwrap();
        assert_eq!(h.target, Target::Obstacle(1));
        assert!((h.point.z - 0.8).abs() < 1e-9 && h.normal.z < -0.99);
        // The wall to the north, and above its top the sky.
        let h = w.cast_ray(eye, v3(0.0, 1.0, 0.1), 0.0).unwrap();
        assert_eq!(h.target, Target::Wall(0));
        assert!(w.cast_ray(eye, v3(0.0, 1.0, 0.6), 0.0).is_none());
    }

    #[test]
    fn cone_taper_is_seen_by_the_camera() {
        let w = World { obstacles: vec![Obstacle::cone("c", v2(2.0, 0.0))], ..Default::default() };
        // A level ray at height z meets the cone at 2 - r(z).
        for z in [0.02, 0.10, 0.20, 0.29] {
            let h = w.cast_ray(v3(0.0, 0.0, z), v3(1.0, 0.0, 0.0), 0.0).unwrap();
            let r = w.obstacles[0].radius_at(z).unwrap();
            assert!((h.t - (2.0 - r)).abs() < 1e-9, "z {z}");
        }
        // Just over the tip: nothing (ground far away is not hit by a level ray).
        assert!(w.cast_ray(v3(0.0, 0.0, 0.31), v3(1.0, 0.0, 0.0), 0.0).is_none());
        // Beside the cone at half height: narrower than at the base.
        assert!(w.cast_ray(v3(0.0, 0.06, 0.02), v3(1.0, 0.0, 0.0), 0.0).is_some());
        assert!(w.cast_ray(v3(0.0, 0.06, 0.20), v3(1.0, 0.0, 0.0), 0.0).is_none());
    }

    #[test]
    fn drop_offs() {
        let w = world();
        assert_eq!(w.ground_height(v2(0.0, 0.0)), 0.0);
        assert_eq!(w.ground_height(v2(-5.0, 0.0)), -0.3);
        // Looking west and down from (-3, 0, 0.2): a shallow ray crosses the ditch's near
        // edge and lands on its far side wall or floor, below ground level.
        let eye = v3(-3.0, 0.0, 0.2);
        let h = w.cast_ray(eye, v3(-1.0, 0.0, -0.15), 0.0).unwrap();
        assert!(matches!(h.target, Target::Drop(0)));
        assert!(h.point.z < -0.05 && h.point.z >= -0.3 - 1e-9, "{h:?}");
        // A steep ray lands on the lower floor.
        let h = w.cast_ray(v3(-4.5, 0.0, 0.2), v3(-0.1, 0.0, -1.0), 0.0).unwrap();
        assert!((h.point.z + 0.3).abs() < 1e-9);
        // Before the ditch: ordinary ground.
        let h = w.cast_ray(eye, v3(-1.0, 0.0, -0.5), 0.0).unwrap();
        assert_eq!(h.target, Target::Ground);
    }

    #[test]
    fn people_are_drawn() {
        let w = world();
        // At t = 12 the person stands at (3, 0). From (0, 0, 1.0) looking east: the shirt.
        let h = w.cast_ray(v3(0.0, 0.0, 1.0), v3(1.0, 0.0, 0.0), 12.0).unwrap();
        assert_eq!(h.target, Target::Person(0));
        assert_eq!(h.color, w.persons[0].shirt);
        // Legs, and the head.
        let legs = w.cast_ray(v3(0.0, 0.0, 0.4), v3(1.0, 0.0, 0.0), 12.0).unwrap();
        assert_eq!(legs.target, Target::Person(0));
        assert_ne!(legs.color, w.persons[0].shirt);
        let head = w.cast_ray(v3(0.0, 0.0, 1.6), v3(1.0, 0.0, 0.0), 12.0).unwrap();
        assert_eq!(head.target, Target::Person(0));
        // Above the head: nothing. Before they appear: nothing but the pole.
        assert!(w.cast_ray(v3(0.0, 0.0, 1.75), v3(1.0, 0.0, 0.0), 12.0).is_none_or(|h| h.target != Target::Person(0)));
        assert!(w.cast_ray(v3(0.0, 0.0, 1.0), v3(1.0, 0.0, 0.0), 5.0).is_none_or(|h| h.target != Target::Person(0)));
    }
}
