//! A stand-in for robocar-detector's GPU model: which people the camera can see, from
//! the ground truth. It answers what a perfect person detector would: every person with
//! enough of them in the image and nothing in front, at their true position. The fields
//! it fills are the ones of `robocar_interfaces/Detection`, by the rules the detector
//! node documents for them (position relative to the rear axle, distance and bearing
//! from the camera, `in_path` for the band the car sweeps).
//!
//! It is optimistic on purpose: it shows what the rest of the stack does when people ARE
//! detected. What the real model detects is a separate question, for runs with it.

use crate::camera::View;
use crate::geom::{v3, Vec2, Vec3};
use crate::world::{Target, World};

/// The detector parameters that decide `in_path` for a person (`[nodes.detector.params]`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PathRules {
    /// The camera's position ahead of the rear axle the detector works with, m.
    pub camera_x: f64,
    /// `half_width + person_margin`, m.
    pub person_half_band: f64,
    pub in_path_range: f64,
}

impl Default for PathRules {
    fn default() -> Self {
        PathRules { camera_x: 0.40, person_half_band: 0.15 + 0.45, in_path_range: 4.0 }
    }
}

/// A person in the camera's image.
#[derive(Debug, Clone, PartialEq)]
pub struct SeenPerson {
    pub name: String,
    /// Box in pixels: x_min, y_min, x_max, y_max (the visible part).
    pub bbox: [f32; 4],
    /// Relative to the car: forward of the rear axle and to the left, m.
    pub x: f64,
    pub y: f64,
    /// From the camera, m and rad (+ = left).
    pub distance: f64,
    pub bearing: f64,
    pub in_path: bool,
}

/// The smallest box, in pixels, that counts as a person seen.
const MIN_BOX_HEIGHT: f32 = 24.0;

/// The people in view at time `t`. `width` and `height`: the image's size in pixels.
#[allow(clippy::too_many_arguments)]
pub fn people_seen(world: &World, t: f64, car_pos: Vec2, car_yaw: f64, view: &View, width: usize, height: usize, rules: &PathRules) -> Vec<SeenPerson> {
    let mut out = Vec::new();
    for (i, person) in world.persons.iter().enumerate() {
        let Some(at) = person.position(t) else { continue };
        // Points up the body's axis that are in the image and not hidden.
        let samples = 12;
        let mut visible = 0;
        for k in 0..samples {
            let z = person.height * (k as f64 + 0.5) / samples as f64;
            let p = v3(at.x, at.y, z);
            let Some((u, v, _)) = view.project(p) else { continue };
            if u < 0.0 || v < 0.0 || u >= width as f64 || v >= height as f64 {
                continue;
            }
            let dir = Vec3 { x: p.x - view.origin.x, y: p.y - view.origin.y, z: p.z - view.origin.z };
            if world.cast_ray(view.origin, dir, t).is_some_and(|h| h.target == Target::Person(i)) {
                visible += 1;
            }
        }
        if visible < 2 {
            continue;
        }
        // The box around the body's outline as the camera sees it.
        let side = Vec2 { x: -(at.y - view.origin.y), y: at.x - view.origin.x }.unit() * person.radius;
        let corners = [v3(at.x - side.x, at.y - side.y, 0.0), v3(at.x + side.x, at.y + side.y, 0.0), v3(at.x - side.x, at.y - side.y, person.height), v3(at.x + side.x, at.y + side.y, person.height)];
        let px: Vec<(f64, f64)> = corners.iter().filter_map(|c| view.project(*c)).map(|(u, v, _)| (u, v)).collect();
        if px.len() < 4 {
            continue;
        }
        let fold = |f: fn(f64, f64) -> f64, init: f64, pick: fn(&(f64, f64)) -> f64| px.iter().map(pick).fold(init, f);
        let bbox = [
            fold(f64::min, f64::INFINITY, |p| p.0).clamp(0.0, width as f64) as f32,
            fold(f64::min, f64::INFINITY, |p| p.1).clamp(0.0, height as f64) as f32,
            fold(f64::max, f64::NEG_INFINITY, |p| p.0).clamp(0.0, width as f64) as f32,
            fold(f64::max, f64::NEG_INFINITY, |p| p.1).clamp(0.0, height as f64) as f32,
        ];
        if bbox[3] - bbox[1] < MIN_BOX_HEIGHT || bbox[2] - bbox[0] < 2.0 {
            continue;
        }
        let rel = (at - car_pos).rotated(-car_yaw);
        let fwd = rel.x - rules.camera_x;
        out.push(SeenPerson {
            name: person.name.clone(),
            bbox,
            x: rel.x,
            y: rel.y,
            distance: fwd.hypot(rel.y),
            bearing: rel.y.atan2(fwd),
            // The near edge of the person counts, not the centre.
            in_path: fwd > -0.2 && fwd <= rules.in_path_range && (rel.y.abs() - person.radius).max(0.0) <= rules.person_half_band,
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::{Camera, CameraConfig};
    use crate::geom::v2;
    use crate::world::{keyframes, wall, Person, World};

    fn world_with(people: Vec<Person>) -> World {
        World { persons: people, ..World::default() }
    }

    fn seen(world: &World, t: f64) -> Vec<SeenPerson> {
        let cam = Camera::new(CameraConfig::default(), 1);
        let view = cam.view(v2(0.0, 0.0), 0.0);
        people_seen(world, t, v2(0.0, 0.0), 0.0, &view, cam.cfg.width, cam.cfg.height, &PathRules::default())
    }

    #[test]
    fn a_person_ahead_is_seen_where_they_are_and_in_the_path() {
        let world = world_with(vec![Person::new("walker", keyframes(&[(0.0, 3.0, 0.3)]), true)]);
        let s = seen(&world, 1.0);
        assert_eq!(s.len(), 1);
        let p = &s[0];
        assert!((p.x - 3.0).abs() < 1e-9 && (p.y - 0.3).abs() < 1e-9 && p.in_path, "{p:?}");
        // From the camera, 0.40 m ahead of the rear axle.
        assert!((p.distance - 2.6f64.hypot(0.3)).abs() < 1e-9 && (p.bearing - (0.3f64).atan2(2.6)).abs() < 1e-9);
        // Left of the image centre, feet below the horizon, head above the image's top.
        assert!(p.bbox[2] < 320.0 && p.bbox[3] > 200.0 && p.bbox[1] == 0.0, "{p:?}");
        // The repo's own rule for the band agrees.
        assert!(robocar_autonomy::vision::in_path(2.6, 0.05, 0.60, 4.0));
    }

    #[test]
    fn beside_the_path_far_away_hidden_or_gone_is_not_in_the_path() {
        let beside = world_with(vec![Person::new("bystander", keyframes(&[(0.0, 3.0, 1.2)]), true)]);
        let s = seen(&beside, 0.0);
        assert!(s.len() == 1 && !s[0].in_path, "{s:?}");
        let far = world_with(vec![Person::new("far", keyframes(&[(0.0, 6.0, 0.0)]), true)]);
        let s = seen(&far, 0.0);
        assert!(s.len() == 1 && !s[0].in_path, "beyond in_path_range: {s:?}");
        let mut hidden = world_with(vec![Person::new("hidden", keyframes(&[(0.0, 3.0, 0.0)]), true)]);
        hidden.walls.push(wall("screen", v2(2.0, -2.0), v2(2.0, 2.0)));
        assert!(seen(&hidden, 0.0).is_empty());
        let behind = world_with(vec![Person::new("behind", keyframes(&[(0.0, -3.0, 0.0)]), true)]);
        assert!(seen(&behind, 0.0).is_empty());
        let leaves = world_with(vec![Person::new("leaves", keyframes(&[(0.0, 3.0, 0.0), (2.0, 3.0, 3.0)]), false)]);
        assert_eq!(seen(&leaves, 1.0).len(), 1);
        assert!(seen(&leaves, 2.5).is_empty(), "gone after the last keyframe");
        // Out of the 69 degree field of view to the side.
        let aside = world_with(vec![Person::new("aside", keyframes(&[(0.0, 1.0, 2.0)]), true)]);
        assert!(seen(&aside, 0.0).is_empty());
    }
}
