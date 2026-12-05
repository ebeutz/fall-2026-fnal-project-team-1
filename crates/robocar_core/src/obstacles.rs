//! What the safety governor and the navigator avoid: the objects in the camera's latest
//! frame.
//!
//! On the Raspberry Pi they came from the LD06 lidar (a full circle around the car, ten
//! times a second) and the OAK-D's stereo depth (low things ahead). The phone has neither.
//! Every object the camera names and places on the ground becomes a circle of points
//! ([`lidar::obstacle_points`]) whose radius depends on its class, and that is all there
//! is:
//!
//! * What the model does not name is not seen: walls, kerbs, steps, posts, fences,
//!   furniture, holes. Neither is anything outside the camera's field of view (about 65°
//!   ahead): beside the car, behind it (reversing is not checked against anything the car
//!   backs into) or too close below the lens.
//! * While the model is not running (loading, failed) a frame has the traffic cones only,
//!   found by their colour: people and vehicles are not obstacles then. The governor says
//!   so and the navigator does not drive a route ([`crate::navigator`]).
//! * The points of one frame are used until the next frame replaces them, never longer:
//!   the car moves, and an object kept from an older frame would be in the wrong place (the
//!   Pi's navigator once kept the cones of a camera that had stopped in front of the car
//!   wherever it went).

use crate::config::SafetyConfig;
use crate::msgs::Detections;
use robocar_autonomy::lidar;

/// The radius given to an object of each kind, m.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Radii {
    pub person: f64,
    pub vehicle: f64,
    pub cone: f64,
    pub other: f64,
}

impl From<&SafetyConfig> for Radii {
    fn from(c: &SafetyConfig) -> Radii {
        Radii { person: c.person_radius, vehicle: c.vehicle_radius, cone: c.cone_radius, other: c.other_radius }
    }
}

impl Radii {
    pub fn of(&self, class: &str) -> f64 {
        match class {
            "person" => self.person,
            "car" | "truck" | "bus" | "motorcycle" | "bicycle" | "train" => self.vehicle,
            "traffic cone" | "cone" => self.cone,
            _ => self.other,
        }
    }
}

/// The obstacle points of one frame, in the car frame (x forward from the rear axle, y
/// left). Objects without a position (NaN: the camera could not tell how far) give none.
pub fn points(d: &Detections, radii: &Radii) -> Vec<(f64, f64)> {
    d.objects
        .iter()
        .filter(|o| o.x.is_finite() && o.y.is_finite())
        .flat_map(|o| lidar::obstacle_points(o.x as f64, o.y as f64, radii.of(&o.class_name).max(0.0)))
        .collect()
}

/// The nearest person in the path, m.
pub fn nearest_person_in_path(d: &Detections) -> Option<f64> {
    let nearest = d
        .objects
        .iter()
        .filter(|o| o.class_name == "person" && o.in_path && o.distance.is_finite())
        .map(|o| o.distance as f64)
        .fold(f64::INFINITY, f64::min);
    nearest.is_finite().then_some(nearest)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::msgs::Detection;
    use std::time::Instant;

    fn det(class: &str, x: f32, y: f32, in_path: bool) -> Detection {
        Detection { class_name: class.into(), score: 0.8, x1: 0.0, y1: 0.0, x2: 1.0, y2: 1.0, distance: x.hypot(y), bearing: y.atan2(x), x, y, in_path }
    }

    #[test]
    fn each_object_is_a_circle_of_its_class() {
        let r = Radii::from(&SafetyConfig::default());
        let d = Detections {
            stamp: Instant::now(),
            width: 640,
            height: 480,
            inference_ms: 80.0,
            objects: vec![det("person", 4.0, 0.0, true), det("traffic cone", 3.0, 1.0, false), det("car", f32::NAN, 0.0, false), det("person", 2.5, 2.0, false)],
        };
        let p = points(&d, &r);
        assert_eq!(p.len(), 27, "three circles of nine points; the car has no position");
        let far = |cx: f64, cy: f64| p.iter().filter(|q| (q.0 - cx).hypot(q.1 - cy) < 1e-9 + 0.3).map(|q| (q.0 - cx).hypot(q.1 - cy)).fold(0.0, f64::max);
        assert!((far(4.0, 0.0) - 0.3).abs() < 1e-6);
        assert!((far(3.0, 1.0) - 0.2).abs() < 1e-6);
        assert_eq!(nearest_person_in_path(&d), Some(4.0));
        assert_eq!(r.of("truck"), 1.0);
        assert_eq!(r.of("stop sign"), 0.3);
    }
}
