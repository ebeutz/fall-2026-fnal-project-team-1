//! What the safety governor and the navigator avoid: the objects in the camera's latest
//! frame.
//!
//! On the Raspberry Pi they came from the LD06 lidar (a full circle around the car, ten
//! times a second) and the OAK-D's stereo depth (low things ahead). The phone has no depth;
//! an LD06 on USB is optional ([`crate::lidar`]: its points join these). Without it:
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
//!
//! What a person or a traffic cone is to the car depends on `[safety] people` and `cones`
//! ([`Sorted`]): something to stop for (people, as shipped), to go around on a route
//! (cones, as shipped), only an obstacle to brake for, or nothing at all.

use crate::config::{ConeMode, PeopleMode, SafetyConfig};
use crate::msgs::Detections;
use robocar_autonomy::lidar;

/// The kinds of object the car tells apart, by the camera's class name.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Class {
    Person,
    /// Cars, trucks, buses, motorcycles, bicycles, trains.
    Vehicle,
    /// Traffic cones: the model's class (if it has one) and the colour detector's.
    Cone,
    Other,
}

impl Class {
    pub fn of(class: &str) -> Class {
        match class {
            "person" => Class::Person,
            "car" | "truck" | "bus" | "motorcycle" | "bicycle" | "train" => Class::Vehicle,
            "traffic cone" | "cone" => Class::Cone,
            _ => Class::Other,
        }
    }
}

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
        match Class::of(class) {
            Class::Person => self.person,
            Class::Vehicle => self.vehicle,
            Class::Cone => self.cone,
            Class::Other => self.other,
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

/// One frame's objects sorted for the governor and the navigator by `[safety] people` and
/// `cones`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Sorted {
    /// The governor's obstacles: every object but the ignored ones.
    pub points: Vec<(f64, f64)>,
    /// The nearest person in the path to stop for (`people = "stop"` only).
    pub person: Option<f64>,
    /// The navigator's: what it goes around (vehicles, everything else, cones with
    /// `cones = "around"`, people with `people = "stop"` as before) ...
    pub around: Vec<(f64, f64)>,
    /// ... people it goes around (`people = "around"`), each a disc `person_margin`
    /// wider ...
    pub people: Vec<(f64, f64)>,
    /// ... and what it waits behind, not going around (`"obstacle"`).
    pub wait: Vec<(f64, f64)>,
}

/// Sort a frame's objects (see [`Sorted`]). `person_margin`: how much wider a person is to
/// the navigator's detour with `people = "around"`, m.
pub fn sort(d: &Detections, radii: &Radii, people: PeopleMode, cones: ConeMode, person_margin: f64) -> Sorted {
    let mut s = Sorted::default();
    for o in d.objects.iter().filter(|o| o.x.is_finite() && o.y.is_finite()) {
        let (x, y) = (o.x as f64, o.y as f64);
        // A radius that is not a number is a point, as in `points`.
        let disc = |extra: f64| {
            let r = radii.of(&o.class_name) + extra;
            lidar::obstacle_points(x, y, if r.is_nan() { 0.0 } else { r.clamp(0.0, crate::safety::MAX_RADIUS) })
        };
        let to = match Class::of(&o.class_name) {
            Class::Person => match people {
                PeopleMode::Stop => Some(&mut s.around),
                PeopleMode::Around => {
                    s.people.extend(disc(person_margin.max(0.0)));
                    None
                }
                PeopleMode::Obstacle => Some(&mut s.wait),
                PeopleMode::Ignore => continue,
            },
            Class::Cone => match cones {
                ConeMode::Around => Some(&mut s.around),
                ConeMode::Obstacle => Some(&mut s.wait),
                ConeMode::Ignore => continue,
            },
            Class::Vehicle | Class::Other => Some(&mut s.around),
        };
        let p = disc(0.0);
        if let Some(to) = to {
            to.extend(p.iter().copied());
        }
        s.points.extend(p);
    }
    if people == PeopleMode::Stop {
        s.person = nearest_person_in_path(d);
    }
    s
}

/// The nearest person in the path, m. One the camera calls in the path but whose distance
/// is not a number, or is less than 0, is as near as can be. Such a person used to be
/// dropped here, and with no position for an obstacle either, the car would have driven on
/// as if nobody were there. (robocar-vision does not call a person it cannot place in the
/// path today; this must not depend on it.)
pub fn nearest_person_in_path(d: &Detections) -> Option<f64> {
    let nearest = d
        .objects
        .iter()
        .filter(|o| o.class_name == "person" && o.in_path)
        .map(|o| if o.distance.is_nan() { 0.0 } else { (o.distance as f64).max(0.0) })
        .fold(f64::INFINITY, f64::min);
    nearest.is_finite().then_some(nearest)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::msgs::Detection;
    use std::time::Instant;

    fn det(class: &str, x: f32, y: f32, in_path: bool) -> Detection {
        Detection { class_name: class.into(), score: 0.8, x1: 0.0, y1: 0.0, x2: 1.0, y2: 1.0, distance: x.hypot(y), bearing: y.atan2(x), x, y, in_path, distance_sigma: f32::NAN, range_method: Default::default(), ground_distance: f32::NAN }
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
        assert_eq!(p.len(), 20 + 14 + 20, "three circles; the car has no position");
        let far = |cx: f64, cy: f64| p.iter().filter(|q| (q.0 - cx).hypot(q.1 - cy) < 1e-9 + 0.3).map(|q| (q.0 - cx).hypot(q.1 - cy)).fold(0.0, f64::max);
        assert!((far(4.0, 0.0) - 0.3).abs() < 1e-6);
        assert!((far(3.0, 1.0) - 0.2).abs() < 1e-6);
        assert_eq!(nearest_person_in_path(&d), Some(4.0));
        assert_eq!(r.of("truck"), 1.0);
        assert_eq!(r.of("stop sign"), 0.3);
    }

    fn frame(objects: Vec<Detection>) -> Detections {
        Detections { stamp: Instant::now(), width: 640, height: 480, inference_ms: 80.0, objects }
    }

    /// Positions and distances that are not numbers, infinite or negative: no point that is
    /// not a number reaches the governor, and a person in the path is never dropped for a
    /// bad distance (as near as can be), only for one that is infinitely far.
    #[test]
    fn positions_and_distances_that_are_not_numbers() {
        let r = Radii::from(&SafetyConfig::default());
        let bad = [f32::NAN, f32::INFINITY, f32::NEG_INFINITY];
        for &b in &bad {
            for (x, y) in [(b, 0.0), (2.0, b), (b, b)] {
                assert!(points(&frame(vec![det("traffic cone", x, y, false)]), &r).is_empty(), "{x}, {y}");
            }
        }
        // Behind the camera (a negative x) or at the lens: placed where it was said to be.
        let p = points(&frame(vec![det("traffic cone", -1.0, 0.0, false), det("traffic cone", 0.0, 0.0, false)]), &r);
        assert!(p.iter().all(|q| q.0.is_finite() && q.1.is_finite()) && p.len() == 28);
        let person = |distance: f32| Detection { distance, ..det("person", 2.0, 0.0, true) };
        for (distance, want) in [(f32::NAN, Some(0.0)), (-1.0, Some(0.0)), (f32::NEG_INFINITY, Some(0.0)), (0.0, Some(0.0)), (f32::INFINITY, None), (2.5, Some(2.5))] {
            assert_eq!(nearest_person_in_path(&frame(vec![person(distance)])), want, "{distance}");
            // A placed person further away does not hide one that could not be placed.
            let both = frame(vec![person(6.0), person(distance)]);
            assert_eq!(nearest_person_in_path(&both), Some(want.unwrap_or(6.0)), "{distance} and 6");
        }
        // Not in the path, or not a person: whatever the distance, not a person in the path.
        assert_eq!(nearest_person_in_path(&frame(vec![Detection { in_path: false, ..person(f32::NAN) }, Detection { class_name: "car".into(), ..person(1.0) }])), None);
        // A radius that is not a number or below 0 is a point; the governor's settings
        // never give one (SafetyConfig::checked).
        for radius in [f64::NAN, -1.0] {
            let r = Radii { cone: radius, ..r };
            let p = points(&frame(vec![det("traffic cone", 3.0, 0.0, false)]), &r);
            assert!(p.iter().all(|q| (q.0 - 3.0).abs() < 1e-9 && q.1.abs() < 1e-9), "{radius}: {p:?}");
        }
    }
}
