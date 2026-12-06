//! The simulated world: cones, people and parked cars on a flat plane (metres, x east, y
//! north), and the true distance between the car's outline and each of them. They are
//! `robocar_sim::world`'s (the app's simulator uses the same).

pub use robocar_sim::world::*;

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
