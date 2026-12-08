//! Robocar autonomy: the decisions the car makes, as plain functions and small state
//! machines tested with `cargo test -p robocar_autonomy`. On the phone `robocar_core` runs
//! them (the navigator, the safety governor and the audio policy, in place of the ROS 2
//! nodes of the Raspberry Pi) and `robocar_vision` the camera's.
//!
//! The phone has no stereo depth, and the lidar is optional: its obstacles are the objects
//! the camera's model finds, each turned into a ring of points by `lidar::obstacle_points`
//! (see `robocar_core::obstacles`), with an LD06's scan points when one is plugged in
//! (`robocar_core::lidar`), and `lidar`'s geometry works on those points as it did on the
//! scan. `depth_scan` (obstacles from an OAK-D depth image) is not used on the phone.
//!
//! Conventions: the car's frame has x forward and y to the left (REP 103); angles are
//! counter-clockwise in radians; the local map frame is ENU (x east, y north) in metres;
//! yaw is measured counter-clockwise from east.

// `!(x > 0.0)` is written on purpose all through: unlike `x <= 0.0` it is also true for
// NaN, which must never pass as a valid distance, speed or time.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod audio_policy;
pub mod camera_calib;
pub mod camera_range;
pub mod codes;
pub mod commands;
pub mod compass;
pub mod depth_scan;
pub mod estimator;
pub mod geo;
pub mod grade;
pub mod inertial;
pub mod lidar;
pub mod lighting;
pub mod pursuit;
pub mod route;
pub mod safety;
pub mod steering;
pub mod vision;
pub mod watch;

/// Wrap an angle to (-pi, pi].
pub fn wrap_pi(a: f64) -> f64 {
    let mut a = a % std::f64::consts::TAU;
    if a <= -std::f64::consts::PI {
        a += std::f64::consts::TAU;
    } else if a > std::f64::consts::PI {
        a -= std::f64::consts::TAU;
    }
    a
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    #[test]
    fn wraps() {
        assert!((wrap_pi(3.0 * PI) - PI).abs() < 1e-9);
        assert!((wrap_pi(-3.0 * PI / 2.0) - PI / 2.0).abs() < 1e-9);
        assert!((wrap_pi(0.25) - 0.25).abs() < 1e-12);
    }
}
