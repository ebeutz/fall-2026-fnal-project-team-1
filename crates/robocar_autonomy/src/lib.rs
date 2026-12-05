//! Robocar autonomy, without ROS. The ROS 2 nodes (`robocar-navigator`, `robocar-safety`,
//! `robocar-detector`, `robocar-audio`) are thin wrappers around these modules, so the
//! decisions they make can be tested with plain `cargo test -p robocar_autonomy`.
//!
//! Conventions: the car's frame has x forward and y to the left (REP 103); angles are
//! counter-clockwise in radians; a frame on the ground (the follower's memory of the line)
//! has x and y in metres and yaw counter-clockwise from its x axis.

pub mod audio_policy;
pub mod camera_calib;
pub mod codes;
pub mod commands;
pub mod depth_scan;
pub mod follow;
pub mod lidar;
pub mod line_colour;
pub mod safety;
pub mod steer_cal;
pub mod track_line;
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
