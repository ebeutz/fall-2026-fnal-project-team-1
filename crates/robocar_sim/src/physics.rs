//! The car moving: a bicycle model with the speed loop's lag and limits, gravity on
//! slopes, the servo's slew, the steering's play and trim error, understeer, and posts the
//! car stops at.

use crate::models::CarModel;
use crate::vesc::Motor;
use crate::world::{Kind, Obstacle, Pose};
use robocar_autonomy::inertial::G;
use std::collections::VecDeque;

/// Ticks of history kept for the sensors' latency (2 s at 5 ms).
pub const HISTORY: usize = 400;

/// The car's true state.
#[derive(Clone, Debug, Default)]
pub struct Physics {
    pub pose: Pose,
    /// Speed along the heading, m/s.
    pub v: f64,
    /// The wheels' angle, rad.
    pub steer: f64,
    /// The car's acceleration along its path in the last tick, m/s², and the motor's part
    /// of it (what the current pays for).
    pub accel: f64,
    pub motor_accel: f64,
    /// The slope under the car (rise over run along its heading), and across it (rise to
    /// the left over run).
    pub slope: f64,
    pub side_slope: f64,
    /// Where the servo has the steering now, as a steering angle (rad).
    pub servo_angle: f64,
    /// The car's true yaw rate, rad/s.
    pub yaw_rate: f64,
    /// (pose, speed) after each tick, newest last.
    pub history: VecDeque<(Pose, f64)>,
}

/// What holds the car besides the motor.
#[derive(Clone, Copy, Debug, Default)]
pub struct Held {
    /// Something holds the wheels (a kerb, a stuck wheel).
    pub blocked: bool,
}

impl Physics {
    /// A car standing at `pose`, its wheels at `steer` (the trim error).
    pub fn new(pose: Pose, steer: f64) -> Physics {
        Physics { pose, steer, ..Physics::default() }
    }

    /// The pose and speed `age` seconds ago (ticks of `dt`), as far back as kept.
    pub fn pose_at(&self, age: f64, dt: f64) -> (Pose, f64) {
        let back = (age / dt).round() as usize;
        let n = self.history.len();
        if n == 0 {
            return (self.pose, self.v);
        }
        self.history[n - 1 - back.min(n - 1)]
    }

    /// One tick of `dt` at time `t`: the motor does `motor`, the servo is told
    /// `commanded` (rad); `height` is the ground's height at a world point; solid posts
    /// among `obstacles` stop the car.
    #[allow(clippy::too_many_arguments)]
    pub fn step(&mut self, car: &CarModel, motor: Motor, commanded: f64, height: impl Fn(f64, f64) -> f64, obstacles: &[Obstacle], t: f64, held: Held, dt: f64) {
        // The slope along the car's heading, and what gravity does along it.
        let (c, s) = (self.pose.yaw.cos(), self.pose.yaw.sin());
        self.slope = (height(self.pose.x + 0.1 * c, self.pose.y + 0.1 * s) - height(self.pose.x - 0.1 * c, self.pose.y - 0.1 * s)) / 0.2;
        let theta = self.slope.atan();
        let a_gravity = -G * theta.sin();
        let v0 = self.v;
        match motor {
            Motor::Speed(target) => {
                // The speed loop asks for this much; the motor gives it up to its limits
                // (speeding up by the motor, slowing down by the brake), gravity the rest.
                let wanted = (target - self.v) / car.speed_tau;
                let motor = wanted - a_gravity;
                let limit = if motor * self.v >= 0.0 { car.accel_max } else { car.brake_max };
                let motor = motor.clamp(-limit, limit);
                self.motor_accel = motor;
                self.v += (motor + a_gravity) * dt;
                // Held at 0 rpm the motor stops the car; the lag alone never reaches zero.
                if target == 0.0 && self.v.abs() < 0.005 && motor.abs() < limit {
                    self.v = 0.0;
                }
            }
            Motor::Coast => {
                self.motor_accel = 0.0;
                let dv = car.coast_decel * dt;
                self.v = if self.v.abs() <= dv { 0.0 } else { self.v - dv * self.v.signum() };
                self.v += a_gravity * dt;
            }
        }
        // Held wheels, or a post in front: the car does not go on that way. Into a post
        // it stops within a few centimetres (bumper and tyres give): about 25 m/s².
        let post_ahead = obstacles.iter().filter(|o| o.kind == Kind::Post && o.active(t)).any(|o| car.outline.gap(&self.pose, o) <= 0.0 && self.pose.to_car(o.c).0 > 0.0);
        let post_behind = obstacles.iter().filter(|o| o.kind == Kind::Post && o.active(t)).any(|o| car.outline.gap(&self.pose, o) <= 0.0 && self.pose.to_car(o.c).0 < 0.0);
        if held.blocked {
            self.v = 0.0;
        } else if (post_ahead && self.v > 0.0) || (post_behind && self.v < 0.0) {
            let dv = 25.0 * dt;
            self.v = if self.v.abs() <= dv { 0.0 } else { self.v - dv * self.v.signum() };
        }
        self.accel = (self.v - v0) / dt;
        // The servo slews to its command; the wheels follow through the linkage, within
        // its play, which the road pushes towards straight while the car moves.
        let step = car.steer_rate * dt;
        self.servo_angle += (commanded - self.servo_angle).clamp(-step, step);
        let want = car.steer_gain * self.servo_angle + car.steer_offset;
        let half = car.backlash / 2.0;
        if self.v.abs() > 0.1 {
            self.steer -= self.steer.clamp(-0.5 * dt, 0.5 * dt);
        }
        self.steer = self.steer.clamp(want - half, want + half);
        // Across the slope: the tyres slide downhill, the car turns that way.
        let (lx, ly) = (-s, c);
        self.side_slope = (height(self.pose.x + 0.1 * lx, self.pose.y + 0.1 * ly) - height(self.pose.x - 0.1 * lx, self.pose.y - 0.1 * ly)) / 0.2;
        let effective = self.steer / (1.0 + car.understeer * self.v * self.v) - car.slope_steer * self.side_slope;
        self.yaw_rate = self.v * effective.tan() / car.wheelbase;
        // Along the slope: the map distance is the horizontal part.
        let flat = self.v * theta.cos();
        self.pose.x += flat * self.pose.yaw.cos() * dt;
        self.pose.y += flat * self.pose.yaw.sin() * dt;
        self.pose.yaw += self.yaw_rate * dt;
        self.history.push_back((self.pose, self.v));
        if self.history.len() > HISTORY {
            self.history.pop_front();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(phys: &mut Physics, car: &CarModel, motor: Motor, steer: f64, obstacles: &[Obstacle], secs: f64) {
        let dt = 0.005;
        for _ in 0..(secs / dt).round() as usize {
            phys.step(car, motor, steer, |_, _| 0.0, obstacles, 0.0, Held::default(), dt);
        }
    }

    #[test]
    fn speeds_up_turns_and_stops() {
        let car = CarModel::default();
        let mut p = Physics::new(Pose::default(), 0.0);
        run(&mut p, &car, Motor::Speed(1.0), 0.0, &[], 3.0);
        assert!((p.v - 1.0).abs() < 0.01 && p.pose.y.abs() < 1e-9, "{p:?}");
        // A left turn: the circle of the wheelbase and the angle.
        run(&mut p, &car, Motor::Speed(1.0), 0.2, &[], 2.0);
        assert!((p.yaw_rate - 1.0 * 0.2f64.tan() / car.wheelbase).abs() < 1e-6 && p.pose.y > 0.0);
        // Braked at 0 rpm it stops for good; coasting it rolls out.
        run(&mut p, &car, Motor::Speed(0.0), 0.0, &[], 2.0);
        assert_eq!(p.v, 0.0);
        run(&mut p, &car, Motor::Speed(2.0), 0.0, &[], 2.0);
        run(&mut p, &car, Motor::Coast, 0.0, &[], 1.0);
        assert!(p.v > 0.5 && p.v < 1.5, "{}", p.v);
        run(&mut p, &car, Motor::Coast, 0.0, &[], 2.0);
        assert_eq!(p.v, 0.0);
        assert_eq!(p.history.len(), HISTORY);
        let (old, _) = p.pose_at(1e9, 0.005);
        assert!(old.x < p.pose.x, "the oldest kept");
    }

    #[test]
    fn a_post_stops_the_car() {
        let car = CarModel::default();
        let mut p = Physics::new(Pose::default(), 0.0);
        let post = [Obstacle::post((3.0, 0.0), 0.2)];
        run(&mut p, &car, Motor::Speed(1.0), 0.0, &post, 8.0);
        assert!(p.v.abs() < 1e-9 && p.pose.x < 3.0 - 0.2 - car.outline.front_x + 0.05, "{p:?}");
    }
}
