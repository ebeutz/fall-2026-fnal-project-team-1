//! The car: a kinematic bicycle (reference point on the rear axle) with a drivetrain that
//! responds to what the motor controller actually does with the motor, and a steering
//! servo with a finite slew rate.
//!
//! The drivetrain matters more than it looks. A VESC does not have a "stop" command; it has
//! several ways of driving or not driving the motor, and the car answers each differently:
//!
//! * released (bridge off): only rolling drag slows the car, it COASTS;
//! * a motor current: a force, forwards or backwards;
//! * a brake current: a force against whichever way the car rolls, never more than the
//!   shorted motor would give at that speed, so it fades out and is nothing at standstill;
//! * a duty cycle: the motor is tied to a voltage; 0 shorts the windings, which brakes
//!   hard at speed and softly near standstill (the braking current is the back-EMF over
//!   the winding resistance).
//!
//! [`Drive`] is that interface; the VESC emulator decides which one applies.
//!
//! The TRUE mappings of the car (servo position to steering angle, ERPM to speed) are
//! parameters here. They default to what `config/robocar.toml` tells the nodes (a test
//! checks that), and a scenario can set them differently to see what a miscalibrated car
//! does.

use crate::geom::{v2, wrap_pi, Polygon, Vec2};
use crate::world::{Shape, Target, World};

/// What the motor controller does with the motor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Drive {
    /// Bridge off, phases floating. Nothing but drag acts on the car.
    Released,
    /// Torque control: motor current in A, positive pushes the car forwards.
    Current(f64),
    /// Brake current in A (the sign is ignored): opposes whichever way the motor turns.
    /// The controller never brakes actively in this mode (mcpwm_foc.c: "Short all phases
    /// (duty=0) the moment the direction or modulation changes sign. That will avoid active
    /// braking or changing direction"), so the current is at most what the shorted motor
    /// generates: back-EMF over resistance.
    Brake(f64),
    /// The bridge applies `duty` times the battery voltage, the current limited to
    /// `current_limit` A either way. Duty 0 shorts the windings.
    Duty { duty: f64, current_limit: f64 },
}

#[derive(Debug, Clone, PartialEq, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct VehicleParams {
    /// Distance between the axles, m.
    pub wheelbase: f64,
    /// Outline of the car relative to the rear axle: how far it reaches ahead, behind and
    /// to each side, m.
    pub front_x: f64,
    pub rear_x: f64,
    pub half_width: f64,
    /// Top of the car (it passes under anything higher) and what it rolls over, m.
    pub height: f64,
    pub ground_clearance: f64,
    /// Distance between the left and right wheels, m.
    pub track: f64,

    /// True electrical RPM of the motor per m/s of car speed.
    pub erpm_per_mps: f64,
    /// Acceleration per ampere of motor current, m/s^2 per A (torque constant, gearing,
    /// wheel radius and mass in one number).
    pub accel_per_amp: f64,
    /// Back-EMF per m/s of car speed, V.
    pub volts_per_mps: f64,
    /// Winding plus wiring resistance, ohm.
    pub winding_ohm: f64,
    pub battery_v: f64,
    /// What the tyres and the drivetrain transmit at most, accelerating and braking, m/s^2.
    pub accel_max: f64,
    pub brake_max: f64,
    /// Rolling drag: a constant part (m/s^2) and a part proportional to speed (1/s).
    pub drag_decel: f64,
    pub drag_per_speed: f64,

    /// True servo mapping: `servo = servo_gain * steering_angle + servo_offset`.
    pub servo_gain: f64,
    pub servo_offset: f64,
    /// How fast the servo moves, in servo units (0..1 over its range) per second.
    pub servo_rate: f64,
    /// Mechanical steering stops, rad.
    pub steer_limit: f64,
    /// Steering trim error, rad (added to the angle the servo position stands for).
    pub steer_bias: f64,
}

impl Default for VehicleParams {
    fn default() -> Self {
        VehicleParams {
            wheelbase: 0.33,
            front_x: 0.45,
            rear_x: 0.10,
            half_width: 0.15,
            height: 0.25,
            ground_clearance: 0.02,
            track: 0.26,
            erpm_per_mps: 4614.0,
            // A 3500 Kv 4-pole motor (Kt = 60 / (2 pi Kv) = 2.7 mNm/A) turning 242 rad/s per
            // m/s (4614 ERPM / 2 pole pairs) pushes 0.66 N/A; the car weighs about 4 kg.
            accel_per_amp: 0.165,
            volts_per_mps: 0.66,
            // 12 mOhm per phase, seen from the DC side (times sqrt 3).
            winding_ohm: 0.022,
            battery_v: 14.8,
            accel_max: 4.0,
            brake_max: 4.0,
            drag_decel: 0.6,
            drag_per_speed: 0.15,
            servo_gain: -1.2135,
            servo_offset: 0.5304,
            servo_rate: 4.0,
            steer_limit: 0.5,
            steer_bias: 0.0,
        }
    }
}

impl VehicleParams {
    /// Steering angle (rad, left positive) the front wheels take for a servo position.
    pub fn steering_for_servo(&self, servo: f64) -> f64 {
        ((servo - self.servo_offset) / self.servo_gain + self.steer_bias).clamp(-self.steer_limit, self.steer_limit)
    }

    /// Distance the released car rolls from speed `v0` until drag has stopped it.
    pub fn coast_distance(&self, v0: f64) -> f64 {
        let (c0, c1, v0) = (self.drag_decel, self.drag_per_speed, v0.abs());
        if c1 <= 0.0 {
            return if c0 > 0.0 { v0 * v0 / (2.0 * c0) } else { f64::INFINITY };
        }
        if c0 <= 0.0 {
            return f64::INFINITY;
        }
        // dv/dt = -(c0 + c1 v): x = v0/c1 - c0/c1^2 ln(1 + c1 v0 / c0).
        v0 / c1 - c0 / (c1 * c1) * (1.0 + c1 * v0 / c0).ln()
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Vehicle {
    pub params: VehicleParams,
    /// Rear axle centre in the world, m.
    pub pos: Vec2,
    /// Heading, rad counter-clockwise from east.
    pub yaw: f64,
    /// Speed along the heading, m/s (negative backwards).
    pub speed: f64,
    /// Net acceleration during the last step, m/s^2.
    pub accel: f64,
    pub yaw_rate: f64,
    /// Where the servo is, 0..1, and the steering angle that gives.
    pub servo: f64,
    pub steer: f64,
    /// Motor current during the last step, A (positive pushes forwards).
    pub motor_current: f64,
    /// Voltage at the motor as a fraction of the battery voltage.
    pub duty: f64,
    /// Distance driven, m (forwards and backwards both count), and the net distance.
    pub odometer: f64,
    pub net_distance: f64,
}

impl Vehicle {
    /// A car at rest with its wheels straight.
    pub fn new(params: VehicleParams, pos: Vec2, yaw: f64) -> Vehicle {
        let servo = params.servo_offset - params.steer_bias * params.servo_gain;
        let steer = params.steering_for_servo(servo);
        Vehicle { params, pos, yaw, speed: 0.0, accel: 0.0, yaw_rate: 0.0, servo, steer, motor_current: 0.0, duty: 0.0, odometer: 0.0, net_distance: 0.0 }
    }

    /// True electrical RPM of the motor.
    pub fn erpm(&self) -> f64 {
        self.speed * self.params.erpm_per_mps
    }

    /// Advance by `dt` seconds. `servo_cmd` is the position the servo is told to hold
    /// (None: no signal, it stays where it is).
    pub fn step(&mut self, dt: f64, drive: Drive, servo_cmd: Option<f64>) {
        let p = &self.params;

        // Steering: the servo slews towards its command.
        if let Some(cmd) = servo_cmd {
            let max = p.servo_rate * dt;
            self.servo += (cmd.clamp(0.0, 1.0) - self.servo).clamp(-max, max);
        }
        self.steer = p.steering_for_servo(self.servo);

        // Drivetrain: the motor current this drive mode gives at this speed.
        let v = self.speed;
        let bemf = p.volts_per_mps * v;
        let r = p.winding_ohm.max(1e-6);
        // The bridge cannot apply more than the battery, which bounds the current.
        let by_voltage = |i: f64| i.clamp((-p.battery_v - bemf) / r, (p.battery_v - bemf) / r);
        let current = match drive {
            Drive::Released => 0.0,
            Drive::Current(i) => by_voltage(i),
            Drive::Brake(i) if v != 0.0 => -v.signum() * i.abs().min((bemf / r).abs()),
            Drive::Brake(_) => 0.0,
            Drive::Duty { duty, current_limit } => ((duty * p.battery_v - bemf) / r).clamp(-current_limit.abs(), current_limit.abs()),
        };
        // Force at the wheels, limited by what tyres and gears transmit.
        let force = current * p.accel_per_amp;
        let force = if v > 0.0 {
            force.clamp(-p.brake_max, p.accel_max)
        } else if v < 0.0 {
            force.clamp(-p.accel_max, p.brake_max)
        } else {
            force.clamp(-p.accel_max, p.accel_max)
        };
        self.motor_current = if p.accel_per_amp > 0.0 { force / p.accel_per_amp } else { current };
        self.duty = ((bemf + self.motor_current * r) / p.battery_v).clamp(-1.0, 1.0);

        let v_new = if v == 0.0 {
            // Static friction holds the car until the motor overcomes it.
            if force.abs() <= p.drag_decel {
                0.0
            } else {
                (force - force.signum() * p.drag_decel) * dt
            }
        } else {
            let a = force - v.signum() * (p.drag_decel + p.drag_per_speed * v.abs());
            let vn = v + a * dt;
            if vn * v < 0.0 {
                // Came to rest within the step. It only sets off the other way if the motor
                // pushes that way harder than friction holds (a brake never does).
                let pushes_on = !matches!(drive, Drive::Released | Drive::Brake(_)) && force.abs() > p.drag_decel;
                if pushes_on {
                    let rest = 1.0 - (v.abs() / (a.abs() * dt)).min(1.0);
                    (force - force.signum() * p.drag_decel) * dt * rest
                } else {
                    0.0
                }
            } else {
                vn
            }
        };
        let v_new = if v_new.abs() < 1e-9 { 0.0 } else { v_new };

        // Kinematics with the mean speed of the step, along the mean heading.
        let v_mid = (v + v_new) / 2.0;
        self.yaw_rate = v_mid * self.steer.tan() / p.wheelbase;
        let yaw_mid = self.yaw + self.yaw_rate * dt / 2.0;
        self.pos = self.pos + Vec2::from_angle(yaw_mid) * (v_mid * dt);
        self.yaw = wrap_pi(self.yaw + self.yaw_rate * dt);
        self.accel = (v_new - v) / dt;
        self.speed = v_new;
        self.odometer += (v_mid * dt).abs();
        self.net_distance += v_mid * dt;
    }

    /// A point given in the car's frame (x ahead of the rear axle, y to the left), in the world.
    pub fn to_world(&self, p: Vec2) -> Vec2 {
        self.pos + p.rotated(self.yaw)
    }

    /// World velocity of a point fixed to the car, given in the car's frame.
    pub fn point_velocity(&self, p: Vec2) -> Vec2 {
        // v + omega x r.
        let r = p.rotated(self.yaw);
        Vec2::from_angle(self.yaw) * self.speed + v2(-r.y, r.x) * self.yaw_rate
    }

    /// The car's outline on the ground.
    pub fn outline(&self) -> Polygon {
        let p = &self.params;
        let center = self.to_world(v2((p.front_x - p.rear_x) / 2.0, 0.0));
        Polygon::rect(center, p.front_x + p.rear_x, 2.0 * p.half_width, self.yaw)
    }

    /// Where the four wheels touch the ground.
    pub fn wheels(&self) -> [Vec2; 4] {
        let (l, h) = (self.params.wheelbase, self.params.track / 2.0);
        [self.to_world(v2(0.0, h)), self.to_world(v2(0.0, -h)), self.to_world(v2(l, h)), self.to_world(v2(l, -h))]
    }
}

/// The nearest thing to the car.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Nearest {
    /// Gap between the car's outline and the thing, m; 0 is contact.
    pub dist: f64,
    pub target: Target,
}

/// How close the car is to what it could hit.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Proximity {
    /// Nearest wall or obstacle the car cannot pass over or under.
    pub fixed: Option<Nearest>,
    /// Nearest person present.
    pub person: Option<Nearest>,
    /// A wheel is over a drop-off.
    pub over_drop: Option<usize>,
    /// How far the wheel nearest to a drop-off is from its edge (0 once over it), and
    /// which drop-off.
    pub edge: Option<(f64, usize)>,
}

impl Proximity {
    /// The smallest gap to anything, if there is anything.
    pub fn min_dist(&self) -> Option<f64> {
        match (self.fixed, self.person) {
            (Some(a), Some(b)) => Some(a.dist.min(b.dist)),
            (a, b) => a.or(b).map(|n| n.dist),
        }
    }

    /// What the car is touching, if anything.
    pub fn contact(&self) -> Option<Target> {
        [self.person, self.fixed].into_iter().flatten().find(|n| n.dist <= 0.0).map(|n| n.target)
    }
}

/// Measure the car's real outline against everything in the world at time `t`.
pub fn proximity(car: &Vehicle, world: &World, t: f64) -> Proximity {
    let outline = car.outline();
    let (low, high) = (car.params.ground_clearance, car.params.height);
    // Things entirely above the car or flat enough to roll over do not count.
    let in_the_way = |z_min: f64, z_max: f64| z_min < high && z_max > low;
    let mut out = Proximity::default();
    let nearer = |slot: &mut Option<Nearest>, dist: f64, target: Target| {
        if slot.is_none_or(|n| dist < n.dist) {
            *slot = Some(Nearest { dist, target });
        }
    };
    for (i, w) in world.walls.iter().enumerate() {
        if in_the_way(w.z_min, w.z_max) {
            nearer(&mut out.fixed, outline.distance_to_segment(w.a, w.b), Target::Wall(i));
        }
    }
    for (i, o) in world.obstacles.iter().enumerate() {
        if !in_the_way(o.z_min, o.z_max) {
            continue;
        }
        let dist = match o.shape {
            Shape::Round { .. } => {
                // The widest part within the car's height.
                let r = [o.z_min.max(low), o.z_max.min(high)].into_iter().filter_map(|z| o.radius_at(z)).fold(0.0, f64::max);
                outline.distance_to_circle(o.center, r)
            }
            Shape::Box { .. } => outline.distance_to_polygon(&o.polygon().unwrap()),
        };
        nearer(&mut out.fixed, dist, Target::Obstacle(i));
    }
    for (i, p) in world.persons.iter().enumerate() {
        if let Some(pos) = p.position(t) {
            nearer(&mut out.person, outline.distance_to_circle(pos, p.radius), Target::Person(i));
        }
    }
    out.over_drop = car.wheels().into_iter().find_map(|w| world.drop_at(w));
    for (i, d) in world.drops.iter().enumerate() {
        for w in car.wheels() {
            let dist = if d.region.contains(w) { 0.0 } else { d.region.distance_to_point(w) };
            if out.edge.is_none_or(|(nearest, _)| dist < nearest) {
                out.edge = Some((dist, i));
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::world::{drop_off, keyframes, wall, Obstacle, Person, CONCRETE};
    use std::f64::consts::{FRAC_PI_2, TAU};

    const DT: f64 = 0.002;

    fn car() -> Vehicle {
        Vehicle::new(VehicleParams::default(), v2(0.0, 0.0), 0.0)
    }

    fn run(car: &mut Vehicle, secs: f64, drive: Drive, servo: Option<f64>) {
        for _ in 0..(secs / DT).round() as usize {
            car.step(DT, drive, servo);
        }
    }

    /// The simulated car is by default the car `config/robocar.toml` describes. If someone
    /// retunes the config, this fails and the simulator's defaults have to follow (or the
    /// difference be made deliberately, in a scenario).
    #[test]
    fn defaults_are_the_car_the_config_describes() {
        let text = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../config/robocar.toml")).unwrap();
        let cfg = robocar_hw::config::RobocarConfig::parse(&text).unwrap();
        let get = |node: &str, key: &str| -> f64 {
            let params = cfg.nodes[node]["params"].as_table().unwrap();
            let v = &params[key];
            v.as_float().or_else(|| v.as_integer().map(|i| i as f64)).unwrap()
        };
        let p = VehicleParams::default();
        assert_eq!(p.erpm_per_mps, get("vesc", "speed_to_erpm_gain"));
        assert_eq!(get("vesc", "speed_to_erpm_offset"), 0.0);
        assert_eq!(p.servo_gain, get("vesc", "steering_angle_to_servo_gain"));
        assert_eq!(p.servo_offset, get("vesc", "steering_angle_to_servo_offset"));
        assert_eq!(p.wheelbase, get("vesc", "wheelbase"));
        assert_eq!(p.front_x, get("safety", "front_x"));
        assert_eq!(p.rear_x, get("safety", "rear_x"));
        assert_eq!(p.half_width, get("safety", "half_width"));
    }

    #[test]
    fn released_car_coasts_against_drag_only() {
        let mut c = car();
        c.speed = 1.2;
        let mut t = 0.0;
        while c.speed > 0.0 {
            c.step(DT, Drive::Released, None);
            t += DT;
            assert!(t < 10.0);
        }
        // dv/dt = -(0.6 + 0.15 v) from 1.2 m/s: 1.004 m, in 1.75 s.
        let want = c.params.coast_distance(1.2);
        assert!((want - 1.0036).abs() < 1e-3, "{want}");
        assert!((c.odometer - want).abs() < 0.005, "{} vs {want}", c.odometer);
        assert!((t - (1.3f64).ln() / 0.15).abs() < 0.01, "{t}");
        // And it stays put.
        run(&mut c, 1.0, Drive::Released, None);
        assert_eq!(c.speed, 0.0);
        assert!((c.pos.x - want).abs() < 0.005 && c.pos.y.abs() < 1e-9);
    }

    #[test]
    fn brake_current_brakes_in_proportion_and_never_reverses() {
        let stop = |amps: f64| {
            let mut c = car();
            c.speed = 1.2;
            run(&mut c, 5.0, Drive::Brake(amps), None);
            assert_eq!(c.speed, 0.0, "a brake holds the car at rest, it does not back it up");
            c.odometer
        };
        let (coast, soft, hard) = (stop(0.0), stop(5.0), stop(20.0));
        assert!((coast - 1.0036).abs() < 0.005);
        assert!(soft < coast && hard < soft, "{coast} {soft} {hard}");
        // 20 A is 3.3 m/s^2 plus drag, down to 0.67 m/s (0.12 m); below that the motor
        // cannot generate 20 A any more (0.44 V into 0.022 ohm) and the brake fades (0.09 m).
        assert!((hard - 0.21).abs() < 0.02, "{hard}");
        // The sign of a brake current does not matter, and going backwards it pushes forwards.
        let mut c = car();
        c.speed = -1.0;
        c.step(DT, Drive::Brake(-10.0), None);
        assert!(c.motor_current > 9.9 && c.accel > 0.0);
        // At rest it does nothing at all: no holding force.
        let mut c = car();
        c.step(DT, Drive::Brake(30.0), None);
        assert_eq!((c.speed, c.motor_current), (0.0, 0.0));
    }

    #[test]
    fn shorted_motor_brakes_hard_at_speed_and_softly_near_rest() {
        let short = Drive::Duty { duty: 0.0, current_limit: 60.0 };
        let mut c = car();
        c.speed = 3.0;
        c.step(DT, short, None);
        // 3 m/s is 1.98 V of back-EMF into 0.022 ohm: 90 A, limited to 60 A, and that to the
        // 4 m/s^2 the tyres hold.
        assert!((c.accel + 4.0 + 0.6 + 0.45).abs() < 0.01, "{}", c.accel);
        let mut c = car();
        c.speed = 0.2;
        c.step(DT, short, None);
        // 0.2 m/s: 0.132 V, 6 A, 0.99 m/s^2 plus drag.
        assert!((c.motor_current + 6.0).abs() < 0.05, "{}", c.motor_current);
        assert!((c.accel + 0.99 + 0.63).abs() < 0.02, "{}", c.accel);
        // Altogether it stops far sooner than coasting.
        let mut c = car();
        c.speed = 1.2;
        run(&mut c, 5.0, short, None);
        assert_eq!(c.speed, 0.0);
        assert!(c.odometer < 0.35, "{}", c.odometer);
    }

    #[test]
    fn current_accelerates_and_static_friction_holds() {
        // 2 A is 0.33 m/s^2, less than the 0.6 m/s^2 of friction: the car does not move.
        let mut c = car();
        run(&mut c, 1.0, Drive::Current(2.0), None);
        assert_eq!(c.speed, 0.0);
        // 10 A: 1.65 - 0.6 = 1.05 m/s^2 at first.
        let mut c = car();
        c.step(DT, Drive::Current(10.0), None);
        assert!((c.accel - 1.05).abs() < 1e-6, "{}", c.accel);
        run(&mut c, 1.0, Drive::Current(10.0), None);
        assert!(c.speed > 0.9 && c.speed < 1.05, "{}", c.speed);
        // A huge current is limited by traction.
        let mut c = car();
        c.step(DT, Drive::Current(60.0), None);
        assert!((c.accel - (4.0 - 0.6)).abs() < 1e-6);
        // Backwards.
        let mut c = car();
        run(&mut c, 1.0, Drive::Current(-10.0), None);
        assert!(c.speed < -0.9 && c.pos.x < -0.4 && c.net_distance < 0.0 && c.odometer > 0.4);
        // Reversing the current on a moving car stops it and drives it the other way.
        run(&mut c, 3.0, Drive::Current(10.0), None);
        assert!(c.speed > 0.5);
    }

    #[test]
    fn duty_cycle_sets_the_speed() {
        // 10 % of 14.8 V is 1.48 V: 2.24 m/s without load, 2.06 m/s against drag (which takes
        // 5.5 A, and those drop 0.12 V in the windings).
        let mut c = car();
        run(&mut c, 4.0, Drive::Duty { duty: 0.1, current_limit: 60.0 }, None);
        assert!((c.speed - 2.059).abs() < 0.01, "{}", c.speed);
        assert!((c.duty - 0.1).abs() < 0.005, "{}", c.duty);
        assert!((c.erpm() - c.speed * 4614.0).abs() < 1e-9);
    }

    #[test]
    fn steering_follows_the_true_servo_mapping() {
        let p = VehicleParams::default();
        assert!(p.steering_for_servo(0.5304).abs() < 1e-12);
        // The node clamps the servo to 0.15..0.85: that is all the steering there is.
        assert!((p.steering_for_servo(0.15) - 0.3135).abs() < 1e-4);
        assert!((p.steering_for_servo(0.85) + 0.2634).abs() < 1e-4);
        assert_eq!(p.steering_for_servo(-5.0), 0.5, "mechanical stop");
        // The servo needs time: 0.38 units at 4 units/s.
        let mut c = car();
        assert!(c.steer.abs() < 1e-12);
        c.step(DT, Drive::Released, Some(0.15));
        assert!((c.servo - (0.5304 - 0.008)).abs() < 1e-12);
        run(&mut c, 0.05, Drive::Released, Some(0.15));
        assert!(c.steer > 0.1 && c.steer < 0.25);
        run(&mut c, 0.1, Drive::Released, Some(0.15));
        assert!((c.steer - 0.3135).abs() < 1e-4);
        // Without a signal it stays.
        run(&mut c, 0.5, Drive::Released, None);
        assert!((c.steer - 0.3135).abs() < 1e-4);
    }

    #[test]
    fn drives_the_circle_the_bicycle_model_says() {
        let mut c = car();
        // Put the wheels at a known angle without waiting for the servo.
        let delta: f64 = 0.25;
        c.servo = c.params.servo_gain * delta + c.params.servo_offset;
        c.speed = 1.0;
        let radius = c.params.wheelbase / delta.tan();
        // Keep the speed with just enough current to cancel drag.
        let hold = Drive::Current((0.6 + 0.15) / 0.165);
        let steps = (TAU * radius / 1.0 / DT).round() as usize;
        let mut max_r_err: f64 = 0.0;
        for i in 0..steps {
            c.step(DT, hold, None);
            // The rear axle stays on the circle around (0, radius).
            max_r_err = max_r_err.max((c.pos.dist(v2(0.0, radius)) - radius).abs());
            if i == steps / 4 {
                assert!((wrap_pi(c.yaw - FRAC_PI_2)).abs() < 0.01, "a quarter turn left: {}", c.yaw);
            }
        }
        assert!(max_r_err < 1e-3, "{max_r_err}");
        assert!(c.pos.norm() < 0.01, "back at the start: {:?}", c.pos);
        assert!((c.speed - 1.0).abs() < 1e-6);
        assert!((c.yaw_rate - 1.0 / radius).abs() < 1e-6);
        assert!((c.odometer - TAU * radius).abs() < 0.01);
        // A point at the nose moves faster than the rear axle and sideways.
        let nose = c.point_velocity(v2(0.45, 0.0));
        assert!(nose.norm() > 1.0);
    }

    #[test]
    fn outline_and_wheels() {
        let c = Vehicle::new(VehicleParams::default(), v2(10.0, 5.0), FRAC_PI_2);
        let o = c.outline();
        // Facing north: the nose is 0.45 m north of the rear axle, the tail 0.10 m south.
        assert!(o.contains(v2(10.0, 5.44)) && !o.contains(v2(10.0, 5.46)));
        assert!(o.contains(v2(10.0, 4.91)) && !o.contains(v2(10.0, 4.89)));
        assert!(o.contains(v2(9.86, 5.2)) && !o.contains(v2(9.84, 5.2)));
        let w = c.wheels();
        assert!((w[2].y - 5.33).abs() < 1e-9 && (w[2].x - 9.87).abs() < 1e-9, "front left: {:?}", w[2]);
    }

    #[test]
    fn proximity_measures_the_real_outline() {
        let world = World {
            walls: vec![wall("ahead", v2(3.0, -2.0), v2(3.0, 2.0))],
            obstacles: vec![
                Obstacle::cone("cone", v2(1.0, 0.5)),
                Obstacle::boxed("beam", "overhang", v2(0.2, 0.0), 0.2, 2.0, 0.0, 0.8, 1.0, CONCRETE),
                Obstacle::boxed("paint", "marking", v2(0.2, 0.0), 0.2, 2.0, 0.0, 0.0, 0.005, CONCRETE),
            ],
            persons: vec![Person::new("p", keyframes(&[(5.0, 0.0, -2.0), (9.0, 0.0, -0.3)]), true)],
            drops: vec![drop_off("dock", v2(-3.0, -1.0), v2(-1.0, 1.0), 0.5)],
            ..Default::default()
        };
        let mut c = car();
        let pr = proximity(&c, &world, 0.0);
        // The overhang and the paint the car is standing in do not count. The cone's base
        // (r 0.075 at the ground, 0.071 at the car's clearance height) is the nearest.
        let n = pr.fixed.unwrap();
        assert_eq!(n.target, Target::Obstacle(0));
        let gap = v2(0.45, 0.15).dist(v2(1.0, 0.5)) - world.obstacles[0].radius_at(0.02).unwrap();
        assert!((n.dist - gap).abs() < 1e-9, "{} vs {gap}", n.dist);
        assert_eq!(pr.person, None);
        assert_eq!(pr.contact(), None);
        assert_eq!(pr.over_drop, None);
        // A person walks up to the car's right side: 2.0 - 0.15 - 0.25 away at first.
        let pr = proximity(&c, &world, 5.0);
        assert!((pr.person.unwrap().dist - 1.6).abs() < 1e-9);
        assert!((pr.min_dist().unwrap() - gap).abs() < 1e-9);
        // At the end the person overlaps the car.
        assert_eq!(proximity(&c, &world, 9.0).contact(), Some(Target::Person(0)));
        // Driving into the wall.
        c.pos = v2(2.5, 0.0);
        let pr = proximity(&c, &world, 0.0);
        assert!((pr.fixed.unwrap().dist - 0.05).abs() < 1e-9);
        c.pos = v2(2.56, 0.0);
        assert_eq!(proximity(&c, &world, 0.0).contact(), Some(Target::Wall(0)));
        // Backing over the edge of the dock: the rear wheels go first.
        c.pos = v2(-0.95, 0.0);
        assert_eq!(proximity(&c, &world, 0.0).over_drop, None);
        c.pos = v2(-1.05, 0.0);
        assert_eq!(proximity(&c, &world, 0.0).over_drop, Some(0));
    }
}
