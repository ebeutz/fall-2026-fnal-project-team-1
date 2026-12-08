//! The safety matrix, closed loop: the situations of the README's "Safety governor" and
//! "What the camera cannot see", driven on the simulated car, each asserting on what the car
//! physically did. The unit tests beside the code (`safety.rs`, `teleop.rs`, `control.rs`,
//! `vesc.rs`, `car.rs`) take each rule alone; here they act together, with the actuator's
//! lag, the camera's latency and frame rate, missed detections and noisy distances.
//!
//! The numbers printed are what the car did; run with `--nocapture` to see them.

use crate::sim::*;
use crate::world::*;
use robocar_autonomy::codes::safety as st;
use robocar_core::msgs::Gamepad;

/// Distance the car moved between two times, from the trace.
fn moved(sim: &Sim, from: f64, until: f64) -> f64 {
    let s: Vec<&Sample> = sim.out.trace.iter().filter(|s| s.t >= from && s.t <= until).collect();
    s.windows(2).map(|w| (w[1].pose.x - w[0].pose.x).hypot(w[1].pose.y - w[0].pose.y)).sum()
}

/// Highest speed between two times.
fn fastest(sim: &Sim, from: f64, until: f64) -> f64 {
    sim.out.trace.iter().filter(|s| s.t >= from && s.t <= until).map(|s| s.v.abs()).fold(0.0, f64::max)
}

fn said(sim: &Sim, what: &str) -> Option<f64> {
    sim.out.alerts.iter().find(|(_, a)| a.contains(what)).map(|(t, _)| *t)
}

fn imu() -> ImuModel {
    ImuModel { enabled: true, ..Default::default() }
}

/// A gyroscope without its bias: with the accelerometer off nothing measures the bias
/// standing still, and the heading hold drifts with it (README, "Known limits"), so a car
/// driven "straight" passes a little to the side of what it was aimed at. The scenarios
/// about braking aim the car straight at things.
fn true_gyro() -> GyroModel {
    GyroModel { bias: 0.0, ..Default::default() }
}

/// Stick functions for `Setup::teleop`: full stick straight ahead from 1 s on, at a speed.
fn at_05(t: f64) -> Option<(f64, f64)> {
    (t >= 1.0).then_some((0.5, 0.0))
}
fn at_10(t: f64) -> Option<(f64, f64)> {
    (t >= 1.0).then_some((1.0, 0.0))
}
fn at_15(t: f64) -> Option<(f64, f64)> {
    (t >= 1.0).then_some((1.5, 0.0))
}
fn at_20(t: f64) -> Option<(f64, f64)> {
    (t >= 1.0).then_some((2.0, 0.0))
}
fn at_25(t: f64) -> Option<(f64, f64)> {
    (t >= 1.0).then_some((2.5, 0.0))
}
fn at_30(t: f64) -> Option<(f64, f64)> {
    (t >= 1.0).then_some((3.0, 0.0))
}
const SPEEDS: [(f64, Stick); 6] = [(0.5, at_05), (1.0, at_10), (1.5, at_15), (2.0, at_20), (2.5, at_25), (3.0, at_30)];

// ------------------------------------------------------------------------------------
// Braking distance against speed, the camera's latency and frame rate.

/// Full stick at a parked car and at a cone, at every controller speed, with cameras from
/// fast to slow (frame rate, capture-to-detections latency) and three seeds (distance noise,
/// missed detections). The frame's age is reaction time: a later camera must make the car
/// slower, never let it touch. The car stops `stop_distance` short or a little less (the
/// actuator's lag, distance noise).
#[test]
fn braking_distance_across_speeds_and_cameras() {
    for (what, obstacle, radius) in [("parked car", Obstacle::vehicle((13.0, 0.0)), 0.9), ("cone", Obstacle::cone((12.0, 0.0), 0.15), 0.15)] {
        for (rate, latency) in [(30.0, 0.05), (15.0, 0.1), (10.0, 0.15), (10.0, 0.3), (5.0, 0.45)] {
            let mut line = String::new();
            for (speed, stick) in SPEEDS {
                let mut nearest = f64::INFINITY;
                for seed in 1..=3 {
                    let mut setup = Setup { seed, obstacles: vec![obstacle], teleop: Some(stick), gyro: true_gyro(), ..Default::default() };
                    setup.camera.rate_hz = rate;
                    setup.camera.latency = latency;
                    let mut sim = Sim::new(setup);
                    sim.run_until(30.0);
                    assert!(sim.out.contact_speed.is_none(), "{what}, {rate} Hz, {latency} s, {speed} m/s, seed {seed}: touched at {:?} m/s", sim.out.contact_speed);
                    assert_eq!(sim.v, 0.0, "{what}, {rate} Hz, {latency} s, {speed} m/s, seed {seed}: still rolling");
                    nearest = nearest.min(sim.out.min_gap);
                }
                // The governor gives the cone 0.2 m of radius (it is 0.15) and the car 1.0 m
                // (it is 0.9): 0.05 and 0.1 m more than stop_distance, less what the noise
                // and the lag take.
                assert!(nearest > 0.15, "{what}, {rate} Hz, {latency} s, {speed} m/s: {nearest}");
                line += &format!(" {speed:.1} m/s {nearest:4.2} m;");
            }
            println!("at a {what} ({radius} m), camera {rate:2} Hz {latency:.2} s late:{line}");
        }
    }
}

/// The camera only finds an object from so far away (a cone that is 15 pixels tall, a
/// person in the dark). The governor takes everything not seen within `max_range` (10 m) as
/// open road, so the car is only as safe as the detector's real range: printed here is how
/// near the car came to a cone that the camera finds from 4, 6, 8 and 15 m, at each speed.
/// From 8 m on this must hold at every speed. In the simulation even 4 m is enough, but
/// only because the simulated car brakes at 4 m/s² where the governor plans with 1: on a
/// slippery or downhill road the real car may not (README, "Known limits": check the
/// detector's range on the phone).
#[test]
fn the_detector_must_see_as_far_as_the_car_needs_to_stop() {
    for range in [4.0, 6.0, 8.0, 15.0] {
        let mut line = String::new();
        let mut touched_from = None;
        for (speed, stick) in SPEEDS {
            let mut setup = Setup { obstacles: vec![Obstacle::cone((25.0, 0.0), 0.15)], teleop: Some(stick), gyro: true_gyro(), ..Default::default() };
            setup.camera.range = range;
            setup.camera.miss = 0.0;
            let mut sim = Sim::new(setup);
            sim.run_until(30.0);
            if sim.out.contact_speed.is_some() && touched_from.is_none() {
                touched_from = Some(speed);
            }
            line += &match sim.out.contact_speed {
                Some(v) => format!(" {speed:.1} m/s: HIT at {v:.2};"),
                None => format!(" {speed:.1} m/s: {:.2} m;", sim.out.min_gap),
            };
        }
        println!("cone found from {range:4.1} m:{line}");
        if range >= 8.0 {
            assert_eq!(touched_from, None, "found from {range} m");
        }
    }
}

// ------------------------------------------------------------------------------------
// People.

/// A person steps out in front of the car (from between parked cars) at 1.5 to 8 m, while
/// it drives by hand at 1 to 3 m/s. When the car can still stop (the camera's period and
/// latency, a control cycle, the VESC's lag, and braking at 4 m/s²) it must not touch them;
/// when it cannot, it must have been braking hard for all it could.
#[test]
fn a_person_steps_out_in_front() {
    for (speed, stick) in [(1.0, at_10 as Stick), (2.0, at_20), (3.0, at_30)] {
        let mut line = String::new();
        for ahead in [1.5, 2.5, 4.0, 6.0, 8.0] {
            // The car is at full speed by 4 s; the person appears `ahead` m in front of
            // its bumper at 6 s.
            let mut probe = Sim::new(Setup { teleop: Some(stick), gyro: true_gyro(), ..Default::default() });
            probe.run_until(6.0);
            let x = probe.pose.x + 0.45 + ahead + 0.25;
            let setup = Setup { teleop: Some(stick), gyro: true_gyro(), obstacles: vec![Obstacle::person((x, probe.pose.y), 6.0, 1e9)], ..Default::default() };
            let mut sim = Sim::new(setup);
            sim.run_until(20.0);
            let v0 = probe.v;
            // The worst delay: a frame period, the latency, a cycle, the VESC's command
            // latency and its speed loop starting to brake.
            let delay = 0.1 + 0.15 + 0.05 + 0.02 + 0.1;
            let can_stop = v0 * delay + v0 * v0 / (2.0 * 4.0) < ahead;
            // When the governor first held the car back for them: within a frame period,
            // the latency and a cycle (the camera calls a person "in the path" within 4 m;
            // inside person_stop_distance, 3 m, that is a stop).
            let first = |states: &[u8]| sim.out.trace.iter().find(|s| s.t >= 6.0 && states.contains(&s.safety_state)).map(|s| s.t - 6.0);
            let soon = |t: Option<f64>| t.is_some_and(|t| t <= 0.1 + 0.15 + 0.05 + 0.01);
            line += &match sim.out.contact_speed {
                Some(v) => format!(" {ahead} m: HIT at {v:.2} m/s;"),
                None => format!(" {ahead} m: {:.2} m;", sim.out.min_gap),
            };
            if can_stop {
                assert!(sim.out.contact_speed.is_none(), "{speed} m/s, {ahead} m: hit at {:?}", sim.out.contact_speed);
            } else if let Some(v) = sim.out.contact_speed {
                assert!(v < v0, "{speed} m/s, {ahead} m: did not brake ({v})");
            }
            if ahead + 0.25 < 3.0 {
                assert!(soon(first(&[st::STOP_PERSON])), "{speed} m/s, {ahead} m: first stop {:?} s after they appeared", first(&[st::STOP_PERSON]));
            } else if ahead + 0.25 < 4.0 {
                assert!(soon(first(&[st::SLOW, st::STOP_PERSON])), "{speed} m/s, {ahead} m: slowed {:?} s after they appeared", first(&[st::SLOW, st::STOP_PERSON]));
            }
            // Standing in front of them at the end. (After a touch the simulated car drives
            // through them, a solid world it is not: then there is nothing more to check.)
            if sim.out.contact_speed.is_none() {
                assert_eq!(sim.v, 0.0, "{speed} m/s, {ahead} m: did not stay stopped");
            }
        }
        println!("person steps out in front of the car at {speed} m/s:{line}");
    }
}

/// People beside the path (the drawn line of a footpath, a crowd on the pavement): not in
/// the path, so not stopped for, and the car passes at its speed without touching them.
/// Turning towards them it slows.
#[test]
fn people_beside_the_path_are_passed() {
    fn straight(t: f64) -> Option<(f64, f64)> {
        (t >= 1.0).then_some((1.5, 0.0))
    }
    // The camera calls a person in the path within 0.6 m of the centre line (their near
    // side). 1.2 m to their centre: their near side is 0.9 m out, and the simulated
    // detector puts the near side's point at the centre's bearing, which brings it nearer
    // the line the closer the car comes: 0.72 m at 2 m, where they leave the picture. (At
    // 1.0 m it came to 0.6 m and with the noise they were in the path: stopped for, rightly
    // by what the camera said.)
    for side in [1.2, 1.5, 2.0] {
        let obstacles = (1..=4).map(|k| Obstacle::person((6.0 + 4.0 * k as f64, if k % 2 == 0 { side } else { -side }), 0.0, 1e9)).collect();
        let setup = Setup { teleop: Some(straight), obstacles, gyro: true_gyro(), ..Default::default() };
        let mut sim = Sim::new(setup);
        sim.run_until(20.0);
        let slowest = sim.out.trace.iter().filter(|s| s.t > 3.0 && s.pose.x < 22.0).map(|s| s.v).fold(f64::INFINITY, f64::min);
        let stopped_for_person = sim.out.trace.iter().any(|s| s.safety_state == st::STOP_PERSON);
        println!("people {side} m beside the line: slowest {slowest:.2} m/s, nearest {:.2} m, stopped for them: {stopped_for_person}", sim.out.min_gap);
        assert!(sim.out.contact_speed.is_none() && !stopped_for_person);
        assert!(slowest > 1.4, "{side} m: slowed to {slowest}");
    }
}

/// A person walks across the path at 1.2 m/s, 12 m ahead, while the car drives by hand at
/// 2 m/s: it stops more than 2 m from them, waits until they are across and `person_hold`
/// more, then goes on by itself (the stick still held).
#[test]
fn a_person_crosses_the_path() {
    fn stick(t: f64) -> Option<(f64, f64)> {
        (t >= 1.0).then_some((2.0, 0.0))
    }
    for seed in 1..=3 {
        // Positions every 0.1 s, from 3 m right of the path to 3 m left, from 4 s.
        let obstacles = (0..=50).map(|k| Obstacle::person((14.0, -3.0 + 0.12 * k as f64), 4.0 + 0.1 * k as f64, 4.1 + 0.1 * k as f64)).collect();
        let setup = Setup { seed, teleop: Some(stick), obstacles, gyro: true_gyro(), ..Default::default() };
        let mut sim = Sim::new(setup);
        sim.run_until(20.0);
        let resumed = sim.out.trace.iter().find(|s| s.t > 9.1 && s.v > 0.5).map(|s| s.t);
        println!("person crossing 12 m ahead at 2 m/s, seed {seed}: nearest {:.2} m, going again at {resumed:?} s (across at 9.1 s)", sim.out.min_gap);
        assert!(sim.out.contact_speed.is_none() && sim.out.min_gap > 2.0, "{}", sim.out.min_gap);
        assert!(resumed.is_some_and(|t| t < 12.0), "{resumed:?}");
    }
}

/// A person standing in the path 20 m ahead, the car driven at them by hand at 2 m/s, the
/// camera's boxes placed as the app places them (`PixelCamera`: 0.20 m up, the tilt 2°
/// wrong either way, the box's bottom 3 px low). The car must not stop for them while they
/// are far (the user's report: it stopped for people really far away), and must stop
/// short of them when they are near. The ground alone, as before, with the tilt 2° too far
/// down, slowed from 19 m and stopped 9 m short of them. Then a person stepping out 2.5 m
/// in front of the car: stopped for, without touching, with the tilt 2° wrong either way.
#[test]
fn a_far_person_does_not_stop_the_car_a_near_one_does() {
    fn stick(t: f64) -> Option<(f64, f64)> {
        (t >= 1.0).then_some((2.0, 0.0))
    }
    let mut legacy_stop = 0.0;
    for (tilt, ground_only) in [(0.0, false), (2.0, false), (-2.0, false), (2.0, true)] {
        let pixels = PixelCamera { tilt_error_deg: tilt, bottom_error_px: 3.0, ground_only, ..Default::default() };
        let camera = CameraModel { range: 25.0, pixels: Some(pixels), ..Default::default() };
        let person = 20.0;
        let setup = Setup { teleop: Some(stick), gyro: true_gyro(), camera, obstacles: vec![Obstacle::person((person, 0.0), 0.0, 1e9)], ..Default::default() };
        let mut sim = Sim::new(setup);
        sim.run_until(25.0);
        // The gap from the bumper (0.45 m ahead of the pose) to the person's near side.
        let gap = |s: &Sample| person - 0.25 - s.pose.x - 0.45;
        let first = |states: &[u8]| sim.out.trace.iter().find(|s| states.contains(&s.safety_state)).map(gap);
        let (stop, slow) = (first(&[st::STOP_PERSON]), first(&[st::SLOW, st::STOP_PERSON]));
        println!("person 20 m ahead, tilt {tilt:+}° wrong{}: first slowed {slow:.1?} m from them, first stopped {stop:.1?} m, standing {:.2} m from them", if ground_only { ", the ground alone" } else { "" }, sim.out.min_gap);
        assert!(sim.out.contact_speed.is_none(), "tilt {tilt}: touched at {:?}", sim.out.contact_speed);
        assert!(stop.is_some() && sim.v == 0.0, "tilt {tilt}: never stopped");
        if ground_only {
            legacy_stop = stop.unwrap();
        } else {
            // With the tilt right, slowed within the path's 4 m and stopped at
            // person_stop_distance (3 m); with it 2° too far down the ground brings them
            // nearer than they are (a 5 m person reads 3-4 m: 2° is four times the standing
            // tilt's σ), but never from further than 7 m (slowing) or 5.5 m (stopping).
            let (slow_max, stop_max) = if tilt == 0.0 { (4.5, 3.5) } else { (7.0, 5.5) };
            assert!(slow.unwrap() < slow_max && stop.unwrap() < stop_max, "tilt {tilt}: held back {slow:?} / {stop:?} m from them");
            assert!(sim.out.min_gap > 0.3 && stop.unwrap() > 1.0, "tilt {tilt}: stopped only {stop:?}, came to {}", sim.out.min_gap);
        }
    }
    assert!(legacy_stop > 6.0, "the ground alone stopped {legacy_stop} m short");
    for tilt in [-2.0, 0.0, 2.0] {
        let pixels = PixelCamera { tilt_error_deg: tilt, bottom_error_px: 3.0, ..Default::default() };
        let camera = CameraModel { range: 25.0, pixels: Some(pixels), ..Default::default() };
        let mut probe = Sim::new(Setup { teleop: Some(stick), gyro: true_gyro(), ..Default::default() });
        probe.run_until(6.0);
        let x = probe.pose.x + 0.45 + 2.5 + 0.25;
        let setup = Setup { teleop: Some(stick), gyro: true_gyro(), camera, obstacles: vec![Obstacle::person((x, probe.pose.y), 6.0, 1e9)], ..Default::default() };
        let mut sim = Sim::new(setup);
        sim.run_until(15.0);
        let stop = sim.out.trace.iter().find(|s| s.t >= 6.0 && s.safety_state == st::STOP_PERSON).map(|s| s.t - 6.0);
        println!("person steps out 2.5 m ahead at 2 m/s, tilt {tilt:+}° wrong: stopped for after {stop:.2?} s, standing {:.2} m from them", sim.out.min_gap);
        assert!(sim.out.contact_speed.is_none() && stop.is_some_and(|t| t <= 0.31), "tilt {tilt}: {stop:?}, {:?}", sim.out.contact_speed);
    }
}

// ------------------------------------------------------------------------------------
// What the camera reports, and how the car's outline meets it.

/// A cone, a parked car and an object the model has no special radius for, at every
/// distance beside the car's straight path: the car never touches them; it stops for those
/// in its band and passes the others.
#[test]
fn objects_of_each_kind_beside_and_in_the_path() {
    fn stick(t: f64) -> Option<(f64, f64)> {
        (t >= 1.0).then_some((1.5, 0.0))
    }
    for (what, make) in [("cone", (|y| Obstacle::cone((12.0, y), 0.15)) as fn(f64) -> Obstacle), ("parked car", |y| Obstacle::vehicle((14.0, y))), ("person", |y| Obstacle::person((12.0, y), 0.0, 1e9))] {
        let mut line = String::new();
        for k in 0..=8 {
            let y = k as f64 * 0.25;
            let setup = Setup { teleop: Some(stick), obstacles: vec![make(y)], gyro: true_gyro(), ..Default::default() };
            let mut sim = Sim::new(setup);
            sim.run_until(20.0);
            assert!(sim.out.contact_speed.is_none(), "{what} {y} m aside: touched at {:?}", sim.out.contact_speed);
            line += &format!(" {y:.2}:{}", if sim.pose.x < 12.0 { "stop" } else { "pass" });
        }
        println!("{what:10} beside the path:{line}");
    }
}

// ------------------------------------------------------------------------------------
// The controller.

/// LB let go at 2.5 m/s: one zero, the VESC brakes, and the car stands still from then on
/// although the stick stays forward.
#[test]
fn the_dead_man_button_let_go_mid_drive() {
    fn stick(t: f64) -> Option<(f64, f64)> {
        (1.0..6.0).contains(&t).then_some((2.5, 0.0))
    }
    let mut sim = Sim::new(Setup { teleop: Some(stick), ..Default::default() });
    sim.run_until(15.0);
    let rolled = moved(&sim, 6.0, 15.0);
    println!("LB let go at 2.5 m/s: rolled {rolled:.2} m, standing from {:.2} s", sim.out.trace.iter().rev().find(|s| s.v > 0.0).map_or(0.0, |s| s.t));
    assert!(rolled < 2.0 && sim.v == 0.0, "{rolled}");
    assert!(fastest(&sim, 8.0, 15.0) == 0.0);
}

/// The controller goes silent (out of range: the app stops hearing it) with LB held and
/// the stick forward; or Android says it disconnected. Either way the car stops within
/// `joy_timeout` plus its braking. Heard again with LB held: it drives again.
#[test]
fn the_controller_goes_silent_or_disconnects_mid_drive() {
    for how in ["silent", "disconnected"] {
        let mut sim = Sim::new(Setup::default());
        let full = sim.setup.cfg.teleop.turbo_speed;
        let pad = Gamepad { connected: true, lb: true, rb: true, left_y: (2.0 / full) as f32, ..Default::default() };
        let mut next = 0.0;
        while sim.t() < 15.0 {
            let t = sim.t();
            if t + 1e-9 >= next {
                next += 0.05;
                let p = match t {
                    t if !(5.0..10.0).contains(&t) => Some(pad),
                    _ if how == "disconnected" => Some(Gamepad { connected: false, ..pad }),
                    _ => None,
                };
                if let Some(p) = p {
                    sim.control.on_gamepad(p, sim.instant(t));
                }
            }
            sim.step();
        }
        let rolled = moved(&sim, 5.0, 10.0);
        let again = fastest(&sim, 11.0, 15.0);
        println!("controller {how} at 2 m/s: rolled {rolled:.2} m, driving again when heard: {again:.2} m/s");
        assert!(rolled < 2.5 && fastest(&sim, 7.0, 10.0) == 0.0, "{how}: {rolled}");
        assert!(again > 1.9, "{how}: {again}");
    }
}

/// Turning by hand at cones on the circle the car drives: with the stick at 0.1 and 0.2
/// of full lock (a circle of 8 and 4 m) at 1.5 m/s the camera sees the cones on the circle
/// in time and the car stops short of them.
#[test]
fn turning_at_cones_on_the_circle() {
    fn gentle(t: f64) -> Option<(f64, f64)> {
        (t >= 1.0).then_some((1.5, -0.04))
    }
    fn firmer(t: f64) -> Option<(f64, f64)> {
        (t >= 1.0).then_some((1.5, 0.08))
    }
    for (name, stick, steer) in [("0.04 rad right", gentle as Stick, -0.04f64), ("0.08 rad left", firmer, 0.08)] {
        let r = 0.33 / steer.tan();
        for deg in [45.0f64, 90.0] {
            let a = deg.to_radians();
            let at = (r.abs() * a.sin(), r * (1.0 - a.cos()));
            let setup = Setup { teleop: Some(stick), gyro: true_gyro(), obstacles: vec![Obstacle::cone(at, 0.15)], ..Default::default() };
            let mut sim = Sim::new(setup);
            sim.run_until(25.0);
            println!("steering {name} at 1.5 m/s, a cone {deg}° round the {:.1} m circle: nearest {:.2} m, touched at {:?}", r.abs(), sim.out.min_gap, sim.out.contact_speed);
            assert!(sim.out.contact_speed.is_none(), "{name} {deg}: {:?}", sim.out.contact_speed);
        }
    }
}

/// Full lock at a cone on the circle the car really drives. The camera's 65° see none of a
/// circle tighter than about 13° of steering (1.4 m): the cone would stay 37-56° off the
/// camera's axis right up to the bumper and never be seen. The governor counts the part of
/// the circle it does not see as no room (`[safety] blind_turns` off): at full lock (15°
/// right, 18° left, as the servo reaches) the car does not set off, says "Turning blind:
/// straighten the wheels", and never reaches the cone.
#[test]
fn full_lock_at_a_cone_on_the_circle() {
    fn right(t: f64) -> Option<(f64, f64)> {
        (t >= 1.0).then_some((1.0, -0.4))
    }
    fn left(t: f64) -> Option<(f64, f64)> {
        (t >= 1.0).then_some((1.0, 0.4))
    }
    let v = robocar_core::config::VescConfig::default();
    for (name, stick, reach) in [("right", right as Stick, v.angle_for_servo(v.servo_max)), ("left", left, v.angle_for_servo(v.servo_min))] {
        let r = 0.33 / reach.tan();
        for deg in [90.0f64, 180.0] {
            let a = deg.to_radians();
            let at = (r.abs() * a.sin(), r * (1.0 - a.cos()));
            let setup = Setup { teleop: Some(stick), gyro: true_gyro(), obstacles: vec![Obstacle::cone(at, 0.15)], ..Default::default() };
            let mut sim = Sim::new(setup);
            sim.run_until(15.0);
            let reason = sim.control.safety_status().reason.clone();
            println!("full lock {name} at 1 m/s, a cone {deg}° round the {:.2} m circle: moved {:.2} m, nearest {:.2} m, touched at {:?}; \"{reason}\", said {:?}", r.abs(), sim.out.distance, sim.out.min_gap, sim.out.contact_speed, sim.out.alerts);
            assert!(sim.out.contact_speed.is_none(), "{name} {deg}: {:?}", sim.out.contact_speed);
            assert!(sim.out.distance < 0.05, "{name} {deg}: {}", sim.out.distance);
            assert!(reason.starts_with("turning blind: straighten the wheels"), "{reason}");
            assert_eq!(sim.out.alerts.iter().filter(|(_, a)| a == "Turning blind: straighten the wheels.").count(), 2, "said at once and again after 10 s: {:?}", sim.out.alerts);
        }
    }
}

/// Driving circles by hand with turbo (2.5 m/s asked), each way: the speed the car
/// settles at is what stops within the part of the circle the camera sees. The table the
/// team agreed to: about 1.8 m/s at 5° of steering, 0.7 m/s at 10°, standing from 15°;
/// straight ahead, the speed asked.
#[test]
fn turning_by_hand_the_car_is_as_fast_as_the_camera_sees() {
    fn s(deg: f64) -> f64 {
        deg.to_radians()
    }
    fn l0(t: f64) -> Option<(f64, f64)> {
        (t >= 1.0).then_some((2.5, 0.0))
    }
    fn l5(t: f64) -> Option<(f64, f64)> {
        (t >= 1.0).then_some((2.5, s(5.0)))
    }
    fn r5(t: f64) -> Option<(f64, f64)> {
        (t >= 1.0).then_some((2.5, -s(5.0)))
    }
    fn l10(t: f64) -> Option<(f64, f64)> {
        (t >= 1.0).then_some((2.5, s(10.0)))
    }
    fn r10(t: f64) -> Option<(f64, f64)> {
        (t >= 1.0).then_some((2.5, -s(10.0)))
    }
    fn l15(t: f64) -> Option<(f64, f64)> {
        (t >= 1.0).then_some((2.5, s(15.0)))
    }
    fn r15(t: f64) -> Option<(f64, f64)> {
        (t >= 1.0).then_some((2.5, -s(15.0)))
    }
    for (deg, stick, want) in [
        (0.0f64, l0 as Stick, 2.4..2.6),
        (5.0, l5, 1.6..2.0),
        (-5.0, r5, 1.6..2.0),
        (10.0, l10, 0.6..0.85),
        (-10.0, r10, 0.6..0.85),
        (15.0, l15, 0.0..0.01),
        (-15.0, r15, 0.0..0.01),
    ] {
        let mut sim = Sim::new(Setup { teleop: Some(stick), gyro: true_gyro(), ..Default::default() });
        sim.run_until(12.0);
        let steady = fastest(&sim, 6.0, 12.0);
        println!("by hand at {deg:5.1}° of steering, 2.5 m/s asked: {steady:.2} m/s; \"{}\"", sim.control.safety_status().reason);
        assert!(want.contains(&steady), "{deg}°: {steady}");
        if deg.abs() > 12.0 {
            assert!(said(&sim, "Turning blind").is_some(), "{deg}°: {:?}", sim.out.alerts);
        } else {
            assert!(said(&sim, "Turning blind").is_none(), "{deg}°: {:?}", sim.out.alerts);
        }
    }
}

/// The stick at full lock stands the car; turning the wheels back to 8° sets it off in the
/// same moment (no wait as after a stop for an obstacle), and straight it speeds up to what
/// is asked. Then full lock again: it stops. Each way.
#[test]
fn full_lock_stands_and_straightening_drives_on() {
    fn left(t: f64) -> Option<(f64, f64)> {
        let steer = match t {
            t if t < 1.0 => return None,
            t if t < 4.0 => 0.4,
            t if t < 8.0 => 0.14,
            t if t < 11.0 => 0.0,
            _ => 0.4,
        };
        Some((1.0, steer))
    }
    fn right(t: f64) -> Option<(f64, f64)> {
        left(t).map(|(v, s)| (v, -s))
    }
    for (name, stick) in [("left", left as Stick), ("right", right)] {
        let mut sim = Sim::new(Setup { teleop: Some(stick), gyro: true_gyro(), ..Default::default() });
        sim.run_until(3.9);
        let reason = sim.control.safety_status().reason.clone();
        sim.run_until(15.0);
        let off = sim.out.trace.iter().find(|s| s.t >= 4.0 && s.v > 0.05).map(|s| s.t);
        let turning = fastest(&sim, 6.0, 8.0);
        let straight = fastest(&sim, 9.5, 11.0);
        println!("full lock {name}, then 8° at 4 s, straight at 8 s, full lock at 11 s: stood {:.2} m in 1-4 s (\"{reason}\"), moving at {off:?}, {turning:.2} m/s at 8°, {straight:.2} m/s straight, {:.2} m/s from 12 s", moved(&sim, 1.0, 4.0), fastest(&sim, 12.5, 15.0));
        assert!(moved(&sim, 1.0, 4.0) < 0.02 && reason.starts_with("turning blind"), "{name}: {reason}");
        assert!(off.is_some_and(|t| t < 4.4), "{name}: {off:?}");
        assert!((0.9..1.01).contains(&turning) && straight > 0.95, "{name}: {turning} {straight}");
        assert!(fastest(&sim, 12.5, 15.0) < 0.01, "{name}");
    }
}

/// A camera with a wider picture (90°, as the app sets it from the phone's lens): the car
/// sees more of the turn, so it drives at 15° (slowly), and stops for a cone on that
/// circle that the camera now sees.
#[test]
fn a_wider_camera_drives_tighter_turns() {
    fn stick(t: f64) -> Option<(f64, f64)> {
        (t >= 1.0).then_some((1.0, 15f64.to_radians()))
    }
    for cone in [false, true] {
        let r = 0.33 / 15f64.to_radians().tan();
        let a = 120f64.to_radians();
        let obstacles = if cone { vec![Obstacle::cone((r * a.sin(), r * (1.0 - a.cos())), 0.15)] } else { Vec::new() };
        let camera = CameraModel { hfov_deg: 90.0, ..Default::default() };
        let mut sim = Sim::new(Setup { teleop: Some(stick), gyro: true_gyro(), camera, obstacles, ..Default::default() });
        sim.control.set_camera_view(90.0, sim.setup.car.camera_x, 0.0);
        sim.run_until(15.0);
        println!("90° camera, 15° by hand, cone on the circle {cone}: {:.2} m/s at most, moved {:.2} m, nearest {:.2} m, touched {:?}", fastest(&sim, 1.0, 15.0), sim.out.distance, sim.out.min_gap, sim.out.contact_speed);
        assert!(sim.out.contact_speed.is_none());
        if cone {
            assert!(sim.out.distance > 0.5 && sim.v == 0.0, "{}", sim.out.distance);
        } else {
            assert!(fastest(&sim, 5.0, 15.0) > 0.3 && sim.out.distance > 5.0, "{}", sim.out.distance);
        }
    }
}

// ------------------------------------------------------------------------------------
// The emergency stop.

/// The emergency stop by each source while driving by hand at 2.5 m/s (the website and the
/// screen, B, the app going to the background: all the same call; on at the start): the
/// car stops, B cannot release it, and only a release lets the controller
/// drive again.
#[test]
fn the_emergency_stop_by_hand_from_every_source() {
    fn stick(t: f64) -> Option<(f64, f64)> {
        (t >= 1.0).then_some((2.5, 0.0))
    }
    for source in ["website", "B", "at start"] {
        let mut setup = Setup { teleop: Some(stick), ..Default::default() };
        match source {
            "website" => setup.events = vec![(5.0, Event::Estop(true)), (7.0, Event::ButtonB), (9.0, Event::Estop(false))],
            "B" => setup.events = vec![(5.0, Event::ButtonB), (7.0, Event::ButtonB), (9.0, Event::Estop(false))],
            _ => {
                setup.cfg.safety.estop_at_start = true;
                setup.events = vec![(7.0, Event::ButtonB), (9.0, Event::Estop(false))];
            }
        }
        let mut sim = Sim::new(setup);
        sim.run_until(12.0);
        let rolled = moved(&sim, 5.0, 9.0);
        println!("emergency stop by {source} at 2.5 m/s: rolled {rolled:.2} m; standing until the release; then {:.2} m/s", sim.v);
        assert!(fastest(&sim, 7.0, 9.0) == 0.0, "{source}: moving while stopped");
        if source == "at start" {
            assert!(sim.out.distance < 2.5 * 9.0 && fastest(&sim, 0.0, 9.0) == 0.0);
        } else {
            assert!(rolled < 4.5, "{source}: {rolled}");
        }
        assert!(sim.v > 2.0, "{source}: not driving again after the release");
    }
}

// ------------------------------------------------------------------------------------
// Stalls: what they are and what they are not.

/// Up a 15 % slope the stall watch waits twice as long (the motor needs longer to get
/// going); on the level `stall_time`. The car crawls (0.25 m/s) and is held (a kerb). A wall (a post the camera does not see) touched at a crawl
/// is found the same way, and by controller the throttle is cut until let go.
#[test]
fn stalls_on_a_slope_and_against_a_wall() {
    fn up(x: f64, _y: f64) -> f64 {
        0.15 * x.max(0.0)
    }
    fn crawl(t: f64) -> Option<(f64, f64)> {
        (t >= 1.0).then_some((0.25, 0.0))
    }
    // Up the slope at 1 m/s for 10 m (long enough for the slope to be known), then at a
    // crawl, then held.
    fn up_then_crawl(t: f64) -> Option<(f64, f64)> {
        match t {
            t if t < 1.0 => None,
            t if t < 11.0 => Some((1.0, 0.0)),
            _ => Some((0.25, 0.0)),
        }
    }
    let mut when = Vec::new();
    for (name, ground) in [("level", None), ("15 % up", Some(up as fn(f64, f64) -> f64))] {
        let setup = Setup { teleop: Some(up_then_crawl), imu: imu(), gyro: true_gyro(), baro: BaroModel { enabled: true, ..Default::default() }, ground, events: vec![(13.0, Event::Blocked(true))], ..Default::default() };
        let mut sim = Sim::new(setup);
        sim.run_until(12.9);
        let slope = sim.control.sensor_lines(sim.instant(sim.t())).into_iter().find(|l| l.starts_with("slope")).unwrap_or_default();
        sim.run_until(25.0);
        let stall = said(&sim, "Stalled").map(|t| t - 13.0);
        println!("crawling, held at 13 s, {name} (\"{slope}\"): \"Stalled\" {stall:?} s later, alerts {:?}", sim.out.alerts);
        when.push(stall);
    }
    let (level, up) = (when[0].expect("level"), when[1].expect("uphill"));
    assert!((1.9..3.0).contains(&level), "{level}");
    assert!(up > level + 1.5, "{up} {level}");

    let setup = Setup { teleop: Some(crawl), imu: imu(), obstacles: vec![Obstacle::post((3.0, 0.0), 0.1)], ..Default::default() };
    let mut sim = Sim::new(setup);
    sim.run_until(20.0);
    let touched = sim.out.trace.iter().find(|s| s.gap <= 0.0).map(|s| s.t);
    let stall = said(&sim, "Stalled");
    println!("a wall at a crawl: touched at {touched:?} s, \"Stalled\" at {stall:?}");
    assert!(stall.is_some_and(|s| touched.is_some_and(|t| s - t < 3.0)), "{:?}", sim.out.alerts);
    assert!(sim.control.safety_status().reason.starts_with("stalled"), "{}", sim.control.safety_status().reason);
}

/// `min_speed = 0` (a VESC that regulates every speed): standing still, told nothing, is
/// not a stall. The stall watch compared the command with `min_speed` by `>=`, so with 0 a
/// car waiting for a person said "Stalled" and paused its route.
#[test]
fn standing_still_is_not_a_stall_whatever_min_speed_is() {
    for min_speed in [0.0, -1.0, 0.2] {
        let mut setup = Setup { imu: imu(), ..Default::default() };
        setup.cfg.safety.min_speed = min_speed;
        fn stick(t: f64) -> Option<(f64, f64)> {
            (2.0..4.0).contains(&t).then_some((1.0, 0.0))
        }
        setup.teleop = Some(stick);
        let mut sim = Sim::new(setup);
        sim.run_until(15.0);
        println!("min_speed {min_speed}: alerts {:?}", sim.out.alerts);
        assert!(said(&sim, "Stalled").is_none(), "min_speed {min_speed}: {:?}", sim.out.alerts);
    }
}

/// The wheels spin for a moment (wet grass, gravel: the odometry reads three times the true
/// speed for half a second while the car speeds up): not a stall, and the car still stops
/// for a parked car ahead.
#[test]
fn wheel_slip_is_not_a_stall() {
    for seed in 1..=3 {
        let setup = Setup { seed, teleop: Some(at_20), imu: imu(), gyro: true_gyro(), slip: vec![(1.2, 1.7, 3.0), (4.0, 4.3, 2.0)], obstacles: vec![Obstacle::vehicle((20.0, 0.0))], ..Default::default() };
        let mut sim = Sim::new(setup);
        sim.run_until(20.0);
        println!("slipping wheels, seed {seed}: alerts {:?}, stopped {:.2} m from the car", sim.out.alerts, sim.out.min_gap);
        assert!(sim.out.alerts.is_empty() && sim.out.contact_speed.is_none() && sim.v == 0.0);
    }
}

// ------------------------------------------------------------------------------------
// The slope and the light.

/// Up a 15 % slope at a parked car: gravity helps the brakes, the governor does not count
/// on it, and the car stops short. Reversing down a slope: the governor plans with less
/// braking, as for driving down it.
#[test]
fn uphill_at_a_parked_car() {
    fn up(x: f64, _y: f64) -> f64 {
        0.15 * (x.clamp(5.0, 35.0) - 5.0)
    }
    for (speed, stick) in [(1.0, at_10 as Stick), (2.0, at_20), (3.0, at_30)] {
        let setup = Setup { teleop: Some(stick), imu: imu(), gyro: true_gyro(), baro: BaroModel { enabled: true, ..Default::default() }, ground: Some(up), obstacles: vec![Obstacle::vehicle((25.0, 0.0))], ..Default::default() };
        let mut sim = Sim::new(setup);
        sim.run_until(30.0);
        println!("15 % up at a parked car at {speed} m/s: stopped {:.2} m short, alerts {:?}", sim.out.min_gap, sim.out.alerts);
        assert!(sim.out.contact_speed.is_none() && sim.out.min_gap > 0.2);
    }
}

/// At night by hand at turbo speed towards a parked car: the light limits the speed (the
/// camera's exposure smears the picture), the night's reaction time is added, and the car
/// stops further from the car than by day.
#[test]
fn at_night_at_a_parked_car() {
    fn day(_t: f64) -> f64 {
        2.5
    }
    fn night(_t: f64) -> f64 {
        -0.5
    }
    let mut gaps = Vec::new();
    for (name, light) in [("day", day as fn(f64) -> f64), ("night", night)] {
        let setup = Setup { teleop: Some(at_30), light: Some(light), gyro: true_gyro(), obstacles: vec![Obstacle::vehicle((30.0, 0.0))], ..Default::default() };
        let mut sim = Sim::new(setup);
        sim.run_until(40.0);
        let top = fastest(&sim, 0.0, 40.0);
        println!("{name}, 3 m/s asked at a parked car: top speed {top:.2} m/s, stopped {:.2} m short, light {}", sim.out.min_gap, sim.control.light_line(sim.instant(sim.t())));
        assert!(sim.out.contact_speed.is_none());
        if name == "night" {
            assert!(top < 1.2, "{top}");
        } else {
            assert!(top > 2.9, "{top}");
        }
        gaps.push(sim.out.min_gap);
    }
    assert!(gaps[1] >= gaps[0] - 0.05, "{gaps:?}");
}

/// Stopped for a parked car, a cone and a person with the stick held for three minutes:
/// the car stays where it stopped. It used to creep on the distance noise (each frame a
/// few percent off lifted the limit above `min_speed` now and then): 25 cm towards a parked
/// car, and towards a cone until the cone was below the lens and out of the picture, and
/// then over it.
#[test]
fn stopped_with_the_stick_held_the_car_stays_put() {
    for (what, obstacle) in [("parked car", Obstacle::vehicle((20.0, 0.0))), ("cone", Obstacle::cone((20.0, 0.0), 0.15)), ("person", Obstacle::person((20.0, 0.0), 0.0, 1e9))] {
        for seed in 1..=3 {
            let setup = Setup { seed, teleop: Some(at_20), obstacles: vec![obstacle], gyro: true_gyro(), ..Default::default() };
            let mut sim = Sim::new(setup);
            sim.run_until(15.0);
            let stopped = sim.gap();
            sim.run_until(180.0);
            let twitches = sim.out.trace.iter().filter(|s| s.t > 15.0 && s.v > 0.01).count();
            println!("stopped for a {what} with the stick held, seed {seed}: {stopped:.3} m at 15 s, {:.3} m at 180 s, moving in {twitches} samples", sim.gap());
            assert!(sim.out.contact_speed.is_none() && sim.gap() > stopped - 0.03, "{what}, seed {seed}");
        }
    }
}

