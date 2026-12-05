//! Steering by the gyroscope in the loop: a servo with a trim, play in the linkage,
//! understeer and side slopes, by controller and on a route, with the correction off (as
//! before it) and on. The numbers printed are the ones in the README.

use crate::gnss::{block, run_case, Summary};
use crate::sim::*;
use crate::world::*;
use robocar_autonomy::steering::LoopState;
use robocar_autonomy::wrap_pi;

/// The correction off everywhere (the car as it was before it), or on.
fn with_gyro_steering(mut setup: Setup, on: bool) -> Setup {
    setup.cfg.vesc.gyro_steering = on;
    setup.cfg.teleop.gyro_steering = on;
    setup.cfg.teleop.heading_hold = on;
    setup.cfg.vesc.learn_trim = on;
    setup.cfg.vesc.learn_steering_gain = on;
    setup
}

/// The servo's trim error of the scenarios: the wheels point 3° left when told straight.
const TRIM: f64 = 0.0524;

/// A worn car: 3° of trim, 2° of play, a servo that turns the wheels 15 % less than told,
/// and understeer.
fn worn() -> CarModel {
    CarModel { steer_offset: TRIM, backlash: 0.035, steer_gain: 0.85, understeer: 0.05, ..Default::default() }
}

/// Driving by controller on open ground: `stick` gives (speed, steering angle).
fn by_controller(car: CarModel, stick: Stick, seed: u64) -> Setup {
    Setup { seed, car, teleop: Some(stick), imu: ImuModel { enabled: true, ..Default::default() }, ..Default::default() }
}

/// Straight on, stick centred, 1.2 m/s from 4 s to 30 s (the phone has lain still for a
/// few seconds before, as it does while the app starts: the gyroscope's bias is known).
fn straight_stick(t: f64) -> Option<(f64, f64)> {
    (t > 4.0 && t < 30.0).then_some((1.2, 0.0))
}

/// How the car kept a straight line from `from` s to `until`: the heading's change (rad)
/// and the largest distance from the line it was on at `from` (m).
fn straightness(sim: &Sim, from: f64, until: f64) -> (f64, f64) {
    let start = sim.out.trace.iter().find(|s| s.t >= from).unwrap().pose;
    let (mut turned, mut off) = (0f64, 0f64);
    for s in sim.out.trace.iter().filter(|s| s.t >= from && s.t <= until) {
        turned = turned.max(wrap_pi(s.pose.yaw - start.yaw).abs());
        let (dx, dy) = (s.pose.x - start.x, s.pose.y - start.y);
        off = off.max((-start.yaw.sin() * dx + start.yaw.cos() * dy).abs());
    }
    (turned, off)
}

/// The stick centred: the car drives straight on, whatever the servo's trim, and keeps its
/// heading. Before (no correction) a 3° trim drives the car round a circle of 6 m.
#[test]
fn stick_centred_drives_straight() {
    for (name, car) in [("3° trim", CarModel { steer_offset: TRIM, ..Default::default() }), ("worn car", worn())] {
        for on in [false, true] {
            let mut worst = (0f64, 0f64);
            for seed in 1..=3 {
                let mut sim = Sim::new(with_gyro_steering(by_controller(car, straight_stick, seed), on));
                sim.run_until(30.0);
                // From 2 s after setting off (the first correction) over the next 20 s, 24 m.
                let (turned, off) = straightness(&sim, 6.0, 26.0);
                worst = (worst.0.max(turned), worst.1.max(off));
            }
            println!("controller, stick centred, {name}, gyro steering {}: heading changed by up to {:.1}°, {:.2} m off the line in 24 m", if on { "on" } else { "off" }, worst.0.to_degrees(), worst.1);
            if on {
                assert!(worst.0 < 3f64.to_radians() && worst.1 < 0.5, "{name}: {worst:?}");
            } else {
                assert!(worst.0 > 1.0, "without the correction the trim turns the car: {worst:?}");
            }
        }
    }
}

/// A stick held at 0.1 rad: the car drives the circle that asks for, the same with a worn
/// car as with a perfect one.
#[test]
fn the_stick_asks_for_a_circle_and_gets_it() {
    fn stick(t: f64) -> Option<(f64, f64)> {
        (t > 1.0 && t < 20.0).then_some((1.5, 0.1))
    }
    let asked = 1.5 * 0.1f64.tan() / 0.33;
    for on in [false, true] {
        let mut sim = Sim::new(with_gyro_steering(by_controller(worn(), stick, 1), on));
        let (mut sum, mut n) = (0.0, 0);
        while sim.t() < 20.0 {
            sim.step();
            if sim.t() > 6.0 && sim.tick % 10 == 0 {
                sum += sim.yaw_rate;
                n += 1;
            }
        }
        let got = sum / n as f64;
        println!("controller, stick at 0.1 rad, 1.5 m/s, worn car, gyro steering {}: turning at {:.1}°/s for {:.1}°/s asked ({:+.0} %)", if on { "on" } else { "off" }, got.to_degrees(), asked.to_degrees(), 100.0 * (got / asked - 1.0));
        if on {
            assert!((got / asked - 1.0).abs() < 0.03, "{got} {asked}");
        }
    }
}

/// Routes around the block (100 m, three turns) with the phone's GNSS: a perfect car, a
/// trimmed one, a worn one, and the block on a 10 % slope (two legs across it), with the
/// correction off and on.
#[test]
fn routes_with_a_worn_car() {
    fn setup(seed: u64, car: CarModel, ground: Option<fn(f64, f64) -> f64>, on: bool) -> Setup {
        let s = Setup {
            seed,
            start: Pose { x: 0.0, y: -1.0, yaw: 0.2 },
            gnss: GnssModel::phone(),
            car,
            ground,
            imu: ImuModel { enabled: true, ..Default::default() },
            routes: vec![("block", block())],
            events: vec![(1.0, Event::Command("start block"))],
            ..Default::default()
        };
        with_gyro_steering(s, on)
    }
    fn slope(_x: f64, y: f64) -> f64 {
        0.1 * y
    }
    let trimmed = CarModel { steer_offset: TRIM, ..Default::default() };
    let mut results: Vec<(&str, Summary, Summary)> = Vec::new();
    for (name, car, ground) in [
        ("perfect car", CarModel::default(), None),
        ("3° trim", trimmed, None),
        ("worn car (trim, play, servo, understeer)", worn(), None),
        ("worn car on a 10 % slope", worn(), Some(slope as fn(f64, f64) -> f64)),
    ] {
        let off = run_case(&format!("{name}, gyro steering off"), 1..=4, |seed| setup(seed, car, ground, false), &[]);
        let on = run_case(&format!("{name}, gyro steering on"), 1..=4, |seed| setup(seed, car, ground, true), &[]);
        results.push((name, off, on));
    }
    for (name, off, on) in results {
        assert_eq!(on.arrived, on.runs, "{name}: {on:?}");
        // Never worse than without (the GPS's own error dominates a perfect car), and with
        // a worn car clearly better.
        assert!(on.rms <= off.rms * 1.05 + 0.05, "{name}: {off:?} {on:?}");
        assert!(on.rms < 2.5 && on.max < 6.0, "{name}: {on:?}");
    }
}

/// The trim is learnt on the first route and kept: a car restarted with it drives straight
/// from the first metre, by controller with the heading hold off (so nothing but the trim
/// keeps it straight before the correction has had time).
#[test]
fn the_trim_is_learnt_and_kept() {
    let car = CarModel { steer_offset: TRIM, ..Default::default() };
    let mut setup = Setup {
        car,
        gnss: GnssModel::phone(),
        imu: ImuModel { enabled: true, ..Default::default() },
        routes: vec![("block", block())],
        events: vec![(1.0, Event::Command("start block"))],
        ..Default::default()
    };
    setup.start = Pose { x: 0.0, y: -1.0, yaw: 0.2 };
    let mut sim = Sim::new(setup);
    sim.run_to_arrival(300.0);
    let line = sim.control.steering_line();
    let (trim, gain) = sim.control.steering.take_learned(sim.t()).expect("learnt");
    println!("after one route with a 3.0° trim: {line} (kept: trim {:+.2}°, gain {gain:.3})", trim.to_degrees());
    assert!(sim.out.arrived_at.is_some());
    assert!((trim - TRIM).abs() < 0.4f64.to_radians(), "{}", trim.to_degrees());
    assert!(line.contains("learnt"), "{line}");

    // Restarted: with the trim from the file, and without (forgotten).
    for kept in [false, true] {
        let mut s = by_controller(car, straight_stick, 1);
        s.cfg.teleop.heading_hold = false;
        let mut sim = Sim::new(s);
        if kept {
            sim.control.steering.set_learned(trim, gain);
        }
        sim.run_until(11.0);
        let (turned, off) = straightness(&sim, 4.0, 11.0);
        println!("restarted, stick centred, trim {}: heading changed by {:.1}°, {:.2} m off the line in the first 8 m", if kept { "kept" } else { "forgotten" }, turned.to_degrees(), off);
        if kept {
            assert!(turned < 1f64.to_radians() && off < 0.1, "{turned} {off}");
        } else {
            assert!(turned > 2f64.to_radians(), "{turned}");
        }
    }
}

/// Straight on with play in the steering: the servo does not hunt back and forth. Over 20 s
/// the wheels' angle stays within the play, and the car's yaw rate stays small.
#[test]
fn no_oscillation() {
    let car = CarModel { steer_offset: TRIM, backlash: 0.035, ..Default::default() };
    let mut sim = Sim::new(by_controller(car, straight_stick, 2));
    let (mut sq, mut n, mut peak) = (0.0, 0, 0f64);
    let mut steer = Vec::new();
    while sim.t() < 30.0 {
        sim.step();
        if sim.t() > 8.0 && sim.tick % 10 == 0 {
            sq += sim.yaw_rate * sim.yaw_rate;
            n += 1;
            peak = peak.max(sim.yaw_rate.abs());
            steer.push(sim.steer);
        }
    }
    let rms = (sq / n as f64).sqrt();
    let mean = steer.iter().sum::<f64>() / steer.len() as f64;
    let spread = steer.iter().map(|s| (s - mean).abs()).fold(0.0, f64::max);
    println!("straight on with 2° of play: yaw rate {:.2}°/s RMS, {:.2}°/s at most; the wheels within ±{:.2}° of their mean", rms.to_degrees(), peak.to_degrees(), spread.to_degrees());
    assert!(rms < 0.5f64.to_radians() && peak < 2f64.to_radians(), "{rms} {peak}");
    assert!(spread < 1.5f64.to_radians(), "{spread}");
}

/// The wheels spin (the odometry reads 60 % too fast) for 3 s while driving straight by
/// controller: the slip watch sees it, and the correction is held for as long as it does.
#[test]
fn held_while_the_wheels_slip() {
    let car = CarModel { steer_offset: TRIM, ..Default::default() };
    let mut setup = by_controller(car, straight_stick, 1);
    setup.slip = vec![(12.0, 15.0, 1.6)];
    let mut sim = Sim::new(setup);
    let mut held = 0.0;
    let mut moved = 0f64;
    let mut before = None;
    while sim.t() < 24.0 {
        sim.step();
        if sim.tick % 10 != 0 {
            continue;
        }
        // While held, the correction stays where it was when the hold began.
        let state = sim.control.steering.state();
        if state == LoopState::Holding("wheels slipping") {
            held += 0.05;
            let c = sim.control.steering.correction();
            let b = *before.get_or_insert(c);
            moved = moved.max((c - b).abs());
        } else {
            before = None;
        }
    }
    let (turned, off) = straightness(&sim, 6.0, 24.0);
    println!("wheels slipping 12-15 s: correction held for {held:.1} s (moved {:.3}° meanwhile); heading changed by {:.1}°, {:.2} m off the line", moved.to_degrees(), turned.to_degrees(), off);
    assert!(held > 2.0, "{held}");
    assert!(moved < 1e-9);
    assert!(turned < 3f64.to_radians(), "{turned}");
}

/// A side slope pulls the car downhill: corrected, but not learnt as the servo's trim
/// (the car comes onto it from level ground, where the phone's lean in its mount is learnt).
#[test]
fn a_side_slope_is_not_learnt_as_trim() {
    fn slope(x: f64, y: f64) -> f64 {
        // Level for the first 15 m, then 12 % rising to the left of a car driving east.
        0.12 * y * ((x - 15.0) / 5.0).clamp(0.0, 1.0)
    }
    let mut setup = by_controller(CarModel::default(), |t| (t > 4.0 && t < 64.0).then_some((1.2, 0.0)), 1);
    setup.ground = Some(slope);
    let mut sim = Sim::new(setup);
    sim.run_until(64.0);
    let (turned, off) = straightness(&sim, 6.0, 63.0);
    let trim = sim.control.steering.trim();
    println!("across a 12 % slope by controller, stick centred: heading changed by {:.1}°, {:.2} m off the line; learnt trim {:+.2}°", turned.to_degrees(), off, trim.to_degrees());
    assert!(turned < 3f64.to_radians() && off < 1.0, "{turned} {off}");
    assert!(trim.abs() < 0.3f64.to_radians(), "{}", trim.to_degrees());
}

/// The governor and the navigator plan with what the car can really steer: a servo that
/// reaches only 70 % of the angle learnt from turning, which the reach then says.
#[test]
fn the_reach_is_what_the_car_does() {
    let car = CarModel { steer_gain: 0.7, ..Default::default() };
    // Straight for the trim, then left and right circles for the gain.
    fn stick(t: f64) -> Option<(f64, f64)> {
        let s = if t < 25.0 { 0.0 } else if ((t - 25.0) / 8.0) as i64 % 2 == 0 { 0.12 } else { -0.12 };
        (t > 4.0 && t < 90.0).then_some((1.2, s))
    }
    let mut sim = Sim::new(by_controller(car, stick, 1));
    sim.run_until(90.0);
    let (lo, hi) = sim.control.steering.reach();
    println!("a servo with 70 % of its throw: learnt gain {:.2}, reach {:.1}° right, {:.1}° left", sim.control.steering.gain(), lo.to_degrees(), hi.to_degrees());
    assert!((sim.control.steering.gain() - 0.7).abs() < 0.05, "{}", sim.control.steering.gain());
    assert!((hi - 0.7 * 0.3135).abs() < 0.02 && (lo + 0.7 * 0.2634).abs() < 0.02, "{lo} {hi}");
}

