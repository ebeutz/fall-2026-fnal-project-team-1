//! The phone's other sensors in the loop: the accelerometer (impacts, stalls), the
//! magnetometer (the heading at the start) and the barometer (slopes), and the light (dusk
//! falling during a route). The numbers printed are the ones in the README.

use crate::gnss::{block, score};
use crate::sim::*;
use crate::world::*;
use robocar_autonomy::codes::nav as mode;
use robocar_autonomy::compass::Quality;

fn imu() -> ImuModel {
    ImuModel { enabled: true, ..Default::default() }
}

fn straight_route(seed: u64) -> Setup {
    Setup {
        seed,
        routes: vec![("straight", vec![(0.0, 0.0), (40.0, 0.0)])],
        events: vec![(1.0, Event::Command("start straight"))],
        gnss: GnssModel { white_sigma: 0.1, bias_sigma: 0.5, ..Default::default() },
        imu: imu(),
        ..Default::default()
    }
}

fn said(sim: &Sim, what: &str) -> Option<f64> {
    sim.out.alerts.iter().find(|(_, a)| a.contains(what)).map(|(t, _)| *t)
}

// ------------------------------------------------------------------------------------
// The accelerometer.

/// A post (a short piece of wall, 2 m wide: wider than the GPS is off) on the route, which the camera does not see: the car hits it at cruise speed.
/// The accelerometer (confirmed by the wheels) engages the emergency stop, and the car
/// says so. Without the accelerometer the motor pushes on until the stall watch stops it.
#[test]
fn an_impact_stops_the_car() {
    for seed in 1..=3 {
        let mut setup = straight_route(seed);
        setup.obstacles = vec![Obstacle::post((20.0, 0.0), 1.0)];
        let mut sim = Sim::new(setup);
        sim.run_until(40.0);
        let hit = sim.out.contact_speed.unwrap_or(f64::NAN);
        let at = sim.out.trace.iter().find(|s| s.gap <= 0.0).map_or(f64::NAN, |s| s.t);
        let impact = said(&sim, "Impact!");
        println!("post on the route, seed {seed}: hit at {hit:.2} m/s at {at:.1} s, \"Impact!\" at {:.2} s; then: {}", impact.unwrap_or(f64::NAN), sim.control.safety_status().reason);
        assert!(impact.is_some_and(|t| t - at < 0.3), "{:?}", sim.out.alerts);
        assert!(sim.control.governor.estop());
        assert!(sim.control.safety_status().reason.starts_with("emergency stop: impact"), "{}", sim.control.safety_status().reason);
        assert_eq!(sim.nav_mode(), mode::PAUSED);
        assert!(sim.v == 0.0);
    }
    // Without the accelerometer: stalled, two seconds of pushing later.
    let mut setup = Setup { imu: ImuModel::default(), ..straight_route(1) };
    setup.obstacles = vec![Obstacle::post((20.0, 0.0), 1.0)];
    let mut sim = Sim::new(setup);
    sim.run_until(40.0);
    let at = sim.out.trace.iter().find(|s| s.gap <= 0.0).map_or(f64::NAN, |s| s.t);
    let stall = said(&sim, "Stalled");
    println!("post on the route, no accelerometer: hit at {at:.1} s, \"Stalled\" at {:.1} s", stall.unwrap_or(f64::NAN));
    assert!(stall.is_some_and(|t| t - at < 3.0) && said(&sim, "Impact!").is_none());
}

/// Braking hard, bumps and the vibration of driving are not impacts: a person steps out in
/// front of the car, the car brakes as hard as it can, on a rough road.
#[test]
fn hard_braking_is_not_an_impact() {
    for seed in 1..=3 {
        let mut setup = straight_route(seed);
        setup.imu.vibration = 1.0;
        setup.obstacles = vec![Obstacle::person((12.0, 0.0), 8.0, 20.0)];
        let mut sim = Sim::new(setup);
        sim.run_to_arrival(80.0);
        println!("person steps out, rough road, seed {seed}: alerts {:?}", sim.out.alerts);
        assert!(sim.out.alerts.is_empty(), "{:?}", sim.out.alerts);
        assert!(sim.out.arrived_at.is_some(), "{}", sim.message());
    }
}

/// The wheels are held (a kerb in front of a wheel) when a route starts: the stall watch
/// pauses the route after `stall_time` and says why. By hand: the throttle is cut until the
/// driver lets go of it, and the car drives again after.
#[test]
fn a_stall_stops_and_says_so() {
    let mut setup = straight_route(1);
    setup.events.push((0.5, Event::Blocked(true)));
    let mut sim = Sim::new(setup);
    sim.run_until(10.0);
    let stall = said(&sim, "Stalled");
    println!("route against a kerb: \"Stalled\" at {:.1} s; {}", stall.unwrap_or(f64::NAN), sim.message());
    assert!(stall.is_some());
    assert_eq!(sim.nav_mode(), mode::PAUSED);
    assert!(sim.message().contains("does not move"), "{}", sim.message());

    fn stick(t: f64) -> Option<(f64, f64)> {
        match t {
            t if (1.0..6.0).contains(&t) => Some((1.0, 0.0)),
            t if (8.0..12.0).contains(&t) => Some((1.0, 0.0)),
            _ => None,
        }
    }
    let setup = Setup { teleop: Some(stick), events: vec![(0.5, Event::Blocked(true)), (4.0, Event::Blocked(false))], ..straight_route(1) };
    let mut sim = Sim::new(setup);
    sim.run_until(6.0);
    let reason = sim.control.safety_status().reason.clone();
    let stood = sim.out.trace.iter().filter(|s| s.t > 4.0 && s.t < 6.0).all(|s| s.v.abs() < 0.05);
    sim.run_until(12.0);
    let drove = sim.out.trace.iter().filter(|s| s.t > 8.5).map(|s| s.v).fold(0.0, f64::max);
    println!("controller against a kerb: \"{reason}\"; freed at 4 s, still held: {stood}; let go and pushed again: {drove:.1} m/s");
    assert!(reason.starts_with("stalled"), "{reason}");
    assert!(stood && drove > 0.8);
}

// ------------------------------------------------------------------------------------
// The magnetometer.

/// The route's first leg goes east; the car starts at its beginning facing west. With
/// the GPS course only, it must drive straight ahead (west) until the course says where it
/// points, and then turn round. With a calibrated compass it knows at once. With a compass
/// whose hard iron is not known yet, the field's strength gives it away and it is not used.
///
/// Printed: time from 'start' to a usable heading, metres driven before it, the heading's
/// error then, how far from the route the car went, and whether it arrived.
#[test]
fn the_compass_gives_the_heading_at_the_start() {
    let cases: [(&str, MagModel); 4] = [
        ("GPS course only", MagModel::default()),
        ("compass", MagModel { enabled: true, ..Default::default() }),
        ("compass, not calibrated", MagModel { enabled: true, calibrated: false, ..Default::default() }),
        ("compass, a car parked beside", MagModel { enabled: true, anomalies: vec![((0.5, -2.5), 3.0, [15.0, 10.0, -10.0])], ..Default::default() }),
    ];
    for (name, mag) in cases {
        let (mut times, mut dists, mut errs, mut offs, mut arrived) = (Vec::new(), Vec::new(), Vec::new(), Vec::new(), 0);
        for seed in 1..=4 {
            let setup = Setup {
                seed,
                start: Pose { x: 0.0, y: -1.0, yaw: std::f64::consts::PI - 0.3 },
                gnss: GnssModel::phone(),
                imu: imu(),
                mag: mag.clone(),
                routes: vec![("block", block())],
                events: vec![(1.0, Event::Command("start block"))],
                ..Default::default()
            };
            let mut sim = Sim::new(setup);
            let mut found = None;
            while sim.t() < 300.0 && !(sim.nav_mode() == mode::ARRIVED && sim.v.abs() < 0.01) {
                sim.step();
                if found.is_none() && sim.t() > 1.0 && sim.nav_mode() == mode::FOLLOWING && !sim.message().starts_with("finding the heading") && !sim.message().starts_with("waiting") {
                    let err = sim.control.navigator.yaw().map_or(f64::NAN, |y| robocar_autonomy::wrap_pi(y - sim.pose.yaw).abs());
                    found = Some((sim.t() - 1.0, sim.out.distance, err));
                }
            }
            let (t, d, e) = found.unwrap_or((f64::NAN, f64::NAN, f64::NAN));
            let sc = score(&sim, &block(), &[]);
            times.push(t);
            dists.push(d);
            errs.push(e.to_degrees());
            offs.push(sc.max);
            arrived += usize::from(sc.arrived);
        }
        let max = |v: &[f64]| v.iter().cloned().fold(0.0, f64::max);
        println!(
            "{name:30} heading after <= {:4.1} s and {:4.1} m driven, error <= {:4.1}°, <= {:4.1} m from the route, arrived {arrived}/4",
            max(&times),
            max(&dists),
            max(&errs),
            max(&offs)
        );
        assert_eq!(arrived, 4, "{name}");
        match name {
            "compass" => assert!(max(&dists) < 0.5 && max(&errs) < 10.0, "{name}: {dists:?} {errs:?}"),
            "GPS course only" | "compass, not calibrated" => assert!(max(&dists) > 1.0, "{name}: {dists:?}"),
            _ => {}
        }
    }
}

/// A compass with no saved calibration learns it by itself while the car drives round
/// (here: a full circle by hand, as the website's "calibrate compass" asks), and is used
/// from then on. The motor's current and the car's speed widen its error; a local
/// disturbance (a manhole cover) is caught by the strength, the dip and the gyroscope.
#[test]
fn the_compass_calibrates_itself_and_ignores_disturbances() {
    fn circle(t: f64) -> Option<(f64, f64)> {
        (1.0..30.0).contains(&t).then_some((0.8, 0.17))
    }
    let mag = MagModel { enabled: true, calibrated: false, anomalies: vec![((3.0, 6.0), 1.5, [20.0, -15.0, 25.0])], ..Default::default() };
    let truth = mag.hard_iron;
    let setup = Setup { teleop: Some(circle), imu: imu(), mag, gnss: GnssModel::phone(), ..Default::default() };
    let mut sim = Sim::new(setup);
    let mut learned_at = None;
    let mut disturbed = false;
    while sim.t() < 30.0 {
        sim.step();
        if learned_at.is_none() && sim.control.compass.offset().is_some() {
            learned_at = Some(sim.t());
        }
        disturbed |= matches!(sim.control.compass.quality(), Quality::Disturbed(_));
    }
    let o = sim.control.compass.offset().unwrap_or([f64::NAN; 3]);
    let err = ((o[0] - truth[0]).powi(2) + (o[1] - truth[1]).powi(2)).sqrt();
    println!("compass calibration by driving a circle: learned at {:.1} s, hard iron off by {err:.1} µT horizontally ({:.1} vertically); now: {}; a disturbance was seen: {disturbed}", learned_at.unwrap_or(f64::NAN), (o[2] - truth[2]).abs(), sim.control.compass.quality().describe());
    assert!(learned_at.is_some() && err < 3.0 && (o[2] - truth[2]).abs() < 5.0, "{o:?}");
    assert!(matches!(sim.control.compass.quality(), Quality::Good(_) | Quality::Disturbed(_)));
}

// ------------------------------------------------------------------------------------
// The barometer.

/// 15 % down from x = 5 to x = 35, level after.
fn downhill(x: f64, _y: f64) -> f64 {
    -0.15 * (x.clamp(5.0, 35.0) - 5.0)
}

/// 15 % up from x = 5 to x = 35.
fn uphill(x: f64, _y: f64) -> f64 {
    0.15 * (x.clamp(5.0, 35.0) - 5.0)
}

fn baro() -> BaroModel {
    BaroModel { enabled: true, ..Default::default() }
}

/// Down a 15 % slope towards a parked car, by hand at 2 m/s, with brakes of 2 m/s²
/// (gravity takes 1.5 of them). The governor plans its stopping distance with what the
/// slope leaves of the brakes when it knows the slope (barometer and tilt), and with the
/// level ground's when it does not.
#[test]
fn downhill_the_car_brakes_earlier() {
    fn stick(t: f64) -> Option<(f64, f64)> {
        (t >= 1.0).then_some((2.0, 0.0))
    }
    let mut results = Vec::new();
    for (name, with) in [("barometer", true), ("no barometer", false)] {
        let mut gaps = Vec::new();
        let mut touched = 0;
        let mut top = 0f64;
        for seed in 1..=4 {
            let mut setup = Setup { seed, teleop: Some(stick), imu: imu(), ground: Some(downhill), gnss: GnssModel::phone(), ..Default::default() };
            setup.car.brake_max = 2.0;
            setup.cfg.safety.brake_capacity = 2.0;
            if with {
                setup.baro = baro();
            }
            setup.obstacles = vec![Obstacle::vehicle((34.0, 0.0))];
            let mut sim = Sim::new(setup);
            sim.run_until(40.0);
            gaps.push(sim.out.min_gap);
            touched += usize::from(sim.out.contact_speed.is_some());
            top = top.max(sim.out.trace.iter().filter(|s| s.pose.x > 15.0).map(|s| s.v).fold(0.0, f64::max));
            assert!(said(&sim, "Impact").is_none() && said(&sim, "Stalled").is_none(), "{:?}", sim.out.alerts);
        }
        let nearest = gaps.iter().cloned().fold(f64::INFINITY, f64::min);
        println!("15 % down at a parked car, {name:12}: top speed on the slope {top:.2} m/s, stopped >= {nearest:.2} m short of it, touched it {touched}/4");
        results.push((nearest, touched));
    }
    assert!(results[0].1 == 0 && results[0].0 > 0.2, "{results:?}");
    assert!(results[1].0 < results[0].0, "{results:?}");
}

/// Up a 15 % slope on a route: slower, more current, and no stall or impact taken for one;
/// and down it on the way back. The slope is on the screen.
#[test]
fn hills_are_not_stalls() {
    for (name, ground) in [("up", uphill as fn(f64, f64) -> f64), ("down", downhill)] {
        for seed in 1..=3 {
            let mut setup = straight_route(seed);
            setup.gnss = GnssModel::phone();
            setup.ground = Some(ground);
            setup.baro = baro();
            setup.imu.vibration = 0.8;
            setup.car.accel_max = 2.5;
            let mut sim = Sim::new(setup);
            let mut slope = String::new();
            while sim.t() < 120.0 && !(sim.nav_mode() == mode::ARRIVED && sim.v.abs() < 0.01) {
                let t = sim.t();
                sim.run_until(t + 0.5);
                if sim.pose.x > 25.0 && slope.is_empty() {
                    slope = sim.control.sensor_lines(sim_now(&sim)).into_iter().find(|l| l.starts_with("slope")).unwrap_or_default();
                }
            }
            println!("15 % {name}, seed {seed}: arrived {}, \"{slope}\", alerts {:?}", sim.out.arrived_at.is_some(), sim.out.alerts);
            assert!(sim.out.arrived_at.is_some(), "{}", sim.message());
            assert!(sim.out.alerts.is_empty(), "{:?}", sim.out.alerts);
            let want = if name == "up" { "slope: +1" } else { "slope: -1" };
            assert!(slope.starts_with(want), "{slope}");
        }
    }
}

fn sim_now(sim: &Sim) -> std::time::Instant {
    sim.instant(sim.t())
}

// ------------------------------------------------------------------------------------
// The light.

/// Dusk falls during a route round the block: daylight to 20 s, night by 45 s. The car
/// says so once each time, slows to what the camera's exposure allows, and arrives. Later
/// it is too dark for the camera: a new route waits, saying so.
#[test]
fn dusk_falls_during_a_route() {
    fn light(t: f64) -> f64 {
        match t {
            t if t < 20.0 => 2.5,
            t if t < 45.0 => 2.5 - 3.0 * (t - 20.0) / 25.0,
            t if t < 150.0 => -0.5,
            _ => -2.0,
        }
    }
    let setup = Setup {
        seed: 2,
        start: Pose { x: 0.0, y: -1.0, yaw: 0.2 },
        gnss: GnssModel::phone(),
        imu: imu(),
        routes: vec![("block", block())],
        events: vec![(1.0, Event::Command("start block"))],
        light: Some(light),
        ..Default::default()
    };
    let mut sim = Sim::new(setup);
    sim.run_to_arrival(200.0);
    let day = sim.out.trace.iter().filter(|s| s.t > 8.0 && s.t < 18.0).map(|s| s.v).fold(0.0, f64::max);
    let night = sim.out.trace.iter().filter(|s| s.t > 50.0 && sim.out.arrived_at.is_none_or(|a| s.t < a)).map(|s| s.v).fold(0.0, f64::max);
    let alerts: Vec<&str> = sim.out.alerts.iter().map(|(_, a)| a.as_str()).collect();
    println!("dusk during a route: {day:.2} m/s by day, {night:.2} m/s at night, arrived at {:.0} s; said {alerts:?}", sim.out.arrived_at.unwrap_or(f64::NAN));
    assert!(sim.out.arrived_at.is_some());
    assert!(day > 1.15 && night < 1.0, "{day} {night}");
    assert_eq!(alerts.iter().filter(|a| a.contains("getting dark")).count(), 1);
    assert_eq!(alerts.iter().filter(|a| a.contains("It is dark")).count(), 1);
    assert_eq!(sim.control.light_line(sim_now(&sim)), "night");

    // Too dark: a route waits, saying so.
    sim.run_until(155.0);
    let _ = sim.command("reverse");
    let _ = sim.command("start");
    sim.run_until(165.0);
    println!("too dark: \"{}\"; moved {:.2} m", sim.message(), sim.out.trace.iter().filter(|s| s.t > 155.0).map(|s| s.v.abs()).fold(0.0, f64::max));
    assert!(sim.message().contains("too dark for the camera"), "{}", sim.message());
    assert!(sim.out.trace.iter().filter(|s| s.t > 155.0).all(|s| s.v.abs() < 0.05));
    assert!(sim.out.alerts.iter().any(|(_, a)| a.contains("Too dark")));
}
