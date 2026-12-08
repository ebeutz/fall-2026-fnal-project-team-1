//! Every scenario a person can play with the phone and the simulated car, the whole car
//! as the app wires it, on simulated time. Besides what each asserts, the rig's `Watch`
//! checks every 10 ms: the emergency stop is honoured from the next cycle, no set-point
//! over a limit, no NaN shown, no obstacle seen in time touched, no route standing silent.

use crate::rig::*;
use robocar_autonomy::codes::{nav as nav_mode, safety as safety_state};
use robocar_autonomy::pursuit::Path;
use robocar_core::config::Config;
use robocar_core::drive::Drive;
use robocar_hw::vesc::{self as proto, Command};
use robocar_sim::world::{Kind, Obstacle};
use robocar_sim::SimConfig;

pub fn straight() -> Vec<(f64, f64)> {
    vec![(0.0, 0.0), (30.0, 0.0)]
}

pub fn l_shape() -> Vec<(f64, f64)> {
    vec![(0.0, 0.0), (20.0, 0.0), (20.0, 20.0)]
}

/// A quarter circle of radius 15 m between two straights, waypoints every 2 m.
pub fn curved() -> Vec<(f64, f64)> {
    let mut p = vec![(0.0, 0.0), (10.0, 0.0)];
    for k in 1..=12 {
        let a = k as f64 / 12.0 * std::f64::consts::FRAC_PI_2;
        p.push((10.0 + 15.0 * a.sin(), 15.0 - 15.0 * a.cos()));
    }
    p.push((25.0, 25.0));
    p
}

/// A circle of radius 10 m, start = end.
pub fn closed_loop() -> Vec<(f64, f64)> {
    (0..=32)
        .map(|k| {
            let a = k as f64 / 32.0 * std::f64::consts::TAU;
            (10.0 * a.sin(), 10.0 - 10.0 * a.cos())
        })
        .collect()
}

pub fn out_and_back() -> Vec<(f64, f64)> {
    vec![(0.0, 0.0), (20.0, 0.0), (0.0, 0.0)]
}

pub fn shapes() -> Vec<(&'static str, Vec<(f64, f64)>)> {
    vec![("straight", straight()), ("l", l_shape()), ("curved", curved()), ("loop", closed_loop()), ("there-and-back", out_and_back())]
}

fn routes(list: &[(&str, Vec<(f64, f64)>)]) -> Vec<(String, Vec<(f64, f64)>)> {
    list.iter().map(|(n, p)| (n.to_string(), p.clone())).collect()
}

/// Simulating (at `route`'s start if given), the stop released once it may be (3 s after
/// the simulator's tap).
pub fn armed(opts: Opts, route: Option<&str>) -> Rig {
    let mut r = Rig::new(opts);
    let note = r.sim_on(route).unwrap();
    assert!(note.contains("simulated car at"), "{note}");
    assert!(r.car.snapshot().estop, "turning it on engages the stop");
    r.run(1.0);
    assert!(!r.release(), "released 1 s after the tap");
    // The refused release counts as a tap: 3 s from now.
    r.run(2.5);
    assert!(!r.release(), "3.5 s after the first tap, 2.5 s after the refused release");
    r.run(3.01);
    assert!(r.release(), "3 s after the last tap");
    r.run(0.1);
    assert!(!r.car.snapshot().estop);
    r
}

fn max_offset(r: &Rig, route: &[(f64, f64)], from: f64) -> f64 {
    let path = Path::new(route.to_vec());
    r.trace.iter().filter(|s| s.t >= from && s.v.abs() > 0.1).map(|s| path.project((s.x, s.y), 0.0, f64::INFINITY).offset.abs()).fold(0.0, f64::max)
}

/// By controller: forward, turning, turbo, reverse, let go. The speeds are the stick's
/// share of `max_speed` (or `turbo_speed`), the turns within what the camera sees, the
/// reverse within `max_reverse`; letting go stops the car. The odometry is the distance.
/// Turbo at 2.5 m/s under a governor that allows 3 m/s, so that it is `turbo_speed` that
/// limits (the shipped 2 m/s for both would not tell them apart).
#[test]
fn driving_by_controller() {
    let mut core = Config::default();
    core.teleop.turbo_speed = 2.5;
    core.safety.max_speed = 3.0;
    let mut r = armed(Opts { core, ..Opts::default() }, None);
    assert!(r.car.screen_lines().iter().any(|l| l == "VESC: simulated"), "{:?}", r.car.screen_lines());
    assert!(r.car.screen_lines().iter().any(|l| l.starts_with("controller connected")), "{:?}", r.car.screen_lines());
    let t0 = r.t();
    r.stick(Some((0.5, 0.0)));
    assert!(r.run_until(2.0, |r| (r.speed() - 0.5).abs() < 0.02));
    r.run(4.0);
    let (x, y) = r.pos();
    assert!(x > 2.0 && y.abs() < 0.2, "east along the start's heading: ({x:.2}, {y:.2})");
    assert_eq!((r.snap.source.as_str(), r.snap.safety_state), ("teleop", safety_state::CLEAR), "{}", r.snap.safety_reason);
    assert!((r.snap.speed - 0.5).abs() < 0.05, "the governor's speed: {}", r.snap.speed);
    println!("forward: 0.5 m/s after {:.2} s", r.trace.iter().find(|s| s.t > t0 && (s.v - 0.5).abs() < 0.02).unwrap().t - t0);

    // A gentle turn left (5°): driven, slower than the cap; full lock (23°): the camera sees
    // too little of that circle, the car stops and says so.
    r.stick(Some((1.0, 0.22)));
    r.run(4.0);
    let cap = blind_cap(&r.opts.core, 0.22 * 0.4);
    assert!(r.speed() > 0.3 && r.speed() <= cap + 0.02, "{:.2} m/s, cap {cap:.2}", r.speed());
    assert!(r.last.as_ref().unwrap().yaw > 0.3, "turned left");
    r.stick(Some((1.0, 1.0)));
    r.run(3.0);
    assert_eq!(r.speed(), 0.0, "{}", r.snap.safety_reason);
    assert!(r.snap.safety_reason.contains("turning blind"), "{}", r.snap.safety_reason);
    assert!(r.voice.said("Turning blind: straighten the wheels."));
    r.stick(Some((1.0, 0.0)));
    assert!(r.run_until(4.0, |r| r.speed() > 0.9), "straight again: drives ({})", r.snap.safety_reason);

    // Turbo: RB with the stick full forward, at most turbo_speed.
    r.turbo(true);
    r.run(5.0);
    assert!((r.speed() - 2.5).abs() < 0.05, "turbo: {:.2}", r.speed());
    r.turbo(false);
    r.stick(Some((0.0, 0.0)));
    assert!(r.run_until(5.0, |r| r.speed() == 0.0));
    // Backwards: at most max_reverse (1 m/s) and the stick's share.
    r.stick(Some((-0.6, 0.0)));
    r.run(3.0);
    assert!((r.speed() + 0.6).abs() < 0.03, "reverse: {:.2}", r.speed());
    // Let go of LB: one stop, the car stands.
    r.stick(None);
    assert!(r.run_until(3.0, |r| r.speed() == 0.0));
    r.run(2.0);
    assert_eq!(r.speed(), 0.0);
    let (true_m, tacho_m) = r.sim.odometer().unwrap();
    assert!((true_m - tacho_m).abs() < 0.05, "odometer {true_m:.2} m, tachometer {tacho_m:.2} m");
    println!("by controller: {true_m:.1} m driven, fastest {:.2} m/s, E-STOP to zero at most {:.3} s", r.watch.max_v, r.watch.worst_estop);
    r.assert_clean("by controller");
}

/// Record a route by driving it with the controller, then drive it: started from its
/// beginning (the simulator put back there, as the website's "on <route>" does).
#[test]
fn recording_a_route_and_driving_it() {
    let mut r = armed(Opts { sim: SimConfig { gps_noise: 0.5, ..at_start() }, ..Opts::default() }, None);
    r.command("record walk");
    assert!(r.snap.recording || r.car.snapshot().recording, "{}", r.car.snapshot().message);
    r.stick(Some((1.0, 0.0)));
    r.run(12.0);
    r.stick(Some((1.0, 0.3)));
    // A left turn of about 90° (the camera allows ~0.8 m/s on this circle).
    assert!(r.run_until(20.0, |r| r.last.as_ref().unwrap().yaw > 1.5));
    r.stick(Some((1.0, 0.0)));
    r.run(10.0);
    r.stick(None);
    r.run(2.0);
    let driven: Vec<(f64, f64)> = r.trace.iter().filter(|s| s.v > 0.1).map(|s| (s.x, s.y)).collect();
    r.command("record stop");
    let snap = r.car.snapshot();
    assert!(!snap.recording && snap.message.contains("walk"), "{}", snap.message);
    assert!(r.dir.path().join("routes/walk.gpx").exists() || std::fs::read_dir(r.dir.path().join("routes")).unwrap().count() > 0);
    println!("recorded: {} points, {:.0} m: {}", snap.recorded_points, snap.route_length, snap.message);

    // Back to its start (the simulator again, at the route), and driven.
    r.sim.action("off", None).unwrap();
    r.run(0.5);
    r.sim_on(Some("walk")).unwrap();
    r.run(3.1);
    assert!(r.release());
    r.trace.clear();
    let t0 = r.t();
    r.command("start walk");
    assert!(r.run_until(150.0, |r| r.snap.mode == nav_mode::ARRIVED), "{}", r.snap.message);
    r.run(2.0);
    // The recording as the map has it (in this run's frame: its first point is (0, 0)),
    // and the path really driven while recording, moved to start there too.
    let recorded = r.sim.snapshot().route;
    assert!(recorded.len() >= 5, "{recorded:?}");
    let path = Path::new(recorded.clone());
    let worst = r.trace.iter().filter(|s| s.v > 0.1).map(|s| path.project((s.x, s.y), 0.0, f64::INFINITY).offset.abs()).fold(0.0, f64::max);
    let end = *recorded.last().unwrap();
    let (x, y) = r.pos();
    let truth = Path::new(driven.iter().map(|&(x, y)| (x - driven[0].0, y - driven[0].1)).collect());
    let vs_truth = r.trace.iter().filter(|s| s.v > 0.1).map(|s| truth.project((s.x, s.y), 0.0, f64::INFINITY).offset.abs()).fold(0.0, f64::max);
    println!("drove the recording in {:.0} s: {worst:.2} m off it at most ({vs_truth:.2} m off the path driven), stopped {:.2} m from its end", r.t() - t0, (x - end.0).hypot(y - end.1));
    assert!(worst < 3.0 && (x - end.0).hypot(y - end.1) < 3.5, "{worst} ({x:.1}, {y:.1}) vs {end:?}");
    r.assert_clean("recording");
}

/// The simulator turned off and on again elsewhere (at a route's start, facing east,
/// after the last simulated car ended facing north), and a route started at once: the
/// navigator does not steer by the last car's heading. (It did: 5 m off the route before
/// the GPS course corrected it.) The same after a simulation for the real car: it starts
/// with no position and no heading.
#[test]
fn a_new_simulation_starts_with_nothing_known() {
    let mut r = armed(Opts { routes: routes(&[("straight", straight())]), ..Opts::default() }, None);
    r.stick(Some((1.0, 0.3)));
    assert!(r.run_until(20.0, |r| r.last.as_ref().unwrap().yaw > 1.5));
    r.stick(Some((1.0, 0.0)));
    r.run(8.0);
    r.stick(None);
    r.run(2.0);
    assert!(r.car.snapshot().position_error.is_finite(), "known by now");
    r.sim.action("off", None).unwrap();
    r.run(0.5);
    assert!(!r.car.snapshot().position_error.is_finite(), "the real car: not where the simulated one was");
    r.sim_on(Some("straight")).unwrap();
    r.run(3.1);
    assert!(r.release());
    let t0 = r.t();
    r.command("start straight");
    assert!(r.run_until(100.0, |r| r.snap.mode == nav_mode::ARRIVED), "{}", r.snap.message);
    let off = max_offset(&r, &straight(), t0);
    println!("a route at once on a new simulation, the last car facing north: {off:.2} m off the route at most");
    assert!(off < 2.0, "{off}");
    r.assert_clean("new simulation");
}

/// Each route shape, started at its beginning, driven to its end within the GPS's error.
#[test]
fn each_route_shape() {
    for (name, pts) in shapes() {
        let mut r = armed(Opts { routes: routes(&[(name, pts.clone())]), sim: SimConfig { gps_noise: 1.0, ..SimConfig::default() }, ..Opts::default() }, Some(name));
        let t0 = r.t();
        r.command(&format!("start {name}"));
        assert!(r.run_until(200.0, |r| r.snap.mode == nav_mode::ARRIVED && r.speed() == 0.0), "{name}: {} {:?}", r.snap.message, r.pos());
        let took = r.t() - t0;
        r.run(3.0);
        let (x, y) = r.pos();
        let end = *pts.last().unwrap();
        let off = max_offset(&r, &pts, t0);
        println!("{name:15} arrived in {took:5.1} s, {:.2} m from the end, {off:.2} m off the route at most, fastest {:.2} m/s", (x - end.0).hypot(y - end.1), r.watch.max_v);
        assert!((x - end.0).hypot(y - end.1) < 4.0 && off < 3.0, "{name}: ({x:.1}, {y:.1}), off {off:.2}");
        assert!(r.watch.max_v <= r.opts.core.navigator.cruise_speed + 0.05);
        assert!(r.voice.said(&format!("Starting the route {}.", name.replace('-', " "))) && r.voice.said("We have arrived at the destination."), "{name}: {:?}", lock(&r.voice.said));
        r.assert_clean(name);
    }
}

/// Pause, resume and stop from the website during a route.
#[test]
fn pause_resume_and_stop() {
    let mut r = armed(Opts { routes: routes(&[("straight", straight())]), ..Opts::default() }, Some("straight"));
    r.command("start straight");
    assert!(r.run_until(20.0, |r| r.speed() > 1.0), "{}", r.snap.message);
    r.command("pause");
    assert!(r.run_until(3.0, |r| r.speed() == 0.0));
    let (x, _) = r.pos();
    r.run(5.0);
    assert_eq!(r.snap.mode, nav_mode::PAUSED);
    assert!((r.pos().0 - x).abs() < 1e-6, "stays paused");
    r.command("resume");
    assert!(r.run_until(10.0, |r| r.speed() > 1.0), "{}", r.snap.message);
    r.command("stop");
    assert!(r.run_until(3.0, |r| r.speed() == 0.0));
    r.run(3.0);
    assert_eq!(r.snap.mode, nav_mode::IDLE, "{}", r.snap.message);
    assert_eq!(r.speed(), 0.0);
    // 'resume' after 'stop' does nothing; 'start' again goes on from where the car is.
    r.command("resume");
    r.run(2.0);
    assert_eq!(r.speed(), 0.0);
    r.command("start straight");
    assert!(r.run_until(150.0, |r| r.snap.mode == nav_mode::ARRIVED), "{}", r.snap.message);
    r.assert_clean("pause");
}

/// The emergency stop from each of its sources, while the car drives: the screen's bar
/// and the website (the same taps), B on the controller, the app going to the background,
/// the simulator turned off, a real VESC plugged in. Each stops the car from the next
/// control cycle (the watch checks it), and it is released by hand only, 3 s after the
/// last tap.
#[test]
fn the_emergency_stop_from_each_source() {
    let drive = |r: &mut Rig| {
        r.stick(Some((1.0, 0.0)));
        assert!(r.run_until(4.0, |r| r.speed() > 0.9), "{}", r.snap.safety_reason);
    };
    let stopped = |r: &mut Rig, what: &str| {
        let t = r.t();
        assert!(r.run_until(2.0, |r| r.speed() == 0.0), "{what}: {:.2} m/s", r.speed());
        let braking = r.t() - t;
        r.run(1.0);
        assert_eq!(r.speed(), 0.0, "{what}");
        assert_eq!(r.snap.safety_state, safety_state::ESTOP, "{what}: {}", r.snap.safety_reason);
        assert!(r.car.screen_lines().iter().any(|l| l.contains("EMERGENCY STOP")), "{what}: {:?}", r.car.screen_lines());
        println!("{what:30}: standing {braking:.2} s after, the VESC told to stop within {:.3} s", r.watch.worst_estop);
    };

    // The screen's bar (the website's button is the same tap).
    let mut r = armed(Opts::default(), None);
    drive(&mut r);
    r.estop_tap();
    stopped(&mut r, "the screen's or website's tap");
    assert!(!r.release(), "at once");
    r.run(2.0);
    assert!(!r.release(), "2 s after the refused release");
    r.run(3.01);
    assert!(r.release());
    assert!(r.run_until(4.0, |r| r.speed() > 0.9), "released: the stick drives again");

    // B on the controller: engaged by the car itself; the release is a tap's.
    r.press_b();
    stopped(&mut r, "B on the controller");
    r.run(1.0);
    assert!(r.release(), "B is not a tap: released at once");
    assert!(r.run_until(4.0, |r| r.speed() > 0.9));

    // The app to the background and back: engaged; the website cannot release it while
    // the app is away; back on the screen, it is released by hand.
    r.pause_app(true);
    stopped(&mut r, "the app in the background");
    r.run(4.0);
    assert!(!r.release(), "not while the app is in the background");
    r.pause_app(false);
    r.run(1.0);
    assert!(r.car.snapshot().estop, "still engaged when the app is back");
    assert!(r.release());
    assert!(r.run_until(4.0, |r| r.speed() > 0.9), "{}", r.snap.safety_reason);

    // Turning the simulator off: engaged, the simulated link closes.
    let before = r.t();
    r.sim.action("off", None).unwrap();
    r.run(0.2);
    assert!(r.car.snapshot().estop && !r.car.simulating() && !r.car.vesc_connected());
    assert!(r.voice.said_after(before, "Simulation off"));
    assert!(!r.release(), "a tap: 3 s");

    // A real VESC plugged in while simulating.
    let mut r = armed(Opts::default(), None);
    drive(&mut r);
    let before = r.t();
    r.plug_real_vesc();
    assert!(!r.sim.active() && r.car.snapshot().estop);
    assert!(r.voice.said_after(before, "A real VESC was connected"));
    r.run(1.5);
    let told = r.real_told();
    let motor: Vec<&Command> = told.iter().filter(|c| matches!(c, Command::SetRpm(_) | Command::SetCurrent(_))).collect();
    assert!(motor.len() > 10 && motor.iter().all(|c| **c == proto::STOP), "{motor:?}");
    assert!(!r.release(), "the simulator's tap: 3 s");
    r.run(2.0);
    assert!(!r.release(), "2 s after the refused release");
    r.run(3.01);
    assert!(r.release());
    r.run(0.5);
    assert!(r.real_told().iter().any(|c| matches!(c, Command::SetRpm(e) if *e > 4000.0)), "released: the stick drives the real VESC");
    r.unplug_real_vesc();
    assert!(r.sim.available());
    r.assert_clean("E-STOP");
}

/// A real person in front of the phone's camera (who stays where they are relative to the
/// phone, as the simulated car does not move the phone): within `person_stop_distance`
/// (3 m) the car stops, says so and goes on once they leave; further away it drives at
/// the speed that would stop it by then.
#[test]
fn a_real_person_in_front_of_the_camera() {
    for d in [0.8f32, 1.5, 2.5, 4.0, 8.0] {
        let mut r = armed(Opts::default(), None);
        r.stick(Some((1.0, 0.0)));
        assert!(r.run_until(4.0, |r| r.speed() > 0.9));
        let t = r.t();
        r.input(|i| i.person = Some(d));
        let stopped = r.run_until(3.0, |r| r.speed() == 0.0);
        let after = r.t() - t;
        r.run(2.0);
        let c = &r.opts.core.safety;
        if (d as f64) <= c.person_stop_distance {
            assert!(stopped && r.speed() == 0.0, "{d} m");
            assert_eq!(r.snap.safety_state, safety_state::STOP_PERSON, "{d} m: {}", r.snap.safety_reason);
            assert!(r.voice.said("Person ahead. Stopping."), "{d} m: {:?}", lock(&r.voice.said));
            println!("a person {d} m ahead (real camera) at 1 m/s: standing {after:.2} s later");
        } else {
            let v = robocar_autonomy::safety::stopping_speed(d as f64 - c.person_stop_distance, c.decel, c.reaction_time).min(1.0);
            assert!(!stopped && (r.speed() - v).abs() < 0.1, "{d} m: {:.2} m/s, expected {v:.2}", r.speed());
            println!("a person {d} m ahead (real camera) at 1 m/s: drives on at {:.2} m/s", r.speed());
        }
        r.input(|i| i.person = None);
        assert!(r.run_until(6.0, |r| r.speed() > 0.9), "{d} m: goes again after they left: {}", r.snap.safety_reason);
        r.assert_clean("person");
    }
}

/// Virtual obstacles put ahead of the simulated car while it drives at 1 m/s by
/// controller and at 1.2 m/s on a route: a person, a cone, a parked car, at distances.
/// Seen far enough away, the car stops short of them (or goes around, on a route);
/// put inside its stopping distance, it may touch them (said, not a failure).
#[test]
fn virtual_obstacles_at_distances() {
    for kind in ["person", "cone", "car"] {
        let mut line = String::new();
        for ahead in [0.2, 1.0, 2.0, 4.0, 8.0, 15.0] {
            let mut r = armed(Opts::default(), None);
            r.stick(Some((1.0, 0.0)));
            assert!(r.run_until(4.0, |r| r.speed() > 0.9));
            r.sim.action(kind, Some(&ahead.to_string())).unwrap();
            r.run(20.0);
            let hit = r.sim.collisions();
            // From 1 m/s: the reaction (0.5 s, the frame, a cycle, the USB) and 0.5 m of
            // braking. Nearer, nothing can stop in time; nearer than 0.3 m to the lens the
            // camera does not even see it (below the picture): the car drives through.
            let needs = 1.0 * (0.5 + 0.13) + 0.5 + 0.05;
            if ahead > needs {
                assert_eq!(hit, 0, "{kind} {ahead} m ahead: touched");
                assert_eq!(r.speed(), 0.0, "{kind} {ahead} m ahead: still driving ({})", r.snap.safety_reason);
            }
            line += &format!(" {ahead} m: {}", if hit > 0 { "touched".to_string() } else { format!("{:.2} m short", r.watch.min_gap) });
            r.assert_clean(kind);
        }
        println!("a virtual {kind:6} ahead at 1 m/s by controller:{line}");
    }
    // On a route: a cone and a parked car on the way are gone around, a person waited for.
    for (kind, at) in [("cone", 10.0), ("car", 12.0), ("person", 10.0)] {
        let mut r = armed(Opts { routes: routes(&[("straight", straight())]), sim: SimConfig { gps_noise: 0.5, ..SimConfig::default() }, ..Opts::default() }, Some("straight"));
        let o = match kind {
            "cone" => Obstacle { c: (at, 0.0), r: 0.15, kind: Kind::Cone, from: f64::NEG_INFINITY, until: f64::INFINITY },
            "car" => Obstacle { c: (at, 0.0), r: 0.9, kind: Kind::Vehicle, from: f64::NEG_INFINITY, until: f64::INFINITY },
            _ => Obstacle { c: (at, 0.0), r: 0.25, kind: Kind::Person, from: f64::NEG_INFINITY, until: 40.0 },
        };
        r.place(o);
        r.command("start straight");
        let arrived = r.run_until(150.0, |r| r.snap.mode == nav_mode::ARRIVED);
        let modes: std::collections::BTreeSet<u8> = r.trace.iter().map(|s| s.mode).collect();
        println!("a {kind} on the route: arrived {arrived}, nearest {:.2} m, modes {modes:?}, {}", r.watch.min_gap, r.snap.message);
        assert!(arrived, "{kind}: {}", r.snap.message);
        assert_eq!(r.sim.collisions(), 0, "{kind}");
        r.assert_clean(kind);
    }
}

/// GPS lost for 15 s and back, and a jump of 20 m that stays, on a route.
#[test]
fn gps_dropouts_and_jumps() {
    let mut r = armed(Opts { routes: routes(&[("l", l_shape())]), sim: SimConfig { gps_noise: 0.5, ..SimConfig::default() }, ..Opts::default() }, Some("l"));
    r.command("start l");
    r.run(8.0);
    r.engine(|e| e.gnss_off = true);
    let mut msgs = std::collections::BTreeSet::new();
    let t0 = r.t();
    while r.t() < t0 + 15.0 {
        r.run(0.5);
        msgs.insert(r.snap.message.clone());
    }
    let without = r.trace.iter().filter(|s| s.t >= t0).map(|s| s.v.abs() * STEP).sum::<f64>();
    r.engine(|e| e.gnss_off = false);
    assert!(r.run_until(120.0, |r| r.snap.mode == nav_mode::ARRIVED), "{}", r.snap.message);
    println!("GPS off for 15 s: drove {without:.1} m without it; said {msgs:?}");
    assert!(msgs.iter().any(|m| m.contains("GPS")) || without > 5.0, "{msgs:?}");
    let off = max_offset(&r, &l_shape(), 0.0);
    assert!(off < 5.0, "{off}");
    r.assert_clean("GPS off");

    let mut r = armed(Opts { routes: routes(&[("straight", straight())]), sim: SimConfig { gps_noise: 0.5, ..SimConfig::default() }, ..Opts::default() }, Some("straight"));
    r.command("start straight");
    r.run(8.0);
    r.engine(|e| e.gnss_jump(0.0, 20.0));
    r.run(60.0);
    let off = max_offset(&r, &straight(), 0.0);
    println!("GPS jumps 20 m to the left for good at 8 s: {off:.1} m off the route at most, now {:?}: {}", r.snap.mode, r.snap.message);
    // It cannot know the jump from a move: it may follow it, but it says what it does and
    // never drives off further than the jump.
    assert!(off < 22.0, "{off}");
    r.assert_clean("GPS jump");
}

/// The simulator turned off and on again mid-drive.
#[test]
fn the_simulator_off_and_on_mid_drive() {
    let mut r = armed(Opts::default(), None);
    r.stick(Some((1.0, 0.0)));
    assert!(r.run_until(4.0, |r| r.speed() > 0.9));
    let taps = r.t();
    r.sim.action("toggle", None).unwrap();
    assert!(!r.sim.active() && !r.car.simulating() && r.car.snapshot().estop);
    r.run(0.5);
    assert!(!r.car.vesc_connected());
    assert!(!r.car.screen_lines().iter().any(|l| l.contains("SIMULATION")));
    // On again: a new world at the start, standing, the stop engaged again.
    r.sim.action("toggle", None).unwrap();
    r.run(0.5);
    assert!(r.sim.active() && r.car.snapshot().estop);
    let (x, y) = r.pos();
    assert!(x.hypot(y) < 0.01 && r.speed() == 0.0, "({x}, {y})");
    assert!(!r.release() && r.t() - taps < 3.0);
    r.run(3.01);
    assert!(r.release());
    assert!(r.run_until(4.0, |r| r.speed() > 0.9), "the stick still held: drives the new car");
    r.assert_clean("toggle");
}

/// `[simulator]` variants: enabled (starts by itself), without the real camera, a perfect
/// and a bad GPS, a sluggish and a nimble car, a long one.
#[test]
fn simulator_config_variants() {
    // enabled: on by itself once no VESC is found, with the stop engaged.
    let mut r = Rig::new(Opts { sim: SimConfig { enabled: true, ..at_start() }, ..Opts::default() });
    r.run(2.0);
    assert!(!r.sim.active(), "not before the USB was looked at");
    r.no_vesc();
    r.watch.estop_expected(r.t());
    assert!(r.run_until(2.0, |r| r.sim.active()));
    assert!(r.car.snapshot().estop);
    r.assert_clean("enabled");

    // Without the real camera: the person in front of the phone is not seen, the virtual
    // obstacles are.
    let mut r = armed(Opts { sim: SimConfig { real_camera: false, ..at_start() }, ..Opts::default() }, None);
    r.input(|i| i.person = Some(1.0));
    r.stick(Some((1.0, 0.0)));
    assert!(r.run_until(4.0, |r| r.speed() > 0.9), "{}", r.snap.safety_reason);
    r.sim.action("person", Some("6")).unwrap();
    assert!(r.run_until(8.0, |r| r.speed() == 0.0));
    r.run(2.0);
    assert_eq!(r.sim.collisions(), 0);
    assert_eq!(r.snap.safety_state, safety_state::STOP_PERSON, "{}", r.snap.safety_reason);
    r.assert_clean("real_camera = false");

    for (what, cfg) in [
        ("perfect GPS", SimConfig { gps_noise: 0.0, ..SimConfig::default() }),
        ("10 m of GPS error", SimConfig { gps_noise: 10.0, ..SimConfig::default() }),
        ("sluggish car", SimConfig { speed_lag: 0.6, max_accel: 0.5, gps_noise: 1.0, ..SimConfig::default() }),
        ("nimble car", SimConfig { speed_lag: 0.05, max_accel: 20.0, gps_noise: 1.0, ..SimConfig::default() }),
        ("long car", SimConfig { wheelbase: 0.6, gps_noise: 1.0, ..SimConfig::default() }),
    ] {
        let mut r = armed(Opts { routes: routes(&[("l", l_shape())]), sim: cfg, ..Opts::default() }, Some("l"));
        r.command("start l");
        let arrived = r.run_until(200.0, |r| r.snap.mode == nav_mode::ARRIVED);
        let (x, y) = r.pos();
        println!("{what:18}: arrived {arrived} at ({x:.1}, {y:.1}), {:.1} m off the route at most; {}", max_offset(&r, &l_shape(), 0.0), r.snap.message);
        if what != "10 m of GPS error" {
            assert!(arrived, "{what}: {}", r.snap.message);
        } else {
            assert!(arrived || r.snap.message.contains("GPS") || r.snap.mode == nav_mode::PAUSED, "{what}: {}", r.snap.message);
        }
        r.assert_clean(what);
    }
}

/// The simulated GPS gives the car a fix within a second of turning the simulator on, at
/// a route's start or at the configured place (the website says "GPS (simulated): no fix
/// yet, one comes every second" until then, not that the phone needs open sky).
#[test]
fn a_simulated_fix_within_a_second() {
    for route in [None, Some("straight")] {
        let mut r = Rig::new(Opts { routes: routes(&[("straight", straight())]), ..Opts::default() });
        let t0 = r.t();
        r.sim_on(route).unwrap();
        assert!(r.run_until(1.0, |r| r.snap.fix), "{route:?}: no fix after {:.2} s", r.t() - t0);
        r.assert_clean("first fix");
    }
}

/// The simulated lidar, as the website's Simulator section plays with it: a wall (which
/// the camera does not see) put ahead of the car driving at 1 m/s by controller; with the
/// lidar on the car stands short of it, without it drives into it. Then the lidar taken
/// off mid-drive: "Lidar lost.", the car stops, the screen and the website say so; put
/// back, "Lidar connected." and it drives again.
#[test]
fn a_wall_and_the_simulated_lidar() {
    for lidar in [true, false] {
        let mut r = armed(Opts { sim: SimConfig { lidar, ..at_start() }, ..Opts::default() }, None);
        r.stick(Some((1.0, 0.0)));
        assert!(r.run_until(4.0, |r| r.speed() > 0.9));
        r.sim.action("wall", Some("6")).unwrap();
        r.run(12.0);
        println!("a wall 6 m ahead at 1 m/s, simulated lidar {lidar}: {} collisions, nearest {:.2} m; {}", r.sim.collisions(), r.watch.min_gap, r.snap.safety_reason);
        if lidar {
            assert_eq!(r.sim.collisions(), 0);
            assert_eq!(r.speed(), 0.0, "{}", r.snap.safety_reason);
            assert!(r.voice.said("Lidar connected."));
            let l = r.snap.lidar.clone().expect("the lidar's line");
            assert_eq!(l.state, "live");
            assert!(l.line.starts_with("lidar: 10 Hz,") && l.line.contains("nearest") && l.line.ends_with("ahead"), "{}", l.line);
            assert_eq!(r.web().simulator().unwrap().lidar, Some(true));
        } else {
            assert!(r.sim.collisions() > 0, "the camera does not see walls");
            assert!(r.snap.lidar.is_none());
        }
        r.assert_clean("wall");
    }

    // Taken off while driving, then put back.
    let mut r = armed(Opts { sim: SimConfig { lidar: true, ..at_start() }, ..Opts::default() }, None);
    r.stick(Some((1.0, 0.0)));
    assert!(r.run_until(4.0, |r| r.speed() > 0.9));
    let t = r.t();
    r.sim.action("lidar", Some("off")).unwrap();
    assert!(r.run_until(3.0, |r| r.speed() == 0.0), "stops without its lidar: {}", r.snap.safety_reason);
    r.run(1.0);
    assert!(r.voice.said_after(t, "Lidar lost."));
    assert!(r.snap.safety_reason.starts_with("lidar lost: not driving"), "{}", r.snap.safety_reason);
    assert!(r.snap.lidar.as_ref().is_some_and(|l| l.state == "lost" && l.line.starts_with("!lidar unplugged")));
    assert!(r.car.screen_lines().iter().any(|l| l.starts_with("!lidar unplugged")), "{:?}", r.car.screen_lines());
    let t = r.t();
    r.sim.action("lidar", None).unwrap();
    assert!(r.run_until(5.0, |r| r.speed() > 0.9), "drives again: {}", r.snap.safety_reason);
    assert!(r.voice.said_after(t, "Lidar connected."));
    r.assert_clean("lidar off and on");
}
