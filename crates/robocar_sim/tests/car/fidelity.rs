//! The same drives through the closed-loop harness of `robocar_core/tests/drive` (`sim.rs`:
//! `Control` and the VESC driver in one loop on the harness's own 5 ms ticks, as the drive
//! tests run them) and through the whole car with the app's simulator (`rig.rs`: `Car`'s
//! threads, the simulated VESC's link, the sensors' thread, the camera's frames), with the
//! simulator's models in both. What differs, and why, is printed; what must agree is
//! asserted.
//!
//! The differences by construction:
//! * Timing. The harness calls `Control::tick` every 50 ms exactly and hands each message
//!   over with a fixed delay. In the car, the control thread's 50 ms, the VESC loop (read
//!   waits of 1 to 10 ms), the link's 2 ms polls and the sensors' thread interleave; a
//!   command reaches the motor up to a cycle later or earlier, so stops differ by a few
//!   centimetres.
//! * The camera. The harness's camera is the `CameraModel` (10 Hz, 0.15 s late, 10 %
//!   missed). The app's simulator with `real_camera` (the default) adds the virtual
//!   obstacles to the real camera's frames (20 fps here, no latency of their own), with the
//!   same model's noise and misses.
//! * The sensors' random numbers: the same models, other draws (the GPS's bias above all),
//!   so routes end within the goal tolerance and the GPS error, not on the same spot.

use crate::rig::*;
use crate::sim::{Event, Setup, Sim};
use crate::world::Obstacle;
use robocar_autonomy::codes::nav as nav_mode;
use robocar_autonomy::pursuit::Path;
use robocar_core::config::Config;
use robocar_sim::models::{BaroModel, ImuModel, MagModel};
use robocar_sim::SimConfig;

/// What a drive came to, either way.
#[derive(Debug, Default)]
struct Drive {
    /// From 'start' to arrived, s.
    arrived: Option<f64>,
    end: (f64, f64),
    /// The farthest off the route, m (moving, after the start).
    off: f64,
    max_v: f64,
    min_gap: f64,
    /// The emergency stop: speed then, how far the car went on, how long it took to stand.
    stop: Option<(f64, f64, f64)>,
}

/// The harness with the simulator's models, as `Engine::new` sets them up.
fn setup(sim: &SimConfig, seed: u64) -> Setup {
    Setup {
        seed,
        car: sim.car(),
        gnss: sim.gnss(),
        imu: ImuModel { enabled: true, ..ImuModel::default() },
        mag: MagModel { enabled: true, hard_iron: [0.0; 3], ..MagModel::default() },
        baro: BaroModel { enabled: true, ..BaroModel::default() },
        cfg: Config::default(),
        ..Setup::default()
    }
}

/// (t, x, y, v) samples to the measures.
fn measure(trace: &[(f64, f64, f64, f64)], route: Option<&[(f64, f64)]>, from: f64) -> (f64, f64) {
    let path = route.map(|r| Path::new(r.to_vec()));
    let mut off = 0f64;
    let mut max_v = 0f64;
    for &(t, x, y, v) in trace.iter().filter(|s| s.0 >= from) {
        max_v = max_v.max(v.abs());
        if let Some(p) = &path {
            if v.abs() > 0.1 {
                off = off.max(p.project((x, y), 0.0, f64::INFINITY).offset.abs());
            }
        }
        let _ = t;
    }
    (off, max_v)
}

/// From the stop at `at`: the speed then, the distance to standing, the time to it.
fn stopping(trace: &[(f64, f64, f64, f64)], at: f64) -> Option<(f64, f64, f64)> {
    let i = trace.iter().position(|s| s.0 >= at)?;
    let (_, x0, y0, v0) = trace[i];
    let j = i + trace[i..].iter().position(|s| s.3.abs() < 0.01)?;
    let (t1, x1, y1, _) = trace[j];
    Some((v0, (x1 - x0).hypot(y1 - y0), t1 - trace[i].0))
}

fn harness(mut s: Setup, route: Option<(&'static str, Vec<(f64, f64)>)>, estop_at: Option<f64>, secs: f64) -> Drive {
    const START: f64 = 1.0;
    if let Some((name, pts)) = &route {
        s.routes = vec![(name, pts.clone())];
        s.events.push((START, Event::Command(if *name == "l" { "start l" } else { "start straight" })));
    }
    if let Some(at) = estop_at {
        s.events.push((at, Event::Estop(true)));
    }
    let mut sim = Sim::new(s);
    if route.is_some() {
        sim.run_to_arrival(secs);
        let t = sim.t();
        sim.run_until(t + 3.0);
    } else {
        sim.run_until(secs);
    }
    let trace: Vec<_> = sim.out.trace.iter().map(|s| (s.t, s.pose.x, s.pose.y, s.v)).collect();
    let (off, max_v) = measure(&trace, route.as_ref().map(|r| r.1.as_slice()), START);
    Drive { arrived: sim.out.arrived_at.map(|t| t - START), end: (sim.pose.x, sim.pose.y), off, max_v, min_gap: sim.out.min_gap, stop: estop_at.and_then(|at| stopping(&trace, at)) }
}

fn whole_car(sim: SimConfig, route: Option<(&'static str, Vec<(f64, f64)>)>, obstacles: &[Obstacle], stick: Option<(f32, f32)>, estop_at: Option<f64>, secs: f64) -> Drive {
    let routes = route.iter().map(|(n, p)| (n.to_string(), p.clone())).collect();
    let mut r = Rig::new(Opts { sim, routes, ..Opts::default() });
    r.sim_on(route.as_ref().map(|r| r.0)).unwrap();
    for o in obstacles {
        r.place(*o);
    }
    r.run(3.05);
    assert!(r.release());
    let t0 = r.t();
    let mut arrived = None;
    if let Some((name, _)) = &route {
        r.command(&format!("start {name}"));
        if r.run_until(secs, |r| r.snap.mode == nav_mode::ARRIVED) {
            arrived = Some(r.t() - t0);
        }
        r.run_until(5.0, |r| r.speed() == 0.0);
        r.run(3.0);
    } else {
        r.stick(stick);
        if let Some(at) = estop_at {
            r.run(at);
            r.estop_tap();
        }
        r.run(t0 + secs - r.t());
    }
    let trace: Vec<_> = r.trace.iter().map(|s| (s.t - t0, s.x, s.y, s.v)).collect();
    let (off, max_v) = measure(&trace, route.as_ref().map(|r| r.1.as_slice()), 0.0);
    r.assert_clean("fidelity");
    Drive { arrived, end: r.pos(), off, max_v, min_gap: r.watch.min_gap, stop: estop_at.and_then(|at| stopping(&trace, at)) }
}

fn l_route() -> (&'static str, Vec<(f64, f64)>) {
    ("l", vec![(0.0, 0.0), (20.0, 0.0), (20.0, 20.0)])
}

fn straight_route() -> (&'static str, Vec<(f64, f64)>) {
    ("straight", vec![(0.0, 0.0), (30.0, 0.0)])
}

fn show(what: &str, d: &Drive) {
    println!(
        "{what:28} arrived {:>6} s, end ({:5.1}, {:5.1}), off {:4.2} m, fastest {:4.2} m/s, nearest {:5.2} m, stop {:?}",
        d.arrived.map_or("-".into(), |t| format!("{t:.1}")),
        d.end.0,
        d.end.1,
        d.off,
        d.max_v,
        d.min_gap.min(99.0),
        d.stop.map(|(v, d, t)| format!("{v:.2} m/s: {d:.2} m in {t:.2} s"))
    );
}

/// A route with a turn: both arrive near the end, as fast, as close to the route.
#[test]
fn a_route_both_ways() {
    let sim = SimConfig { gps_noise: 1.0, ..at_start() };
    let car = whole_car(sim.clone(), Some(l_route()), &[], None, None, 120.0);
    show("whole car", &car);
    let mut runs = Vec::new();
    for seed in 1..=3 {
        let h = harness(setup(&sim, seed), Some(l_route()), None, 120.0);
        show(&format!("harness, seed {seed}"), &h);
        runs.push(h);
    }
    let end = (20.0, 20.0);
    let cruise = Config::default().navigator.cruise_speed;
    for d in runs.iter().chain([&car]) {
        let took = d.arrived.expect("arrived");
        assert!((d.end.0 - end.0).hypot(d.end.1 - end.1) < 4.0 && d.off < 3.0, "{d:?}");
        assert!(d.max_v <= cruise + 0.05, "{d:?}");
        // 40 m at the cruise speed, less the goal tolerance (2 m) and the GPS error; the
        // start and the corner slower.
        assert!(took > 34.0 / cruise && took < 40.0 / cruise + 25.0, "{d:?}");
    }
    let (lo, hi) = runs.iter().map(|d| d.arrived.unwrap()).fold((f64::INFINITY, 0f64), |(a, b), t| (a.min(t), b.max(t)));
    let took = car.arrived.unwrap();
    assert!(took > lo - 6.0 && took < hi + 6.0, "the whole car took {took:.1} s, the harness {lo:.1} to {hi:.1}");
}

/// Braking from the controller's 1 m/s on the emergency stop: the same car model, so the
/// same stop within a control cycle's travel.
#[test]
fn braking_both_ways() {
    let sim = at_start();
    let car = whole_car(sim.clone(), None, &[], Some((1.0, 0.0)), Some(6.0), 10.0);
    show("whole car", &car);
    let mut s = setup(&sim, 1);
    s.teleop = Some(|_| Some((1.0, 0.0)));
    // The harness's time starts with the stop released; the car's 3 s later.
    let h = harness(s, None, Some(6.0), 10.0);
    show("harness", &h);
    let (cv, cd, ct) = car.stop.expect("the car stopped");
    let (hv, hd, ht) = h.stop.expect("the harness's car stopped");
    assert!((cv - 1.0).abs() < 0.05 && (hv - 1.0).abs() < 0.05, "both at 1 m/s: {cv} {hv}");
    // A control cycle (50 ms) at 1 m/s is 5 cm; the VESC loop's and the link's waits add
    // up to 12 ms more.
    assert!((cd - hd).abs() < 0.08, "stopping distance: whole car {cd:.3} m, harness {hd:.3} m");
    assert!((ct - ht).abs() < 0.1, "time to standing: whole car {ct:.2} s, harness {ht:.2} s");
}

/// A cone on a straight route: both go around it (or stop short), neither touches it,
/// passing about as close.
#[test]
fn a_cone_both_ways() {
    let sim = SimConfig { gps_noise: 0.5, ..at_start() };
    let cone = Obstacle::cone((15.0, 0.3), 0.15);
    let car = whole_car(sim.clone(), Some(straight_route()), &[cone], None, None, 90.0);
    show("whole car", &car);
    let mut runs = Vec::new();
    for seed in 1..=3 {
        let mut s = setup(&sim, seed);
        s.obstacles = vec![cone];
        let h = harness(s, Some(straight_route()), None, 90.0);
        show(&format!("harness, seed {seed}"), &h);
        runs.push(h);
    }
    for d in runs.iter().chain([&car]) {
        assert!(d.arrived.is_some() && d.min_gap > 0.0, "{d:?}");
    }
}
