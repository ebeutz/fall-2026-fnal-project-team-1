//! Routes under a phone's GNSS as it really is: once a second and late, a bias of a few
//! metres that wanders, multipath jumps of tens of metres, stretches of bad reception and
//! dropouts. The numbers printed are the ones in the README.

use crate::sim::*;
use crate::world::*;
use robocar_autonomy::codes::nav as mode;
use robocar_autonomy::pursuit::Path;

/// 40 x 20 m around a car park: 100 m with three left turns.
pub fn block() -> Vec<(f64, f64)> {
    vec![(0.0, 0.0), (40.0, 0.0), (40.0, 20.0), (0.0, 20.0)]
}

/// What a run did, against the true route.
#[derive(Clone, Copy, Debug, Default)]
pub struct Score {
    pub arrived: bool,
    /// From the true goal at the end, m.
    pub goal: f64,
    /// True distance from the route while moving: RMS and largest, m.
    pub rms: f64,
    pub max: f64,
    /// Times the car stood for a second or more on the way outside the windows given.
    pub false_stops: u32,
    /// Seconds the route waited (not driving) inside them.
    pub waited: f64,
}

/// Score a finished run of `route`; `excused` are windows in which standing is right.
pub fn score(sim: &Sim, route: &[(f64, f64)], excused: &[(f64, f64)]) -> Score {
    let path = Path::new(route.to_vec());
    let (mut sq, mut n, mut max) = (0.0, 0usize, 0f64);
    let (mut stops, mut still_since, mut counted, mut waited) = (0u32, None::<f64>, false, 0.0);
    let start = sim.out.trace.iter().find(|s| s.v > 0.1).map_or(f64::INFINITY, |s| s.t);
    let end = sim.out.arrived_at.unwrap_or(f64::INFINITY);
    for s in sim.out.trace.iter().filter(|s| s.t > start && s.t < end) {
        if s.v.abs() > 0.1 {
            let d = path.project((s.pose.x, s.pose.y), 0.0, f64::INFINITY).offset.abs();
            sq += d * d;
            n += 1;
            max = max.max(d);
            still_since = None;
            counted = false;
            continue;
        }
        let excuse = excused.iter().any(|&(a, b)| s.t >= a && s.t < b + 5.0);
        if excuse {
            waited += 0.05;
            continue;
        }
        let since = *still_since.get_or_insert(s.t);
        if s.t - since >= 1.0 && !counted {
            stops += 1;
            counted = true;
        }
    }
    Score {
        arrived: sim.out.arrived_at.is_some(),
        goal: sim.dist_to(*route.last().unwrap()),
        rms: if n > 0 { (sq / n as f64).sqrt() } else { f64::NAN },
        max,
        false_stops: stops,
        waited,
    }
}

/// Runs `seeds` drives of the block and prints one line: arrivals, RMS and largest
/// distance from the true route, false stops.
pub fn run_case(name: &str, seeds: std::ops::RangeInclusive<u64>, make: impl Fn(u64) -> Setup, excused: &[(f64, f64)]) -> Summary {
    let mut scores = Vec::new();
    for seed in seeds {
        let mut sim = Sim::new(make(seed));
        sim.run_to_arrival(400.0);
        scores.push(score(&sim, &block(), excused));
    }
    let n = scores.len() as f64;
    let arrived = scores.iter().filter(|s| s.arrived).count();
    let rms = (scores.iter().map(|s| s.rms * s.rms).sum::<f64>() / n).sqrt();
    let max = scores.iter().map(|s| s.max).fold(0.0, f64::max);
    let goal = scores.iter().map(|s| s.goal).fold(0.0, f64::max);
    let stops: u32 = scores.iter().map(|s| s.false_stops).sum();
    let waited = scores.iter().map(|s| s.waited).sum::<f64>() / n;
    println!("{name:34} arrived {arrived}/{}  off the route rms {rms:4.2} m, max {max:5.2} m  goal <= {goal:5.2} m  false stops {stops}  waited {waited:4.1} s", scores.len());
    Summary { runs: scores.len(), arrived, rms, max, goal, false_stops: stops }
}

/// A case over several seeds.
#[derive(Clone, Copy, Debug)]
pub struct Summary {
    pub runs: usize,
    pub arrived: usize,
    pub rms: f64,
    pub max: f64,
    pub goal: f64,
    pub false_stops: u32,
}

fn phone_setup(seed: u64) -> Setup {
    Setup {
        seed,
        start: Pose { x: 0.0, y: -1.0, yaw: 0.2 },
        gnss: GnssModel::phone(),
        car: CarModel { steer_offset: 0.035, odom_scale: 1.03, ..Default::default() },
        routes: vec![("block", block())],
        events: vec![(1.0, Event::Command("start block"))],
        ..Default::default()
    }
}

/// The phone's GNSS in the open, with bad reception and a dropout, with a lot of multipath,
/// and with the accelerometer, a gyroscope with a bias and the wheels slipping twice.
///
/// Before the estimator (a low-pass of the fixes and a heading from the course, the same
/// seeds): open sky 4/8 arrived, rms 2.34 m, max 6.86 m, 4 false stops; bad reception 0/8,
/// max 8.42 m; multipath 0/8, max 9.75 m (multipath fixes moved the position and the car
/// paused "far from the route").
#[test]
fn phone_gnss_report() {
    let open = run_case("phone GNSS, open sky", 1..=8, phone_setup, &[]);
    let bad = run_case("bad reception 25-45 s (20 m), off 55-61 s", 1..=8, |seed| Setup { gnss_bad: vec![(25.0, 45.0, 20.0)], gnss_off: vec![(55.0, 61.0)], ..phone_setup(seed) }, &[(25.0, 45.0), (55.0, 61.0)]);
    let multipath = run_case("multipath every ~12 s", 1..=8, |seed| Setup { gnss: GnssModel { multipath: 0.08, ..GnssModel::phone() }, ..phone_setup(seed) }, &[]);
    let rough = run_case(
        "IMU, gyro bias 0.6°/s, wheel slip",
        1..=8,
        |seed| Setup {
            imu: ImuModel { enabled: true, ..Default::default() },
            gyro: GyroModel { bias: 0.01, ..Default::default() },
            slip: vec![(12.0, 15.0, 1.4), (40.0, 42.0, 1.6)],
            ..phone_setup(seed)
        },
        &[],
    );
    for (name, c) in [("open sky", open), ("bad reception", bad), ("multipath", multipath), ("rough", rough)] {
        // The bounds the README states: every run arrives, within 2.5 m RMS and 6 m at most
        // of the true route (the GPS's own wandering error is 2.5 m), and stops only where
        // it must (no fix at all).
        assert_eq!(c.arrived, c.runs, "{name}: {c:?}");
        assert!(c.rms < 2.5 && c.max < 6.0, "{name}: {c:?}");
        assert!(c.goal < 6.0, "{name}: {c:?}");
        assert_eq!(c.false_stops, 0, "{name}: {c:?}");
    }
}

/// A multipath jump of 25 m to the side for three fixes, on the straight: the car does not
/// turn towards it: against the same drive (same seed) in which those three fixes do not
/// come at all, the car is never more than 0.3 m further towards the jump (their velocities,
/// which multipath does not spoil, are still used).
#[test]
fn multipath_does_not_steer() {
    for seed in 1..=4 {
        let run = |jump: bool| {
            let mut setup = Setup { routes: vec![("straight", vec![(0.0, 0.0), (60.0, 0.0)])], events: vec![(1.0, Event::Command("start straight"))], ..phone_setup(seed) };
            setup.start = Pose::default();
            setup.gnss.multipath = 0.0;
            if jump {
                setup.events.push((25.0, Event::GnssJump(0.0, 25.0)));
                setup.events.push((28.0, Event::GnssJump(0.0, -25.0)));
            } else {
                setup.gnss_off = vec![(25.0, 28.0)];
            }
            let mut sim = Sim::new(setup);
            sim.run_to_arrival(120.0);
            sim
        };
        let (with, without) = (run(true), run(false));
        let (mut turn, mut toward) = (0f64, 0f64);
        for (a, b) in with.out.trace.iter().zip(without.out.trace.iter()).filter(|(a, _)| a.t > 24.0 && a.t < 40.0) {
            turn = turn.max(robocar_autonomy::wrap_pi(a.pose.yaw - b.pose.yaw));
            toward = toward.max(a.pose.y - b.pose.y);
        }
        println!("multipath 25 m to the left for 3 fixes, seed {seed}: at most {toward:.2} m and {:.1}° further left than without those fixes", turn.to_degrees());
        assert!(with.out.arrived_at.is_some(), "seed {seed}: {}", with.message());
        assert!(toward < 0.3, "seed {seed}: {toward} {turn}");
    }
}

/// 'start' under trees (15 m of error for the first 30 s): the route waits, saying so, and
/// sets off by itself once the GPS is good.
#[test]
fn a_route_waits_for_the_gps_and_goes_by_itself() {
    for seed in 1..=4 {
        let setup = Setup { gnss_bad: vec![(0.0, 30.0, 15.0)], ..phone_setup(seed) };
        let mut sim = Sim::new(setup);
        sim.run_until(20.0);
        let msg = sim.message();
        let moved = sim.out.distance;
        sim.run_to_arrival(300.0);
        let off = sim.out.trace.iter().find(|s| s.v.abs() > 0.1).map_or(f64::NAN, |s| s.t);
        let sc = score(&sim, &block(), &[]);
        println!("bad GPS for 30 s at the start, seed {seed}: \"{msg}\", moved {moved:.1} m before 20 s, set off at {off:.0} s, arrived {}, {:.2} m from the route at most", sc.arrived, sc.max);
        assert!(msg.starts_with("waiting for GPS"), "{msg}");
        assert!(moved < 0.5, "{moved}");
        assert!(sc.arrived && sc.max < 6.0, "{sc:?}");
    }
}

/// Without a gyroscope the heading comes from the steering and the GPS course only, and the
/// position's uncertainty grows fast without good fixes (under trees the course is poor
/// too): in a long bad stretch the route waits ("waiting for GPS: ±n m") and goes on by
/// itself after it. Not before the car is up to 10 m off the route, though: the steering's
/// trim turns the car while the estimate does not know it, and 6 m (68 %) is about two
/// sigma of it. From there the car turns back to the route (the watch for leaving the route
/// starts again once the position is known again) and arrives, at least three drives in four
/// (each of these four does; before, a turn that the camera's view allows no tighter than
/// about 10° paused three of them "getting no nearer"). With the gyroscope
/// (`phone_gnss_report`) such a stretch is driven through within 5 m.
#[test]
fn without_a_gyroscope_a_bad_stretch_is_waited_out() {
    let mut arrived = 0;
    for seed in 1..=4 {
        let setup = Setup { gyro: GyroModel { enabled: false, ..Default::default() }, gnss_bad: vec![(20.0, 70.0, 25.0)], ..phone_setup(seed) };
        let mut sim = Sim::new(setup);
        let mut saw = String::new();
        while sim.t() < 300.0 && !(sim.nav_mode() == mode::ARRIVED && sim.v.abs() < 0.01) {
            let t = sim.t();
            sim.run_until(t + 0.5);
            if sim.message().starts_with("waiting for GPS:") && saw.is_empty() {
                saw = format!("{} at {:.0} s", sim.message(), sim.t());
            }
        }
        let sc = score(&sim, &block(), &[(20.0, 70.0)]);
        println!("no gyroscope, 25 m errors 20-70 s, seed {seed}: {saw}; arrived {}, {:.2} m from the route at most; {}", sc.arrived, sc.max, sim.message());
        assert!(!saw.is_empty(), "seed {seed}");
        arrived += usize::from(sc.arrived);
        // Lost after all: it stops and says so.
        assert!(sc.arrived || sim.message().starts_with("paused:"), "{}", sim.message());
        assert!(sc.max < 12.0, "{sc:?}");
    }
    assert!(arrived >= 3, "{arrived}");
}
