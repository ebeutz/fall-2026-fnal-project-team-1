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
    pub time: f64,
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
        time: sim.out.arrived_at.unwrap_or(f64::NAN),
    }
}

/// Runs `seeds` drives of the block and prints one line: arrivals, RMS and largest
/// distance from the true route, false stops.
pub fn run_case(name: &str, seeds: std::ops::RangeInclusive<u64>, make: impl Fn(u64) -> Setup, excused: &[(f64, f64)]) -> Vec<Score> {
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
    scores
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

/// The phone's GNSS in the open, with bad reception, and with a lot of multipath.
#[test]
fn phone_gnss_report() {
    run_case("phone GNSS, open sky", 1..=8, phone_setup, &[]);
    let bad = [(25.0, 45.0)];
    run_case("bad reception 25-45 s (20 m), off 55-61 s", 1..=8, |seed| Setup { gnss_bad: vec![(25.0, 45.0, 20.0)], gnss_off: vec![(55.0, 61.0)], ..phone_setup(seed) }, &[(25.0, 45.0), (55.0, 61.0)]);
    let _ = bad;
    run_case("multipath every ~12 s", 1..=8, |seed| Setup { gnss: GnssModel { multipath: 0.08, ..GnssModel::phone() }, ..phone_setup(seed) }, &[]);
    let _ = mode::ARRIVED;
}

#[test]
fn debug_phone() {
    for seed in 1..=8 {
        let mut sim = Sim::new(phone_setup(seed));
        sim.run_to_arrival(400.0);
        println!("seed {seed}: {:?} {} at ({:.1},{:.1})", sim.out.arrived_at, sim.message(), sim.pose.x, sim.pose.y);
    }
}
