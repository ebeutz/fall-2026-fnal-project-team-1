//! Randomised drives of the whole car with the simulator, each reproducible from its seed:
//! routes of every shape or the controller's sticks; obstacles that come and go (also
//! right in front of the car); GPS noise, outages, bad stretches and jumps; the
//! gyroscope, the compass or the barometer missing; a person in front of the phone;
//! emergency-stop taps, releases, B, the app to the background; valid but extreme
//! settings. The rig's `Watch` checks the rules at every step; at the end a route has
//! arrived or says why it has not.
//!
//! ```text
//! cargo test --release -p robocar_sim --test car fuzz -- --nocapture            # 256 runs
//! cargo test --release -p robocar_sim --test car fuzz_long -- --ignored         # 2000 runs
//! FUZZ_SEED=123 cargo test --release -p robocar_sim --test car fuzz_seed -- --nocapture
//! ```

use crate::rig::*;
use crate::scenarios::shapes;
use robocar_autonomy::codes::nav as nav_mode;
use robocar_core::config::Config;
use robocar_sim::rng::Rng;
use robocar_sim::world::{Kind, Obstacle};
use robocar_sim::SimConfig;

#[derive(Clone, Debug)]
pub enum Ev {
    Stick(Option<(f32, f32)>),
    Turbo(bool),
    Tap,
    Release,
    PressB,
    Pause(bool),
    Person(Option<f32>),
    Camera(bool),
    GnssOff(bool),
    GnssBad(f64),
    GnssJump(f64, f64),
    /// An obstacle this far ahead of the car, this far to its left, for this long.
    Ahead(Kind, f64, f64, f64),
    Command(&'static str),
}

#[derive(Clone, Debug)]
pub struct Scenario {
    pub seed: u64,
    pub core: Config,
    pub sim: SimConfig,
    pub route: Option<(&'static str, Vec<(f64, f64)>)>,
    pub obstacles: Vec<Obstacle>,
    pub events: Vec<(f64, Ev)>,
    pub no_imu: bool,
    pub no_gyro: bool,
    pub no_mag: bool,
    pub no_baro: bool,
    pub secs: f64,
}

fn pick<'a, T>(r: &mut Rng, v: &'a [T]) -> &'a T {
    &v[(r.uniform() * v.len() as f64) as usize % v.len()]
}

fn between(r: &mut Rng, a: f64, b: f64) -> f64 {
    a + (b - a) * r.uniform()
}

fn chance(r: &mut Rng, p: f64) -> bool {
    r.uniform() < p
}

/// The scenario of `seed`, `secs` of driving.
pub fn scenario(seed: u64, secs: f64) -> Scenario {
    let r = &mut Rng::new(seed ^ 0x5EED);
    let mut core = Config::default();
    // Valid settings, some at their extremes.
    let extreme = chance(r, 0.4);
    if extreme {
        let s = &mut core.safety;
        s.max_speed = between(r, 0.5, 3.0);
        s.decel = between(r, 0.5, 3.0);
        s.reaction_time = between(r, 0.2, 1.0);
        s.stop_distance = between(r, 0.2, 1.0);
        s.person_stop_distance = between(r, 1.5, 5.0);
        s.blind_turns = chance(r, 0.15);
        s.free_growth_rate = *pick(r, &[0.5, 2.0, 5.0]);
        core.teleop.max_speed = between(r, 0.3, 2.0);
        core.teleop.turbo_speed = between(r, core.teleop.max_speed, 3.0);
        core.navigator.cruise_speed = between(r, 0.5, 2.0);
        core.navigator.goal_tolerance = between(r, 1.0, 3.0);
        core.vesc.gyro_steering = chance(r, 0.7);
        core.teleop.heading_hold = chance(r, 0.7);
    }
    let sim = SimConfig {
        gps_noise: *pick(r, &[0.0, 0.5, 1.0, 3.0, 5.0]),
        speed_lag: if extreme { between(r, 0.05, 0.5) } else { 0.2 },
        max_accel: if extreme { between(r, 0.5, 10.0) } else { 3.0 },
        wheelbase: if extreme { between(r, 0.25, 0.45) } else { 0.33 },
        real_camera: chance(r, 0.7),
        ..at_start()
    };
    let route = chance(r, 0.5).then(|| {
        let all = shapes();
        let (n, p) = pick(r, &all).clone();
        (n, p)
    });
    let mut events = Vec::new();
    let mut obstacles = Vec::new();
    let kinds = [Kind::Cone, Kind::Person, Kind::Vehicle, Kind::Cone, Kind::Post];
    let radius = |k: Kind| match k {
        Kind::Cone => 0.15,
        Kind::Person => 0.25,
        Kind::Vehicle => 0.9,
        Kind::Post => 0.1,
    };
    match &route {
        Some((_, pts)) => {
            // On the route or beside it, there from the start or coming and going.
            for _ in 0..(r.uniform() * 4.0) as usize {
                let i = 1 + (r.uniform() * (pts.len() - 1) as f64) as usize % (pts.len() - 1);
                let (a, b) = (pts[i - 1], pts[i]);
                let f = r.uniform();
                let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                let len = dx.hypot(dy).max(1e-9);
                let side = between(r, -1.5, 1.5);
                let c = (a.0 + f * dx - dy / len * side, a.1 + f * dy + dx / len * side);
                if c.0.hypot(c.1) < 4.0 {
                    continue;
                }
                let kind = *pick(r, &kinds);
                let from = if chance(r, 0.6) { f64::NEG_INFINITY } else { between(r, 5.0, secs) };
                let until = if chance(r, 0.6) { f64::INFINITY } else { from.max(0.0) + between(r, 2.0, 20.0) };
                obstacles.push(Obstacle { c, r: radius(kind), kind, from, until });
            }
            events.push((0.0, Ev::Command("start")));
        }
        None => {
            // The sticks, changed every few seconds.
            let mut t = 0.0;
            while t < secs {
                let s = if chance(r, 0.15) {
                    None
                } else {
                    let y = if chance(r, 0.15) { between(r, -1.0, 0.0) } else { between(r, 0.0, 1.0) };
                    let x = if chance(r, 0.4) { 0.0 } else { between(r, -1.0, 1.0) };
                    Some((y as f32, x as f32))
                };
                events.push((t, Ev::Stick(s)));
                if chance(r, 0.2) {
                    events.push((t, Ev::Turbo(chance(r, 0.5))));
                }
                t += between(r, 1.0, 6.0);
            }
            for _ in 0..(r.uniform() * 4.0) as usize {
                let kind = *pick(r, &kinds);
                let c = (between(r, 2.0, 25.0), between(r, -8.0, 8.0));
                obstacles.push(Obstacle { c, r: radius(kind), kind, from: f64::NEG_INFINITY, until: f64::INFINITY });
            }
        }
    }
    // Things that happen.
    let n = (r.uniform() * 8.0) as usize;
    for _ in 0..n {
        let t = between(r, 0.5, secs);
        let e = match (r.uniform() * 12.0) as usize {
            0 => Ev::Tap,
            1 => Ev::Release,
            2 => Ev::PressB,
            3 => Ev::Pause(true),
            4 => Ev::Person(Some(between(r, 0.5, 8.0) as f32)),
            5 => Ev::Camera(false),
            6 => Ev::GnssOff(true),
            7 => Ev::GnssBad(between(r, 2.0, 15.0)),
            8 => Ev::GnssJump(between(r, -20.0, 20.0), between(r, -20.0, 20.0)),
            9 => Ev::Ahead(*pick(r, &kinds[..3]), between(r, 0.0, 10.0), between(r, -1.0, 1.0), between(r, 2.0, 15.0)),
            10 => Ev::Command(pick(r, &["pause", "resume", "stop", "start", "speed 0.8", "reverse"])),
            _ => Ev::Release,
        };
        // Most things end again.
        let end = t + between(r, 1.0, 12.0);
        match &e {
            Ev::Person(_) => events.push((end, Ev::Person(None))),
            Ev::Camera(false) => events.push((end, Ev::Camera(true))),
            Ev::GnssOff(true) => events.push((end, Ev::GnssOff(false))),
            Ev::GnssBad(_) => events.push((end, Ev::GnssBad(0.0))),
            Ev::Tap | Ev::PressB | Ev::Pause(true) => {
                // Released, and mostly the route resumed (it waits for that after a stop).
                let at = end.max(t + 3.1);
                events.push((at, if matches!(e, Ev::Pause(_)) { Ev::Pause(false) } else { Ev::Release }));
                if chance(r, 0.7) {
                    events.push((at + 0.5, Ev::Release));
                    events.push((at + 0.6, Ev::Command("resume")));
                }
            }
            _ => {}
        }
        events.push((t, e));
    }
    events.sort_by(|a, b| a.0.total_cmp(&b.0));
    let no_imu = chance(r, 0.2);
    let no_gyro = chance(r, 0.2);
    let no_mag = chance(r, 0.2);
    let no_baro = chance(r, 0.2);
    // A route gets the time to arrive after the last thing happened.
    let secs = if route.is_some() { 2.0 * secs } else { secs };
    Scenario { seed, core, sim, route, obstacles, events, no_imu, no_gyro, no_mag, no_baro, secs }
}

/// What a run came to.
#[derive(Debug)]
pub struct Result {
    pub violations: Vec<String>,
    pub contacts: usize,
    pub arrived: Option<bool>,
    pub max_v: f64,
    pub worst_estop: f64,
    /// A route that did not arrive: what the car said at the end.
    pub ended: Option<String>,
}

/// Drive scenario `s`.
pub fn run(s: &Scenario) -> Result {
    let routes = s.route.iter().map(|(n, p)| (n.to_string(), p.clone())).collect();
    // FUZZ_TRACE: print what the car did, every 0.1 s (with `fuzz_seed`).
    let trace = std::env::var_os("FUZZ_TRACE").is_some();
    let mut r = Rig::new(Opts { core: s.core.clone(), sim: s.sim.clone(), routes, trace_every: if trace { 10 } else { 0 }, ..Opts::default() });
    r.sim_on(s.route.as_ref().map(|(n, _)| *n)).unwrap();
    let ok = r.engine(|e| {
        e.imu.enabled = !s.no_imu;
        e.gyro.enabled = !s.no_gyro;
        e.mag.enabled = !s.no_mag;
        e.baro.enabled = !s.no_baro;
        for o in &s.obstacles {
            e.place(*o);
        }
    });
    assert!(ok.is_some());
    r.run(3.05);
    assert!(r.release(), "seed {}: released 3 s after turning the simulator on", s.seed);
    let t0 = r.t();
    let mut started = false;
    for (at, ev) in &s.events {
        let until = t0 + at;
        if until > r.t() {
            r.run(until - r.t());
        }
        if !r.sim.active() {
            break;
        }
        match ev {
            Ev::Stick(st) => r.stick(*st),
            Ev::Turbo(on) => r.turbo(*on),
            Ev::Tap => r.estop_tap(),
            Ev::Release => {
                r.release();
            }
            Ev::PressB => r.press_b(),
            Ev::Pause(p) => r.pause_app(*p),
            Ev::Person(d) => r.input(|i| i.person = *d),
            Ev::Camera(on) => r.input(|i| i.camera = *on),
            Ev::GnssOff(off) => {
                r.engine(|e| e.gnss_off = *off);
            }
            Ev::GnssBad(sigma) => {
                r.engine(|e| e.gnss_bad = *sigma);
            }
            Ev::GnssJump(dx, dy) => {
                r.engine(|e| e.gnss_jump(*dx, *dy));
            }
            Ev::Ahead(kind, ahead, left, secs) => {
                r.engine(|e| {
                    let p = e.physics().pose;
                    let rad = match kind {
                        Kind::Cone => 0.15,
                        Kind::Person => 0.25,
                        _ => 0.9,
                    };
                    let d = 0.45 + ahead + rad;
                    let c = (p.x + d * p.yaw.cos() - left * p.yaw.sin(), p.y + d * p.yaw.sin() + left * p.yaw.cos());
                    let now = e.t();
                    e.place(Obstacle { c, r: rad, kind: *kind, from: now, until: now + secs });
                });
            }
            Ev::Command(c) => {
                if let Some((name, _)) = &s.route {
                    match *c {
                        "start" => {
                            r.command(&format!("start {name}"));
                            started = true;
                        }
                        "stop" => {
                            r.command("stop");
                            started = false;
                        }
                        other => r.command(other),
                    }
                }
            }
        }
    }
    let end = t0 + s.secs;
    if end > r.t() {
        r.run(end - r.t());
    }
    // A route: arrived, or stopped and saying why; never driving on silently.
    let arrived = s.route.as_ref().filter(|_| started).map(|_| r.snap.mode == nav_mode::ARRIVED);
    if arrived == Some(false) {
        let moving = r.speed().abs() > 0.05;
        let said = !r.snap.message.is_empty() || r.snap.estop || !r.snap.safety_reason.is_empty();
        if !moving && !said {
            let t = r.t();
            r.watch.violations.push(format!("t={t:.2}: the route stands, mode {}, saying nothing", r.snap.mode));
        }
    }
    for p in r.clock.panics() {
        r.watch.violations.push(format!("a thread of the car panicked: {p}"));
    }
    for x in &r.trace {
        println!("t={:6.2} ({:6.2}, {:6.2}) {:4.0}° v={:5.2} sp={:?} servo={:.2} gap={:5.2} mode={} safety={} {}", x.t, x.x, x.y, x.yaw.to_degrees(), x.v, x.setpoint, x.servo, x.gap.min(99.0), x.mode, x.safety, x.source);
    }
    let ended = (arrived == Some(false)).then(|| format!("mode {} {:?} {:?} estop {}", r.snap.mode, r.snap.message, r.snap.safety_reason, r.snap.estop));
    Result { violations: r.watch.violations.clone(), contacts: r.watch.contacts.len(), arrived, max_v: r.watch.max_v, worst_estop: r.watch.worst_estop, ended }
}

/// Run seeds `from..to`, `secs` each; fail with every seed that broke a rule.
pub fn fuzz(from: u64, to: u64, secs: f64) {
    let mut bad = Vec::new();
    let (mut contacts, mut arrived, mut routes) = (0, 0, 0);
    let (mut worst_estop, mut max_v) = (0f64, 0f64);
    for seed in from..to {
        let s = scenario(seed, secs);
        let res = std::panic::catch_unwind(|| run(&s));
        match res {
            Ok(res) => {
                contacts += res.contacts;
                worst_estop = worst_estop.max(res.worst_estop);
                max_v = max_v.max(res.max_v);
                if let Some(e) = &res.ended {
                    if std::env::var_os("FUZZ_VERBOSE").is_some() {
                        println!("seed {seed} did not arrive: {e}");
                    }
                }
                if let Some(a) = res.arrived {
                    routes += 1;
                    arrived += usize::from(a);
                }
                if !res.violations.is_empty() {
                    bad.push(format!("seed {seed}: {:?}", &res.violations[..res.violations.len().min(3)]));
                }
            }
            Err(p) => bad.push(format!("seed {seed}: panicked: {:?}", p.downcast_ref::<String>().cloned().or(p.downcast_ref::<&str>().map(|s| s.to_string())))),
        }
    }
    println!("fuzz {from}..{to} ({secs} s each): {} broke a rule; {contacts} contacts excused (inside the stopping distance, backing, posts); {arrived}/{routes} routes arrived; E-STOP to zero within {worst_estop:.2} s; fastest {max_v:.2} m/s", bad.len());
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

// 256 runs of 30 s, in shards the test harness runs side by side.
#[test]
fn fuzz_0() {
    fuzz(0, 64, 30.0);
}
#[test]
fn fuzz_1() {
    fuzz(64, 128, 30.0);
}
#[test]
fn fuzz_2() {
    fuzz(128, 192, 30.0);
}
#[test]
fn fuzz_3() {
    fuzz(192, 256, 30.0);
}

/// The same with more and longer runs.
#[test]
#[ignore]
fn fuzz_long() {
    let n: u64 = std::env::var("FUZZ_RUNS").ok().and_then(|v| v.parse().ok()).unwrap_or(2000);
    // Side by side, a run on each thread's own clock.
    let k = std::thread::available_parallelism().map_or(4, |n| n.get()).clamp(1, 8) as u64;
    let shards: Vec<_> = (0..k).map(|i| std::thread::spawn(move || fuzz(10_000 + n * i / k, 10_000 + n * (i + 1) / k, 60.0))).collect();
    let failed = shards.into_iter().map(|s| s.join()).filter(|r| r.is_err()).count();
    assert_eq!(failed, 0, "shards that found broken rules (above)");
}

/// One seed, from FUZZ_SEED (and FUZZ_SECS), printed in full.
#[test]
fn fuzz_seed() {
    let Some(seed) = std::env::var("FUZZ_SEED").ok().and_then(|v| v.parse().ok()) else { return };
    let secs = std::env::var("FUZZ_SECS").ok().and_then(|v| v.parse().ok()).unwrap_or(30.0);
    let s = scenario(seed, secs);
    println!("{s:#?}");
    let res = run(&s);
    println!("{res:#?}");
    assert!(res.violations.is_empty());
}
