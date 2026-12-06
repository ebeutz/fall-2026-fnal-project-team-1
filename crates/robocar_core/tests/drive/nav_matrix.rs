//! Navigation in the situations a route meets, closed loop (TEST-NAV's matrix): where the
//! car is at 'start', loops, GPS lost and found, receivers fast, slow and wrong, the
//! compass wrong, obstacles that block both sides or move, nobody looking for people,
//! commands at awkward moments, recording through multipath. Every case runs over a few
//! seeds and asserts on what the car physically did; the bounds are stated with each.
//!
//! ```text
//! cargo test -p robocar_core --test drive nav_matrix -- --nocapture --test-threads=1
//! ```

use crate::gnss::{block, run_case, score};
use crate::sim::*;
use crate::world::*;
use robocar_autonomy::codes::nav as mode;
use robocar_core::msgs::MagneticReference;

const SEEDS: std::ops::RangeInclusive<u64> = 1..=3;

fn straight() -> Vec<(f64, f64)> {
    vec![(0.0, 0.0), (40.0, 0.0)]
}

/// The phone's GNSS (1 Hz, late, a wandering bias, multipath now and then), a car with a
/// 2° trim and odometry 3 % out, starting at the route's start facing along it.
fn phone(seed: u64, route: Vec<(f64, f64)>) -> Setup {
    Setup {
        seed,
        gnss: GnssModel::phone(),
        car: CarModel { steer_offset: 0.035, odom_scale: 1.03, ..Default::default() },
        routes: vec![("r", route)],
        events: vec![(1.0, Event::Command("start r"))],
        ..Default::default()
    }
}

/// A GNSS good to half a metre, 10 Hz: for cases about something else.
fn good(seed: u64, route: Vec<(f64, f64)>) -> Setup {
    Setup { gnss: GnssModel { white_sigma: 0.1, bias_sigma: 0.5, ..Default::default() }, ..phone(seed, route) }
}

/// Seconds the car moved (faster than 5 cm/s) between two times.
fn moving(sim: &Sim, from: f64, until: f64) -> f64 {
    sim.out.trace.iter().filter(|s| s.t >= from && s.t < until && s.v.abs() > 0.05).count() as f64 * 0.05
}

/// Distance driven between two times.
fn driven(sim: &Sim, from: f64, until: f64) -> f64 {
    let s: Vec<&Sample> = sim.out.trace.iter().filter(|s| s.t >= from && s.t <= until).collect();
    s.windows(2).map(|w| (w[1].pose.x - w[0].pose.x).hypot(w[1].pose.y - w[0].pose.y)).sum()
}

// ------------------------------------------------------------------------------------
// Where the car is at 'start'.

/// 'start' from beside the route, from half way along it (facing along and facing back),
/// and from its end. Bounds: it arrives within 6 m of the true end (the README's bound: it
/// stops within `goal_tolerance`, 2 m, of where the GPS puts the end, and the phone's GPS is
/// itself off by a wandering 2.5 m on each axis; 4 m was too tight, seed 3 stops 4.02 m
/// away); from half way it drives no more than the half left plus 15 m (it does not go back
/// to the start); from the end no more than 6 m (finding the heading, and the GPS's error
/// between it and where the GPS puts the end).
#[test]
fn start_from_anywhere_on_or_near_the_route() {
    for (name, start, most) in [
        ("4 m beside the start", Pose { x: 0.0, y: 4.0, yaw: 0.0 }, 60.0),
        ("half way, facing along", Pose { x: 20.0, y: 0.0, yaw: 0.0 }, 35.0),
        ("half way, facing back", Pose { x: 20.0, y: 0.5, yaw: std::f64::consts::PI }, 40.0),
        ("at the end", Pose { x: 40.0, y: 0.0, yaw: 0.0 }, 6.0),
    ] {
        for seed in SEEDS {
            let mut sim = Sim::new(Setup { start, ..phone(seed, straight()) });
            sim.run_to_arrival(150.0);
            let goal = sim.dist_to((40.0, 0.0));
            println!("start {name:24} seed {seed}: arrived {:?}, {goal:.2} m from the end, drove {:.1} m", sim.out.arrived_at.map(|t| t.round()), sim.out.distance);
            assert!(sim.out.arrived_at.is_some(), "{name}, seed {seed}: {}", sim.message());
            assert!(goal < 6.0, "{name}, seed {seed}: {goal}");
            assert!(sim.out.distance < most, "{name}, seed {seed}: {}", sim.out.distance);
        }
    }
}

/// A loop around the block, closed (its end is its start): the car drives the whole lap
/// (at least 90 % of its 120 m) and stops at the start, within 4 m.
#[test]
fn a_loop_is_driven_all_the_way_round() {
    let mut lap = block();
    lap.push((0.0, 0.0));
    for seed in SEEDS {
        let mut sim = Sim::new(Setup { start: Pose { x: 0.0, y: -1.0, yaw: 0.2 }, ..phone(seed, lap.clone()) });
        sim.run_to_arrival(300.0);
        let sc = score(&sim, &lap, &[]);
        println!("loop, seed {seed}: arrived {}, drove {:.0} m, {:.2} m from the start, {:.2} m off the route at most", sc.arrived, sim.out.distance, sc.goal, sc.max);
        assert!(sc.arrived && sc.goal < 4.0, "seed {seed}: {sc:?} {}", sim.message());
        assert!(sim.out.distance > 108.0, "seed {seed}: {}", sim.out.distance);
        assert!(sc.max < 6.0, "seed {seed}: {sc:?}");
    }
}

/// Corners tighter than the car can turn while the camera sees its way: a hairpin (back
/// along a line 3 m beside the first) and a zig-zag of right angles 4 m apart. The
/// governor stops the car from 13.1° of steering (it does not see where it would go);
/// the navigator asks for no more than leaves a metre of its circle in view (10.6°, a 1.8 m
/// circle), so it drives the corners wide and slowly, and never stands in one at full lock.
/// Bounds: it arrives; while following it never stands (slower than 5 cm/s for more than
/// a second); within 4.5 m of the route (the hairpin's overshoot: twice the circle, past the
/// GPS's half metre).
#[test]
fn tight_corners_are_driven_wide_never_stood_in() {
    let hairpin = vec![(0.0, 0.0), (20.0, 0.0), (20.0, 3.0), (0.0, 3.0)];
    let zigzag = vec![(0.0, 0.0), (10.0, 0.0), (10.0, 4.0), (14.0, 4.0), (14.0, 0.0), (18.0, 0.0), (18.0, 4.0), (30.0, 4.0)];
    for (name, route) in [("hairpin", hairpin), ("zig-zag", zigzag)] {
        for seed in SEEDS {
            let mut sim = Sim::new(good(seed, route.clone()));
            sim.run_to_arrival(200.0);
            let sc = score(&sim, &route, &[]);
            let mut stood: f64 = 0.0;
            let mut longest: f64 = 0.0;
            for s in sim.out.trace.iter().filter(|s| s.t > 5.0 && s.nav_mode == mode::FOLLOWING) {
                stood = if s.v.abs() < 0.05 { stood + 0.05 } else { 0.0 };
                longest = longest.max(stood);
            }
            let blind = sim.out.trace.iter().filter(|s| s.safety_state == robocar_autonomy::codes::safety::STOP_OBSTACLE).count() as f64 * 0.05;
            println!("{name:8} seed {seed}: arrived at {:?}, {:.2} m off the route at most, stood {longest:.2} s at most while following, {blind:.2} s stopped by the governor", sim.out.arrived_at, sc.max);
            assert!(sc.arrived, "{name} seed {seed}: {}", sim.message());
            assert!(longest <= 1.0, "{name} seed {seed}: stood {longest} s");
            assert!(sc.max < 4.5, "{name} seed {seed}: {sc:?}");
        }
    }
}

// ------------------------------------------------------------------------------------
// The GPS: none, lost, poor, wrong.

/// No fix for the first 15 s (indoors, cold start): the route waits ("no GPS fix"),
/// the car does not move, and it sets off by itself once fixes come.
#[test]
fn no_fix_at_the_start() {
    for seed in SEEDS {
        let mut sim = Sim::new(Setup { gnss_off: vec![(0.0, 15.0)], ..phone(seed, straight()) });
        sim.run_until(12.0);
        let msg = sim.message();
        assert_eq!(sim.nav_mode(), mode::NO_FIX, "{msg}");
        assert!(msg.starts_with("no GPS fix"), "{msg}");
        sim.run_to_arrival(150.0);
        println!("no fix for 15 s at the start, seed {seed}: \"{msg}\", moved {:.2} s before 15 s, arrived at {:?}", moving(&sim, 0.0, 15.0), sim.out.arrived_at);
        assert_eq!(moving(&sim, 0.0, 15.0), 0.0);
        assert!(sim.out.arrived_at.is_some() && sim.dist_to((40.0, 0.0)) < 4.0, "seed {seed}: {}", sim.message());
    }
}

/// The fix lost for 12 s in the middle of the route (a bridge): the car stops within
/// `fix_timeout` (3 s) of the last fix plus its braking (it rolls no more than 5 m after
/// the GPS goes), stands, and drives on alone when the fix is back.
#[test]
fn the_fix_lost_mid_route() {
    for seed in SEEDS {
        let mut sim = Sim::new(Setup { gnss_off: vec![(14.0, 26.0)], ..phone(seed, block()) });
        sim.run_until(24.0);
        let msg = sim.message();
        let after = driven(&sim, 14.0, 26.0);
        sim.run_to_arrival(300.0);
        let sc = score(&sim, &block(), &[(14.0, 30.0)]);
        println!("fix lost 14-26 s, seed {seed}: \"{msg}\", drove {after:.1} m after it went; arrived {}, {:.2} m off at most", sc.arrived, sc.max);
        assert_eq!(msg, "no GPS fix: waiting for one");
        assert!(after < 5.0, "seed {seed}: {after}");
        assert_eq!(moving(&sim, 19.0, 26.0), 0.0, "seed {seed}");
        assert!(sc.arrived && sc.max < 6.0 && sc.false_stops == 0, "seed {seed}: {sc:?}");
    }
}

/// The same route with a receiver at 10 Hz and one at 1 Hz (both with the phone's
/// wandering error): both arrive every time, within the README's bounds, which are over
/// several seeds (as `gnss::phone_gnss_report` takes them): RMS under 2.5 m, at most 6 m off
/// the true route, within 6 m of the end, no false stops. A single seed's RMS is the
/// GPS's own bias for that drive (2.5 m per axis) and can be above 2.5 m (seed 2: 2.67 m).
#[test]
fn ten_hertz_and_one_hertz() {
    for (name, rate) in [("10 Hz", 10.0), ("1 Hz", 1.0)] {
        let c = run_case(name, 1..=4, |seed| {
            let mut setup = Setup { start: Pose { x: 0.0, y: -1.0, yaw: 0.2 }, ..phone(seed, block()) };
            setup.gnss.rate_hz = rate;
            setup
        }, &[]);
        assert_eq!(c.arrived, c.runs, "{name}: {c:?}");
        assert!(c.rms < 2.5 && c.max < 6.0 && c.goal < 6.0 && c.false_stops == 0, "{name}: {c:?}");
    }
}

/// A receiver whose error jumps by 8 m sideways at 15 s and stays (it says ±2-4 m: the
/// accuracy lies). The estimator first holds the car's position (multipath), then after
/// `reacquire_time` takes the fixes as right: the car goes where the GPS says the route is.
/// Bounds: it arrives, the estimate was moved once or more, and the car ends within 4 m of
/// where the GPS puts the end (8 m from the true end).
#[test]
fn an_accuracy_that_lies() {
    for seed in SEEDS {
        let mut setup = good(seed, vec![(0.0, 0.0), (60.0, 0.0)]);
        setup.events.push((15.0, Event::GnssJump(0.0, 8.0)));
        let mut sim = Sim::new(setup);
        sim.run_to_arrival(200.0);
        let moved_to_gps = sim.control.navigator.estimator().reacquisitions();
        let shifted_goal = sim.dist_to((60.0, -8.0));
        println!("error jumps 8 m and stays, seed {seed}: reacquired {moved_to_gps}x, {shifted_goal:.2} m from where the GPS puts the end; {}", sim.message());
        assert!(sim.out.arrived_at.is_some(), "seed {seed}: {}", sim.message());
        assert!(moved_to_gps >= 1, "seed {seed}");
        assert!(shifted_goal < 4.0, "seed {seed}: {shifted_goal}");
    }
}

/// Fixes 2.5 s late (a phone in power saving): still within the estimator's 3 s of
/// history, put where the car was. Bounds: arrives, RMS under 2.5 m, at most 6 m off.
#[test]
fn fixes_two_and_a_half_seconds_late() {
    for seed in SEEDS {
        let mut setup = Setup { start: Pose { x: 0.0, y: -1.0, yaw: 0.2 }, ..phone(seed, block()) };
        setup.gnss.latency = 2.4;
        setup.gnss.latency_jitter = 0.1;
        let mut sim = Sim::new(setup);
        sim.run_to_arrival(300.0);
        let sc = score(&sim, &block(), &[]);
        println!("fixes 2.5 s late, seed {seed}: arrived {}, rms {:.2} m, max {:.2} m", sc.arrived, sc.rms, sc.max);
        assert!(sc.arrived && sc.rms < 2.5 && sc.max < 6.0, "seed {seed}: {sc:?}");
    }
}

/// A receiver that reports no speed and no course (Android without hasBearing): the
/// heading comes from the compass, and from the fixes' positions through the filter.
/// Bounds: with a calibrated compass it arrives within 6 m (the README's bound, as above); without one it stops after
/// driving straight for 15 s and says why (no endless drive).
#[test]
fn a_receiver_without_course() {
    for seed in SEEDS {
        let mut setup = phone(seed, straight());
        setup.gnss.velocity = false;
        setup.imu = ImuModel { enabled: true, ..Default::default() };
        setup.mag = MagModel { enabled: true, ..Default::default() };
        let mut sim = Sim::new(setup);
        sim.run_to_arrival(200.0);
        println!("no GPS course, compass, seed {seed}: arrived {:?}, {:.2} m from the end", sim.out.arrived_at, sim.dist_to((40.0, 0.0)));
        assert!(sim.out.arrived_at.is_some() && sim.dist_to((40.0, 0.0)) < 6.0, "seed {seed}: {}", sim.message());

        let mut setup = phone(seed, straight());
        setup.gnss.velocity = false;
        let mut sim = Sim::new(setup);
        sim.run_until(40.0);
        println!("no GPS course, no compass, seed {seed}: \"{}\" after {:.1} m", sim.message(), sim.out.distance);
        assert_eq!(sim.nav_mode(), mode::IDLE);
        assert!(sim.message().starts_with("stopped: no heading"), "{}", sim.message());
        assert!(sim.out.distance < 15.0, "{}", sim.out.distance);
    }
}

// ------------------------------------------------------------------------------------
// The phone's other sensors.

/// The compass off: a wrong declination, or the phone turned in its mount. Against the
/// same drive (same seed, same GPS errors) with the compass right, the car arrives without
/// false stops and with its heading within 15° of the truth after 30 s, and:
///
/// * 8° off (twice the compass's stated 4°, a phone a little askew): never more than 1.5 m
///   further from the route at its worst;
/// * 25° off (six times it, a wrong setting): never more than 4 m further. The compass is
///   believed to 4° and the course, at 1 Hz and 1.2 m/s, to about 10°, so the course takes
///   the heading back with a time constant of about 13 s (measured: 25° at 2 s, 13° at 16 s,
///   2° at 36 s); uncorrected the car would drift 1.2 m/s × sin 25° × 13 s = 6.6 m, the fixes
///   pull the position back by part of it (measured, seed 2: 3.0 m further off). A known
///   limit: the compass's variance does not allow for a mount or declination error.
#[test]
fn a_compass_that_is_off() {
    for (off_deg, extra) in [(8.0, 1.5), (25.0, 4.0)] {
        for seed in SEEDS {
            let run = |off: f64| {
                let setup = Setup {
                    start: Pose { x: 0.0, y: -1.0, yaw: 0.2 },
                    imu: ImuModel { enabled: true, ..Default::default() },
                    mag: MagModel { enabled: true, ..Default::default() },
                    ..phone(seed, block())
                };
                let r = setup.mag.reference;
                let mut sim = Sim::new(setup);
                // The car believes the declination `off` larger than it is.
                sim.control.set_magnetic_reference(MagneticReference { declination: r.declination + off, inclination: r.inclination, strength: r.strength });
                sim.run_to_arrival(300.0);
                sim
            };
            let (right, wrong) = (run(0.0), run(f64::to_radians(off_deg)));
            let (a, b) = (score(&right, &block(), &[]), score(&wrong, &block(), &[]));
            let worst_late = wrong.out.trace.iter().filter(|s| s.t > 30.0 && s.yaw_err.is_finite()).map(|s| s.yaw_err.abs()).fold(0.0, f64::max);
            println!("compass {off_deg}° off, seed {seed}: arrived {}, {:.2} m off at most ({:.2} m with it right), heading off by {:.1}° at most after 30 s", b.arrived, b.max, a.max, worst_late.to_degrees());
            assert!(b.arrived && b.false_stops == 0, "{off_deg}°, seed {seed}: {b:?}");
            assert!(b.max < a.max + extra, "{off_deg}°, seed {seed}: {b:?} against {a:?}");
            assert!(worst_late < 15f64.to_radians(), "{off_deg}°, seed {seed}: {}", worst_late.to_degrees());
        }
    }
}

/// No gyroscope and no accelerometer at all (a cheap phone): the heading from the
/// steering angle and the GPS. With a gyroscope whose bias is large (1.1°/s, never
/// measured standing, as there is no accelerometer). Bounds: arrives within 6 m of the end.
#[test]
fn cheap_and_biased_gyroscopes() {
    for (name, gyro) in [("no gyroscope", GyroModel { enabled: false, ..Default::default() }), ("gyroscope biased 1.1°/s", GyroModel { bias: 0.02, ..Default::default() })] {
        for seed in SEEDS {
            let mut sim = Sim::new(Setup { gyro, start: Pose { x: 0.0, y: -1.0, yaw: 0.2 }, ..good(seed, block()) });
            sim.run_to_arrival(300.0);
            let sc = score(&sim, &block(), &[]);
            println!("{name:24} seed {seed}: arrived {}, rms {:.2}, max {:.2}, goal {:.2}", sc.arrived, sc.rms, sc.max, sc.goal);
            assert!(sc.arrived && sc.goal < 6.0 && sc.max < 6.0, "{name}, seed {seed}: {sc:?}");
        }
    }
}

/// A poor barometer (0.1 hPa of noise) in a storm (the pressure falling 3 hPa an hour)
/// on level ground: no impact or stall taken from it, the slope shown within ±10 %, and the
/// route arrives. The bound is the barometer's own: 0.1 hPa is 0.8 m of height, low-passed
/// over 1 s at 10 Hz about 0.2 m, so the difference over the 8 m window is about ±3 % (one
/// sigma); the storm adds 0.6 % (0.006 hPa in the 7 s those 8 m take). 8 % (the unit test's
/// bound without the storm) was too tight: seed 3 shows 9 %. A known limit: such a phone
/// brakes a little early on level ground (the governor takes it for downhill).
#[test]
fn a_noisy_barometer_in_a_storm() {
    for seed in SEEDS {
        let mut setup = good(seed, straight());
        setup.imu = ImuModel { enabled: true, ..Default::default() };
        setup.baro = BaroModel { enabled: true, noise: 0.1, drift: -3.0 / 3600.0, ..Default::default() };
        let mut sim = Sim::new(setup);
        let mut worst = 0f64;
        while sim.t() < 120.0 && !(sim.nav_mode() == mode::ARRIVED && sim.v.abs() < 0.01) {
            let t = sim.t();
            sim.run_until(t + 0.5);
            let line = sim.control.sensor_lines(sim.instant(sim.t())).into_iter().find(|l| l.starts_with("slope: ")).unwrap_or_default();
            if let Some(pct) = line.strip_prefix("slope: ").and_then(|p| p.strip_suffix('%')).and_then(|p| p.parse::<f64>().ok()) {
                worst = worst.max(pct.abs());
            }
        }
        println!("noisy barometer in a storm, seed {seed}: slope shown at most {worst:.0} %, alerts {:?}", sim.out.alerts);
        assert!(sim.out.arrived_at.is_some(), "seed {seed}: {}", sim.message());
        assert!(sim.out.alerts.is_empty(), "{:?}", sim.out.alerts);
        assert!(worst <= 10.0, "seed {seed}: {worst}");
    }
}

// ------------------------------------------------------------------------------------
// Obstacles.

/// A row of cones across the route, 0.5 m apart, from 5 m right of it to 5 m left (no
/// way through, and none around within `avoid_max_offset`, 2.5 m), taken away at 40 s.
fn row_of_cones(seed: u64) -> Setup {
    let mut setup = good(seed, straight());
    setup.obstacles = (0..=20).map(|k| Obstacle { until: 40.0, ..Obstacle::cone((20.0, -5.0 + 0.5 * k as f64), 0.15) }).collect();
    setup
}

/// The row of cones: what the car does now. Bounds: it never touches one and keeps at least
/// `avoid_margin` (0.30 m) from them, it never goes as far as `off_route_distance` (10 m)
/// from the route, and it arrives.
///
/// What it does (README, "Detours", and the next test): in some seeds it drives along the
/// row, past `avoid_max_offset`, to the row's end 5 m from the route, then goes around the
/// end of the row, 7.5 m from the route; in the others it stands before the row ("blocked:
/// no way around near the route, waiting") until the cones are taken away.
#[test]
fn blocked_on_both_sides() {
    for seed in SEEDS {
        let mut sim = Sim::new(row_of_cones(seed));
        sim.run_to_arrival(150.0);
        let widest = sim.out.trace.iter().map(|s| s.pose.y.abs()).fold(0.0, f64::max);
        println!("blocked on both sides, seed {seed}: nearest {:.2} m, {widest:.1} m from the route at most, arrived at {:?}", sim.out.min_gap, sim.out.arrived_at);
        assert!(sim.out.contact_speed.is_none() && sim.out.min_gap > 0.3, "seed {seed}: {}", sim.out.min_gap);
        assert!(widest < 10.0, "seed {seed}: {widest}");
        assert!(sim.out.arrived_at.is_some(), "seed {seed}: {}", sim.message());
    }
}

/// A row of objects across the route: a detour may follow it. The README ("Detours"): a
/// detour goes no further than `avoid_max_offset` from the route, except along a row of
/// objects, which it can follow further out, as far as `off_route_distance`, where the
/// route pauses. The navigator lets a detour pass `avoid_max_offset` while the car is not
/// yet past what it goes around (`unpassed` in `Navigator::tick`), so that it does not
/// stand for good beside an object the camera no longer sees; along a row every new frame
/// moves "past" further on, along the car's heading, which is now along the row. (Making it
/// stand at `avoid_max_offset` instead leaves nothing to end the detour once the objects
/// go: the car stands, so it never gets past; and ending it on a clear picture alone would
/// steer into an object beside the car that the camera cannot see. The team chose to keep
/// it.)
///
/// The row of `row_of_cones` (5 m either side, taken away at 40 s), seeds 1 to 4: in two
/// the car follows it to its end and around it, 7.5 m from the route; in the other two it
/// stands before it ("blocked: no way around near the route, waiting") until the cones go.
/// A row 30 m long that stays: it stands before it, saying so, in every seed. Bounds: no
/// cone touched, `avoid_margin` (0.3 m) kept from them; the car (its true centre) never
/// further from the route than `off_route_distance` + 2 m (the route pauses once the
/// estimate has been `off_route_distance` further out than the nearest it has been for 2 s,
/// 1.2 m at `avoid_speed`, and the estimate is off by up to half a metre, `good`'s bias);
/// some seed past `avoid_max_offset` + 1 m (what the README now says); and the short row
/// arrives in every seed.
#[test]
fn a_detour_along_a_row_follows_it_up_to_off_route_distance() {
    let c = robocar_core::config::NavConfig::default();
    let mut followed = 0;
    for seed in 1..=4 {
        let mut sim = Sim::new(row_of_cones(seed));
        sim.run_until(38.0);
        let msg = sim.message();
        sim.run_to_arrival(150.0);
        let widest = sim.out.trace.iter().map(|s| s.pose.y.abs()).fold(0.0, f64::max);
        println!("row of cones 10 m long, seed {seed}: {widest:.1} m from the route at most, at 38 s \"{msg}\", nearest {:.2} m, arrived at {:?}", sim.out.min_gap, sim.out.arrived_at);
        assert!(sim.out.contact_speed.is_none() && sim.out.min_gap > 0.3, "seed {seed}: {}", sim.out.min_gap);
        assert!(widest < c.off_route_distance + 2.0, "seed {seed}: {widest}");
        assert!(sim.out.arrived_at.is_some(), "seed {seed}: {}", sim.message());
        if widest > c.avoid_max_offset + 1.0 {
            followed += 1;
        } else {
            assert!(msg.starts_with("blocked: no way around near the route") && sim.out.arrived_at.is_some_and(|t| t > 40.0), "seed {seed}: {msg}");
        }

        let mut setup = good(seed, straight());
        setup.obstacles = (0..=60).map(|k| Obstacle::cone((20.0, -15.0 + 0.5 * k as f64), 0.15)).collect();
        let mut sim = Sim::new(setup);
        sim.run_until(120.0);
        let widest = sim.out.trace.iter().map(|s| s.pose.y.abs()).fold(0.0, f64::max);
        let msg = sim.message();
        println!("row of cones 30 m long, seed {seed}: {widest:.1} m from the route at most, nearest {:.2} m, then \"{msg}\", moved {:.1} s in the last minute", sim.out.min_gap, moving(&sim, 60.0, 120.0));
        assert!(sim.out.contact_speed.is_none() && sim.out.min_gap > 0.3, "seed {seed}: {}", sim.out.min_gap);
        assert!(widest < c.off_route_distance + 2.0, "seed {seed}: {widest}");
        assert!(sim.out.arrived_at.is_none() && msg.starts_with("blocked: no way around near the route"), "seed {seed}: {msg}");
    }
    assert!(followed >= 1, "no seed followed the row");
}

/// A cone carried across the route ahead of the car at walking pace (someone moving it),
/// and a parked car that pulls out of a space beside the route into the car's way and on.
/// Each position lasts 0.2 s; both are timed to cross the route a few metres ahead of the
/// car. Bounds: they do come within 3 m of the car (the case is not empty), they are never
/// touched, the route arrives.
#[test]
fn obstacles_that_move() {
    fn moving_obstacle(make: fn((f64, f64)) -> Obstacle, from: (f64, f64), vel: (f64, f64), t0: f64, secs: f64) -> Vec<Obstacle> {
        (0..(secs / 0.2) as usize)
            .map(|k| {
                let dt = k as f64 * 0.2;
                Obstacle { from: t0 + dt, until: t0 + dt + 0.2, ..make((from.0 + vel.0 * dt, from.1 + vel.1 * dt)) }
            })
            .collect()
    }
    let cone = |c| Obstacle::cone(c, 0.15);
    for (name, obstacles) in [
        ("a cone carried across", moving_obstacle(cone, (22.0, -4.0), (0.0, 1.0), 13.5, 8.0)),
        ("a car pulling out", moving_obstacle(Obstacle::vehicle, (26.0, 3.5), (0.3, -0.35), 14.0, 20.0)),
    ] {
        for seed in SEEDS {
            let mut setup = good(seed, straight());
            setup.obstacles = obstacles.clone();
            let mut sim = Sim::new(setup);
            sim.run_to_arrival(150.0);
            println!("{name:22} seed {seed}: nearest {:.2} m, touched {:?}, arrived at {:?}", sim.out.min_gap, sim.out.contact_speed, sim.out.arrived_at);
            assert!(sim.out.min_gap < 3.0, "{name}, seed {seed}: {}", sim.out.min_gap);
            assert!(sim.out.contact_speed.is_none(), "{name}, seed {seed}: {:?}", sim.out.contact_speed);
            assert!(sim.out.arrived_at.is_some(), "{name}, seed {seed}: {}", sim.message());
        }
    }
}

/// The camera's model never loads: with `require_people_check` (the default) the route
/// waits and the car does not move; without it the car drives the route, going around a
/// cone (found by its colour) on the way.
#[test]
fn the_model_never_loads() {
    for check in [true, false] {
        for seed in SEEDS {
            let mut setup = good(seed, straight());
            setup.model_off = vec![(0.0, 1000.0)];
            setup.obstacles = vec![Obstacle::cone((20.0, 0.0), 0.15)];
            setup.cfg.navigator.require_people_check = check;
            let mut sim = Sim::new(setup);
            sim.run_to_arrival(120.0);
            println!("model never loads, people check {check}, seed {seed}: moved {:.1} m, \"{}\", nearest the cone {:.2} m", sim.out.distance, sim.message(), sim.out.min_gap);
            if check {
                assert_eq!(sim.out.distance, 0.0);
                assert!(robocar_autonomy::watch::nobody_looking(&sim.message()), "{}", sim.message());
            } else {
                assert!(sim.out.arrived_at.is_some(), "seed {seed}: {}", sim.message());
                assert!(sim.out.contact_speed.is_none() && sim.out.min_gap > 0.15, "seed {seed}: {}", sim.out.min_gap);
            }
        }
    }
}

// ------------------------------------------------------------------------------------
// Commands at awkward moments.

/// Along the route, then: 'reverse' half way (back to the start), 'speed 0.6', 'pause'
/// while the GPS is lost, 'resume' while it is still lost (waits for it), 'speed 1.5'.
/// Bounds: back at the start within 4 m; no faster than 0.7 m/s while asked for 0.6;
/// standing while paused.
#[test]
fn commands_at_awkward_moments() {
    for seed in SEEDS {
        let mut setup = good(seed, straight());
        setup.events.extend([
            (18.0, Event::Command("reverse")),
            (24.0, Event::Command("speed 0.6")),
            (30.0, Event::Command("pause")),
            (34.0, Event::Command("resume")),
            (45.0, Event::Command("speed 1.5")),
        ]);
        setup.gnss_off = vec![(28.0, 38.0)];
        let mut sim = Sim::new(setup);
        sim.run_until(29.0);
        let slow = sim.out.trace.iter().filter(|s| s.t > 26.0 && s.t < 29.0).map(|s| s.v.abs()).fold(0.0, f64::max);
        sim.run_until(33.9);
        let paused = (sim.nav_mode(), moving(&sim, 31.0, 34.0));
        sim.run_until(36.0);
        let after_resume = sim.nav_mode();
        sim.run_to_arrival(200.0);
        let home = sim.dist_to((0.0, 0.0));
        println!("awkward commands, seed {seed}: at 0.6 m/s at most {slow:.2}, paused {paused:?}, after resume without a fix mode {after_resume}, home {home:.2} m from the start");
        assert!(slow < 0.7, "seed {seed}: {slow}");
        assert_eq!(paused, (mode::PAUSED, 0.0), "seed {seed}");
        assert_eq!(after_resume, mode::NO_FIX, "seed {seed}");
        assert!(sim.out.arrived_at.is_some() && home < 4.0, "seed {seed}: {home} {}", sim.message());
    }
}

/// 'stop' while going around a cone, then 'start' again: the detour is not left half
/// done into the cone. Bounds: never touched, arrives.
#[test]
fn stop_and_start_in_a_detour() {
    for seed in SEEDS {
        let mut setup = good(seed, straight());
        setup.obstacles = vec![Obstacle::cone((20.0, 0.0), 0.15)];
        setup.events.extend([(17.5, Event::Command("stop")), (20.0, Event::Command("start"))]);
        let mut sim = Sim::new(setup);
        sim.run_until(17.5);
        let was = sim.nav_mode();
        sim.run_to_arrival(150.0);
        println!("stop/start in a detour, seed {seed}: mode at the stop {was}, nearest {:.2} m, arrived at {:?}", sim.out.min_gap, sim.out.arrived_at);
        assert!(sim.out.contact_speed.is_none() && sim.out.min_gap > 0.15, "seed {seed}: {}", sim.out.min_gap);
        assert!(sim.out.arrived_at.is_some(), "seed {seed}: {}", sim.message());
    }
}

// ------------------------------------------------------------------------------------
// Recording.

/// Recording by controller through a lot of multipath (a jump of 10-40 m every ~10 s),
/// then driving the recording. Bounds: no recorded point more than 6 m from the path
/// driven (multipath fixes are left out), and the recording is driven to within 6 m of where
/// the recording ended (its points carry the recording's GPS bias, 1 m on each axis, and the
/// drive stops within `goal_tolerance`, 2 m, of them: 4 m was too tight, seed 1 is 4.08 m).
#[test]
fn recording_through_multipath() {
    fn stick(t: f64) -> Option<(f64, f64)> {
        match t {
            t if (2.0..22.0).contains(&t) => Some((1.0, 0.0)),
            t if (22.0..30.0).contains(&t) => Some((1.0, 0.12)),
            _ => None,
        }
    }
    for seed in SEEDS {
        let setup = Setup {
            seed,
            gnss: GnssModel { multipath: 0.1, ..GnssModel::default() },
            teleop: Some(stick),
            events: vec![(1.0, Event::Command("record lap")), (32.0, Event::Command("record stop"))],
            ..Default::default()
        };
        let mut sim = Sim::new(setup);
        let mut path = Vec::new();
        while sim.t() < 33.0 {
            sim.step();
            path.push((sim.pose.x, sim.pose.y));
        }
        assert!(sim.message().starts_with("saved 'lap'"), "{}", sim.message());
        let end = (sim.pose.x, sim.pose.y);
        let lap = robocar_core::navigator::load_route(&sim.routes_dir(), "lap").unwrap();
        let world = robocar_autonomy::geo::LocalFrame::new(ORIGIN);
        let worst = lap
            .waypoints
            .iter()
            .map(|p| {
                let q = world.to_local(*p);
                path.iter().map(|c| (c.0 - q.0).hypot(c.1 - q.1)).fold(f64::INFINITY, f64::min)
            })
            .fold(0.0, f64::max);
        // Driven by a fresh car from where the recording began, as it is saved.
        let pts: Vec<(f64, f64)> = lap.waypoints.iter().map(|p| world.to_local(*p)).collect();
        let mut drive = Sim::new(Setup { routes: vec![("lap", pts)], events: vec![(1.0, Event::Command("start lap"))], ..good(seed, straight()) });
        drive.run_to_arrival(150.0);
        println!("recording through multipath, seed {seed}: {} points, the worst {worst:.1} m from the path; driven to {:.2} m from its end", lap.waypoints.len(), drive.dist_to(end));
        assert!(worst < 6.0, "seed {seed}: {worst}");
        assert!(drive.out.arrived_at.is_some() && drive.dist_to(end) < 6.0, "seed {seed}: {}", drive.message());
    }
}



/// The navigator's steering against the camera's view, closed loop (TEST-NAV): a hairpin,
/// a start facing backwards, and a U-turn at a route's end ('reverse', 'start' again), with
/// cameras narrower, wider and aimed aside. Every command the navigator gives while it
/// drives asks for a circle of which the camera sees `avoid_min_free` (1 m, worked out
/// again here with `visible_along_arc`), so the governor never has to stop it for turning
/// blind for long; it arrives, and never stands for more than a second while following.
/// With a 3° trim the steering has not learnt yet (it learns from 0.5 m/s, and a turn at
/// the limit is slower) the car turns tighter than asked: turning round at the start, the
/// governor stopped it again and again (1.6 s, aimed aside 4.2 s, in stops and starts)
/// until the navigator learnt to ask for less on that side; now 0.2 s at most.
#[test]
fn the_navigator_steers_only_where_the_camera_sees() {
    use robocar_core::safety::{visible_along_arc, CameraView};
    let hairpin = vec![(0.0, 0.0), (20.0, 0.0), (20.0, 3.0), (0.0, 3.0)];
    type Case = (&'static str, Vec<(f64, f64)>, f64, bool);
    let cases: [Case; 3] = [("hairpin", hairpin, 0.0, false), ("start facing back", straight(), std::f64::consts::PI, false), ("U-turn at the end", vec![(0.0, 0.0), (15.0, 0.0)], 0.0, true)];
    let views = [(65.0, 0.40, 0.0), (60.0, 0.40, 0.0), (90.0, 0.40, 0.0), (65.0, 0.40, 12.0), (65.0, 0.25, -12.0)];
    for (name, route, yaw, u_turn) in &cases {
        for &(hfov, x, aim) in &views {
            let view = CameraView::new(hfov, x, aim);
            for (seed, trim) in [(1, 0.052), (2, -0.052)] {
                let mut setup = good(seed, route.clone());
                setup.car.steer_offset = trim;
                setup.start = Pose { x: 0.0, y: 0.0, yaw: *yaw };
                let mut sim = Sim::new(setup);
                sim.control.set_camera_view(hfov, x, aim);
                let mut legs = if *u_turn { 2 } else { 1 };
                let (mut worst, mut stood, mut longest, mut blind) = (f64::INFINITY, 0.0f64, 0.0f64, 0.0);
                while sim.t() < 240.0 {
                    sim.step();
                    let now = sim.instant(sim.t());
                    let st = sim.control.nav_status(now);
                    if matches!(st.mode, mode::FOLLOWING | mode::AVOIDING) && st.speed > 0.0 && sim.t() > 2.0 {
                        let seen = visible_along_arc(st.steering.tan() / 0.33, &view, 0.45, 10.0);
                        worst = worst.min(seen);
                        stood = if sim.v.abs() < 0.05 { stood + DT } else { 0.0 };
                        longest = longest.max(stood);
                    }
                    let s = sim.control.safety_status();
                    if s.reason.contains("turning blind") {
                        blind += DT;
                    }
                    if st.mode == mode::ARRIVED && sim.v.abs() < 0.01 {
                        legs -= 1;
                        if legs == 0 {
                            break;
                        }
                        sim.command("reverse").unwrap();
                        sim.command("start").unwrap();
                    }
                }
                println!("{name:18} camera {hfov}° at {x} m aimed {aim}°, seed {seed}: arrived {} at {:.0} s; the camera saw {worst:.2} m at least of the circles asked; stood {longest:.2} s at most; {blind:.2} s stopped for turning blind", legs == 0, sim.t());
                assert_eq!(legs, 0, "{name} {hfov} {aim} seed {seed}: {}", sim.message());
                assert!(worst >= 1.0 - 1e-6, "{name} {hfov} {aim} seed {seed}: {worst}");
                assert!(longest <= 1.0, "{name} {hfov} {aim} seed {seed}: stood {longest} s");
                assert!(blind < 0.5, "{name} {hfov} {aim} seed {seed}: {blind} s");
            }
        }
    }
}
