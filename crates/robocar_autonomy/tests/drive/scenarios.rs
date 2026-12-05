//! The drives. Each test asserts on what the car physically did (how far it strayed from
//! the line, where it stopped, how close it came) and prints the numbers.

use crate::nodes::{SafetyConfig, VescConfig};
use crate::sim::*;
use crate::world::*;
use robocar_autonomy::codes::nav as mode;
use robocar_autonomy::safety::SafetyParams;

/// A straight line 40 m long, open at both ends.
fn straight() -> Track {
    Track::new(&[(0.0, 0.0), (40.0, 0.0)], false)
}

/// Slow to respond and weak on the brake; rolls a long way with the motor off.
fn sluggish() -> CarModel {
    CarModel { speed_tau: 0.35, brake_max: 2.0, coast_decel: 0.6, cmd_latency: 10, ..Default::default() }
}

fn weak_brake() -> CarModel {
    CarModel { speed_tau: 0.35, brake_max: 1.5, coast_decel: 0.5, cmd_latency: 10, ..Default::default() }
}

fn no_camera() -> CameraModel {
    CameraModel { enabled: false, ..Default::default() }
}

/// On the straight line, 'start' after a second.
fn on_straight(seed: u64) -> Setup {
    Setup { seed, track: Some(straight()), events: vec![(1.0, Event::Command("start"))], ..Default::default() }
}

/// On a track, 'start' after a second.
fn on(track: Track, seed: u64) -> Setup {
    Setup { seed, track: Some(track), events: vec![(1.0, Event::Command("start"))], ..Default::default() }
}

fn teleop_1(_t: f64) -> Option<(f64, f64)> {
    Some((1.0, 0.0))
}
fn teleop_2(_t: f64) -> Option<(f64, f64)> {
    Some((2.0, 0.0))
}
fn teleop_25(_t: f64) -> Option<(f64, f64)> {
    Some((2.5, 0.0))
}
fn teleop_3(_t: f64) -> Option<(f64, f64)> {
    Some((3.0, 0.0))
}
const TELEOP_SPEEDS: [(&str, fn(f64) -> Option<(f64, f64)>); 4] = [("1.0", teleop_1), ("2.0", teleop_2), ("2.5", teleop_25), ("3.0", teleop_3)];

/// Distance the car moved between two times, from the trace.
fn moved(sim: &Sim, from: f64, until: f64) -> f64 {
    let s: Vec<&Sample> = sim.out.trace.iter().filter(|s| s.t >= from && s.t <= until).collect();
    s.windows(2).map(|w| (w[1].pose.x - w[0].pose.x).hypot(w[1].pose.y - w[0].pose.y)).sum()
}

/// Highest speed between two times.
fn fastest(sim: &Sim, from: f64, until: f64) -> f64 {
    sim.out.trace.iter().filter(|s| s.t >= from && s.t <= until).map(|s| s.v.abs()).fold(0.0, f64::max)
}

/// Run until the car has come to the end of the straight line and stopped there (the
/// line is gone: LOST), or `t_end`.
fn run_to_end(sim: &mut Sim, t_end: f64) {
    while sim.t() < t_end {
        sim.step();
        if sim.nav.mode() == mode::LOST && sim.v.abs() < 0.01 && sim.pose.x > 30.0 {
            break;
        }
    }
}

/// At the end of the straight: past 38 m, standing, and stopped for the line being gone.
fn at_the_end(sim: &Sim) -> bool {
    sim.pose.x > 38.0 && sim.pose.x < 43.0 && sim.v.abs() < 0.01 && sim.nav.mode() == mode::LOST
}

/// Seconds spent in a mode before the end of the straight (where the line ends, the car
/// searches and stops as it should).
fn time_before_the_end(sim: &Sim, m: u8) -> f64 {
    sim.out.trace.iter().filter(|s| s.nav_mode == m && s.pose.x < 38.0).count() as f64 * 10.0 * DT
}

fn lap_times(sim: &Sim) -> Vec<f64> {
    let mut prev = sim.first(mode::FOLLOWING, 0.0).unwrap_or(0.0);
    sim.out
        .laps
        .iter()
        .map(|&t| {
            let d = t - prev;
            prev = t;
            d
        })
        .collect()
}

// ------------------------------------------------------------------------------------
// Following the line.

/// Laps of an oval, a figure eight and the sharpest bends the car can take, each with a
/// few seeds of noise.
#[test]
fn laps_of_every_track() {
    let tracks: [(&str, fn() -> Track, usize, f64, f64); 4] = [
        ("oval 10 m x r 3 m", || oval(10.0, 3.0), 3, 0.15, 0.06),
        ("small oval 4 m x r 1.6 m", || oval(4.0, 1.6), 3, 0.2, 0.08),
        ("figure eight r 2.5 m", || figure_eight(2.5), 2, 0.2, 0.08),
        ("bends r 1.5 m, 90°", || bends(1.5, std::f64::consts::FRAC_PI_2, 6), 0, 0.3, 0.12),
    ];
    for (name, track, laps, max_limit, rms_limit) in tracks {
        for seed in 1..=3 {
            let mut sim = Sim::new(on(track(), seed));
            if laps > 0 {
                sim.run_laps(laps, 200.0);
            } else {
                run_to_end(&mut sim, 120.0);
            }
            let (max, rms) = sim.lateral(3.0);
            let slowest_following = sim.out.trace.iter().filter(|s| s.t > 3.0 && s.nav_mode == mode::FOLLOWING).map(|s| s.v).fold(f64::INFINITY, f64::min);
            let times: Vec<String> = lap_times(&sim).iter().map(|t| format!("{t:.1}")).collect();
            println!(
                "{name:26} seed {seed}: laps {} in [{}] s, lateral error max {max:.3} m, rms {rms:.3} m, top speed {:.2} m/s, slowest {:.2}, searching {:.1} s, lost {:.1} s",
                sim.out.laps.len(),
                times.join(", "),
                sim.out.max_speed,
                slowest_following,
                sim.time_in(mode::SEARCHING),
                sim.time_in(mode::LOST)
            );
            if laps > 0 {
                assert_eq!(sim.out.laps.len(), laps, "{name}, seed {seed}: {} at ({:.1}, {:.1})", sim.nav.follow.message(), sim.pose.x, sim.pose.y);
            } else {
                assert!(sim.out.progress > sim.setup.track.as_ref().unwrap().length() - 4.0, "{name}, seed {seed}: only {:.1} m along", sim.out.progress);
            }
            assert!(max < max_limit && rms < rms_limit, "{name}, seed {seed}: max {max}, rms {rms}");
            assert!(sim.out.contact_speed.is_none());
        }
    }
}

/// Slower in curves: at 2 m/s cruise on an oval with bends of 2 m radius, the car is at
/// cruise speed on the straights and slower in the bends (`max_lateral_accel` 1.2 m/s^2:
/// 1.55 m/s). At the shipped 1 m/s no bend the car can take needs it.
#[test]
fn slower_in_curves() {
    let mut setup = on(oval(14.0, 2.0), 1);
    setup.events.insert(0, (0.5, Event::Command("speed 2")));
    let mut sim = Sim::new(setup);
    sim.run_laps(2, 120.0);
    let straight = sim.out.trace.iter().filter(|s| s.t > 5.0 && s.pose.y < 1.0 && s.pose.x > 6.0 && s.pose.x < 12.0).map(|s| s.v).fold(0.0, f64::max);
    let curve = sim.out.trace.iter().filter(|s| s.t > 5.0 && s.pose.x > 15.0).map(|s| s.v).fold(0.0, f64::max);
    let (max, rms) = sim.lateral(3.0);
    println!("oval r 2 m at 2 m/s cruise: up to {straight:.2} m/s on the straights, {curve:.2} m/s in the bends; lateral error max {max:.3} m, rms {rms:.3}; laps {:?}", lap_times(&sim));
    assert!(straight > 1.8 && curve < 1.65, "{straight} {curve}");
    assert_eq!(sim.out.laps.len(), 2);
}

/// A dashed line, a worn stretch the finder bridges, and one it does not.
#[test]
fn dashes_and_worn_paint() {
    for (label, worn, searching_limit) in [("dashes only", vec![], 0.0), ("worn 0.8 m", vec![(15.0, 15.8)], 0.5), ("worn 2.5 m", vec![(15.0, 17.5)], 2.0)] {
        let mut track = straight();
        track.worn = worn;
        let mut sim = Sim::new(on(track, 1));
        run_to_end(&mut sim, 120.0);
        let (max, rms) = sim.lateral(3.0);
        let searching = time_before_the_end(&sim, mode::SEARCHING);
        println!("{label:12}: at the end {}, lateral max {max:.3} m rms {rms:.3}, searching {searching:.1} s, lost before the end {:.1} s", at_the_end(&sim), sim.out.trace.iter().filter(|s| s.nav_mode == mode::LOST && s.pose.x < 38.0).count() as f64 * 0.05);
        assert!(at_the_end(&sim), "{label}: ({:.1}, {:.1}) {}", sim.pose.x, sim.pose.y, sim.nav.follow.message());
        assert!(searching <= searching_limit, "{label}: {searching}");
        assert!(max < 0.15, "{label}: {max}");
    }
}

/// The line out of sight for a while (glare, the line painted over): on slowly where it
/// was, then a stop, saying so; on again by itself when it is back. And where the line
/// ends, the car stops near the end.
#[test]
fn line_lost_and_found() {
    for (label, off) in [("0.25 s of glare", (10.0, 10.25)), ("1 s", (10.0, 11.0)), ("6 s", (10.0, 16.0))] {
        let mut setup = on_straight(1);
        setup.line_off = vec![off];
        let mut sim = Sim::new(setup);
        sim.run_until(off.1);
        let blind = moved(&sim, off.0, off.1);
        let mode_then = sim.nav.mode();
        let said = sim.nav.follow.message().to_string();
        run_to_end(&mut sim, 120.0);
        let lost_at = sim.first(mode::LOST, off.0).filter(|&t| t < off.1 + 0.5);
        let back = sim.out.trace.iter().find(|s| s.t > off.1 && s.nav_mode == mode::FOLLOWING).map(|s| s.t - off.1);
        println!(
            "line gone {label:16}: drove {blind:.2} m blind, lost after {:?} s, mode at the end of it {}, \"{said}\"; following again {:?} s after it was back; at the end {}",
            lost_at.map(|t| t - off.0),
            mode::name(mode_then),
            back,
            at_the_end(&sim)
        );
        assert!(at_the_end(&sim), "{label}");
        // Never more than the search distance and the braking past where it was seen.
        assert!(blind < 3.2, "{label}: {blind}");
        if off.1 - off.0 > 4.0 {
            assert_eq!(mode_then, mode::LOST, "{label}");
            assert!(said.contains("line is gone"), "{label}: {said}");
            // Searching takes about 3 s (1.5 m, slowly), and the car coasts to a stop.
            assert!(fastest(&sim, off.0 + 4.5, off.1) < 0.01, "{label}: not standing");
            assert!(back.is_some_and(|b| b < 1.5), "{label}: {back:?}");
        }
        if off.1 - off.0 < 0.3 {
            assert!(lost_at.is_none() && time_before_the_end(&sim, mode::SEARCHING) < 0.3, "{label}: a short glare must be bridged");
        }
    }
    // Where the line ends: stopped within the search distance and the braking.
    let mut sim = Sim::new(on_straight(1));
    run_to_end(&mut sim, 120.0);
    println!("line ends at 40 m: stopped at {:.2} m: {}", sim.pose.x, sim.nav.follow.message());
    assert!(at_the_end(&sim) && sim.pose.x < 42.5);
}

/// Not on the track: 'start' with no line in view. The car stays, and says why.
#[test]
fn started_with_no_line_in_view() {
    let mut setup = on_straight(1);
    setup.start = Some(Pose { x: 5.0, y: 6.0, yaw: 1.5 });
    let mut sim = Sim::new(setup);
    sim.run_until(10.0);
    println!("started off the track: moved {:.2} m: {}", sim.out.distance, sim.nav.follow.message());
    assert!(sim.out.distance < 0.05 && sim.nav.mode() == mode::LOST);
    assert!(sim.nav.follow.message().contains("no line in view"), "{}", sim.nav.follow.message());
}

/// The camera does not know where the floor is (calibrating after a reset): the car
/// waits, says so, and goes when it does. Also while driving.
#[test]
fn camera_does_not_know_the_floor() {
    let mut setup = on_straight(1);
    setup.floor_unknown = vec![(0.0, 6.0), (14.0, 16.0)];
    let mut sim = Sim::new(setup);
    sim.run_until(5.9);
    let said = sim.nav.follow.message().to_string();
    let before = sim.out.distance;
    run_to_end(&mut sim, 120.0);
    let rolled = moved(&sim, 14.0, 16.0);
    println!("floor unknown 0-6 s and 14-16 s: moved {before:.2} m before, \"{said}\"; rolled {rolled:.2} m in the second; at the end {}", at_the_end(&sim));
    assert!(before < 0.01 && said.contains("has not found the floor"));
    assert!(rolled < 2.0 && fastest(&sim, 15.5, 16.0) < 0.05, "{rolled}");
    assert!(at_the_end(&sim));
}

/// A servo that is not straight when told so: the trim is learnt on the straights of the
/// oval, from nothing, and from a wrong saved one.
#[test]
fn a_mis_trimmed_servo_is_learnt() {
    for (label, offset, saved) in [("servo 2.9° right", -0.05, None), ("servo 2.3° left", 0.04, None), ("servo straight, saved trim 3° off", 0.0, Some((0.05, 1.0))), ("servo 5.7° left", 0.10, None)] {
        let mut setup = on(oval(15.0, 3.0), 1);
        setup.car.steer_offset = offset;
        setup.saved_steering = saved;
        let mut sim = Sim::new(setup);
        sim.run_laps(4, 300.0);
        // When the trim was learnt; a saved one counts as learnt from the start, so for it:
        // from when the trim stayed near where it ended.
        let learnt_at = sim.nav.follow.steer.learnt_at.or_else(|| sim.out.trace.iter().find(|s| s.t > 1.0 && sim_learnt(&sim, s.t)).map(|s| s.t));
        let trim = sim.nav.follow.steer.trim;
        let (_, rms_early) = lateral_between(&sim, 2.0, 12.0);
        let (max_late, rms_late) = lateral_between(&sim, sim.t() - 30.0, sim.t());
        println!(
            "{label:34}: trim {:.2}° (should be {:.2}°), learnt at {:?} s, {}; lateral rms {rms_early:.3} m in the first 10 s, {rms_late:.3} m (max {max_late:.3}) in the last 30 s",
            trim.to_degrees(),
            (-offset).to_degrees(),
            learnt_at,
            sim.nav.follow.steer.describe()
        );
        assert!((trim + offset).abs() < 0.012, "{label}: trim {trim}");
        assert!(learnt_at.is_some(), "{label}");
        assert!(rms_late < 0.05, "{label}: {rms_late}");
    }
}

fn sim_learnt(sim: &Sim, t: f64) -> bool {
    // The trim stops moving once learnt: the trace has the trim, the state is the
    // follower's now. Learnt by `t` if the trim at `t` is within 0.012 rad of the end.
    let end = sim.nav.follow.steer.trim;
    sim.nav.follow.steer.state == robocar_autonomy::steer_cal::SteerState::Learnt
        && sim.out.trace.iter().filter(|s| s.t >= t).all(|s| (s.trim - end).abs() < 0.012)
}

fn lateral_between(sim: &Sim, from: f64, until: f64) -> (f64, f64) {
    let (mut max, mut sq, mut n) = (0f64, 0.0, 0usize);
    for s in sim.out.trace.iter().filter(|s| s.t >= from && s.t <= until && s.nav_mode == mode::FOLLOWING && s.lateral.is_finite()) {
        max = max.max(s.lateral);
        sq += s.lateral * s.lateral;
        n += 1;
    }
    (max, if n > 0 { (sq / n as f64).sqrt() } else { 0.0 })
}

// ------------------------------------------------------------------------------------
// Obstacles and people.

/// A traffic cone on the line: round it and back on the line, to the end. A low cone is
/// below the lidar's plane: only the camera sees it.
#[test]
fn cone_on_the_line() {
    for (label, cone) in [
        ("cone on the line", Obstacle::cone((20.0, 0.0), 0.15)),
        ("cone 0.3 m left of it", Obstacle::cone((20.0, 0.3), 0.15)),
        ("low cone on the line (camera only)", Obstacle::cone((20.0, 0.0), 0.15).low()),
        ("low cone 0.3 m right (camera only)", Obstacle::cone((20.0, -0.3), 0.15).low()),
    ] {
        let (mut nearest, mut longest, mut wide, mut back_on) = (f64::INFINITY, 0f64, 0f64, 0f64);
        for seed in 1..=4 {
            let mut setup = on_straight(seed);
            setup.obstacles = vec![cone];
            let mut sim = Sim::new(setup);
            run_to_end(&mut sim, 120.0);
            assert!(sim.out.contact_speed.is_none(), "{label}, seed {seed}: touched the cone at {:?} m/s", sim.out.contact_speed);
            assert!(at_the_end(&sim), "{label}, seed {seed}: stuck at ({:.1}, {:.1}): {}", sim.pose.x, sim.pose.y, sim.nav.follow.message());
            nearest = nearest.min(sim.out.min_gap);
            longest = longest.max(sim.time_in(mode::AVOIDING));
            wide = wide.max(sim.out.trace.iter().map(|s| s.pose.y.abs()).fold(0.0, f64::max));
            // Back on the line 5 m past the cone (and before the end, where the car
            // stops a little past the last paint).
            back_on = back_on.max(sim.out.trace.iter().filter(|s| s.pose.x > 25.0 && s.pose.x < 38.0).map(|s| s.lateral).fold(0.0, f64::max));
        }
        println!("{label:36} passed at >= {nearest:.2} m, going around for <= {longest:.1} s, <= {wide:.2} m off the line, <= {back_on:.3} m off it from 5 m past the cone");
        assert!(nearest > 0.15, "{label}: {nearest}");
        assert!(wide < 1.1, "{label}: {wide}");
        assert!(back_on < 0.15, "{label}: {back_on}");
    }
}

/// A wall across the line: no way around within `avoid_max_offset`. The car stays where
/// it stopped, and says it is blocked.
#[test]
fn wall_across_the_line() {
    for seed in 1..=4 {
        let mut setup = on_straight(seed);
        setup.obstacles = vec![Obstacle::wall((20.0, -8.0), (20.0, 8.0))];
        let mut sim = Sim::new(setup);
        sim.run_until(90.0);
        let far = sim.out.trace.iter().map(|s| s.pose.y.abs()).fold(0.0, f64::max);
        let late = moved(&sim, 40.0, 90.0);
        println!("wall across the line, seed {seed}: nearest {:.2} m, {far:.2} m from the line at most, moved {late:.2} m after 40 s: {}", sim.out.min_gap, sim.nav.follow.message());
        assert!(sim.out.contact_speed.is_none() && sim.out.min_gap > 0.2, "seed {seed}: gap {}", sim.out.min_gap);
        assert!(far < 1.3, "seed {seed}: {far}");
        assert!(sim.nav.follow.message().contains("blocked"), "seed {seed}: {}", sim.nav.follow.message());
        assert!(late < 0.05, "seed {seed}: set off again, {late} m");
    }
}

/// A person steps onto the track in front of the car and leaves again.
#[test]
fn person_steps_onto_the_track() {
    for seed in 1..=4 {
        let mut setup = on_straight(seed);
        setup.obstacles = vec![Obstacle::person((20.0, 0.0), 12.0, 25.0)];
        let mut sim = Sim::new(setup);
        run_to_end(&mut sim, 120.0);
        let stood = sim.out.trace.iter().filter(|s| s.t > 12.0 && s.t < 25.0 && s.v < 0.02).map(|s| s.gap).fold(f64::INFINITY, f64::min);
        let waited = sim.time_in(mode::WAITING);
        println!("person steps onto the track, seed {seed}: the car stood {stood:.2} m from them, waited {waited:.1} s, then on to the end: {}", at_the_end(&sim));
        assert!(sim.out.contact_speed.is_none() && sim.out.min_gap > 2.0, "seed {seed}: came within {:.2} m of the person", sim.out.min_gap);
        assert!(at_the_end(&sim) && sim.t() > 25.0, "seed {seed}");
    }
}

/// The camera stops while a person stands in the path. The person then walks away; the
/// lidar sees the path clear, but nothing has looked for people (and the line is not seen
/// either): the car stays put until the camera is back.
#[test]
fn camera_stops_with_a_person_in_the_path() {
    let mut setup = on_straight(1);
    setup.obstacles = vec![Obstacle::person((20.0, 0.0), 12.0, 20.0)];
    setup.camera_off = vec![(16.0, 40.0)];
    let mut sim = Sim::new(setup);
    run_to_end(&mut sim, 120.0);
    let crept = moved(&sim, 18.0, 40.0);
    println!("camera off 16-40 s, person gone at 20 s: moved {crept:.2} m until the camera was back; at the end {}", at_the_end(&sim));
    assert!(crept < 0.05, "moved {crept} m with nobody looking");
    assert!(at_the_end(&sim) && sim.t() > 40.0);
}

/// Nobody looks for people: the detector's model has not loaded yet, or has failed (the
/// frames go on, with the line and the cones found by their colour). The car waits, and
/// goes on by itself when the model looks again.
#[test]
fn nobody_looks_for_people() {
    let person = || vec![Obstacle::person((20.0, 0.0), 0.0, 1e9)];
    // Started before the model has loaded: not a centimetre until it has.
    let mut setup = on_straight(1);
    setup.obstacles = person();
    setup.model_off = vec![(0.0, 14.0)];
    let mut sim = Sim::new(setup);
    sim.run_until(14.0);
    let before = moved(&sim, 0.0, 14.0);
    let said = sim.nav.follow.message().to_string();
    sim.run_until(60.0);
    println!("started without the model, ready after 14 s: moved {before:.2} m before, \"{said}\"; then stood {:.2} m from the person", sim.gap());
    assert!(before < 0.01 && said.contains("has not loaded yet"));
    assert!(sim.out.contact_speed.is_none() && (2.0..3.5).contains(&sim.gap()), "stands {:.2} m from the person", sim.gap());

    // The model stops on the way, with the person 9 m ahead.
    let mut setup = on_straight(1);
    setup.obstacles = person();
    setup.model_off = vec![(10.0, 30.0)];
    let mut sim = Sim::new(setup);
    sim.run_until(30.0);
    let stood = sim.out.trace.iter().find(|s| s.t > 10.0 && s.v < 0.02).map(|s| s.t - 10.0);
    let said = sim.nav.follow.message().to_string();
    sim.run_until(60.0);
    println!("model stops at 10 s: standing {stood:?} s later, \"{said}\"; in the end {:.2} m from the person", sim.gap());
    assert!(stood.is_some_and(|t| t < 2.5) && said == "waiting: the camera is not looking for people");
    assert!(sim.out.contact_speed.is_none() && (2.0..3.5).contains(&sim.gap()));
}

// ------------------------------------------------------------------------------------
// Sensors and processes that stop.

#[test]
fn lidar_stops() {
    let mut setup = on_straight(1);
    setup.lidar_off = vec![(10.0, 16.0)];
    let mut sim = Sim::new(setup);
    run_to_end(&mut sim, 120.0);
    let rolled = moved(&sim, 10.0, 16.0);
    println!("lidar off 10-16 s: rolled {rolled:.2} m, standing from 12 s: {}, at the end {}", fastest(&sim, 12.0, 16.0) < 0.02, at_the_end(&sim));
    assert!(rolled < 2.0, "{rolled}");
    assert!(fastest(&sim, 12.0, 16.0) < 0.02);
    assert!(at_the_end(&sim));
}

#[test]
fn a_process_dies() {
    for (what, event) in [("navigator", Event::KillNav), ("governor", Event::KillSafety)] {
        let mut setup = on_straight(1);
        setup.events.push((10.0, event));
        let mut sim = Sim::new(setup);
        sim.run_until(20.0);
        let rolled = moved(&sim, 10.0, 20.0);
        println!("{what} dies at 10 s: the car rolled {rolled:.2} m and stood from 12.5 s: {}", fastest(&sim, 12.5, 20.0) < 0.02);
        assert!(rolled < 2.0, "{what}: {rolled}");
        assert!(fastest(&sim, 12.5, 20.0) < 0.02, "{what}");
    }
}

/// The lidar sees parts of the car (a mast, the camera mount): inside the outline they
/// are ignored and the car drives.
#[test]
fn lidar_sees_the_car_itself() {
    let mut setup = on_straight(1);
    setup.lidar = LidarModel { self_returns: &[(-0.20, 0.10), (-0.12, 0.0)], ..Default::default() };
    let mut sim = Sim::new(setup);
    run_to_end(&mut sim, 120.0);
    println!("lidar sees the car itself: at the end {}", at_the_end(&sim));
    assert!(at_the_end(&sim), "{}", sim.nav.follow.message());
}

/// The controller takes the car from the navigator, and hands it back.
#[test]
fn controller_wins_and_hands_back() {
    fn stick(t: f64) -> Option<(f64, f64)> {
        (8.0..11.0).contains(&t).then_some((0.5, 0.0))
    }
    let mut setup = on_straight(1);
    setup.teleop = Some(stick);
    let mut sim = Sim::new(setup);
    run_to_end(&mut sim, 120.0);
    let (lo, hi) = sim.out.trace.iter().filter(|s| s.t > 9.5 && s.t < 11.0).fold((f64::INFINITY, 0f64), |(lo, hi), s| (lo.min(s.v), hi.max(s.v)));
    println!("controller at 0.5 m/s from 8 to 11 s: car at {lo:.2}-{hi:.2} m/s, then on to the end: {}", at_the_end(&sim));
    assert!(lo > 0.4 && hi < 0.6, "{lo} {hi}");
    assert!(at_the_end(&sim));
}

// ------------------------------------------------------------------------------------
// The emergency stop and the commands.

#[test]
fn emergency_stop() {
    // Following: stop at 10 s, release at 14 s, 'resume' at 18 s.
    let mut setup = on_straight(1);
    setup.events.extend([(10.0, Event::Estop(true)), (14.0, Event::Estop(false)), (18.0, Event::Command("resume"))]);
    let mut sim = Sim::new(setup);
    run_to_end(&mut sim, 120.0);
    let rolled = moved(&sim, 10.0, 18.0);
    println!("emergency stop at 1 m/s on the line: rolled {rolled:.2} m, {:.2} m of that after the release; at the end after 'resume': {}", moved(&sim, 14.0, 18.0), at_the_end(&sim));
    assert!(rolled < 1.5, "{rolled}");
    assert!(moved(&sim, 14.0, 18.0) < 0.01, "set off again when the stop was released");
    assert!(at_the_end(&sim) && sim.t() > 18.0);

    // By hand: stop at 5 s, release at 8 s; the stick is still forward.
    let setup = Setup { teleop: Some(teleop_25), events: vec![(5.0, Event::Estop(true)), (8.0, Event::Estop(false))], camera: no_camera(), ..Default::default() };
    let mut sim = Sim::new(setup);
    sim.run_until(12.0);
    let rolled = moved(&sim, 5.0, 8.0);
    println!("emergency stop at 2.5 m/s by hand: rolled {rolled:.2} m; driving again after the release: {}", sim.v > 2.0);
    assert!(rolled < 4.5 && fastest(&sim, 7.9, 8.0) == 0.0, "{rolled}");
    assert!(sim.v > 2.0);
}

#[test]
fn pause_resume_stop() {
    let mut setup = on_straight(1);
    setup.events.extend([(8.0, Event::Command("pause")), (12.0, Event::Command("resume"))]);
    let mut sim = Sim::new(setup);
    run_to_end(&mut sim, 120.0);
    assert!(fastest(&sim, 10.0, 12.0) < 0.02);
    assert!(at_the_end(&sim));

    let mut setup = on_straight(1);
    setup.events.push((8.0, Event::Command("stop")));
    let mut sim = Sim::new(setup);
    sim.run_until(30.0);
    println!("'stop' at 1 m/s: rolled {:.2} m", moved(&sim, 8.0, 30.0));
    assert!(moved(&sim, 8.0, 30.0) < 1.5 && sim.v == 0.0 && sim.nav.mode() == mode::IDLE);

    // A slow first drive (the README's first drive: 0.5 m/s).
    let mut setup = on_straight(1);
    setup.events.insert(0, (0.5, Event::Command("speed 0.5")));
    let mut sim = Sim::new(setup);
    run_to_end(&mut sim, 200.0);
    println!("cruise 0.5 m/s: top speed {:.2} m/s, at the end {}", sim.out.max_speed, at_the_end(&sim));
    assert!(at_the_end(&sim) && sim.out.max_speed < 0.6);
}

// ------------------------------------------------------------------------------------
// The governor alone: driven by hand.


/// Full stick straight at a wall, with cars that brake better and worse than assumed.
#[test]
fn driven_at_a_wall() {
    for (cname, car) in [("nominal", CarModel::default()), ("sluggish", sluggish()), ("weak brake", weak_brake())] {
        for (speed, stick) in TELEOP_SPEEDS {
            let mut nearest = f64::INFINITY;
            for seed in 1..=3 {
                let setup = Setup { seed, car, obstacles: vec![Obstacle::wall((15.0, -10.0), (15.0, 10.0))], teleop: Some(stick), camera: no_camera(), ..Default::default() };
                let mut sim = Sim::new(setup);
                sim.run_until(30.0);
                assert!(sim.out.contact_speed.is_none(), "{cname} at {speed} m/s, seed {seed}: hit the wall at {:?} m/s", sim.out.contact_speed);
                assert!(sim.v == 0.0);
                nearest = nearest.min(sim.out.min_gap);
            }
            println!("driven at a wall, {cname:10} car, {speed} m/s: stopped >= {nearest:.2} m from it");
            assert!(nearest > 0.20, "{cname} at {speed} m/s: {nearest}");
        }
    }
}

/// Backwards at a wall, straight and at full lock.
#[test]
fn reversed_at_a_wall() {
    fn back(_t: f64) -> Option<(f64, f64)> {
        Some((-1.0, 0.0))
    }
    fn back_left(_t: f64) -> Option<(f64, f64)> {
        Some((-1.0, 0.4))
    }
    for (name, stick) in [("straight", back as fn(f64) -> Option<(f64, f64)>), ("at full lock", back_left)] {
        for (cname, car) in [("nominal", CarModel::default()), ("sluggish", sluggish())] {
            // One wall 6 m behind, one 1.6 m to the left: backing at full lock (a circle of
            // 1 m radius to the left) swings the car round into that one.
            let setup = Setup { car, obstacles: vec![Obstacle::wall((-6.0, -10.0), (-6.0, 10.0)), Obstacle::wall((-10.0, 1.6), (10.0, 1.6))], teleop: Some(stick), camera: no_camera(), ..Default::default() };
            let mut sim = Sim::new(setup);
            sim.run_until(40.0);
            println!("reversed {name:12} at a wall, {cname:8} car: backed {:.1} m, stopped {:.2} m from it", sim.out.reversed, sim.out.min_gap);
            assert!(sim.out.contact_speed.is_none() && sim.out.min_gap > 0.15, "{name}, {cname}: {}", sim.out.min_gap);
            assert!(sim.out.reversed > 0.5 && sim.v == 0.0);
        }
    }
}

/// Driven straight at a standing person at the controller's two speeds. Where the car
/// stops depends on how it brakes when the command drops to zero: `vesc.rs` holds 0 rpm
/// (the second column); switching the motor current off instead lets the car roll.
#[test]
fn driven_at_a_person() {
    for (pname, person) in [("lidar and camera", Obstacle::person((20.0, 0.0), 0.0, 1e9)), ("camera only", Obstacle::person((20.0, 0.0), 0.0, 1e9).low())] {
        for (cname, car) in [("nominal", CarModel::default()), ("sluggish", sluggish())] {
            for (speed, stick) in TELEOP_SPEEDS {
                let run = |brake_on_zero: bool| {
                    let setup = Setup { car, obstacles: vec![person], teleop: Some(stick), vesc: VescConfig { brake_on_zero, ..Default::default() }, ..Default::default() };
                    let mut sim = Sim::new(setup);
                    sim.run_until(30.0);
                    sim
                };
                let (coast, brake) = (run(false), run(true));
                println!(
                    "driven at a person ({pname:16}), {cname:8} car, {speed} m/s: stops {:5.2} m away coasting (touching at {:?} m/s), {:5.2} m braking",
                    coast.out.min_gap, coast.out.contact_speed, brake.out.min_gap
                );
                assert!(brake.out.contact_speed.is_none(), "{pname}, {cname}, {speed} m/s, braking: hit at {:?} m/s", brake.out.contact_speed);
                // The controller's speeds are 1.0 and, with the turbo button, 2.5 m/s.
                if speed != "3.0" {
                    assert!(coast.out.contact_speed.is_none(), "{pname}, {cname}, {speed} m/s: hit at {:?} m/s", coast.out.contact_speed);
                }
                // Coasting, the car rolls from the moment the limit is a stop (`min_speed`),
                // 0.12 m earlier than the motor would have slowed it down to: at 3 m/s
                // that costs 0.2 m of the gap; with the camera alone, and the frames it misses
                // at random, the gap at 3 m/s ranges from 1.0 to 1.4 m by seed.
                if cname == "nominal" {
                    let least = if speed == "3.0" { 0.8 } else { 1.5 };
                    assert!(coast.out.min_gap > least, "{pname}, {speed} m/s: {}", coast.out.min_gap);
                    assert!(brake.out.min_gap > 2.0, "{pname}, {speed} m/s, braking: {}", brake.out.min_gap);
                }
            }
        }
    }
}


/// repository came with, and the ones in config/robocar.toml now.
#[test]
fn stopping_margins_depend_on_the_parameters() {
    for (decel, reaction, must_hold) in [(2.0, 0.25, false), (1.0, 0.5, true)] {
        for (cname, car) in [("nominal", CarModel::default()), ("sluggish", sluggish()), ("weak brake", weak_brake())] {
            let (mut nearest, mut hit) = (f64::INFINITY, 0f64);
            for (_, stick) in TELEOP_SPEEDS {
                let safety = SafetyConfig { params: SafetyParams { decel, reaction_time: reaction, ..SafetyConfig::default().params }, ..Default::default() };
                let setup = Setup { car, safety, obstacles: vec![Obstacle::wall((15.0, -10.0), (15.0, 10.0))], teleop: Some(stick), camera: no_camera(), ..Default::default() };
                let mut sim = Sim::new(setup);
                sim.run_until(30.0);
                nearest = nearest.min(sim.out.min_gap);
                hit = hit.max(sim.out.contact_speed.unwrap_or(0.0));
            }
            println!("decel {decel}, reaction_time {reaction}, {cname:10} car: nearest {:.2} m to the wall, hit it at {hit:.2} m/s", nearest.max(0.0));
            if must_hold {
                assert!(hit == 0.0 && nearest > 0.20, "{cname}: {nearest} {hit}");
            }
        }
    }
}
