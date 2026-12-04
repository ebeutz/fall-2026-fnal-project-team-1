//! The drives. Each test asserts on what the car physically did (where it stopped, how
//! close it came, how far it strayed) and prints the numbers.

use crate::nodes::{SafetyConfig, VescConfig};
use crate::sim::*;
use crate::world::*;
use robocar_autonomy::codes::nav as mode;
use robocar_autonomy::safety::SafetyParams;
use std::f64::consts::PI;

fn straight() -> Vec<(f64, f64)> {
    vec![(0.0, 0.0), (40.0, 0.0)]
}

fn l_shape() -> Vec<(f64, f64)> {
    vec![(0.0, 0.0), (25.0, 0.0), (25.0, 25.0)]
}

/// A quarter circle of radius 15 m between two straights, waypoints every 2 m.
fn curved() -> Vec<(f64, f64)> {
    let mut p = vec![(0.0, 0.0), (10.0, 0.0)];
    for k in 1..=12 {
        let a = k as f64 / 12.0 * std::f64::consts::FRAC_PI_2;
        p.push((10.0 + 15.0 * a.sin(), 15.0 - 15.0 * a.cos()));
    }
    p.push((25.0, 25.0));
    p
}

/// A closed loop: a circle of radius 10 m, start = end.
fn closed_loop() -> Vec<(f64, f64)> {
    (0..=32)
        .map(|k| {
            let a = k as f64 / 32.0 * std::f64::consts::TAU;
            (10.0 * a.sin(), 10.0 - 10.0 * a.cos())
        })
        .collect()
}

/// A car as it may well turn out: 2 degrees of steering trim, odometry 3 % out.
fn untrimmed() -> CarModel {
    CarModel { steer_offset: 0.035, odom_scale: 1.03, ..Default::default() }
}

/// Slow to respond and weak on the brake; rolls a long way with the motor off.
fn sluggish() -> CarModel {
    CarModel { speed_tau: 0.35, brake_max: 2.0, coast_decel: 0.6, cmd_latency: 10, ..Default::default() }
}

fn weak_brake() -> CarModel {
    CarModel { speed_tau: 0.35, brake_max: 1.5, coast_decel: 0.5, cmd_latency: 10, ..Default::default() }
}

fn good_gps() -> GnssModel {
    GnssModel { white_sigma: 0.1, bias_sigma: 0.5, ..Default::default() }
}

fn no_camera() -> CameraModel {
    CameraModel { enabled: false, ..Default::default() }
}

fn on_straight(seed: u64) -> Setup {
    Setup { seed, routes: vec![("straight", straight())], events: vec![(1.0, Event::Command("start straight"))], gnss: good_gps(), ..Default::default() }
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

// ------------------------------------------------------------------------------------
// Following a route.

/// Every route shape under every kind of GPS, with an untrimmed car that starts a metre
/// beside the route and 11 degrees off its direction.
#[test]
fn routes_under_gps_noise() {
    // (name, model, worst distance from the goal at arrival, worst distance from the route)
    let cases: [(&str, GnssModel, f64, f64); 5] = [
        ("perfect", GnssModel::perfect(), 2.0, 1.3),
        ("10 Hz, 0.5 m noise, 1.0 m bias", GnssModel { rate_hz: 10.0, white_sigma: 0.5, bias_sigma: 1.0, ..Default::default() }, 3.5, 3.0),
        ("10 Hz, 2.5 m noise, 1.5 m bias, 0.3 s late", GnssModel { rate_hz: 10.0, white_sigma: 2.5, bias_sigma: 1.5, latency: 0.3, ..Default::default() }, 4.5, 4.0),
        ("1 Hz, 0.5 m noise, 1.0 m bias", GnssModel { rate_hz: 1.0, white_sigma: 0.5, bias_sigma: 1.0, ..Default::default() }, 3.5, 3.8),
        ("1 Hz, 2.5 m noise, 1.5 m bias, 0.3 s late", GnssModel { rate_hz: 1.0, white_sigma: 2.5, bias_sigma: 1.5, latency: 0.3, ..Default::default() }, 6.5, 6.0),
    ];
    let routes: [(&'static str, Vec<(f64, f64)>, &'static str); 4] =
        [("straight", straight(), "start straight"), ("l", l_shape(), "start l"), ("curved", curved(), "start curved"), ("loop", closed_loop(), "start loop")];
    for (rname, pts, start) in &routes {
        for (gname, gnss, goal_limit, track_limit) in &cases {
            let (mut worst_goal, mut worst_track, mut rms_sum, mut slowest) = (0f64, 0f64, 0.0, 0f64);
            for seed in 1..=5 {
                let setup = Setup {
                    seed,
                    start: Pose { x: 0.0, y: -1.0, yaw: 0.2 },
                    gnss: *gnss,
                    car: untrimmed(),
                    routes: vec![(*rname, pts.clone())],
                    events: vec![(1.0, Event::Command(*start))],
                    ..Default::default()
                };
                let mut sim = Sim::new(setup);
                sim.run_to_arrival(240.0);
                let arrived = sim.out.arrived_at.unwrap_or_else(|| panic!("{rname}, {gname}, seed {seed}: did not arrive, at ({:.1}, {:.1}): {}", sim.pose.x, sim.pose.y, sim.nav.message));
                let (max, rms) = sim.cross_track(rname, 8.0);
                worst_goal = worst_goal.max(sim.dist_to(*pts.last().unwrap()));
                worst_track = worst_track.max(max);
                rms_sum += rms;
                slowest = slowest.max(arrived);
                assert!(sim.out.distance > 0.8 * sim.route_path(rname).length(), "{rname}, {gname}, seed {seed}: arrived after only {:.0} m", sim.out.distance);
            }
            println!("route {rname:8} {gname:44} from the goal <= {worst_goal:4.2} m  from the route <= {worst_track:4.2} m (rms {:.2} m)  t <= {slowest:4.1} s", rms_sum / 5.0);
            assert!(worst_goal < *goal_limit, "{rname}, {gname}: stopped {worst_goal:.2} m from the goal");
            assert!(worst_track < *track_limit, "{rname}, {gname}: {worst_track:.2} m from the route");
        }
    }
}

/// Routes that pass the same place more than once are driven in order and to the end:
/// out and back along one line, and a figure of eight (start, crossing and end are one
/// point).
#[test]
fn routes_that_come_back_on_themselves() {
    let out_and_back = vec![(0.0, 0.0), (30.0, 0.0), (0.0, 0.0)];
    let mut eight: Vec<(f64, f64)> = Vec::new();
    for k in 0..=32 {
        let a = k as f64 / 32.0 * std::f64::consts::TAU;
        eight.push((8.0 * a.sin(), 8.0 - 8.0 * a.cos()));
    }
    for k in 1..=32 {
        let a = k as f64 / 32.0 * std::f64::consts::TAU;
        eight.push((8.0 * a.sin(), -8.0 + 8.0 * a.cos()));
    }
    for (rname, pts, start) in [("out and back", out_and_back, "start back"), ("figure of eight", eight, "start eight")] {
        let name = start.split(' ').nth(1).unwrap();
        for seed in 1..=3 {
            let setup = Setup { seed, start: Pose { x: 0.0, y: -0.5, yaw: 0.0 }, car: untrimmed(), routes: vec![(name, pts.clone())], events: vec![(1.0, Event::Command(start))], ..Default::default() };
            let mut sim = Sim::new(setup);
            sim.run_to_arrival(300.0);
            let length = sim.route_path(name).length();
            let furthest = sim.out.trace.iter().map(|s| s.pose.x.hypot(s.pose.y)).fold(0.0, f64::max);
            println!("{rname}, seed {seed}: route {length:.0} m, driven {:.0} m, furthest {furthest:.1} m out, stopped {:.2} m from the end at {:?}", sim.out.distance, sim.dist_to(*pts.last().unwrap()), sim.out.arrived_at);
            assert!(sim.out.arrived_at.is_some(), "{rname}, seed {seed}: {}", sim.nav.message);
            assert!(sim.out.distance > 0.85 * length, "{rname}, seed {seed}: only {:.0} of {length:.0} m driven", sim.out.distance);
            assert!(sim.dist_to(*pts.last().unwrap()) < 3.5);
        }
    }
}

/// Set down facing across or away from the route: the car finds its heading driving
/// straight, then turns round.
#[test]
fn starts_facing_the_wrong_way() {
    for (gname, gnss) in [("10 Hz", GnssModel::default()), ("1 Hz", GnssModel { rate_hz: 1.0, ..Default::default() })] {
        for yaw in [PI / 2.0, PI, -2.5] {
            let setup = Setup { start: Pose { x: 5.0, y: 1.0, yaw }, gnss, car: untrimmed(), routes: vec![("straight", straight())], events: vec![(1.0, Event::Command("start straight"))], ..Default::default() };
            let mut sim = Sim::new(setup);
            sim.run_to_arrival(240.0);
            let goal = sim.dist_to((40.0, 0.0));
            let astray = sim.out.trace.iter().map(|s| (s.pose.x - 5.0).hypot(s.pose.y - 1.0).min(if s.pose.x > 5.0 { s.pose.y.abs() } else { f64::INFINITY })).fold(0.0, f64::max);
            println!("wrong way: facing {:4.0} deg, {gname:5}: went {astray:4.1} m astray, arrived {:?}, {goal:.2} m from the goal", yaw.to_degrees(), sim.out.arrived_at);
            assert!(sim.out.arrived_at.is_some(), "facing {yaw}: {}", sim.nav.message);
            assert!(goal < 3.5, "facing {yaw}: {goal}");
            assert!(astray < 9.0, "facing {yaw}: {astray} m astray");
        }
    }
}

/// At the end the car stops and stays stopped.
#[test]
fn arrives_and_stays() {
    for (gname, gnss, limit) in [("perfect", GnssModel::perfect(), 2.0), ("default", GnssModel::default(), 3.5)] {
        let setup = Setup { gnss, routes: vec![("l", l_shape())], events: vec![(1.0, Event::Command("start l"))], ..Default::default() };
        let mut sim = Sim::new(setup);
        sim.run_to_arrival(240.0);
        let (t, at) = (sim.t(), sim.pose);
        sim.run_until(t + 10.0);
        let goal = sim.dist_to((25.0, 25.0));
        println!("arrival ({gname} GPS): stopped {goal:.2} m from the end at {t:.1} s, then moved {:.3} m in 10 s", sim.dist_to((at.x, at.y)));
        assert_eq!(sim.nav.mode, mode::ARRIVED);
        assert!(goal < limit, "{goal}");
        assert!(sim.dist_to((at.x, at.y)) < 0.01 && sim.v == 0.0);
    }
}

/// The wheels stay straight whatever is asked of them: the VESC's servo output is off
/// (the firmware's default), or a linkage has come loose. The car used to drive on at full
/// lock for as long as the route's length allowed, tens of metres from the route.
#[test]
fn steering_that_does_not_answer() {
    for (gname, gnss) in [("perfect", GnssModel::perfect()), ("default", GnssModel::default())] {
        let car = CarModel { steer_rate: 0.0, ..CarModel::default() };
        let setup = Setup { car, gnss, routes: vec![("l", l_shape())], events: vec![(1.0, Event::Command("start l"))], ..Default::default() };
        let mut sim = Sim::new(setup);
        sim.run_until(90.0);
        // Straight on past the corner at (25, 0), where the route turns left.
        let past = sim.dist_to((25.0, 0.0));
        println!("no steering ({gname} GPS): paused {past:.1} m past the corner after {:.1} m, \"{}\"", sim.out.distance, sim.nav.message);
        assert_eq!(sim.nav.mode, mode::PAUSED, "{}", sim.nav.message);
        assert!(sim.nav.message.contains("from the route") && sim.nav.message.contains("steering"), "{}", sim.nav.message);
        // 10 m further from the route than the nearest it was, 2 s at cruise speed, and the stop.
        assert!((9.0..17.0).contains(&past) && sim.v == 0.0, "{past}");
        // 'resume' gives it the same again from where it stands, not more.
        let at = sim.pose;
        let _ = sim.nav.on_command("resume");
        sim.run_until(150.0);
        let more = sim.dist_to((at.x, at.y));
        println!("    resumed: paused again after {more:.1} m");
        assert_eq!(sim.nav.mode, mode::PAUSED);
        assert!((9.0..17.0).contains(&more) && sim.v == 0.0, "{more}");
    }
}

// ------------------------------------------------------------------------------------
// Obstacles on the route.

/// A wall across the route: the car stops short, never touches it, does not wander off
/// looking for a way round, and says that it is blocked.
#[test]
fn wall_across_the_route() {
    // The detour is limited to avoid_max_offset (2 m) as the GPS sees it: the true
    // distance is that plus the GPS error, the filter's lag and the stopping distance.
    for (gname, gnss, limit) in [("good GPS", good_gps(), 4.0), ("default GPS", GnssModel::default(), 5.5)] {
        for seed in 1..=4 {
            let mut setup = on_straight(seed);
            setup.gnss = gnss;
            setup.obstacles = vec![Obstacle::wall((20.0, -8.0), (20.0, 8.0))];
            let mut sim = Sim::new(setup);
            sim.run_until(300.0);
            let far = sim.out.trace.iter().map(|s| s.pose.y.abs()).fold(0.0, f64::max);
            // The GPS wanders while the car stands. Once the detour has gone as far from
            // the route as it may, the car stays where it is: it used to set off again
            // along the wall whenever its position seemed half a metre nearer the route.
            let late = moved(&sim, 60.0, 300.0);
            println!("wall across the route, {gname}, seed {seed}: nearest {:.2} m, {far:.1} m from the route at most, moved {late:.2} m in the four minutes after the first, ends at ({:.1}, {:.1}): {}", sim.out.min_gap, sim.pose.x, sim.pose.y, sim.nav.message);
            // Along the wall with avoid_margin (0.30 m) beside the car; 0.17 m with 0.15 m.
            assert!(sim.out.contact_speed.is_none() && sim.out.min_gap > 0.25, "seed {seed}: gap {}", sim.out.min_gap);
            assert!(sim.out.arrived_at.is_none(), "seed {seed}");
            assert!(far < limit, "seed {seed}: {far} m from the route");
            assert!(sim.nav.message.contains("blocked"), "seed {seed}: {}", sim.nav.message);
            assert!(late < 0.05, "seed {seed}: set off again, {late} m");
        }
    }
}

/// A traffic cone on the route: round it and back on to the route, to the end. A low
/// cone is below the lidar's plane: only the camera sees it.
#[test]
fn cone_on_the_route() {
    for (label, cone) in [
        ("cone on the route", Obstacle::cone((20.0, 0.0), 0.15)),
        ("cone 0.3 m left of it", Obstacle::cone((20.0, 0.3), 0.15)),
        ("low cone on the route (camera only)", Obstacle::cone((20.0, 0.0), 0.15).low()),
        ("low cone 0.3 m right (camera only)", Obstacle::cone((20.0, -0.3), 0.15).low()),
    ] {
        let (mut nearest, mut longest, mut goal) = (f64::INFINITY, 0f64, 0f64);
        for seed in 1..=4 {
            let mut setup = on_straight(seed);
            setup.obstacles = vec![cone];
            let mut sim = Sim::new(setup);
            sim.run_to_arrival(120.0);
            assert!(sim.out.contact_speed.is_none(), "{label}, seed {seed}: touched the cone at {:?} m/s", sim.out.contact_speed);
            assert!(sim.out.arrived_at.is_some(), "{label}, seed {seed}: stuck at ({:.1}, {:.1}): {}", sim.pose.x, sim.pose.y, sim.nav.message);
            nearest = nearest.min(sim.out.min_gap);
            longest = longest.max(sim.out.trace.iter().filter(|s| s.nav_mode == mode::AVOIDING).count() as f64 * 0.05);
            goal = goal.max(sim.dist_to((40.0, 0.0)));
        }
        println!("{label:38} passed at >= {nearest:.2} m, going around for <= {longest:.1} s, stopped <= {goal:.2} m from the goal");
        // Past the cone with avoid_margin (0.30 m) beside the car; 0.18 m with 0.15 m.
        assert!(nearest > 0.22, "{label}: {nearest}");
        assert!(goal < 3.0, "{label}: {goal}");
    }
}

/// The camera stops (robocar-oakd restarting, its cable) with a cone in view. The navigator
/// must forget the cone with the camera: a cone it keeps stays 3 m ahead of the car
/// wherever the car goes, and the car weaves around it at avoid_speed for the rest of the
/// route. The lidar still sees this cone, so the car goes around it once. (With
/// `require_people_check` off: as shipped the car waits for the camera, see
/// nobody_looks_for_people.)
#[test]
fn camera_stops_with_a_cone_in_view() {
    for seed in 1..=3 {
        let mut setup = on_straight(seed);
        setup.nav.require_people_check = false;
        setup.obstacles = vec![Obstacle::cone((20.0, 0.0), 0.15)];
        let mut sim = Sim::new(setup.clone());
        sim.run_to_arrival(120.0);
        let off = sim.out.trace.iter().find(|s| s.pose.x > 17.3).map(|s| s.t).expect("the car passes the cone");
        setup.camera_off = vec![(off, f64::INFINITY)];
        let mut sim = Sim::new(setup);
        sim.run_to_arrival(120.0);
        let around = sim.out.trace.iter().filter(|s| s.t > off && s.nav_mode == mode::AVOIDING).count() as f64 * 0.05;
        println!("camera off for good at {off:.1} s, 2.7 m before a cone, seed {seed}: going around for {around:.1} s, arrived at {:?}", sim.out.arrived_at);
        assert!(sim.out.contact_speed.is_none(), "seed {seed}: touched the cone at {:?} m/s", sim.out.contact_speed);
        assert!(sim.out.arrived_at.is_some(), "seed {seed}: stuck at ({:.1}, {:.1}): {}", sim.pose.x, sim.pose.y, sim.nav.message);
        assert!(around < 12.0, "seed {seed}: went around a cone that is no longer there for {around:.1} s");
    }
}

/// A person steps into the path 12 s into the drive and leaves at 25 s.
#[test]
fn person_steps_in_and_leaves() {
    for seed in 1..=4 {
        let mut setup = on_straight(seed);
        setup.obstacles = vec![Obstacle::person((20.0, 0.0), 12.0, 25.0)];
        let mut sim = Sim::new(setup);
        sim.run_to_arrival(120.0);
        let stopped_at = sim.out.trace.iter().filter(|s| s.t > 12.0 && s.t < 25.0 && s.v < 0.02).map(|s| s.gap).fold(f64::INFINITY, f64::min);
        let waited = sim.out.trace.iter().filter(|s| s.nav_mode == mode::WAITING).count() as f64 * 0.05;
        println!("person steps in, seed {seed}: car stood {stopped_at:.2} m away, waited {waited:.1} s, arrived at {:?}", sim.out.arrived_at);
        assert!(sim.out.contact_speed.is_none() && sim.out.min_gap > 2.0, "seed {seed}: came within {:.2} m of the person", sim.out.min_gap);
        assert!(sim.out.arrived_at.is_some_and(|t| t > 25.0), "seed {seed}: {:?}", sim.out.arrived_at);
        assert!(sim.dist_to((40.0, 0.0)) < 3.0);
    }
}

/// The camera stops while a person stands in the path. The person then walks away; the
/// lidar sees the path clear, but nothing has looked for people: the car stays put until
/// the camera is back.
#[test]
fn camera_stops_with_a_person_in_the_path() {
    let mut setup = on_straight(1);
    setup.obstacles = vec![Obstacle::person((20.0, 0.0), 12.0, 20.0)];
    setup.camera_off = vec![(16.0, 40.0)];
    let mut sim = Sim::new(setup);
    sim.run_to_arrival(120.0);
    let crept = moved(&sim, 18.0, 40.0);
    println!("camera off 16-40 s, person gone at 20 s: moved {crept:.2} m until the camera was back, arrived at {:?}", sim.out.arrived_at);
    assert!(crept < 0.05, "moved {crept} m with nobody looking");
    assert!(sim.out.arrived_at.is_some_and(|t| t > 40.0));
}

/// Nobody looks for people: the detector's model has not loaded yet, or has failed (the
/// frames go on, with the cones found by their colour), or the camera has stopped. To
/// the lidar a person is an obstacle like a cone, and the navigator would drive around
/// them as closely as around one. A route waits instead, and goes on by itself when the
/// model looks again.
#[test]
fn nobody_looks_for_people() {
    let person = || vec![Obstacle::person((20.0, 0.0), 0.0, 1e9)];
    let never = f64::INFINITY;

    // Started before the model has loaded: not a centimetre until it has.
    for (label, ready) in [("ready after 14 s", 14.0), ("never ready", never)] {
        let mut setup = on_straight(1);
        setup.obstacles = person();
        setup.model_off = vec![(0.0, ready)];
        let mut sim = Sim::new(setup);
        sim.run_until(ready.min(60.0));
        let before = moved(&sim, 0.0, ready.min(60.0));
        let said = sim.nav.message.clone();
        sim.run_until(90.0);
        println!("route started without the model, {label}: moved {before:.2} m before, \"{said}\"; then stood {:.2} m from the person", sim.gap());
        assert!(before < 0.01, "{label}: moved {before} m with nobody looking");
        assert!(sim.out.trace.iter().filter(|s| s.t > 1.5 && s.t < ready.min(60.0)).all(|s| s.nav_mode == mode::WAITING), "{label}");
        assert!(said.contains("has not loaded yet"), "{label}: {said}");
        if ready.is_finite() {
            // Then to the person, and no nearer than for any other person.
            assert!(sim.out.contact_speed.is_none() && (2.0..3.5).contains(&sim.gap()), "{label}: stands {:.2} m from the person", sim.gap());
            assert_eq!(sim.nav.message, "waiting: person in the path");
        } else {
            assert!(moved(&sim, 0.0, 90.0) < 0.01, "{label}");
        }
    }

    // The model or the camera stops on the way, at 1.2 m/s, with the person 9 m ahead.
    for (label, camera) in [("model stops", false), ("camera stops", true)] {
        for back in [30.0, never] {
            let mut setup = on_straight(1);
            setup.obstacles = person();
            let mut sim = Sim::new(setup.clone());
            sim.run_until(60.0);
            let off = sim.out.trace.iter().find(|s| s.pose.x > 10.0).map(|s| s.t).expect("the car comes by");
            if camera {
                setup.camera_off = vec![(off, back)];
            } else {
                setup.model_off = vec![(off, back)];
            }
            let mut sim = Sim::new(setup);
            sim.run_until(back.min(60.0));
            let stood = sim.out.trace.iter().find(|s| s.t > off && s.v < 0.02).map(|s| (s.t - off, s.pose.x - 10.0)).expect("the car stops");
            let said = sim.nav.message.clone();
            let crept = moved(&sim, off + stood.0, back.min(60.0));
            sim.run_until(back.min(60.0) + 30.0);
            println!("{label} at {off:.1} s, back at {back} s: standing {:.1} s and {:.2} m later, moved {crept:.2} m after that, \"{said}\"; in the end {:.2} m from the person", stood.0, stood.1, sim.gap());
            assert!(stood.0 < 2.5 && stood.1 < 2.5, "{label}: {stood:?}");
            assert!(crept < 0.02, "{label}: moved {crept} m with nobody looking");
            assert_eq!(said, "waiting: the camera is not looking for people", "{label}");
            assert!(sim.out.contact_speed.is_none(), "{label}");
            if back.is_finite() {
                assert!((2.0..3.5).contains(&sim.gap()), "{label}: stands {:.2} m from the person", sim.gap());
                assert_eq!(sim.nav.message, "waiting: person in the path");
            }
        }
    }

    // `require_people_check` off is what the car did before: on by lidar alone, around
    // the person as around a cone.
    let mut setup = on_straight(1);
    setup.nav.require_people_check = false;
    setup.obstacles = person();
    setup.model_off = vec![(0.0, never)];
    let mut sim = Sim::new(setup);
    sim.run_to_arrival(120.0);
    println!("no model and require_people_check off: passed the person at {:.2} m, arrived at {:?}", sim.out.min_gap, sim.out.arrived_at);
    assert!(sim.out.contact_speed.is_none() && sim.out.arrived_at.is_some());
    assert!(sim.out.min_gap < 1.0, "this is the run that shows why the check is on: {:.2} m", sim.out.min_gap);
}

// ------------------------------------------------------------------------------------
// Sensors and processes that stop.

#[test]
fn lidar_stops() {
    let mut setup = on_straight(1);
    setup.lidar_off = vec![(10.0, 16.0)];
    let mut sim = Sim::new(setup);
    sim.run_to_arrival(120.0);
    let rolled = moved(&sim, 10.0, 16.0);
    println!("lidar off 10-16 s at 1.2 m/s: rolled {rolled:.2} m, standing from 12 s: {}, arrived at {:?}", fastest(&sim, 12.0, 16.0) < 0.02, sim.out.arrived_at);
    assert!(rolled < 2.0, "{rolled}");
    assert!(fastest(&sim, 12.0, 16.0) < 0.02);
    assert!(sim.out.arrived_at.is_some());
}

#[test]
fn gps_stops() {
    let mut setup = on_straight(1);
    setup.gnss_off = vec![(10.0, 20.0)];
    let mut sim = Sim::new(setup);
    sim.run_to_arrival(120.0);
    let rolled = moved(&sim, 10.0, 20.0);
    println!("GPS off 10-20 s at 1.2 m/s: drove {rolled:.2} m without it, standing from 14 s: {}, arrived at {:?}", fastest(&sim, 14.0, 20.0) < 0.02, sim.out.arrived_at);
    assert!(rolled < 4.0, "{rolled}");
    assert!(fastest(&sim, 14.0, 20.0) < 0.02);
    assert!(sim.out.arrived_at.is_some() && sim.dist_to((40.0, 0.0)) < 3.0);
}

/// Multipath: every fix from 12 s on is 6 m to the side. The car cannot know; it must
/// only not do anything violent, and end up where the GPS says the route is.
#[test]
fn gps_jumps_sideways() {
    let mut setup = on_straight(1);
    setup.events.push((12.0, Event::GnssJump(0.0, 6.0)));
    let mut sim = Sim::new(setup);
    sim.run_to_arrival(120.0);
    let (max, _) = sim.cross_track("straight", 8.0);
    let swing = sim.out.trace.iter().filter(|s| s.t > 12.0).map(|s| s.pose.yaw.abs()).fold(0.0, f64::max);
    println!("GPS jumps 6 m sideways at 12 s: car ends {:.2} m from the true goal, {max:.2} m off the route at most, turned {:.0} deg at most", sim.dist_to((40.0, 0.0)), swing.to_degrees());
    assert!(sim.out.arrived_at.is_some());
    assert!(max < 8.5 && sim.dist_to((40.0, 0.0)) < 8.5);
    assert!(swing < 1.0, "turned {swing} rad for a jump");
}

#[test]
fn a_process_dies() {
    for (what, event) in [("navigator", Event::KillNav), ("governor", Event::KillSafety)] {
        let mut setup = on_straight(1);
        setup.events.push((10.0, event));
        let mut sim = Sim::new(setup);
        sim.run_until(20.0);
        let rolled = moved(&sim, 10.0, 20.0);
        println!("{what} dies at 10 s at 1.2 m/s: the car rolled {rolled:.2} m and stood from 12.5 s: {}", fastest(&sim, 12.5, 20.0) < 0.02);
        assert!(rolled < 2.0, "{what}: {rolled}");
        assert!(fastest(&sim, 12.5, 20.0) < 0.02, "{what}");
    }
}

/// Without odometry (or without a GPS course) the heading never comes. The car must not
/// drive straight on for ever.
#[test]
fn no_heading_no_endless_drive() {
    let mut setup = on_straight(1);
    setup.car = CarModel { odom_scale: 0.0, ..Default::default() };
    let mut sim = Sim::new(setup);
    sim.run_until(60.0);
    println!("no odometry: drove {:.1} m looking for the heading, then: {}", sim.out.distance, sim.nav.message);
    assert_eq!(sim.nav.mode, mode::IDLE);
    assert!(sim.out.distance < 12.5 && sim.v == 0.0, "{}", sim.out.distance);
    assert!(sim.nav.message.contains("no heading"));
}

/// The lidar sees parts of the car (a mast, the camera mount): inside the outline they
/// are ignored and the car drives.
#[test]
fn lidar_sees_the_car_itself() {
    let mut setup = on_straight(1);
    // In the lidar's frame: 5 cm ahead of the rear axle, 10 cm to the left; and the mast
    // behind the lidar.
    setup.lidar = LidarModel { self_returns: &[(-0.20, 0.10), (-0.12, 0.0)], ..Default::default() };
    let mut sim = Sim::new(setup);
    sim.run_to_arrival(120.0);
    println!("lidar sees the car itself: arrived at {:?}", sim.out.arrived_at);
    assert!(sim.out.arrived_at.is_some(), "{}", sim.nav.message);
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
                // that costs 0.2 m of the gap (1.37 m with the camera alone).
                if cname == "nominal" {
                    let least = if speed == "3.0" { 1.2 } else { 1.5 };
                    assert!(coast.out.min_gap > least, "{pname}, {speed} m/s: {}", coast.out.min_gap);
                    assert!(brake.out.min_gap > 2.2, "{pname}, {speed} m/s, braking: {}", brake.out.min_gap);
                }
            }
        }
    }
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
    sim.run_to_arrival(120.0);
    let (lo, hi) = sim.out.trace.iter().filter(|s| s.t > 9.5 && s.t < 11.0).fold((f64::INFINITY, 0f64), |(lo, hi), s| (lo.min(s.v), hi.max(s.v)));
    println!("controller at 0.5 m/s from 8 to 11 s of a 1.2 m/s route: car at {lo:.2}-{hi:.2} m/s, then arrived at {:?}", sim.out.arrived_at);
    assert!(lo > 0.4 && hi < 0.6, "{lo} {hi}");
    assert!(sim.out.arrived_at.is_some() && sim.dist_to((40.0, 0.0)) < 3.0);
}

// ------------------------------------------------------------------------------------
// The emergency stop and the commands.

#[test]
fn emergency_stop() {
    // On a route: stop at 10 s, release at 14 s, 'resume' at 18 s.
    let mut setup = on_straight(1);
    setup.events.extend([(10.0, Event::Estop(true)), (14.0, Event::Estop(false)), (18.0, Event::Command("resume"))]);
    let mut sim = Sim::new(setup);
    sim.run_to_arrival(120.0);
    let rolled = moved(&sim, 10.0, 18.0);
    println!("emergency stop at 1.2 m/s on a route: rolled {rolled:.2} m, {:.2} m of that after the release, arrived at {:?} after 'resume'", moved(&sim, 14.0, 18.0), sim.out.arrived_at);
    assert!(rolled < 1.5, "{rolled}");
    assert!(moved(&sim, 14.0, 18.0) < 0.01, "set off again when the stop was released");
    assert!(sim.out.arrived_at.is_some_and(|t| t > 18.0));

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
    sim.run_to_arrival(120.0);
    assert!(fastest(&sim, 10.0, 12.0) < 0.02);
    assert!(sim.out.arrived_at.is_some());

    let mut setup = on_straight(1);
    setup.events.push((8.0, Event::Command("stop")));
    let mut sim = Sim::new(setup);
    sim.run_until(30.0);
    println!("'stop' at 1.2 m/s: rolled {:.2} m", moved(&sim, 8.0, 30.0));
    assert!(moved(&sim, 8.0, 30.0) < 1.5 && sim.v == 0.0 && sim.nav.mode == mode::IDLE);
}

/// Out along the route, then 'reverse' and 'start': back to where it began.
#[test]
fn there_and_back() {
    let mut setup = on_straight(1);
    setup.routes = vec![("l", l_shape())];
    setup.events = vec![(1.0, Event::Command("start l")), (70.0, Event::Command("reverse")), (71.0, Event::Command("start"))];
    let mut sim = Sim::new(setup);
    sim.run_until(69.0);
    assert!(sim.nav.mode == mode::ARRIVED && sim.dist_to((25.0, 25.0)) < 3.0, "out: ({:.1}, {:.1})", sim.pose.x, sim.pose.y);
    sim.run_until(72.0);
    sim.run_to_arrival(200.0);
    println!("there and back on the L: home again {:.2} m from the start, at {:.0} s", sim.dist_to((0.0, 0.0)), sim.t());
    assert!(sim.nav.mode == mode::ARRIVED && sim.dist_to((0.0, 0.0)) < 3.0, "back: ({:.1}, {:.1})", sim.pose.x, sim.pose.y);
}

#[test]
fn goto_and_slow_cruise() {
    // 'goto' a point 20 m ahead and 8 m to the left.
    let world = robocar_autonomy::geo::LocalFrame::new(ORIGIN);
    let p = world.to_global(20.0, 8.0);
    let command: &'static str = Box::leak(format!("goto {:.7},{:.7}", p.lat, p.lon).into_boxed_str());
    let setup = Setup { gnss: good_gps(), events: vec![(1.0, Event::Command(command))], ..Default::default() };
    let mut sim = Sim::new(setup);
    sim.run_to_arrival(120.0);
    println!("goto a point 21.5 m away: stopped {:.2} m from it at {:?}", sim.dist_to((20.0, 8.0)), sim.out.arrived_at);
    assert!(sim.out.arrived_at.is_some() && sim.dist_to((20.0, 8.0)) < 3.0);

    // The first drive the README suggests: 0.5 m/s. The heading must still be corrected.
    let mut setup = on_straight(1);
    setup.car = untrimmed();
    setup.gnss = GnssModel::default();
    setup.events.insert(0, (0.5, Event::Command("speed 0.5")));
    let mut sim = Sim::new(setup);
    sim.run_to_arrival(240.0);
    let (max, rms) = sim.cross_track("straight", 8.0);
    let yaw_err = sim.out.trace.iter().filter(|s| s.t > 20.0 && s.yaw_err.is_finite()).map(|s| s.yaw_err.abs()).fold(0.0, f64::max);
    println!("cruise 0.5 m/s, untrimmed car: {max:.2} m from the route at most (rms {rms:.2}), heading off by {:.0} deg at most, arrived at {:?}", yaw_err.to_degrees(), sim.out.arrived_at);
    assert!(sim.out.arrived_at.is_some() && sim.out.max_speed < 0.6);
    assert!(max < 3.0, "{max}");
    assert!(yaw_err < 0.5, "heading {yaw_err} rad off");
}

/// The wrong route: one for somewhere else, 3 km away. The car stays where it is.
#[test]
fn a_route_far_away_is_refused() {
    let mut setup = on_straight(1);
    setup.routes = vec![("elsewhere", vec![(3000.0, 0.0), (3040.0, 0.0)])];
    setup.events = vec![(1.0, Event::Command("start elsewhere"))];
    let mut sim = Sim::new(setup);
    sim.run_until(20.0);
    println!("route 3 km away: moved {:.2} m: {}", sim.out.distance, sim.nav.message);
    assert!(sim.out.distance < 0.01 && sim.nav.mode == mode::IDLE);
    assert!(sim.nav.message.contains("from the route"));
    assert!(sim.nav.on_command("goto -88.2573,41.8401").unwrap_err().contains("away"));
}

/// What `decel` and `reaction_time` have to be for the margins to hold: the values the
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
