//! `[safety] people` and `cones`: the same person and the same cone on a route (and a
//! person driven at by hand) under each mode, with the simulator's obstacles. What must
//! come of each: "stop" stands 3 m back; "around" goes around without stopping short and
//! never comes within `stop_distance`; "obstacle" stands about `stop_distance` short and
//! waits; "ignore" drives into it (the risk the settings warn of). A person who keeps
//! stepping into the way of a detour makes the car stop and wait, and say so.

use crate::sim::*;
use crate::world::*;
use robocar_autonomy::codes::nav as mode;
use robocar_core::config::{ConeMode, PeopleMode, SafetyConfig};
use robocar_core::navigator::{PERSON_WAIT_ALERT, PERSON_WAIT_MESSAGE, WAIT_BEHIND_MESSAGE};

fn route(seed: u64, people: PeopleMode, cones: ConeMode) -> Setup {
    let mut s = Setup {
        seed,
        routes: vec![("straight", vec![(0.0, 0.0), (40.0, 0.0)])],
        events: vec![(1.0, Event::Command("start straight"))],
        // The car on the route to a few centimetres: the person and the cone are in its way
        // in every drive (with the GPS's bias it may drive past beside them; with
        // "obstacle" it then brakes for nothing, as it should).
        gnss: GnssModel::perfect(),
        ..Default::default()
    };
    s.cfg.safety.people = people;
    s.cfg.safety.cones = cones;
    s
}

fn stop_distance() -> f64 {
    SafetyConfig::default().stop_distance
}

/// Seconds spent in navigator mode `m`.
fn time_in(sim: &Sim, m: u8) -> f64 {
    sim.out.trace.iter().filter(|s| s.nav_mode == m).count() as f64 * 0.05
}

/// The car stood (below 2 cm/s) on the way with something 1 to 3.5 m ahead: stopped short.
fn stood_short(sim: &Sim) -> bool {
    sim.out.trace.iter().any(|s| s.t > 3.0 && s.v.abs() < 0.02 && (1.0..3.5).contains(&s.gap))
}

/// A person standing on the route, for good (or until 40 s for the modes that wait).
#[test]
fn a_person_on_the_route_in_each_mode() {
    for seed in 1..=4 {
        // "stop": 3 m back, until they leave.
        let mut sim = Sim::new(Setup { obstacles: vec![Obstacle::person((20.0, 0.0), 0.0, 30.0)], ..route(seed, PeopleMode::Stop, ConeMode::Around) });
        sim.run_to_arrival(120.0);
        println!("person, stop, seed {seed}: nearest {:.2} m, arrived at {:?}", sim.out.min_gap, sim.out.arrived_at);
        assert!(sim.out.contact_speed.is_none() && sim.out.min_gap > 2.0, "stop, seed {seed}: {:.2} m", sim.out.min_gap);
        assert!(sim.out.arrived_at.is_some_and(|t| t > 30.0), "stop, seed {seed}");

        // "around": round them without stopping short, never within stop_distance.
        let mut sim = Sim::new(Setup { obstacles: vec![Obstacle::person((20.0, 0.0), 0.0, 1e9)], ..route(seed, PeopleMode::Around, ConeMode::Around) });
        sim.run_to_arrival(120.0);
        println!("person, around, seed {seed}: nearest {:.2} m, going around {:.1} s, arrived at {:?}", sim.out.min_gap, time_in(&sim, mode::AVOIDING), sim.out.arrived_at);
        assert!(sim.out.contact_speed.is_none() && sim.out.min_gap > stop_distance(), "around, seed {seed}: {:.2} m", sim.out.min_gap);
        assert!(sim.out.arrived_at.is_some(), "around, seed {seed}: {}", sim.message());
        assert!(time_in(&sim, mode::AVOIDING) > 0.0 && !stood_short(&sim), "around, seed {seed}");
        assert!(!sim.out.alerts.iter().any(|(_, a)| a == PERSON_WAIT_ALERT), "around, seed {seed}: gave up");

        // "obstacle": about stop_distance short of them, waiting; on once they leave.
        let mut sim = Sim::new(Setup { obstacles: vec![Obstacle::person((20.0, 0.0), 0.0, 40.0)], ..route(seed, PeopleMode::Obstacle, ConeMode::Around) });
        sim.run_until(38.0);
        let (gap, said) = (sim.gap(), sim.message());
        sim.run_to_arrival(120.0);
        println!("person, obstacle, seed {seed}: at 38 s {gap:.2} m from them (\"{said}\"), nearest {:.2} m, arrived at {:?}", sim.out.min_gap, sim.out.arrived_at);
        assert!(sim.out.contact_speed.is_none() && sim.out.min_gap > 0.15, "obstacle, seed {seed}: {:.2} m", sim.out.min_gap);
        assert!(!stood_short(&sim) && time_in(&sim, mode::AVOIDING) == 0.0 && sim.out.arrived_at.is_some(), "obstacle, seed {seed}");
        assert_eq!(said, WAIT_BEHIND_MESSAGE, "obstacle, seed {seed}");
        assert!(gap < 1.0 && sim.out.arrived_at.is_some_and(|t| t > 40.0), "obstacle, seed {seed}: stood {gap:.2} m back");

        // "ignore": into them.
        let mut sim = Sim::new(Setup { obstacles: vec![Obstacle::person((20.0, 0.0), 0.0, 1e9)], ..route(seed, PeopleMode::Ignore, ConeMode::Around) });
        sim.run_until(40.0);
        println!("person, ignore, seed {seed}: touched at {:?} m/s", sim.out.contact_speed);
        assert!(sim.out.contact_speed.is_some_and(|v| v > 0.5) && time_in(&sim, mode::AVOIDING) == 0.0, "ignore, seed {seed}");
        let said: Vec<&str> = sim.out.alerts.iter().map(|(_, a)| a.as_str()).collect();
        assert_eq!(said.first(), Some(&"Warning: ignoring people. The car will drive into them."), "said at the start");
    }
}

/// A cone on the route in each mode.
#[test]
fn a_cone_on_the_route_in_each_mode() {
    for seed in 1..=4 {
        let cone = || vec![Obstacle::cone((20.0, 0.0), 0.15)];
        let mut sim = Sim::new(Setup { obstacles: cone(), ..route(seed, PeopleMode::Stop, ConeMode::Around) });
        sim.run_to_arrival(120.0);
        assert!(sim.out.contact_speed.is_none() && sim.out.arrived_at.is_some() && time_in(&sim, mode::AVOIDING) > 0.0, "around, seed {seed}");

        // "obstacle": stands behind it, and does not go around.
        let mut sim = Sim::new(Setup { obstacles: cone(), ..route(seed, PeopleMode::Stop, ConeMode::Obstacle) });
        sim.run_until(60.0);
        println!("cone, obstacle, seed {seed}: at 60 s {:.2} m from it: \"{}\", nearest {:.2} m", sim.gap(), sim.message(), sim.out.min_gap);
        assert!(sim.out.contact_speed.is_none() && sim.out.min_gap > 0.15 && time_in(&sim, mode::AVOIDING) == 0.0, "obstacle, seed {seed}: {:.2} m", sim.out.min_gap);
        assert_eq!(sim.message(), WAIT_BEHIND_MESSAGE, "obstacle, seed {seed}");
        assert!(sim.gap() < 1.0 && sim.v.abs() < 0.02 && sim.nav_mode() == mode::WAITING, "obstacle, seed {seed}: {:.2} m", sim.gap());
        // Waiting all along once there: never "following" again.
        let since = sim.out.trace.iter().find(|s| s.nav_mode == mode::WAITING).map_or(60.0, |s| s.t);
        assert!(sim.out.trace.iter().filter(|s| s.t > since).all(|s| s.nav_mode == mode::WAITING), "obstacle, seed {seed}: the wait flickers");

        // "ignore": over it, no detour.
        let mut sim = Sim::new(Setup { obstacles: cone(), ..route(seed, PeopleMode::Stop, ConeMode::Ignore) });
        sim.run_until(40.0);
        println!("cone, ignore, seed {seed}: touched at {:?} m/s", sim.out.contact_speed);
        assert!(sim.out.contact_speed.is_some_and(|v| v > 0.5) && time_in(&sim, mode::AVOIDING) == 0.0, "ignore, seed {seed}");
        assert!(sim.out.alerts.iter().any(|(_, a)| a == "Warning: ignoring traffic cones. The car will drive into them."));
    }
}

/// The point `ahead` m in front of the car's bumper, where it is heading.
fn in_front(sim: &Sim, ahead: f64) -> (f64, f64) {
    let p = sim.pose;
    let d = sim.setup.car.outline.front_x + ahead;
    (p.x + d * p.yaw.cos(), p.y + d * p.yaw.sin())
}

/// "around": a person on the route, and another who steps into the way of the detour
/// once: both gone around, never within stop_distance, no giving up.
#[test]
fn around_a_person_who_steps_into_the_detour() {
    for seed in 1..=3 {
        let mut sim = Sim::new(Setup { obstacles: vec![Obstacle::person((20.0, 0.0), 0.0, 1e9)], ..route(seed, PeopleMode::Around, ConeMode::Around) });
        let mut stepped = None;
        while sim.t() < 150.0 && !(sim.nav_mode() == mode::ARRIVED && sim.v.abs() < 0.01) {
            if stepped.is_none() && sim.nav_mode() == mode::AVOIDING && sim.t() > 2.0 {
                let t = sim.t() + 1.0;
                // 2.5 m in front of the car, for 6 s.
                let at = in_front(&sim, 2.75);
                sim.setup.obstacles.push(Obstacle::person(at, t, t + 6.0));
                stepped = Some(t);
            }
            sim.step();
        }
        println!("around, a person steps into the detour at {stepped:?} s, seed {seed}: nearest {:.2} m, arrived at {:?}", sim.out.min_gap, sim.out.arrived_at);
        assert!(stepped.is_some(), "seed {seed}: never went around");
        assert!(sim.out.contact_speed.is_none() && sim.out.min_gap > stop_distance(), "seed {seed}: {:.2} m", sim.out.min_gap);
        assert!(sim.out.arrived_at.is_some(), "seed {seed}: {}", sim.message());
        assert!(!sim.out.alerts.iter().any(|(_, a)| a == PERSON_WAIT_ALERT), "seed {seed}: gave up on one step");
    }
}

/// "around": a person who keeps stepping in front of the car (every 4 s while it goes
/// around) does not make it weave for ever: it stops, says so, waits until they have
/// gone (at 60 s), and then drives the route to its end. Nobody is touched.
#[test]
fn a_person_who_keeps_stepping_in_makes_the_car_wait() {
    for seed in 1..=3 {
        let mut sim = Sim::new(Setup { obstacles: vec![Obstacle::person((15.0, 0.0), 0.0, 60.0)], ..route(seed, PeopleMode::Around, ConeMode::Around) });
        let mut last_step = 0.0;
        let mut waited_at = None;
        while sim.t() < 180.0 && !(sim.nav_mode() == mode::ARRIVED && sim.v.abs() < 0.01) {
            let t = sim.t();
            if waited_at.is_none() && sim.message() == PERSON_WAIT_MESSAGE {
                waited_at = Some(t);
            }
            if waited_at.is_none() && sim.nav_mode() == mode::AVOIDING && t - last_step >= 4.0 && t < 60.0 {
                // They step in front of the car, 2.5 m ahead of its bumper.
                let at = in_front(&sim, 2.75);
                for o in &mut sim.setup.obstacles {
                    o.until = o.until.min(t);
                }
                sim.setup.obstacles.push(Obstacle::person(at, t, 60.0));
                last_step = t;
            }
            sim.step();
        }
        let said = sim.out.alerts.iter().find(|(_, a)| a == PERSON_WAIT_ALERT).map(|(t, _)| *t);
        println!("a person keeps stepping in, seed {seed}: waiting from {waited_at:?} s (said at {said:?} s), nearest {:.2} m, arrived at {:?}", sim.out.min_gap, sim.out.arrived_at);
        let waited_at = waited_at.unwrap_or_else(|| panic!("seed {seed}: never gave up: {}", sim.message()));
        assert!(said.is_some_and(|t| (t - waited_at).abs() < 0.2), "seed {seed}: said at {said:?}");
        assert!(waited_at < 60.0, "seed {seed}");
        assert!(sim.out.contact_speed.is_none() && sim.out.min_gap > stop_distance(), "seed {seed}: {:.2} m", sim.out.min_gap);
        // Standing while waiting, and on only once they had gone.
        assert!(sim.out.trace.iter().filter(|s| s.t > waited_at + 2.0 && s.t < 60.0).all(|s| s.v.abs() < 0.05), "seed {seed}: moved while waiting");
        assert!(sim.out.arrived_at.is_some_and(|t| t > 60.0), "seed {seed}: {}", sim.message());
    }
}

/// By hand, "around" and "obstacle" are the same: the driver steers, the governor stands the
/// car about stop_distance from the person instead of 3 m; "stop" as before.
#[test]
fn driven_at_a_person_by_hand_in_each_mode() {
    fn stick(_t: f64) -> Option<(f64, f64)> {
        Some((1.0, 0.0))
    }
    for people in [PeopleMode::Stop, PeopleMode::Around, PeopleMode::Obstacle] {
        let mut setup = Setup { obstacles: vec![Obstacle::person((20.0, 0.0), 0.0, 1e9)], teleop: Some(stick), ..Default::default() };
        setup.cfg.safety.people = people;
        let mut sim = Sim::new(setup);
        sim.run_until(30.0);
        println!("driven at a person by hand, {people:?}: stands {:.2} m away", sim.gap());
        assert!(sim.out.contact_speed.is_none(), "{people:?}");
        if people == PeopleMode::Stop {
            assert!(sim.gap() > 2.0, "{people:?}: {:.2}", sim.gap());
        } else {
            assert!(sim.gap() > 0.15 && sim.gap() < 1.0, "{people:?}: {:.2}", sim.gap());
        }
    }
}
