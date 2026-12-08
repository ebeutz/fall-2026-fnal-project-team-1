//! The optional LD06 lidar (`[lidar]`): the simulated sensor's bytes, read back by the
//! car's parser, give the governor obstacle points with the camera's. What it adds: walls
//! the camera has no name for, ahead and behind. What it must not change: a car without one
//! drives as before (every other scenario), and one that is lost holds the car until it is
//! back or the loss is accepted (the emergency stop engaged and released).

use crate::sim::*;
use crate::world::*;
use robocar_autonomy::codes::safety as st;
use robocar_core::lidar::{CONNECTED_ALERT, LOST_ALERT};
use robocar_sim::ld06::LidarModel;

/// A piece of wall: a post 3 m across, its face `at` m east of the origin (square across
/// the car's way within 10 cm).
fn wall(at: f64) -> Obstacle {
    Obstacle::post((at + 1.5, 0.0), 1.5)
}

fn forward(_t: f64) -> Option<(f64, f64)> {
    Some((1.5, 0.0))
}

fn backward(_t: f64) -> Option<(f64, f64)> {
    Some((-0.8, 0.0))
}

fn steady(_t: f64) -> Option<(f64, f64)> {
    Some((1.0, 0.0))
}

fn said(sim: &Sim, what: &str) -> Vec<f64> {
    sim.out.alerts.iter().filter(|(_, a)| a == what).map(|(t, _)| *t).collect()
}

/// A wall across the way, which the camera has no name for: driven at 1.5 m/s by the
/// controller, the car with the lidar stands short of it; without one it drives into it
/// (as the README says: the camera does not see walls).
#[test]
fn a_wall_the_camera_cannot_see() {
    for lidar in [true, false] {
        let setup = Setup { obstacles: vec![wall(15.0)], teleop: Some(forward), lidar: lidar.then(LidarModel::default), ..Default::default() };
        let mut sim = Sim::new(setup);
        sim.run_until(20.0);
        let o = &sim.out;
        println!("a wall at 15 m, 1.5 m/s by controller, lidar {lidar}: nearest {:.2} m, touched at {:?} m/s, max {:.2} m/s", o.min_gap, o.contact_speed, o.max_speed);
        if lidar {
            assert!(o.contact_speed.is_none(), "touched the wall at {:?} m/s", o.contact_speed);
            assert!(o.min_gap > 0.15 && o.min_gap < 1.0, "stood {:.2} m short", o.min_gap);
            assert!(o.max_speed > 1.4, "drove at {:.2} m/s before it", o.max_speed);
            assert_eq!(sim.control.safety_status().state, st::STOP_OBSTACLE, "{}", sim.control.safety_status().reason);
            assert_eq!(said(&sim, CONNECTED_ALERT).len(), 1, "{:?}", sim.out.alerts);
            assert!(said(&sim, LOST_ALERT).is_empty());
        } else {
            assert!(o.contact_speed.is_some_and(|v| v > 1.0), "without the lidar the car drives into it: {:?}", o.contact_speed);
            assert!(said(&sim, CONNECTED_ALERT).is_empty());
        }
    }
}

/// Reversing at a wall 3 m behind the car: the camera sees nothing behind; the lidar does,
/// and the car stops short of it backing up.
#[test]
fn reversing_at_a_wall() {
    for lidar in [true, false] {
        let back = Obstacle::post((-3.0 - 1.5, 0.0), 1.5);
        let setup = Setup { obstacles: vec![back], teleop: Some(backward), lidar: lidar.then(LidarModel::default), ..Default::default() };
        let mut sim = Sim::new(setup);
        sim.run_until(12.0);
        let o = &sim.out;
        println!("a wall 3 m behind, reversing at 0.8 m/s, lidar {lidar}: nearest {:.2} m, touched at {:?} m/s", o.min_gap, o.contact_speed);
        if lidar {
            assert!(o.contact_speed.is_none() && o.min_gap > 0.1, "{:.2} m, {:?}", o.min_gap, o.contact_speed);
            assert!(sim.control.safety_status().reason.contains("behind"), "{}", sim.control.safety_status().reason);
        } else {
            assert!(o.contact_speed.is_some(), "without the lidar nothing behind is seen");
        }
    }
}

/// The lidar's cable out for 3 s while driving at 1 m/s: "Lidar lost.", the car stops
/// (`lost_speed` 0) within the timeout and its braking; back in, "Lidar connected." and it
/// drives on by itself. Out for good: it stands until the emergency stop is engaged and
/// released, then drives on the camera alone (as without one), and says nothing more.
#[test]
fn the_lidar_unplugged_mid_drive() {
    let setup = Setup { teleop: Some(steady), lidar: Some(LidarModel::default()), lidar_off: vec![(6.0, 9.0)], ..Default::default() };
    let mut sim = Sim::new(setup);
    sim.run_until(14.0);
    let lost = said(&sim, LOST_ALERT);
    let connected = said(&sim, CONNECTED_ALERT);
    println!("unplugged 6-9 s: lost said at {lost:?}, connected at {connected:?}");
    assert_eq!(lost.len(), 1);
    assert!(lost[0] > 6.0 && lost[0] < 6.6, "{lost:?}");
    assert_eq!(connected.len(), 2, "{connected:?}");
    assert!(connected[1] > 9.0 && connected[1] < 9.6, "{connected:?}");
    let speed = |t: f64| sim.out.trace.iter().find(|s| s.t >= t).map(|s| s.v).unwrap();
    assert!(speed(5.5) > 0.9, "driving before");
    assert!(speed(8.5).abs() < 0.01, "standing while lost: {}", speed(8.5));
    assert!(sim.out.trace.iter().filter(|s| s.t > 7.5 && s.t < 9.0).all(|s| s.safety_state == st::STOP_OBSTACLE));
    assert!(speed(13.5) > 0.9, "driving again once it is back: {}", speed(13.5));

    // Out for good: the stop engaged and released accepts the loss.
    let setup = Setup {
        teleop: Some(steady),
        lidar: Some(LidarModel::default()),
        lidar_off: vec![(6.0, 1e9)],
        events: vec![(9.0, Event::Estop(true)), (10.0, Event::Estop(false))],
        ..Default::default()
    };
    let mut sim = Sim::new(setup);
    sim.run_until(8.5);
    assert!(sim.control.safety_status().reason.starts_with("lidar lost: not driving"), "{}", sim.control.safety_status().reason);
    let view = sim.control.lidar_view(sim.instant(8.5)).unwrap();
    assert!(view.line.starts_with("!lidar unplugged: no scan for 3 s; lidar lost: not driving"), "{}", view.line);
    sim.run_until(15.0);
    let speed = |t: f64| sim.out.trace.iter().find(|s| s.t >= t).map(|s| s.v).unwrap();
    assert!(speed(14.5) > 0.9, "drives on the camera alone: {}", speed(14.5));
    assert_eq!(said(&sim, LOST_ALERT).len(), 1, "{:?}", sim.out.alerts);
    let view = sim.control.lidar_view(sim.instant(15.0)).unwrap();
    assert!(view.line.contains("driving on the camera alone"), "{}", view.line);
}

/// A lidar never plugged in with `[lidar] enabled = "auto"`: the car drives exactly as
/// without one, and nothing is said; with "on" it does not drive.
#[test]
fn never_plugged_in() {
    let mut sim = Sim::new(Setup { teleop: Some(steady), ..Default::default() });
    sim.run_until(6.0);
    assert!(sim.out.max_speed > 0.9 && sim.out.alerts.iter().all(|(_, a)| !a.contains("idar")), "{:?}", sim.out.alerts);
    assert!(sim.control.lidar_view(sim.instant(6.0)).is_none());
    let mut setup = Setup { teleop: Some(steady), ..Default::default() };
    setup.cfg.lidar.enabled = robocar_core::lidar::LidarMode::On;
    let mut sim = Sim::new(setup);
    sim.run_until(6.0);
    assert!(sim.out.max_speed < 0.01, "{}", sim.out.max_speed);
    assert!(sim.control.safety_status().reason.starts_with("lidar missing: not driving"), "{}", sim.control.safety_status().reason);
    assert_eq!(said(&sim, LOST_ALERT).len(), 1);
}
