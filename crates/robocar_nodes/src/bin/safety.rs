//! `robocar-safety`: command mux and collision guard, between every driver and the VESC.
//!
//! Subscribes:
//! - `cmd_vel/teleop` (geometry_msgs/Twist): from robocar-teleop; wins while it is fresh
//! - `cmd_vel/nav` (geometry_msgs/Twist): from robocar-navigator
//! - `scan` (sensor_msgs/LaserScan): LD06. It scans one horizontal plane at its own
//!   height, so it misses lower and higher obstacles (curbs, low cones, steps down,
//!   overhangs).
//! - `scan/depth` (sensor_msgs/LaserScan, origin on the rear axle): those obstacles, from
//!   the OAK-D Lite stereo depth (robocar-detector). Merged with `scan` while fresh.
//! - `detections` (robocar_interfaces/Detections): robocar-detector
//! - `safety/estop` (std_msgs/Bool): true engages the emergency stop, false releases it
//!
//! Publishes:
//! - `cmd_vel` (geometry_msgs/Twist) for robocar-vesc: the chosen command with its speed
//!   limited (never its steering) so the car can stop before the nearest obstacle along
//!   its steering arc, and zero while a person is in the path or the emergency stop is on
//! - `clearance` (robocar_interfaces/Clearance): free space around the car
//! - `safety/status` (robocar_interfaces/SafetyStatus): what it is doing and why
//!
//! With nobody commanding, it publishes nothing on `cmd_vel`, so robocar-vesc's own
//! timeout stops the motor. The emergency stop holds the car (zero speed, sent
//! continuously) until it is released.

use anyhow::Result;
use rclrs::*;
use robocar_autonomy::codes::safety as st;
use robocar_autonomy::lidar::{self, CarGeometry, Scan};
use robocar_autonomy::safety::{govern, PersonLatch, SafetyParams, Situation};
use robocar_nodes::{header, init_logging, params};
use ros_env::geometry_msgs::msg::Twist;
use ros_env::robocar_interfaces::msg::{Clearance, Detections, SafetyStatus};
use ros_env::sensor_msgs::msg::LaserScan;
use ros_env::std_msgs::msg::Bool;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// The camera counts as stopped after this long without a detections message (s).
const CAMERA_QUIET: f64 = 1.0;

#[derive(Default)]
struct Inputs {
    teleop: Option<(Twist, Instant)>,
    nav: Option<(Twist, Instant)>,
    points: Option<(Vec<(f64, f64)>, Instant)>,
    /// How long the lidar took to measure the points of that scan (s): its first points
    /// are this old when it arrives.
    scan_time: f64,
    /// Obstacles from the camera's stereo depth (car frame).
    depth_points: Option<(Vec<(f64, f64)>, Instant)>,
    /// The person in the path to stop for (times in seconds since the node started).
    person: PersonLatch,
    detections_at: Option<Instant>,
    /// When the detector last looked for people: a frame its GPU model saw.
    people_checked_at: Option<Instant>,
    estop: bool,
    /// Last source that commanded, to send one zero when it goes quiet.
    last_source: &'static str,
    last_status: Option<Instant>,
    /// When a command that is not a number was last reported.
    last_bad_cmd: Option<Instant>,
}

/// Whether the detector's GPU model saw this frame, that is, whether it looked for people.
/// robocar-detector sets `inference_ms` to 0 on every frame the model did not see.
fn people_checked(d: &Detections) -> bool {
    d.inference_ms > 0.0
}

fn main() -> Result<()> {
    init_logging();
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("safety")?;

    let half_width = params::declare(&node, "half_width", 0.15, "half the car's width (m)")?;
    let margin = params::declare(&node, "margin", 0.10, "clearance kept either side of the car (m)")?;
    let lidar_x = params::declare(&node, "lidar_x", 0.25, "lidar position ahead of the rear axle (m)")?;
    let front_x = params::declare(&node, "front_x", 0.45, "front bumper ahead of the rear axle (m)")?;
    let rear_x = params::declare(&node, "rear_x", 0.10, "rear bumper behind the rear axle (m)")?;
    let wheelbase = params::declare(&node, "wheelbase", 0.33, "wheelbase (m), for the steering arc")?;
    let max_steering = params::declare(&node, "max_steering", 0.26, "steering angle the servo reaches at full lock (rad); 0 = not known")?;
    let stop_distance = params::declare(&node, "stop_distance", 0.35, "distance always kept to obstacles (m)")?;
    let decel = params::declare(&node, "decel", 1.0, "braking deceleration assumed (m/s^2)")?;
    let reaction = params::declare(&node, "reaction_time", 0.5, "delay before braking, on top of the age of the scan (s)")?;
    let max_speed = params::declare(&node, "max_speed", 3.0, "speed limit (m/s)")?;
    let max_reverse = params::declare(&node, "max_reverse", 1.0, "reverse speed limit (m/s)")?;
    let blind_speed = params::declare(&node, "blind_speed", 0.0, "speed limit without lidar data (m/s)")?;
    let min_speed = params::declare(&node, "min_speed", 0.2, "lowest speed the motor controller regulates (m/s): a limit at or below it is a stop")?;
    let max_range = params::declare(&node, "max_range", 10.0, "clearance beyond this is reported as this (m)")?;
    let scan_timeout = params::declare(&node, "scan_timeout", 0.5, "a scan older than this counts as no scan (s)")?;
    let use_depth = params::declare(&node, "use_depth", true, "also stop for the obstacles robocar-detector finds in the stereo depth (scan/depth)")?;
    let cmd_timeout = params::declare(&node, "cmd_timeout", 0.5, "a command older than this counts as none (s)")?;
    let person_stop = params::declare(&node, "person_stop_distance", 3.0, "stop for a person in the path this close (m)")?;
    let person_hold = params::declare(&node, "person_hold", 1.0, "stay stopped this long after the person leaves the path (s)")?;
    let estop_at_start = params::declare(&node, "estop_at_start", false, "start with the emergency stop engaged")?;

    let cmd_pub = node.create_publisher::<Twist>("cmd_vel")?;
    let clear_pub = node.create_publisher::<Clearance>("clearance")?;
    let status_pub = node.create_publisher::<SafetyStatus>("safety/status")?;

    let inputs = Arc::new(Mutex::new(Inputs { estop: estop_at_start.get(), ..Default::default() }));
    let started = Instant::now();
    let geometry = {
        let (half_width, margin, lidar_x, front_x, rear_x) = (half_width.clone(), margin.clone(), lidar_x.clone(), front_x.clone(), rear_x.clone());
        move || CarGeometry { half_width: half_width.get(), margin: margin.get(), lidar_x: lidar_x.get(), front_x: front_x.get(), rear_x: rear_x.get() }
    };

    let _teleop = {
        let i = inputs.clone();
        node.create_subscription("cmd_vel/teleop", move |t: Twist| i.lock().unwrap().teleop = Some((t, Instant::now())))?
    };
    let _nav = {
        let i = inputs.clone();
        node.create_subscription("cmd_vel/nav", move |t: Twist| i.lock().unwrap().nav = Some((t, Instant::now())))?
    };
    let _scan = {
        let i = inputs.clone();
        let geometry = geometry.clone();
        node.create_subscription("scan".keep_last(2), move |s: LaserScan| {
            let scan = Scan { angle_min: s.angle_min, angle_increment: s.angle_increment, range_min: s.range_min, range_max: s.range_max, ranges: &s.ranges };
            let pts = lidar::scan_points(&scan, &geometry());
            let mut g = i.lock().unwrap();
            g.points = Some((pts, Instant::now()));
            g.scan_time = if s.scan_time.is_finite() { (s.scan_time as f64).clamp(0.0, 1.0) } else { 0.1 };
        })?
    };
    let _depth_scan = {
        let i = inputs.clone();
        let geometry = geometry.clone();
        node.create_subscription("scan/depth".keep_last(2), move |s: LaserScan| {
            if !use_depth.get() {
                return;
            }
            let scan = Scan { angle_min: s.angle_min, angle_increment: s.angle_increment, range_min: s.range_min, range_max: s.range_max, ranges: &s.ranges };
            // Centred on the rear axle, not on the lidar.
            let pts = lidar::scan_points(&scan, &CarGeometry { lidar_x: 0.0, ..geometry() });
            i.lock().unwrap().depth_points = Some((pts, Instant::now()));
        })?
    };
    let _det = {
        let i = inputs.clone();
        node.create_subscription("detections", move |d: Detections| {
            let nearest = d
                .detections
                .iter()
                .filter(|o| o.class_name == "person" && o.in_path && o.distance.is_finite())
                .map(|o| o.distance as f64)
                .fold(f64::INFINITY, f64::min);
            let mut g = i.lock().unwrap();
            let now = Instant::now();
            g.detections_at = Some(now);
            // The detector publishes every frame, also while its GPU model is loading or
            // has failed: only the cone colours were looked at then (`inference_ms` is 0).
            // Such a frame does not show the path clear of people. For the person latch
            // it is no frame at all, so a person seen before stays held, as with a camera
            // that stopped.
            if people_checked(&d) {
                g.people_checked_at = Some(now);
                g.person.frame(nearest.is_finite().then_some(nearest), now.duration_since(started).as_secs_f64());
            }
        })?
    };
    let _estop = {
        let i = inputs.clone();
        node.create_subscription("safety/estop", move |b: Bool| {
            let mut g = i.lock().unwrap();
            if g.estop != b.data {
                if b.data {
                    log::warn!("EMERGENCY STOP engaged");
                } else {
                    log::info!("emergency stop released");
                    // The way out when the camera died with a person in view: whoever
                    // releases the stop has looked. A camera that still runs and still
                    // sees them keeps the car stopped.
                    if g.person.waiting_for_camera(started.elapsed().as_secs_f64(), CAMERA_QUIET) {
                        log::warn!("releasing the stop for a person the camera can no longer confirm");
                        g.person.clear();
                    }
                }
            }
            g.estop = b.data;
        })?
    };

    let _timer = node.create_timer_repeating(Duration::from_millis(50), move || {
        let mut g = inputs.lock().unwrap();
        let now = Instant::now();
        let fresh = |t: Instant, timeout: f64| now.duration_since(t).as_secs_f64() <= timeout;
        let geo = geometry();
        let range = max_range.get();

        let (mut cmd, source) = match (&g.teleop, &g.nav) {
            (Some((t, at)), _) if fresh(*at, cmd_timeout.get()) => (Some(t.clone()), "teleop"),
            (_, Some((t, at))) if fresh(*at, cmd_timeout.get()) => (Some(t.clone()), "nav"),
            _ => (None, ""),
        };
        // A speed or steering angle that is not a number (a bug upstream) is nothing to
        // follow: a NaN steering angle has no arc to check and would put the servo at one
        // end. Stop instead.
        if let Some(c) = &mut cmd {
            if !c.linear.x.is_finite() || !c.angular.z.is_finite() {
                if g.last_bad_cmd.is_none_or(|t| now.duration_since(t) >= Duration::from_secs(2)) {
                    log::warn!("{source} commanded speed {} and steering {}: not numbers, stopping", c.linear.x, c.angular.z);
                    g.last_bad_cmd = Some(now);
                }
                *c = Twist::default();
            }
        }

        // The lidar plane plus what the stereo depth sees above and below it. Without the
        // lidar there is no scan: the camera alone does not see the sides and the rear.
        let depth_fresh = g.depth_points.as_ref().filter(|(_, at)| fresh(*at, scan_timeout.get()));
        let depth: &[(f64, f64)] = depth_fresh.map(|(p, _)| p.as_slice()).unwrap_or(&[]);
        let merged: Option<Vec<(f64, f64)>> =
            g.points.as_ref().filter(|(_, at)| fresh(*at, scan_timeout.get())).map(|(p, _)| p.iter().chain(depth).copied().collect());
        let points = merged.as_ref();
        // How long ago the oldest of these points was measured: the car has driven on
        // since, so the obstacles are nearer than the points say.
        let since = |at: Instant| now.duration_since(at).as_secs_f64();
        let age = g.points.as_ref().map_or(0.0, |(_, at)| since(*at) + g.scan_time).max(depth_fresh.map_or(0.0, |(_, at)| since(*at)));
        let steer = cmd.as_ref().map(|c| c.angular.z).unwrap_or(0.0);
        // The circle asked for, and the one the car will drive if the servo cannot turn
        // that far: free on both, or not free.
        let circles = lidar::curvatures(steer, max_steering.get(), wheelbase.get());
        let clearance = points.map(|p| lidar::clearance(p, &geo, range));
        let arc = points.map(|p| circles.iter().map(|&k| lidar::free_along_arc(p, k, &geo, range)).fold(range, f64::min));
        // Backing up, the car follows the same circle the other way.
        let behind = points.map(|p| circles.iter().map(|&k| lidar::free_behind_arc(p, k, &geo, range)).fold(range, f64::min));

        // Held until the camera shows the path clear for `person_hold`: a camera that
        // stops sending frames has not seen the person leave.
        let now_s = now.duration_since(started).as_secs_f64();
        let person = g.person.person(person_hold.get());
        let person_unconfirmed = g.person.waiting_for_camera(now_s, CAMERA_QUIET);
        let situation = Situation {
            free_ahead: arc,
            free_behind: behind,
            // Seen in the path and then not at all: they can be anywhere by now.
            person_in_path: if person_unconfirmed { Some(0.0) } else { person },
            estop: g.estop,
            age,
            person_age: g.person.age(now_s),
        };
        let p = SafetyParams {
            stop_distance: stop_distance.get(),
            decel: decel.get(),
            reaction_time: reaction.get(),
            max_speed: max_speed.get(),
            max_reverse: max_reverse.get(),
            blind_speed: blind_speed.get(),
            min_speed: min_speed.get(),
        };
        let requested = cmd.as_ref().map(|c| c.linear.x).unwrap_or(0.0);
        let d = govern(requested, &situation, &p, person_stop.get());

        match (&cmd, g.estop) {
            (Some(c), _) => {
                let mut out = c.clone();
                out.linear.x = d.speed;
                let _ = cmd_pub.publish(&out);
                g.last_source = source;
            }
            (None, true) => {
                let _ = cmd_pub.publish(Twist::default());
            }
            (None, false) => {
                if !g.last_source.is_empty() {
                    // The driver went quiet: one zero, then silence (VESC timeout).
                    let _ = cmd_pub.publish(Twist::default());
                    g.last_source = "";
                }
            }
        }

        // Status and clearance at 10 Hz.
        if g.last_status.is_some_and(|t| now.duration_since(t) < Duration::from_millis(100)) {
            return;
        }
        g.last_status = Some(now);
        if let Some(c) = clearance {
            let _ = clear_pub.publish(&Clearance {
                header: header("base_link"),
                front: c.front as f32,
                rear: c.rear as f32,
                left: c.left as f32,
                right: c.right as f32,
                arc: arc.unwrap_or(range) as f32,
                nearest: c.nearest as f32,
                nearest_angle: c.nearest_angle as f32,
            });
        }
        let camera_ok = g.detections_at.is_some_and(|t| fresh(t, CAMERA_QUIET));
        let people_ok = g.people_checked_at.is_some_and(|t| fresh(t, CAMERA_QUIET));
        let reason = match d.state {
            st::STOP_PERSON if person_unconfirmed => format!(
                "person last seen {:.1} m ahead, then the camera stopped: holding (engage and release the emergency stop to go on)",
                person.unwrap_or(f64::NAN)
            ),
            st::STOP_PERSON => format!("person {:.1} m ahead in the path", person.unwrap_or(f64::NAN)),
            st::STOP_OBSTACLE if requested < 0.0 => format!("obstacle {:.2} m behind", behind.unwrap_or(0.0)),
            st::SLOW if requested < 0.0 => format!("obstacle {:.1} m behind: limited to {:.2} m/s", behind.unwrap_or(0.0), d.limit),
            st::STOP_OBSTACLE => format!("obstacle {:.2} m ahead", arc.unwrap_or(0.0)),
            st::SLOW if person.is_some() => {
                format!("person {:.1} m and obstacle {:.1} m ahead: limited to {:.2} m/s", person.unwrap_or(f64::NAN), arc.unwrap_or(0.0), d.limit)
            }
            st::SLOW => format!("obstacle {:.1} m ahead: limited to {:.2} m/s", arc.unwrap_or(0.0), d.limit),
            st::NO_SCAN => "no lidar scan".to_string(),
            st::ESTOP => "emergency stop".to_string(),
            _ if !camera_ok => "camera detections unavailable: people are not checked".to_string(),
            _ if !people_ok => "the camera's GPU model is not running: people are not checked".to_string(),
            _ => String::new(),
        };
        let _ = status_pub.publish(&SafetyStatus {
            header: header("base_link"),
            state: d.state,
            source: source.to_string(),
            requested_speed: requested as f32,
            speed: d.speed as f32,
            speed_limit: d.limit as f32,
            person_distance: person.map(|v| v as f32).unwrap_or(f32::NAN),
            estop: g.estop,
            reason,
        });
    })?;

    robocar_nodes::exit_on_signal(|| {});
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_match_the_message() {
        assert_eq!(SafetyStatus::STATE_IDLE, st::IDLE);
        assert_eq!(SafetyStatus::STATE_CLEAR, st::CLEAR);
        assert_eq!(SafetyStatus::STATE_SLOW, st::SLOW);
        assert_eq!(SafetyStatus::STATE_STOP_OBSTACLE, st::STOP_OBSTACLE);
        assert_eq!(SafetyStatus::STATE_STOP_PERSON, st::STOP_PERSON);
        assert_eq!(SafetyStatus::STATE_ESTOP, st::ESTOP);
        assert_eq!(SafetyStatus::STATE_NO_SCAN, st::NO_SCAN);
    }

    #[test]
    fn a_frame_the_model_did_not_see_does_not_show_the_path_clear() {
        use robocar_autonomy::safety::PersonLatch;
        // What the detections subscription does with each frame.
        fn feed(latch: &mut PersonLatch, inference_ms: f32, person: Option<f64>, now: f64) {
            let d = Detections { inference_ms, ..Default::default() };
            if people_checked(&d) {
                latch.frame(person, now);
            }
        }
        let mut latch = PersonLatch::default();
        feed(&mut latch, 45.0, Some(2.0), 0.0);
        // The GPU model fails: frames keep coming at 15 Hz, with the cones only.
        for i in 1..=45 {
            feed(&mut latch, 0.0, None, i as f64 / 15.0);
        }
        assert_eq!(latch.person(1.0), Some(2.0), "nobody has looked for the person since");
        assert!(latch.waiting_for_camera(3.0, CAMERA_QUIET));
        // The model is back and sees the path clear for longer than person_hold.
        for i in 0..=20 {
            feed(&mut latch, 45.0, None, 3.0 + i as f64 / 15.0);
        }
        assert_eq!(latch.person(1.0), None);
        assert!(!latch.waiting_for_camera(4.4, CAMERA_QUIET));
    }
}
