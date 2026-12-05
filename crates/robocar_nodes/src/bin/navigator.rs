//! `robocar-navigator`: follow the track's yellow centre line, going around traffic cones
//! and waiting for people. The decisions are `robocar_autonomy::follow::TrackFollower`'s;
//! this node feeds it and publishes what it decides.
//!
//! Subscribes:
//! - `track/line` (robocar_interfaces/TrackLine): the line as robocar-detector sees it
//! - `odom` (nav_msgs/Odometry): robocar-vesc (speed, to carry the line between frames)
//! - `scan` (sensor_msgs/LaserScan), `detections` (robocar_interfaces/Detections)
//! - `scan/depth` (sensor_msgs/LaserScan): obstacles the single-plane lidar misses (curbs,
//!   low cones, steps down), from the OAK-D Lite stereo depth; merged with `scan`
//! - `safety/status` (robocar_interfaces/SafetyStatus)
//! - `nav/command` (std_msgs/String): `start`, `stop`, `pause`, `resume`, `speed <m/s>`,
//!   `steering reset`
//!
//! Publishes:
//! - `cmd_vel/nav` (geometry_msgs/Twist; robocar-safety checks it before the VESC)
//! - `nav/status` (robocar_interfaces/NavStatus), 5 Hz
//!
//! The steering trim and lookahead it learns on straight line are kept in `steering_file`
//! (see robocar_autonomy::steer_cal).

use anyhow::Result;
use rclrs::*;
use robocar_autonomy::codes::nav as mode;
use robocar_autonomy::commands;
use robocar_autonomy::follow::{FollowParams, Inputs, LineObs, TrackFollower};
use robocar_autonomy::lidar::{self, CarGeometry, Scan};
use robocar_autonomy::steer_cal::SteerCal;
use robocar_autonomy::watch::PeopleWatch;
use robocar_nodes::{header, init_logging, params};
use ros_env::geometry_msgs::msg::Twist;
use ros_env::nav_msgs::msg::Odometry;
use ros_env::robocar_interfaces::msg::{Detections, NavStatus, SafetyStatus, TrackLine};
use ros_env::sensor_msgs::msg::LaserScan;
use ros_env::std_msgs::msg::String as StringMsg;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

struct Nav {
    follow: TrackFollower,
    odom_at: Option<Instant>,
    points: Option<(Vec<(f64, f64)>, Instant)>,
    depth_points: Option<(Vec<(f64, f64)>, Instant)>,
    cones: Vec<(f64, f64, Instant)>,
    safety: Option<(SafetyStatus, Instant)>,
    people: PeopleWatch,
    sent_stop: bool,
    last_mode: u8,
    last_message: String,
}

fn f32n(v: f64) -> f32 {
    v as f32
}

fn main() -> Result<()> {
    init_logging();
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("navigator")?;

    let cruise_speed = params::declare(&node, "cruise_speed", 1.0, "speed on straight line (m/s)")?;
    let min_speed = params::declare(&node, "min_speed", 0.4, "lowest speed while following (m/s)")?;
    let search_speed = params::declare(&node, "search_speed", 0.4, "speed while the line is out of sight (m/s)")?;
    let wheelbase = params::declare(&node, "wheelbase", 0.33, "wheelbase (m)")?;
    let max_steer = params::declare(&node, "max_steering", 0.26, "steering limit (rad): what the servo reaches at full lock")?;
    let lookahead_min = params::declare(&node, "lookahead_min", 0.9, "shortest pure-pursuit lookahead (m)")?;
    let lookahead_gain = params::declare(&node, "lookahead_gain", 0.4, "lookahead added per m/s of speed (s)")?;
    let lookahead_max = params::declare(&node, "lookahead_max", 2.5, "longest lookahead (m)")?;
    let decel = params::declare(&node, "decel", 0.8, "braking before the end of the line in view (m/s^2)")?;
    let accel = params::declare(&node, "accel", 0.8, "speeding up (m/s^2)")?;
    let lateral_accel = params::declare(&node, "max_lateral_accel", 1.2, "speed limit in curves (sideways, m/s^2)")?;
    let gap_time = params::declare(&node, "gap_time", 0.3, "line out of sight this long: searching (s)")?;
    let search_distance = params::declare(&node, "search_distance", 1.5, "searching this far past where the line was last seen: lost, stop (m)")?;
    let found_frames = params::declare(&node, "found_frames", 3i64, "frames in a row with the line to go on after it was lost")?;
    let line_timeout = params::declare(&node, "line_timeout", 0.6, "no track/line message for this long: the camera is not working (s)")?;
    let min_confidence = params::declare(&node, "min_confidence", 0.25, "line found with less confidence is not used (0..1)")?;
    let require_people_check = params::declare(&node, "require_people_check", true, "hold while the detector's model is not looking for people (not loaded yet, failed, camera stopped)")?;
    let avoid_distance = params::declare(&node, "avoid_distance", 1.2, "start going around obstacles this close on the line (m)")?;
    let avoid_speed = params::declare(&node, "avoid_speed", 0.5, "speed while going around (m/s)")?;
    let avoid_max_offset = params::declare(&node, "avoid_max_offset", 1.0, "a detour goes no further from the line than this (m)")?;
    let avoid_horizon = params::declare(&node, "avoid_horizon", 3.0, "how far ahead detour circles are judged (m)")?;
    let avoid_min_free = params::declare(&node, "avoid_min_free", 0.8, "a detour circle must be free this far (m)")?;
    let cone_radius = params::declare(&node, "cone_radius", 0.2, "radius of a camera-detected cone (m)")?;
    let half_width = params::declare(&node, "half_width", 0.15, "half the car's width (m)")?;
    let margin = params::declare(&node, "margin", 0.15, "clearance either side within which something on the line counts as in the way (m)")?;
    let avoid_margin = params::declare(&node, "avoid_margin", 0.25, "clearance kept either side on the way around it (m; not less than margin)")?;
    let lidar_x = params::declare(&node, "lidar_x", 0.25, "lidar position ahead of the rear axle (m)")?;
    let front_x = params::declare(&node, "front_x", 0.45, "front bumper ahead of the rear axle (m)")?;
    let rear_x = params::declare(&node, "rear_x", 0.10, "rear bumper behind the rear axle (m)")?;
    let steering_file = params::string(&node, "steering_file", "/var/lib/robocar/calibration/steering.json", "where the learnt steering trim and lookahead are kept")?;
    let learn_steering = params::declare(&node, "learn_steering", true, "learn the steering trim on straight line (false: keep the saved one, or none)")?;

    let cmd_pub = node.create_publisher::<Twist>("cmd_vel/nav")?;
    let status_pub = node.create_publisher::<NavStatus>("nav/status")?;

    let steer_path = PathBuf::from(steering_file.get().to_string());
    let saved = SteerCal::load(&steer_path);
    match saved {
        Some((trim, scale)) => log::info!("steering: trim {:.2}°, lookahead x{scale:.2} from {}", trim.to_degrees(), steer_path.display()),
        None => log::info!("steering: no saved trim in {}: learning it on the first straight stretches", steer_path.display()),
    }
    let geometry = {
        let (half_width, margin, lidar_x, front_x, rear_x) = (half_width.clone(), margin.clone(), lidar_x.clone(), front_x.clone(), rear_x.clone());
        move || CarGeometry { half_width: half_width.get(), margin: margin.get(), lidar_x: lidar_x.get(), front_x: front_x.get(), rear_x: rear_x.get() }
    };
    let follow_params = {
        let geometry = geometry.clone();
        move || FollowParams {
            cruise_speed: cruise_speed.get(),
            min_speed: min_speed.get(),
            search_speed: search_speed.get(),
            wheelbase: wheelbase.get(),
            max_steer: max_steer.get(),
            lookahead_min: lookahead_min.get(),
            lookahead_gain: lookahead_gain.get(),
            lookahead_max: lookahead_max.get(),
            decel: decel.get(),
            accel: accel.get(),
            max_lateral_accel: lateral_accel.get(),
            gap_time: gap_time.get(),
            search_distance: search_distance.get(),
            found_frames: found_frames.get().max(1) as usize,
            line_timeout: line_timeout.get(),
            min_confidence: min_confidence.get(),
            require_people_check: require_people_check.get(),
            learn_steering: learn_steering.get(),
            avoid_distance: avoid_distance.get(),
            avoid_speed: avoid_speed.get(),
            avoid_max_offset: avoid_max_offset.get(),
            avoid_horizon: avoid_horizon.get(),
            avoid_min_free: avoid_min_free.get(),
            avoid_margin: avoid_margin.get(),
            geometry: geometry(),
        }
    };

    let nav = Arc::new(Mutex::new(Nav {
        follow: TrackFollower::new(follow_params(), SteerCal::new(saved)),
        odom_at: None,
        points: None,
        depth_points: None,
        cones: Vec::new(),
        safety: None,
        people: PeopleWatch::default(),
        sent_stop: true,
        last_mode: mode::IDLE,
        last_message: String::new(),
    }));

    // The clock of the follower and the people watch.
    let started = Instant::now();
    let secs = move |t: Instant| t.duration_since(started).as_secs_f64();

    let _line = {
        let nav = nav.clone();
        node.create_subscription("track/line".keep_last(2), move |m: TrackLine| {
            let points = m.x.iter().zip(&m.y).map(|(&x, &y)| (x as f64, y as f64)).filter(|p| p.0.is_finite() && p.1.is_finite()).collect();
            // How old the frame is: the follower places the line where the car was when it was
            // taken. A stamp from another clock, or none, counts as new.
            let age = robocar_nodes::stamp_age(&m.header.stamp).filter(|a| (0.0..0.5).contains(a)).unwrap_or(0.0);
            let obs = LineObs { found: m.found, points, confidence: m.confidence as f64, camera_ready: m.camera_ready, curvature: m.curvature as f64, age };
            nav.lock().unwrap().follow.line(obs, secs(Instant::now()));
        })?
    };
    let _odom = {
        let nav = nav.clone();
        node.create_subscription("odom", move |o: Odometry| {
            let mut n = nav.lock().unwrap();
            let now = Instant::now();
            let dt = n.odom_at.map(|t| now.duration_since(t).as_secs_f64()).unwrap_or(0.0).min(0.5);
            n.odom_at = Some(now);
            n.follow.odom(o.twist.twist.linear.x, dt);
        })?
    };
    let _scan = {
        let nav = nav.clone();
        let geometry = geometry.clone();
        node.create_subscription("scan".keep_last(2), move |s: LaserScan| {
            let scan = Scan { angle_min: s.angle_min, angle_increment: s.angle_increment, range_min: s.range_min, range_max: s.range_max, ranges: &s.ranges };
            let pts = lidar::scan_points(&scan, &geometry());
            nav.lock().unwrap().points = Some((pts, Instant::now()));
        })?
    };
    let _depth_scan = {
        let nav = nav.clone();
        let geometry = geometry.clone();
        node.create_subscription("scan/depth".keep_last(2), move |s: LaserScan| {
            let scan = Scan { angle_min: s.angle_min, angle_increment: s.angle_increment, range_min: s.range_min, range_max: s.range_max, ranges: &s.ranges };
            // Centred on the rear axle, not on the lidar.
            let pts = lidar::scan_points(&scan, &CarGeometry { lidar_x: 0.0, ..geometry() });
            nav.lock().unwrap().depth_points = Some((pts, Instant::now()));
        })?
    };
    let _det = {
        let nav = nav.clone();
        node.create_subscription("detections", move |d: Detections| {
            let now = Instant::now();
            let mut n = nav.lock().unwrap();
            // `inference_ms` is 0 on a frame the model did not see: nobody looked for
            // people in it.
            n.people.frame(d.inference_ms, secs(now));
            n.cones.retain(|c| now.duration_since(c.2) < Duration::from_millis(600));
            for o in &d.detections {
                if (o.class_name == "traffic cone" || o.class_name == "cone") && o.x.is_finite() && o.y.is_finite() && o.distance < 8.0 {
                    n.cones.push((o.x as f64, o.y as f64, now));
                }
            }
        })?
    };
    let _safety = {
        let nav = nav.clone();
        node.create_subscription("safety/status", move |s: SafetyStatus| nav.lock().unwrap().safety = Some((s, Instant::now())))?
    };
    let _cmd = {
        let nav = nav.clone();
        let steer_path = steer_path.clone();
        node.create_subscription("nav/command", move |m: StringMsg| {
            let mut n = nav.lock().unwrap();
            let result = commands::parse(&m.data).and_then(|c| n.follow.command(c));
            match result {
                Ok(msg) => log::info!("{}: {msg}", m.data.trim()),
                Err(e) => {
                    log::warn!("{}: {e}", m.data.trim());
                    n.last_message = e;
                }
            }
            if n.follow.steer.dirty {
                n.follow.steer.dirty = false;
                if let Err(e) = n.follow.steer.save(&steer_path) {
                    log::warn!("{}: {e}", steer_path.display());
                }
            }
        })?
    };

    let mut last_status = Instant::now() - Duration::from_secs(1);
    let mut last_save = Instant::now();
    let mut last_cycle = Instant::now();
    let _timer = node.create_timer_repeating(Duration::from_millis(50), move || {
        let now = Instant::now();
        let dt = now.duration_since(last_cycle).as_secs_f64().clamp(0.01, 0.2);
        last_cycle = now;
        let mut guard = nav.lock().unwrap();
        let n = &mut *guard;
        n.follow.params = follow_params();
        let fresh = |t: &Instant| now.duration_since(*t) < Duration::from_millis(500);
        let mut points: Vec<(f64, f64)> = n.points.as_ref().filter(|(_, t)| fresh(t)).map(|(p, _)| p.clone()).unwrap_or_default();
        if let Some((d, _)) = n.depth_points.as_ref().filter(|(_, t)| fresh(t)) {
            points.extend_from_slice(d);
        }
        // Cones are dropped when the next frame arrives, so a camera that stops would
        // leave its last ones in front of the car for good, wherever the car goes.
        for &(x, y, _) in n.cones.iter().filter(|c| now.duration_since(c.2) < Duration::from_millis(600)) {
            points.extend(lidar::obstacle_points(x, y, cone_radius.get()));
        }
        let safety = n.safety.as_ref().filter(|(_, t)| fresh(t)).map(|(s, _)| s);
        let t = secs(now);
        let inputs = Inputs {
            obstacles: &points,
            governor: safety.map(|s| s.state),
            estop: safety.is_some_and(|s| s.estop),
            people_looking: n.people.looking(t),
            people_why_not: n.people.why_not(),
        };
        let cmd = n.follow.step(&inputs, dt, t);
        match cmd {
            Some((speed, steer)) => {
                let mut tw = Twist::default();
                tw.linear.x = speed;
                tw.angular.z = steer;
                let _ = cmd_pub.publish(&tw);
                n.sent_stop = false;
            }
            None => {
                if !n.sent_stop {
                    let _ = cmd_pub.publish(Twist::default());
                    n.sent_stop = true;
                }
            }
        }
        let (m, msg) = (n.follow.mode(), n.follow.message().to_string());
        if m != n.last_mode || msg != n.last_message {
            if m != n.last_mode {
                log::info!("{} -> {}: {msg}", mode::name(n.last_mode), mode::name(m));
            } else {
                log::info!("{msg}");
            }
            n.last_mode = m;
            n.last_message = msg;
        }
        // The learnt steering: saved now and then while it changes.
        if n.follow.steer.dirty && now.duration_since(last_save) > Duration::from_secs(10) && n.follow.params.learn_steering {
            last_save = now;
            n.follow.steer.dirty = false;
            if let Err(e) = n.follow.steer.save(&steer_path) {
                log::warn!("{}: {e}", steer_path.display());
            }
        }

        if now.duration_since(last_status) >= Duration::from_millis(200) {
            last_status = now;
            let s = n.follow.status(t);
            let _ = status_pub.publish(&NavStatus {
                header: header("base_link"),
                mode: s.mode,
                line_seen: s.line_seen,
                line_offset: f32n(s.line_offset),
                line_heading: f32n(s.line_heading),
                line_curvature: f32n(s.line_curvature),
                line_range: f32n(s.line_range),
                distance: s.distance,
                speed: s.speed,
                steering: s.steering,
                cruise_speed: s.cruise_speed,
                lookahead: f32n(s.lookahead),
                steering_trim: f32n(s.steering_trim),
                steering_state: s.steering_state,
                steering_progress: f32n(s.steering_progress),
                steering_calibration: s.steering_calibration,
                message: s.message,
            });
        }
    })?;

    robocar_nodes::exit_on_signal(|| {});
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use robocar_autonomy::steer_cal::SteerState;

    #[test]
    fn codes_match_the_message() {
        assert_eq!(NavStatus::MODE_IDLE, mode::IDLE);
        assert_eq!(NavStatus::MODE_FOLLOWING, mode::FOLLOWING);
        assert_eq!(NavStatus::MODE_WAITING, mode::WAITING);
        assert_eq!(NavStatus::MODE_AVOIDING, mode::AVOIDING);
        assert_eq!(NavStatus::MODE_SEARCHING, mode::SEARCHING);
        assert_eq!(NavStatus::MODE_LOST, mode::LOST);
        assert_eq!(NavStatus::MODE_PAUSED, mode::PAUSED);
        assert_eq!(NavStatus::STEERING_LEARNING, SteerState::Learning as u8);
        assert_eq!(NavStatus::STEERING_LEARNT, SteerState::Learnt as u8);
    }
}
