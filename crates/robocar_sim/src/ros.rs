//! The simulator's ROS 2 side, for runs with the real stack: the OAK-D's two image
//! topics published in place of robocar-oakd, a stand-in for the detector's GPU model
//! where wanted, with `--line oracle` the ideal `track/line` in place of the detector's
//! line finder (which is then switched off), and ears on the topics that say what the
//! stack is doing (the navigator's and governor's statuses, the line and its colour).
//!
//! The image topics are robocar-oakd's (crates/robocar_oakd/src/main.rs and frames.rs):
//! `oakd/rgb/image_raw` (rgb8) and `oakd/stereo/depth` (16UC1, millimetres, little
//! endian, 0 = no depth), both reliable with a history of two, the depth aligned to the
//! colour camera and therefore in the colour camera's frame, stamped with the system
//! clock when the frame was taken.

use crate::camera::{Camera, CameraConfig, Frame};
use crate::geom::Vec2;
use crate::oracle::{people_seen, PathRules, SeenPerson};
use crate::track::Track;
use crate::world::World;
use rclrs::*;
use ros_env::builtin_interfaces::msg::Time;
use ros_env::geometry_msgs::msg::Twist;
use ros_env::nav_msgs::msg::Odometry;
use ros_env::robocar_interfaces::msg::{Detection, Detections, NavStatus, SafetyStatus, TrackLine};
use ros_env::sensor_msgs::msg::{Image, Joy, LaserScan};
use ros_env::std_msgs::msg::{Header, String as StringMsg};
use std::collections::{BTreeMap, VecDeque};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{sync_channel, Receiver, SyncSender, TrySendError};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

pub const RGB_TOPIC: &str = "oakd/rgb/image_raw";
pub const DEPTH_TOPIC: &str = "oakd/stereo/depth";
pub const RGB_FRAME_ID: &str = "oakd_rgb_optical_frame";
/// Where robocar-detector's output goes when the simulator stands in for its model.
pub const VISION_TOPIC: &str = "detections/vision";
/// The line finder's output.
pub const LINE_TOPIC: &str = "track/line";

pub fn nav_mode_name(mode: u8) -> &'static str {
    ["idle", "following", "waiting", "avoiding", "searching", "lost", "paused"].get(mode as usize).copied().unwrap_or("unknown")
}

pub fn safety_state_name(state: u8) -> &'static str {
    ["idle", "clear", "slow", "stop_obstacle", "stop_person", "estop", "no_scan"].get(state as usize).copied().unwrap_or("unknown")
}

/// What the navigator last said.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct NavSeen {
    pub mode: &'static str,
    pub message: String,
    pub line_seen: bool,
    pub line_offset: f64,
    pub speed: f64,
    pub steering: f64,
    pub distance: f64,
    pub steering_trim: f64,
    pub steering_learnt: bool,
}

pub fn colour_state_name(state: u8) -> &'static str {
    ["not learnt", "learning", "learnt"].get(state as usize).copied().unwrap_or("unknown")
}

/// What the line finder last said (`track/line`).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct LineSeen {
    pub found: bool,
    pub confidence: f64,
    pub offset: f64,
    pub range: f64,
    pub camera_ready: bool,
    pub colour_state: &'static str,
    pub colour_rgb: [u8; 3],
    pub calibration: String,
    pub frame_ms: f64,
}

/// What the governor last said.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct SafetySeen {
    pub state: &'static str,
    pub source: String,
    pub requested: f64,
    pub speed: f64,
    pub limit: f64,
    pub person_distance: f64,
    pub estop: bool,
    pub reason: String,
}

/// A change worth a line in the run's record.
#[derive(Debug, Clone, PartialEq)]
pub struct Heard {
    pub at: Instant,
    pub kind: &'static str,
    pub text: String,
}

/// Everything heard so far.
#[derive(Debug, Default)]
pub struct Ears {
    /// Messages received per topic.
    pub counts: BTreeMap<&'static str, u64>,
    pub nav: Option<NavSeen>,
    pub safety: Option<SafetySeen>,
    pub line: Option<LineSeen>,
    /// `track/line` messages with a line found in them.
    pub lines_found: u64,
    /// The slowest line finding of any frame, ms.
    pub line_worst_ms: f64,
    /// The last command to the motor node: speed (m/s) and steering (rad).
    pub cmd_vel: Option<(f64, f64)>,
    pub calibration: Option<String>,
    /// The last frame's detections as the stack got them: people, people in the path,
    /// cones, and the model's time for the frame, ms.
    pub detections: (usize, usize, usize, f32),
    /// The nearest return of the last depth scan, m.
    pub depth_nearest: Option<f32>,
    pub heard: Vec<Heard>,
    pub modes_seen: Vec<&'static str>,
    pub states_seen: Vec<&'static str>,
}

impl Ears {
    fn count(&mut self, topic: &'static str) {
        *self.counts.entry(topic).or_insert(0) += 1;
    }

    fn say(&mut self, kind: &'static str, text: String) {
        self.heard.push(Heard { at: Instant::now(), kind, text });
    }
}

/// One frame to take: the scene's time and the car's pose.
#[derive(Debug, Clone, Copy)]
pub struct Shot {
    pub t: f64,
    pub pos: Vec2,
    pub yaw: f64,
}

/// Counters of the camera thread.
#[derive(Debug, Default)]
pub struct CameraStats {
    pub published: AtomicU64,
    /// Frames not taken because the one before was still being rendered.
    pub skipped: AtomicU64,
    /// The longest a frame took to render and hand to the middleware, microseconds.
    pub worst_us: AtomicU64,
}

/// The running ROS side. Dropping it stops its threads.
pub struct RosSide {
    pub ears: Arc<Mutex<Ears>>,
    pub camera: Arc<CameraStats>,
    /// The stand-in model looks at frames (see [`crate::scenario::DetectorMode::Oracle`]).
    pub model_on: Arc<AtomicBool>,
    shots: Option<SyncSender<Shot>>,
    stop: Arc<AtomicBool>,
    threads: Vec<JoinHandle<()>>,
}

fn stamp_now() -> Time {
    let d = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default();
    Time { sec: d.as_secs() as i32, nanosec: d.subsec_nanos() }
}

fn image(stamp: &Time, width: usize, height: usize, encoding: &str, bytes_per_pixel: usize, data: Vec<u8>) -> Image {
    Image {
        header: Header { stamp: stamp.clone(), frame_id: RGB_FRAME_ID.to_string() },
        height: height as u32,
        width: width as u32,
        encoding: encoding.to_string(),
        is_bigendian: 0,
        step: (width * bytes_per_pixel) as u32,
        data,
    }
}

fn detection(p: &SeenPerson) -> Detection {
    Detection {
        class_name: "person".into(),
        class_id: 0,
        score: 0.9,
        source: "yolo".into(),
        x_min: p.bbox[0],
        y_min: p.bbox[1],
        x_max: p.bbox[2],
        y_max: p.bbox[3],
        distance: p.distance as f32,
        bearing: p.bearing as f32,
        x: p.x as f32,
        y: p.y as f32,
        distance_from_depth: true,
        in_path: p.in_path,
    }
}

/// The line as an ideal finder would report it from the frame taken at `pos`, `yaw`: the
/// paint the camera has in view on the floor (from the bottom of the image to 4 m, as
/// robocar-detector's `line_max_range`), gaps of up to 1 m bridged.
pub fn ideal_line(track: &Track, cfg: &CameraConfig, stamp: &Time, pos: Vec2, yaw: f64) -> TrackLine {
    let hfov = cfg.hfov_deg.to_radians();
    let half_v = ((hfov / 2.0).tan() * cfg.height as f64 / cfg.width as f64).atan();
    let down = cfg.pitch_deg.to_radians() + half_v;
    let near = if down > 0.0 { cfg.z / down.tan() } else { f64::INFINITY };
    let pts = track.seen_from(pos, yaw, Vec2 { x: cfg.x, y: cfg.y }, cfg.yaw_deg.to_radians(), hfov, near, 4.0, 1.0);
    let found = pts.len() >= 3;
    let (offset, heading, curvature) = if found { describe(&pts) } else { (0.0, 0.0, 0.0) };
    let range: f64 = pts.windows(2).map(|w| w[0].dist(w[1])).sum();
    TrackLine {
        header: Header { stamp: stamp.clone(), frame_id: "base_link".into() },
        found,
        confidence: if found { 1.0 } else { 0.0 },
        x: pts.iter().map(|p| p.x as f32).collect(),
        y: pts.iter().map(|p| p.y as f32).collect(),
        offset: offset as f32,
        heading: heading as f32,
        curvature: curvature as f32,
        range: range as f32,
        segments: found as u32,
        camera_ready: true,
        colour_state: TrackLine::COLOUR_LEARNT,
        colour_progress: 1.0,
        colour_rgb: track.color,
        frame_ms: 0.0,
        calibration: "the simulator's ideal line finder".into(),
    }
}

/// Offset at the rear axle, heading and curvature of a line given nearest point first.
fn describe(pts: &[Vec2]) -> (f64, f64, f64) {
    let far = pts.iter().position(|p| p.dist(pts[0]) >= 0.6).unwrap_or(pts.len() - 1).max(1);
    let d = pts[far] - pts[0];
    let heading = d.y.atan2(d.x);
    let offset = pts[0].y - pts[0].x * heading.tan();
    // A circle through the first point, the middle and the last within 2 m.
    let end = pts.iter().position(|p| p.dist(pts[0]) >= 2.0).unwrap_or(pts.len() - 1);
    let (a, b, c) = (pts[0], pts[end / 2], pts[end]);
    let cross = (b - a).cross(c - a);
    let curvature = if end >= 2 { 2.0 * cross / (a.dist(b) * b.dist(c) * c.dist(a)).max(1e-9) } else { 0.0 };
    (offset, heading, curvature)
}

/// What the stand-in model "saw" in the frames lately, by the frames' stamps.
type SeenFrames = Arc<Mutex<VecDeque<((i32, u32), Vec<SeenPerson>)>>>;

impl RosSide {
    /// Start publishing and listening. `oracle`: stand in for the detector's model
    /// (the detector must then publish on [`VISION_TOPIC`]). `line_oracle`: publish the
    /// line an ideal finder would see on `track/line` with every frame (the detector's
    /// own finder must then be off).
    pub fn start(world: Arc<World>, mut camera: Camera, oracle: bool, line_oracle: bool) -> Result<RosSide, String> {
        let ears: Arc<Mutex<Ears>> = Arc::default();
        let stats: Arc<CameraStats> = Arc::default();
        let model_on = Arc::new(AtomicBool::new(true));
        let stop = Arc::new(AtomicBool::new(false));
        let seen: SeenFrames = Arc::default();
        let (shot_tx, shot_rx): (SyncSender<Shot>, Receiver<Shot>) = sync_channel(1);
        type Pubs = (Publisher<Image>, Publisher<Image>, Option<Publisher<TrackLine>>);
        let (ready_tx, ready_rx) = sync_channel::<Result<Pubs, String>>(1);

        // The executor lives on its own thread; the publishers are handed out of it.
        let spin = {
            let (ears, stop, seen, model_on) = (ears.clone(), stop.clone(), seen.clone(), model_on.clone());
            std::thread::Builder::new()
                .name("ros".into())
                .spawn(move || {
                    let made = (|| -> Result<_, RclrsError> {
                        let executor = Context::default_from_env()?.create_basic_executor();
                        let node = executor.create_node("robocar_sim")?;
                        let rgb = node.create_publisher::<Image>(RGB_TOPIC.keep_last(2))?;
                        let depth = node.create_publisher::<Image>(DEPTH_TOPIC.keep_last(2))?;
                        let line = if line_oracle { Some(node.create_publisher::<TrackLine>(LINE_TOPIC.keep_last(2))?) } else { None };
                        let subs = listen(&node, &ears, oracle.then_some((seen, model_on)))?;
                        Ok((executor, rgb, depth, line, subs))
                    })();
                    match made {
                        Ok((mut executor, rgb, depth, line, _subs)) => {
                            let _ = ready_tx.send(Ok((rgb, depth, line)));
                            while !stop.load(Ordering::Relaxed) {
                                executor.spin(SpinOptions::default().timeout(Duration::from_millis(50)));
                            }
                        }
                        Err(e) => {
                            let _ = ready_tx.send(Err(format!("ROS 2 could not be started: {e}")));
                        }
                    }
                })
                .map_err(|e| e.to_string())?
        };
        let (rgb, depth, line) = ready_rx.recv().map_err(|_| "the ROS thread ended before it started".to_string())??;

        let cam = {
            let (stats, stop) = (stats.clone(), stop.clone());
            let rules = PathRules::default();
            std::thread::Builder::new()
                .name("camera".into())
                .spawn(move || {
                    while !stop.load(Ordering::Relaxed) {
                        let Ok(shot) = shot_rx.recv_timeout(Duration::from_millis(100)) else { continue };
                        let began = Instant::now();
                        let stamp = stamp_now();
                        let frame: Frame = camera.render(&world, shot.t, shot.pos, shot.yaw);
                        if oracle {
                            let view = camera.view(shot.pos, shot.yaw);
                            let people = people_seen(&world, shot.t, shot.pos, shot.yaw, &view, frame.width, frame.height, &rules);
                            let mut q = seen.lock().unwrap();
                            q.push_back(((stamp.sec, stamp.nanosec), people));
                            while q.len() > 64 {
                                q.pop_front();
                            }
                        }
                        let depth_bytes = frame.depth_le_bytes();
                        let (w, h) = (frame.width, frame.height);
                        let _ = rgb.publish(image(&stamp, w, h, "rgb8", 3, frame.rgb));
                        let _ = depth.publish(image(&stamp, w, h, "16UC1", 2, depth_bytes));
                        if let (Some(line), Some(track)) = (&line, &world.track) {
                            let _ = line.publish(ideal_line(track, &camera.cfg, &stamp, shot.pos, shot.yaw));
                        }
                        stats.published.fetch_add(1, Ordering::Relaxed);
                        stats.worst_us.fetch_max(began.elapsed().as_micros() as u64, Ordering::Relaxed);
                    }
                })
                .map_err(|e| e.to_string())?
        };
        Ok(RosSide { ears, camera: stats, model_on, shots: Some(shot_tx), stop, threads: vec![spin, cam] })
    }

    /// Take a frame now, unless the one before is still being worked on. Never blocks.
    pub fn shoot(&self, shot: Shot) {
        if let Some(tx) = &self.shots {
            if let Err(TrySendError::Full(_)) = tx.try_send(shot) {
                self.camera.skipped.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}

impl Drop for RosSide {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        self.shots = None;
        for t in self.threads.drain(..) {
            let _ = t.join();
        }
    }
}

/// The subscriptions (kept alive by the caller).
type Subs = Vec<Box<dyn std::any::Any>>;

fn listen(node: &Node, ears: &Arc<Mutex<Ears>>, oracle: Option<(SeenFrames, Arc<AtomicBool>)>) -> Result<Subs, RclrsError> {
    let mut subs: Subs = Vec::new();
    macro_rules! count {
        ($topic:literal, $ty:ty) => {{
            let e = ears.clone();
            subs.push(Box::new(node.create_subscription($topic, move |_: $ty| e.lock().unwrap().count($topic))?));
        }};
    }
    count!("scan", LaserScan);
    count!("odom", Odometry);
    count!("joy", Joy);
    count!("cmd_vel/nav", Twist);
    count!("cmd_vel/teleop", Twist);
    {
        let e = ears.clone();
        subs.push(Box::new(node.create_subscription("cmd_vel", move |t: Twist| {
            let mut e = e.lock().unwrap();
            e.count("cmd_vel");
            e.cmd_vel = Some((t.linear.x, t.angular.z));
        })?));
    }
    {
        let e = ears.clone();
        subs.push(Box::new(node.create_subscription("scan/depth", move |s: LaserScan| {
            let mut e = e.lock().unwrap();
            e.count("scan/depth");
            e.depth_nearest = s.ranges.iter().copied().filter(|r| r.is_finite() && *r >= s.range_min).min_by(f32::total_cmp);
        })?));
    }
    {
        let e = ears.clone();
        subs.push(Box::new(node.create_subscription("nav/status", move |s: NavStatus| {
            let mut e = e.lock().unwrap();
            e.count("nav/status");
            let now = NavSeen {
                mode: nav_mode_name(s.mode),
                message: s.message,
                line_seen: s.line_seen,
                line_offset: s.line_offset as f64,
                speed: s.speed,
                steering: s.steering,
                distance: s.distance,
                steering_trim: s.steering_trim as f64,
                steering_learnt: s.steering_state == NavStatus::STEERING_LEARNT,
            };
            let old = e.nav.clone();
            if old.as_ref().is_none_or(|old| old.mode != now.mode || old.message != now.message) {
                if !e.modes_seen.contains(&now.mode) {
                    e.modes_seen.push(now.mode);
                }
                e.say("nav", format!("{}: {}", now.mode, now.message));
            }
            if old.as_ref().is_none_or(|old| old.steering_learnt != now.steering_learnt) {
                e.say("steering", format!("trim {:.4} rad, {} ({})", now.steering_trim, if now.steering_learnt { "learnt" } else { "learning" }, s.steering_calibration));
            }
            e.nav = Some(now);
        })?));
    }
    {
        let e = ears.clone();
        subs.push(Box::new(node.create_subscription("track/line", move |m: TrackLine| {
            let mut e = e.lock().unwrap();
            e.count("track/line");
            e.lines_found += m.found as u64;
            e.line_worst_ms = e.line_worst_ms.max(m.frame_ms as f64);
            let now = LineSeen {
                found: m.found,
                confidence: m.confidence as f64,
                offset: m.offset as f64,
                range: m.range as f64,
                camera_ready: m.camera_ready,
                colour_state: colour_state_name(m.colour_state),
                colour_rgb: m.colour_rgb,
                calibration: m.calibration,
                frame_ms: m.frame_ms as f64,
            };
            let old = e.line.clone();
            if old.as_ref().is_none_or(|old| old.colour_state != now.colour_state) {
                e.say("line", format!("colour {}: {}", now.colour_state, now.calibration));
            }
            if old.as_ref().is_none_or(|old| old.found != now.found || old.camera_ready != now.camera_ready) {
                e.say("line", format!("{}{}", if now.found { format!("found, {:.2} m off, {:.1} m in view", now.offset, now.range) } else { "not found".into() }, if now.camera_ready { "" } else { " (camera not ready)" }));
            }
            e.line = Some(now);
        })?));
    }
    {
        let e = ears.clone();
        subs.push(Box::new(node.create_subscription("safety/status", move |s: SafetyStatus| {
            let mut e = e.lock().unwrap();
            e.count("safety/status");
            let now = SafetySeen {
                state: safety_state_name(s.state),
                source: s.source,
                requested: s.requested_speed as f64,
                speed: s.speed as f64,
                limit: s.speed_limit as f64,
                person_distance: s.person_distance as f64,
                estop: s.estop,
                reason: s.reason,
            };
            let changed = e.safety.as_ref().is_none_or(|old| old.state != now.state || old.reason != now.reason || old.source != now.source || old.estop != now.estop);
            if changed {
                if !e.states_seen.contains(&now.state) {
                    e.states_seen.push(now.state);
                }
                e.say("safety", format!("{}{}: {}", now.state, if now.source.is_empty() { String::new() } else { format!(" [{}]", now.source) }, now.reason));
            }
            e.safety = Some(now);
        })?));
    }
    {
        let e = ears.clone();
        subs.push(Box::new(node.create_subscription("camera/calibration", move |s: StringMsg| {
            let mut e = e.lock().unwrap();
            e.count("camera/calibration");
            if e.calibration.as_deref() != Some(s.data.as_str()) {
                e.say("camera", s.data.clone());
                e.calibration = Some(s.data);
            }
        })?));
    }
    {
        // The detections the stack acts on, whoever published them.
        let e = ears.clone();
        subs.push(Box::new(node.create_subscription("detections", move |d: Detections| {
            let mut e = e.lock().unwrap();
            e.count("detections");
            let people = d.detections.iter().filter(|o| o.class_name == "person").count();
            let in_path = d.detections.iter().filter(|o| o.class_name == "person" && o.in_path).count();
            let cones = d.detections.iter().filter(|o| o.class_name.contains("cone")).count();
            let now = (people, in_path, cones, d.inference_ms);
            if (now.0, now.1, now.2, now.3 > 0.0) != (e.detections.0, e.detections.1, e.detections.2, e.detections.3 > 0.0) {
                e.say("detections", format!("{people} person(s), {in_path} in the path, {cones} cone(s); model {}", if d.inference_ms > 0.0 { "looked" } else { "did not look" }));
            }
            e.detections = now;
        })?));
    }
    if let Some((seen, model_on)) = oracle {
        // The detector's own output, completed with what its model would have added.
        let e = ears.clone();
        let out = node.create_publisher::<Detections>("detections")?;
        subs.push(Box::new(node.create_subscription(VISION_TOPIC, move |mut d: Detections| {
            e.lock().unwrap().count(VISION_TOPIC);
            if model_on.load(Ordering::Relaxed) {
                let key = (d.header.stamp.sec, d.header.stamp.nanosec);
                if let Some((_, people)) = seen.lock().unwrap().iter().find(|(k, _)| *k == key) {
                    d.detections.extend(people.iter().map(detection));
                    // The model's time on the car's GPU is tens of milliseconds; any
                    // value above zero says "the model saw this frame".
                    d.inference_ms = 40.0;
                }
            }
            let _ = out.publish(d);
        })?));
    }
    Ok(subs)
}
