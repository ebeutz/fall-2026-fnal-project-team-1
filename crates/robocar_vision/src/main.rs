//! `robocar-detector`: what the camera sees, and where it is.
//!
//! Subscribes:
//! - `oakd/rgb/image_raw` (sensor_msgs/Image: rgb8, bgr8, rgba8, bgra8)
//! - `oakd/stereo/depth` (sensor_msgs/Image, 16UC1 mm, aligned to the colour image)
//! - `scan` (sensor_msgs/LaserScan), `odom` (nav_msgs/Odometry): for the calibration
//! - `camera/calibration/reset` (std_msgs/String): forget the calibration and start over
//! - `track/line/reset` (std_msgs/String): forget the learnt colour of the line and learn
//!   it again from what the camera sees now (the website's recalibrate button)
//!
//! Publishes:
//! - `track/line` (robocar_interfaces/TrackLine) for every processed frame: the track's
//!   yellow centre line on the ground in the car frame (see robocar_autonomy::track_line
//!   and line_colour), found before the objects so that the navigator gets it first
//! - `detections` (robocar_interfaces/Detections) for every processed frame
//! - `detections/image` (sensor_msgs/Image, rgb8, boxes drawn) when `annotate` is true
//! - `camera/calibration` (std_msgs/String): the current calibration, every 2 s
//! - `scan/depth` (sensor_msgs/LaserScan, frame `base_link`, origin on the rear axle):
//!   obstacles above the floor and drops below it, from the stereo depth. The LD06 lidar
//!   scans one horizontal plane at its own height and misses curbs, low cones, steps
//!   down and overhangs; robocar-safety and robocar-navigator merge this with `scan`.
//!
//! Two detectors run on the newest colour frame:
//! - YOLO26n (COCO: people, vehicles, stop signs, traffic lights, animals, ...) on the
//!   Raspberry Pi 5's VideoCore VII GPU, through the yolo_vk engine (WGSL kernels on
//!   wgpu/Vulkan, Mesa v3dv). About 45 ms per frame on a Pi 5 in f16.
//! - A colour detector for traffic cones, which COCO has no class for (unless `model`
//!   is a model trained with a cone class: give its names in `class_names`).
//!
//! Each object gets a distance from the stereo depth inside its box (without depth: from
//! where its bottom meets the ground, or from its size in the image), a bearing, a
//! position in the car frame, and an `in_path` flag that robocar-safety uses to stop for
//! people.
//!
//! The camera calibrates itself (`auto_calibrate`, see robocar_autonomy::camera_calib):
//! height and tilt from the floor in the stereo depth; field of view, aim and position by
//! matching what the camera sees with the lidar. The result is saved in
//! `calibration_file` and loaded at the next start. `hfov_deg`, `camera_x`,
//! `camera_height` and `camera_pitch_deg` are only the starting values.
//!
//! The GPU model never holds up the rest (see `gpu_model`): while it loads, if it cannot
//! be loaded (no Vulkan device, missing model file) or if the GPU fails later, the node
//! logs why, keeps publishing the cone detections and `scan/depth`, and tries the model
//! again later. Without f16 shaders in the driver it runs the model in f32.
//! `Detections.inference_ms` is 0 on every frame the model did not see.

mod gpu_model;

use anyhow::{Context as _, Result};
use gpu_model::{Answer, GpuModel};
use image::{Rgb, RgbImage};
use rclrs::*;
use robocar_autonomy::camera_calib::{self, AutoCalibrator, CameraCalibration, Sample, Update};
use robocar_autonomy::depth_scan::{self, DepthScanParams};
use robocar_autonomy::lidar::{self, CarGeometry, Scan};
use robocar_autonomy::line_colour::{ColourState, LineColour, LineTracker};
use robocar_autonomy::track_line::{DepthImage, LineFix, LineParams};
use robocar_autonomy::vision::{self, BBox, ConeParams};
use robocar_nodes::{init_logging, params};
use ros_env::nav_msgs::msg::Odometry;
use ros_env::robocar_interfaces::msg::{Detection, Detections, TrackLine};
use ros_env::sensor_msgs::msg::{Image, LaserScan};
use ros_env::std_msgs::msg::String as StringMsg;
use std::collections::HashSet;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};
use yolo_vk::detect::COCO;
use yolo_vk::engine::Engine;

/// Real heights (m) used to estimate a distance from the box when there is no depth.
fn typical_height(class: &str, cone_height: f64) -> Option<f64> {
    Some(match class {
        "person" => 1.7,
        "bicycle" => 1.0,
        "car" => 1.5,
        "motorcycle" => 1.2,
        "bus" => 3.0,
        "truck" => 2.5,
        "stop sign" => 0.75,
        "traffic light" => 0.9,
        "dog" => 0.5,
        "cat" => 0.3,
        "traffic cone" | "cone" => cone_height,
        _ => return None,
    })
}

/// Objects standing on the ground, whose box bottom is where they touch it.
fn stands_on_ground(class: &str) -> bool {
    matches!(class, "person" | "bicycle" | "car" | "motorcycle" | "bus" | "truck" | "dog" | "cat" | "traffic cone" | "cone")
}

/// Lidar points in the car frame, shared between the scan callback and the worker.
type Points = Arc<Vec<(f64, f64)>>;

/// The YOLO model on the GPU.
type Yolo = GpuModel<Engine, Vec<yolo_vk::detect::Det>>;

/// The newest data, handed from the subscriptions to the worker thread.
#[derive(Default)]
struct Inbox {
    rgb: Option<Image>,
    depth: Option<(Image, Instant)>,
    /// Lidar points in the car frame, and when they arrived.
    scan: Option<(Points, Instant)>,
    /// Speed (m/s) and yaw rate (rad/s), and when they arrived.
    odom: Option<(f64, f64, Instant)>,
}

struct Settings {
    conf: f32,
    classes: Option<HashSet<String>>,
    half_band: f64,
    person_half_band: f64,
    in_path_range: f64,
    cones: bool,
    cone: ConeParams,
    cone_height: f64,
    cone_floor_check: bool,
    annotate: bool,
    max_depth_age: Duration,
    auto_calibrate: bool,
    /// Image blocks of the track's line in this frame, drawn on the annotated image.
    line_pixels: Vec<(u32, u32)>,
}

/// An object seen with stereo depth: a candidate camera/lidar match for the calibration.
struct Candidate {
    u: f64,
    v: f64,
    z: f64,
    /// Where the current calibration puts it (car frame).
    predicted: (f64, f64),
    /// Half the box's width as an angle, rad.
    half_angle: f64,
}

fn main() -> Result<()> {
    init_logging();
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("detector")?;

    let model = params::string(&node, "model", "/opt/robocar/models/yolo26n_384x640.onnx", "ONNX model (YOLO with an [1, 4+classes, N] output); empty = no GPU model")?;
    let class_names = params::string(&node, "class_names", "", "file with one class name per line for a custom model; empty = the 80 COCO classes")?;
    let f16 = params::declare(&node, "f16", true, "run the model in f16 (about 2x faster on the Pi 5 GPU); f32 is used if the driver has no f16 shaders")?;
    let conf = params::declare(&node, "conf", 0.35, "minimum score (0..1)")?;
    let classes = params::string(
        &node,
        "classes",
        "person,bicycle,car,motorcycle,bus,truck,traffic light,stop sign,dog,cat,traffic cone,cone",
        "comma-separated class names to publish; empty = all",
    )?;
    let max_rate = params::declare(&node, "max_rate", 15.0, "process at most this many frames per second")?;
    let hfov = params::declare(&node, "hfov_deg", 69.0, "starting value: horizontal field of view of the colour image (OAK-D Lite: 69)")?;
    let camera_x = params::declare(&node, "camera_x", 0.40, "starting value: camera position ahead of the rear axle (m)")?;
    let camera_height = params::declare(&node, "camera_height", 0.20, "starting value: camera height above the ground (m)")?;
    let camera_pitch = params::declare(&node, "camera_pitch_deg", 0.0, "starting value: camera tilt, + = down (deg)")?;
    let auto_calibrate = params::declare(&node, "auto_calibrate", true, "learn the camera's height, tilt, field of view, aim and position from the floor and the lidar")?;
    let calibration_file = params::string(&node, "calibration_file", "/var/lib/robocar/calibration/camera.json", "where the learnt calibration is kept between runs; empty = not kept")?;
    let lidar_x = params::declare(&node, "lidar_x", 0.25, "lidar position ahead of the rear axle (m), as for robocar-safety")?;
    let front_x = params::declare(&node, "front_x", 0.45, "front bumper ahead of the rear axle (m)")?;
    let rear_x = params::declare(&node, "rear_x", 0.10, "rear bumper behind the rear axle (m)")?;
    let half_width = params::declare(&node, "half_width", 0.15, "half the car's width (m)")?;
    let path_margin = params::declare(&node, "path_margin", 0.15, "extra width either side counted as in the path (m)")?;
    let person_margin = params::declare(&node, "person_margin", 0.45, "extra width either side for people, who move (m)")?;
    let in_path_range = params::declare(&node, "in_path_range", 4.0, "objects further ahead are never in_path (m)")?;
    let cones = params::declare(&node, "cone_detector", true, "find traffic cones by colour")?;
    let cone_hue_min = params::declare(&node, "cone_hue_min", -8.0, "cone colour: lowest hue (deg; negative wraps through red)")?;
    let cone_hue_max = params::declare(&node, "cone_hue_max", 28.0, "cone colour: highest hue (deg)")?;
    let cone_sat_min = params::declare(&node, "cone_sat_min", 0.55, "cone colour: lowest saturation (0..1)")?;
    let cone_val_min = params::declare(&node, "cone_val_min", 0.35, "cone colour: lowest brightness (0..1)")?;
    let cone_min_cells = params::declare(&node, "cone_min_cells", 8i64, "smallest cone, in 4x4-pixel cells")?;
    let cone_height = params::declare(&node, "cone_height", 0.45, "cone height for size-based distance (m)")?;
    let cone_floor_check = params::declare(&node, "cone_floor_check", true, "once the camera has found the floor, drop cone-coloured things that do not stand on it (faces, clothes, walls)")?;
    let annotate = params::declare(&node, "annotate", false, "also publish detections/image with the boxes drawn")?;
    let depth_obstacles = params::declare(&node, "depth_obstacles", true, "publish scan/depth: obstacles above and drops below the floor from the stereo depth, which the single-plane lidar misses")?;
    let depth_min_height = params::declare(&node, "depth_min_height", 0.05, "lowest obstacle above the floor (m), plus 1 cm per metre of distance")?;
    let depth_max_height = params::declare(&node, "depth_max_height", 0.6, "highest point that counts as an obstacle (m above the floor; the car's height plus margin)")?;
    let depth_max_range = params::declare(&node, "depth_max_range", 4.0, "farthest obstacle taken from the stereo depth (m)")?;
    let detect_drops = params::declare(&node, "detect_drops", true, "report steps down and ditches (ground well below the floor) as obstacles")?;
    let line_follow = params::declare(&node, "line", true, "find the track's yellow centre line and publish track/line")?;
    let line_colour_file = params::string(&node, "line_colour_file", "/var/lib/robocar/calibration/line.json", "where the learnt colour of the line is kept between runs; empty = not kept")?;
    let line_max_range = params::declare(&node, "line_max_range", 4.0, "farthest the line is looked for (m along the ground)")?;
    let line_max_gap = params::declare(&node, "line_max_gap", 1.0, "longest gap bridged between two paint marks: the gap between dashes, a worn stretch (m)")?;
    let line_max_width = params::declare(&node, "line_max_width", 0.22, "a mark wider than this is not line (m on the ground)")?;

    let det_pub = node.create_publisher::<Detections>("detections")?;
    let img_pub = node.create_publisher::<Image>("detections/image".keep_last(2))?;
    let cal_pub = node.create_publisher::<StringMsg>("camera/calibration")?;
    let depth_scan_pub = node.create_publisher::<LaserScan>("scan/depth".keep_last(2))?;
    let line_pub = node.create_publisher::<TrackLine>("track/line".keep_last(2))?;
    let reset = Arc::new(AtomicBool::new(false));
    let line_reset = Arc::new(AtomicBool::new(false));

    let inbox = Arc::new((Mutex::new(Inbox::default()), Condvar::new()));
    let _rgb_sub = {
        let inbox = inbox.clone();
        node.create_subscription("oakd/rgb/image_raw".keep_last(1), move |img: Image| {
            let (m, cv) = &*inbox;
            m.lock().unwrap().rgb = Some(img);
            cv.notify_one();
        })?
    };
    let _depth_sub = {
        let inbox = inbox.clone();
        node.create_subscription("oakd/stereo/depth".keep_last(1), move |img: Image| {
            inbox.0.lock().unwrap().depth = Some((img, Instant::now()));
        })?
    };
    let _scan_sub = {
        let inbox = inbox.clone();
        let half_width = half_width.clone();
        node.create_subscription("scan".keep_last(1), move |s: LaserScan| {
            let g = CarGeometry { half_width: half_width.get(), margin: 0.0, lidar_x: lidar_x.get(), front_x: front_x.get(), rear_x: rear_x.get() };
            let scan = Scan { angle_min: s.angle_min, angle_increment: s.angle_increment, range_min: s.range_min, range_max: s.range_max, ranges: &s.ranges };
            let pts = Arc::new(lidar::scan_points(&scan, &g));
            inbox.0.lock().unwrap().scan = Some((pts, Instant::now()));
        })?
    };
    let _odom_sub = {
        let inbox = inbox.clone();
        node.create_subscription("odom".keep_last(1), move |o: Odometry| {
            inbox.0.lock().unwrap().odom = Some((o.twist.twist.linear.x, o.twist.twist.angular.z, Instant::now()));
        })?
    };
    let _reset_sub = {
        let reset = reset.clone();
        node.create_subscription("camera/calibration/reset", move |_: StringMsg| {
            reset.store(true, Ordering::SeqCst);
        })?
    };
    let _line_reset_sub = {
        let line_reset = line_reset.clone();
        node.create_subscription("track/line/reset", move |_: StringMsg| {
            line_reset.store(true, Ordering::SeqCst);
        })?
    };

    let read = move || Settings {
        conf: conf.get().clamp(0.01, 1.0) as f32,
        classes: {
            let c = classes.get();
            let set: HashSet<String> = c.split(',').map(|s| s.trim().to_string()).filter(|s| !s.is_empty()).collect();
            (!set.is_empty()).then_some(set)
        },
        half_band: half_width.get() + path_margin.get(),
        person_half_band: half_width.get() + person_margin.get(),
        in_path_range: in_path_range.get(),
        cones: cones.get(),
        cone: ConeParams {
            hue_min: cone_hue_min.get() as f32,
            hue_max: cone_hue_max.get() as f32,
            sat_min: cone_sat_min.get() as f32,
            val_min: cone_val_min.get() as f32,
            min_cells: cone_min_cells.get().max(1) as usize,
            ..ConeParams::default()
        },
        cone_height: cone_height.get(),
        cone_floor_check: cone_floor_check.get(),
        annotate: annotate.get(),
        max_depth_age: Duration::from_millis(400),
        auto_calibrate: auto_calibrate.get(),
        line_pixels: Vec::new(),
    };

    let prior = CameraCalibration::configured(hfov.get().clamp(35.0, 120.0), camera_x.get(), camera_height.get(), camera_pitch.get());
    let cal_path = Some(calibration_file.get().to_string()).filter(|p| !p.is_empty()).map(PathBuf::from);
    let saved = cal_path.as_deref().and_then(CameraCalibration::load);
    match (&saved, &cal_path) {
        (Some(c), Some(p)) => log::info!("camera calibration from {}: {}", p.display(), c.summary()),
        _ => log::info!("camera not calibrated yet: starting from the configured values; it calibrates itself while the car runs"),
    }
    let mut calib = AutoCalibrator::new(prior, saved);

    let line_path = Some(line_colour_file.get().to_string()).filter(|p| !p.is_empty()).map(PathBuf::from);
    let saved_colour = line_path.as_deref().and_then(LineColour::load);
    match (&saved_colour, &line_path) {
        (Some(m), Some(p)) => log::info!("line colour from {}: hue {:.0}°, saturation {:.2}", p.display(), m.mean[0], m.mean[1]),
        _ => log::info!("line colour not learnt yet: it is learnt from the first frames that show a yellow line"),
    }
    let mut tracker = LineTracker::new(saved_colour, LineParams::default());
    let started = Instant::now();

    let model_path = model.get().to_string();
    let names_path = class_names.get().to_string();
    let half = f16.get();
    std::thread::Builder::new().name("detector".into()).spawn(move || {
        let names = load_names(&names_path);
        // The model loads and runs on its own thread: the cone detector and scan/depth
        // start with the first frame and go on whatever the GPU does.
        let mut model = (!model_path.is_empty())
            .then(|| GpuModel::start(move || load_engine(&model_path, half), |e: &Engine, img: &RgbImage, conf| yolo_vk::detect::detect(e, img, conf)));
        if model.is_none() {
            log::info!("no model: cone colour detector only");
        }
        let mut last = Instant::now() - Duration::from_secs(1);
        let mut stats = (0u32, 0f64, Instant::now());
        let mut last_ground = Instant::now() - Duration::from_secs(10);
        let mut last_cal_pub = Instant::now() - Duration::from_secs(10);
        let mut last_save: Option<Instant> = None;
        let mut unsaved = false;
        let mut last_cal_log = Instant::now();
        let mut last_line_save = Instant::now();
        // Line frames, their time (ms) and how many found the line, since the last log.
        let mut line_stats = (0u32, 0f64, 0u32);
        let mut frame = move || {
            // Wait for a frame newer than the last one processed, then take it.
            let (rgb, depth, scan, odom) = {
                let (m, cv) = &*inbox;
                let mut g = m.lock().unwrap();
                let deadline = Instant::now() + Duration::from_secs(2);
                while g.rgb.is_none() && Instant::now() < deadline {
                    g = cv.wait_timeout(g, Duration::from_millis(500)).unwrap().0;
                }
                (g.rgb.take(), g.depth.clone(), g.scan.clone(), g.odom)
            };

            if reset.swap(false, Ordering::SeqCst) {
                calib.reset();
                if let Some(p) = &cal_path {
                    let _ = std::fs::remove_file(p);
                }
                log::info!("camera calibration reset to the configured values; learning again");
                last_cal_pub = Instant::now() - Duration::from_secs(10);
            }
            if last_cal_pub.elapsed() >= Duration::from_secs(2) {
                last_cal_pub = Instant::now();
                let mode = if read().auto_calibrate { "automatic" } else { "fixed (auto_calibrate off)" };
                let text = format!("{mode}: {}", calib.cal.summary());
                let _ = cal_pub.publish(StringMsg { data: text });
            }
            let Some(rgb) = rgb else { return };

            let min_period = Duration::from_secs_f64(1.0 / max_rate.get().clamp(0.5, 60.0));
            if last.elapsed() < min_period {
                std::thread::sleep(min_period - last.elapsed());
            }
            last = Instant::now();
            let mut s = read();
            let depth = depth.filter(|(d, at)| at.elapsed() < s.max_depth_age && usable_depth(d));
            let cal = calib.cal;

            // The track's line first: the navigator steers by it.
            if line_reset.swap(false, Ordering::SeqCst) {
                tracker.colour.reset(started.elapsed().as_secs_f64());
                log::info!("line colour reset: learning it again from what the camera sees now");
            }
            if line_follow.get() {
                tracker.params = LineParams { max_range: line_max_range.get(), max_gap: line_max_gap.get(), max_width: line_max_width.get(), ..LineParams::default() };
                // With calibration off, the configured height and tilt are the floor.
                let line_cal = if s.auto_calibrate { cal } else { CameraCalibration { ground_fits: cal.ground_fits.max(1), ..cal } };
                let before = tracker.colour.state;
                let t = Instant::now();
                let fix = match to_rgb(&rgb) {
                    Ok(img) => {
                        let dimg = depth.as_ref().map(|(d, _)| DepthImage { data: &d.data, width: d.width as usize, height: d.height as usize, stride: (d.step / 2) as usize });
                        tracker.process(img.as_raw(), img.width() as usize, img.height() as usize, dimg, &line_cal, started.elapsed().as_secs_f64())
                    }
                    Err(_) => LineFix::default(),
                };
                let ms = t.elapsed().as_secs_f64() * 1e3;
                let now_s = started.elapsed().as_secs_f64();
                let colour = &mut tracker.colour;
                if colour.state != before && colour.state == ColourState::Learnt {
                    log::info!("{}", colour.describe(now_s));
                }
                // Saved when (re)learnt, and once a minute while it follows the light.
                if colour.dirty || (colour.state == ColourState::Learnt && last_line_save.elapsed() >= Duration::from_secs(60)) {
                    colour.dirty = false;
                    last_line_save = Instant::now();
                    if let Some(p) = &line_path {
                        if let Err(e) = colour.save(p) {
                            log::warn!("cannot save the line colour to {}: {e}", p.display());
                        }
                    }
                }
                let mut msg = TrackLine {
                    found: fix.found,
                    confidence: fix.confidence as f32,
                    x: fix.points.iter().map(|p| p.0 as f32).collect(),
                    y: fix.points.iter().map(|p| p.1 as f32).collect(),
                    offset: fix.offset as f32,
                    heading: fix.heading as f32,
                    curvature: fix.curvature as f32,
                    range: fix.range as f32,
                    segments: fix.segments as u32,
                    camera_ready: fix.camera_ready,
                    colour_state: colour.state as u8,
                    colour_progress: colour.progress() as f32,
                    colour_rgb: colour.swatch(),
                    frame_ms: ms as f32,
                    calibration: colour.describe(now_s),
                    ..Default::default()
                };
                msg.header.stamp = rgb.header.stamp.clone();
                msg.header.frame_id = "base_link".into();
                let _ = line_pub.publish(msg);
                line_stats.0 += 1;
                line_stats.1 += ms;
                line_stats.2 += fix.found as u32;
                if s.annotate {
                    s.line_pixels = fix.pixels;
                }
            }

            match process(&rgb, depth.as_ref().map(|(d, _)| d), model.as_mut(), &names, &s, &cal) {
                Ok((msg, annotated, candidates)) => {
                    stats.0 += 1;
                    stats.1 += msg.inference_ms as f64;
                    if let Err(e) = det_pub.publish(&msg) {
                        log::warn!("publish detections: {e:?}");
                    }
                    if let Some(img) = annotated {
                        let _ = img_pub.publish(img);
                    }
                    // Obstacles the single-plane lidar cannot see, once the floor is known
                    // (learnt, or the configured values when calibration is off).
                    if let (Some((d, _)), true) = (&depth, depth_obstacles.get() && (calib.cal.ground_fits > 0 || !s.auto_calibrate)) {
                        let p = DepthScanParams {
                            min_height: depth_min_height.get(),
                            max_height: depth_max_height.get(),
                            max_range: depth_max_range.get(),
                            detect_drops: detect_drops.get(),
                            ..DepthScanParams::default()
                        };
                        let stride = (d.step / 2) as usize;
                        if let Some(ds) = depth_scan::depth_scan(&d.data, d.width as usize, d.height as usize, stride, &calib.cal, &p) {
                            let mut msg = LaserScan {
                                angle_min: ds.angle_min,
                                angle_max: ds.angle_min + ds.angle_increment * (ds.ranges.len() as f32 - 1.0),
                                angle_increment: ds.angle_increment,
                                range_min: 0.05,
                                range_max: ds.range_max,
                                ranges: ds.ranges,
                                ..Default::default()
                            };
                            msg.header.stamp = d.header.stamp.clone();
                            msg.header.frame_id = "base_link".into();
                            let _ = depth_scan_pub.publish(msg);
                        }
                    }
                    if s.auto_calibrate {
                        let mut changed = Update::None;
                        // Height and tilt from the floor, about once a second.
                        if let Some((d, _)) = &depth {
                            if last_ground.elapsed() >= Duration::from_secs(1) {
                                last_ground = Instant::now();
                                let stride = (d.step / 2) as usize;
                                if let Some(g) = camera_calib::fit_ground(&d.data, d.width as usize, d.height as usize, stride, cal.hfov_deg) {
                                    changed = calib.add_ground(g);
                                }
                            }
                        }
                        // Field of view, aim and position from lidar matches, while the car is
                        // slow enough that the camera frame and the scan show the same scene.
                        let slow = odom.is_none_or(|(v, w, at)| at.elapsed() > Duration::from_secs(1) || (v.abs() < 0.4 && w.abs() < 0.25));
                        if let (Some((pts, at)), true) = (&scan, slow) {
                            if at.elapsed() < Duration::from_millis(250) {
                                for c in &candidates {
                                    if let Some(l) = camera_calib::match_lidar(pts, c.predicted, (cal.x, 0.0), c.half_angle) {
                                        let u = calib.add_sample(Sample::new(c.u, c.v, msg.image_width, msg.image_height, c.z, l));
                                        if u != Update::None {
                                            changed = u;
                                        }
                                    }
                                }
                            }
                        }
                        if changed != Update::None {
                            unsaved = true;
                            if last_cal_log.elapsed() >= Duration::from_secs(60) || changed == Update::Lidar && calib.cal.lidar_samples > 0 && cal.lidar_samples == 0 {
                                last_cal_log = Instant::now();
                                log::info!("camera calibration: {}", calib.cal.summary());
                            }
                        }
                        // Save at most every 30 s: the SD card need not be written per frame.
                        if unsaved && last_save.is_none_or(|t| t.elapsed() >= Duration::from_secs(30)) {
                            if let Some(p) = &cal_path {
                                save(&calib.cal, p);
                            }
                            last_save = Some(Instant::now());
                            unsaved = false;
                        }
                    }
                    if stats.2.elapsed() >= Duration::from_secs(30) {
                        let secs = stats.2.elapsed().as_secs_f64();
                        log::info!(
                            "{:.1} frames/s, model {:.1} ms/frame; last frame: {}",
                            stats.0 as f64 / secs,
                            stats.1 / stats.0.max(1) as f64,
                            summary(&msg)
                        );
                        if line_stats.0 > 0 {
                            log::info!(
                                "line: found in {} of {} frames, {:.1} ms/frame; {}",
                                line_stats.2,
                                line_stats.0,
                                line_stats.1 / line_stats.0 as f64,
                                tracker.colour.describe(started.elapsed().as_secs_f64())
                            );
                        }
                        line_stats = (0, 0.0, 0);
                        stats = (0, 0.0, Instant::now());
                    }
                }
                Err(e) => log::warn!("frame skipped: {e:#}"),
            }
        };
        loop {
            // A panic on one odd frame must not end this thread: the node would stay up
            // and publish nothing.
            if let Err(p) = catch_unwind(AssertUnwindSafe(&mut frame)) {
                log::error!("frame dropped after a panic: {}", gpu_model::panic_text(&*p));
                std::thread::sleep(Duration::from_millis(200));
            }
        }
    })?;

    robocar_nodes::exit_on_signal(|| {});
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

fn save(cal: &CameraCalibration, path: &Path) {
    if let Err(e) = cal.save(path) {
        log::warn!("cannot save the camera calibration to {}: {e}", path.display());
    }
}

fn load_names(path: &str) -> Vec<String> {
    if path.is_empty() {
        return COCO.iter().map(|s| s.to_string()).collect();
    }
    match std::fs::read_to_string(path) {
        Ok(t) => {
            let names: Vec<String> = t.lines().map(|l| l.trim().to_string()).filter(|l| !l.is_empty()).collect();
            log::info!("{} class names from {path}", names.len());
            names
        }
        Err(e) => {
            log::error!("class_names {path}: {e}; using the COCO names");
            COCO.iter().map(|s| s.to_string()).collect()
        }
    }
}

/// Load the model: in f16 if asked and the GPU can, else in f32. None, and why in the log,
/// if neither works.
fn load_engine(path: &str, half: bool) -> Option<Engine> {
    log::info!("loading {path} (the first start compiles the GPU kernels: about 20 s)");
    let modes: &[bool] = if half { &[true, false] } else { &[false] };
    for (i, &half) in modes.iter().enumerate() {
        let t = Instant::now();
        match try_load(path, half) {
            Ok(e) => {
                log::info!(
                    "GPU model ready: {} {}, input {:?}, {} dispatches, {:.1} s",
                    e.adapter,
                    if e.half { "f16" } else { "f32" },
                    e.input_shape,
                    e.num_dispatches(),
                    t.elapsed().as_secs_f64()
                );
                return Some(e);
            }
            // f16 shaders need a recent driver (Mesa 26.2 for the Pi 5's v3dv). Every
            // driver runs f32, about 2.5 times slower.
            Err(e) if i + 1 < modes.len() => log::warn!("{e:#}. Trying f32, which is slower (about 110 ms per frame on a Pi 5 instead of 45)"),
            Err(e) => log::error!("{e:#}. Running without the GPU model (cone colour detector only). Check that /dev/dri and a Vulkan driver are available."),
        }
    }
    None
}

/// Load the model and run it once on an empty frame, so that a GPU that cannot run it
/// fails here and not on the first camera frame. wgpu panics on validation and internal
/// errors: that is an error here too.
fn try_load(path: &str, half: bool) -> Result<Engine> {
    let load = || -> Result<Engine> {
        let e = Engine::load(path, &[], half)?;
        yolo_vk::detect::detect(&e, &RgbImage::new(64, 64), 0.5)?;
        Ok(e)
    };
    catch_unwind(AssertUnwindSafe(load))
        .unwrap_or_else(|p| Err(anyhow::anyhow!("panic: {}", gpu_model::panic_text(&*p))))
        .with_context(|| format!("load {path} in {}", if half { "f16" } else { "f32" }))
}

/// A depth image the node can read: 16UC1, with every row whole.
fn usable_depth(d: &Image) -> bool {
    let (w, h, step) = (d.width as usize, d.height as usize, d.step as usize);
    d.encoding == "16UC1" && d.is_bigendian == 0 && w > 0 && h > 0 && step >= w * 2 && d.data.len() >= step * h
}

/// The colour image as RgbImage, whatever its byte order and row padding.
fn to_rgb(img: &Image) -> Result<RgbImage> {
    let (w, h) = (img.width as usize, img.height as usize);
    let (bpp, order): (usize, [usize; 3]) = match img.encoding.as_str() {
        "rgb8" => (3, [0, 1, 2]),
        "bgr8" => (3, [2, 1, 0]),
        "rgba8" => (4, [0, 1, 2]),
        "bgra8" => (4, [2, 1, 0]),
        e => anyhow::bail!("unsupported encoding {e}"),
    };
    let step = img.step as usize;
    anyhow::ensure!(w > 0 && h > 0, "empty image");
    anyhow::ensure!(step >= w * bpp && img.data.len() >= step * h, "image data too short");
    if bpp == 3 && order == [0, 1, 2] && step == w * 3 {
        return RgbImage::from_raw(w as u32, h as u32, img.data[..w * h * 3].to_vec()).context("image size");
    }
    let mut out = Vec::with_capacity(w * h * 3);
    for y in 0..h {
        let row = &img.data[y * step..y * step + w * bpp];
        for px in row.chunks_exact(bpp) {
            out.extend(order.iter().map(|&i| px[i]));
        }
    }
    RgbImage::from_raw(w as u32, h as u32, out).context("image size")
}

struct Found {
    class: String,
    class_id: i32,
    score: f32,
    bbox: BBox,
    source: &'static str,
}

fn process(
    rgb: &Image,
    depth: Option<&Image>,
    model: Option<&mut Yolo>,
    names: &[String],
    s: &Settings,
    cal: &CameraCalibration,
) -> Result<(Detections, Option<Image>, Vec<Candidate>)> {
    let img = Arc::new(to_rgb(rgb)?);
    let (w, h) = img.dimensions();
    let mut found = Vec::new();
    // Stays 0 on a frame the model did not see (no model, still loading, failed).
    let mut inference_ms = 0.0;
    if let Some(model) = model {
        let t = Instant::now();
        match model.detect(&img, s.conf) {
            Answer::Done(dets) => {
                inference_ms = t.elapsed().as_secs_f64() * 1e3;
                for d in dets {
                    let class = names.get(d.cls).cloned().unwrap_or_else(|| format!("class{}", d.cls));
                    found.push(Found { class, class_id: d.cls as i32, score: d.score, bbox: BBox { x1: d.x1, y1: d.y1, x2: d.x2, y2: d.y2 }, source: "yolo" });
                }
            }
            Answer::NotReady => {}
            // The frame goes on without the model's objects.
            Answer::Failed(e) => log::warn!("GPU model: {e}"),
        }
    }
    if s.cones {
        for b in vision::find_cones(img.as_raw(), w as usize, h as usize, &s.cone) {
            found.push(Found { class: "traffic cone".into(), class_id: -1, score: b.score, bbox: b.bbox, source: "color" });
        }
    }
    if let Some(keep) = &s.classes {
        found.retain(|f| keep.contains(&f.class));
    }

    let focal = cal.focal_px(w);
    let mut out = Detections { header: rgb.header.clone(), image_width: w, image_height: h, inference_ms: inference_ms as f32, ..Default::default() };
    let mut candidates = Vec::new();
    for f in &found {
        let u = f.bbox.center_x() as f64;
        let from_depth = depth.and_then(|d| {
            // Rows may be padded: box_depth wants a tight width.
            let dw = (d.step / 2) as usize;
            vision::box_depth(&d.data, dw, d.height as usize, &f.bbox, d.width as f32 / w as f32)
        });
        // Orange is a common colour, and the navigator steers round every cone: only what
        // stands on the floor is one. Before the floor is known, every blob is kept.
        if f.source == "color" && s.cone_floor_check && cal.ground_fits > 0 && !vision::cone_on_floor(&f.bbox, from_depth, cal, w, h) {
            continue;
        }
        // Without depth: where the box's bottom meets the ground (if it is in the image
        // and the camera knows its height and tilt), else the object's typical size.
        let (z, v) = match from_depth {
            Some(z) => (Some(z), (f.bbox.y1 + f.bbox.y2) as f64 / 2.0),
            None => {
                let bottom = f.bbox.y2 as f64;
                let on_ground = (stands_on_ground(&f.class) && bottom < h as f64 - 3.0).then(|| cal.ground_depth(bottom, w, h)).flatten();
                match on_ground {
                    Some(z) => (Some(z), bottom),
                    None => (
                        typical_height(&f.class, s.cone_height).and_then(|real| (f.bbox.height() >= 4.0).then(|| focal * real / f.bbox.height() as f64)),
                        (f.bbox.y1 + f.bbox.y2) as f64 / 2.0,
                    ),
                }
            }
        };
        let (mut x, mut y, mut dist) = (f32::NAN, f32::NAN, f32::NAN);
        let mut bearing = cal.bearing(u, w);
        let mut in_path = false;
        if let Some(z) = z {
            let (cx, cy) = cal.to_car(u, v, z, w, h);
            x = cx as f32;
            y = cy as f32;
            let fwd = cx - cal.x;
            dist = fwd.hypot(cy) as f32;
            bearing = cy.atan2(fwd);
            let band = if f.class == "person" { s.person_half_band } else { s.half_band };
            // The near edge of the object counts, not its centre.
            let half_obj = f.bbox.width() as f64 / 2.0 * z / focal;
            in_path = vision::in_path(fwd, (cy.abs() - half_obj).max(0.0), band, s.in_path_range);
            if from_depth.is_some() && f.score >= 0.5 && (0.5..=6.0).contains(&z) {
                let half_angle = (0.6 * (f.bbox.width() as f64 / 2.0 / focal).atan()).clamp(1.5f64.to_radians(), 8f64.to_radians());
                candidates.push(Candidate { u, v, z, predicted: (cx, cy), half_angle });
            }
        }
        out.detections.push(Detection {
            class_name: f.class.clone(),
            class_id: f.class_id,
            score: f.score,
            source: f.source.to_string(),
            x_min: f.bbox.x1,
            y_min: f.bbox.y1,
            x_max: f.bbox.x2,
            y_max: f.bbox.y2,
            distance: dist,
            bearing: bearing as f32,
            x,
            y,
            distance_from_depth: from_depth.is_some(),
            in_path,
        });
    }

    let annotated = s.annotate.then(|| annotate(Arc::try_unwrap(img).unwrap_or_else(|i| (*i).clone()), &out, rgb, &s.line_pixels));
    Ok((out, annotated, candidates))
}

fn annotate(mut img: RgbImage, dets: &Detections, src: &Image, line_pixels: &[(u32, u32)]) -> Image {
    let (w, h) = img.dimensions();
    // The line's blocks, in magenta (it stands out on yellow).
    for &(u, v) in line_pixels {
        if u < w && v < h {
            img.put_pixel(u, v, Rgb([255, 0, 255]));
        }
    }
    for d in &dets.detections {
        let col = if d.in_path { Rgb([255, 40, 40]) } else if d.source == "color" { Rgb([255, 140, 0]) } else { Rgb([40, 220, 90]) };
        let (x1, y1) = ((d.x_min.max(0.0) as u32).min(w - 1), (d.y_min.max(0.0) as u32).min(h - 1));
        let (x2, y2) = ((d.x_max.max(0.0) as u32).min(w - 1), (d.y_max.max(0.0) as u32).min(h - 1));
        for t in 0..2u32 {
            for x in x1..=x2 {
                img.put_pixel(x, (y1 + t).min(h - 1), col);
                img.put_pixel(x, y2.saturating_sub(t), col);
            }
            for y in y1..=y2 {
                img.put_pixel((x1 + t).min(w - 1), y, col);
                img.put_pixel(x2.saturating_sub(t), y, col);
            }
        }
        let label = if d.distance.is_finite() { format!("{} {:.1}m", d.class_name, d.distance) } else { d.class_name.clone() };
        let ty = if y1 >= 16 { y1 - 16 } else { y1 + 3 };
        yolo_vk::detect::text(&mut img, x1, ty, &label, Rgb([255, 255, 255]), col);
    }
    Image { header: src.header.clone(), height: h, width: w, encoding: "rgb8".into(), is_bigendian: 0, step: w * 3, data: img.into_raw() }
}

fn summary(d: &Detections) -> String {
    if d.detections.is_empty() {
        return "nothing".into();
    }
    d.detections
        .iter()
        .map(|o| {
            let dist = if o.distance.is_finite() { format!(" {:.1}m", o.distance) } else { String::new() };
            format!("{}{}{}", o.class_name, dist, if o.in_path { " IN PATH" } else { "" })
        })
        .collect::<Vec<_>>()
        .join(", ")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn image(encoding: &str, width: u32, height: u32, step: u32, data: Vec<u8>) -> Image {
        Image { width, height, step, encoding: encoding.into(), data, ..Default::default() }
    }

    #[test]
    fn reads_padded_rows_and_other_byte_orders() {
        // 2x2 bgr8 with 2 bytes of padding per row.
        let data = vec![3, 2, 1, 6, 5, 4, 0, 0, 9, 8, 7, 12, 11, 10, 0, 0];
        let rgb = to_rgb(&image("bgr8", 2, 2, 8, data)).unwrap();
        assert_eq!(rgb.as_raw(), &[1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]);
        let rgba = to_rgb(&image("rgba8", 1, 1, 4, vec![1, 2, 3, 255])).unwrap();
        assert_eq!(rgba.as_raw(), &[1, 2, 3]);
        // More bytes than the image needs are ignored.
        assert_eq!(to_rgb(&image("rgb8", 1, 1, 3, vec![1, 2, 3, 4, 5])).unwrap().as_raw(), &[1, 2, 3]);
    }

    #[test]
    fn rejects_images_it_cannot_read() {
        assert!(to_rgb(&image("rgb8", 0, 0, 0, vec![])).is_err());
        assert!(to_rgb(&image("rgb8", 4, 0, 12, vec![])).is_err());
        assert!(to_rgb(&image("rgb8", 2, 2, 6, vec![0; 11])).is_err());
        assert!(to_rgb(&image("rgb8", 2, 2, 5, vec![0; 12])).is_err(), "step shorter than a row");
        assert!(to_rgb(&image("mono8", 2, 2, 2, vec![0; 4])).is_err());
        assert!(to_rgb(&image("16UC1", 2, 2, 4, vec![0; 8])).is_err());
    }

    fn settings() -> Settings {
        Settings {
            conf: 0.35,
            classes: None,
            half_band: 0.3,
            person_half_band: 0.6,
            in_path_range: 4.0,
            cones: true,
            cone: ConeParams::default(),
            cone_height: 0.45,
            cone_floor_check: true,
            annotate: true,
            max_depth_age: Duration::from_millis(400),
            auto_calibrate: true,
            line_pixels: Vec::new(),
        }
    }

    /// A 640x400 grey frame with an orange cone shape in the middle, and a depth image
    /// (width, height, step, bytes) that is `mm` everywhere.
    fn cone_frame(depth: (u32, u32, u32, usize), mm: u16) -> (Image, Image) {
        let (w, h) = (640u32, 400u32);
        let mut rgb = vec![90u8; (w * h * 3) as usize];
        for y in 200..320u32 {
            let half = (y - 200) as f32 / 120.0 * 30.0;
            for x in 280..360u32 {
                if (x as f32 + 0.5 - 320.0).abs() <= half.max(3.0) {
                    let i = ((y * w + x) * 3) as usize;
                    rgb[i..i + 3].copy_from_slice(&[250, 90, 10]);
                }
            }
        }
        let (dw, dh, step, len) = depth;
        (image("rgb8", w, h, w * 3, rgb), image("16UC1", dw, dh, step, mm.to_le_bytes().repeat(len / 2)))
    }

    #[test]
    fn a_cone_gets_its_distance_from_the_depth_in_its_box() {
        let cal = CameraCalibration::configured(69.0, 0.40, 0.20, 0.0);
        let (rgb, depth) = cone_frame((640, 400, 1280, 640 * 400 * 2), 2000);
        let (msg, annotated, candidates) = process(&rgb, Some(&depth), None, &[], &settings(), &cal).unwrap();
        assert_eq!(msg.detections.len(), 1, "{:?}", msg.detections);
        let d = &msg.detections[0];
        assert_eq!((d.class_name.as_str(), d.source.as_str(), d.class_id), ("traffic cone", "color", -1));
        assert!(d.distance_from_depth && (d.distance - 2.0).abs() < 0.05 && d.bearing.abs() < 0.03, "{d:?}");
        assert!((d.x - 2.4).abs() < 0.05 && d.y.abs() < 0.06 && d.in_path, "{d:?}");
        assert_eq!(msg.inference_ms, 0.0);
        assert!(annotated.is_some_and(|a| a.data.len() == 640 * 400 * 3) && candidates.len() == 1);
        // The same through a half-size depth image with padded rows.
        let (rgb, depth) = cone_frame((320, 200, 648, 648 * 200), 2000);
        let (msg, ..) = process(&rgb, Some(&depth), None, &[], &settings(), &cal).unwrap();
        assert!((msg.detections[0].distance - 2.0).abs() < 0.05);
    }

    #[test]
    fn once_the_floor_is_known_a_cone_must_stand_on_it() {
        // The camera is 20 cm up and level, and has found the floor in the depth image.
        let cal = CameraCalibration { ground_fits: 3, ..CameraCalibration::configured(69.0, 0.40, 0.20, 0.0) };
        let cones = |mm: u16, s: &Settings, cal: &CameraCalibration| {
            let (rgb, depth) = cone_frame((640, 400, 1280, 640 * 400 * 2), mm);
            process(&rgb, Some(&depth), None, &[], s, cal).unwrap().0.detections.len()
        };
        // The blob's bottom is 120 rows below the middle: at 0.78 m that is the floor.
        assert_eq!(cones(776, &settings(), &cal), 1);
        // At 2 m the same blob would be 50 cm tall with its foot 30 cm under the floor,
        // and at 0.3 m it hangs 12 cm above it: orange, but not a cone on the floor.
        assert_eq!(cones(2000, &settings(), &cal), 0);
        assert_eq!(cones(300, &settings(), &cal), 0);
        // The check can be turned off, and does nothing before the floor is known.
        assert_eq!(cones(2000, &Settings { cone_floor_check: false, ..settings() }, &cal), 1);
        assert_eq!(cones(2000, &settings(), &CameraCalibration::configured(69.0, 0.40, 0.20, 0.0)), 1);
        // Without depth the blob's bottom is taken to be on the floor (it is below the
        // horizon): the cone is kept, 0.78 m ahead.
        let (rgb, _) = cone_frame((640, 400, 1280, 640 * 400 * 2), 0);
        let (msg, ..) = process(&rgb, None, None, &[], &settings(), &cal).unwrap();
        assert!(msg.detections.len() == 1 && (msg.detections[0].x - 0.40 - 0.776).abs() < 0.03, "{:?}", msg.detections);
    }

    #[test]
    fn a_depth_image_that_does_not_fit_is_not_used() {
        let cal = CameraCalibration::configured(69.0, 0.40, 0.20, 0.0);
        assert!(usable_depth(&cone_frame((640, 400, 1280, 640 * 400 * 2), 2000).1));
        assert!(usable_depth(&cone_frame((320, 200, 648, 648 * 200), 2000).1));
        // Fewer bytes than its size says, no rows, no columns, rows shorter than its width.
        for depth in [(640, 400, 1280, 1000), (640, 0, 1280, 0), (0, 400, 0, 0), (640, 400, 2, 640 * 400 * 2)] {
            let (rgb, depth) = cone_frame(depth, 2000);
            assert!(!usable_depth(&depth), "{}x{} step {}", depth.width, depth.height, depth.step);
            // Even if such an image got as far as the detections, nothing reads past its
            // end: the distance then comes from the cone's size in the image.
            if depth.step >= depth.width * 2 {
                let (msg, ..) = process(&rgb, Some(&depth), None, &[], &settings(), &cal).unwrap();
                let d = &msg.detections[0];
                assert!(!d.distance_from_depth && d.distance.is_finite(), "{d:?}");
            }
        }
        let mut other = cone_frame((640, 400, 1280, 640 * 400 * 2), 2000).1;
        other.encoding = "mono16".into();
        assert!(!usable_depth(&other));
    }
}
