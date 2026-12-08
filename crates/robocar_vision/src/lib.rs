//! What the phone's camera sees, and where it is (was the `robocar-detector` ROS node).
//!
//! The app hands every camera frame (upright RGB) to `Detector::process`, which returns
//! the objects in it as `robocar_core::msgs::Detections`. Two detectors run on the frame:
//! - LibreYOLO9t, a YOLOv9-T (COCO: people, vehicles, stop signs, traffic lights, animals,
//!   ...), with TensorFlow Lite on the phone and tract on any other machine (see `engine`
//!   and `yolo`).
//! - A colour detector for traffic cones, which COCO has no class for (unless the model is
//!   one trained with a cone class: give its names in `class_names`).
//!
//! Each object gets a distance, a bearing, a position in the car frame and an `in_path`
//! flag that the safety governor uses to stop for people. The phone has no stereo depth
//! and the car no lidar any more, so the distance comes from where the box's bottom meets
//! the ground (the camera's height and tilt known) and from the object's typical size,
//! each with its error, combined by `robocar_autonomy::camera_range` (which says how, and
//! why a far person is no longer brought near by a small tilt error). Each object also
//! says how well its distance is known and how it was found.
//!
//! The tilt for the distances is the one learnt while the car stands still (gravity is
//! then gravity alone), corrected for the slope it stands on when the car knows it, and
//! held while it drives: the phone is rigidly mounted, and driving, the measured gravity
//! leans with every acceleration (atan(a/g): 2 m/s² is 11°; braking makes everything look
//! nearer, speeding up further). Until the car has stood still, the phone's gravity, with
//! a larger error; without one, `camera_pitch_deg`.
//! For the same reason the camera no longer calibrates itself from the floor in the depth
//! image and from lidar matches, and there is no `scan/depth` (obstacles and drops from
//! the depth) either. What it needs comes from the phone instead: the field of view from
//! the camera's characteristics, the tilt from gravity (`CameraPose`); the height, the
//! position and the aim from the config.
//!
//! The model never holds up the rest (see `model`): while it loads, if it cannot be
//! loaded or if it fails later, the detector says why (`model_status`), keeps finding
//! cones, and tries the model again later. `Detections::inference_ms` is 0 on every frame
//! the model did not see.
//!
//! In the dark the detector works as in daylight, on purpose. The phone's camera keeps the
//! picture bright with ISO (noise) rather than long exposures (smear), and lights the torch
//! when it is dark (robocar_android's camera); how dark it is goes to the car separately
//! (`robocar_core::msgs::Lighting`), whose driving policy slows down or waits. Here,
//! simulated night pictures (1/32, 1/128 and 1/512 of the light, shot and read noise,
//! gain capped at 32x) of two street photos kept the people's scores within about 0.1 of
//! daylight down to 1/128, and lost almost everything at 1/512; brightening the picture
//! before the model (a gamma lift to mean 0.4) found nothing more. So:
//! - `conf` is not lowered in the dark: noisy pictures then add false people (each one
//!   stops the car) for few real ones, and too dark is better handled by driving slowly
//!   or not at all than by guessing;
//! - nor raised, which would only lose the people that are still found;
//! - the picture is not brightened for the model.
//!
//! Under orange street lamps (sodium) the whole picture can turn orange: watch the cone
//! colour detector for false cones on the first night drive (`cone_sat_min` is the knob).

pub mod engine;
pub mod model;
pub mod yolo;

use image::RgbImage;
use model::{Answer, Model, Status};
use robocar_autonomy::camera_calib::CameraCalibration;
use robocar_autonomy::camera_range::{self, Optics, RangeMethod, Seen};
use robocar_autonomy::vision::{self, BBox, ConeParams};
use robocar_core::msgs::{Detection, Detections};
use serde::{Deserialize, Serialize};
use std::collections::HashSet;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};

/// The `[detector]` table of robocar.toml.
#[derive(Deserialize, Serialize, Clone, Debug, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct DetectorConfig {
    /// Minimum score (0..1) of the model's objects.
    pub conf: f32,
    /// Class names to report; empty = all.
    pub classes: Vec<String>,
    /// File with one class name per line, for a custom model; empty = the 80 COCO classes.
    pub class_names: String,
    /// What runs the model on the phone (see `Accelerator`).
    pub accelerator: Accelerator,
    /// CPU threads for the model when it runs on the CPU (TensorFlow Lite's XNNPACK on the
    /// phone, tract elsewhere).
    pub threads: usize,
    /// Process at most this many frames per second.
    pub max_rate: f64,
    /// Horizontal field of view of the upright image, deg: used when the camera does not
    /// report its own (`CameraPose::hfov_deg`).
    pub hfov_deg: f64,
    /// Camera position ahead of the rear axle, m.
    pub camera_x: f64,
    /// Camera height above the ground, m.
    pub camera_height: f64,
    /// Where the camera points: + = left of straight ahead, deg.
    pub camera_yaw_deg: f64,
    /// Camera tilt, + = down, deg: used when the phone has no gravity reading
    /// (`CameraPose::pitch_deg`).
    pub camera_pitch_deg: f64,
    /// Added to the tilt the phone measures, deg (+ = down): the lens's own tilt in the
    /// phone, which gravity cannot see. From the distance check (README, First drive).
    pub tilt_offset_deg: f64,
    /// Half the car's width, m.
    pub half_width: f64,
    /// Extra width either side counted as in the path, m.
    pub path_margin: f64,
    /// Extra width either side for people, who move, m.
    pub person_margin: f64,
    /// Objects further ahead are never in the path, m.
    pub in_path_range: f64,
    /// Find traffic cones by colour.
    pub cone_detector: bool,
    /// Cone colour: lowest hue (deg; negative wraps through red), highest hue,
    /// lowest saturation and brightness (0..1).
    pub cone_hue_min: f32,
    pub cone_hue_max: f32,
    pub cone_sat_min: f32,
    pub cone_val_min: f32,
    /// Smallest cone, in 4x4-pixel cells.
    pub cone_min_cells: usize,
    /// Cone height, for the distance from its size, m.
    pub cone_height: f64,
    /// While the phone measures the tilt, drop cone-coloured things that do not stand on
    /// the floor (faces, clothes, walls).
    pub cone_floor_check: bool,
}

impl Default for DetectorConfig {
    fn default() -> Self {
        DetectorConfig {
            conf: 0.35,
            classes: ["person", "bicycle", "car", "motorcycle", "bus", "truck", "traffic light", "stop sign", "dog", "cat", "traffic cone", "cone"]
                .map(String::from)
                .to_vec(),
            class_names: String::new(),
            accelerator: Accelerator::Auto,
            threads: 4,
            max_rate: 15.0,
            hfov_deg: 66.0,
            camera_x: 0.40,
            camera_height: 0.20,
            camera_yaw_deg: 0.0,
            camera_pitch_deg: 0.0,
            tilt_offset_deg: 0.0,
            half_width: 0.15,
            path_margin: 0.15,
            person_margin: 0.45,
            in_path_range: 4.0,
            cone_detector: true,
            cone_hue_min: -8.0,
            cone_hue_max: 28.0,
            cone_sat_min: 0.55,
            cone_val_min: 0.35,
            cone_min_cells: 8,
            cone_height: 0.45,
            cone_floor_check: true,
        }
    }
}

/// What runs the model on the phone: `"auto"` tries the NPU/TPU (TensorFlow Lite's NNAPI
/// delegate), then the GPU delegate, then the CPU. Elsewhere tract always runs it on the
/// CPU.
#[derive(Deserialize, Serialize, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum Accelerator {
    #[default]
    Auto,
    Npu,
    Gpu,
    Cpu,
}

/// What the phone knows about its camera for this frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CameraPose {
    /// Horizontal field of view of the upright image, deg (from the camera's focal length
    /// and sensor size).
    pub hfov_deg: Option<f64>,
    /// Camera tilt from gravity, + = down, deg.
    pub pitch_deg: Option<f64>,
    /// How long the car has stood still, s (0 while it moves); None: not known (no wheel
    /// speeds). See `robocar_core::msgs::CameraGround`.
    pub standing_s: Option<f64>,
    /// The slope the car is on, rise over run, + uphill ahead; None: not known.
    pub grade: Option<f64>,
}

/// How long the gravity tilt is smoothed: the car shakes, brakes and accelerates, the
/// mount does not move.
const PITCH_SMOOTHING: Duration = Duration::from_secs(1);
/// A gravity tilt older than this gives way to the configured one.
const PITCH_MAX_AGE: Duration = Duration::from_secs(2);
/// The tilt is learnt once the car has stood still this long, s: the phone's gravity
/// estimate has settled after the last braking by then (Android's gravity sensor within a
/// fraction of a second; the accelerometer's own 1 s low-pass on a phone without one, to
/// a seventh of what the braking did).
const STAND_SETTLE: f64 = 2.0;
/// σ of the ground ahead not being the plane the car stands on (a crown, a dip), deg.
const TERRAIN_SIGMA_DEG: f64 = 0.5;
/// σ of `camera_height` (measured to a centimetre; the car squats and pitches a little), m.
const HEIGHT_SIGMA: f64 = 0.012;
/// σ of the focal length, relative: from the camera's own lens data (focus breathing,
/// distortion), else configured.
const FOCAL_SIGMA_CAMERA: f64 = 0.02;
const FOCAL_SIGMA_CONFIGURED: f64 = 0.08;
/// A box edge this near the picture's edge is cut by it, pixels.
const EDGE: f32 = 3.0;

/// Where the tilt in use comes from, and so how well it is known.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TiltSource {
    /// `camera_pitch_deg`: the phone has no gravity reading.
    Configured,
    /// The phone's gravity, smoothed; the car's motion not known (no VESC) or it has not
    /// stood still long enough yet.
    Gravity,
    /// The phone's gravity while the car drives, before it has stood still once: leans
    /// with every acceleration.
    GravityDriving,
    /// Learnt while the car stood still, held since.
    Standing,
}

impl TiltSource {
    /// σ of the tilt, deg, without the ground's own unevenness.
    pub fn sigma_deg(self) -> f64 {
        match self {
            TiltSource::Configured => 2.0,
            TiltSource::Gravity => 1.0,
            TiltSource::GravityDriving => 3.0,
            TiltSource::Standing => 0.5,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            TiltSource::Configured => "configured",
            TiltSource::Gravity => "gravity",
            TiltSource::GravityDriving => "gravity while driving",
            TiltSource::Standing => "learnt standing still",
        }
    }
}

/// Objects standing on the ground, whose box bottom is where they touch it.
fn stands_on_ground(class: &str) -> bool {
    matches!(class, "person" | "bicycle" | "car" | "motorcycle" | "bus" | "truck" | "dog" | "cat" | "traffic cone" | "cone")
}

/// The model as it runs on its own thread.
type Yolo = Model<Box<dyn engine::Engine>, Vec<yolo::Det>>;

/// An object found in the frame, before it is placed.
#[derive(Clone, Debug)]
struct Found {
    class: String,
    score: f32,
    bbox: BBox,
    /// Found by the cone colour detector (not by the model).
    by_colour: bool,
}

/// The camera geometry of one frame, and where its values came from.
#[derive(Clone, Copy, Debug)]
struct Geometry {
    cal: CameraCalibration,
    hfov_from_camera: bool,
    /// The tilt is measured (gravity, or learnt standing still), not configured.
    pitch_from_gravity: bool,
    tilt: TiltSource,
}

impl Geometry {
    /// The camera for `camera_range`, in a picture `rows` high.
    fn optics(&self, rows: u32, width: u32) -> Optics {
        Optics {
            focal_px: self.cal.focal_px(width),
            rows: rows as f64,
            height: self.cal.height,
            pitch_deg: self.cal.pitch_deg,
            sigma_pitch_deg: self.tilt.sigma_deg().hypot(TERRAIN_SIGMA_DEG),
            sigma_height: HEIGHT_SIGMA,
            sigma_focal: if self.hfov_from_camera { FOCAL_SIGMA_CAMERA } else { FOCAL_SIGMA_CONFIGURED },
        }
    }
}

/// Frames and model time since the last log line.
struct Stats {
    since: Instant,
    frames: u32,
    model_frames: u32,
    model_ms: f64,
}

/// Finds the objects in camera frames. Not shared: one thread (the app's detector loop)
/// calls `process`; the model runs on a thread of its own.
pub struct Detector {
    cfg: DetectorConfig,
    classes: Option<HashSet<String>>,
    names: Vec<String>,
    model: Option<Yolo>,
    /// Smoothed gravity tilt (deg) and the stamp of its last reading.
    pitch: Option<(f64, Instant)>,
    /// The tilt relative to the ground under the car (deg), learnt while it stood still,
    /// and the stamp of its last reading.
    standing: Option<(f64, Instant)>,
    /// Learning it in this stop (cleared when the car moves).
    learning: bool,
    /// The slope known during this stop.
    stand_grade: Option<f64>,
    /// The last frame's tilt without `tilt_offset_deg`, and where from.
    tilt: Option<(f64, TiltSource)>,
    /// The geometry of the last frame (before the first: the configured values).
    geometry: Geometry,
    /// When the last frame was processed (for `max_rate`).
    last: Option<Instant>,
    /// `wait_turn` was called for the next frame (its wait is done).
    turn_taken: bool,
    /// The model's time per frame, smoothed, ms.
    model_ms: Option<f64>,
    stats: Stats,
}

impl Detector {
    /// `model`: the model file (the .tflite on the phone, the .onnx elsewhere); None = cone
    /// colour detector only. The model loads in the background: the first frames have
    /// cones only.
    pub fn new(cfg: DetectorConfig, model: Option<PathBuf>) -> Detector {
        let cfg = usable(cfg);
        let names = load_names(&cfg.class_names);
        let classes = Some(cfg.classes.iter().map(|s| s.trim().to_string()).filter(|s| !s.is_empty()).collect::<HashSet<_>>()).filter(|s| !s.is_empty());
        let (accel, threads, count) = (cfg.accelerator, cfg.threads, names.len());
        let model = model.map(|path| Model::start(move || load_model(&path, accel, threads, count), |e, img, conf| yolo::detect(&**e, img, conf)));
        if model.is_none() {
            log::info!("no model: cone colour detector only");
        }
        let geometry = configured_geometry(&cfg, None, None);
        Detector { cfg, classes, names, model, pitch: None, standing: None, learning: false, stand_grade: None, tilt: None, geometry, last: None, turn_taken: false, model_ms: None, stats: Stats { since: Instant::now(), frames: 0, model_frames: 0, model_ms: 0.0 } }
    }

    /// Waits as long as `max_rate` asks since the previous frame. Call it before fetching
    /// the next frame, so the frame is as fresh as can be when `process` gets it (a wait
    /// after fetching it would only make it older); `process` then does not wait again.
    /// Without it, `process` waits itself.
    pub fn wait_turn(&mut self) {
        let min_period = Duration::from_secs_f64(1.0 / self.cfg.max_rate.clamp(0.5, 60.0));
        if let Some(wait) = self.last.and_then(|t| min_period.checked_sub(t.elapsed())) {
            std::thread::sleep(wait);
        }
        self.last = Some(Instant::now());
        self.turn_taken = true;
    }

    /// The objects in one frame. `rgb` is the upright image, `stamp` when it was taken.
    /// Waits as long as `max_rate` asks since the previous frame, and for the model at
    /// most a few seconds (see `model`).
    pub fn process(&mut self, rgb: &Arc<RgbImage>, stamp: Instant, pose: CameraPose) -> Detections {
        // The phone has no more frames to give than the camera makes, but the model would
        // keep its CPU or GPU busy (and warm) on every one of them.
        if !std::mem::take(&mut self.turn_taken) {
            self.wait_turn();
            self.turn_taken = false;
        }

        self.geometry = self.geometry_for(stamp, pose);
        let (w, h) = rgb.dimensions();
        let mut found = Vec::new();
        // Stays 0 on a frame the model did not see (no model, still loading, failed, or a
        // frame with no pixels, which is no reason to fail the model).
        let mut inference_ms = 0.0;
        if let Some(model) = self.model.as_mut().filter(|_| w > 0 && h > 0) {
            let t = Instant::now();
            match model.detect(rgb, self.cfg.conf.clamp(0.01, 1.0)) {
                Answer::Done(dets) => {
                    // Never 0 on a frame it saw: 0 means "nobody looked for people".
                    inference_ms = (t.elapsed().as_secs_f64() * 1e3).max(0.01);
                    for d in dets {
                        let class = self.names.get(d.cls).cloned().unwrap_or_else(|| format!("class{}", d.cls));
                        found.push(Found { class, score: d.score, bbox: BBox { x1: d.x1, y1: d.y1, x2: d.x2, y2: d.y2 }, by_colour: false });
                    }
                }
                Answer::NotReady => {}
                // The frame goes on without the model's objects.
                Answer::Failed(e) => log::warn!("model: {e}"),
            }
        }
        if self.cfg.cone_detector {
            found.extend(find_cones(rgb, &self.cfg));
        }
        if let Some(keep) = &self.classes {
            found.retain(|f| keep.contains(&f.class));
        }
        let out = Detections { stamp, width: w, height: h, inference_ms: inference_ms as f32, objects: place(&found, &self.geometry, w, h, &self.cfg) };

        if inference_ms > 0.0 {
            self.model_ms = Some(self.model_ms.map_or(inference_ms, |m| 0.9 * m + 0.1 * inference_ms));
            self.stats.model_frames += 1;
            self.stats.model_ms += inference_ms;
        }
        self.stats.frames += 1;
        if self.stats.since.elapsed() >= Duration::from_secs(30) {
            let s = &self.stats;
            let model = if s.model_frames > 0 { format!("model {:.1} ms/frame on {} frames", s.model_ms / s.model_frames as f64, s.model_frames) } else { format!("model {}", self.model_status()) };
            log::info!("{:.1} frames/s, {model}; last frame: {}", s.frames as f64 / s.since.elapsed().as_secs_f64(), summary(&out));
            self.stats = Stats { since: Instant::now(), frames: 0, model_frames: 0, model_ms: 0.0 };
        }
        out
    }

    /// The camera geometry in use, and where each value comes from, for the website.
    pub fn calibration_summary(&self) -> String {
        let g = &self.geometry;
        let c = &g.cal;
        let aim = if c.yaw_deg.abs() < 0.05 { "straight ahead".to_string() } else { format!("{:.1}° {}", c.yaw_deg.abs(), if c.yaw_deg > 0.0 { "left" } else { "right" }) };
        let offset = if g.pitch_from_gravity && self.cfg.tilt_offset_deg != 0.0 { format!(", with {:+.1}° tilt_offset_deg", self.cfg.tilt_offset_deg) } else { String::new() };
        format!(
            "field of view {:.1}° ({}), aimed {aim} (configured), {:.2} m ahead of the rear axle and {:.2} m high (configured), tilted {:.1}° {} ({}{offset}, ±{:.1}°)",
            c.hfov_deg,
            if g.hfov_from_camera { "camera" } else { "configured" },
            c.x,
            c.height,
            c.pitch_deg.abs(),
            if c.pitch_deg >= 0.0 { "down" } else { "up" },
            g.tilt.label(),
            g.tilt.sigma_deg().hypot(TERRAIN_SIGMA_DEG),
        )
    }

    /// "off (no model)", "loading", "ready: <what the engine reports>, 85 ms", "failed:
    /// ...; trying again in 20 s", "off: ...". The engine's report says which delegate runs
    /// the model (TensorFlow Lite) or how many threads (tract); the time is the model's per
    /// frame here, smoothed.
    pub fn model_status(&self) -> String {
        let Some(model) = &self.model else { return "off (no model)".into() };
        match model.status() {
            Status::Loading => "loading".into(),
            Status::Ready(on) => match self.model_ms {
                Some(ms) => format!("ready: {on}, {ms:.0} ms"),
                None => format!("ready: {on}"),
            },
            Status::Retrying(why, at) => format!("failed: {why}; trying again in {:.0} s", at.saturating_duration_since(Instant::now()).as_secs_f64()),
            Status::Off(why) => format!("off: {why}"),
        }
    }

    /// Forget the learnt values: the smoothed gravity tilt and the tilt learnt standing
    /// still, which then start afresh from the next reading (for when the phone was moved
    /// in its mount). Nothing else is learnt on the phone.
    pub fn recalibrate(&mut self) {
        self.pitch = None;
        self.standing = None;
        self.learning = false;
        self.tilt = None;
        self.geometry = configured_geometry(&self.cfg, None, None);
        log::info!("camera tilt forgotten: measuring it again");
    }

    /// New settings while running (the website's Settings page), the model kept as it is
    /// loaded: what loads it (`accelerator`, `threads`, `class_names`) takes effect only
    /// with a new `Detector` (the app's next start).
    pub fn reconfigure(&mut self, cfg: DetectorConfig) {
        let mut cfg = usable(cfg);
        (cfg.accelerator, cfg.threads, cfg.class_names) = (self.cfg.accelerator, self.cfg.threads, std::mem::take(&mut self.cfg.class_names));
        self.classes = Some(cfg.classes.iter().map(|s| s.trim().to_string()).filter(|s| !s.is_empty()).collect::<HashSet<_>>()).filter(|s| !s.is_empty());
        let hfov = self.geometry.hfov_from_camera.then_some(self.geometry.cal.hfov_deg);
        self.geometry = geometry_with(&cfg, hfov, self.tilt);
        self.cfg = cfg;
        log::info!("detector: new settings");
    }

    /// The geometry for a frame taken at `stamp`: the tilt learnt standing still if there
    /// is one, else the gravity tilt smoothed (see the crate's documentation).
    fn geometry_for(&mut self, stamp: Instant, pose: CameraPose) -> Geometry {
        let raw = pose.pitch_deg.filter(|p| p.is_finite() && (-60.0..=80.0).contains(p));
        if let Some(p) = raw {
            let smoothed = match self.pitch {
                Some((old, at)) => {
                    let dt = stamp.saturating_duration_since(at).as_secs_f64();
                    old + (1.0 - (-dt / PITCH_SMOOTHING.as_secs_f64()).exp()) * (p - old)
                }
                None => p,
            };
            self.pitch = Some((smoothed, stamp.max(self.pitch.map_or(stamp, |(_, at)| at))));
        }
        // Uphill the nose is up and gravity says the camera looks less down than it does
        // at the ground under the car: the slope's angle is added back.
        let grade = pose.grade.filter(|g| g.is_finite() && g.abs() <= 0.5);
        let standing = pose.standing_s.filter(|s| s.is_finite());
        match standing {
            Some(s) if s >= STAND_SETTLE => {
                // The car does not move: a slope known during the stop stays true.
                self.stand_grade = grade.or(self.stand_grade);
                if let Some(p) = raw {
                    let ground = p + self.stand_grade.map_or(0.0, |g| g.atan().to_degrees());
                    self.standing = Some(match self.standing {
                        Some((old, at)) if self.learning => {
                            let dt = stamp.saturating_duration_since(at).as_secs_f64();
                            (old + (1.0 - (-dt / PITCH_SMOOTHING.as_secs_f64()).exp()) * (ground - old), stamp.max(at))
                        }
                        // A new stop starts afresh: the phone may have been moved, or the
                        // last stop was on a slope not known.
                        _ => (ground, stamp),
                    });
                    self.learning = true;
                }
            }
            Some(s) => {
                self.learning = false;
                if s <= 0.0 {
                    self.stand_grade = None;
                }
            }
            None => self.learning = false,
        }
        let gravity = self.pitch.filter(|(_, at)| stamp.saturating_duration_since(*at) <= PITCH_MAX_AGE).map(|(p, _)| p);
        self.tilt = match (self.standing, gravity) {
            (Some((t, _)), _) => Some((t, TiltSource::Standing)),
            (None, Some(p)) => {
                let driving = standing.is_some_and(|s| s <= 0.0);
                Some((p + grade.map_or(0.0, |g| g.atan().to_degrees()), if driving { TiltSource::GravityDriving } else { TiltSource::Gravity }))
            }
            (None, None) => None,
        };
        geometry_with(&self.cfg, pose.hfov_deg, self.tilt)
    }
}

/// The geometry from the config, with the camera's field of view and the gravity tilt
/// where the phone has them.
fn configured_geometry(cfg: &DetectorConfig, hfov_deg: Option<f64>, pitch_deg: Option<f64>) -> Geometry {
    geometry_with(cfg, hfov_deg, pitch_deg.map(|p| (p, TiltSource::Gravity)))
}

/// The geometry from the config, with the camera's field of view where the phone has it
/// and a measured tilt (`tilt_offset_deg` is added to it) and where it comes from.
fn geometry_with(cfg: &DetectorConfig, hfov_deg: Option<f64>, tilt: Option<(f64, TiltSource)>) -> Geometry {
    let hfov = hfov_deg.filter(|f| f.is_finite() && (20.0..=150.0).contains(f));
    let tilt = tilt.filter(|(p, _)| p.is_finite());
    let pitch = tilt.map_or(cfg.camera_pitch_deg, |(p, _)| p + cfg.tilt_offset_deg);
    let cal = CameraCalibration {
        yaw_deg: cfg.camera_yaw_deg,
        // ground_depth and cone_on_floor only trust height and tilt once the Pi had fitted
        // the floor in the stereo depth. On the phone the configured height and the tilt
        // (from gravity, else configured) are all there is: they count as known.
        ground_fits: 1,
        ..CameraCalibration::configured(hfov.unwrap_or(cfg.hfov_deg).clamp(20.0, 150.0), cfg.camera_x, cfg.camera_height, pitch)
    };
    Geometry { cal, hfov_from_camera: hfov.is_some(), pitch_from_gravity: tilt.is_some(), tilt: tilt.map_or(TiltSource::Configured, |t| t.1) }
}

fn find_cones(img: &RgbImage, cfg: &DetectorConfig) -> Vec<Found> {
    let p = ConeParams {
        hue_min: cfg.cone_hue_min,
        hue_max: cfg.cone_hue_max,
        sat_min: cfg.cone_sat_min,
        val_min: cfg.cone_val_min,
        min_cells: cfg.cone_min_cells.max(1),
        ..ConeParams::default()
    };
    // Every orange patch, whatever its shape: the shape is judged once the parts of one
    // cone are put together.
    let any = ConeParams { min_cells: 1, min_fill: 0.0, min_aspect: 0.0, max_aspect: f32::INFINITY, ..p };
    let (w, h) = img.dimensions();
    let parts = vision::find_cones(img.as_raw(), w as usize, h as usize, &any);
    let mut cones = join_banded(img, parts.into_iter().map(|b| (b.bbox, b.cells)).collect());
    // The biggest first, as robocar_autonomy lists them.
    cones.sort_by_key(|c| std::cmp::Reverse(c.1));
    cones
        .into_iter()
        .filter_map(|(bbox, cells)| cone_shaped(bbox, cells, &p))
        .map(|(bbox, score)| Found { class: "traffic cone".into(), score, bbox, by_colour: true })
        .collect()
}

/// A traffic cone's white reflective band cuts its orange in two (two bands, in three):
/// patches stacked on one another, each above narrower than the one below and over it,
/// with a white gap no taller than the part above, are one cone. Without this the part
/// above the band was taken for a cone of its own standing where the band is, far behind
/// the real one (4.8 m away was 10.7 m), and the part below, wide and low, was often no
/// cone shape at all: the cone was seen only that far off.
fn join_banded(img: &RgbImage, mut parts: Vec<(BBox, usize)>) -> Vec<(BBox, usize)> {
    loop {
        let mut joined = false;
        'outer: for i in 0..parts.len() {
            for j in 0..parts.len() {
                let (a, b) = (parts[i].0, parts[j].0);
                // `a` above `b`, its middle over `b`, no wider, the gap (a row of cells at
                // least: closer, they would touch) no taller than `a` and white; neither a
                // speck of one cell.
                let gap = b.y1 - a.y2;
                let specks = parts[i].1 < 2 || parts[j].1 < 2;
                if i != j && !specks && gap >= 4.0 && gap <= a.height() && (b.x1..=b.x2).contains(&a.center_x()) && a.width() <= b.width() + 4.0 && white_band(img, &a, b.y1) {
                    let cells = parts[i].1 + parts[j].1;
                    parts[j] = (BBox { x1: a.x1.min(b.x1), y1: a.y1, x2: a.x2.max(b.x2), y2: b.y2 }, cells);
                    parts.swap_remove(i);
                    joined = true;
                    break 'outer;
                }
            }
        }
        if !joined {
            return parts;
        }
    }
}

/// Whether the rows from the bottom of `a` down to `bottom`, in the middle half of `a`'s
/// width, are mostly white or light grey: a reflective band (in the sun or the torch's
/// light), not whatever else lies between two orange patches.
fn white_band(img: &RgbImage, a: &BBox, bottom: f32) -> bool {
    let (w, h) = img.dimensions();
    let q = a.width() / 4.0;
    let (x1, x2) = ((a.x1 + q).max(0.0) as u32, ((a.x2 - q).max(a.x1 + q + 1.0) as u32).min(w));
    let (y1, y2) = (a.y2.max(0.0) as u32, (bottom.max(0.0) as u32).min(h));
    let (mut white, mut n) = (0usize, 0usize);
    for y in (y1..y2).step_by(2) {
        for x in (x1..x2).step_by(2) {
            let p = img.get_pixel(x, y).0;
            let (_, s, v) = vision::rgb_to_hsv(p[0], p[1], p[2]);
            white += usize::from(s <= 0.3 && v >= 0.45);
            n += 1;
        }
    }
    n > 0 && white * 10 >= n * 6
}

/// The box and score of a patch of `cells` (in `p.step` cells) that has a cone's size and
/// shape (as `robocar_autonomy::vision::find_cones` judges them), else None.
fn cone_shaped(bbox: BBox, cells: usize, p: &ConeParams) -> Option<(BBox, f32)> {
    let s = p.step.max(1) as f32;
    let (bw, bh) = ((bbox.width() / s).round().max(1.0), (bbox.height() / s).round().max(1.0));
    let fill = cells as f32 / (bw * bh);
    let aspect = bh / bw;
    if cells < p.min_cells || fill < p.min_fill || aspect < p.min_aspect || aspect > p.max_aspect {
        return None;
    }
    let size_score = (cells as f32 / (p.min_cells as f32 * 4.0)).min(1.0);
    Some((bbox, 0.4 + 0.3 * size_score + 0.3 * (fill / 0.6).min(1.0)))
}

/// Distance, bearing, car-frame position and `in_path` of each object in a `w` x `h` frame.
fn place(found: &[Found], g: &Geometry, w: u32, h: u32, cfg: &DetectorConfig) -> Vec<Detection> {
    let cal = &g.cal;
    let focal = cal.focal_px(w);
    let optics = g.optics(h, w);
    let mut out = Vec::new();
    for f in found {
        // Orange is a common colour, and the navigator steers round every cone: only what
        // stands on the floor is one. That needs the tilt: with only a configured one (no
        // gravity reading) every blob is kept, as on the Pi before it had found the floor.
        if f.by_colour && cfg.cone_floor_check && g.pitch_from_gravity && !vision::cone_on_floor(&f.bbox, None, cal, w, h) {
            continue;
        }
        let u = f.bbox.center_x() as f64;
        let prior = camera_range::class_prior(&f.class, cfg.cone_height);
        // Where it is: (depth along the optical axis, the row it is at) and its range.
        let placed = if stands_on_ground(&f.class) {
            let seen = Seen {
                top: f.bbox.y1 as f64,
                bottom: f.bbox.y2 as f64,
                cut_top: f.bbox.y1 <= EDGE,
                cut_bottom: f.bbox.y2 >= h as f32 - EDGE,
                // A person wider than tall is sitting, bending or lying: the box may be much
                // less than their height. So may a box of colour: a cone's white bands and
                // its tip cut it.
                part: f.by_colour || (f.class == "person" && f.bbox.height() < 1.2 * f.bbox.width()),
            };
            camera_range::estimate(&optics, &seen, prior.as_ref()).and_then(|r| optics.row(r.ahead, 0.0).map(|v| (optics.depth(r.ahead), v, r)))
        } else {
            prior.and_then(|p| camera_range::size_depth(focal, f.bbox.height() as f64, &p)).map(|r| (r.ahead, (f.bbox.y1 + f.bbox.y2) as f64 / 2.0, r))
        };
        let (mut x, mut y, mut dist, mut sigma, mut ground) = (f32::NAN, f32::NAN, f32::NAN, f32::NAN, f32::NAN);
        let mut method = RangeMethod::None;
        let mut bearing = cal.bearing(u, w);
        let mut in_path = false;
        if let Some((z, v, r)) = placed.filter(|p| p.0.is_finite() && p.0 > 0.0) {
            let (cx, cy) = cal.to_car(u, v, z, w, h);
            x = cx as f32;
            y = cy as f32;
            let fwd = cx - cal.x;
            let d = fwd.hypot(cy);
            dist = d as f32;
            bearing = cy.atan2(fwd);
            // The interval and the ground's own distance, from distance ahead to distance.
            let scale = d / r.ahead.max(1e-6);
            sigma = (r.sigma() * scale) as f32;
            ground = r.ground.map_or(f32::NAN, |a| (a * scale) as f32);
            method = r.method;
            let margin = if f.class == "person" { cfg.person_margin } else { cfg.path_margin };
            // The near edge of the object counts, not its centre.
            let half_obj = f.bbox.width() as f64 / 2.0 * z / focal;
            in_path = vision::in_path(fwd, (cy.abs() - half_obj).max(0.0), cfg.half_width + margin, cfg.in_path_range);
        }
        out.push(Detection {
            class_name: f.class.clone(),
            score: f.score,
            x1: f.bbox.x1,
            y1: f.bbox.y1,
            x2: f.bbox.x2,
            y2: f.bbox.y2,
            distance: dist,
            bearing: bearing as f32,
            x,
            y,
            in_path,
            distance_sigma: sigma,
            range_method: method,
            ground_distance: ground,
        });
    }
    out
}

/// Load the model and run it once on an empty frame, so that an engine that cannot run it
/// fails here and not on the first camera frame, and check it has a class for each of the
/// `names` class names. Returns it and what it runs on.
fn load_model(path: &std::path::Path, accel: Accelerator, threads: usize, names: usize) -> Result<(Box<dyn engine::Engine>, String), String> {
    log::info!("loading {} ({accel:?})", path.display());
    let t = Instant::now();
    let e = engine::load(path, accel, threads).map_err(|e| format!("load {}: {e}", path.display()))?;
    check_model(e.as_ref(), names).map_err(|err| format!("{}: {err}", path.display()))?;
    let on = e.name();
    log::info!("model ready: {on}, input {:?}, {:.1} s", e.input_shape(), t.elapsed().as_secs_f64());
    Ok((e, on))
}

/// The engine runs, and its model has as many classes as there are names. With fewer or
/// more names every class would be named wrong (a person called a bicycle is not stopped
/// for), so the model is refused, with the reason on the screen, rather than run.
fn check_model(e: &dyn engine::Engine, names: usize) -> Result<(), String> {
    let classes = yolo::classes(e).map_err(|err| format!("{} cannot run it: {err:#}", e.name()))?;
    if classes != names {
        return Err(format!("the model has {classes} classes but there are {names} class names (class_names)"));
    }
    Ok(())
}

/// The config with the values the geometry and the thresholds cannot use replaced by their
/// defaults, each with an error in the log: not a number (TOML has `nan`), an infinite
/// distance or angle, a camera not above the ground. (A NaN `conf` would find objects
/// everywhere, a NaN height or field of view would put no one in the path, a negative
/// height would put everyone behind the car.)
fn usable(cfg: DetectorConfig) -> DetectorConfig {
    let (cfg, errors) = cfg.checked();
    for e in errors {
        log::error!("{e}");
    }
    cfg
}

impl DetectorConfig {
    /// The config with every value the detector cannot use replaced by its default (see
    /// `usable`), and one error for each, naming the key, for the screen and the website as
    /// the other tables' errors are ("robocar.toml [detector] camera_height = -0.2 cannot
    /// be used: 0.2 instead"). `Detector::new` does the same by itself and only logs.
    pub fn checked(mut self) -> (DetectorConfig, Vec<String>) {
        let d = DetectorConfig::default();
        let mut errors = Vec::new();
        let mut fix64 = |name: &str, v: &mut f64, ok: fn(f64) -> bool, default: f64| {
            if !ok(*v) {
                errors.push(format!("robocar.toml [detector] {name} = {v} cannot be used: {default} instead"));
                *v = default;
            }
        };
        let finite: fn(f64) -> bool = f64::is_finite;
        fix64("max_rate", &mut self.max_rate, |v| !v.is_nan(), d.max_rate);
        fix64("hfov_deg", &mut self.hfov_deg, finite, d.hfov_deg);
        fix64("camera_x", &mut self.camera_x, finite, d.camera_x);
        fix64("camera_height", &mut self.camera_height, |v| v.is_finite() && v > 0.0, d.camera_height);
        fix64("camera_yaw_deg", &mut self.camera_yaw_deg, finite, d.camera_yaw_deg);
        fix64("camera_pitch_deg", &mut self.camera_pitch_deg, finite, d.camera_pitch_deg);
        fix64("tilt_offset_deg", &mut self.tilt_offset_deg, |v| v.abs() <= 20.0, d.tilt_offset_deg);
        fix64("half_width", &mut self.half_width, finite, d.half_width);
        fix64("path_margin", &mut self.path_margin, finite, d.path_margin);
        fix64("person_margin", &mut self.person_margin, finite, d.person_margin);
        fix64("in_path_range", &mut self.in_path_range, |v| !v.is_nan(), d.in_path_range);
        fix64("cone_height", &mut self.cone_height, finite, d.cone_height);
        let mut fix32 = |name: &str, v: &mut f32, default: f32| {
            if v.is_nan() {
                errors.push(format!("robocar.toml [detector] {name} = nan cannot be used: {default} instead"));
                *v = default;
            }
        };
        fix32("conf", &mut self.conf, d.conf);
        fix32("cone_hue_min", &mut self.cone_hue_min, d.cone_hue_min);
        fix32("cone_hue_max", &mut self.cone_hue_max, d.cone_hue_max);
        fix32("cone_sat_min", &mut self.cone_sat_min, d.cone_sat_min);
        fix32("cone_val_min", &mut self.cone_val_min, d.cone_val_min);
        (self, errors)
    }
}

fn load_names(path: &str) -> Vec<String> {
    let coco = || yolo::COCO.iter().map(|s| s.to_string()).collect();
    if path.is_empty() {
        return coco();
    }
    match std::fs::read_to_string(path) {
        Ok(t) => {
            let names: Vec<String> = t.lines().map(|l| l.trim().to_string()).filter(|l| !l.is_empty()).collect();
            if names.is_empty() {
                // No names would leave every object "class<N>", which no `classes` entry
                // matches: no person would ever be reported.
                log::error!("class_names {path}: no names in it; using the COCO names");
                return coco();
            }
            log::info!("{} class names from {path}", names.len());
            names
        }
        Err(e) => {
            log::error!("class_names {path}: {e}; using the COCO names");
            coco()
        }
    }
}

/// One line for the log: "person 2.1m±0.3 (ground+size) IN PATH, traffic cone 3.4m±0.4 (ground)".
pub fn summary(d: &Detections) -> String {
    if d.objects.is_empty() {
        return "nothing".into();
    }
    d.objects
        .iter()
        .map(|o| {
            let dist = if o.distance.is_finite() { format!(" {:.1}m±{:.1} ({})", o.distance, o.distance_sigma, o.range_method.label()) } else { String::new() };
            format!("{}{}{}", o.class_name, dist, if o.in_path { " IN PATH" } else { "" })
        })
        .collect::<Vec<_>>()
        .join(", ")
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod pipeline_tests;
#[cfg(test)]
mod range_tests;
