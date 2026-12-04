//! `robocar-detector`: what the camera sees, and where it is.
//!
//! Subscribes:
//! - `oakd/rgb/image_raw` (sensor_msgs/Image: rgb8, bgr8, rgba8, bgra8)
//! - `oakd/stereo/depth` (sensor_msgs/Image, 16UC1 mm, aligned to the colour image)
//!
//! Publishes:
//! - `detections` (robocar_interfaces/Detections) for every processed frame
//! - `detections/image` (sensor_msgs/Image, rgb8, boxes drawn) when `annotate` is true
//!
//! Two detectors run on the newest colour frame:
//! - YOLO26n (COCO: people, vehicles, stop signs, traffic lights, animals, ...) on the
//!   Raspberry Pi 5's VideoCore VII GPU, through the yolo_vk engine (WGSL kernels on
//!   wgpu/Vulkan, Mesa v3dv). About 45 ms per frame on a Pi 5 in f16.
//! - A colour detector for traffic cones, which COCO has no class for (unless `model`
//!   is a model trained with a cone class: give its names in `class_names`).
//!
//! Each object gets a distance from the stereo depth inside its box (or, without depth,
//! from its size in the image), a bearing, a position in the car frame, and an `in_path`
//! flag that robocar-safety uses to stop for people.
//!
//! If the GPU model cannot be loaded (no Vulkan device, missing model file) the node
//! logs why and keeps publishing the cone detections.

use anyhow::{Context as _, Result};
use image::{Rgb, RgbImage};
use rclrs::*;
use robocar_autonomy::vision::{self, BBox, CameraModel, ConeParams};
use robocar_nodes::{init_logging, params};
use ros_env::robocar_interfaces::msg::{Detection, Detections};
use ros_env::sensor_msgs::msg::Image;
use std::collections::HashSet;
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

/// The newest frames, handed from the subscriptions to the worker thread.
#[derive(Default)]
struct Inbox {
    rgb: Option<Image>,
    depth: Option<(Image, Instant)>,
}

struct Settings {
    conf: f32,
    classes: Option<HashSet<String>>,
    cam_hfov: f64,
    camera_x: f64,
    half_band: f64,
    person_half_band: f64,
    in_path_range: f64,
    cones: bool,
    cone: ConeParams,
    cone_height: f64,
    annotate: bool,
    max_depth_age: Duration,
}

fn main() -> Result<()> {
    init_logging();
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("detector")?;

    let model = params::string(&node, "model", "/opt/robocar/models/yolo26n_384x640.onnx", "ONNX model (YOLO with an [1, 4+classes, N] output); empty = no GPU model")?;
    let class_names = params::string(&node, "class_names", "", "file with one class name per line for a custom model; empty = the 80 COCO classes")?;
    let f16 = params::declare(&node, "f16", true, "run the model in f16 (about 2x faster on the Pi 5 GPU)")?;
    let conf = params::declare(&node, "conf", 0.35, "minimum score (0..1)")?;
    let classes = params::string(
        &node,
        "classes",
        "person,bicycle,car,motorcycle,bus,truck,traffic light,stop sign,dog,cat,traffic cone,cone",
        "comma-separated class names to publish; empty = all",
    )?;
    let max_rate = params::declare(&node, "max_rate", 15.0, "process at most this many frames per second")?;
    let hfov = params::declare(&node, "hfov_deg", 69.0, "horizontal field of view of the colour image (OAK-D Lite: 69)")?;
    let camera_x = params::declare(&node, "camera_x", 0.40, "camera position ahead of the rear axle (m)")?;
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
    let annotate = params::declare(&node, "annotate", false, "also publish detections/image with the boxes drawn")?;

    let det_pub = node.create_publisher::<Detections>("detections")?;
    let img_pub = node.create_publisher::<Image>("detections/image".keep_last(2))?;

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

    let read = move || Settings {
        conf: conf.get().clamp(0.01, 1.0) as f32,
        classes: {
            let c = classes.get();
            let set: HashSet<String> = c.split(',').map(|s| s.trim().to_string()).filter(|s| !s.is_empty()).collect();
            (!set.is_empty()).then_some(set)
        },
        cam_hfov: hfov.get().clamp(10.0, 170.0).to_radians(),
        camera_x: camera_x.get(),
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
        annotate: annotate.get(),
        max_depth_age: Duration::from_millis(400),
    };

    let model_path = model.get().to_string();
    let names_path = class_names.get().to_string();
    let half = f16.get();
    std::thread::Builder::new().name("detector".into()).spawn(move || {
        let names = load_names(&names_path);
        let engine = load_engine(&model_path, half);
        let mut last = Instant::now() - Duration::from_secs(1);
        let mut stats = (0u32, 0f64, Instant::now());
        loop {
            // Wait for a frame newer than the last one processed, then take it.
            let (rgb, depth) = {
                let (m, cv) = &*inbox;
                let mut g = m.lock().unwrap();
                while g.rgb.is_none() {
                    g = cv.wait(g).unwrap();
                }
                (g.rgb.take().unwrap(), g.depth.clone())
            };
            let min_period = Duration::from_secs_f64(1.0 / max_rate.get().clamp(0.5, 60.0));
            if last.elapsed() < min_period {
                std::thread::sleep(min_period - last.elapsed());
            }
            last = Instant::now();
            let s = read();
            match process(&rgb, depth.as_ref(), engine.as_ref(), &names, &s) {
                Ok((msg, annotated)) => {
                    stats.0 += 1;
                    stats.1 += msg.inference_ms as f64;
                    if let Err(e) = det_pub.publish(&msg) {
                        log::warn!("publish detections: {e:?}");
                    }
                    if let Some(img) = annotated {
                        let _ = img_pub.publish(img);
                    }
                    if stats.2.elapsed() >= Duration::from_secs(30) {
                        let secs = stats.2.elapsed().as_secs_f64();
                        log::info!(
                            "{:.1} frames/s, model {:.1} ms/frame; last frame: {}",
                            stats.0 as f64 / secs,
                            stats.1 / stats.0.max(1) as f64,
                            summary(&msg)
                        );
                        stats = (0, 0.0, Instant::now());
                    }
                }
                Err(e) => log::warn!("frame skipped: {e:#}"),
            }
        }
    })?;

    robocar_nodes::exit_on_signal(|| {});
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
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

fn load_engine(path: &str, half: bool) -> Option<Engine> {
    if path.is_empty() {
        log::info!("no model: cone colour detector only");
        return None;
    }
    let t = Instant::now();
    log::info!("loading {path} (the first start compiles the GPU kernels: about 20 s)");
    match Engine::load(path, &[], half).with_context(|| format!("load {path}")) {
        Ok(e) => {
            log::info!(
                "GPU model ready: {} {}, input {:?}, {} dispatches, {:.1} s",
                e.adapter,
                if e.half { "f16" } else { "f32" },
                e.input_shape,
                e.num_dispatches(),
                t.elapsed().as_secs_f64()
            );
            Some(e)
        }
        Err(e) => {
            log::error!("{e:#}. Running without the GPU model (cone colour detector only). Check that /dev/dri is available and `f16` is supported.");
            None
        }
    }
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

fn process(rgb: &Image, depth: Option<&(Image, Instant)>, engine: Option<&Engine>, names: &[String], s: &Settings) -> Result<(Detections, Option<Image>)> {
    let img = to_rgb(rgb)?;
    let (w, h) = img.dimensions();
    let mut found = Vec::new();
    let mut inference_ms = 0.0;
    if let Some(eng) = engine {
        let t = Instant::now();
        let dets = yolo_vk::detect::detect(eng, &img, s.conf)?;
        inference_ms = t.elapsed().as_secs_f64() * 1e3;
        for d in dets {
            let class = names.get(d.cls).cloned().unwrap_or_else(|| format!("class{}", d.cls));
            found.push(Found { class, class_id: d.cls as i32, score: d.score, bbox: BBox { x1: d.x1, y1: d.y1, x2: d.x2, y2: d.y2 }, source: "yolo" });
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

    // Depth taken close enough in time to this frame, at any size (scaled to it).
    let depth = depth.filter(|(d, at)| at.elapsed() < s.max_depth_age && d.encoding == "16UC1" && d.width > 0 && d.step >= d.width * 2);
    let cam = CameraModel { width: w, height: h, hfov: s.cam_hfov };
    let mut out = Detections { header: rgb.header.clone(), image_width: w, image_height: h, inference_ms: inference_ms as f32, ..Default::default() };
    for f in &found {
        let from_depth = depth.and_then(|(d, _)| {
            // Rows may be padded: box_depth wants a tight width.
            let dw = (d.step / 2) as usize;
            vision::box_depth(&d.data, dw, d.height as usize, &f.bbox, d.width as f32 / w as f32)
        });
        let z = from_depth.or_else(|| {
            typical_height(&f.class, s.cone_height).and_then(|real| cam.distance_from_height(f.bbox.height() as f64, real))
        });
        let bearing = cam.bearing(f.bbox.center_x() as f64);
        let (mut x, mut y, mut dist) = (f32::NAN, f32::NAN, f32::NAN);
        let mut in_path = false;
        if let Some(z) = z {
            let (fwd, left) = cam.position(f.bbox.center_x() as f64, z);
            x = (fwd + s.camera_x) as f32;
            y = left as f32;
            dist = fwd.hypot(left) as f32;
            let band = if f.class == "person" { s.person_half_band } else { s.half_band };
            // The near edge of the object counts, not its centre.
            let half_obj = f.bbox.width() as f64 / 2.0 * z / cam.focal();
            in_path = vision::in_path(fwd, (left.abs() - half_obj).max(0.0), band, s.in_path_range);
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

    let annotated = s.annotate.then(|| annotate(img, &out, rgb));
    Ok((out, annotated))
}

fn annotate(mut img: RgbImage, dets: &Detections, src: &Image) -> Image {
    let (w, h) = img.dimensions();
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
