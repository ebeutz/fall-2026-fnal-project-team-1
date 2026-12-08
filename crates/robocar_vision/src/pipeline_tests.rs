//! The whole chain on the host, from the camera's buffer to the governor's speed, on scenes
//! of known geometry: a rendered street (ground, sky, people, cones) seen by a phone mounted
//! any way round, its sensor buffer as the camera would hand it over (YUV_420_888, the
//! sensor's own orientation, padded rows), the app's conversion and rotation
//! (robocar_android's `media::yuv` and `media::orientation`, compiled in here as they are),
//! the detector, robocar_core's obstacles and its governor.
//!
//! The buffer is made from the phone's physics, not from the converter's rotation:
//! SENSOR_ORIENTATION says which way the sensor's rows run on the phone, the device
//! orientation (from gravity) which way the phone is turned, and the camera looks out of
//! the back. An object on the right of the street must come out on the right of the car.
//!
//! The model here is a stand-in that finds the people (magenta) in the model's input
//! tensor, so the letterbox, the decoding and the placing all work on real pixels. With
//! ROBOCAR_TEST_ONNX and ROBOCAR_TEST_PHOTO the real model (tract, and with
//! ROBOCAR_TFLITE_LIB TensorFlow Lite on the converted file, as on the phone) looks at
//! people cut out of the photo and pasted into the street, and the time of each stage is
//! printed:
//! ROBOCAR_TEST_ONNX=<LibreYOLO9t.onnx> ROBOCAR_TEST_PHOTO=<a.jpg> [ROBOCAR_TFLITE_LIB=<lib>]
//! cargo test --release -p robocar_vision pipeline -- --nocapture

use super::*;
use crate::engine::Engine;
use crate::yolo::Output;
use image::Rgb;
use robocar_autonomy::codes::safety as st;
use robocar_core::config::Config;
use robocar_core::control::Control;
use robocar_core::msgs::Gamepad;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Mutex;

#[allow(dead_code)]
#[path = "../../robocar_android/src/media/yuv.rs"]
mod yuv;
#[allow(dead_code)]
#[path = "../../robocar_android/src/media/orientation.rs"]
mod orientation;

use orientation::LensGeometry;
use yuv::{Yuv420, YuvRange};

/// A 4:3 phone sensor, f = 4.4 mm: 72° across its long side, 57° across the short one.
const LENS: LensGeometry = LensGeometry { focal_mm: 4.4, physical_mm: (6.4, 4.8), pixel_array: (4000.0, 3000.0), active: (4000.0, 3000.0) };
/// The stream, in the sensor's own orientation.
const STREAM: (u32, u32) = (640, 480);
const MAGENTA: [u8; 3] = [200, 40, 200];
const ORANGE: [u8; 3] = [250, 90, 10];

#[derive(Clone, Copy, Debug)]
enum Kind {
    /// A magenta board (what the stand-in model finds).
    Person,
    /// An orange cone with a white band, `wide` at its foot.
    Cone,
    /// A tall one (70 cm) with two white bands.
    TallCone,
    /// The photo's person, stretched over the board.
    Photo,
}

/// Something standing on the ground: `ahead` m in front of the camera, `left` m to its
/// left (negative: right), `wide` x `tall` m, facing the camera.
#[derive(Clone, Copy, Debug)]
struct Thing {
    kind: Kind,
    ahead: f64,
    left: f64,
    wide: f64,
    tall: f64,
}

fn person(ahead: f64, left: f64) -> Thing {
    Thing { kind: Kind::Person, ahead, left, wide: 0.5, tall: 1.7 }
}

fn cone(ahead: f64, left: f64) -> Thing {
    Thing { kind: Kind::Cone, ahead, left, wide: 0.3, tall: 0.45 }
}

/// The camera: `height` m above the ground, tilted `pitch_deg` down, `hfov_deg` across the
/// upright picture.
#[derive(Clone, Copy, Debug)]
struct Cam {
    height: f64,
    pitch_deg: f64,
    hfov_deg: f64,
}

/// A deterministic hash of a few integers, 0..1.
fn hash(a: i64, b: i64, c: i64) -> f64 {
    let mut s = (a as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ (b as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F) ^ (c as u64).wrapping_mul(0x1656_67B1_9E37_79F9);
    s ^= s >> 29;
    s = s.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    s ^= s >> 32;
    (s >> 11) as f64 / (1u64 << 53) as f64
}

/// The upright picture (`w` x `h`) a pinhole camera sees: asphalt with a little texture,
/// sky, and the things (the nearest in front), 2x2 samples per pixel.
fn render(cam: Cam, w: u32, h: u32, things: &[Thing], photo: Option<&RgbImage>) -> RgbImage {
    let f = w as f64 / 2.0 / (cam.hfov_deg.to_radians() / 2.0).tan();
    let th = cam.pitch_deg.to_radians();
    let mut img = RgbImage::new(w, h);
    for v in 0..h {
        for u in 0..w {
            let mut sum = [0f64; 3];
            for s in 0..4 {
                let (du, dv) = ((s % 2) as f64 * 0.5 + 0.25, (s / 2) as f64 * 0.5 + 0.25);
                let (x, y) = ((u as f64 + du - w as f64 / 2.0) / f, (v as f64 + dv - h as f64 / 2.0) / f);
                // Camera: x right, y down, z ahead; world: forward, left, up.
                let dir = [th.cos() - y * th.sin(), -x, -th.sin() - y * th.cos()];
                let mut best: Option<(f64, [f64; 3])> = None;
                for t in things {
                    if dir[0] <= 0.0 {
                        break;
                    }
                    let k = t.ahead / dir[0];
                    let (left, up) = (k * dir[1], cam.height + k * dir[2]);
                    let across = left - t.left;
                    if up < 0.0 || up > t.tall || best.is_some_and(|(b, _)| b <= k) {
                        continue;
                    }
                    let colour = match t.kind {
                        Kind::Person if across.abs() <= t.wide / 2.0 => MAGENTA.map(f64::from),
                        Kind::Cone | Kind::TallCone if across.abs() <= t.wide / 2.0 * (1.0 - up / t.tall) => {
                            let bands: &[std::ops::Range<f64>] = if matches!(t.kind, Kind::Cone) { &[0.45..0.62] } else { &[0.42..0.55, 0.64..0.72] };
                            if bands.iter().any(|b| b.contains(&(up / t.tall))) {
                                [235.0, 235.0, 235.0]
                            } else {
                                ORANGE.map(f64::from)
                            }
                        }
                        Kind::Photo if across.abs() <= t.wide / 2.0 => {
                            let p = photo.expect("a photo");
                            let px = ((t.wide / 2.0 - across) / t.wide * p.width() as f64).clamp(0.0, p.width() as f64 - 1.0);
                            let py = ((t.tall - up) / t.tall * p.height() as f64).clamp(0.0, p.height() as f64 - 1.0);
                            p.get_pixel(px as u32, py as u32).0.map(f64::from)
                        }
                        _ => continue,
                    };
                    best = Some((k, colour));
                }
                let c = match best {
                    Some((_, c)) => c,
                    None if dir[2] < 0.0 => {
                        // The ground where the ray meets it: grey with 10 cm speckles.
                        let k = cam.height / -dir[2];
                        let g = 95.0 + 30.0 * hash((k * dir[0] * 10.0).floor() as i64, (k * dir[1] * 10.0).floor() as i64, 7);
                        [g, g, g + 4.0]
                    }
                    None => [150.0, 185.0, 225.0],
                };
                for i in 0..3 {
                    sum[i] += c[i];
                }
            }
            img.put_pixel(u, v, Rgb(sum.map(|s| (s / 4.0).round() as u8)));
        }
    }
    img
}

/// The phone, mounted with its back camera ahead: its sensor's SENSOR_ORIENTATION, how it
/// is turned (Android's device orientation: 90 = its left edge on top) and how far the
/// camera looks down.
#[derive(Clone, Copy, Debug)]
struct Phone {
    sensor_orientation: i32,
    turned: u32,
    pitch_deg: f64,
}

impl Phone {
    /// Up, in the device frame (x right of the screen, y to its top, z out of it).
    fn up(&self) -> [f64; 3] {
        let (d, th) = ((self.turned as f64).to_radians(), self.pitch_deg.to_radians());
        [-d.sin() * th.cos(), d.cos() * th.cos(), th.sin()]
    }

    /// The upright picture's size: the stream's, across or along the phone.
    fn upright_size(&self) -> (u32, u32) {
        // The sensor's rows run along the device's x axis when SENSOR_ORIENTATION is 0 or
        // 180; the picture is landscape when they run across the world's up.
        let rows_along_x = self.sensor_orientation.rem_euclid(180) == 0;
        let up_along_y = self.turned % 180 == 0;
        if rows_along_x == up_along_y {
            STREAM
        } else {
            (STREAM.1, STREAM.0)
        }
    }

    /// The sensor's buffer (in its own orientation) of the world whose upright picture is
    /// `upright`, from the definitions alone: rotating the buffer clockwise by
    /// SENSOR_ORIENTATION makes it upright on the phone held in its natural orientation
    /// (the picture's right along the device's x axis, its top along y), and the world's
    /// right is the camera's forward (-z) crossed with up.
    fn sensor_buffer(&self, upright: &RgbImage) -> RgbImage {
        let so = (self.sensor_orientation as f64).to_radians();
        let d = (self.turned as f64).to_radians();
        // The buffer's x and y axes in the device's screen plane.
        let bx = [so.cos(), -so.sin()];
        let by = [-so.sin(), -so.cos()];
        let up = [-d.sin(), d.cos()];
        let right = [up[1], -up[0]];
        let (sw, sh) = STREAM;
        let (uw, uh) = (upright.width(), upright.height());
        assert_eq!((uw * uh), sw * sh);
        RgbImage::from_fn(sw, sh, |x, y| {
            let (ox, oy) = (x as f64 + 0.5 - sw as f64 / 2.0, y as f64 + 0.5 - sh as f64 / 2.0);
            let p = [ox * bx[0] + oy * by[0], ox * bx[1] + oy * by[1]];
            let (u, v) = (p[0] * right[0] + p[1] * right[1], -(p[0] * up[0] + p[1] * up[1]));
            let (u, v) = ((u + uw as f64 / 2.0).floor(), (v + uh as f64 / 2.0).floor());
            assert!(u >= 0.0 && v >= 0.0 && u < uw as f64 && v < uh as f64, "({x}, {y}) -> ({u}, {v})");
            *upright.get_pixel(u as u32, v as u32)
        })
    }
}

/// A YUV_420_888 buffer as phones lay it out: NV21 (V then U interleaved, pixel stride 2),
/// rows padded to 64 bytes, the last row not padded. `limited`: video range (16..235).
struct Nv21 {
    w: usize,
    h: usize,
    stride: usize,
    y: Vec<u8>,
    vu: Vec<u8>,
}

fn rgb_to_yuv(p: [u8; 3], limited: bool) -> [f64; 3] {
    let (r, g, b) = (p[0] as f64, p[1] as f64, p[2] as f64);
    let y = 0.299 * r + 0.587 * g + 0.114 * b;
    let (u, v) = ((b - y) / 1.772, (r - y) / 1.402);
    if limited {
        [16.0 + y * 219.0 / 255.0, 128.0 + u * 224.0 / 255.0, 128.0 + v * 224.0 / 255.0]
    } else {
        [y, 128.0 + u, 128.0 + v]
    }
}

fn encode(img: &RgbImage, limited: bool) -> Nv21 {
    let (w, h) = (img.width() as usize, img.height() as usize);
    let stride = w.next_multiple_of(64);
    let q = |v: f64| v.round().clamp(0.0, 255.0) as u8;
    let mut y = vec![0u8; stride * (h - 1) + w];
    let mut vu = vec![0u8; stride * (h.div_ceil(2) - 1) + 2 * w.div_ceil(2)];
    for row in 0..h {
        for x in 0..w {
            y[row * stride + x] = q(rgb_to_yuv(img.get_pixel(x as u32, row as u32).0, limited)[0]);
        }
    }
    // Chroma: the mean of each 2x2 block, as a camera's ISP does.
    for cy in 0..h.div_ceil(2) {
        for cx in 0..w.div_ceil(2) {
            let mut s = [0f64; 3];
            let mut n = 0.0;
            for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                let (x, yy) = (2 * cx + dx, 2 * cy + dy);
                if x < w && yy < h {
                    let c = rgb_to_yuv(img.get_pixel(x as u32, yy as u32).0, limited);
                    for i in 0..3 {
                        s[i] += c[i];
                    }
                    n += 1.0;
                }
            }
            vu[cy * stride + 2 * cx] = q(s[2] / n);
            vu[cy * stride + 2 * cx + 1] = q(s[1] / n);
        }
    }
    Nv21 { w, h, stride, y, vu }
}

impl Nv21 {
    /// As AImage_getPlaneData gives the planes: U starts one byte into the V plane.
    fn planes(&self) -> Yuv420<'_> {
        Yuv420 { width: self.w, height: self.h, y: &self.y, y_row_stride: self.stride, y_pixel_stride: 1, u: &self.vu[1..], v: &self.vu[..self.vu.len() - 1], uv_row_stride: self.stride, uv_pixel_stride: 2 }
    }
}

/// What the app does with one camera buffer: the rotation from gravity, the conversion, the
/// field of view of the rotated picture and the tilt from gravity.
fn camera_frame(phone: Phone, buffer: &Nv21, range: YuvRange) -> (Arc<RgbImage>, CameraPose, u32) {
    let up = orientation::up_vector(phone.up().map(|v| v * 9.81)).unwrap();
    // The last orientation the app knew is the natural one: the phone's own must win.
    let turned = orientation::device_orientation(0, up);
    assert_eq!(turned, phone.turned, "{phone:?}");
    let rotation = orientation::image_rotation(phone.sensor_orientation, turned);
    let (w, h, rgb) = yuv::yuv420_to_rgb(&buffer.planes(), rotation, range).unwrap();
    let rgb = RgbImage::from_raw(w as u32, h as u32, rgb).unwrap();
    let pose = CameraPose { hfov_deg: LENS.hfov_deg(STREAM, rotation), pitch_deg: Some(orientation::camera_pitch_deg(up)), ..CameraPose::default() };
    (Arc::new(rgb), pose, rotation)
}

/// A stand-in model, at the phone's 480x640, that finds the magenta boards in its input
/// tensor (each connected patch one person) and answers with a head that has them.
struct Magenta;

impl Engine for Magenta {
    fn run(&self, input: &[f32]) -> anyhow::Result<Vec<Output>> {
        let (h, w) = (480usize, 640usize);
        let plane = h * w;
        let mask: Vec<bool> = (0..plane).map(|i| input[i] > 0.6 && input[plane + i] < 0.35 && input[2 * plane + i] > 0.6).collect();
        let mut seen = vec![false; plane];
        let mut objects = Vec::new();
        for start in 0..plane {
            if !mask[start] || seen[start] {
                continue;
            }
            let (mut b, mut n, mut stack) = ([w, h, 0, 0], 0, vec![start]);
            seen[start] = true;
            while let Some(i) = stack.pop() {
                let (x, y) = (i % w, i / w);
                b = [b[0].min(x), b[1].min(y), b[2].max(x + 1), b[3].max(y + 1)];
                n += 1;
                let next = [(x > 0).then(|| i - 1), (x + 1 < w).then(|| i + 1), (y > 0).then(|| i - w), (y + 1 < h).then(|| i + w)];
                for j in next.into_iter().flatten() {
                    if mask[j] && !seen[j] {
                        seen[j] = true;
                        stack.push(j);
                    }
                }
            }
            if n >= 30 {
                objects.push((0, b.map(|v| v as f32), 0.9));
            }
        }
        Ok(vec![yolo::fake_head(h, w, 80, &objects)])
    }
    fn input_shape(&self) -> [usize; 4] {
        [1, 3, 480, 640]
    }
    fn name(&self) -> String {
        "magenta".into()
    }
}

/// A detector with `engine` as its model, loaded at once.
fn with_engine(cfg: DetectorConfig, engine: impl FnOnce() -> Box<dyn Engine> + Send + 'static) -> Detector {
    let mut d = Detector::new(cfg, None);
    let engine = Mutex::new(Some(engine));
    d.model = Some(Model::start(
        move || {
            let e = engine.lock().unwrap().take().ok_or_else(|| "loaded twice".to_string())?;
            Ok((e(), "test engine".into()))
        },
        |e, img, conf| yolo::detect(&**e, img, conf),
    ));
    d
}

fn magenta_detector() -> Detector {
    with_engine(DetectorConfig { max_rate: 60.0, ..DetectorConfig::default() }, || Box::new(Magenta))
}

/// Frames until the model has seen one.
fn seen(d: &mut Detector, img: &Arc<RgbImage>, pose: CameraPose) -> Detections {
    let end = Instant::now() + Duration::from_secs(60);
    loop {
        let out = d.process(img, Instant::now(), pose);
        if out.people_checked() || Instant::now() > end {
            assert!(out.people_checked(), "the model never answered: {}", d.model_status());
            return out;
        }
        std::thread::sleep(Duration::from_millis(5));
    }
}

/// The car's speed for the controller's full turbo with these detections, after a second of
/// them at 20 Hz: (speed, governor state, its reason). Turbo is 2.5 m/s and the governor's
/// limit 3 m/s here (not the shipped 2 m/s for both), so an open road is told from one
/// that slows the car to 2 m/s.
fn governed(d: &Detections, hfov: f64) -> (f64, u8, String) {
    let dir = std::env::temp_dir().join(format!("robocar_vision_pipeline_{}", std::process::id()));
    let t0 = Instant::now();
    let mut config = Config::default();
    config.teleop.turbo_speed = 2.5;
    config.safety.max_speed = 3.0;
    let mut c = Control::new(config, dir, t0);
    let cfg = DetectorConfig::default();
    c.set_camera_view(hfov, cfg.camera_x, cfg.camera_yaw_deg);
    let pad = Gamepad { connected: true, lb: true, rb: true, left_y: 1.0, ..Default::default() };
    let mut out = None;
    for k in 0..=20 {
        let at = t0 + Duration::from_millis(50 * k);
        // Each frame 60 ms old when it arrives, as one from a model of about that speed.
        let frame = Detections { stamp: at.checked_sub(Duration::from_millis(60)).unwrap_or(at), ..d.clone() };
        c.on_detections(&frame, at);
        c.on_gamepad(pad, at);
        out = c.tick(at);
    }
    let s = c.safety_status();
    (out.map_or(0.0, |c| c.speed), s.state, s.reason.clone())
}

/// The phones of the test: the usual sensors (90, and 270 on some phones), turned every way.
fn phones(pitch_deg: f64) -> Vec<Phone> {
    let mut v = Vec::new();
    for sensor_orientation in [90, 270, 0] {
        for turned in [0, 90, 180, 270] {
            v.push(Phone { sensor_orientation, turned, pitch_deg });
        }
    }
    v
}

/// The street of most tests: a person 2.5 m ahead and 0.7 m to the right, a cone 3 m
/// ahead and 0.6 m to the left.
fn street() -> Vec<Thing> {
    vec![person(2.5, -0.7), cone(3.0, 0.6)]
}

#[test]
fn the_buffer_of_a_phone_turned_any_way_comes_out_upright() {
    for phone in phones(6.0) {
        let (uw, uh) = phone.upright_size();
        let hfov = LENS.hfov_deg(STREAM, orientation::image_rotation(phone.sensor_orientation, phone.turned)).unwrap();
        let upright = render(Cam { height: 0.2, pitch_deg: 6.0, hfov_deg: hfov }, uw, uh, &street(), None);
        let buffer = encode(&phone.sensor_buffer(&upright), false);
        let (rgb, pose, _) = camera_frame(phone, &buffer, YuvRange::Full);
        assert_eq!(rgb.dimensions(), (uw, uh), "{phone:?}");
        assert!((pose.pitch_deg.unwrap() - 6.0).abs() < 1e-9);
        // The same picture, but for the colour of 2x2 blocks (4:2:0) at the edges.
        let (mut sum, mut far) = (0u64, 0usize);
        for (a, b) in rgb.pixels().zip(upright.pixels()) {
            let d = (0..3).map(|i| (a[i] as i32 - b[i] as i32).unsigned_abs()).max().unwrap();
            sum += d as u64;
            far += usize::from(d > 30);
        }
        let mean = sum as f64 / (uw * uh) as f64;
        assert!(mean < 2.0 && far < (uw * uh / 100) as usize, "{phone:?}: mean difference {mean:.2}, {far} pixels far off");
    }
}

/// Distance and side of a person and a cone through every phone orientation: the person
/// (on the right) stays on the right of the car, the cone on the left, at the distances of
/// the scene.
#[test]
fn objects_keep_their_side_and_distance_through_every_rotation() {
    for pitch in [0.0, 8.0] {
        for phone in phones(pitch) {
            let rotation = orientation::image_rotation(phone.sensor_orientation, phone.turned);
            let (uw, uh) = phone.upright_size();
            let hfov = LENS.hfov_deg(STREAM, rotation).unwrap();
            let upright = render(Cam { height: 0.2, pitch_deg: pitch, hfov_deg: hfov }, uw, uh, &street(), None);
            let (rgb, pose, _) = camera_frame(phone, &encode(&phone.sensor_buffer(&upright), false), YuvRange::Full);
            let mut d = magenta_detector();
            let out = seen(&mut d, &rgb, pose);
            let p = out.objects.iter().find(|o| o.class_name == "person").unwrap_or_else(|| panic!("{phone:?}: no person in {out:?}"));
            let c = out.objects.iter().find(|o| o.class_name == "traffic cone").unwrap_or_else(|| panic!("{phone:?}: no cone in {out:?}"));
            let truth = |t: Thing| t.ahead.hypot(t.left);
            let (tp, tc) = (truth(street()[0]), truth(street()[1]));
            assert!(p.bearing < 0.0 && p.y < 0.0 && (p.y as f64 + 0.7).abs() < 0.1, "{phone:?}: the person is 0.7 m to the right: {p:?}");
            assert!(c.bearing > 0.0 && c.y > 0.0 && (c.y as f64 - 0.6).abs() < 0.1, "{phone:?}: the cone is 0.6 m to the left: {c:?}");
            assert!((p.distance as f64 / tp - 1.0).abs() < 0.04, "{phone:?}: person at {tp:.2} m: {p:?}");
            assert!((c.distance as f64 / tc - 1.0).abs() < 0.06, "{phone:?}: cone at {tc:.2} m: {c:?}");
            // The person, half a metre wide, has their near edge 0.45 m from the car's centre
            // line: within the car's half width and a person's margin (0.15 + 0.45 m), so in
            // the path; the cone (its foot 30 cm wide, its near edge 0.45 m out) is outside the
            // car's band for things that do not move (0.15 + 0.15 m).
            assert!(p.in_path && !c.in_path, "{phone:?}: {p:?} {c:?}");
        }
    }
}

/// Distances along the chain against the scene's, for a person and a cone from 1.5 m to
/// 6 m, camera heights of 0.15 to 0.5 m and tilts of -3 to 15°.
#[test]
fn distances_through_the_whole_chain_match_the_scene() {
    let phone = |pitch_deg: f64| Phone { sensor_orientation: 90, turned: 270, pitch_deg };
    let mut worst = (0f64, String::new());
    for (height, pitch) in [(0.2, 0.0), (0.15, 3.0), (0.3, 8.0), (0.5, 15.0), (0.2, -3.0)] {
        let hfov = LENS.hfov_deg(STREAM, 0).unwrap();
        for ahead in [1.5, 2.0, 3.0, 4.5, 6.0] {
            let things = [person(ahead, 0.3), cone(ahead * 0.8, -0.5)];
            let upright = render(Cam { height, pitch_deg: pitch, hfov_deg: hfov }, 640, 480, &things, None);
            let ph = phone(pitch);
            let (rgb, pose, rotation) = camera_frame(ph, &encode(&ph.sensor_buffer(&upright), false), YuvRange::Full);
            assert_eq!(rotation, 0);
            let mut d = with_engine(DetectorConfig { max_rate: 60.0, camera_height: height, ..DetectorConfig::default() }, || Box::new(Magenta));
            let out = seen(&mut d, &rgb, pose);
            for (t, class) in [(things[0], "person"), (things[1], "traffic cone")] {
                let truth = t.ahead.hypot(t.left);
                // Out of view (the feet below the picture) or too small: not checked here.
                let Some(o) = out.objects.iter().find(|o| o.class_name == class) else { continue };
                let err = (o.distance as f64 / truth - 1.0).abs();
                if err > worst.0 {
                    worst = (err, format!("{class} at {truth:.2} m, camera {height} m up, {pitch}°: {:.3} m", o.distance));
                }
                // The foot's row is known to a pixel (the model's box) or to a 4-pixel cell
                // (the cone colours): the distance to that share of the foot's rows below
                // the horizon, which far away and low are few.
                let f = 320.0 / (hfov / 2.0).to_radians().tan();
                let below = f * (((height / t.ahead).atan() + pitch.to_radians()).tan() - pitch.to_radians().tan());
                let rows = if class == "person" { 1.5 } else { 4.5 };
                let tolerance = 0.03 + rows / below;
                assert!(err < tolerance, "{class} at {truth:.2} m, camera {height} m up, tilted {pitch}°: {o:?} (tolerance {tolerance:.3})");
                assert!((o.y as f64 - t.left).abs() < 0.08 * truth, "{class}: {o:?}");
            }
            // The person is always seen: up to 6 m their feet are in view at every tilt here.
            assert!(out.objects.iter().any(|o| o.class_name == "person"), "{height} {pitch} {ahead}: {out:?}");
        }
    }
    eprintln!("largest distance error: {:.1} % ({})", worst.0 * 100.0, worst.1);
}

/// The detections into robocar_core: a person in the path stops the car, a cone ahead
/// slows it, things beside the path do not.
#[test]
fn what_the_camera_sees_sets_the_governors_speed() {
    let phone = Phone { sensor_orientation: 90, turned: 270, pitch_deg: 5.0 };
    let hfov = LENS.hfov_deg(STREAM, 0).unwrap();
    let run = |things: &[Thing]| {
        let upright = render(Cam { height: 0.2, pitch_deg: 5.0, hfov_deg: hfov }, 640, 480, things, None);
        let (rgb, pose, _) = camera_frame(phone, &encode(&phone.sensor_buffer(&upright), false), YuvRange::Full);
        let out = seen(&mut magenta_detector(), &rgb, pose);
        let g = governed(&out, hfov);
        (out, g)
    };
    let (_, (free, state, _)) = run(&[]);
    assert!(free > 2.0 && state == st::CLEAR, "an empty street: {free} {state}");
    let (out, (v, state, why)) = run(&[person(2.0, 0.1)]);
    assert!(v == 0.0 && state == st::STOP_PERSON, "a person 2 m ahead: {v} {state} {why}; {out:?}");
    let (_, (v, state, why)) = run(&[person(3.5, -1.6)]);
    assert!(v > 2.0, "a person on the pavement 1.6 m to the right: {v} {state} {why}");
    let (out, (v, state, why)) = run(&[cone(0.8, 0.0)]);
    assert!(v < 0.5 && matches!(state, st::STOP_OBSTACLE | st::SLOW), "a cone 0.8 m ahead: {v} {state} {why}; {out:?}");
    let (_, (v2, _, _)) = run(&[cone(2.5, 0.0)]);
    assert!(v2 > v && v2 < free, "a cone 2.5 m ahead slows less: {v2}");
    let (out, (v, state, why)) = run(&[cone(2.0, 1.0)]);
    assert!(v > 2.0, "a cone 1 m beside the path: {v} {state} {why}; {out:?}");
}

/// Android's camera hands out full-range (JFIF) YUV; a phone that gave video range read as
/// full range has paler colours and a narrower grey scale. The cones and the distances
/// survive it either way; reading full range as video range would clip the highlights.
#[test]
fn a_video_range_buffer_read_as_full_range_still_finds_the_cones() {
    let phone = Phone { sensor_orientation: 90, turned: 270, pitch_deg: 4.0 };
    let hfov = LENS.hfov_deg(STREAM, 0).unwrap();
    let things = [cone(1.5, 0.3), cone(3.0, -0.6), person(2.5, 0.0)];
    let upright = render(Cam { height: 0.2, pitch_deg: 4.0, hfov_deg: hfov }, 640, 480, &things, None);
    let buffer = phone.sensor_buffer(&upright);
    for (limited, range) in [(false, YuvRange::Full), (true, YuvRange::Full), (true, YuvRange::Limited)] {
        let (rgb, pose, _) = camera_frame(phone, &encode(&buffer, limited), range);
        let out = seen(&mut magenta_detector(), &rgb, pose);
        let cones: Vec<_> = out.objects.iter().filter(|o| o.class_name == "traffic cone").collect();
        assert_eq!(cones.len(), 2, "video range {limited}, read as {range:?}: {out:?}");
        assert!(out.objects.iter().any(|o| o.class_name == "person"), "{limited} {range:?}");
    }
}

/// A camera at 15 frames a second and a model slower than that: the detector takes the
/// newest frame each time (the others are dropped, never queued), so a frame's age when
/// the governor gets it stays under the model's time plus a frame; and the governor counts
/// that age, so a slow model means a slower car, never a stale picture taken for a fresh
/// one.
#[test]
fn a_model_slower_than_the_camera_drops_frames_and_the_age_is_counted() {
    struct Slow(Duration);
    impl Engine for Slow {
        fn run(&self, input: &[f32]) -> anyhow::Result<Vec<Output>> {
            std::thread::sleep(self.0);
            Magenta.run(input)
        }
        fn input_shape(&self) -> [usize; 4] {
            [1, 3, 480, 640]
        }
        fn name(&self) -> String {
            "slow".into()
        }
    }
    let period = Duration::from_millis(67);
    let mut speeds = Vec::new();
    for model_ms in [20u64, 150, 400] {
        // The camera: the newest frame and its capture time, as `Camera::wait_newer` has it.
        type Slot = (Mutex<Option<(Instant, u32)>>, std::sync::Condvar);
        let slot: Arc<Slot> = Arc::default();
        let stop = Arc::new(AtomicBool::new(false));
        let camera = {
            let (slot, stop) = (slot.clone(), stop.clone());
            std::thread::spawn(move || {
                let mut n = 0;
                while !stop.load(Ordering::SeqCst) {
                    *slot.0.lock().unwrap() = Some((Instant::now(), n));
                    slot.1.notify_all();
                    n += 1;
                    std::thread::sleep(period);
                }
            })
        };
        let wait_newer = |after: Option<Instant>| {
            let mut s = slot.0.lock().unwrap();
            loop {
                if let Some(f) = *s {
                    if after.is_none_or(|a| f.0 > a) {
                        return f;
                    }
                }
                s = slot.1.wait(s).unwrap();
            }
        };
        let img = Arc::new(render(Cam { height: 0.2, pitch_deg: 0.0, hfov_deg: 66.0 }, 640, 480, &[person(4.5, 0.0)], None));
        let pose = CameraPose { hfov_deg: Some(66.0), pitch_deg: Some(0.0), ..CameraPose::default() };
        let mut d = with_engine(DetectorConfig { max_rate: 15.0, ..DetectorConfig::default() }, move || Box::new(Slow(Duration::from_millis(model_ms))));
        let dir = std::env::temp_dir().join(format!("robocar_vision_slow_{}", std::process::id()));
        let t0 = Instant::now();
        // Faster than the shipped 2 m/s limits, so that the speed shows the frames' age.
        let mut cfg = Config::default();
        cfg.teleop.turbo_speed = 2.5;
        cfg.safety.max_speed = 3.0;
        let mut car = Control::new(cfg, dir, t0);
        let (mut last, mut used, mut ages, mut waited) = (None, Vec::new(), Vec::new(), Vec::new());
        let end = Instant::now() + Duration::from_millis(2500);
        let pad = Gamepad { connected: true, lb: true, rb: true, left_y: 1.0, ..Default::default() };
        let mut v = 0.0;
        while Instant::now() < end {
            // As the app does: the rate limit's wait before fetching the frame, not after.
            d.wait_turn();
            let (stamp, n) = wait_newer(last);
            let fetched = Instant::now();
            last = Some(stamp);
            let out = d.process(&img, stamp, pose);
            let now = Instant::now();
            // The age is counted from the capture, not from when the frame was fetched.
            assert_eq!(out.stamp, stamp);
            if out.people_checked() {
                used.push(n);
                ages.push(now - out.stamp);
                waited.push(fetched - stamp);
            }
            car.on_detections(&out, now);
            car.on_gamepad(pad, now);
            if out.people_checked() {
                v = car.tick(now).map_or(0.0, |c| c.speed);
            }
        }
        stop.store(true, Ordering::SeqCst);
        camera.join().unwrap();
        assert!(used.len() >= 3, "{model_ms} ms: {used:?}");
        // Each frame once, in order; frames dropped while the model ran.
        assert!(used.windows(2).all(|w| w[0] < w[1]), "{used:?}");
        let skipped = used.windows(2).filter(|w| w[1] > w[0] + 1).count();
        let (max_age, max_waited) = (ages.iter().max().unwrap(), waited.iter().max().unwrap());
        eprintln!("model {model_ms} ms: {} frames used of {}, {skipped} gaps, ages up to {max_age:?} ({max_waited:?} of it before processing), speed {v:.2} m/s", used.len(), used.last().unwrap() + 1);
        // A frame is the newest when it is taken: at most a camera period old then (with 100 ms
        // to spare for a loaded machine). The time to process it depends on the machine (a CI
        // runner's debug build is several times slower than a phone's release build), so it
        // is not bounded here; it is counted in the age the car gets, whatever it is.
        let bound = period + Duration::from_millis(100);
        assert!(*max_waited < bound, "model {model_ms} ms: frames up to {max_waited:?} old when taken (bound {bound:?})");
        assert!(*max_age >= Duration::from_millis(model_ms), "model {model_ms} ms: {max_age:?}");
        if model_ms > 100 {
            assert!(skipped * 2 >= used.len() - 1, "{model_ms} ms: frames must be dropped: {used:?}");
        }
        speeds.push(v);
    }
    // A person 4.5 m ahead (beyond `in_path_range`, an obstacle): the older the frames, the slower the car (or stopped).
    assert!(speeds.windows(2).all(|w| w[1] <= w[0] + 1e-9), "{speeds:?}");
    assert!(speeds[2] < speeds[0], "{speeds:?}");
}

// ---------------------------------------------------------------------------------------
// The real model.
// ---------------------------------------------------------------------------------------

/// The TensorFlow Lite library as an engine (the phone's), on the host.
#[cfg(not(target_os = "android"))]
struct Tflite(robocar_tflite::Model);

#[cfg(not(target_os = "android"))]
impl Engine for Tflite {
    fn run(&self, input: &[f32]) -> anyhow::Result<Vec<Output>> {
        let out = self.0.run(input).map_err(anyhow::Error::msg)?;
        Ok(out.into_iter().map(|o| Output { name: o.name, shape: o.shape, data: o.data }).collect())
    }
    fn input_shape(&self) -> [usize; 4] {
        self.0.input_shape()
    }
    fn name(&self) -> String {
        self.0.device()
    }
}

/// The tallest person standing in the photo with their feet in it, cut out at their box.
#[cfg(not(target_os = "android"))]
fn person_from(photo: &RgbImage, e: &dyn Engine) -> Option<RgbImage> {
    let dets = yolo::detect(e, photo, 0.5).ok()?;
    let p = dets
        .iter()
        .filter(|d| d.cls == 0 && d.y2 < photo.height() as f32 - 4.0 && (d.y2 - d.y1) > 2.0 * (d.x2 - d.x1))
        .max_by(|a, b| (a.y2 - a.y1).total_cmp(&(b.y2 - b.y1)))?;
    let (x, y) = (p.x1.max(0.0) as u32, p.y1.max(0.0) as u32);
    Some(image::imageops::crop_imm(photo, x, y, (p.x2 as u32).min(photo.width()) - x, (p.y2 as u32).min(photo.height()) - y).to_image())
}

/// The photo's person in the street, through the whole chain with each real engine: found,
/// on the right side, at about the right distance, and stopped for when in the path. And
/// the time of each stage on a 640x480 frame.
#[cfg(not(target_os = "android"))]
#[test]
fn pipeline_with_the_real_model() {
    use crate::engine::tract::Tract;
    let (Some(onnx), Some(photo)) = (std::env::var_os("ROBOCAR_TEST_ONNX").map(PathBuf::from), std::env::var("ROBOCAR_TEST_PHOTO").ok()) else {
        eprintln!("ROBOCAR_TEST_ONNX or ROBOCAR_TEST_PHOTO not set: skipping the real model");
        return;
    };
    let threads = 4;
    type Load = Arc<dyn Fn() -> Box<dyn Engine> + Send + Sync>;
    let mut engines: Vec<(String, Load)> = Vec::new();
    let o = onnx.clone();
    engines.push(("tract".into(), Arc::new(move || Box::new(Tract::load(&o, threads).unwrap()) as Box<dyn Engine>)));
    let tflite_file = std::env::temp_dir().join(format!("robocar_vision_pipeline_{}.tflite", std::process::id()));
    if std::env::var_os("ROBOCAR_TFLITE_LIB").is_some() {
        // As the APK has it: 480x640, float16 weights.
        let options = robocar_tflite::Options { fp16: true, output: None, size: Some([480, 640]) };
        robocar_tflite::convert_file(&onnx, &tflite_file, &options).unwrap();
        let f = tflite_file.clone();
        engines.push(("TensorFlow Lite".into(), Arc::new(move || Box::new(Tflite(robocar_tflite::Model::load(&f, robocar_tflite::Accelerator::Cpu, threads).unwrap())) as Box<dyn Engine>)));
    }
    let tract = Tract::load(&onnx, threads).unwrap();
    for photo_path in photo.split(',') {
        let photo = image::open(photo_path).unwrap().to_rgb8();
        let Some(cut) = person_from(&photo, &tract) else {
            eprintln!("{photo_path}: no whole person standing in it");
            continue;
        };
        eprintln!("{photo_path}: a person of {}x{} px", cut.width(), cut.height());
        let tall = 1.7;
        let wide = tall * cut.width() as f64 / cut.height() as f64;
        for (name, make) in &engines {
            for phone in [Phone { sensor_orientation: 90, turned: 270, pitch_deg: 4.0 }, Phone { sensor_orientation: 90, turned: 0, pitch_deg: 4.0 }] {
                let rotation = orientation::image_rotation(phone.sensor_orientation, phone.turned);
                let (uw, uh) = phone.upright_size();
                let hfov = LENS.hfov_deg(STREAM, rotation).unwrap();
                let make = make.clone();
                let mut d = with_engine(DetectorConfig { max_rate: 60.0, ..DetectorConfig::default() }, move || make());
                for (ahead, left) in [(2.0, 0.0), (3.0, -1.0), (4.0, 0.8), (6.0, 0.0)] {
                    let things = [Thing { kind: Kind::Photo, ahead, left, wide, tall }, cone(2.5, 1.2)];
                    let upright = render(Cam { height: 0.2, pitch_deg: 4.0, hfov_deg: hfov }, uw, uh, &things, Some(&cut));
                    let (rgb, pose, _) = camera_frame(phone, &encode(&phone.sensor_buffer(&upright), false), YuvRange::Full);
                    let out = seen(&mut d, &rgb, pose);
                    let truth = ahead.hypot(left);
                    let p = out.objects.iter().filter(|o| o.class_name == "person").min_by(|a, b| (a.y - left as f32).abs().total_cmp(&(b.y - left as f32).abs()));
                    let Some(p) = p else { panic!("{name}, {phone:?}: no person at {ahead} m, {left} m left: {}", summary(&out)) };
                    eprintln!("  {name}, rotation {rotation}: person at {truth:.2} m ({left:+.1} m left): {:.2} m, {:+.2} m left, score {:.2}, in path {}", p.distance, p.y, p.score, p.in_path);
                    // The model's box is a little loose or tight at the feet: 15 %.
                    assert!((p.distance as f64 / truth - 1.0).abs() < 0.15, "{name}: {p:?}");
                    assert!((p.y as f64 - left).abs() < 0.25 + 0.05 * truth, "{name}: {p:?}");
                    assert!(left == 0.0 || (p.y > 0.0) == (left > 0.0), "{name}: the wrong side: {p:?}");
                    if left == 0.0 && ahead <= 3.0 {
                        assert!(p.in_path, "{name}: {p:?}");
                        let (v, state, why) = governed(&out, hfov);
                        assert!(v == 0.0 && state == st::STOP_PERSON, "{name}: {v} {state} {why}");
                    }
                }
            }
        }
    }
    // The photos themselves to the cone colour detector (an orange door, red-white posts,
    // a pink coat): what it takes for cones, with and without the floor check (the photos
    // are taken from eye height, not 20 cm up, so the check is only indicative).
    for photo_path in photo.split(',') {
        let img = image::imageops::resize(&image::open(photo_path).unwrap().to_rgb8(), 640, 480, image::imageops::FilterType::Triangle);
        let cfg = DetectorConfig::default();
        let all = find_cones(&img, &cfg);
        let mut d = Detector::new(DetectorConfig { max_rate: 1000.0, ..cfg }, None);
        let floor = d.process(&Arc::new(img), Instant::now(), CameraPose { hfov_deg: None, pitch_deg: Some(0.0), ..CameraPose::default() });
        eprintln!("{photo_path}: {} orange blobs of cone shape {:?}; on the floor of a camera 20 cm up: {}", all.len(), all.iter().map(|c| c.bbox).collect::<Vec<_>>(), summary(&floor));
    }
    // The time of each stage, at the phone's size (release build for meaningful numbers).
    let photo = image::open(photo.split(',').next().unwrap()).unwrap().to_rgb8();
    let frame = image::imageops::resize(&photo, 640, 480, image::imageops::FilterType::Triangle);
    let buffer = encode(&frame, false);
    let time = |what: &str, runs: u32, f: &mut dyn FnMut()| {
        f();
        let t = Instant::now();
        for _ in 0..runs {
            f();
        }
        eprintln!("  {what}: {:.2} ms", t.elapsed().as_secs_f64() * 1e3 / runs as f64);
    };
    eprintln!("time per 640x480 frame:");
    for rotation in [0, 90] {
        time(&format!("YUV_420_888 (NV21) to RGB, rotated {rotation}°"), 50, &mut || {
            std::hint::black_box(yuv::yuv420_to_rgb(&buffer.planes(), rotation, YuvRange::Full).unwrap());
        });
    }
    time("letterbox into 480x640", 50, &mut || {
        std::hint::black_box(yolo::letterbox(&frame, 640, 480));
    });
    time("letterbox a portrait 480x640 frame", 50, &mut || {
        std::hint::black_box(yolo::letterbox(&image::imageops::rotate90(&frame), 640, 480));
    });
    let lb = yolo::letterbox(&frame, 640, 480);
    for (name, make) in &engines {
        let e = make();
        let mut out = Vec::new();
        time(&format!("{name}, {threads} threads ({})", e.name()), 10, &mut || out = e.run(&lb.input).unwrap());
        time("decode and NMS", 50, &mut || {
            std::hint::black_box(yolo::decode(&out, 0.35, &lb, [480, 640], 640, 480).unwrap());
        });
    }
    let cfg = DetectorConfig::default();
    let frame = Arc::new(frame);
    time("cone colour detector", 50, &mut || {
        std::hint::black_box(find_cones(&frame, &cfg));
    });
    // A new detector each time: one kept would wait out its rate cap (60 frames/s at most).
    time("detector without the model (cones, placing)", 50, &mut || {
        std::hint::black_box(Detector::new(cfg.clone(), None).process(&frame, Instant::now(), CameraPose { hfov_deg: Some(66.0), pitch_deg: Some(3.0), ..CameraPose::default() }));
    });
    let _ = std::fs::remove_file(&tflite_file);
}

/// Real cones have white reflective bands (one on a 45 cm cone, two on a 70 cm one), which
/// cut their orange into parts. The parts above a band were placed as cones of their own
/// standing where the band is, far behind the real one (one 4.8 m away was reported at
/// 10.7 m by a camera 50 cm up tilted 15°, and the part below, wide and low, was no cone
/// shape at all). Each cone is now one cone, at its foot.
#[test]
fn a_cone_with_white_bands_is_one_cone_at_its_foot() {
    let hfov = LENS.hfov_deg(STREAM, 0).unwrap();
    for (height, pitch) in [(0.5, 15.0), (0.3, 8.0), (0.2, 0.0), (0.2, 5.0)] {
        for ahead in [1.0, 1.5, 2.0, 3.0, 4.0, 4.8] {
            for (kind, wide, tall) in [(Kind::Cone, 0.3, 0.45), (Kind::TallCone, 0.36, 0.7)] {
                let thing = Thing { kind, ahead, left: -0.3, wide, tall };
                let img = Arc::new(render(Cam { height, pitch_deg: pitch, hfov_deg: hfov }, 640, 480, &[thing], None));
                let cfg = DetectorConfig { max_rate: 1000.0, camera_height: height, ..DetectorConfig::default() };
                let out = Detector::new(cfg, None).process(&img, Instant::now(), CameraPose { hfov_deg: Some(hfov), pitch_deg: Some(pitch), ..CameraPose::default() });
                let what = format!("{kind:?} {ahead} m ahead, camera {height} m up, tilted {pitch}°");
                let foot_rows = 320.0 / (hfov / 2.0).to_radians().tan() * (((height / ahead).atan() + pitch.to_radians()).tan() - pitch.to_radians().tan());
                // Too far and low to see (a few cells): nothing, which is no false cone.
                if out.objects.is_empty() && foot_rows < 25.0 {
                    continue;
                }
                assert_eq!(out.objects.len(), 1, "{what}: {}", summary(&out));
                let c = &out.objects[0];
                let truth = ahead.hypot(0.3);
                assert!((c.distance as f64 / truth - 1.0).abs() < 0.03 + 4.5 / foot_rows, "{what}: {c:?}");
            }
        }
    }
}
