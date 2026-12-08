use super::*;
use crate::engine::Engine;
use crate::yolo::Output;
use image::Rgb;
use std::sync::atomic::{AtomicBool, Ordering};

const W: u32 = 640;
const H: u32 = 480;

/// A model that finds the given objects (class, box in model input pixels: cx, cy, w, h)
/// in every frame, once `ready` is set. Its input is the phone's, 480x640.
struct Fake(Vec<(usize, [f32; 4])>);

impl Engine for Fake {
    fn run(&self, input: &[f32]) -> anyhow::Result<Vec<Output>> {
        assert_eq!(input.len(), 3 * 480 * 640);
        let objects: Vec<_> = self.0.iter().map(|&(cls, [cx, cy, w, h])| (cls, [cx - w / 2.0, cy - h / 2.0, cx + w / 2.0, cy + h / 2.0], 0.9)).collect();
        Ok(vec![yolo::fake_head(480, 640, 80, &objects)])
    }
    fn input_shape(&self) -> [usize; 4] {
        [1, 3, 480, 640]
    }
    fn name(&self) -> String {
        "fake".into()
    }
}

/// A detector whose model is `Fake(objects)`, loaded once `ready` is set.
fn detector(cfg: DetectorConfig, objects: Vec<(usize, [f32; 4])>, ready: Arc<AtomicBool>) -> Detector {
    let mut d = Detector::new(cfg, None);
    let objects = Arc::new(objects);
    d.model = Some(Model::start(
        move || {
            while !ready.load(Ordering::SeqCst) {
                std::thread::sleep(Duration::from_millis(2));
            }
            Ok((Box::new(Fake(objects.to_vec())) as Box<dyn Engine>, "fake".into()))
        },
        |e, img, conf| yolo::detect(&**e, img, conf),
    ));
    d
}

fn fast() -> DetectorConfig {
    DetectorConfig { max_rate: 60.0, ..DetectorConfig::default() }
}

fn grey() -> Arc<RgbImage> {
    Arc::new(RgbImage::from_pixel(W, H, Rgb([90, 90, 90])))
}

/// Process frames until the model has seen one.
fn until_seen(d: &mut Detector, img: &Arc<RgbImage>, pose: CameraPose) -> Detections {
    let end = Instant::now() + Duration::from_secs(10);
    loop {
        let out = d.process(img, Instant::now(), pose);
        if out.people_checked() || Instant::now() > end {
            return out;
        }
    }
}

/// The geometry of a phone 20 cm up, level, 40 cm ahead of the rear axle, 66° wide.
fn level() -> Geometry {
    configured_geometry(&DetectorConfig::default(), None, Some(0.0))
}

fn person(bbox: BBox) -> Found {
    Found { class: "person".into(), score: 0.9, bbox, by_colour: false }
}

/// The box of something `tall` m high and `wide` m wide standing `ahead` m in front of a
/// level camera `height` up, `left` m to the left.
fn standing(g: &Geometry, ahead: f64, left: f64, tall: f64, wide: f64) -> BBox {
    let f = g.cal.focal_px(W);
    let (cx, cy) = (W as f64 / 2.0 - f * left / ahead, H as f64 / 2.0);
    let row = |up: f64| (cy + f * (g.cal.height - up) / ahead) as f32;
    BBox { x1: (cx - f * wide / 2.0 / ahead) as f32, y1: row(tall), x2: (cx + f * wide / 2.0 / ahead) as f32, y2: row(0.0) }
}

#[test]
fn reads_the_detector_table() {
    let cfg: DetectorConfig = toml::from_str("conf = 0.5\nclasses = [\"person\"]\ncamera_height = 0.3\nthreads = 2").unwrap();
    assert_eq!((cfg.conf, cfg.classes.as_slice(), cfg.camera_height, cfg.threads), (0.5, &["person".to_string()][..], 0.3, 2));
    assert_eq!(cfg.max_rate, 15.0, "the rest keeps its defaults");
    assert_eq!(toml::from_str::<DetectorConfig>("").unwrap(), DetectorConfig::default());
    assert!(toml::from_str::<DetectorConfig>("f16 = true").is_err(), "a key that does not exist is an error, not ignored");
    assert_eq!(toml::from_str::<DetectorConfig>("accelerator = \"gpu\"").unwrap().accelerator, Accelerator::Gpu);
    assert_eq!(DetectorConfig::default().accelerator, Accelerator::Auto);
    assert!(toml::from_str::<DetectorConfig>("accelerator = \"tpu\"").is_err());
}

#[test]
fn a_person_is_placed_where_their_feet_meet_the_ground() {
    let g = level();
    let cfg = DetectorConfig::default();
    let o = &place(&[person(standing(&g, 2.0, 0.0, 1.7, 0.5))], &g, W, H, &cfg)[0];
    assert!((o.distance - 2.0).abs() < 0.01 && (o.x - 2.4).abs() < 0.01 && o.y.abs() < 0.01 && o.bearing.abs() < 1e-3 && o.in_path, "{o:?}");
    // 1.2 m to the left: the car's band is 0.3 m either side, a person's 0.6 m; their near
    // edge is 0.95 m out. Someone 0.7 m out (near edge 0.5 m) is in the path, a car there
    // is not.
    let o = &place(&[person(standing(&g, 2.0, 1.2, 1.7, 0.5))], &g, W, H, &cfg)[0];
    assert!((o.y - 1.2).abs() < 0.01 && (o.bearing - 0.540).abs() < 0.01 && !o.in_path, "{o:?}");
    let near = standing(&g, 2.0, 0.7, 1.7, 0.4);
    assert!(place(&[person(near)], &g, W, H, &cfg)[0].in_path);
    let car = Found { class: "car".into(), ..person(near) };
    assert!(!place(&[car], &g, W, H, &cfg)[0].in_path);
    // Beyond in_path_range nothing is in the path.
    assert!(!place(&[person(standing(&g, 5.0, 0.0, 1.7, 0.5))], &g, W, H, &cfg)[0].in_path);
}

#[test]
fn a_tilted_camera_and_one_that_is_aimed_aside() {
    // Tilted 10° down: the same person 3 m ahead is lower in the image.
    let tilted = configured_geometry(&DetectorConfig::default(), None, Some(10.0));
    let c = &tilted.cal;
    let (f, th) = (c.focal_px(W), 10f64.to_radians());
    // Camera coordinates of the person's feet (3 m ahead, 0.2 m down).
    let (z, yc) = (3.0 * th.cos() + 0.2 * th.sin(), -3.0 * th.sin() + 0.2 * th.cos());
    let bottom = (H as f64 / 2.0 + f * yc / z) as f32;
    // A person's height: the size now counts too (a box of 150 px, a 0.9 m child at this
    // distance, used to be the fixture).
    let top = pixel(&tilted, 3.0, 0.0, 1.7).1 as f32;
    let b = BBox { x1: 300.0, y1: top, x2: 340.0, y2: bottom };
    let o = &place(&[person(b)], &tilted, W, H, &DetectorConfig::default())[0];
    assert!((o.distance - 3.0).abs() < 0.02, "{o:?}");
    // Aimed 10° to the left: something straight ahead of the camera is 10° left of the car.
    let cfg = DetectorConfig { camera_yaw_deg: 10.0, ..DetectorConfig::default() };
    let g = configured_geometry(&cfg, None, Some(0.0));
    let o = &place(&[person(standing(&level(), 2.0, 0.0, 1.7, 0.5))], &g, W, H, &cfg)[0];
    assert!((o.bearing.to_degrees() - 10.0).abs() < 0.3 && (o.distance - 2.0).abs() < 0.02, "{o:?}");
}

#[test]
fn without_the_feet_in_view_the_distance_is_a_bound() {
    let g = level();
    let f = g.cal.focal_px(W);
    // A box cut off by the bottom of the image, 400 px high. This used to be placed by its
    // size, 1.7 m tall: 2.1 m. But a person standing 2.1 m ahead has their feet in view
    // (row 287): with the feet below the picture they are nearer than where its bottom row
    // meets the ground, 0.41 m (0.45 m with the tilt's error).
    let b = BBox { x1: 200.0, y1: 80.0, x2: 440.0, y2: H as f32 };
    let o = &place(&[person(b)], &g, W, H, &DetectorConfig::default())[0];
    assert!(o.distance < 0.6 && o.in_path && o.range_method == RangeMethod::Edge, "{o:?}");
    // Cut by the top only (the head out of view): the feet place them, as before.
    let near = standing(&g, 1.0, 0.0, 1.7, 0.5);
    assert!(near.y1 < 0.0);
    let o = &place(&[person(BBox { y1: 0.0, ..near })], &g, W, H, &DetectorConfig::default())[0];
    assert!((o.distance - 1.0).abs() < 0.03 && o.in_path, "{o:?}");
    // A stop sign does not stand on the ground; an unknown class gets no distance.
    let sign = Found { class: "stop sign".into(), ..person(BBox { x1: 300.0, y1: 100.0, x2: 340.0, y2: 140.0 }) };
    assert!((place(std::slice::from_ref(&sign), &g, W, H, &DetectorConfig::default())[0].distance as f64 - f * 0.75 / 40.0).abs() < 0.02);
    let chair = Found { class: "chair".into(), ..sign };
    let o = &place(&[chair], &g, W, H, &DetectorConfig::default())[0];
    assert!(o.distance.is_nan() && o.x.is_nan() && !o.in_path && o.bearing.abs() < 0.01, "{o:?}");
}

/// A 640x480 grey frame with an orange cone shape, 80 px wide and 120 px tall, its foot
/// on row `bottom`.
fn cone_frame(bottom: u32) -> Arc<RgbImage> {
    let mut img = RgbImage::from_pixel(W, H, Rgb([90, 90, 90]));
    for y in bottom - 120..bottom {
        let half = (y + 120 - bottom) as f32 / 120.0 * 30.0;
        for x in 280..360u32 {
            if (x as f32 + 0.5 - 320.0).abs() <= half.max(3.0) {
                img.put_pixel(x, y, Rgb([250, 90, 10]));
            }
        }
    }
    Arc::new(img)
}

#[test]
fn cones_are_found_by_colour_and_must_stand_on_the_floor() {
    let mut d = Detector::new(fast(), None);
    let gravity = CameraPose { hfov_deg: None, pitch_deg: Some(0.0), ..CameraPose::default() };
    // Its foot 120 rows below the middle of a level camera 20 cm up: 0.8 m ahead, 37 cm tall.
    let out = d.process(&cone_frame(360), Instant::now(), gravity);
    assert_eq!(out.objects.len(), 1, "{:?}", out.objects);
    let c = &out.objects[0];
    let f = level().cal.focal_px(W);
    assert_eq!(c.class_name, "traffic cone");
    assert!((c.distance as f64 - 0.2 * f / 120.0).abs() < 0.03 && c.in_path && out.inference_ms == 0.0, "{c:?}");
    // The same shape above the horizon is no cone on the floor (an orange shirt, a face) ...
    assert!(d.process(&cone_frame(200), Instant::now(), gravity).objects.is_empty());
    // ... unless the tilt is not measured: then every blob is kept, as before the Pi knew
    // the floor, and its distance comes from its size.
    let mut d = Detector::new(fast(), None);
    let out = d.process(&cone_frame(200), Instant::now(), CameraPose::default());
    assert!(out.objects.len() == 1 && (out.objects[0].distance as f64 - f * 0.45 / 120.0).abs() < 0.03, "{:?}", out.objects);
    // The check and the cone detector can be turned off.
    let mut d = Detector::new(DetectorConfig { cone_floor_check: false, ..fast() }, None);
    assert_eq!(d.process(&cone_frame(200), Instant::now(), gravity).objects.len(), 1);
    let mut d = Detector::new(DetectorConfig { cone_detector: false, ..fast() }, None);
    assert!(d.process(&cone_frame(360), Instant::now(), gravity).objects.is_empty());
    assert!(Detector::new(fast(), None).process(&grey(), Instant::now(), gravity).objects.is_empty());
}

#[test]
fn frames_the_model_did_not_see_have_no_inference_time() {
    let ready = Arc::new(AtomicBool::new(false));
    // A person in the middle of the model input, which is the camera's frame.
    let mut d = detector(fast(), vec![(0, [320.0, 200.0, 60.0, 200.0])], ready.clone());
    let pose = CameraPose { hfov_deg: Some(66.0), pitch_deg: Some(0.0), ..CameraPose::default() };
    // While it loads: frames go on at once, with cones but nothing from the model.
    let t = Instant::now();
    for _ in 0..5 {
        let out = d.process(&cone_frame(360), Instant::now(), pose);
        assert!(out.inference_ms == 0.0 && !out.people_checked() && out.objects.len() == 1, "{out:?}");
    }
    assert!(t.elapsed() < Duration::from_secs(1));
    assert_eq!(d.model_status(), "loading");
    ready.store(true, Ordering::SeqCst);
    let out = until_seen(&mut d, &cone_frame(360), pose);
    assert!(out.inference_ms > 0.0, "{out:?}");
    let p = out.objects.iter().find(|o| o.class_name == "person").expect("person");
    assert!((p.x1 - 290.0).abs() < 0.1 && (p.y1 - 100.0).abs() < 0.1 && (p.y2 - 300.0).abs() < 0.1, "{p:?}");
    assert!(p.distance.is_finite() && p.in_path);
    assert!(d.model_status().starts_with("ready: fake, "), "{}", d.model_status());
}

#[test]
fn a_model_that_cannot_load_says_why_and_the_cones_go_on() {
    let mut d = Detector::new(fast(), Some(PathBuf::from("/nonexistent/LibreYOLO9t.onnx")));
    let end = Instant::now() + Duration::from_secs(10);
    while !d.model_status().starts_with("failed") && Instant::now() < end {
        let out = d.process(&cone_frame(360), Instant::now(), CameraPose::default());
        assert!(out.inference_ms == 0.0 && out.objects.len() == 1);
    }
    let s = d.model_status();
    assert!(s.starts_with("failed: load /nonexistent/LibreYOLO9t.onnx") && s.contains("trying again in"), "{s}");
    assert_eq!(Detector::new(fast(), None).model_status(), "off (no model)");
}

#[test]
fn only_the_configured_classes_are_reported() {
    let ready = Arc::new(AtomicBool::new(true));
    // A person and an airplane (COCO 4), apart.
    let objects = vec![(0, [200.0, 200.0, 60.0, 200.0]), (4, [450.0, 100.0, 80.0, 40.0])];
    let classes = |d: &mut Detector| {
        let mut c: Vec<String> = until_seen(d, &grey(), CameraPose::default()).objects.into_iter().map(|o| o.class_name).collect();
        c.sort();
        c
    };
    assert_eq!(classes(&mut detector(fast(), objects.clone(), ready.clone())), ["person"]);
    assert_eq!(classes(&mut detector(DetectorConfig { classes: vec![], ..fast() }, objects.clone(), ready.clone())), ["airplane", "person"]);
    // A custom model's names.
    let dir = std::env::temp_dir().join(format!("robocar_vision_names_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let names = dir.join("names.txt");
    std::fs::write(&names, "pedestrian\n\nrider\nlorry\ncone\nplane\n").unwrap();
    let cfg = DetectorConfig { classes: vec!["plane".into(), "pedestrian".into()], class_names: names.display().to_string(), ..fast() };
    assert_eq!(classes(&mut detector(cfg, objects.clone(), ready.clone())), ["pedestrian", "plane"]);
    let _ = std::fs::remove_dir_all(&dir);
    // A class index past the names still gets a name.
    let cfg = DetectorConfig { classes: vec![], class_names: "/nonexistent/names.txt".into(), ..fast() };
    assert_eq!(classes(&mut detector(cfg, vec![(79, [200.0, 200.0, 60.0, 60.0])], ready)), ["toothbrush"], "unreadable names: COCO");
}

#[test]
fn frames_are_processed_at_most_max_rate_times_a_second() {
    let mut d = Detector::new(DetectorConfig { max_rate: 20.0, ..DetectorConfig::default() }, None);
    let t = Instant::now();
    for _ in 0..5 {
        d.process(&grey(), Instant::now(), CameraPose::default());
    }
    // The first at once, then 50 ms apart.
    let e = t.elapsed();
    assert!(e >= Duration::from_millis(195) && e < Duration::from_millis(600), "{e:?}");
}

#[test]
fn the_tilt_follows_gravity_smoothly_and_can_be_forgotten() {
    let mut d = Detector::new(fast(), None);
    let t0 = Instant::now();
    let at = |ms: u64| t0 + Duration::from_millis(ms);
    let pose = |p: f64| CameraPose { hfov_deg: Some(70.0), pitch_deg: Some(p), ..CameraPose::default() };
    assert!(d.calibration_summary().contains("field of view 66.0° (configured)") && d.calibration_summary().contains("tilted 0.0° down (configured, ±2.1°)"));
    let g = d.geometry_for(at(0), pose(5.0));
    assert_eq!((g.cal.pitch_deg, g.cal.hfov_deg, g.pitch_from_gravity, g.hfov_from_camera), (5.0, 70.0, true, true));
    // A jolt to 15° for one frame 100 ms later moves it by about a tenth.
    let g = d.geometry_for(at(100), pose(15.0));
    assert!((g.cal.pitch_deg - 5.95).abs() < 0.05, "{}", g.cal.pitch_deg);
    // Held at 15° for 5 s, it gets there (within 1 %).
    let mut p = 0.0;
    for i in 1..=50 {
        p = d.geometry_for(at(100 + 100 * i), pose(15.0)).cal.pitch_deg;
    }
    assert!((p - 15.0).abs() < 0.15, "{p}");
    // Readings that are not numbers or not a tilt are ignored; without readings the last
    // one holds for 2 s, then the configured tilt is used.
    assert_eq!(d.geometry_for(at(5200), pose(f64::NAN)).cal.pitch_deg, p);
    assert_eq!(d.geometry_for(at(5300), pose(170.0)).cal.pitch_deg, p);
    let g = d.geometry_for(at(9000), CameraPose::default());
    assert_eq!((g.cal.pitch_deg, g.cal.hfov_deg, g.pitch_from_gravity, g.hfov_from_camera), (0.0, 66.0, false, false));
    // After recalibrate the next reading counts in full.
    d.geometry_for(at(9100), pose(15.0));
    d.recalibrate();
    assert_eq!(d.geometry_for(at(9200), pose(3.0)).cal.pitch_deg, 3.0);
    d.process(&grey(), at(9300), pose(3.0));
    assert_eq!(
        d.calibration_summary(),
        "field of view 70.0° (camera), aimed straight ahead (configured), 0.40 m ahead of the rear axle and 0.20 m high (configured), tilted 3.0° down (gravity, ±1.1°)"
    );
}

#[test]
fn the_detector_can_be_moved_to_the_apps_detector_thread() {
    fn send<T: Send>() {}
    send::<Detector>();
}

/// The real model's engines find the same objects in photos: tract on the ONNX file (the
/// host's engine), robocar_tflite's own interpreter of the converted graph, and with
/// ROBOCAR_TFLITE_LIB the TensorFlow Lite library on the .tflite file (as on the phone,
/// with XNNPACK), float32 and float16 weights; at 640x640 the decoding here also matches
/// the export's own. Prints the objects and the time per frame:
/// ROBOCAR_TEST_ONNX=<LibreYOLO9t.onnx> ROBOCAR_TEST_PHOTO=<a.jpg>[,<b.jpg>...]
/// [ROBOCAR_TFLITE_LIB=<libtensorflowlite_c.so>] [ROBOCAR_TEST_SIZE=480x640,640x640]
/// cargo test --release -p robocar_vision the_engines_find -- --nocapture
#[cfg(not(target_os = "android"))]
#[test]
fn the_engines_find_the_same_objects() {
    use crate::engine::tract::Tract;
    let (Some(onnx), Some(photos)) = (std::env::var_os("ROBOCAR_TEST_ONNX"), std::env::var("ROBOCAR_TEST_PHOTO").ok()) else {
        eprintln!("ROBOCAR_TEST_ONNX or ROBOCAR_TEST_PHOTO not set: skipping the real model");
        return;
    };
    let onnx = PathBuf::from(onnx);
    let bytes = std::fs::read(&onnx).unwrap();
    let sizes: Vec<[usize; 2]> = std::env::var("ROBOCAR_TEST_SIZE")
        .unwrap_or_else(|_| "480x640,640x640".into())
        .split(',')
        .map(|s| {
            let (h, w) = s.trim().split_once('x').unwrap();
            [h.parse().unwrap(), w.parse().unwrap()]
        })
        .collect();
    let lib = std::env::var_os("ROBOCAR_TFLITE_LIB").is_some();
    // LibreYOLO's default threshold.
    let conf = 0.25;
    let show = |name: &str, d: &[yolo::Det]| {
        let list: Vec<String> = d.iter().map(|d| format!("{}@{:.2}[{:.0} {:.0} {:.0} {:.0}]", yolo::COCO[d.cls], d.score, d.x1, d.y1, d.x2, d.y2)).collect();
        eprintln!("    {name}: {} objects: {}", d.len(), list.join(" "));
    };
    // The same objects: same class, boxes overlapping by `iou` or more, scores within
    // `ds`; an object scoring within 0.03 of the threshold may be on either side of it.
    let same = |a: &[yolo::Det], b: &[yolo::Det], iou: f32, ds: f32| {
        let overlap = |p: &yolo::Det, q: &yolo::Det| {
            let i = (p.x2.min(q.x2) - p.x1.max(q.x1)).max(0.0) * (p.y2.min(q.y2) - p.y1.max(q.y1)).max(0.0);
            i / ((p.x2 - p.x1) * (p.y2 - p.y1) + (q.x2 - q.x1) * (q.y2 - q.y1) - i)
        };
        for (x, y) in [(a, b), (b, a)] {
            for p in x.iter().filter(|p| p.score >= conf + 0.03) {
                assert!(y.iter().any(|q| q.cls == p.cls && overlap(p, q) >= iou && (p.score - q.score).abs() <= ds), "{p:?} not in {y:?}");
            }
        }
    };
    let timed = |e: &dyn Engine, img: &RgbImage, runs: usize| {
        let mut d = yolo::detect(e, img, conf).unwrap();
        let t = Instant::now();
        for _ in 0..runs {
            d = yolo::detect(e, img, conf).unwrap();
        }
        (d, t.elapsed().as_secs_f64() * 1e3 / runs.max(1) as f64)
    };
    for photo in photos.split(',') {
        let img = image::open(photo).unwrap().to_rgb8();
        eprintln!("{photo} ({}x{}):", img.width(), img.height());
        for &[h, w] in &sizes {
            let tract = Tract::load_with(&onnx, 4, [h, w], false).unwrap();
            let (want, ms) = timed(&tract, &img, 3);
            eprintln!("  {h}x{w}: tract, 4 threads: {ms:.0} ms/frame");
            show("tract", &want);
            if [h, w] == [640, 640] {
                // The export's own decoding (DFL, anchors, strides, sigmoid) against ours.
                let whole = Tract::load_with(&onnx, 4, [h, w], true).unwrap();
                let lb = yolo::letterbox(&img, w, h);
                let (full, raw) = (whole.run(&lb.input).unwrap(), tract.run(&lb.input).unwrap());
                let anchors = yolo::anchors(h, w);
                let head = yolo::Head::new(&raw[0], anchors.len()).unwrap();
                let (n, f) = (anchors.len(), &full[0].data);
                assert_eq!(full[0].shape, [1, 84, n]);
                let (mut eb, mut es, mut seen) = (0f32, 0f32, 0);
                for (i, &a) in anchors.iter().enumerate() {
                    for c in 0..80 {
                        es = es.max((f[(4 + c) * n + i] - 1.0 / (1.0 + (-head.logit(c, i)).exp())).abs());
                    }
                    if (0..80).any(|c| f[(4 + c) * n + i] >= 0.1) {
                        seen += 1;
                        let b = head.bbox(i, a);
                        for k in 0..4 {
                            eb = eb.max((f[k * n + i] - b[k]).abs());
                        }
                    }
                }
                eprintln!("    decoding here vs the export's: max abs error {eb} px (boxes of the {seen} anchors scoring 0.1+), {es} (scores)");
                assert!(seen > 0 && eb < 0.01 && es < 1e-5);
            }
            for fp16 in [false, true] {
                let options = robocar_tflite::Options { fp16, output: None, size: Some([h, w]) };
                let weights = if fp16 { "float16" } else { "float32" };
                let reference = Reference { bytes: bytes.clone(), options: options.clone(), input: [1, 3, h, w] };
                let (got, _) = timed(&reference, &img, 0);
                eprintln!("  {h}x{w}, {weights} weights: robocar_tflite's interpreter");
                show("interpreter", &got);
                let (iou, ds) = if fp16 { (0.9, 0.03) } else { (0.99, 0.001) };
                same(&want, &got, iou, ds);
                if lib {
                    let file = std::env::temp_dir().join(format!("robocar_vision_test_{}_{h}x{w}_{fp16}.tflite", std::process::id()));
                    robocar_tflite::convert_file(&onnx, &file, &options).unwrap();
                    let size = std::fs::metadata(&file).unwrap().len();
                    let m = robocar_tflite::Model::load(&file, robocar_tflite::Accelerator::Cpu, 4).unwrap();
                    std::fs::remove_file(&file).unwrap();
                    let e = Tflite(m);
                    let (got, ms) = timed(&e, &img, 10);
                    eprintln!("  {h}x{w}, {weights} weights, {size} bytes: {}: {ms:.1} ms/frame (letterbox, run, decode)", e.name());
                    show("TensorFlow Lite", &got);
                    same(&want, &got, iou, ds);
                }
            }
        }
    }
}

/// robocar_tflite's interpreter as an engine.
#[cfg(not(target_os = "android"))]
struct Reference {
    bytes: Vec<u8>,
    options: robocar_tflite::Options,
    input: [usize; 4],
}

#[cfg(not(target_os = "android"))]
impl Engine for Reference {
    fn run(&self, input: &[f32]) -> anyhow::Result<Vec<Output>> {
        let out = robocar_tflite::reference_run(&self.bytes, &self.options, input).map_err(anyhow::Error::msg)?;
        Ok(out.into_iter().map(|o| Output { name: o.name, shape: o.shape, data: o.data }).collect())
    }
    fn input_shape(&self) -> [usize; 4] {
        self.input
    }
    fn name(&self) -> String {
        "robocar_tflite's interpreter".into()
    }
}

/// The TensorFlow Lite library as an engine, as on the phone.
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

// ---------------------------------------------------------------------------------------
// Every situation the detector can meet: frames of every size and content, many and
// overlapping objects, the edges, the thresholds, the class names, the geometry at every
// tilt, height, field of view and aim, the cone colour detector against what is orange
// and is no cone, the rate, the model's states, threads; then the real model on
// synthetic and night frames with every engine.
// ---------------------------------------------------------------------------------------

/// A model of input `size` ([h, w]) whose head finds `objects` (class, box x1 y1 x2 y2
/// in input pixels, score) in every frame; `classes` classes.
struct Heads {
    size: [usize; 2],
    classes: usize,
    objects: Vec<(usize, [f32; 4], f32)>,
}

impl Engine for Heads {
    fn run(&self, input: &[f32]) -> anyhow::Result<Vec<Output>> {
        assert_eq!(input.len(), 3 * self.size[0] * self.size[1]);
        Ok(vec![yolo::fake_head(self.size[0], self.size[1], self.classes, &self.objects)])
    }
    fn input_shape(&self) -> [usize; 4] {
        [1, 3, self.size[0], self.size[1]]
    }
    fn name(&self) -> String {
        "heads".into()
    }
}

/// Deterministic pseudo-random bytes.
fn bytes(n: usize, seed: u64) -> Vec<u8> {
    let mut s = seed.wrapping_mul(6364136223846793005) | 1;
    (0..n)
        .map(|_| {
            s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (s >> 56) as u8
        })
        .collect()
}

/// The frame sizes a camera, a test or a bug could hand over.
const ODD_SIZES: [(u32, u32); 14] = [(1, 1), (1, 1000), (1000, 1), (2, 3), (13, 7), (333, 777), (641, 479), (640, 480), (480, 640), (1280, 720), (720, 1280), (4000, 3000), (64, 64), (3, 2000)];

#[test]
fn letterbox_fits_frames_of_every_size_and_aspect() {
    for (w0, h0) in ODD_SIZES {
        let img = RgbImage::from_pixel(w0, h0, Rgb([200, 100, 50]));
        for [h, w] in [[480usize, 640usize], [640, 640], [640, 480]] {
            let lb = yolo::letterbox(&img, w, h);
            assert_eq!(lb.input.len(), 3 * w * h);
            // Scaled to fit (rounded down), centred.
            let r = (w as f64 / w0 as f64).min(h as f64 / h0 as f64);
            let (nw, nh) = (((w0 as f64 * r) as usize).clamp(1, w), ((h0 as f64 * r) as usize).clamp(1, h));
            assert_eq!((lb.pad_x as usize, lb.pad_y as usize), ((w - nw) / 2, (h - nh) / 2), "{w0}x{h0} into {w}x{h}");
            assert!((lb.scale as f64 / r - 1.0).abs() < 1e-6, "{} vs {r}", lb.scale);
            // The picture inside, grey around it: a one-colour frame stays its colour.
            let at = |c: usize, x: usize, y: usize| lb.input[c * w * h + y * w + x];
            let (cx, cy) = (lb.pad_x as usize + nw / 2, lb.pad_y as usize + nh / 2);
            assert!((at(0, cx, cy) - 200.0 / 255.0).abs() < 1e-5 && (at(2, cx, cy) - 50.0 / 255.0).abs() < 1e-5, "{w0}x{h0}");
            if lb.pad_x > 0 {
                assert!((at(1, 0, cy) - 114.0 / 255.0).abs() < 1e-6);
            }
            if lb.pad_y > 0 {
                assert!((at(1, cx, h - 1) - 114.0 / 255.0).abs() < 1e-6);
            }
            assert!(lb.input.iter().all(|v| (0.0..=1.0).contains(v)));
        }
    }
    // No pixels at all: all padding, no panic.
    for (w0, h0) in [(0, 0), (0, 10), (10, 0)] {
        let lb = yolo::letterbox(&RgbImage::new(w0, h0), 640, 480);
        assert!(lb.input.len() == 3 * 640 * 480 && lb.input.iter().all(|&v| v == 114.0 / 255.0));
    }
}

/// A box the model finds in its input comes back where it is in the frame, at every
/// frame size and input size, and never outside the frame.
#[test]
fn boxes_map_back_into_frames_of_every_size() {
    for (w0, h0) in ODD_SIZES {
        for size in [[480usize, 640usize], [640, 640]] {
            let [h, w] = size;
            let img = RgbImage::new(w0, h0);
            let lb = yolo::letterbox(&img, w, h);
            // An object in the middle of the frame, a quarter of it each way (clipped to
            // what the fake head can draw: 15 cells of 16 px from its anchor).
            let (fx1, fy1, fx2, fy2) = (w0 as f32 * 0.375, h0 as f32 * 0.375, w0 as f32 * 0.625, h0 as f32 * 0.625);
            let to_input = |x: f32, y: f32| (x * lb.scale + lb.pad_x as f32, y * lb.scale + lb.pad_y as f32);
            let (ix1, iy1) = to_input(fx1, fy1);
            let (ix2, iy2) = to_input(fx2, fy2);
            if ix2 - ix1 < 2.0 || iy2 - iy1 < 2.0 || ix2 - ix1 > 400.0 || iy2 - iy1 > 400.0 {
                continue;
            }
            let e = Heads { size, classes: 80, objects: vec![(0, [ix1, iy1, ix2, iy2], 0.8)] };
            let dets = yolo::detect(&e, &img, 0.35).unwrap();
            assert_eq!(dets.len(), 1, "{w0}x{h0} in {size:?}: {dets:?}");
            let d = &dets[0];
            let tol = 0.01 / lb.scale + 1e-3 * w0.max(h0) as f32;
            assert!((d.x1 - fx1).abs() < tol && (d.y1 - fy1).abs() < tol && (d.x2 - fx2).abs() < tol && (d.y2 - fy2).abs() < tol, "{w0}x{h0} in {size:?}: {d:?}");
        }
        // Boxes all over the input (also over the padding and past its edges) end inside
        // the frame or are dropped.
        let size = [480, 640];
        let objects: Vec<_> = (0..12).flat_map(|i| (0..9).map(move |j| (i % 5, [i as f32 * 56.0 - 40.0, j as f32 * 56.0 - 40.0, i as f32 * 56.0 + 90.0, j as f32 * 56.0 + 60.0], 0.7))).collect();
        let e = Heads { size, classes: 80, objects };
        for d in yolo::detect(&e, &RgbImage::new(w0, h0), 0.35).unwrap() {
            assert!(d.x1 >= 0.0 && d.y1 >= 0.0 && d.x2 <= w0 as f32 && d.y2 <= h0 as f32 && d.x2 > d.x1 && d.y2 > d.y1, "{w0}x{h0}: {d:?}");
        }
    }
    // A frame with no pixels: nothing, and no panic.
    let e = Heads { size: [480, 640], classes: 80, objects: vec![(0, [300.0, 200.0, 340.0, 300.0], 0.9)] };
    assert!(yolo::detect(&e, &RgbImage::new(0, 0), 0.35).unwrap().is_empty());
}

#[test]
fn many_objects_are_limited_and_overlaps_suppressed_per_class() {
    // 400 objects apart from each other, scores all different: the best MAX_DET, best
    // first.
    let objects: Vec<_> = (0..400).map(|k| {
        let (cx, cy) = (16.0 + 32.0 * (k % 20) as f32, 16.0 + 32.0 * (k / 20) as f32);
        (0, [cx - 10.0, cy - 10.0, cx + 10.0, cy + 10.0], 0.5 + 0.001 * k as f32)
    }).collect();
    let out = yolo::fake_head(640, 640, 80, &objects);
    let lb = yolo::Letterbox { input: vec![], scale: 1.0, pad_x: 0, pad_y: 0 };
    let dets = yolo::decode(&[out], 0.35, &lb, [640, 640], 640, 640).unwrap();
    assert_eq!(dets.len(), yolo::MAX_DET);
    assert!(dets.windows(2).all(|p| p[0].score >= p[1].score));
    assert!((dets[0].score - 0.899).abs() < 1e-4 && (dets[yolo::MAX_DET - 1].score - 0.6).abs() < 1e-4, "{:?}", dets.last());
    // Overlaps, directly on the suppression.
    let det = |cls: usize, x1: f32, score: f32| yolo::Det { x1, y1: 0.0, x2: x1 + 100.0, y2: 100.0, score, cls };
    // Shifted by 100 * (1 - t) / (1 + t), two 100x100 boxes overlap by IoU t.
    let shift = |t: f32| 100.0 * (1.0 - t) / (1.0 + t);
    let kept = |d: Vec<yolo::Det>| yolo::nms(d).iter().map(|d| (d.cls, d.score)).collect::<Vec<_>>();
    assert_eq!(kept(vec![det(0, 0.0, 0.6), det(0, shift(0.5), 0.9)]), [(0, 0.9)], "IoU 0.5: the better one");
    assert_eq!(kept(vec![det(0, 0.0, 0.6), det(0, shift(0.4), 0.9)]), [(0, 0.9), (0, 0.6)], "IoU 0.4: both");
    assert_eq!(kept(vec![det(0, 0.0, 0.6), det(2, 0.0, 0.9)]), [(2, 0.9), (0, 0.6)], "other classes are not suppressed");
    assert_eq!(kept(vec![det(0, 0.0, 0.6), det(0, 0.0, 0.6)]).len(), 1, "a duplicate");
    // A chain: B overlaps A (dropped), C overlaps only B (kept: B is gone).
    assert_eq!(kept(vec![det(0, 0.0, 0.9), det(0, shift(0.6), 0.8), det(0, 2.0 * shift(0.6), 0.7)]), [(0, 0.9), (0, 0.7)]);
    // Degenerate boxes do not break it.
    let flat = yolo::Det { x1: 5.0, y1: 5.0, x2: 5.0, y2: 50.0, score: 0.8, cls: 0 };
    assert_eq!(yolo::nms(vec![flat.clone(), flat]).len(), 2, "no area, no overlap");
    assert!(yolo::nms(vec![]).is_empty());
}

#[test]
fn score_threshold_edges() {
    let out = yolo::fake_head(480, 640, 80, &[(0, [300.0, 200.0, 340.0, 300.0], 0.5), (2, [100.0, 100.0, 200.0, 160.0], 0.9)]);
    let lb = yolo::Letterbox { input: vec![], scale: 1.0, pad_x: 0, pad_y: 0 };
    let n = |conf: f32| yolo::decode(std::slice::from_ref(&out), conf, &lb, [480, 640], 640, 480).unwrap().len();
    // conf 0 (or below) lets the background through too (its logits of -10 score 5e-5):
    // as many objects as MAX_DET allows.
    assert_eq!((n(0.0), n(-1.0), n(1e-3), n(0.49), n(0.4999), n(0.5001), n(0.9001), n(1.0), n(1.5), n(f32::INFINITY)), (300, 300, 2, 2, 2, 1, 0, 0, 0, 0));
    // Not a number: an error (it would let everything through), not every anchor.
    assert!(yolo::decode(std::slice::from_ref(&out), f32::NAN, &lb, [480, 640], 640, 480).is_err());
    // The detector's own clamp: conf 0 in the config is 0.01, above the background.
    let ready = Arc::new(AtomicBool::new(true));
    let mut d = detector(DetectorConfig { conf: 0.0, ..fast() }, vec![(0, [320.0, 200.0, 60.0, 200.0])], ready);
    let out = until_seen(&mut d, &grey(), CameraPose::default());
    assert_eq!(out.objects.iter().filter(|o| o.class_name == "person").count(), 1, "{:?}", out.objects);
}

#[test]
fn class_names_files() {
    let dir = std::env::temp_dir().join(format!("robocar_vision_names2_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let file = |name: &str, text: &str| {
        let p = dir.join(name);
        std::fs::write(&p, text).unwrap();
        p.display().to_string()
    };
    // Windows line ends, spaces, blank lines.
    assert_eq!(load_names(&file("crlf.txt", " person \r\n\r\nbig car\r\n")), ["person", "big car"]);
    // An empty file (or only blank lines) is no list of names: the COCO names, as for a
    // missing file. (It used to give no names: every object "class<N>", none reported.)
    for text in ["", "\n \n\t\n"] {
        let names = load_names(&file("empty.txt", text));
        assert_eq!(names.len(), 80, "{text:?}");
        assert_eq!(names[0], "person");
    }
    assert_eq!(load_names("/nonexistent/names.txt").len(), 80);
    assert_eq!(load_names(dir.to_str().unwrap()).len(), 80, "a directory");
    let _ = std::fs::remove_dir_all(&dir);
    // The model must have a class per name: 80 for COCO's names, else the names are wrong.
    let model = |classes: usize| Heads { size: [480, 640], classes, objects: vec![] };
    assert_eq!(check_model(&model(80), 80), Ok(()));
    assert_eq!(check_model(&model(3), 3), Ok(()));
    let e = check_model(&model(80), 79).unwrap_err();
    assert_eq!(e, "the model has 80 classes but there are 79 class names (class_names)");
    assert!(check_model(&model(2), 80).unwrap_err().contains("2 classes but there are 80"));
    // An engine that does not run, or gives no head: its own error.
    struct Broken;
    impl Engine for Broken {
        fn run(&self, _: &[f32]) -> anyhow::Result<Vec<Output>> {
            Ok(vec![Output { name: "o".into(), shape: vec![1, 84, 10], data: vec![0.0; 840] }])
        }
        fn input_shape(&self) -> [usize; 4] {
            [1, 3, 480, 640]
        }
        fn name(&self) -> String {
            "broken".into()
        }
    }
    let e = check_model(&Broken, 80).unwrap_err();
    assert!(e.starts_with("broken cannot run it: output o has shape [1, 84, 10]"), "{e}");
}

/// The configured classes: trimmed, blanks ignored, unknown names harmless.
#[test]
fn class_filters() {
    let ready = Arc::new(AtomicBool::new(true));
    let objects = vec![(0, [200.0, 200.0, 60.0, 200.0]), (2, [450.0, 300.0, 100.0, 60.0]), (16, [100.0, 400.0, 50.0, 40.0])];
    let classes = |cfg: DetectorConfig| {
        let mut d = detector(cfg, objects.clone(), ready.clone());
        let mut c: Vec<String> = until_seen(&mut d, &grey(), CameraPose::default()).objects.into_iter().map(|o| o.class_name).collect();
        c.sort();
        c
    };
    let with = |v: &[&str]| DetectorConfig { classes: v.iter().map(|s| s.to_string()).collect(), ..fast() };
    assert_eq!(classes(with(&[" person ", "", "dog"])), ["dog", "person"]);
    assert_eq!(classes(with(&["", "  "])), ["car", "dog", "person"], "only blanks: all");
    assert_eq!(classes(with(&["unicorn"])), Vec::<String>::new());
}

/// The geometry of a camera `height` up, tilted `pitch` deg down, field of view `hfov`.
fn camera(height: f64, pitch: f64, hfov: f64) -> (DetectorConfig, Geometry) {
    let cfg = DetectorConfig { camera_height: height, hfov_deg: hfov, ..DetectorConfig::default() };
    let g = configured_geometry(&cfg, None, Some(pitch));
    (cfg, g)
}

/// Where a point `ahead` m in front of the camera, `left` m to the left and `up` m above
/// the ground appears in a W x H frame: (column, row).
fn pixel(g: &Geometry, ahead: f64, left: f64, up: f64) -> (f64, f64) {
    let (f, th) = (g.cal.focal_px(W), g.cal.pitch_deg.to_radians());
    let z = ahead * th.cos() + (g.cal.height - up) * th.sin();
    let y = -ahead * th.sin() + (g.cal.height - up) * th.cos();
    (W as f64 / 2.0 - f * left / z, H as f64 / 2.0 + f * y / z)
}

/// A person (1.7 m by 0.5 m) `ahead`, `left` of a camera.
fn person_at(g: &Geometry, ahead: f64, left: f64) -> BBox {
    let (u, bottom) = pixel(g, ahead, left, 0.0);
    let (_, top) = pixel(g, ahead, left, 1.7);
    let half = g.cal.focal_px(W) * 0.25 / ahead;
    BBox { x1: (u - half) as f32, y1: top as f32, x2: (u + half) as f32, y2: bottom as f32 }
}

#[test]
fn distances_from_the_ground_at_every_tilt_and_height() {
    let mut checked = 0;
    for pitch in [-20.0, -5.0, 0.0, 5.0, 10.0, 20.0, 30.0, 45.0] {
        for height in [0.1, 0.2, 0.5, 1.0, 1.5] {
            for hfov in [40.0, 66.0, 100.0] {
                let (cfg, g) = camera(height, pitch, hfov);
                for ahead in [0.5, 1.0, 2.0, 4.0, 8.0, 15.0] {
                    for left in [0.0, 0.8, -1.5] {
                        let b = person_at(&g, ahead, left);
                        // Only where the feet are in view (and not at the very bottom).
                        if !(b.y2 > 0.0 && (b.y2 as f64) < H as f64 - 3.0 && b.x2 > 0.0 && b.x1 < W as f32) {
                            continue;
                        }
                        let o = &place(&[person(b)], &g, W, H, &cfg)[0];
                        let want = ahead.hypot(left);
                        // Beyond the ground's 30 m depth limit or too near the horizon the
                        // size takes over; it must still be about right.
                        let tol = if (o.distance as f64 - want).abs() < 0.01 * want + 0.005 { 0.0 } else { 0.25 * want };
                        assert!((o.distance as f64 - want).abs() <= 0.01 * want + 0.005 + tol, "pitch {pitch}, height {height}, hfov {hfov}, {ahead} m ahead, {left} m left: {o:?}");
                        assert!((o.y as f64 - left).abs() <= 0.02 * want + tol, "{o:?}");
                        assert!((o.x as f64 - cfg.camera_x - ahead).abs() <= 0.02 * want + tol, "{o:?}");
                        checked += 1;
                    }
                }
            }
        }
    }
    assert!(checked > 300, "{checked}");
}

#[test]
fn objects_above_the_horizon_and_odd_poses() {
    let (cfg, g) = camera(0.2, 0.0, 66.0);
    let f = g.cal.focal_px(W);
    // A person's box whose bottom is above the horizon (on a balcony, or a bad box): no
    // ground under it; the distance comes from the size.
    let b = BBox { x1: 300.0, y1: 40.0, x2: 340.0, y2: 200.0 };
    let o = &place(&[person(b)], &g, W, H, &cfg)[0];
    assert!((o.distance as f64 / (f * 1.7 / 160.0) - 1.0).abs() < 0.05 && o.range_method == RangeMethod::Size, "{o:?}");
    // An object too small to measure and not on the ground: no distance, never in path.
    let tiny = BBox { x1: 300.0, y1: 100.0, x2: 302.0, y2: 102.0 };
    let o = &place(&[person(tiny)], &g, W, H, &cfg)[0];
    assert!(o.distance.is_nan() && !o.in_path, "{o:?}");
    // Poses that are not numbers or out of range fall back to the configured ones.
    let mut d = Detector::new(fast(), None);
    let t = Instant::now();
    for (hfov, pitch) in [(f64::NAN, f64::NAN), (f64::INFINITY, f64::NEG_INFINITY), (0.0, 90.0), (10.0, -70.0), (170.0, 81.0)] {
        let g = d.geometry_for(t, CameraPose { hfov_deg: Some(hfov), pitch_deg: Some(pitch), ..CameraPose::default() });
        assert_eq!((g.cal.hfov_deg, g.cal.pitch_deg, g.hfov_from_camera, g.pitch_from_gravity), (66.0, 0.0, false, false), "{hfov} {pitch}");
    }
    // The limits themselves are taken.
    let g = d.geometry_for(t, CameraPose { hfov_deg: Some(20.0), pitch_deg: Some(80.0), ..CameraPose::default() });
    assert_eq!((g.cal.hfov_deg, g.cal.pitch_deg), (20.0, 80.0));
    // A configured field of view outside 20..150 is held to it.
    for (hfov, want) in [(5.0, 20.0), (179.0, 150.0)] {
        let d = Detector::new(DetectorConfig { hfov_deg: hfov, ..fast() }, None);
        assert_eq!(d.geometry.cal.hfov_deg, want);
    }
}

#[test]
fn aim_and_the_path_band() {
    // Aimed 90° to the left: what is straight ahead of the camera is beside the car.
    let cfg = DetectorConfig { camera_yaw_deg: 90.0, ..DetectorConfig::default() };
    let g = configured_geometry(&cfg, None, Some(0.0));
    let b = person_at(&g, 2.0, 0.0);
    let o = &place(&[person(b)], &g, W, H, &cfg)[0];
    assert!((o.y - 2.0).abs() < 0.02 && (o.x - 0.4).abs() < 0.02 && !o.in_path && (o.bearing.to_degrees() - 90.0).abs() < 0.5, "{o:?}");
    // Aimed 30° to the right, an object 30° to the left of its axis is straight ahead.
    let cfg = DetectorConfig { camera_yaw_deg: -30.0, ..DetectorConfig::default() };
    let g = configured_geometry(&cfg, None, Some(0.0));
    let a = 30f64.to_radians();
    let b = person_at(&g, 3.0 * a.cos(), 3.0 * a.sin());
    let o = &place(&[person(b)], &g, W, H, &cfg)[0];
    assert!(o.y.abs() < 0.03 && (o.distance - 3.0).abs() < 0.03 && o.in_path, "{o:?}");
    // The band: half the car (0.15) + 0.45 for a person, + 0.15 for anything else; the
    // object's near edge counts. Range 4 m, and nothing behind the camera's 0.2 m.
    let (cfg, g) = camera(0.2, 0.0, 66.0);
    let thing = |class: &str, ahead: f64, near_edge: f64| {
        // A 0.4 m wide object whose near edge is `near_edge` m to the left, as tall as its
        // class (the size counts in the distance now: they were all 1 m).
        let left = near_edge + 0.2;
        let (u, bottom) = pixel(&g, ahead, left, 0.0);
        let (_, top) = pixel(&g, ahead, left, robocar_autonomy::camera_range::class_prior(class, 0.45).unwrap().height);
        let half = g.cal.focal_px(W) * 0.2 / ahead;
        let f = Found { class: class.into(), score: 0.9, bbox: BBox { x1: (u - half) as f32, y1: top as f32, x2: (u + half) as f32, y2: bottom as f32 }, by_colour: false };
        place(&[f], &g, W, H, &cfg)[0].in_path
    };
    assert!(thing("person", 2.0, 0.58) && !thing("person", 2.0, 0.62));
    assert!(thing("car", 2.0, 0.28) && !thing("car", 2.0, 0.32));
    assert!(thing("dog", 3.95, 0.0) && !thing("dog", 4.1, 0.0), "range is from the camera's position, 4 m");
    // Narrower margins narrow the band.
    let narrow = DetectorConfig { person_margin: 0.0, ..cfg.clone() };
    let (u, bottom) = pixel(&g, 2.0, 0.4, 0.0);
    let top = pixel(&g, 2.0, 0.4, 1.7).1;
    let f = Found { class: "person".into(), score: 0.9, bbox: BBox { x1: u as f32 - 5.0, y1: top as f32, x2: u as f32 + 5.0, y2: bottom as f32 }, by_colour: false };
    assert!(place(std::slice::from_ref(&f), &g, W, H, &cfg)[0].in_path && !place(&[f], &g, W, H, &narrow)[0].in_path);
}

/// A W x H frame of `background` with a cone shape of `colour`, `width` px wide at its
/// foot, `tall` px high, its foot on row `bottom`, centred on column `cx`.
fn cone_in(background: Rgb<u8>, colour: Rgb<u8>, cx: u32, bottom: u32, width: u32, tall: u32) -> Arc<RgbImage> {
    let mut img = RgbImage::from_pixel(W, H, background);
    for y in bottom.saturating_sub(tall)..bottom.min(H) {
        let half = ((y + tall - bottom) as f32 / tall as f32 * width as f32 / 2.0).max(2.0);
        for x in (cx as f32 - half).max(0.0) as u32..((cx as f32 + half) as u32).min(W) {
            img.put_pixel(x, y, colour);
        }
    }
    Arc::new(img)
}

fn cones(img: &Arc<RgbImage>, cfg: DetectorConfig, pose: CameraPose) -> Vec<Detection> {
    Detector::new(cfg, None).process(img, Instant::now(), pose).objects.into_iter().filter(|o| o.class_name == "traffic cone").collect()
}

const GRAVITY: CameraPose = CameraPose { hfov_deg: None, pitch_deg: Some(0.0), standing_s: None, grade: None };

#[test]
fn cones_of_every_orange_and_size() {
    let road = Rgb([90, 90, 90]);
    // Hues from red-orange to amber, bright and dull: found.
    // (Hue 28° is the default edge: [255, 120, 0] is 28.2°, just past it.)
    for colour in [[250, 40, 20], [250, 90, 10], [255, 110, 0], [230, 120, 30], [200, 70, 40], [160, 60, 20]] {
        let found = cones(&cone_in(road, Rgb(colour), 320, 400, 60, 90), fast(), GRAVITY);
        assert_eq!(found.len(), 1, "{colour:?}");
    }
    // Yellow, red-pink, a pale (sun-bleached) orange, a dark one at night: not orange
    // enough by the default thresholds.
    for colour in [[240, 200, 20], [230, 20, 90], [240, 190, 160], [70, 30, 10]] {
        assert!(cones(&cone_in(road, Rgb(colour), 320, 400, 60, 90), fast(), GRAVITY).is_empty(), "{colour:?}");
    }
    // Sizes: too small (under 8 cells of 4x4 px) is not seen; small and far is; big and
    // near with its foot cut off by the bottom of the picture is, with a distance from
    // its size.
    let orange = Rgb([250, 90, 10]);
    assert!(cones(&cone_in(road, orange, 320, 300, 8, 12), fast(), GRAVITY).is_empty());
    let far = cones(&cone_in(road, orange, 320, 270, 16, 28), fast(), GRAVITY);
    assert!(far.len() == 1 && far[0].distance > 2.0, "{far:?}");
    let near = cones(&cone_in(road, orange, 320, 520, 300, 400), fast(), GRAVITY);
    assert!(near.len() == 1 && near[0].in_path && near[0].distance < 1.0, "{near:?}");
    // Two cones apart are two; the distance follows the foot.
    let mut img = (*cone_in(road, orange, 160, 400, 60, 90)).clone();
    let other = cone_in(road, orange, 480, 330, 40, 60);
    for (x, y, p) in other.enumerate_pixels() {
        if *p == orange {
            img.put_pixel(x, y, *p);
        }
    }
    let mut two = cones(&Arc::new(img), fast(), GRAVITY);
    two.sort_by(|a, b| a.distance.total_cmp(&b.distance));
    // (Bearings are + to the left: the near one is on the left of the picture.)
    assert!(two.len() == 2 && two[0].bearing > 0.0 && two[1].bearing < 0.0 && two[1].distance > 1.5 * two[0].distance, "{two:?}");
    // Not cone-shaped: a long low orange stripe (a barrier board) and a thin pole.
    let mut board = RgbImage::from_pixel(W, H, road);
    for y in 330..350 {
        for x in 100..540 {
            board.put_pixel(x, y, orange);
        }
    }
    assert!(cones(&Arc::new(board), fast(), GRAVITY).is_empty(), "a board");
}

/// What is orange and is not a cone: faces and hands, an orange vest, sodium street
/// light; and frames of one colour or noise.
#[test]
fn orange_things_that_are_not_cones() {
    let (_, g) = camera(0.2, 0.0, 66.0);
    let road = Rgb([90, 90, 90]);
    // A face (0.15 x 0.22 m, 1.5-1.72 m up) and an orange vest (0.45 x 0.6 m, 0.9-1.5 m
    // up) of a person 1.5, 2 or 3 m ahead, in skin tones from light to dark and a warm
    // light: above the horizon of a camera 20 cm up, so never on the floor.
    let skins = [[224, 172, 140], [198, 134, 66], [160, 90, 50], [141, 85, 36], [200, 110, 60]];
    for ahead in [1.5, 2.0, 3.0] {
        for (colour, (w_m, lo, hi)) in skins.iter().map(|&c| (c, (0.15, 1.5, 1.72))).chain([([255, 110, 0], (0.45, 0.9, 1.5))]) {
            let mut img = RgbImage::from_pixel(W, H, road);
            let (u, top) = pixel(&g, ahead, 0.0, hi);
            let (_, bottom) = pixel(&g, ahead, 0.0, lo);
            let half = g.cal.focal_px(W) * w_m / 2.0 / ahead;
            for y in top.max(0.0) as u32..(bottom.min(H as f64)) as u32 {
                for x in (u - half) as u32..(u + half) as u32 {
                    img.put_pixel(x, y, Rgb(colour));
                }
            }
            let img = Arc::new(img);
            assert!(cones(&img, fast(), GRAVITY).is_empty(), "{colour:?} {ahead} m: with the tilt measured, not on the floor");
            // Tilted down 15°, the same things are still above the horizon.
            let tilted = CameraPose { hfov_deg: None, pitch_deg: Some(15.0), ..CameraPose::default() };
            let (_, gt) = camera(0.2, 15.0, 66.0);
            let _ = gt;
            assert!(cones(&img, fast(), tilted).is_empty() || bottom > H as f64 / 2.0, "{colour:?} {ahead} m, tilted");
        }
    }
    // Hands low in the picture (someone crouching by the car) cannot be told from a small
    // cone by colour and place: a known limit, as on the Pi. Recorded, not asserted away.
    // Frames of one colour or of noise: no cones (a frame all orange is the exception: an
    // orange thing filling the view, a near cone or wall, is reported).
    for colour in [[0, 0, 0], [255, 255, 255], [128, 128, 128], [255, 0, 255], [0, 0, 255]] {
        let img = Arc::new(RgbImage::from_pixel(W, H, Rgb(colour)));
        assert!(cones(&img, fast(), GRAVITY).is_empty() && cones(&img, fast(), CameraPose::default()).is_empty(), "{colour:?}");
    }
    let filled = cones(&Arc::new(RgbImage::from_pixel(W, H, Rgb([250, 90, 10]))), fast(), GRAVITY);
    assert!(filled.len() == 1 && filled[0].in_path && filled[0].distance < 1.0, "{filled:?}");
    // Sensor noise as a camera at high ISO makes it (luminance noise, weaker colour noise,
    // on dark and mid greys): no cones.
    for (seed, level) in [(0, 30.0), (1, 60.0), (2, 110.0), (3, 160.0)] {
        let n = bytes((W * H * 4) as usize, seed);
        let gauss = |i: usize| (n[i] as f32 + n[i + 1] as f32 + n[i + 2] as f32 - 382.5) / 128.0;
        let mut img = RgbImage::new(W, H);
        for (i, p) in img.pixels_mut().enumerate() {
            let luma = level + 25.0 * gauss(i * 4 % (n.len() - 3));
            *p = Rgb([0, 1, 2].map(|c| (luma + 10.0 * gauss((i * 4 + c + 1) % (n.len() - 3))).clamp(0.0, 255.0) as u8));
        }
        assert!(cones(&Arc::new(img), fast(), CameraPose::default()).is_empty(), "sensor noise at {level}");
    }
    // Static of uniformly random colours (no camera makes it, a broken frame might): a
    // random cluster of 8 orange cells is a "cone" now and then. Measured, and checked to
    // stay rare.
    let false_cones: usize = (0..20).map(|seed| cones(&Arc::new(RgbImage::from_raw(W, H, bytes((W * H * 3) as usize, seed)).unwrap()), fast(), CameraPose::default()).len()).sum();
    eprintln!("uniform colour static: {false_cones} false cones in 20 frames");
    assert!(false_cones <= 6, "{false_cones} false cones in 20 frames of static");
    // Sodium street light: a textured street (greys of 40..200) seen through a sodium
    // tint. A high-pressure lamp's yellow-orange (hue 30°+) is past cone orange; a deeper
    // tint (hue under 28°) turns the whole street "orange", and that is a false cone (the
    // README's warning; `cone_sat_min` is the knob).
    let street = bytes((W * H) as usize, 99);
    let tinted = |gain: [f32; 3]| {
        let mut img = RgbImage::new(W, H);
        for (i, p) in img.pixels_mut().enumerate() {
            let v = 40.0 + street[i / 8 % street.len()] as f32 / 255.0 * 160.0;
            *p = Rgb(gain.map(|g| (v * g).min(255.0) as u8));
        }
        Arc::new(img)
    };
    // Hues 37°, 34°, 34°.
    for gain in [[1.0, 0.75, 0.35], [1.0, 0.7, 0.3], [1.1, 0.8, 0.4]] {
        assert!(cones(&tinted(gain), fast(), GRAVITY).is_empty(), "sodium tint {gain:?}");
    }
    // Hues 25° and 21°: cone orange.
    for gain in [[1.0, 0.65, 0.4], [1.0, 0.45, 0.1]] {
        let deep = cones(&tinted(gain), fast(), GRAVITY);
        assert!(!deep.is_empty(), "a deep orange cast is taken for cones: the known risk");
    }
    assert!(cones(&tinted([1.0, 0.45, 0.1]), DetectorConfig { cone_detector: false, ..fast() }, GRAVITY).is_empty());
}

#[test]
fn the_rate_limit_at_its_edges() {
    // Not a number (a typo in the config): the default 15 a second, no panic.
    let frames = |max_rate: f64, n: u32| {
        let mut d = Detector::new(DetectorConfig { max_rate, ..DetectorConfig::default() }, None);
        let img = Arc::new(RgbImage::new(32, 24));
        let t = Instant::now();
        for _ in 0..n {
            d.process(&img, Instant::now(), CameraPose::default());
        }
        t.elapsed()
    };
    let e = frames(f64::NAN, 4);
    assert!(e >= Duration::from_millis(195) && e < Duration::from_millis(600), "{e:?}");
    // Faster than 60 a second is held to 60; zero, negative and tiny rates to 0.5.
    let e = frames(f64::INFINITY, 7);
    assert!(e >= Duration::from_millis(99) && e < Duration::from_millis(400), "{e:?}");
    for rate in [0.0, -5.0, 1e-9] {
        let e = frames(rate, 2);
        assert!(e >= Duration::from_millis(1990) && e < Duration::from_millis(2600), "{rate}: {e:?}");
    }
}

/// The rate limit's wait comes before the frame is fetched (`wait_turn`), not after:
/// a frame fetched after the wait is processed at once, so the wait adds nothing to its age.
#[test]
fn the_rate_limit_waits_before_the_frame_not_after() {
    let mut d = Detector::new(DetectorConfig { max_rate: 5.0, cone_detector: false, ..DetectorConfig::default() }, None);
    let img = Arc::new(RgbImage::new(32, 24));
    d.process(&img, Instant::now(), CameraPose::default());
    for _ in 0..3 {
        let t = Instant::now();
        d.wait_turn();
        let waited = t.elapsed();
        assert!(waited >= Duration::from_millis(150), "{waited:?}");
        // The frame is fetched now, after the wait: processing it waits no more.
        let fetched = Instant::now();
        d.process(&img, fetched, CameraPose::default());
        assert!(fetched.elapsed() < Duration::from_millis(50), "{:?} added to the frame's age", fetched.elapsed());
    }
    // Without wait_turn, process keeps the rate itself.
    let t = Instant::now();
    d.process(&img, Instant::now(), CameraPose::default());
    d.process(&img, Instant::now(), CameraPose::default());
    assert!(t.elapsed() >= Duration::from_millis(350), "{:?}", t.elapsed());
}

#[test]
fn config_values_that_cannot_be_used_get_their_defaults() {
    let cfg: DetectorConfig = toml::from_str("conf = nan\ncamera_height = -0.2\nhfov_deg = inf\nmax_rate = nan\nperson_margin = nan\ncone_sat_min = nan").unwrap();
    let d = Detector::new(cfg, None);
    let def = DetectorConfig::default();
    assert_eq!((d.cfg.conf, d.cfg.camera_height, d.cfg.hfov_deg, d.cfg.max_rate, d.cfg.person_margin, d.cfg.cone_sat_min), (def.conf, def.camera_height, def.hfov_deg, def.max_rate, def.person_margin, def.cone_sat_min));
    // The same values as errors naming each key, for the screen (they were only logged,
    // while every other table's mistakes are shown).
    let cfg: DetectorConfig = toml::from_str("conf = nan\ncamera_height = -0.2\nhfov_deg = inf\nmax_rate = nan\nperson_margin = nan\ncone_sat_min = nan").unwrap();
    let (checked, errors) = cfg.checked();
    assert_eq!(checked, d.cfg);
    assert_eq!(errors.len(), 6, "{errors:?}");
    for key in ["conf", "camera_height", "hfov_deg", "max_rate", "person_margin", "cone_sat_min"] {
        assert!(errors.iter().any(|e| e.starts_with(&format!("robocar.toml [detector] {key} = ")) && e.contains("cannot be used")), "{key}: {errors:?}");
    }
    assert!(errors.iter().any(|e| e.contains("camera_height = -0.2 cannot be used: 0.2 instead")), "{errors:?}");
    assert!(DetectorConfig::default().checked().1.is_empty());
    // Values that are odd but usable stay.
    let d = Detector::new(DetectorConfig { camera_height: 1.2, max_rate: f64::INFINITY, in_path_range: f64::INFINITY, camera_pitch_deg: -10.0, ..fast() }, None);
    assert_eq!((d.cfg.camera_height, d.cfg.max_rate, d.cfg.in_path_range, d.cfg.camera_pitch_deg), (1.2, f64::INFINITY, f64::INFINITY, -10.0));
    // With a NaN conf a model would have found people everywhere; now its default.
    let ready = Arc::new(AtomicBool::new(true));
    let mut d = detector(DetectorConfig { conf: f32::NAN, ..fast() }, vec![(0, [320.0, 200.0, 60.0, 200.0])], ready);
    let out = until_seen(&mut d, &grey(), CameraPose::default());
    assert_eq!(out.objects.len(), 1, "{:?}", out.objects.len());
}

/// Frames with no pixels, one pixel, or an odd size go through with the model: no panic,
/// and a frame with no pixels does not count against the model.
#[test]
fn frames_of_odd_sizes_through_the_detector() {
    let ready = Arc::new(AtomicBool::new(true));
    let mut d = detector(fast(), vec![(0, [320.0, 200.0, 60.0, 200.0])], ready);
    until_seen(&mut d, &grey(), CameraPose::default());
    for _ in 0..5 {
        let out = d.process(&Arc::new(RgbImage::new(0, 0)), Instant::now(), GRAVITY);
        assert!(out.objects.is_empty() && !out.people_checked() && (out.width, out.height) == (0, 0));
    }
    assert!(d.model_status().starts_with("ready"), "{}", d.model_status());
    for (w, h) in ODD_SIZES {
        let out = d.process(&Arc::new(RgbImage::from_pixel(w, h, Rgb([90, 90, 90]))), Instant::now(), GRAVITY);
        assert!(out.people_checked(), "{w}x{h}");
        for o in &out.objects {
            assert!(o.x1 >= 0.0 && o.x2 <= w as f32 && o.y1 >= 0.0 && o.y2 <= h as f32, "{w}x{h}: {o:?}");
            assert!(!o.distance.is_finite() || o.distance >= 0.0, "{o:?}");
        }
    }
}

#[test]
fn model_status_lines() {
    assert_eq!(Detector::new(fast(), None).model_status(), "off (no model)");
    // Loading, then ready with the time per frame.
    let ready = Arc::new(AtomicBool::new(false));
    let mut d = detector(fast(), vec![], ready.clone());
    d.process(&grey(), Instant::now(), CameraPose::default());
    assert_eq!(d.model_status(), "loading");
    ready.store(true, Ordering::SeqCst);
    let end = Instant::now() + Duration::from_secs(10);
    while d.model_status() != "ready: fake" && Instant::now() < end {
        std::thread::sleep(Duration::from_millis(2));
    }
    assert_eq!(d.model_status(), "ready: fake");
    until_seen(&mut d, &grey(), CameraPose::default());
    let s = d.model_status();
    assert!(s.starts_with("ready: fake, ") && s.ends_with(" ms"), "{s}");
    // A load that fails, or panics: why, and when it is tried again.
    for (load, why) in [(Err::<(), String>("no NPU".into()), "failed: no NPU; trying again in "), (Ok(()), "failed: loading panicked: driver fault; trying again in ")] {
        let mut d = Detector::new(fast(), None);
        let mut m: Yolo = Model::start(
            move || -> Result<(Box<dyn Engine>, String), String> {
                match &load {
                    Err(e) => Err(e.clone()),
                    Ok(()) => panic!("driver fault"),
                }
            },
            |e, img, conf| yolo::detect(&**e, img, conf),
        );
        m.retry = (Duration::from_secs(30), Duration::from_secs(60));
        d.model = Some(m);
        let end = Instant::now() + Duration::from_secs(10);
        while !d.model_status().starts_with("failed") && Instant::now() < end {
            d.process(&grey(), Instant::now(), CameraPose::default());
            std::thread::sleep(Duration::from_millis(2));
        }
        let s = d.model_status();
        assert!(s.starts_with(why) && s.ends_with(" s"), "{s}");
        let secs: f64 = s.rsplit(' ').nth(1).unwrap().parse().unwrap();
        assert!((25.0..=30.0).contains(&secs), "{s}");
    }
    // A model that stops answering three times: off until the app restarts.
    let mut d = Detector::new(fast(), None);
    let mut m: Yolo = Model::start(|| Ok((Box::new(Fake(vec![])) as Box<dyn Engine>, "fake".into())), |_, _, _| loop {
        std::thread::park();
    });
    m.timeout = Duration::from_millis(30);
    m.retry = (Duration::from_millis(1), Duration::from_millis(2));
    d.model = Some(m);
    let end = Instant::now() + Duration::from_secs(10);
    while !d.model_status().starts_with("off") && Instant::now() < end {
        let out = d.process(&grey(), Instant::now(), CameraPose::default());
        assert!(!out.people_checked());
    }
    assert_eq!(d.model_status(), "off: no answer from the model in 0.0 s");
}

/// The detector made on one thread runs on another (the app's detector thread), with the
/// model on a third.
#[test]
fn the_detector_runs_on_another_thread() {
    let ready = Arc::new(AtomicBool::new(true));
    let mut d = detector(fast(), vec![(0, [320.0, 200.0, 60.0, 200.0])], ready);
    let out = std::thread::spawn(move || until_seen(&mut d, &grey(), CameraPose::default())).join().unwrap();
    assert!(out.people_checked() && out.objects.iter().any(|o| o.class_name == "person"));
}

/// The real model's engines on frames that are not photos of a street: blank, noise, and
/// night pictures (ROBOCAR_TEST_NIGHT: a directory of them, made from the street photos
/// by the night simulation). No engine finds people in blank frames; all agree. Also the
/// detector as the app runs it (tract here) on frames of odd sizes, and on a photo
/// (ROBOCAR_TEST_PHOTO).
/// ROBOCAR_TEST_ONNX=<LibreYOLO9t.onnx> [ROBOCAR_TEST_NIGHT=<dir>] [ROBOCAR_TEST_PHOTO=<a.jpg>]
/// [ROBOCAR_TFLITE_LIB=<libtensorflowlite_c.so>] cargo test --release -p robocar_vision real_model_on -- --nocapture
#[cfg(not(target_os = "android"))]
#[test]
fn real_model_on_blank_noise_and_night_frames() {
    use crate::engine::tract::Tract;
    let Some(onnx) = std::env::var_os("ROBOCAR_TEST_ONNX").map(PathBuf::from) else {
        eprintln!("ROBOCAR_TEST_ONNX not set: skipping the real model");
        return;
    };
    let bytes = std::fs::read(&onnx).unwrap();
    let conf = 0.25;
    let [h, w] = crate::engine::tract::HOST_INPUT;
    let tract = Tract::load_with(&onnx, 4, [h, w], false).unwrap();
    let mut engines: Vec<(String, Box<dyn Engine>)> = Vec::new();
    for fp16 in [false, true] {
        let options = robocar_tflite::Options { fp16, output: None, size: Some([h, w]) };
        engines.push((format!("interpreter, fp16 {fp16}"), Box::new(Reference { bytes: bytes.clone(), options: options.clone(), input: [1, 3, h, w] })));
        if std::env::var_os("ROBOCAR_TFLITE_LIB").is_some() {
            let file = std::env::temp_dir().join(format!("robocar_vision_night_{}_{fp16}.tflite", std::process::id()));
            robocar_tflite::convert_file(&onnx, &file, &options).unwrap();
            let m = robocar_tflite::Model::load(&file, robocar_tflite::Accelerator::Cpu, 4).unwrap();
            std::fs::remove_file(&file).unwrap();
            engines.push((format!("TensorFlow Lite, fp16 {fp16}"), Box::new(Tflite(m))));
        }
    }
    let mut frames: Vec<(String, RgbImage)> = vec![
        ("black".into(), RgbImage::new(640, 480)),
        ("white".into(), RgbImage::from_pixel(640, 480, Rgb([255, 255, 255]))),
        ("grey".into(), RgbImage::from_pixel(640, 480, Rgb([114, 114, 114]))),
        ("noise".into(), RgbImage::from_raw(640, 480, bytes_noise(640 * 480 * 3)).unwrap()),
    ];
    let blank = frames.len() - 1;
    if let Ok(dir) = std::env::var("ROBOCAR_TEST_NIGHT") {
        let mut paths: Vec<_> = std::fs::read_dir(dir).unwrap().map(|e| e.unwrap().path()).filter(|p| p.extension().is_some_and(|e| e == "png" || e == "jpg")).collect();
        paths.sort();
        for p in paths {
            frames.push((p.file_name().unwrap().to_string_lossy().into_owned(), image::open(&p).unwrap().to_rgb8()));
        }
    }
    let show = |d: &[yolo::Det]| d.iter().map(|d| format!("{}@{:.2}", yolo::COCO[d.cls], d.score)).collect::<Vec<_>>().join(" ");
    for (i, (name, img)) in frames.iter().enumerate() {
        let want = yolo::detect(&tract, img, conf).unwrap();
        eprintln!("{name}: tract: {} objects: {}", want.len(), show(&want));
        if i < blank {
            assert!(!want.iter().any(|d| d.cls == 0 && d.score >= 0.35), "{name}: a person in a blank frame: {want:?}");
        }
        for (ename, e) in &engines {
            let got = yolo::detect(e.as_ref(), img, conf).unwrap();
            let fp16 = ename.ends_with("true");
            // Night frames are noisy: float16 moves scores near the threshold more.
            let (iou, ds) = if fp16 { (0.85, 0.05) } else { (0.99, 0.002) };
            if let Err(m) = same_objects(&want, &got, conf, iou, ds) {
                panic!("{name}, {ename}: {m}\n  tract: {}\n  {ename}: {}", show(&want), show(&got));
            }
            if i < blank {
                assert!(!got.iter().any(|d| d.cls == 0 && d.score >= 0.35), "{name}, {ename}: a person in a blank frame");
            }
        }
    }
    // The detector as the app runs it, on odd frame sizes and a photo: no panic, boxes in
    // the frame, people placed.
    let mut d = Detector::new(fast(), Some(onnx.clone()));
    let photo = std::env::var("ROBOCAR_TEST_PHOTO").ok().and_then(|p| p.split(',').next().map(|p| image::open(p).unwrap().to_rgb8()));
    let mut odd: Vec<RgbImage> = ODD_SIZES.iter().map(|&(w, h)| RgbImage::from_pixel(w, h, Rgb([120, 110, 100]))).collect();
    if let Some(p) = &photo {
        odd.push(p.clone());
        odd.push(image::imageops::rotate90(p));
        odd.push(image::imageops::resize(p, p.width() / 7, p.height() / 7, image::imageops::FilterType::Triangle));
    }
    for img in odd {
        let img = Arc::new(img);
        let out = until_seen(&mut d, &img, CameraPose { hfov_deg: Some(66.0), pitch_deg: Some(0.0), ..CameraPose::default() });
        assert!(out.people_checked(), "{}: {}", img.width(), d.model_status());
        for o in &out.objects {
            assert!(o.x1 >= 0.0 && o.x2 <= img.width() as f32 && o.y1 >= 0.0 && o.y2 <= img.height() as f32, "{o:?}");
        }
        eprintln!("detector, {}x{}: {}", img.width(), img.height(), summary(&out));
    }
    if let Some(p) = photo {
        let p = Arc::new(p);
        let out = until_seen(&mut d, &p, CameraPose { hfov_deg: Some(66.0), pitch_deg: Some(0.0), ..CameraPose::default() });
        assert!(out.objects.iter().any(|o| o.class_name == "person" && o.distance.is_finite()), "{}", summary(&out));
    }
}

fn bytes_noise(n: usize) -> Vec<u8> {
    bytes(n, 7)
}

/// The same objects: same class, boxes overlapping by `iou` or more, scores within `ds`;
/// an object scoring within 0.03 of the threshold may be on either side of it.
#[cfg(not(target_os = "android"))]
fn same_objects(a: &[yolo::Det], b: &[yolo::Det], conf: f32, iou: f32, ds: f32) -> Result<(), String> {
    let overlap = |p: &yolo::Det, q: &yolo::Det| {
        let i = (p.x2.min(q.x2) - p.x1.max(q.x1)).max(0.0) * (p.y2.min(q.y2) - p.y1.max(q.y1)).max(0.0);
        i / ((p.x2 - p.x1) * (p.y2 - p.y1) + (q.x2 - q.x1) * (q.y2 - q.y1) - i)
    };
    for (x, y) in [(a, b), (b, a)] {
        for p in x.iter().filter(|p| p.score >= conf + 0.03) {
            if !y.iter().any(|q| q.cls == p.cls && overlap(p, q) >= iou && (p.score - q.score).abs() <= ds) {
                return Err(format!("{p:?} has no match"));
            }
        }
    }
    Ok(())
}
