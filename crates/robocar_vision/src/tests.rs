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
    let b = BBox { x1: 300.0, y1: bottom - 150.0, x2: 340.0, y2: bottom };
    let o = &place(&[person(b)], &tilted, W, H, &DetectorConfig::default())[0];
    assert!((o.distance - 3.0).abs() < 0.02, "{o:?}");
    // Aimed 10° to the left: something straight ahead of the camera is 10° left of the car.
    let cfg = DetectorConfig { camera_yaw_deg: 10.0, ..DetectorConfig::default() };
    let g = configured_geometry(&cfg, None, Some(0.0));
    let o = &place(&[person(standing(&level(), 2.0, 0.0, 1.7, 0.5))], &g, W, H, &cfg)[0];
    assert!((o.bearing.to_degrees() - 10.0).abs() < 0.3 && (o.distance - 2.0).abs() < 0.02, "{o:?}");
}

#[test]
fn without_the_feet_in_view_the_distance_comes_from_the_size() {
    let g = level();
    let f = g.cal.focal_px(W);
    // A person so near that the box is cut off by the bottom of the image: 1.7 m tall,
    // 400 px high.
    let b = BBox { x1: 200.0, y1: 80.0, x2: 440.0, y2: H as f32 };
    let o = &place(&[person(b)], &g, W, H, &DetectorConfig::default())[0];
    assert!((o.distance as f64 - f * 1.7 / 400.0).abs() < 0.02 && o.in_path, "{o:?}");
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
    let gravity = CameraPose { hfov_deg: None, pitch_deg: Some(0.0) };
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
    let pose = CameraPose { hfov_deg: Some(66.0), pitch_deg: Some(0.0) };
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
    let pose = |p: f64| CameraPose { hfov_deg: Some(70.0), pitch_deg: Some(p) };
    assert!(d.calibration_summary().contains("field of view 66.0° (configured)") && d.calibration_summary().contains("tilted 0.0° down (configured)"));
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
        "field of view 70.0° (camera), aimed straight ahead (configured), 0.40 m ahead of the rear axle and 0.20 m high (configured), tilted 3.0° down (gravity)"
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
