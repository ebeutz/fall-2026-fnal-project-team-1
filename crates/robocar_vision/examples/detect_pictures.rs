//! Run the detector on pictures as if they came from the phone's camera, and print what
//! it finds: for trying the model and the geometry on a desktop (tract on the CPU), with
//! no phone.
//!
//! ```text
//! cargo run --release -p robocar_vision --example detect_pictures -- \
//!     LibreYOLO9t.onnx photo.jpg [more.jpg ...] [--threads 4] [--frame 640x480] [--repeat 5] [--pitch 0] [--all-classes]
//! ```
//!
//! Each picture is scaled and centre-cropped to the camera's frame size (`--frame`), then
//! processed `--repeat` times once the model has loaded; `--pitch` is the camera tilt the
//! phone's gravity would report (deg, down positive). Only the configured classes are
//! reported (`[detector] classes`, as on the phone); `--all-classes` lists every class the
//! model finds.
use anyhow::{bail, Context as _, Result};
use image::imageops::FilterType;
use robocar_vision::{CameraPose, Detector, DetectorConfig};
use std::sync::Arc;
use std::time::{Duration, Instant};

fn main() -> Result<()> {
    let mut args = std::env::args().skip(1);
    let (mut pos, mut threads, mut frame, mut repeat, mut pitch, mut all) = (Vec::new(), 4usize, (640u32, 480u32), 5usize, 0.0f64, false);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--threads" => threads = args.next().context("--threads needs a count")?.parse()?,
            "--repeat" => repeat = args.next().context("--repeat needs a count")?.parse::<usize>()?.max(1),
            "--pitch" => pitch = args.next().context("--pitch needs degrees")?.parse()?,
            "--all-classes" => all = true,
            "--frame" => {
                let v = args.next().context("--frame needs WxH")?;
                let (w, h) = v.split_once('x').context("--frame needs WxH")?;
                frame = (w.parse()?, h.parse()?);
            }
            _ => pos.push(a),
        }
    }
    let Some((model, pictures)) = pos.split_first().filter(|(_, p)| !p.is_empty()) else {
        bail!("usage: detect_pictures <model.onnx> <picture>... [--threads n] [--frame WxH] [--repeat n] [--pitch deg] [--all-classes]")
    };
    let mut cfg = DetectorConfig { threads, max_rate: 60.0, ..DetectorConfig::default() };
    if all {
        cfg.classes.clear();
    }
    let mut det = Detector::new(cfg, Some(model.into()));
    let pose = CameraPose { hfov_deg: None, pitch_deg: Some(pitch), ..CameraPose::default() };
    let (w, h) = frame;

    let t = Instant::now();
    let blank = Arc::new(image::RgbImage::new(w, h));
    while !det.process(&blank, Instant::now(), pose).people_checked() {
        let s = det.model_status();
        if !s.starts_with("loading") && !s.starts_with("ready") {
            bail!("model: {s}");
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    println!("model loaded in {:.1} s: {}", t.elapsed().as_secs_f64(), det.model_status());
    // The tilt is the one given, standing in for the phone's gravity reading.
    println!("camera: {}", det.calibration_summary().replace("(gravity)", "(--pitch)"));

    for picture in pictures {
        let img = image::open(picture).with_context(|| picture.clone())?.to_rgb8();
        let s = (w as f32 / img.width() as f32).max(h as f32 / img.height() as f32);
        let (sw, sh) = (((img.width() as f32 * s).round() as u32).max(w), ((img.height() as f32 * s).round() as u32).max(h));
        let scaled = image::imageops::resize(&img, sw, sh, FilterType::Triangle);
        let rgb = Arc::new(image::imageops::crop_imm(&scaled, (sw - w) / 2, (sh - h) / 2, w, h).to_image());
        let mut times = Vec::new();
        let mut last = None;
        for _ in 0..repeat {
            let t = Instant::now();
            let d = det.process(&rgb, Instant::now(), pose);
            times.push((t.elapsed().as_secs_f64() * 1e3, d.inference_ms as f64));
            last = Some(d);
        }
        let d = last.unwrap();
        let best = times.iter().map(|t| t.1).fold(f64::INFINITY, f64::min);
        let mean = times.iter().map(|t| t.1).sum::<f64>() / times.len() as f64;
        let total = times.iter().map(|t| t.0).sum::<f64>() / times.len() as f64;
        println!("{picture}: model {mean:.0} ms/frame (best {best:.0}), whole frame {total:.0} ms, {} objects", d.objects.len());
        for o in &d.objects {
            println!(
                "  {:<14} {:.2}  box {:>4.0},{:>4.0} - {:>4.0},{:>4.0}  {:>5.1} m  bearing {:>6.1}°  x {:>5.2} y {:>5.2}{}",
                o.class_name,
                o.score,
                o.x1,
                o.y1,
                o.x2,
                o.y2,
                o.distance,
                o.bearing.to_degrees(),
                o.x,
                o.y,
                if o.in_path { "  IN PATH" } else { "" }
            );
        }
    }
    Ok(())
}
