//! Run the engine on pictures, the way robocar-detector does on a camera frame, and print
//! what it finds. Not part of upstream yolo_vk: added in this repository to check the
//! vendored engine and the model without ROS or a camera.
//!
//! ```text
//! cargo run --release -p yolo_vk --example detect_image -- \
//!     yolo26n_384x640.onnx photo.jpg [more.jpg ...] [--out-dir dir] [--conf 0.35] [--f32] \
//!     [--frame 640x400] [--repeat 3]
//! ```
//!
//! `--frame WxH` first scales and centre-crops each picture to the camera's frame size, so
//! the letterbox and the box coordinates are those of a real frame. `--f32` runs the model
//! in f32 (what robocar-detector falls back to on a GPU without f16 shaders). `--out-dir`
//! writes each picture with its boxes drawn as `<name>.png`.
//!
//! On a machine without a GPU, install Mesa's lavapipe and set `YVK_CPU=1`: the engine
//! refuses software Vulkan devices otherwise (they are far too slow for the car). Lavapipe
//! also needs `YVK_UBO=0`: its uniform buffers are limited to 64 KiB, less than the weights
//! of a conv.
use anyhow::{bail, Context, Result};
use image::imageops::FilterType;
use std::path::Path;
use std::time::Instant;
use yolo_vk::detect::{detect, draw, label, COCO};
use yolo_vk::engine::Engine;

fn main() -> Result<()> {
    let mut args = std::env::args().skip(1);
    let (mut pos, mut out_dir, mut conf, mut half, mut frame, mut repeat) = (Vec::new(), None, 0.35f32, true, None, 3usize);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--out-dir" => out_dir = Some(args.next().context("--out-dir needs a directory")?),
            "--conf" => conf = args.next().context("--conf needs a value")?.parse()?,
            "--f32" => half = false,
            "--repeat" => repeat = args.next().context("--repeat needs a count")?.parse::<usize>()?.max(1),
            "--frame" => {
                let v = args.next().context("--frame needs WxH")?;
                let (w, h) = v.split_once('x').context("--frame needs WxH")?;
                frame = Some((w.parse::<u32>()?, h.parse::<u32>()?));
            }
            _ => pos.push(a),
        }
    }
    let Some((model, pictures)) = pos.split_first().filter(|(_, p)| !p.is_empty()) else {
        bail!("usage: detect_image <model.onnx> <image>... [--out-dir dir] [--conf c] [--f32] [--frame WxH] [--repeat n]")
    };

    let t = Instant::now();
    let eng = Engine::load(model, &[], half)?;
    println!(
        "engine: {} {}, input {:?}, output {:?}, {} dispatches, {:.0} MB of GPU buffers, loaded in {:.1} s",
        eng.adapter,
        if eng.half { "f16" } else { "f32" },
        eng.input_shape,
        eng.output_shape,
        eng.num_dispatches(),
        eng.gpu_memory_mb(),
        t.elapsed().as_secs_f64()
    );

    for picture in pictures {
        // (the format from the file's contents: test pictures are not always named for what they are)
        let read = image::ImageReader::open(picture).and_then(|r| r.with_guessed_format());
        let mut img = read.with_context(|| format!("open {picture}"))?.decode().with_context(|| format!("decode {picture}"))?.to_rgb8();
        if let Some((w, h)) = frame {
            // Scale to cover the frame, then crop the centre: what a camera with that frame sees.
            let s = (w as f32 / img.width() as f32).max(h as f32 / img.height() as f32);
            let (sw, sh) = (((img.width() as f32 * s).round() as u32).max(w), ((img.height() as f32 * s).round() as u32).max(h));
            let scaled = image::imageops::resize(&img, sw, sh, FilterType::Triangle);
            img = image::imageops::crop_imm(&scaled, (sw - w) / 2, (sh - h) / 2, w, h).to_image();
        }
        let mut dets = Vec::new();
        let mut ms = Vec::new();
        for _ in 0..repeat {
            let t = Instant::now();
            dets = detect(&eng, &img, conf)?;
            ms.push(format!("{:.0}", t.elapsed().as_secs_f64() * 1e3));
        }
        println!("{picture}: {}x{}, {} detections, {} ms", img.width(), img.height(), dets.len(), ms.join(" / "));
        for d in &dets {
            println!("  {:14} {:.2}  [{:.0}, {:.0}, {:.0}, {:.0}]", COCO.get(d.cls).copied().unwrap_or("?"), d.score, d.x1, d.y1, d.x2, d.y2);
        }
        if let Some(dir) = &out_dir {
            let name = Path::new(picture).file_stem().and_then(|s| s.to_str()).unwrap_or("picture");
            let path = Path::new(dir).join(format!("{name}.png"));
            draw(&mut img, &dets);
            label(&mut img, &dets);
            img.save(&path).with_context(|| format!("write {}", path.display()))?;
        }
    }
    Ok(())
}
