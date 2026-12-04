//! Feed pictures to robocar-detector as if they came from the camera, and print what it
//! answers: for trying the detector node (model, GPU, ROS plumbing) without an OAK-D.
//!
//! ```text
//! cargo run -p robocar_vision --example feed_pictures -- [--seconds 12] [--depth-mm 2500] [--fps 5] photo.jpg ...
//! ```
//!
//! Each picture is scaled and centre-cropped to 640x400 and published as
//! `oakd/rgb/image_raw` (rgb8) for `--seconds`, with a depth image `oakd/stereo/depth`
//! (16UC1) that is `--depth-mm` everywhere. Every change in `detections` and the nearest
//! range of `scan/depth` are printed. Start robocar-detector in the same ROS domain first.
use anyhow::{Context as _, Result};
use image::imageops::FilterType;
use rclrs::*;
use ros_env::robocar_interfaces::msg::Detections;
use ros_env::sensor_msgs::msg::{Image, LaserScan};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const W: u32 = 640;
const H: u32 = 400;

fn main() -> Result<()> {
    let (mut seconds, mut depth_mm, mut fps, mut pictures) = (12.0f64, 2500u16, 5.0f64, Vec::new());
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--seconds" => seconds = args.next().context("--seconds needs a value")?.parse()?,
            "--depth-mm" => depth_mm = args.next().context("--depth-mm needs a value")?.parse()?,
            "--fps" => fps = args.next().context("--fps needs a value")?.parse()?,
            _ => pictures.push(a),
        }
    }
    anyhow::ensure!(!pictures.is_empty(), "usage: feed_pictures [--seconds s] [--depth-mm mm] [--fps f] <picture>...");

    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("feed_pictures")?;
    let rgb_pub = node.create_publisher::<Image>("oakd/rgb/image_raw".keep_last(1))?;
    let depth_pub = node.create_publisher::<Image>("oakd/stereo/depth".keep_last(1))?;
    let current = Arc::new(Mutex::new((String::new(), String::new(), Instant::now())));
    let _det_sub = {
        let current = current.clone();
        node.create_subscription("detections", move |d: Detections| {
            let mut text = format!("model {} ms:", if d.inference_ms > 0.0 { format!("{:.0}", d.inference_ms) } else { "not run, 0".into() });
            for o in &d.detections {
                text += &format!(
                    " [{} {:.2} box {:.0},{:.0},{:.0},{:.0} {:.2} m{} x {:.2} y {:.2}{}]",
                    o.class_name,
                    o.score,
                    o.x_min,
                    o.y_min,
                    o.x_max,
                    o.y_max,
                    o.distance,
                    if o.distance_from_depth { " (depth)" } else { "" },
                    o.x,
                    o.y,
                    if o.in_path { " IN PATH" } else { "" }
                );
            }
            let mut c = current.lock().unwrap();
            // Print a result when it changes (scores and times jitter: compare without them).
            let key: String = d.detections.iter().map(|o| format!("{}@{:.0},{:.0};", o.class_name, o.x_min / 8.0, o.y_min / 8.0)).collect();
            let key = format!("{}|{}|{key}", c.0, d.inference_ms > 0.0);
            if key != c.1 {
                println!("{:7.1} s  {}: {text}", c.2.elapsed().as_secs_f64(), c.0);
                c.1 = key;
            }
        })?
    };
    let _scan_sub = {
        let last = Mutex::new(Instant::now() - Duration::from_secs(60));
        node.create_subscription("scan/depth", move |s: LaserScan| {
            let mut last = last.lock().unwrap();
            if last.elapsed() >= Duration::from_secs(5) {
                *last = Instant::now();
                let nearest = s.ranges.iter().copied().filter(|r| r.is_finite()).fold(f32::INFINITY, f32::min);
                println!("          scan/depth: {} bearings, nearest obstacle {nearest:.2} m", s.ranges.len());
            }
        })?
    };

    std::thread::spawn(move || {
        let depth: Vec<u8> = depth_mm.to_le_bytes().repeat((W * H) as usize);
        for picture in &pictures {
            let img = match image::ImageReader::open(picture).and_then(|r| r.with_guessed_format()).map_err(anyhow::Error::from).and_then(|r| Ok(r.decode()?)) {
                Ok(i) => i.to_rgb8(),
                Err(e) => {
                    println!("{picture}: {e:#}");
                    continue;
                }
            };
            let s = (W as f32 / img.width() as f32).max(H as f32 / img.height() as f32);
            let (sw, sh) = (((img.width() as f32 * s).round() as u32).max(W), ((img.height() as f32 * s).round() as u32).max(H));
            let scaled = image::imageops::resize(&img, sw, sh, FilterType::Triangle);
            let frame = image::imageops::crop_imm(&scaled, (sw - W) / 2, (sh - H) / 2, W, H).to_image().into_raw();
            *current.lock().unwrap() = (picture.clone(), String::new(), Instant::now());
            let end = Instant::now() + Duration::from_secs_f64(seconds);
            while Instant::now() < end {
                let header = robocar_nodes::header("oakd_rgb_optical_frame");
                let _ = depth_pub.publish(Image { header: header.clone(), height: H, width: W, encoding: "16UC1".into(), is_bigendian: 0, step: W * 2, data: depth.clone() });
                let _ = rgb_pub.publish(Image { header, height: H, width: W, encoding: "rgb8".into(), is_bigendian: 0, step: W * 3, data: frame.clone() });
                std::thread::sleep(Duration::from_secs_f64(1.0 / fps.max(0.1)));
            }
        }
        robocar_nodes::exit_now(0);
    });
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}
