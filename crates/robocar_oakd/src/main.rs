//! `robocar-oakd`: OAK-D Lite camera node, on the experimental `depthai` crate (Rust
//! bindings to DepthAI-Core v3).
//!
//! Publishes:
//! - `oakd/rgb/image_raw` (sensor_msgs/Image, `rgb8`) from the colour camera (CAM_A).
//! - `oakd/stereo/depth` (sensor_msgs/Image, `16UC1`, millimetres, 0 = no depth) from the
//!   stereo pair (CAM_B/CAM_C). With `align_depth` it is aligned to the colour image, at
//!   the colour image's size and in its frame.
//!
//! Frames are stamped with host time on arrival: depthai 0.1.3 does not expose the
//! device timestamps.
//!
//! The camera sits on a USB 2 port (HARDWARE.md), so the defaults stay small (640x400 at
//! 15 fps). The node waits for the camera to appear and reconnects after X_LINK_ERROR or
//! a stall. Only one process can open the camera at a time.

mod frames;

use anyhow::Result;
use depthai::camera::{CameraNode, CameraOutputConfig};
use depthai::common::{CameraBoardSocket, ImageFrameType, ResizeMode};
use depthai::{Device, Pipeline, StereoDepthNode, StereoPresetMode};
use rclrs::*;
use robocar_hw::config::RobocarConfig;
use robocar_hw::discovery::{self, SysRoots};
use robocar_nodes::{init_logging, params};
use ros_env::sensor_msgs::msg::Image;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc};
use std::time::{Duration, Instant};

/// Settings read when the camera is (re)opened. `ros2 param set` takes effect at the next
/// reconnect; the pipeline cannot be changed while it runs.
#[derive(Clone, Debug)]
struct Settings {
    width: u32,
    height: u32,
    fps: f32,
    rgb: bool,
    depth: bool,
    align_depth: bool,
    preset: StereoPresetMode,
    lr_check: bool,
    subpixel: bool,
    extended_disparity: bool,
    rgb_frame_id: String,
    depth_frame_id: String,
    stall_timeout: Duration,
}

struct Publishers {
    rgb: Publisher<Image>,
    depth: Publisher<Image>,
}

fn main() -> Result<()> {
    init_logging();
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("oakd")?;

    let width = params::declare(&node, "width", 640i64, "image width (multiple of 16; stereo prefers 640 or 1280)")?;
    let height = params::declare(&node, "height", 400i64, "image height")?;
    let fps = params::declare(&node, "fps", 15.0, "frame rate of every camera (USB 2 limits this)")?;
    let rgb = params::declare(&node, "rgb", true, "publish the colour image")?;
    let depth = params::declare(&node, "depth", true, "publish the stereo depth image")?;
    let align = params::declare(&node, "align_depth", true, "align depth to the colour camera (needs rgb)")?;
    let preset = params::string(&node, "stereo_preset", "robotics", "fast_accuracy|fast_density|default|face|high_detail|robotics")?;
    let lr_check = params::declare(&node, "lr_check", true, "left-right consistency check (fewer false depths)")?;
    let subpixel = params::declare(&node, "subpixel", false, "subpixel disparity (finer depth far away, more bandwidth)")?;
    let extended = params::declare(&node, "extended_disparity", false, "extended disparity (closer minimum depth)")?;
    let rgb_frame = params::string(&node, "rgb_frame_id", "oakd_rgb_optical_frame", "frame of the colour image")?;
    let depth_frame = params::string(&node, "depth_frame_id", "oakd_right_optical_frame", "frame of unaligned depth")?;
    let stall = params::declare(&node, "stall_timeout", 5.0, "reconnect if no frame arrives for this long (s)")?;

    let pubs = Publishers {
        rgb: node.create_publisher::<Image>("oakd/rgb/image_raw".keep_last(2))?,
        depth: node.create_publisher::<Image>("oakd/stereo/depth".keep_last(2))?,
    };

    // Close the device cleanly on SIGINT/SIGTERM: dropping the pipeline and device lets the
    // camera reboot to its unbooted state, so the next process can open it at once.
    let stop = Arc::new(AtomicBool::new(false));
    let (done_tx, done_rx) = mpsc::channel::<()>();
    {
        let stop = stop.clone();
        ctrlc::set_handler(move || {
            stop.store(true, Ordering::SeqCst);
            let _ = done_rx.recv_timeout(Duration::from_secs(4));
            robocar_nodes::exit_now(0);
        })?;
    }

    let read_settings = move || -> Result<Settings, String> {
        let s = Settings {
            width: u32::try_from(width.get()).map_err(|_| "width must be positive")?,
            height: u32::try_from(height.get()).map_err(|_| "height must be positive")?,
            fps: fps.get() as f32,
            rgb: rgb.get(),
            depth: depth.get(),
            align_depth: align.get(),
            preset: parse_preset(&preset.get())?,
            lr_check: lr_check.get(),
            subpixel: subpixel.get(),
            extended_disparity: extended.get(),
            rgb_frame_id: rgb_frame.get().to_string(),
            depth_frame_id: depth_frame.get().to_string(),
            stall_timeout: Duration::from_secs_f64(stall.get().max(0.5)),
        };
        if s.width == 0 || s.height == 0 || s.fps <= 0.0 {
            return Err("width, height and fps must be positive".into());
        }
        if !s.rgb && !s.depth {
            return Err("both rgb and depth are disabled".into());
        }
        Ok(s)
    };

    std::thread::Builder::new().name("oakd".into()).spawn(move || {
        let mut backoff = Duration::from_secs(1);
        while !stop.load(Ordering::SeqCst) {
            let settings = match read_settings() {
                Ok(s) => s,
                Err(e) => {
                    log::error!("invalid parameters: {e}; fix them with `ros2 param set`");
                    sleep_unless(&stop, Duration::from_secs(2));
                    continue;
                }
            };
            if !wait_for_camera(&stop) {
                break;
            }
            let started = Instant::now();
            match run_camera(&settings, &pubs, &stop) {
                Ok(()) => {}
                Err(e) => log::warn!("OAK-D: {e}; reconnecting"),
            }
            // A session that ran for a while resets the back-off; repeated quick failures
            // (often USB over-current, see HARDWARE.md) back off up to 30 s.
            backoff = if started.elapsed() > Duration::from_secs(60) {
                Duration::from_secs(1)
            } else {
                (backoff * 2).min(Duration::from_secs(30))
            };
            if !stop.load(Ordering::SeqCst) {
                sleep_unless(&stop, backoff);
            }
        }
        let _ = done_tx.send(());
    })?;

    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

fn parse_preset(s: &str) -> Result<StereoPresetMode, String> {
    Ok(match s.trim().to_ascii_lowercase().replace('-', "_").as_str() {
        "fast_accuracy" => StereoPresetMode::FastAccuracy,
        "fast_density" => StereoPresetMode::FastDensity,
        "default" => StereoPresetMode::Default,
        "face" => StereoPresetMode::Face,
        "high_detail" => StereoPresetMode::HighDetail,
        "robotics" => StereoPresetMode::Robotics,
        other => return Err(format!("unknown stereo_preset '{other}'")),
    })
}

fn sleep_unless(stop: &AtomicBool, dur: Duration) {
    let end = Instant::now() + dur;
    while !stop.load(Ordering::SeqCst) && Instant::now() < end {
        std::thread::sleep(Duration::from_millis(100));
    }
}

/// Wait until a Movidius device (the `oakd` rule) shows up on USB, so that an absent
/// camera means a quiet wait rather than a stream of XLink errors. Returns false on stop.
fn wait_for_camera(stop: &AtomicBool) -> bool {
    let mut warned = false;
    while !stop.load(Ordering::SeqCst) {
        let present = match RobocarConfig::load_default() {
            Ok(cfg) => match cfg.rule(robocar_hw::config::roles::OAKD) {
                Some(rule) => !matches!(discovery::resolve(&rule, &SysRoots::default()), discovery::Resolution::NotFound),
                None => true, // no rule: let depthai search itself
            },
            Err(e) => {
                log::warn!("config: {e}; opening the camera without checking USB");
                true
            }
        };
        if present {
            if warned {
                log::info!("OAK-D appeared on USB");
            }
            return true;
        }
        if !warned {
            log::warn!("no OAK-D on USB (03e7:2485/f63b); waiting for it to appear");
            warned = true;
        }
        sleep_unless(stop, Duration::from_secs(1));
    }
    false
}

/// Open the camera, build and start the pipeline, and publish until stop or an error.
fn run_camera(s: &Settings, pubs: &Publishers, stop: &AtomicBool) -> Result<()> {
    let device = Device::new()?;
    let cameras = device.connected_cameras().unwrap_or_default();
    log::info!(
        "OAK-D opened: platform {:?}, cameras {:?}",
        device.platform().ok(),
        cameras
    );
    let has = |sock| cameras.is_empty() || cameras.contains(&sock);
    let want_rgb = s.rgb && has(CameraBoardSocket::CamA);
    let want_depth = s.depth && has(CameraBoardSocket::CamB) && has(CameraBoardSocket::CamC);
    if s.rgb && !want_rgb {
        log::warn!("no colour camera on CAM_A; not publishing rgb");
    }
    if s.depth && !want_depth {
        log::warn!("no stereo pair on CAM_B/CAM_C; not publishing depth");
    }
    anyhow::ensure!(want_rgb || want_depth, "nothing to publish with this camera");

    let pipeline = Pipeline::new().with_device(&device).build()?;
    let size = (s.width, s.height);
    let output = |frame_type| CameraOutputConfig {
        size,
        frame_type: Some(frame_type),
        resize_mode: ResizeMode::Crop,
        fps: Some(s.fps),
        enable_undistortion: None,
    };

    let rgb_out = if want_rgb {
        let cam = pipeline.create_with::<CameraNode, _>(CameraBoardSocket::CamA)?;
        Some(cam.request_output(output(ImageFrameType::RGB888i))?)
    } else {
        None
    };
    let rgb_q = rgb_out.as_ref().map(|o| o.create_queue(2, false)).transpose()?;

    let aligned = want_depth && s.align_depth && rgb_out.is_some();
    let depth_q = if want_depth {
        let left = pipeline.create_with::<CameraNode, _>(CameraBoardSocket::CamB)?;
        let right = pipeline.create_with::<CameraNode, _>(CameraBoardSocket::CamC)?;
        let stereo = pipeline.create::<StereoDepthNode>()?;
        stereo.set_default_profile_preset(s.preset);
        stereo.set_left_right_check(s.lr_check);
        stereo.set_subpixel(s.subpixel);
        stereo.set_extended_disparity(s.extended_disparity);
        stereo.set_output_size(s.width as i32, s.height as i32);
        stereo.set_output_keep_aspect_ratio(true);
        left.request_output(output(ImageFrameType::GRAY8))?
            .link_to(stereo.as_node(), Some("left"))?;
        right.request_output(output(ImageFrameType::GRAY8))?
            .link_to(stereo.as_node(), Some("right"))?;
        if let (true, Some(rgb)) = (aligned, &rgb_out) {
            rgb.link_to(stereo.as_node(), Some("inputAlignTo"))?;
        }
        Some(stereo.as_node().output("depth")?.create_queue(2, false)?)
    } else {
        None
    };
    let depth_frame = if aligned { &s.rgb_frame_id } else { &s.depth_frame_id };

    pipeline.start()?;
    log::info!(
        "streaming {}x{} at {} fps: rgb {}, depth {}{}",
        s.width,
        s.height,
        s.fps,
        rgb_q.is_some(),
        depth_q.is_some(),
        if aligned { " (aligned to rgb)" } else { "" }
    );

    let mut last_frame = Instant::now();
    let mut counts = [0u64; 2];
    let mut report = Instant::now();
    while !stop.load(Ordering::SeqCst) {
        let mut got = false;
        if let Some(q) = &rgb_q {
            if let Some(f) = q.try_next()? {
                got = true;
                counts[0] += 1;
                publish(&pubs.rgb, &f, &s.rgb_frame_id, counts[0] == 1, "rgb");
            }
        }
        if let Some(q) = &depth_q {
            if let Some(f) = q.try_next()? {
                got = true;
                counts[1] += 1;
                publish(&pubs.depth, &f, depth_frame, counts[1] == 1, "depth");
            }
        }
        if got {
            last_frame = Instant::now();
        } else {
            anyhow::ensure!(
                last_frame.elapsed() < s.stall_timeout,
                "no frames for {:.1} s",
                s.stall_timeout.as_secs_f64()
            );
            std::thread::sleep(Duration::from_millis(2));
        }
        if report.elapsed() >= Duration::from_secs(60) {
            let secs = report.elapsed().as_secs_f64();
            log::info!(
                "last minute: rgb {:.1} fps, depth {:.1} fps",
                counts[0] as f64 / secs,
                counts[1] as f64 / secs
            );
            counts = [u64::from(counts[0] > 0), u64::from(counts[1] > 0)];
            report = Instant::now();
        }
    }
    let _ = pipeline.stop();
    drop(pipeline);
    let _ = device.close();
    log::info!("OAK-D closed");
    Ok(())
}

fn publish(publisher: &Publisher<Image>, frame: &depthai::camera::ImageFrame, frame_id: &str, first: bool, what: &str) {
    match frames::to_image(frame.format(), frame.width(), frame.height(), frame.bytes(), frame_id) {
        Ok(img) => {
            if first {
                log::info!("first {what} frame: {}", frame.describe());
            }
            if let Err(e) = publisher.publish(img) {
                log::warn!("publish {what}: {e:?}");
            }
        }
        Err(e) => {
            if first {
                log::warn!("{what}: {e}");
            }
        }
    }
}
