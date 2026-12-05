//! The threads that feed the car: camera → detector, gyroscope, VESC, GNSS, the website,
//! and the status lines.

use super::net;
use super::start::{prepare_model, Shared};
use crate::jni::gnss::{self, Gnss};
use crate::jni::permissions;
use crate::jni::usb::{Found, UsbHost};
use crate::media::camera::Camera;
use android_activity::AndroidApp;
use robocar_audio::{web, Audio};
use robocar_core::drive::Drive;
use robocar_core::msgs::Fix;
use robocar_vision::{CameraPose, Detector, DetectorConfig};
use std::path::PathBuf;
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

fn spawn(name: &str, f: impl FnOnce() + Send + 'static) {
    if let Err(e) = thread::Builder::new().name(name.into()).spawn(f) {
        log::error!("cannot start the {name} thread: {e}");
    }
}

pub fn spawn_all(shared: &Arc<Shared>, app: AndroidApp, detector_cfg: DetectorConfig, model: PathBuf) {
    let s = shared.clone();
    spawn("detector", move || detector_loop(s, app, detector_cfg, model));
    let s = shared.clone();
    spawn("yaw", move || yaw_loop(s));
    let s = shared.clone();
    spawn("vesc", move || vesc_loop(s));
    let s = shared.clone();
    spawn("gnss", move || gnss_loop(s));
    let s = shared.clone();
    spawn("status", move || status_loop(s));
}

/// The website, as robocar-audio served it on the Pi. Anyone on the phone's network (its
/// Wi-Fi or hotspot) can reach it.
pub fn spawn_web(shared: &Arc<Shared>, drive: Arc<dyn Drive>, audio: Arc<Audio>, routes_dir: PathBuf, estop_taps: Arc<web::EstopTaps>) {
    let s = shared.clone();
    spawn("web", move || {
        let listen = s.listen.clone();
        let app = web::App { audio, drive, routes_dir, estop_taps };
        s.status().web = format!("website on port {}", net::listen_port(&listen));
        if let Err(e) = web::serve(app, &listen, 4) {
            log::error!("website on {listen}: {e}");
            s.status().web = format!("!website failed: {e}");
        }
    });
}

/// Camera frames through the detector into the car. The camera opens once the CAMERA
/// permission is granted and reopens itself after that.
fn detector_loop(s: Arc<Shared>, app: AndroidApp, cfg: DetectorConfig, model: PathBuf) {
    let model = match prepare_model(&app, &model) {
        Ok(m) => Some(m),
        Err(e) => {
            log::error!("model: {e}");
            s.status().model = format!("!model: {e}");
            None
        }
    };
    drop(app);
    let mut detector = Detector::new(cfg, model);
    let mut camera: Option<Camera> = None;
    let mut last_stamp: Option<Instant> = None;
    let mut last_open_try: Option<Instant> = None;
    loop {
        let Some(cam) = camera.as_ref() else {
            let now = Instant::now();
            if last_open_try.is_none_or(|t| now.saturating_duration_since(t) >= Duration::from_secs(2)) {
                last_open_try = Some(now);
                if permissions::granted(permissions::CAMERA) {
                    match Camera::open(s.camera_cfg.clone()) {
                        Ok(c) => camera = Some(c),
                        Err(e) => {
                            log::warn!("camera: {e}");
                            s.status().camera = format!("!camera: {e}");
                        }
                    }
                } else {
                    s.status().camera = "!camera: waiting for the permission".into();
                }
            }
            s.status().model = detector.model_status();
            thread::sleep(Duration::from_millis(200));
            continue;
        };
        let rotation = s.sensors.image_rotation(cam.sensor_orientation());
        cam.set_rotation(rotation);
        if let Some(frame) = cam.wait_newer(last_stamp, Duration::from_millis(200)) {
            last_stamp = Some(frame.stamp);
            let pose = CameraPose { hfov_deg: cam.hfov_deg(frame.rotation), pitch_deg: s.sensors.camera_pitch_deg() };
            let d = detector.process(&frame.rgb, frame.stamp, pose);
            s.car.on_detections(&d);
            let mut view = s.view();
            view.frame = Some(frame.rgb.clone());
            view.detections = Some(d);
        } else {
            // No picture: the screen shows none rather than an old one.
            let mut view = s.view();
            view.frame = None;
            view.detections = None;
        }
        if s.car.take_recalibrate_request() {
            log::info!("camera: recalibrating (asked on the website)");
            detector.recalibrate();
        }
        let calibration = detector.calibration_summary();
        s.car.set_camera_calibration(calibration.clone());
        let mut st = s.status();
        st.calibration = calibration;
        st.model = detector.model_status();
        st.camera = cam.status();
    }
}

/// The phone's gyroscope about the vertical, in place of the steering-angle estimate.
fn yaw_loop(s: Arc<Shared>) {
    let mut last: Option<Instant> = None;
    loop {
        if let Some((rate, stamp)) = s.sensors.yaw_rate() {
            if last != Some(stamp) {
                last = Some(stamp);
                s.car.on_yaw_rate(rate, stamp);
            }
        }
        s.status().sensors = s.sensors.status();
        thread::sleep(Duration::from_millis(20));
    }
}

/// Find the VESC, drive it until the link fails, close, try again a second later.
fn vesc_loop(s: Arc<Shared>) {
    let mut host: Option<UsbHost> = None;
    loop {
        let set = |text: String| s.status().vesc = text;
        if host.is_none() {
            match UsbHost::new() {
                Ok(h) => host = Some(h),
                Err(e) => {
                    set(format!("!VESC: no USB host ({e})"));
                    thread::sleep(Duration::from_secs(5));
                    continue;
                }
            }
        }
        let Some(h) = host.as_mut() else { continue };
        match h.find() {
            Ok(Found::None) => set("!VESC: not connected (USB OTG)".into()),
            Ok(Found::NoPermission { name }) => set(format!("!VESC {name}: allow USB access in the dialog (replug to ask again)")),
            Ok(Found::Ready { name, device }) => match h.open(&device) {
                Ok(mut link) => {
                    set(format!("!VESC {name}: USB open, no answer from the VESC yet"));
                    log::info!("VESC {name}: connected");
                    let r = s.car.run_vesc(&mut link.serial);
                    link.close();
                    match r {
                        Ok(()) => log::info!("VESC {name}: closed"),
                        Err(e) => {
                            log::warn!("VESC {name}: {e}");
                            set(format!("!VESC {name}: link lost ({e})"));
                        }
                    }
                }
                Err(e) => {
                    log::warn!("VESC {name}: {e}");
                    set(format!("!VESC {name}: {e}"));
                }
            },
            Err(e) => {
                log::warn!("VESC: {e}");
                set(format!("!VESC: {e}"));
            }
        }
        thread::sleep(Duration::from_secs(1));
    }
}

/// CLOCK_BOOTTIME, the clock of Location.getElapsedRealtimeNanos.
fn boottime_ns() -> i64 {
    let mut ts = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    // SAFETY: clock_gettime only writes the timespec.
    unsafe { libc::clock_gettime(libc::CLOCK_BOOTTIME, &mut ts) };
    ts.tv_sec * 1_000_000_000 + ts.tv_nsec
}

fn gnss_loop(s: Arc<Shared>) {
    let mut gnss: Option<Gnss> = None;
    let mut last_ns: Option<i64> = None;
    let mut last_fix: Option<(Fix, Instant)> = None;
    let mut enabled: Option<bool> = None;
    let mut tick: u32 = 0;
    loop {
        thread::sleep(Duration::from_millis(100));
        tick = tick.wrapping_add(1);
        let now = Instant::now();
        let Some(g) = gnss.as_mut() else {
            if tick % 20 == 0 || tick == 1 {
                match Gnss::new() {
                    Ok(g) => gnss = Some(g),
                    Err(e) => s.status().gps = format!("!GPS: {e}"),
                }
            }
            continue;
        };
        if !permissions::granted(permissions::FINE_LOCATION) {
            s.status().gps = "!GPS: waiting for the location permission".into();
            continue;
        }
        if let Err(e) = g.ensure_requested() {
            // Retried every 2 s (e.g. the permission was only just granted).
            if tick % 20 == 0 {
                log::warn!("GNSS: {e}");
            }
            s.status().gps = format!("!GPS: {e}");
            continue;
        }
        if tick % 10 == 0 {
            enabled = g.enabled();
        }
        match g.last() {
            Ok(Some(loc)) if last_ns != Some(loc.elapsed_ns) => {
                last_ns = Some(loc.elapsed_ns);
                if let Some(fix) = gnss::to_fix(&loc, boottime_ns(), now) {
                    s.car.on_fix(fix);
                    last_fix = Some((fix, now));
                }
            }
            Ok(_) => {}
            Err(e) => {
                if tick % 50 == 0 {
                    log::warn!("GNSS: {e}");
                }
            }
        }
        let line = gnss::status_line(last_fix.as_ref().map(|(f, t)| (f, *t)), enabled, now);
        let fresh = last_fix.is_some_and(|(_, t)| now.saturating_duration_since(t) < Duration::from_secs(3));
        s.status().gps = if fresh { line } else { format!("!{line}") };
    }
}

/// Permissions and the phone's addresses, for the screen.
fn status_loop(s: Arc<Shared>) {
    let port = net::listen_port(&s.listen);
    loop {
        let missing = permissions::missing();
        let urls = net::website_urls(port);
        {
            let mut st = s.status();
            st.missing = missing;
            st.urls = urls;
        }
        thread::sleep(Duration::from_secs(1));
    }
}
