//! The threads that feed the car: camera → detector, the motion sensors (accelerometer,
//! gyroscope, magnetometer, barometer), VESC, lidar, GNSS, the website, and the status lines.
//! While the simulator runs (`Shared::sim`), it feeds the car's VESC link, GNSS and motion
//! sensors instead; the camera stays real (see `robocar_sim::Simulator`).

use super::net;
use super::start::{prepare_model, Shared};
use crate::jni::gnss::{self, Gnss};
use crate::jni::permissions;
use crate::jni::usb::{Found, UsbHost};
use crate::media::camera::{lighting_without_camera, Camera};
use crate::media::orientation;
use crate::media::sensors::{CompassMount, MountAction, COMPASS_MOUNT_FILE};
use android_activity::AndroidApp;
use robocar_audio::camera::CameraFeed;
use robocar_audio::settings::Settings;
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

/// `location_wanted`: whether an activity exists (the GNSS receiver's updates are
/// removed while none does).
pub fn spawn_all(shared: &Arc<Shared>, app: AndroidApp, detector_cfg: DetectorConfig, model: PathBuf, location_wanted: impl Fn() -> bool + Send + 'static) {
    // The camera's yaw in its mount is also the phone's: the sensors' "forward" is the car's.
    shared.sensors.set_mount_yaw(detector_cfg.camera_yaw_deg.to_radians());
    let s = shared.clone();
    spawn("detector", move || detector_loop(s, app, detector_cfg, model));
    let s = shared.clone();
    spawn("yaw", move || yaw_loop(s));
    let s = shared.clone();
    spawn("vesc", move || vesc_loop(s));
    let car = shared.car.clone();
    spawn("lidar", move || super::lidar::lidar_loop(car));
    let s = shared.clone();
    spawn("gnss", move || gnss_loop(s, location_wanted));
    let s = shared.clone();
    spawn("status", move || status_loop(s));
}

/// The website, as robocar-audio served it on the Pi. Anyone on the phone's network (its
/// Wi-Fi or hotspot) can reach it.
pub fn spawn_web(shared: &Arc<Shared>, drive: Arc<dyn Drive>, audio: Arc<Audio>, routes_dir: PathBuf, estop_taps: Arc<web::EstopTaps>, camera: Arc<CameraFeed>, settings: Arc<Settings>) {
    let s = shared.clone();
    spawn("web", move || {
        let listen = s.listen.clone();
        let app = web::App { audio, drive, routes_dir, estop_taps, results: Default::default(), camera, settings: Some(settings) };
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
    // What the camera sees, for the governor and the navigator (and the simulator's
    // virtual camera): told again when the lens's field of view becomes known.
    let (cfg_hfov, camera_x, camera_yaw) = (cfg.hfov_deg, cfg.camera_x, cfg.camera_yaw_deg);
    let mut view: Option<f64> = None;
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
                    match Camera::open(s.camera_cfg.clone(), s.car.headlight()) {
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
            // No camera: the light sensor alone, so the car knows it cannot judge the light
            // from the picture (and routes wait in the dark).
            if s.sim.real_lighting() {
                s.car.on_lighting(&lighting_without_camera(s.light.ambient_lux(), Instant::now()));
            }
            thread::sleep(Duration::from_millis(200));
            continue;
        };
        // How light it is, with every frame (the car's night rules want 2 a second or more,
        // and the torch decides from the light sensor's reading passed here).
        if s.sim.real_lighting() {
            s.car.on_lighting(&cam.lighting(s.light.ambient_lux(), Instant::now()));
        }
        let rotation = s.sensors.image_rotation(cam.sensor_orientation());
        cam.set_rotation(rotation);
        // The rate limit's wait comes before fetching the frame, so that it is fresh.
        detector.wait_turn();
        if let Some(frame) = cam.wait_newer(last_stamp, Duration::from_millis(200)) {
            last_stamp = Some(frame.stamp);
            // The tilt learnt while the car stands, held while it drives (robocar_vision).
            let ground = s.car.camera_ground();
            let pose = CameraPose { hfov_deg: cam.hfov_deg(frame.rotation), pitch_deg: s.sensors.camera_pitch_deg(), standing_s: ground.standing_s, grade: ground.grade };
            let hfov = pose.hfov_deg.filter(|f| f.is_finite() && (20.0..=150.0).contains(f)).unwrap_or(cfg_hfov);
            if view != Some(hfov) {
                view = Some(hfov);
                log::info!("camera view: {hfov:.1}°, {camera_x:.2} m ahead of the rear axle, {camera_yaw:.1}° left");
                s.car.set_camera_view(hfov, camera_x, camera_yaw);
                s.sim.set_camera_view(hfov, camera_x, camera_yaw);
            }
            let d = detector.process(&frame.rgb, frame.stamp, pose);
            // For the website's camera view: an Arc and the detections, no more here.
            s.frames.set(frame.rgb.clone(), frame.stamp, Some(d.clone()));
            // While simulating: with the virtual obstacles the camera would see (or
            // nothing, when the simulator makes the frames itself).
            if let Some(for_car) = s.sim.for_car(&d) {
                s.car.on_detections(&for_car);
            }
            let mut view = s.view();
            view.frame = Some(frame.rgb.clone());
            view.detections = Some(d);
        } else {
            // No picture: the screen shows none rather than an old one (nor the website).
            s.frames.clear();
            let mut view = s.view();
            view.frame = None;
            view.detections = None;
        }
        if s.car.take_recalibrate_request() {
            log::info!("camera: recalibrating (asked on the website)");
            detector.recalibrate();
        }
        // Settings applied on the website (its thresholds and geometry; the model stays).
        let new_cfg = s.new_detector_cfg.lock().unwrap_or_else(|p| p.into_inner()).take();
        if let Some(new_cfg) = new_cfg {
            detector.reconfigure(new_cfg);
        }
        let calibration = detector.calibration_summary();
        s.car.set_camera_calibration(calibration.clone());
        let mut st = s.status();
        st.calibration = calibration;
        st.model = detector.model_status();
        st.camera = cam.status();
    }
}

/// The motion sensors into the car every 20 ms: the accelerometer with the gyroscope's yaw
/// rate (`Car::on_imu`, about 100 samples a second; wheel slip, standing still, the
/// tilt), the magnetometer (`on_magnetic`, 50 a second) and the barometer (`on_pressure`,
/// 10 a second). A phone whose accelerometer gives nothing (no gravity yet) still passes the
/// gyroscope's yaw rate alone, in place of the steering-angle estimate.
///
/// The compass's calibration is kept with the way the phone sat when it was learnt
/// (`CompassMount`): turned over to the other landscape, the compass learns it again.
fn yaw_loop(s: Arc<Shared>) {
    let mut last: Option<Instant> = None;
    let mount_file = crate::jni::dirs::app_dirs(None).files.join(COMPASS_MOUNT_FILE);
    let mut mount = CompassMount::new(std::fs::read_to_string(&mount_file).ok().as_deref());
    loop {
        let imu = s.sensors.take_imu();
        if !s.sim.real_sensors() {
            // Simulating: the simulator gives the car its motion sensors; the phone's are
            // read and dropped.
            s.sensors.take_magnetic();
            s.sensors.take_pressure();
            s.status().sensors = format!("{} (simulated for the car)", s.sensors.status());
            thread::sleep(Duration::from_millis(20));
            continue;
        }
        if !imu.is_empty() {
            s.car.on_imu(&imu);
        } else if let Some((rate, stamp)) = s.sensors.yaw_rate() {
            if last != Some(stamp) {
                last = Some(stamp);
                s.car.on_yaw_rate(rate, stamp);
            }
        }
        let magnetic = s.sensors.take_magnetic();
        if !magnetic.is_empty() {
            s.car.on_magnetic(&magnetic);
        }
        for (hpa, stamp) in s.sensors.take_pressure() {
            s.car.on_pressure(hpa, stamp);
        }
        match mount.check(Instant::now(), s.sensors.device_orientation(), s.car.compass_offset()) {
            Some(MountAction::Save(turned, offset)) => {
                if let Err(e) = std::fs::write(&mount_file, CompassMount::text(turned, offset)) {
                    log::warn!("{}: {e}", mount_file.display());
                }
            }
            Some(MountAction::Recalibrate { was, now }) => {
                log::warn!("compass: calibrated with the phone {}, now {}: calibrating again", orientation::describe(was), orientation::describe(now));
                s.car.calibrate_compass();
            }
            None => {}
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
                    s.sim.set_real_vesc(false);
                    set(format!("!VESC: no USB host ({e})"));
                    thread::sleep(Duration::from_secs(5));
                    continue;
                }
            }
        }
        let Some(h) = host.as_mut() else { continue };
        let found = h.find();
        // A VESC plugged in (allowed or not) ends a simulation, with the emergency stop
        // engaged, before its link opens; none found lets the simulator be turned on.
        match &found {
            Ok(Found::None) => s.sim.set_real_vesc(false),
            Ok(Found::NoPermission { .. } | Found::Ready { .. }) => s.sim.set_real_vesc(true),
            Err(_) => {}
        }
        match found {
            Ok(Found::None) if s.sim.active() => set("VESC: simulated (no VESC connected)".into()),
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

fn gnss_loop(s: Arc<Shared>, location_wanted: impl Fn() -> bool) {
    // Polled every 50 ms: a receiver giving 10 fixes a second loses none, and a fix reaches
    // the car at most 50 ms after Android has it.
    const TICKS_PER_S: u32 = 20;
    let mut gnss: Option<Gnss> = None;
    let mut fixes = gnss::FixTracker::default();
    let mut enabled: Option<bool> = None;
    let mut magnetic_reference = false;
    let mut tick: u32 = 0;
    loop {
        thread::sleep(Duration::from_millis(50));
        tick = tick.wrapping_add(1);
        let now = Instant::now();
        if s.sim.active() {
            // The simulator sets the field where the simulated car is: the real one again
            // at the first real fix after it.
            magnetic_reference = false;
        }
        let Some(g) = gnss.as_mut() else {
            if tick % (2 * TICKS_PER_S) == 0 || tick == 1 {
                match Gnss::new() {
                    Ok(g) => gnss = Some(g),
                    Err(e) => s.status().gps = format!("!GPS: {e}"),
                }
            }
            continue;
        };
        if !location_wanted() {
            // No activity (the process outlives it): the receiver off until the next one.
            if let Err(e) = g.remove_updates() {
                if tick % (5 * TICKS_PER_S) == 0 {
                    log::warn!("GNSS: {e}");
                }
            }
            s.status().gps = "GPS: off while the app is closed".into();
            continue;
        }
        if !permissions::granted(permissions::FINE_LOCATION) {
            s.status().gps = "!GPS: waiting for the location permission".into();
            continue;
        }
        if let Err(e) = g.ensure_requested() {
            // Retried every 2 s (e.g. the permission was only just granted).
            if tick % (2 * TICKS_PER_S) == 0 {
                log::warn!("GNSS: {e}");
            }
            s.status().gps = format!("!GPS: {e}");
            continue;
        }
        if tick % TICKS_PER_S == 0 {
            enabled = g.enabled();
        }
        match g.last() {
            Ok(Some(loc)) => {
                if let Some(fix) = fixes.on_location(&loc, boottime_ns(), now) {
                    // While simulating the simulated GPS goes to the car; the real fix is
                    // kept as the place to start a simulation at.
                    if s.sim.on_real_fix(&fix) {
                        s.car.on_fix(fix);
                        if !magnetic_reference {
                            magnetic_reference = set_magnetic_reference(&s, &fix);
                        }
                    }
                }
            }
            Ok(None) => {}
            Err(e) => {
                if tick % (5 * TICKS_PER_S) == 0 {
                    log::warn!("GNSS: {e}");
                }
            }
        }
        s.status().gps = fixes.status(enabled, now);
    }
}

/// The earth's field where the car is, once, at the first fix: the compass gives no heading
/// before it (it would not know the declination, nor what an undisturbed field looks like).
/// The car does not drive far enough in a run for the field to change.
fn set_magnetic_reference(s: &Shared, fix: &Fix) -> bool {
    let unix_ms = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_millis() as i64);
    match gnss::geomagnetic_field(fix.lat, fix.lon, unix_ms) {
        Ok(Some(r)) => {
            log::info!(
                "magnetic field here: declination {:.1}°, dip {:.1}°, {:.1} µT",
                r.declination.to_degrees(),
                r.inclination.to_degrees(),
                r.strength
            );
            s.car.set_magnetic_reference(r);
            true
        }
        Ok(None) => {
            log::warn!("GeomagneticField gave no field: the compass stays off");
            true
        }
        Err(e) => {
            log::warn!("GeomagneticField: {e}");
            false
        }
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
