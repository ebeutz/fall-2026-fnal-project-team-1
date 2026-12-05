//! The phone's accelerometer (or its fused gravity sensor) and gyroscope, read through
//! ASensorManager on a thread of their own.
//!
//! They replace three things the Pi had to be told: the camera's tilt (`camera_pitch_deg`
//! came from the config), which way up the camera was mounted (fixed), and the yaw rate,
//! which came from the steering angle only. The yaw rate is the gyro projected on the
//! vertical, so it is right however the phone sits in its mount.

// Off Android nothing feeds the fusion but the tests.
#![cfg_attr(not(target_os = "android"), allow(dead_code))]

use super::orientation;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// How old a yaw rate may be before it is not reported: the car then falls back to the
/// steering angle.
const YAW_RATE_MAX_AGE: Duration = Duration::from_millis(500);
/// How old the gravity estimate may be before it is not reported.
const GRAVITY_MAX_AGE: Duration = Duration::from_secs(2);
/// Low-pass time constant for the raw accelerometer: long enough to average out the car's
/// own accelerations (braking, cornering, bumps), short enough to follow a re-mount.
const ACCEL_TAU_S: f64 = 1.0;
/// The fused gravity sensor already removes linear acceleration; only smooth its jitter.
const GRAVITY_TAU_S: f64 = 0.1;
/// A light smoothing of the gyro so a single noisy sample does not reach the odometry.
const GYRO_TAU_S: f64 = 0.04;

/// Low-pass filtered gravity and gyro, fed event by event. Kept apart from the NDK so it can
/// be tested on any machine.
#[derive(Default)]
pub(crate) struct Fusion {
    gravity: Option<[f64; 3]>,
    gravity_ns: i64,
    gravity_at: Option<Instant>,
    yaw: Option<f64>,
    yaw_ns: i64,
    yaw_at: Option<Instant>,
    /// Device orientation, clockwise degrees, with hysteresis (see orientation.rs).
    device_orientation: u32,
}

/// Exponential smoothing step for a sample `dt_s` after the previous one.
fn blend(old: f64, new: f64, dt_s: f64, tau_s: f64) -> f64 {
    let a = 1.0 - (-dt_s.clamp(0.0, 1.0) / tau_s).exp();
    old + a * (new - old)
}

impl Fusion {
    /// An accelerometer (or gravity sensor, `fused`) sample in m/s², device frame.
    pub(crate) fn on_accel(&mut self, a: [f64; 3], ns: i64, at: Instant, fused: bool) {
        if !a.iter().all(|v| v.is_finite()) {
            return;
        }
        let tau = if fused { GRAVITY_TAU_S } else { ACCEL_TAU_S };
        let g = match self.gravity {
            Some(old) => {
                let dt = (ns - self.gravity_ns) as f64 * 1e-9;
                [blend(old[0], a[0], dt, tau), blend(old[1], a[1], dt, tau), blend(old[2], a[2], dt, tau)]
            }
            None => a,
        };
        self.gravity = Some(g);
        self.gravity_ns = ns;
        self.gravity_at = Some(at);
        if let Some(up) = orientation::up_vector(g) {
            self.device_orientation = orientation::device_orientation(self.device_orientation, up);
        }
    }

    /// A gyroscope sample in rad/s, device frame. Ignored until gravity is known.
    pub(crate) fn on_gyro(&mut self, w: [f64; 3], ns: i64, at: Instant) {
        let Some(up) = self.gravity.and_then(orientation::up_vector) else { return };
        if !w.iter().all(|v| v.is_finite()) {
            return;
        }
        let rate = orientation::yaw_rate(w, up);
        let fresh = self.yaw_at.is_some_and(|t| at.saturating_duration_since(t) < YAW_RATE_MAX_AGE);
        self.yaw = Some(match self.yaw {
            Some(old) if fresh => blend(old, rate, (ns - self.yaw_ns) as f64 * 1e-9, GYRO_TAU_S),
            _ => rate,
        });
        self.yaw_ns = ns;
        self.yaw_at = Some(at);
    }

    fn fresh_gravity(&self, now: Instant) -> Option<[f64; 3]> {
        let at = self.gravity_at?;
        (now.saturating_duration_since(at) <= GRAVITY_MAX_AGE).then_some(self.gravity?)
    }

    pub(crate) fn gravity(&self, now: Instant) -> Option<[f32; 3]> {
        self.fresh_gravity(now).map(|g| [g[0] as f32, g[1] as f32, g[2] as f32])
    }

    pub(crate) fn yaw_rate(&self, now: Instant) -> Option<(f64, Instant)> {
        let at = self.yaw_at?;
        (now.saturating_duration_since(at) <= YAW_RATE_MAX_AGE).then_some((self.yaw?, at))
    }

    pub(crate) fn camera_pitch_deg(&self, now: Instant) -> Option<f64> {
        orientation::up_vector(self.fresh_gravity(now)?).map(orientation::camera_pitch_deg)
    }

    pub(crate) fn image_rotation(&self, sensor_orientation: i32) -> u32 {
        orientation::image_rotation(sensor_orientation, self.device_orientation)
    }
}

struct Shared {
    stop: AtomicBool,
    fusion: Mutex<Fusion>,
    status: Mutex<String>,
}

/// The motion sensors. Reading never blocks for long: the sensor thread only holds the lock
/// to fold in a batch of events.
pub struct Sensors {
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

impl Sensors {
    /// Starts reading the sensors at about 100 Hz on a thread of their own. Off Android (or
    /// without sensors) every reading is None and the rotation assumes a portrait phone.
    pub fn start() -> Sensors {
        let shared = Arc::new(Shared {
            stop: AtomicBool::new(false),
            fusion: Mutex::new(Fusion::default()),
            status: Mutex::new("sensors: starting".into()),
        });
        #[cfg(target_os = "android")]
        let thread = {
            let s = shared.clone();
            std::thread::Builder::new()
                .name("sensors".into())
                .spawn(move || ndk::run(&s))
                .map_err(|e| log::error!("cannot start the sensor thread: {e}"))
                .ok()
        };
        #[cfg(not(target_os = "android"))]
        let thread = {
            *shared.status.lock().unwrap() = "sensors: not on Android".into();
            None
        };
        Sensors { shared, thread }
    }

    fn fusion(&self) -> std::sync::MutexGuard<'_, Fusion> {
        self.shared.fusion.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Low-passed gravity in the device frame (m/s², pointing up as Android's accelerometer
    /// reports it: flat face-up is about [0, 0, 9.8]).
    pub fn gravity(&self) -> Option<[f32; 3]> {
        self.fusion().gravity(Instant::now())
    }

    /// Rotation rate about the vertical in rad/s, counter-clockwise seen from above positive,
    /// with the time of the gyro sample. None when the gyro (or gravity) is missing or stale.
    pub fn yaw_rate(&self) -> Option<(f64, Instant)> {
        self.fusion().yaw_rate(Instant::now())
    }

    /// How far below the horizon the back camera looks, degrees, down positive.
    pub fn camera_pitch_deg(&self) -> Option<f64> {
        self.fusion().camera_pitch_deg(Instant::now())
    }

    /// The clockwise rotation (0, 90, 180, 270) to apply to the back camera's buffer so the
    /// picture is upright, for a camera with this SENSOR_ORIENTATION.
    pub fn image_rotation(&self, sensor_orientation: i32) -> u32 {
        self.fusion().image_rotation(sensor_orientation)
    }

    /// One short line for the screen, e.g. "sensors: gravity + gyroscope".
    pub fn status(&self) -> String {
        self.shared.status.lock().map(|s| s.clone()).unwrap_or_default()
    }
}

impl Drop for Sensors {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

#[cfg(target_os = "android")]
mod ndk {
    use super::{Fusion, Shared};
    use crate::media::{clock_ns, stamp_from_ns};
    use ndk_sys::*;
    use std::ffi::CString;
    use std::ptr::null_mut;
    use std::sync::atomic::Ordering;
    use std::time::Instant;

    /// 100 Hz: plenty for 20 Hz odometry, and under Android 12's 200 Hz cap for apps without
    /// HIGH_SAMPLING_RATE_SENSORS.
    const PERIOD_US: i32 = 10_000;
    const LOOPER_ID: i32 = 7;

    /// The sensor manager for this app. getInstanceForPackage wants the package name, which
    /// is the process name of an app: /proc/self/cmdline saves a JNI call.
    unsafe fn manager() -> *mut ASensorManager {
        let name = std::fs::read("/proc/self/cmdline").unwrap_or_default();
        let name: Vec<u8> = name.into_iter().take_while(|&b| b != 0).collect();
        if let Ok(pkg) = CString::new(name) {
            if !pkg.as_bytes().is_empty() {
                let m = ASensorManager_getInstanceForPackage(pkg.as_ptr());
                if !m.is_null() {
                    return m;
                }
            }
        }
        #[allow(deprecated)]
        ASensorManager_getInstance()
    }

    unsafe fn enable(queue: *mut ASensorEventQueue, sensor: *const ASensor) -> bool {
        if sensor.is_null() {
            return false;
        }
        if ASensorEventQueue_registerSensor(queue, sensor, PERIOD_US, 0) >= 0 {
            return true;
        }
        ASensorEventQueue_enableSensor(queue, sensor) >= 0
            && ASensorEventQueue_setEventRate(queue, sensor, PERIOD_US) >= 0
    }

    fn set_status(shared: &Shared, s: String) {
        log::info!("{s}");
        if let Ok(mut st) = shared.status.lock() {
            *st = s;
        }
    }

    /// The sensor thread: an ALooper of its own, woken by the event queue's fd, polled with a
    /// timeout so it notices `stop`.
    pub(super) fn run(shared: &Shared) {
        // SAFETY: every pointer comes from the NDK and is used on this thread only; the queue
        // is destroyed before the function returns.
        unsafe {
            let looper = ALooper_prepare(ALOOPER_PREPARE_ALLOW_NON_CALLBACKS as i32);
            let mgr = manager();
            if looper.is_null() || mgr.is_null() {
                set_status(shared, "sensors: no sensor manager".into());
                return;
            }
            let gravity = ASensorManager_getDefaultSensor(mgr, ASENSOR_TYPE_GRAVITY);
            let (accel, fused) = if gravity.is_null() {
                (ASensorManager_getDefaultSensor(mgr, ASENSOR_TYPE_ACCELEROMETER), false)
            } else {
                (gravity, true)
            };
            let gyro = ASensorManager_getDefaultSensor(mgr, ASENSOR_TYPE_GYROSCOPE);
            let queue = ASensorManager_createEventQueue(mgr, looper, LOOPER_ID, None, null_mut());
            if queue.is_null() {
                set_status(shared, "sensors: cannot create an event queue".into());
                return;
            }
            let have_accel = enable(queue, accel);
            let have_gyro = enable(queue, gyro);
            set_status(
                shared,
                format!(
                    "sensors: {} + {}",
                    match (have_accel, fused) {
                        (false, _) => "no accelerometer",
                        (true, true) => "gravity",
                        (true, false) => "accelerometer",
                    },
                    if have_gyro { "gyroscope" } else { "no gyroscope" }
                ),
            );
            let mut events: [ASensorEvent; 32] = std::mem::zeroed();
            while !shared.stop.load(Ordering::Relaxed) {
                ALooper_pollOnce(100, null_mut(), null_mut(), null_mut());
                loop {
                    let n = ASensorEventQueue_getEvents(queue, events.as_mut_ptr(), events.len());
                    if n <= 0 {
                        break;
                    }
                    let (now_ns, now) = (clock_ns(libc::CLOCK_BOOTTIME), Instant::now());
                    let mut fusion = shared.fusion.lock().unwrap_or_else(|e| e.into_inner());
                    for ev in &events[..n as usize] {
                        fold(&mut fusion, ev, now_ns, now, fused);
                    }
                }
            }
            if have_accel {
                ASensorEventQueue_disableSensor(queue, accel);
            }
            if have_gyro {
                ASensorEventQueue_disableSensor(queue, gyro);
            }
            ASensorManager_destroyEventQueue(mgr, queue);
        }
    }

    /// Folds one event into the fusion. Sensor timestamps are CLOCK_BOOTTIME nanoseconds
    /// (SystemClock.elapsedRealtimeNanos).
    fn fold(fusion: &mut Fusion, ev: &ASensorEvent, now_ns: i64, now: Instant, fused: bool) {
        // SAFETY: the union's `data` view covers every sensor type's first three floats.
        let d = unsafe { ev.__bindgen_anon_1.__bindgen_anon_1.data };
        let v = [d[0] as f64, d[1] as f64, d[2] as f64];
        let at = stamp_from_ns(ev.timestamp, now_ns, now);
        match ev.type_ {
            ASENSOR_TYPE_GRAVITY | ASENSOR_TYPE_ACCELEROMETER => fusion.on_accel(v, ev.timestamp, at, fused),
            ASENSOR_TYPE_GYROSCOPE => fusion.on_gyro(v, ev.timestamp, at),
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: i64 = 1_000_000;

    #[test]
    fn nothing_before_data() {
        let f = Fusion::default();
        let now = Instant::now();
        assert!(f.gravity(now).is_none());
        assert!(f.yaw_rate(now).is_none());
        assert!(f.camera_pitch_deg(now).is_none());
        // Without gravity a portrait phone is assumed.
        assert_eq!(f.image_rotation(90), 90);
    }

    #[test]
    fn landscape_mount_on_a_turning_car() {
        let mut f = Fusion::default();
        let t0 = Instant::now();
        // Landscape, right edge on top, tilted so the camera looks 10° down: up = (cos, 0, sin).
        let p = 10f64.to_radians();
        let up = [p.cos(), 0.0, p.sin()];
        for i in 0..300 {
            let at = t0 + Duration::from_millis(i * 10);
            // A bump now and then in the raw accelerometer: the low-pass keeps the tilt.
            let bump = if i % 50 == 0 { 3.0 } else { 0.0 };
            let a = [9.81 * up[0], 9.81 * up[1] + bump, 9.81 * up[2]];
            f.on_accel(a, i as i64 * 10 * MS, at, false);
            // Turning left (CCW from above) at 0.3 rad/s: the gyro sees 0.3 about `up`.
            f.on_gyro([0.3 * up[0], 0.3 * up[1], 0.3 * up[2]], i as i64 * 10 * MS + 5 * MS, at);
        }
        let now = t0 + Duration::from_millis(3000);
        assert!((f.camera_pitch_deg(now).unwrap() - 10.0).abs() < 1.0);
        let (rate, at) = f.yaw_rate(now).unwrap();
        assert!((rate - 0.3).abs() < 1e-3);
        assert_eq!(at, t0 + Duration::from_millis(2990));
        // Right edge on top is device orientation 270: SENSOR_ORIENTATION 90 needs no turn.
        assert_eq!(f.image_rotation(90), 0);
        // Stale after half a second without gyro events.
        assert!(f.yaw_rate(now + Duration::from_secs(1)).is_none());
        assert!(f.gravity(now + Duration::from_secs(3)).is_none());
    }

    #[test]
    fn portrait_flat_and_upside_down() {
        let mut f = Fusion::default();
        let t = Instant::now();
        let mut ns = 0;
        // Two seconds of the fused gravity sensor at 100 Hz.
        let mut hold = |f: &mut Fusion, a: [f64; 3]| {
            for _ in 0..200 {
                ns += 10 * MS;
                f.on_accel(a, ns, t, true);
            }
        };
        hold(&mut f, [0.0, 9.81, 0.0]);
        assert_eq!(f.image_rotation(90), 90);
        assert!(f.camera_pitch_deg(t).unwrap().abs() < 1e-6);
        // Laid flat: the rotation is kept, the camera looks straight down.
        hold(&mut f, [0.0, 0.0, 9.81]);
        assert_eq!(f.image_rotation(90), 90);
        assert!((f.camera_pitch_deg(t).unwrap() - 90.0).abs() < 1e-3);
        // Upside down.
        hold(&mut f, [0.0, -9.81, 0.0]);
        assert_eq!(f.image_rotation(90), 270);
    }
}
