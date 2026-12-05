//! The phone's accelerometer (and its fused gravity sensor), gyroscope, magnetometer and
//! barometer, read through ASensorManager on a thread of their own.
//!
//! They replace three things the Pi had to be told: the camera's tilt (`camera_pitch_deg`
//! came from the config), which way up the camera was mounted (fixed), and the yaw rate,
//! which came from the steering angle only. The yaw rate is the gyro projected on the
//! vertical, so it is right however the phone sits in its mount.
//!
//! For the car they are turned into its level frame (forward, left, up; `LevelFrame` from
//! gravity and the mount's yaw, `camera_yaw_deg`) and queued for the app to pass on:
//! - `Imu`: the acceleration without gravity (the raw accelerometer less the gravity
//!   sensor, or less its own 1 s low-pass on a phone without one, which then loses a
//!   steady acceleration after about a second: impacts and jolts are still seen), the yaw
//!   rate and the camera's pitch, one per accelerometer sample (100 Hz);
//! - `Magnetic`: the magnetometer, 50 Hz. The uncalibrated sensor where there is one:
//!   Android's own calibration assumes a phone that turns freely in a constant field, and
//!   re-estimates itself while driving (the motor's magnets, a steel kerb), shifting the
//!   heading without saying so. The car learns the offset of phone and car together and
//!   keeps it (robocar_autonomy::compass). On a phone with only the calibrated sensor the
//!   car learns what Android leaves, which is usually close to nothing;
//! - pressure, hPa, 10 Hz, for the road's grade (robocar_autonomy::grade).

// Off Android nothing feeds the fusion but the tests.
#![cfg_attr(not(target_os = "android"), allow(dead_code))]

use super::orientation;
use robocar_core::LevelFrame;
use robocar_core::msgs::{Imu, Magnetic};
use std::collections::VecDeque;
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
/// How many samples wait for the app at most (a few seconds' worth); older ones are dropped
/// if nobody takes them.
const MAX_QUEUED: usize = 400;
/// Pressures outside this (hPa) are not air pressure on the earth's surface.
const PRESSURE_RANGE: std::ops::RangeInclusive<f64> = 300.0..=1100.0;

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
    /// Where the camera looks relative to the car's axis, rad, + = left.
    mount_yaw: f64,
    imu: VecDeque<Imu>,
    magnetic: VecDeque<Magnetic>,
    pressure: VecDeque<(f64, Instant)>,
}

fn push<T>(q: &mut VecDeque<T>, v: T) {
    if q.len() >= MAX_QUEUED {
        q.pop_front();
    }
    q.push_back(v);
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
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

    /// A raw accelerometer sample (m/s², device frame): queues an `Imu` once gravity is known.
    pub(crate) fn on_raw_accel(&mut self, a: [f64; 3], at: Instant) {
        if !a.iter().all(|v| v.is_finite()) {
            return;
        }
        let Some(g) = self.fresh_gravity(at) else { return };
        let Some(frame) = LevelFrame::new(g, self.mount_yaw) else { return };
        let yaw_rate = self.yaw_rate(at).map_or(f64::NAN, |(r, _)| r);
        let imu = Imu { stamp: at, accel: frame.to_level(sub(a, g)), yaw_rate, pitch: frame.camera_pitch(), roll: frame.roll() };
        push(&mut self.imu, imu);
    }

    /// A magnetometer sample (µT, device frame), queued in the level frame.
    pub(crate) fn on_magnetic(&mut self, m: [f64; 3], at: Instant) {
        if !m.iter().all(|v| v.is_finite()) {
            return;
        }
        let Some(frame) = self.fresh_gravity(at).and_then(|g| LevelFrame::new(g, self.mount_yaw)) else { return };
        push(&mut self.magnetic, Magnetic { stamp: at, field: frame.to_level(m) });
    }

    /// A barometer sample, hPa.
    pub(crate) fn on_pressure(&mut self, hpa: f64, at: Instant) {
        if PRESSURE_RANGE.contains(&hpa) {
            push(&mut self.pressure, (hpa, at));
        }
    }

    #[cfg(test)]
    fn set_mount_yaw_for_test(&mut self, rad: f64) {
        self.mount_yaw = rad;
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

/// Which sensors the phone has, for the screen.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Found {
    pub accelerometer: bool,
    /// Android's gravity sensor (accelerometer and gyroscope fused).
    pub gravity: bool,
    pub gyroscope: bool,
    /// None: no magnetometer; Some(true): the uncalibrated one.
    pub magnetometer: Option<bool>,
    pub barometer: bool,
}

/// "sensors: gravity, gyroscope, compass (raw), barometer", with what is missing after a
/// semicolon: no barometer means no slope from height (the tilt alone), no magnetometer no
/// heading before the car drives.
pub(crate) fn status_text(f: Found) -> String {
    let mut have = Vec::new();
    let mut missing = Vec::new();
    match (f.gravity, f.accelerometer) {
        (true, _) => have.push("gravity"),
        (false, true) => have.push("accelerometer"),
        (false, false) => missing.push("no accelerometer"),
    }
    if f.gyroscope { have.push("gyroscope") } else { missing.push("no gyroscope") }
    match f.magnetometer {
        Some(true) => have.push("compass (raw)"),
        Some(false) => have.push("compass"),
        None => missing.push("no compass"),
    }
    if f.barometer { have.push("barometer") } else { missing.push("no barometer") }
    let parts: Vec<String> = [have, missing].iter().filter(|p| !p.is_empty()).map(|p| p.join(", ")).collect();
    format!("sensors: {}", parts.join("; "))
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

    /// Where the camera looks relative to the car's axis (`camera_yaw_deg`), rad, + = left:
    /// the car's forward for the accelerometer and the compass.
    pub fn set_mount_yaw(&self, rad: f64) {
        if rad.is_finite() {
            self.fusion().mount_yaw = rad;
        }
    }

    /// The accelerometer and gyroscope samples since the last call, in the car's level frame.
    pub fn take_imu(&self) -> Vec<Imu> {
        self.fusion().imu.drain(..).collect()
    }

    /// The magnetometer samples since the last call, in the car's level frame.
    pub fn take_magnetic(&self) -> Vec<Magnetic> {
        self.fusion().magnetic.drain(..).collect()
    }

    /// The barometer samples since the last call: (hPa, when).
    pub fn take_pressure(&self) -> Vec<(f64, Instant)> {
        self.fusion().pressure.drain(..).collect()
    }

    /// One short line for the screen, e.g. "sensors: gravity, gyroscope; no barometer".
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
    use super::{status_text, Found, Fusion, Shared};
    use crate::media::{clock_ns, stamp_from_ns};
    use ndk_sys::*;
    use std::ffi::CString;
    use std::ptr::null_mut;
    use std::sync::atomic::Ordering;
    use std::time::Instant;

    /// 100 Hz: plenty for 20 Hz odometry and for a 30 ms impact, and under Android 12's
    /// 200 Hz cap for apps without HIGH_SAMPLING_RATE_SENSORS.
    const PERIOD_US: i32 = 10_000;
    /// The compass: 50 Hz (also under Android 12's cap for magnetometers).
    const MAG_PERIOD_US: i32 = 20_000;
    /// The barometer: 10 Hz; the grade filters it over a second.
    const PRESSURE_PERIOD_US: i32 = 100_000;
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

    unsafe fn enable(queue: *mut ASensorEventQueue, sensor: *const ASensor, period_us: i32) -> bool {
        if sensor.is_null() {
            return false;
        }
        if ASensorEventQueue_registerSensor(queue, sensor, period_us, 0) >= 0 {
            return true;
        }
        ASensorEventQueue_enableSensor(queue, sensor) >= 0
            && ASensorEventQueue_setEventRate(queue, sensor, period_us) >= 0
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
            let sensor = |t| ASensorManager_getDefaultSensor(mgr, t);
            let gravity = sensor(ASENSOR_TYPE_GRAVITY);
            let accel = sensor(ASENSOR_TYPE_ACCELEROMETER);
            let gyro = sensor(ASENSOR_TYPE_GYROSCOPE);
            let raw_mag = sensor(ASENSOR_TYPE_MAGNETIC_FIELD_UNCALIBRATED);
            let mag = if raw_mag.is_null() { sensor(ASENSOR_TYPE_MAGNETIC_FIELD) } else { raw_mag };
            let baro = sensor(ASENSOR_TYPE_PRESSURE);
            let queue = ASensorManager_createEventQueue(mgr, looper, LOOPER_ID, None, null_mut());
            if queue.is_null() {
                set_status(shared, "sensors: cannot create an event queue".into());
                return;
            }
            let found = Found {
                gravity: enable(queue, gravity, PERIOD_US),
                accelerometer: enable(queue, accel, PERIOD_US),
                gyroscope: enable(queue, gyro, PERIOD_US),
                magnetometer: enable(queue, mag, MAG_PERIOD_US).then_some(!raw_mag.is_null()),
                barometer: enable(queue, baro, PRESSURE_PERIOD_US),
            };
            // Without Android's gravity sensor, gravity is the accelerometer's low-pass.
            let fused = found.gravity;
            set_status(shared, status_text(found));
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
            for s in [gravity, accel, gyro, mag, baro] {
                if !s.is_null() {
                    ASensorEventQueue_disableSensor(queue, s);
                }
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
            ASENSOR_TYPE_GRAVITY => fusion.on_accel(v, ev.timestamp, at, true),
            ASENSOR_TYPE_ACCELEROMETER => {
                if !fused {
                    fusion.on_accel(v, ev.timestamp, at, false);
                }
                fusion.on_raw_accel(v, at);
            }
            ASENSOR_TYPE_GYROSCOPE => fusion.on_gyro(v, ev.timestamp, at),
            // The uncalibrated sensor's first three values are the raw field (the next
            // three Android's bias estimate, not used).
            ASENSOR_TYPE_MAGNETIC_FIELD | ASENSOR_TYPE_MAGNETIC_FIELD_UNCALIBRATED => fusion.on_magnetic(v, at),
            ASENSOR_TYPE_PRESSURE => fusion.on_pressure(v[0], at),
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

    #[test]
    fn samples_in_the_cars_level_frame() {
        let mut f = Fusion::default();
        let t = Instant::now();
        // Landscape, camera 10° down, as above; the car brakes at 2 m/s² and turns left.
        let p = 10f64.to_radians();
        let up = [p.cos(), 0.0, p.sin()];
        // The car's forward in the device frame: the camera's (-z) made level.
        let fwd = [p.sin(), 0.0, -p.cos()];
        let g = [9.81 * up[0], 9.81 * up[1], 9.81 * up[2]];
        // Nothing before gravity.
        f.on_raw_accel(g, t);
        f.on_magnetic([0.0, 0.0, 40.0], t);
        assert!(f.imu.is_empty() && f.magnetic.is_empty());
        f.on_accel(g, 0, t, true);
        f.on_gyro([0.2 * up[0], 0.2 * up[1], 0.2 * up[2]], 0, t);
        f.on_raw_accel([g[0] - 2.0 * fwd[0], g[1] - 2.0 * fwd[1], g[2] - 2.0 * fwd[2]], t);
        let s = f.imu.pop_front().unwrap();
        assert!((s.accel[0] + 2.0).abs() < 1e-9 && s.accel[1].abs() < 1e-9 && s.accel[2].abs() < 1e-9, "{:?}", s.accel);
        assert!((s.yaw_rate - 0.2).abs() < 1e-9 && (s.pitch - p).abs() < 1e-9);
        // Landscape, x up, level across: no roll.
        assert!(s.roll.abs() < 1e-9, "{}", s.roll);
        // A field pointing north and down, the car facing north: forward and down in the level frame.
        let field = [20.0 * fwd[0] - 40.0 * up[0], 20.0 * fwd[1] - 40.0 * up[1], 20.0 * fwd[2] - 40.0 * up[2]];
        f.on_magnetic(field, t);
        let m = f.magnetic.pop_front().unwrap().field;
        assert!((m[0] - 20.0).abs() < 1e-9 && m[1].abs() < 1e-9 && (m[2] + 40.0).abs() < 1e-9, "{m:?}");
        // The camera turned 30° left of the car's axis: the car's forward is 30° right of it.
        f.set_mount_yaw_for_test(30f64.to_radians());
        f.on_magnetic(field, t);
        let m = f.magnetic.pop_front().unwrap().field;
        assert!((m[0] - 20.0 * 30f64.to_radians().cos()).abs() < 1e-9 && (m[1] - 10.0).abs() < 1e-9, "{m:?}");
        // No gyroscope: the yaw rate is NaN, the rest is there.
        let mut f = Fusion::default();
        f.on_accel(g, 0, t, true);
        f.on_raw_accel(g, t);
        assert!(f.imu[0].yaw_rate.is_nan());
        // The barometer: air pressure only; the queue keeps the newest few seconds.
        f.on_pressure(1013.2, t);
        f.on_pressure(0.0, t);
        assert_eq!(f.pressure.len(), 1);
        for _ in 0..1000 {
            f.on_raw_accel(g, t);
        }
        assert_eq!(f.imu.len(), MAX_QUEUED);
    }

    #[test]
    fn what_the_phone_has() {
        let all = Found { accelerometer: true, gravity: true, gyroscope: true, magnetometer: Some(true), barometer: true };
        assert_eq!(status_text(all), "sensors: gravity, gyroscope, compass (raw), barometer");
        let cheap = Found { accelerometer: true, magnetometer: Some(false), ..Found::default() };
        assert_eq!(status_text(cheap), "sensors: accelerometer, compass; no gyroscope, no barometer");
        assert_eq!(status_text(Found::default()), "sensors: no accelerometer, no gyroscope, no compass, no barometer");
    }

    #[test]
    fn timestamps_out_of_order_repeated_or_far_apart() {
        let t = Instant::now();
        let mut f = Fusion::default();
        f.on_accel([0.0, 9.81, 0.0], 1_000 * MS, t, true);
        // An older sample (two batches crossed) or the same time again: no step at all.
        f.on_accel([0.0, 0.0, 9.81], 900 * MS, t, true);
        f.on_accel([0.0, 0.0, 9.81], 900 * MS, t, true);
        assert_eq!(f.gravity(t).unwrap(), [0.0, 9.81, 0.0]);
        // After ten seconds without samples one sample moves the fused gravity almost all
        // the way (the gap counts as at most a second), the raw low-pass two thirds.
        f.on_accel([0.0, 0.0, 9.81], 10_900 * MS, t, true);
        assert!(f.gravity(t).unwrap()[2] > 9.8);
        let mut raw = Fusion::default();
        raw.on_accel([0.0, 9.81, 0.0], 0, t, false);
        raw.on_accel([0.0, 0.0, 9.81], 10_000 * MS, t, false);
        let z = raw.gravity(t).unwrap()[2];
        assert!((z - 9.81 * (1.0 - (-1.0f32).exp())).abs() < 1e-3, "{z}");
        // Gyro samples out of order are not blended backwards.
        f.on_gyro([0.0, 0.0, 1.0], 11_000 * MS, t);
        let first = f.yaw_rate(t).unwrap().0;
        assert!((first - 1.0).abs() < 1e-6, "{first}");
        f.on_gyro([0.0, 0.0, 5.0], 10_990 * MS, t);
        assert_eq!(f.yaw_rate(t).unwrap().0, first);
    }

    #[test]
    fn samples_that_are_not_numbers() {
        let t = Instant::now();
        let mut f = Fusion::default();
        for bad in [f64::NAN, f64::INFINITY] {
            f.on_accel([bad, 9.81, 0.0], 0, t, true);
            f.on_gyro([bad, 0.0, 0.0], 0, t);
            f.on_raw_accel([0.0, bad, 0.0], t);
            f.on_magnetic([0.0, 0.0, bad], t);
            f.on_pressure(bad, t);
        }
        assert!(f.gravity(t).is_none() && f.yaw_rate(t).is_none());
        assert!(f.imu.is_empty() && f.magnetic.is_empty() && f.pressure.is_empty());
        f.on_accel([0.0, 9.81, 0.0], 0, t, true);
        f.on_gyro([f64::NAN, 0.0, 0.0], 0, t);
        assert!(f.yaw_rate(t).is_none());
        f.on_raw_accel([f64::NAN, 9.81, 0.0], t);
        assert!(f.imu.is_empty());
        // A zero accelerometer (free fall, a broken sensor) gives no direction: the
        // orientation stays, and nothing is queued in a level frame that does not exist.
        let mut f = Fusion::default();
        f.on_accel([0.0, 0.0, 0.0], 0, t, true);
        assert_eq!(f.image_rotation(90), 90);
        f.on_raw_accel([0.0, 0.0, 0.0], t);
        f.on_magnetic([1.0, 2.0, 3.0], t);
        f.on_gyro([0.0, 0.0, 1.0], 0, t);
        assert!(f.imu.is_empty() && f.magnetic.is_empty() && f.yaw_rate(t).is_none());
        assert!(f.camera_pitch_deg(t).is_none());
    }

    #[test]
    fn gyro_before_gravity_and_gravity_going_stale() {
        let t = Instant::now();
        let mut f = Fusion::default();
        f.on_gyro([0.0, 0.5, 0.0], 0, t);
        assert!(f.yaw_rate(t).is_none(), "no vertical yet");
        f.on_accel([0.0, 9.81, 0.0], 0, t, true);
        f.on_gyro([0.0, 0.5, 0.0], 0, t);
        assert_eq!(f.yaw_rate(t).unwrap().0, 0.5);
        // The accelerometer stops (sensor thread stalled): after 2 s nothing is queued in
        // a level frame from an old gravity.
        let late = t + Duration::from_millis(2_001);
        f.on_raw_accel([0.0, 9.81, 0.0], late);
        f.on_magnetic([0.0, 20.0, -40.0], late);
        assert!(f.imu.is_empty() && f.magnetic.is_empty());
        assert!(f.gravity(late).is_none() && f.camera_pitch_deg(late).is_none());
        // A gyro sample after a gap starts afresh instead of blending with the old rate.
        f.on_accel([0.0, 9.81, 0.0], 3_000 * MS, late, true);
        f.on_gyro([0.0, -2.0, 0.0], 3_000 * MS, late);
        assert_eq!(f.yaw_rate(late).unwrap().0, -2.0);
    }

    #[test]
    fn without_a_gravity_sensor_a_steady_push_fades() {
        // Only the raw accelerometer: gravity is its 1 s low-pass, so a long steady
        // acceleration (a ramp) leaks into "gravity" and fades out of the IMU, while a
        // short jolt comes through.
        let t0 = Instant::now();
        let mut f = Fusion::default();
        let up = [0.0, 9.81, 0.0];
        for i in 0..200 {
            f.on_accel(up, i * 10 * MS, t0, false);
        }
        // Forward is the camera's -z in portrait: a push of 2 m/s² forward.
        let pushed = [0.0, 9.81, -2.0];
        f.on_accel(pushed, 2_010 * MS, t0, false);
        f.on_raw_accel(pushed, t0);
        let first = f.imu.pop_back().unwrap().accel[0];
        assert!((first - 2.0).abs() < 0.1, "{first}");
        for i in 0..500 {
            f.on_accel(pushed, (2_020 + i * 10) * MS, t0, false);
        }
        f.on_raw_accel(pushed, t0);
        let later = f.imu.pop_back().unwrap().accel[0];
        assert!(later.abs() < 0.05, "faded after 5 s: {later}");
    }

    #[test]
    fn the_queues_keep_the_newest() {
        let t = Instant::now();
        let mut f = Fusion::default();
        f.on_accel([0.0, 9.81, 0.0], 0, t, true);
        for i in 0..(MAX_QUEUED + 50) {
            f.on_magnetic([i as f64, 0.0, 0.0], t);
            f.on_pressure(1000.0 + i as f64 * 1e-3, t);
        }
        assert_eq!(f.magnetic.len(), MAX_QUEUED);
        assert_eq!(f.pressure.len(), MAX_QUEUED);
        assert!((f.pressure.back().unwrap().0 - (1000.0 + (MAX_QUEUED + 49) as f64 * 1e-3)).abs() < 1e-9);
        // The edges of the pressure range.
        let mut f = Fusion::default();
        for (p, kept) in [(300.0, true), (1100.0, true), (299.99, false), (1100.01, false), (-5.0, false)] {
            f.on_pressure(p, t);
            assert_eq!(f.pressure.drain(..).count() == 1, kept, "{p}");
        }
    }

    #[test]
    fn off_android_the_sensors_say_so() {
        let s = Sensors::start();
        assert_eq!(s.status(), "sensors: not on Android");
        assert!(s.gravity().is_none() && s.yaw_rate().is_none() && s.camera_pitch_deg().is_none());
        assert_eq!(s.image_rotation(90), 90);
        s.set_mount_yaw(f64::NAN);
        s.set_mount_yaw(0.2);
        assert!(s.take_imu().is_empty() && s.take_magnetic().is_empty() && s.take_pressure().is_empty());
    }

    #[test]
    fn event_clock_edges() {
        use crate::media::stamp_from_ns;
        let now = Instant::now() + Duration::from_secs(5);
        assert_eq!(stamp_from_ns(0, 999_999_999, now), now - Duration::from_nanos(999_999_999));
        assert_eq!(stamp_from_ns(0, 1_000_000_000, now), now, "a second old: another clock");
        assert_eq!(stamp_from_ns(i64::MIN, i64::MAX, now), now);
        assert_eq!(stamp_from_ns(i64::MAX, i64::MIN, now), now);
        assert_eq!(stamp_from_ns(5, 5, now), now);
        // An Instant too early to go back from.
        let early = Instant::now();
        assert!(stamp_from_ns(0, 900_000_000, early) <= early);
    }
}
