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
//!   steady acceleration after about a second: wheel slip is still seen), the yaw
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

impl Default for Fusion {
    fn default() -> Fusion {
        Fusion {
            gravity: None,
            gravity_ns: 0,
            gravity_at: None,
            yaw: None,
            yaw_ns: 0,
            yaw_at: None,
            // The app is landscape: until gravity says which way, its usual landscape.
            device_orientation: orientation::DEFAULT_DEVICE_ORIENTATION,
            mount_yaw: 0.0,
            imu: VecDeque::new(),
            magnetic: VecDeque::new(),
            pressure: VecDeque::new(),
        }
    }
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

    /// How the phone is turned (clockwise degrees, see orientation.rs), when gravity is
    /// fresh enough to say.
    pub(crate) fn device_orientation(&self, now: Instant) -> Option<u32> {
        self.fresh_gravity(now).map(|_| self.device_orientation)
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

/// Which way the phone sat in its mount when the compass's calibration was learnt.
///
/// The calibration (robocar_autonomy::compass) is a hard-iron field in the car's level
/// frame: the car's own (the motor's magnets), and the phone's own, which turns with the
/// phone. Turned over from one landscape to the other (or moved in its mount in any way)
/// the phone's part points elsewhere and the calibration, kept across restarts, gives a
/// wrong heading, often by tens of degrees. So the way the phone sat is kept with it
/// (`COMPASS_MOUNT_FILE`), and a calibration for another way is forgotten: the compass
/// asks for a full circle again, and until then the GPS course gives the heading.
///
/// Only the two landscapes count, held for [`CompassMount::SETTLE`]: a phone in someone's
/// hand (portrait, flat, turning) for a moment keeps the calibration.
#[derive(Clone, Debug, Default)]
pub struct CompassMount {
    /// The device orientation the calibration in use was learnt in, and that calibration.
    saved: Option<(u32, [f64; 3])>,
    /// The orientation now, and since when.
    turned: Option<(u32, Instant)>,
}

/// What [`CompassMount::check`] asks for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MountAction {
    /// A calibration learnt (or found) with the phone turned this way: keep the two together.
    Save(u32, [f64; 3]),
    /// The calibration is for the phone turned `was`, it is now turned `now`: learn it again.
    Recalibrate { was: u32, now: u32 },
}

/// The file in the app's private files that says which way the phone sat when the
/// compass was calibrated (next to the car's compass.txt): "270 12.5 -3.25 40.125".
pub const COMPASS_MOUNT_FILE: &str = "compass_mount.txt";

impl CompassMount {
    /// How long the phone must sit in one landscape before it counts (it is being handled).
    pub const SETTLE: Duration = Duration::from_secs(20);

    /// From the file's text, if any.
    pub fn new(saved_text: Option<&str>) -> CompassMount {
        let saved = saved_text.and_then(|t| {
            let v: Vec<f64> = t.split_whitespace().filter_map(|w| w.parse().ok()).collect();
            let ok = v.len() == 4 && v.iter().all(|x| x.is_finite()) && [0.0, 90.0, 180.0, 270.0].contains(&v[0]);
            ok.then(|| (v[0] as u32, [v[1], v[2], v[3]]))
        });
        CompassMount { saved, turned: None }
    }

    /// The file's text for a calibration `offset` learnt with the phone `turned`.
    pub fn text(turned: u32, offset: [f64; 3]) -> String {
        format!("{turned} {} {} {}\n", offset[0], offset[1], offset[2])
    }

    /// At `now`, the phone `turned` (None: not known) and the car's compass calibrated
    /// with `offset` (None: not calibrated).
    pub fn check(&mut self, now: Instant, turned: Option<u32>, offset: Option<[f64; 3]>) -> Option<MountAction> {
        let o = turned?;
        if o % 180 != 90 {
            // Not on the car (in a hand, lying flat): when it is back, it settles again.
            self.turned = None;
            return None;
        }
        let since = match self.turned {
            Some((t, since)) if t == o => since,
            _ => {
                self.turned = Some((o, now));
                now
            }
        };
        let offset = offset.filter(|_| now.saturating_duration_since(since) >= Self::SETTLE)?;
        match self.saved {
            // The calibration in use is the one saved: valid only the way it was learnt.
            Some((was, off)) if (0..3).all(|i| (off[i] - offset[i]).abs() < 1e-6) => (was != o).then_some(MountAction::Recalibrate { was, now: o }),
            // A new one (or one from before this file existed): learnt the way it sits now.
            _ => {
                self.saved = Some((o, offset));
                Some(MountAction::Save(o, offset))
            }
        }
    }
}

/// The sensors' line with how the phone sits, when gravity says.
fn with_orientation(found: String, device_orientation: Option<u32>) -> String {
    match device_orientation {
        Some(o) => format!("{found}; {}", orientation::describe(o)),
        None => found,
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
    /// without sensors) every reading is None and the rotation assumes the usual landscape
    /// (`orientation::DEFAULT_DEVICE_ORIENTATION`).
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

    /// How the phone is turned from its natural (portrait) orientation, clockwise degrees
    /// (90: landscape with the USB port on the left, 270: on the right); None without a
    /// fresh gravity reading. It changes as soon as the phone is turned over, before Android
    /// rotates the screen.
    pub fn device_orientation(&self) -> Option<u32> {
        self.fusion().device_orientation(Instant::now())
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

    /// One short line for the screen, e.g. "sensors: gravity, gyroscope; no barometer;
    /// landscape, USB port left" (how the phone sits, once gravity says).
    pub fn status(&self) -> String {
        let found = self.shared.status.lock().map(|s| s.clone()).unwrap_or_default();
        with_orientation(found, self.device_orientation())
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

    /// 100 Hz: plenty for 20 Hz odometry and for wheel slip, and under Android 12's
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
        // Without gravity the usual landscape is assumed (right edge on top): a sensor at 90
        // needs no turn.
        assert_eq!(f.image_rotation(90), 0);
        assert_eq!(f.device_orientation(now), None);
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

    /// The device axes (Android's x, y, z) in the car's level frame (forward, left, up) of a
    /// phone mounted with its back camera looking ahead and `pitch_deg` below the horizon,
    /// turned `turned` degrees clockwise (seen from the screen) from portrait: 90 is
    /// landscape with the USB port on the left, 270 on the right. Built from the mount, not
    /// from `LevelFrame`.
    fn mount(turned: u32, pitch_deg: f64) -> [[f64; 3]; 3] {
        let (d, p) = ((turned as f64).to_radians(), pitch_deg.to_radians());
        // Portrait: z out of the screen (backwards, against the camera), y up the screen
        // (tilted back with it), x to the right (seen from the screen, i.e. from behind).
        let z0 = [-p.cos(), 0.0, p.sin()];
        let y0 = [p.sin(), 0.0, p.cos()];
        let x0 = [0.0, -1.0, 0.0];
        // Turned clockwise as seen from the screen: y towards x, x towards -y.
        let x = [0, 1, 2].map(|i| d.cos() * x0[i] - d.sin() * y0[i]);
        let y = [0, 1, 2].map(|i| d.sin() * x0[i] + d.cos() * y0[i]);
        [x, y, z0]
    }

    /// A vector of the car's level frame as the phone's sensors report it.
    fn device(axes: &[[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
        axes.map(|a| a[0] * v[0] + a[1] * v[1] + a[2] * v[2])
    }

    #[test]
    fn either_landscape_gives_the_same_tilt_heading_turn_and_push() {
        // The phone in each of its four positions (the app is landscape: 90 and 270), the
        // camera ahead and 10° down, the car heading 30° east of north (north 30° to its
        // left), turning left at 0.25 rad/s and speeding up at 1.5 m/s² while leaning 4°
        // with its left side up. Every reading in the car's frame must be the same.
        let t = Instant::now();
        let (pitch, heading, rate, push, lean) = (10.0, 30f64.to_radians(), 0.25, 1.5, 4f64.to_radians());
        // The earth's field: 22 µT north, 42 µT down.
        let field = [22.0 * heading.cos(), 22.0 * heading.sin(), -42.0];
        let mut first: Option<(f64, [f64; 3], [f64; 3])> = None;
        for turned in [90, 270, 0, 180] {
            let level = mount(turned, pitch);
            let tilted = |v: [f64; 3]| {
                // A rotation about forward by `lean` (left side up).
                let (c, s) = (lean.cos(), lean.sin());
                [v[0], c * v[1] - s * v[2], s * v[1] + c * v[2]]
            };
            // The phone's axes in the world: the car's lean applied to the mount.
            let axes = level.map(tilted);
            let g = device(&axes, [0.0, 0.0, 9.81]);
            let mut f = Fusion::default();
            for i in 0..50 {
                f.on_accel(g, i * 10 * MS, t, true);
            }
            let case = format!("turned {turned}");
            assert_eq!(f.device_orientation(t), Some(turned), "{case}");
            assert_eq!(with_orientation("sensors: gravity".into(), Some(turned)), format!("sensors: gravity; {}", orientation::describe(turned)));
            // The camera's tilt, about 10° down (the lean takes a little from it).
            let p = f.camera_pitch_deg(t).unwrap();
            assert!((p - pitch).abs() < 0.1, "{case}: pitch {p}");
            // Turning left: positive, in any position.
            f.on_gyro(device(&axes, [0.0, 0.0, rate]), 600 * MS, t);
            assert!((f.yaw_rate(t).unwrap().0 - rate).abs() < 1e-9, "{case}");
            // Speeding up: forward (the lean is about the forward axis, which stays level);
            // the lean: its left side up.
            let a = device(&axes, [push, 0.0, 9.81]);
            f.on_raw_accel(a, t);
            let imu = f.imu.pop_back().unwrap();
            // (Leaning, the camera's view made level points 0.7° off the car's axis: a 2 %
            // sideways share of the push, the same in every position.)
            assert!((imu.accel[0] - push).abs() < 1e-3 && imu.accel[1].abs() < 0.03, "{case}: {:?}", imu.accel);
            assert!((imu.yaw_rate - rate).abs() < 1e-9 && (imu.roll - lean).abs() < 1e-3, "{case}: roll {}", imu.roll);
            // The compass: north is atan2(left, forward) in the level frame (as
            // robocar_autonomy::compass takes it), 30° left of the car's axis.
            f.on_magnetic(device(&axes, field), t);
            let m = f.magnetic.pop_back().unwrap().field;
            let north = m[1].atan2(m[0]);
            assert!((north - heading).abs() < 1f64.to_radians(), "{case}: north {}° left", north.to_degrees());
            assert!((m[2] + 42.0).abs() < 0.1, "{case}: {m:?}");
            // And exactly what the first position read.
            let (p0, a0, m0) = *first.get_or_insert((p, imu.accel, m));
            assert!((p - p0).abs() < 1e-9 && (0..3).all(|i| (imu.accel[i] - a0[i]).abs() < 1e-9 && (m[i] - m0[i]).abs() < 1e-9), "{case}");
        }
    }

    #[test]
    fn flipping_between_the_landscapes_while_running() {
        // Mounted USB port right, then turned over (USB port left) without stopping: the
        // orientation follows within the gravity filter's time, and the level frame never
        // reads the turn as a heading change or a push.
        let t = Instant::now();
        let mut f = Fusion::default();
        let mut ns = 0;
        let mut hold = |f: &mut Fusion, turned: u32, n: i64| {
            let g = device(&mount(turned, 8.0), [0.0, 0.0, 9.81]);
            for _ in 0..n {
                ns += 10 * MS;
                f.on_accel(g, ns, t, true);
            }
        };
        hold(&mut f, 270, 100);
        assert_eq!((f.device_orientation(t), f.image_rotation(90)), (Some(270), 0));
        hold(&mut f, 90, 100);
        assert_eq!((f.device_orientation(t), f.image_rotation(90)), (Some(90), 180));
        let axes = mount(90, 8.0);
        f.on_magnetic(device(&axes, [20.0, 0.0, -40.0]), t);
        let m = f.magnetic.pop_back().unwrap().field;
        assert!(m[1].atan2(m[0]).abs() < 1e-3, "{m:?}");
        f.on_raw_accel(device(&axes, [0.0, 0.0, 9.81]), t);
        let a = f.imu.pop_back().unwrap().accel;
        assert!(a[0].abs() < 0.01 && a[1].abs() < 0.01, "{a:?}");
    }

    #[test]
    fn a_compass_calibration_belongs_to_the_way_the_phone_sits() {
        let t0 = Instant::now();
        let settle = CompassMount::SETTLE.as_secs();
        let at = |s: u64| t0 + Duration::from_secs(s);
        let cal = [12.5, -3.25, 40.125];
        // Nothing saved yet, a calibration in use (from before): kept for the way the phone
        // sits once it has sat so for a while.
        let mut m = CompassMount::new(None);
        assert_eq!(m.check(at(0), Some(270), Some(cal)), None);
        assert_eq!(m.check(at(settle - 1), Some(270), Some(cal)), None, "still settling");
        assert_eq!(m.check(at(settle), Some(270), Some(cal)), Some(MountAction::Save(270, cal)));
        assert_eq!(m.check(at(settle + 1), Some(270), Some(cal)), None);
        // Handled: turned over for a moment and back, held in portrait, gravity lost: nothing.
        let t = 100;
        for (k, o) in [Some(90), None, Some(0), Some(180), Some(270)].into_iter().enumerate() {
            assert_eq!(m.check(at(t + k as u64), o, Some(cal)), None, "{o:?}");
        }
        for k in 0..2 * settle {
            assert_eq!(m.check(at(t + 10 + k), Some(0), Some(cal)), None, "portrait for a long time");
        }
        // Back in the other landscape after that: it settles afresh.
        assert_eq!(m.check(at(t + 100), Some(90), Some(cal)), None);
        assert_eq!(m.check(at(t + 101), Some(0), Some(cal)), None);
        assert_eq!(m.check(at(t + 102), Some(90), Some(cal)), None, "the portrait spell does not count");
        // Turned over to the other landscape and left so: learnt again.
        let t = t + 102;
        assert_eq!(m.check(at(t + settle - 1), Some(90), Some(cal)), None);
        assert_eq!(m.check(at(t + settle), Some(90), Some(cal)), Some(MountAction::Recalibrate { was: 270, now: 90 }));
        // Uncalibrated until the full circle; the new calibration belongs to this way.
        assert_eq!(m.check(at(t + settle + 1), Some(90), None), None);
        let new = [-20.0, 4.0, 38.0];
        assert_eq!(m.check(at(t + 200), Some(90), Some(new)), Some(MountAction::Save(90, new)));
        assert_eq!(m.check(at(t + 201), Some(90), Some(new)), None);
        // The file: written and read back the same; the next start finds the phone turned
        // back: the saved calibration is not for it.
        let text = CompassMount::text(90, new);
        let mut next = CompassMount::new(Some(&text));
        assert_eq!(next.check(at(0), Some(270), Some(new)), None);
        assert_eq!(next.check(at(settle), Some(270), Some(new)), Some(MountAction::Recalibrate { was: 90, now: 270 }));
        // Read the same way round: nothing to do.
        let mut same = CompassMount::new(Some(&text));
        assert_eq!(same.check(at(0), Some(90), Some(new)), None);
        assert_eq!(same.check(at(3 * settle), Some(90), Some(new)), None);
        // A file that is not one: as if none.
        for bad in ["", "90 1 2", "45 1 2 3", "90 1 2 nan", "x 1 2 3"] {
            let mut m = CompassMount::new(Some(bad));
            m.check(at(0), Some(270), Some(cal));
            assert_eq!(m.check(at(settle), Some(270), Some(cal)), Some(MountAction::Save(270, cal)), "{bad:?}");
        }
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
        assert_eq!(f.image_rotation(90), 0);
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
        assert_eq!(s.image_rotation(90), 0);
        assert_eq!(s.device_orientation(), None);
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
