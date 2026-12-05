//! The phone's ambient light sensor (ASensorManager, ASENSOR_TYPE_LIGHT), read on a thread
//! and event queue of its own.
//!
//! The Pi had no light sensor. On the phone it is a second opinion next to the camera for
//! night driving (`robocar_core::msgs::Lighting`): it does not depend on what the camera
//! happens to look at, and the torch does not light it. It sits on the screen side, so with
//! the camera looking ahead it reads the sky or the car behind, and a mount can shade it.
//! Many phones have one; on those without, `ambient_lux` is always None and the camera alone
//! measures the light.
//!
//! It has a thread of its own rather than sharing the motion sensors' (`sensors`): it
//! reports a few times a second at most, and the two then start, fail and stop
//! independently.

// Off Android nothing feeds the filter but the tests.
#![cfg_attr(not(target_os = "android"), allow(dead_code))]

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Instant;

/// Low-pass time constant: a passing shadow, a tree or a car's headlights sweeping over the
/// phone do not change the reading much; walking out of a building does within a few seconds.
const TAU_S: f64 = 1.5;
/// Readings above this (brighter than direct sunlight) are a sensor fault.
const MAX_LUX: f32 = 200_000.0;

/// The light level, low-passed on a log scale (ln(1 + lux)): a drop from 10 to 1 lux matters
/// as much as one from 10 000 to 1 000, and a log-scale average is not dragged by one bright
/// flash.
///
/// The light sensor reports on change only, so a reading holds until the next one: the
/// filter follows the held value through the gaps instead of treating each event as a
/// sample (which would jump to the first new reading after a long quiet spell).
#[derive(Debug, Default)]
pub(crate) struct LuxFilter {
    /// (filtered, held, when the held value arrived), on the log scale.
    state: Option<(f64, f64, Instant)>,
}

/// How far an exponential filter moves toward its input in `dt_s`.
fn blend(old: f64, new: f64, dt_s: f64) -> f64 {
    old + (1.0 - (-dt_s.max(0.0) / TAU_S).exp()) * (new - old)
}

impl LuxFilter {
    /// A reading of `lux` taken at `at`. Readings that are not numbers, negative or
    /// impossibly bright are ignored.
    pub(crate) fn on_lux(&mut self, lux: f32, at: Instant) {
        if !lux.is_finite() || !(0.0..=MAX_LUX).contains(&lux) {
            return;
        }
        let x = (lux as f64).ln_1p();
        self.state = Some(match self.state {
            None => (x, x, at),
            Some((level, held, since)) => {
                let level = blend(level, held, at.saturating_duration_since(since).as_secs_f64());
                (level, x, at.max(since))
            }
        });
    }

    /// The filtered light level at `now`, lux; None before the first reading.
    pub(crate) fn lux(&self, now: Instant) -> Option<f32> {
        let (level, held, since) = self.state?;
        Some(blend(level, held, now.saturating_duration_since(since).as_secs_f64()).exp_m1() as f32)
    }
}

struct Shared {
    stop: AtomicBool,
    filter: Mutex<LuxFilter>,
    status: Mutex<String>,
}

/// The ambient light sensor. Reading never blocks for long: the sensor thread only holds the
/// lock to fold in a batch of events.
pub struct LightSensor {
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

impl LightSensor {
    /// Starts reading the light sensor on a thread of its own. Off Android, or on a phone
    /// without one, `ambient_lux` is always None.
    pub fn start() -> LightSensor {
        let shared = Arc::new(Shared {
            stop: AtomicBool::new(false),
            filter: Mutex::new(LuxFilter::default()),
            status: Mutex::new("light sensor: starting".into()),
        });
        #[cfg(target_os = "android")]
        let thread = {
            let s = shared.clone();
            std::thread::Builder::new()
                .name("light".into())
                .spawn(move || ndk::run(&s))
                .map_err(|e| log::error!("cannot start the light sensor thread: {e}"))
                .ok()
        };
        #[cfg(not(target_os = "android"))]
        let thread = {
            *shared.status.lock().unwrap() = "light sensor: not on Android".into();
            None
        };
        LightSensor { shared, thread }
    }

    /// The light falling on the phone's screen side, lux, low-passed; None without a sensor
    /// or before its first reading. Ready to pass to `Camera::lighting`.
    pub fn ambient_lux(&self) -> Option<f32> {
        self.shared.filter.lock().unwrap_or_else(|e| e.into_inner()).lux(Instant::now())
    }

    /// One short line for the screen, e.g. "light sensor: 12 lux" or "no light sensor".
    pub fn status(&self) -> String {
        let s = self.shared.status.lock().map(|s| s.clone()).unwrap_or_default();
        match self.ambient_lux() {
            Some(lux) if s == "light sensor" => format!("light sensor: {lux:.0} lux"),
            _ => s,
        }
    }
}

impl Drop for LightSensor {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

#[cfg(target_os = "android")]
mod ndk {
    use super::Shared;
    use crate::media::{clock_ns, stamp_from_ns};
    use ndk_sys::*;
    use std::ffi::CString;
    use std::ptr::null_mut;
    use std::sync::atomic::Ordering;
    use std::time::Instant;

    /// At most 5 readings a second: the sensor reports on change only, and the filter is
    /// slower than that anyway.
    const PERIOD_US: i32 = 200_000;
    const LOOPER_ID: i32 = 9;

    /// The sensor manager for this app, as `sensors` gets it (the package name is the
    /// process name of an app).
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

    fn set_status(shared: &Shared, s: &str) {
        log::info!("{s}");
        if let Ok(mut st) = shared.status.lock() {
            *st = s.to_string();
        }
    }

    /// The light sensor thread: an ALooper of its own, woken by the event queue's fd, polled
    /// with a timeout so it notices `stop`.
    pub(super) fn run(shared: &Shared) {
        // SAFETY: every pointer comes from the NDK and is used on this thread only; the queue
        // is destroyed before the function returns.
        unsafe {
            let looper = ALooper_prepare(ALOOPER_PREPARE_ALLOW_NON_CALLBACKS as i32);
            let mgr = manager();
            if looper.is_null() || mgr.is_null() {
                set_status(shared, "light sensor: no sensor manager");
                return;
            }
            let sensor = ASensorManager_getDefaultSensor(mgr, ASENSOR_TYPE_LIGHT);
            if sensor.is_null() {
                set_status(shared, "no light sensor (the camera alone measures the light)");
                return;
            }
            let queue = ASensorManager_createEventQueue(mgr, looper, LOOPER_ID, None, null_mut());
            if queue.is_null() {
                set_status(shared, "light sensor: cannot create an event queue");
                return;
            }
            let enabled = ASensorEventQueue_registerSensor(queue, sensor, PERIOD_US, 0) >= 0
                || (ASensorEventQueue_enableSensor(queue, sensor) >= 0
                    && ASensorEventQueue_setEventRate(queue, sensor, PERIOD_US) >= 0);
            if !enabled {
                set_status(shared, "light sensor: cannot be enabled");
                ASensorManager_destroyEventQueue(mgr, queue);
                return;
            }
            // `LightSensor::status` adds the reading to this exact text.
            set_status(shared, "light sensor");
            let mut events: [ASensorEvent; 8] = std::mem::zeroed();
            while !shared.stop.load(Ordering::Relaxed) {
                ALooper_pollOnce(200, null_mut(), null_mut(), null_mut());
                loop {
                    let n = ASensorEventQueue_getEvents(queue, events.as_mut_ptr(), events.len());
                    if n <= 0 {
                        break;
                    }
                    // Sensor timestamps are CLOCK_BOOTTIME nanoseconds.
                    let (now_ns, now) = (clock_ns(libc::CLOCK_BOOTTIME), Instant::now());
                    let mut filter = shared.filter.lock().unwrap_or_else(|e| e.into_inner());
                    for ev in events[..n as usize].iter().filter(|e| e.type_ == ASENSOR_TYPE_LIGHT) {
                        // SAFETY: a light event's union holds its lux in `light`.
                        let lux = ev.__bindgen_anon_1.__bindgen_anon_1.light;
                        filter.on_lux(lux, stamp_from_ns(ev.timestamp, now_ns, now));
                    }
                }
            }
            ASensorEventQueue_disableSensor(queue, sensor);
            ASensorManager_destroyEventQueue(mgr, queue);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    fn s(secs: f64) -> Duration {
        Duration::from_secs_f64(secs)
    }

    #[test]
    fn nothing_before_a_reading_and_nonsense_is_ignored() {
        let mut f = LuxFilter::default();
        let t = Instant::now();
        assert_eq!(f.lux(t), None);
        f.on_lux(f32::NAN, t);
        f.on_lux(-1.0, t);
        f.on_lux(1e9, t);
        assert_eq!(f.lux(t), None);
        f.on_lux(0.0, t);
        assert_eq!(f.lux(t + s(10.0)), Some(0.0));
    }

    #[test]
    fn a_step_is_followed_smoothly_through_the_quiet_spell() {
        let mut f = LuxFilter::default();
        let t = Instant::now();
        f.on_lux(1000.0, t);
        // The sensor says nothing for a minute, then dusk falls to 10 lux in one step.
        let t1 = t + s(60.0);
        f.on_lux(10.0, t1);
        assert!((f.lux(t1).unwrap() - 1000.0).abs() < 1.0, "still the held 1000 lux at the step");
        // Half-way on the log scale after ln(2) time constants, then there.
        let half = f.lux(t1 + s(TAU_S * 2f64.ln())).unwrap();
        assert!((half - (1001f32 * 11.0).sqrt() + 1.0).abs() < 2.0, "{half}");
        assert!((f.lux(t1 + s(30.0)).unwrap() - 10.0).abs() < 0.01);
    }

    #[test]
    fn a_short_flash_barely_moves_it() {
        let mut f = LuxFilter::default();
        let t = Instant::now();
        f.on_lux(2.0, t);
        // A passing car's headlights: 500 lux for a fifth of a second.
        f.on_lux(500.0, t + s(5.0));
        f.on_lux(2.0, t + s(5.2));
        let after = f.lux(t + s(5.2)).unwrap();
        assert!(after < 2.0 * 30.0 && after > 2.0, "{after}");
        assert!(f.lux(t + s(15.0)).unwrap() < 2.1);
    }

    #[test]
    fn readings_out_of_order_do_not_go_back_in_time() {
        let mut f = LuxFilter::default();
        let t = Instant::now() + s(10.0);
        f.on_lux(100.0, t);
        f.on_lux(1.0, t - s(1.0));
        assert!(f.lux(t + s(30.0)).unwrap() < 1.01);
    }

    #[test]
    fn off_android_there_is_no_reading() {
        let l = LightSensor::start();
        assert_eq!(l.ambient_lux(), None);
        assert_eq!(l.status(), "light sensor: not on Android");
    }

    #[test]
    fn limits_and_long_runs() {
        let t = Instant::now();
        let mut f = LuxFilter::default();
        f.on_lux(MAX_LUX, t);
        assert!((f.lux(t).unwrap() - MAX_LUX).abs() / MAX_LUX < 1e-3);
        f.on_lux(MAX_LUX * 1.01, t + s(1.0));
        assert!((f.lux(t + s(100.0)).unwrap() - MAX_LUX).abs() / MAX_LUX < 1e-3, "an impossible reading is ignored");
        f.on_lux(f32::INFINITY, t + s(2.0));
        f.on_lux(-0.0, t + s(3.0));
        // Darkness reached, after a long time no drift and no NaN.
        let late = f.lux(t + s(1e6)).unwrap();
        assert!(late.abs() < 1e-3, "{late}");
        // A reading before every other one only sets the held value.
        let mut f = LuxFilter::default();
        f.on_lux(10.0, t + s(5.0));
        f.on_lux(1000.0, t);
        assert!((f.lux(t + s(5.0)).unwrap() - 10.0).abs() < 1e-3);
        assert!(f.lux(t + s(60.0)).unwrap() > 900.0);
        // Asked about a time before the last reading: the level as it was then.
        assert!(f.lux(t).unwrap().is_finite());
    }

    #[test]
    fn flicker_averages_on_the_log_scale() {
        // Light flickering between 1 and 10 000 lux every 100 ms (a strobe, sun through
        // trees): the level settles near the geometric middle, not the arithmetic one.
        let t = Instant::now();
        let mut f = LuxFilter::default();
        for i in 0..600 {
            f.on_lux(if i % 2 == 0 { 1.0 } else { 10_000.0 }, t + s(i as f64 * 0.1));
        }
        let l = f.lux(t + s(60.0)).unwrap();
        assert!((30.0..300.0).contains(&l), "{l}");
    }
}
