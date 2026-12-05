//! The phone's GNSS receiver, in place of the external receiver and its NMEA driver.
//!
//! Android delivers positions to a LocationListener, which would be Java code. Instead the
//! app asks LocationManager for updates from the "gps" provider every 100 ms with a
//! PendingIntent (which keeps the receiver running and nobody receives), and reads
//! `getLastKnownLocation("gps")` ten times a second: a new fix is one with a new
//! `getElapsedRealtimeNanos`. The receiver's own accuracy estimate replaces the
//! HDOP x UERE estimate of the Pi, and its speed and bearing the NMEA course over ground.

use robocar_core::msgs::Fix;
use std::time::{Duration, Instant};

/// What a `android.location.Location` says.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LocationData {
    pub lat: f64,
    pub lon: f64,
    /// m (68 %), if reported.
    pub accuracy: Option<f32>,
    /// m/s, if reported.
    pub speed: Option<f32>,
    /// Degrees clockwise from true north, if reported.
    pub bearing: Option<f32>,
    /// When the fix was made, on the CLOCK_BOOTTIME clock (SystemClock.elapsedRealtimeNanos).
    pub elapsed_ns: i64,
}

/// A fix older than this is not passed on: `getLastKnownLocation` also returns positions
/// from minutes or hours ago (another app's, or before the receiver had a fix).
pub const MAX_AGE: Duration = Duration::from_secs(2);

/// Convert a location read at `now_boot_ns` (CLOCK_BOOTTIME) / `now` into a fix; None if
/// it is too old or not a position.
pub fn to_fix(loc: &LocationData, now_boot_ns: i64, now: Instant) -> Option<Fix> {
    let age = now_boot_ns.saturating_sub(loc.elapsed_ns);
    if age > MAX_AGE.as_nanos() as i64 {
        return None;
    }
    let position_ok = loc.lat.is_finite() && loc.lon.is_finite() && loc.lat.abs() <= 90.0 && loc.lon.abs() <= 180.0;
    if !position_ok || (loc.lat == 0.0 && loc.lon == 0.0) {
        return None;
    }
    let accuracy = loc.accuracy.filter(|a| a.is_finite() && *a > 0.0).map_or(f64::NAN, f64::from);
    let velocity = match (loc.speed, loc.bearing) {
        (Some(s), Some(b)) if s.is_finite() && b.is_finite() && s > 0.0 => {
            let (s, b) = (f64::from(s), f64::from(b).to_radians());
            // Bearing clockwise from north; ENU: east = s sin b, north = s cos b.
            Some((s * b.sin(), s * b.cos()))
        }
        _ => None,
    };
    Some(Fix { stamp: now, lat: loc.lat, lon: loc.lon, accuracy, velocity })
}

/// The status line for the screen.
pub fn status_line(fix: Option<(&Fix, Instant)>, enabled: Option<bool>, now: Instant) -> String {
    match fix {
        Some((f, t)) if now.saturating_duration_since(t) < Duration::from_secs(3) => {
            let acc = if f.accuracy.is_finite() { format!(" ±{:.1} m", f.accuracy) } else { String::new() };
            let speed = f.velocity.map_or(String::new(), |(e, n)| format!(", {:.1} m/s", e.hypot(n)));
            format!("GPS: {:.6}, {:.6}{acc}{speed}", f.lat, f.lon)
        }
        Some(..) => "GPS: fix lost".into(),
        None if enabled == Some(false) => "GPS: off (turn Location on in the phone's settings)".into(),
        None => "GPS: no fix yet".into(),
    }
}

#[cfg(target_os = "android")]
pub use android::Gnss;

#[cfg(target_os = "android")]
mod android {
    use super::LocationData;
    use crate::jni::{app_context, broadcast_intent, caught, system_service, with_env, JResult};
    use ::jni::objects::JObject;
    use ::jni::refs::Global;
    use ::jni::{jni_sig, jni_str, Env, JValue};

    const PROVIDER: &str = "gps";

    pub struct Gnss {
        manager: Global<JObject<'static>>,
        requested: bool,
    }

    impl Gnss {
        pub fn new() -> Result<Gnss, String> {
            let ctx = app_context()?;
            with_env(|env| {
                let lm = system_service(env, ctx.as_obj(), "location")?;
                if lm.is_null() {
                    return Err(crate::jni::fail("no location service"));
                }
                Ok(Gnss { manager: env.new_global_ref(&lm)?, requested: false })
            })
        }

        /// Ask for updates once (again after a failure, e.g. before the permission was
        /// granted: requestLocationUpdates throws SecurityException then).
        pub fn ensure_requested(&mut self) -> Result<(), String> {
            if self.requested {
                return Ok(());
            }
            let ctx = app_context()?;
            with_env(|env| {
                // Location fills the Location into the intent's extras: the PendingIntent
                // must be mutable on Android 12+ (LocationManager rejects an immutable one).
                let pi = broadcast_intent(env, ctx.as_obj(), "robocar.LOCATION", 2, true)?;
                let provider = env.new_string(PROVIDER)?;
                env.call_method(
                    self.manager.as_obj(),
                    jni_str!("requestLocationUpdates"),
                    jni_sig!("(Ljava/lang/String;JFLandroid/app/PendingIntent;)V"),
                    &[JValue::Object(&provider), JValue::Long(100), JValue::Float(0.0), JValue::Object(&pi)],
                )?;
                Ok(())
            })?;
            log::info!("GNSS: location updates requested");
            self.requested = true;
            Ok(())
        }

        /// Whether the GPS provider is switched on (Location in the quick settings).
        pub fn enabled(&self) -> Option<bool> {
            with_env(|env| {
                let provider = env.new_string(PROVIDER)?;
                let r = env.call_method(
                    self.manager.as_obj(),
                    jni_str!("isProviderEnabled"),
                    jni_sig!("(Ljava/lang/String;)Z"),
                    &[JValue::Object(&provider)],
                );
                Ok(caught(env, r).ok().and_then(|v| v.z().ok()))
            })
            .ok()
            .flatten()
        }

        /// The receiver's latest location, if any.
        pub fn last(&self) -> Result<Option<LocationData>, String> {
            with_env(|env| {
                let provider = env.new_string(PROVIDER)?;
                let loc = env
                    .call_method(
                        self.manager.as_obj(),
                        jni_str!("getLastKnownLocation"),
                        jni_sig!("(Ljava/lang/String;)Landroid/location/Location;"),
                        &[JValue::Object(&provider)],
                    )?
                    .l()?;
                if loc.is_null() {
                    return Ok(None);
                }
                read_location(env, &loc).map(Some)
            })
        }
    }

    fn read_location(env: &mut Env, loc: &JObject) -> JResult<LocationData> {
        let d = |env: &mut Env, name: &'static ::jni::strings::JNIStr| -> JResult<f64> { env.call_method(loc, name, jni_sig!("()D"), &[])?.d() };
        let f = |env: &mut Env, name: &'static ::jni::strings::JNIStr| -> JResult<f32> { env.call_method(loc, name, jni_sig!("()F"), &[])?.f() };
        let z = |env: &mut Env, name: &'static ::jni::strings::JNIStr| -> JResult<bool> { env.call_method(loc, name, jni_sig!("()Z"), &[])?.z() };
        let lat = d(env, jni_str!("getLatitude"))?;
        let lon = d(env, jni_str!("getLongitude"))?;
        let accuracy = if z(env, jni_str!("hasAccuracy"))? { Some(f(env, jni_str!("getAccuracy"))?) } else { None };
        let speed = if z(env, jni_str!("hasSpeed"))? { Some(f(env, jni_str!("getSpeed"))?) } else { None };
        let bearing = if z(env, jni_str!("hasBearing"))? { Some(f(env, jni_str!("getBearing"))?) } else { None };
        let elapsed_ns = env.call_method(loc, jni_str!("getElapsedRealtimeNanos"), jni_sig!("()J"), &[])?.j()?;
        Ok(LocationData { lat, lon, accuracy, speed, bearing, elapsed_ns })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn loc() -> LocationData {
        LocationData { lat: 41.84, lon: -88.26, accuracy: Some(3.5), speed: Some(2.0), bearing: Some(90.0), elapsed_ns: 10_000_000_000 }
    }

    #[test]
    fn converts_a_fresh_fix() {
        let now = Instant::now();
        let f = to_fix(&loc(), 10_100_000_000, now).unwrap();
        assert_eq!((f.lat, f.lon, f.accuracy, f.stamp), (41.84, -88.26, 3.5, now));
        // Bearing 90°: due east.
        let (e, n) = f.velocity.unwrap();
        assert!((e - 2.0).abs() < 1e-9 && n.abs() < 1e-9, "{e} {n}");
        let f = to_fix(&LocationData { bearing: Some(180.0), ..loc() }, 10_000_000_000, now).unwrap();
        let (e, n) = f.velocity.unwrap();
        assert!(e.abs() < 1e-9 && (n + 2.0).abs() < 1e-9);
    }

    #[test]
    fn velocity_needs_speed_and_bearing() {
        let now = Instant::now();
        for l in [LocationData { speed: None, ..loc() }, LocationData { bearing: None, ..loc() }, LocationData { speed: Some(0.0), ..loc() }] {
            assert_eq!(to_fix(&l, 10_000_000_000, now).unwrap().velocity, None);
        }
        let f = to_fix(&LocationData { accuracy: None, ..loc() }, 10_000_000_000, now).unwrap();
        assert!(f.accuracy.is_nan());
    }

    #[test]
    fn old_or_bogus_fixes_are_dropped() {
        let now = Instant::now();
        assert!(to_fix(&loc(), 12_500_000_000, now).is_none(), "2.5 s old");
        assert!(to_fix(&LocationData { lat: f64::NAN, ..loc() }, 10_000_000_000, now).is_none());
        assert!(to_fix(&LocationData { lat: 0.0, lon: 0.0, ..loc() }, 10_000_000_000, now).is_none());
        assert!(to_fix(&LocationData { lat: 91.0, ..loc() }, 10_000_000_000, now).is_none());
    }

    #[test]
    fn status_lines() {
        let now = Instant::now();
        let f = to_fix(&loc(), 10_000_000_000, now).unwrap();
        assert_eq!(status_line(Some((&f, now)), Some(true), now), "GPS: 41.840000, -88.260000 ±3.5 m, 2.0 m/s");
        assert_eq!(status_line(Some((&f, now)), None, now + Duration::from_secs(5)), "GPS: fix lost");
        assert_eq!(status_line(None, Some(false), now), "GPS: off (turn Location on in the phone's settings)");
        assert_eq!(status_line(None, None, now), "GPS: no fix yet");
    }
}
