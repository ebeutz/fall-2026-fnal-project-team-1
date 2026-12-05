//! The phone's GNSS receiver, in place of the external receiver and its NMEA driver.
//!
//! Android delivers positions to a LocationListener, which would be Java code. Instead the
//! app asks LocationManager for updates from the "gps" provider as fast as it gives them
//! (minTime 0: most phones give 1 a second, some up to 10) with a PendingIntent (which
//! keeps the receiver running and nobody receives), and reads `getLastKnownLocation("gps")`
//! twenty times a second: a new fix is one with a new `getElapsedRealtimeNanos`. The "gps"
//! provider rather than "fused": fused mixes in Wi-Fi and cell positions (tens of metres)
//! and smooths, which hides from the estimator how good each fix really is.
//!
//! What a fix carries: the receiver's own accuracy estimate (in place of the Pi's HDOP x
//! UERE), its speed and bearing (the NMEA course over ground) with their accuracies
//! (Android 8+, so every phone the app runs on), and when it was measured: a fix is
//! 0.3-1 s old when the app reads it, and the estimator puts it where the car was then.

use robocar_core::msgs::{Fix, MagneticReference};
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
    /// Accuracy (68 %) of `speed`, m/s, if reported.
    pub speed_accuracy: Option<f32>,
    /// Accuracy (68 %) of `bearing`, degrees, if reported.
    pub bearing_accuracy: Option<f32>,
    /// When the fix was made, on the CLOCK_BOOTTIME clock (SystemClock.elapsedRealtimeNanos).
    pub elapsed_ns: i64,
}

/// A fix older than this is not passed on: `getLastKnownLocation` also returns positions
/// from minutes or hours ago (another app's, or before the receiver had a fix). Within it
/// the fix's own time says where the car was (the estimator keeps 3 s of history).
pub const MAX_AGE: Duration = Duration::from_secs(2);

/// Convert a location read at `now_boot_ns` (CLOCK_BOOTTIME) / `now` into a fix; None if
/// it is too old or not a position. The fix's `time` is `now` less its age.
pub fn to_fix(loc: &LocationData, now_boot_ns: i64, now: Instant) -> Option<Fix> {
    let age = now_boot_ns.saturating_sub(loc.elapsed_ns);
    if age > MAX_AGE.as_nanos() as i64 {
        return None;
    }
    // A fix "from the future" (the two readings of the clock raced) is taken as new.
    let age = Duration::from_nanos(age.max(0) as u64);
    let position_ok = loc.lat.is_finite() && loc.lon.is_finite() && loc.lat.abs() <= 90.0 && loc.lon.abs() <= 180.0;
    if !position_ok || (loc.lat == 0.0 && loc.lon == 0.0) {
        return None;
    }
    let positive = |v: Option<f32>| v.filter(|a| a.is_finite() && *a > 0.0).map_or(f64::NAN, f64::from);
    let accuracy = positive(loc.accuracy);
    let velocity = match (loc.speed, loc.bearing) {
        (Some(s), Some(b)) if s.is_finite() && b.is_finite() && s > 0.0 => {
            let (s, b) = (f64::from(s), f64::from(b).to_radians());
            // Bearing clockwise from north; ENU: east = s sin b, north = s cos b.
            Some((s * b.sin(), s * b.cos()))
        }
        _ => None,
    };
    Some(Fix {
        accuracy,
        velocity,
        time: Some(now.checked_sub(age).unwrap_or(now)),
        speed_accuracy: positive(loc.speed_accuracy),
        course_accuracy: positive(loc.bearing_accuracy).to_radians(),
        ..Fix::new(now, loc.lat, loc.lon)
    })
}

/// The earth's field from Android's GeomagneticField (degrees, degrees, nT) as the car
/// wants it; None if it is not a field (no model for that date).
pub fn magnetic_reference(declination_deg: f32, inclination_deg: f32, strength_nt: f32) -> Option<MagneticReference> {
    let r = MagneticReference {
        declination: f64::from(declination_deg).to_radians(),
        inclination: f64::from(inclination_deg).to_radians(),
        strength: f64::from(strength_nt) / 1000.0,
    };
    let ok = r.declination.is_finite() && r.inclination.abs() <= std::f64::consts::FRAC_PI_2 && (10.0..100.0).contains(&r.strength);
    ok.then_some(r)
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
pub use android::{geomagnetic_field, Gnss};

#[cfg(target_os = "android")]
mod android {
    use super::{magnetic_reference, LocationData};
    use robocar_core::msgs::MagneticReference;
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
                    // minTime 0: every fix the receiver makes.
                    &[JValue::Object(&provider), JValue::Long(0), JValue::Float(0.0), JValue::Object(&pi)],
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
        // API 26, below the app's minSdk 28.
        let speed_accuracy = if z(env, jni_str!("hasSpeedAccuracy"))? { Some(f(env, jni_str!("getSpeedAccuracyMetersPerSecond"))?) } else { None };
        let bearing_accuracy = if z(env, jni_str!("hasBearingAccuracy"))? { Some(f(env, jni_str!("getBearingAccuracyDegrees"))?) } else { None };
        let elapsed_ns = env.call_method(loc, jni_str!("getElapsedRealtimeNanos"), jni_sig!("()J"), &[])?.j()?;
        Ok(LocationData { lat, lon, accuracy, speed, bearing, speed_accuracy, bearing_accuracy, elapsed_ns })
    }

    /// The World Magnetic Model's field at a place and time (android.hardware.GeomagneticField,
    /// which ships with Android and is updated with it): the declination that turns the
    /// compass's magnetic north into true north, and the field's dip and strength, against
    /// which the compass tells a disturbed field from the earth's. The altitude is taken as
    /// sea level: a few hundred metres change the field by far less than the compass can tell.
    pub fn geomagnetic_field(lat: f64, lon: f64, unix_ms: i64) -> Result<Option<MagneticReference>, String> {
        with_env(|env| {
            let field = env.new_object(
                jni_str!("android/hardware/GeomagneticField"),
                jni_sig!("(FFFJ)V"),
                &[JValue::Float(lat as f32), JValue::Float(lon as f32), JValue::Float(0.0), JValue::Long(unix_ms)],
            )?;
            let f = |env: &mut Env, name: &'static ::jni::strings::JNIStr| -> JResult<f32> { env.call_method(&field, name, jni_sig!("()F"), &[])?.f() };
            let declination = f(env, jni_str!("getDeclination"))?;
            let inclination = f(env, jni_str!("getInclination"))?;
            let strength = f(env, jni_str!("getFieldStrength"))?;
            Ok(magnetic_reference(declination, inclination, strength))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn loc() -> LocationData {
        LocationData {
            lat: 41.84,
            lon: -88.26,
            accuracy: Some(3.5),
            speed: Some(2.0),
            bearing: Some(90.0),
            speed_accuracy: Some(0.3),
            bearing_accuracy: Some(10.0),
            elapsed_ns: 10_000_000_000,
        }
    }

    #[test]
    fn converts_a_fresh_fix() {
        let now = Instant::now();
        let f = to_fix(&loc(), 10_100_000_000, now).unwrap();
        assert_eq!((f.lat, f.lon, f.accuracy, f.stamp), (41.84, -88.26, 3.5, now));
        // Measured 0.1 s before it was read.
        assert_eq!(f.time, Some(now - Duration::from_millis(100)));
        assert!((f.speed_accuracy - 0.3).abs() < 1e-6);
        assert!((f.course_accuracy - 10f64.to_radians()).abs() < 1e-6);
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
        let f = to_fix(&LocationData { accuracy: None, speed_accuracy: None, bearing_accuracy: Some(0.0), ..loc() }, 10_000_000_000, now).unwrap();
        assert!(f.accuracy.is_nan() && f.speed_accuracy.is_nan() && f.course_accuracy.is_nan());
        // The clocks raced: a fix 1 ms "in the future" is taken as made now.
        assert_eq!(to_fix(&loc(), 9_999_000_000, now).unwrap().time, Some(now));
    }

    #[test]
    fn the_earths_field() {
        // Batavia, Illinois, 2026: about 3.5° W, dip 69°, 54 µT.
        let r = magnetic_reference(-3.5, 69.0, 54_000.0).unwrap();
        assert!((r.declination + 3.5f64.to_radians()).abs() < 1e-6);
        assert!((r.inclination - 69f64.to_radians()).abs() < 1e-6);
        assert!((r.strength - 54.0).abs() < 1e-3);
        assert!(magnetic_reference(f32::NAN, 69.0, 54_000.0).is_none());
        assert!(magnetic_reference(0.0, 0.0, 0.0).is_none(), "no field: no model for the date");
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
