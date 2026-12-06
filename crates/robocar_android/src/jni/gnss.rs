//! The phone's GNSS receiver, in place of the external receiver and its NMEA driver.
//!
//! Android delivers positions to a LocationListener, which would be Java code. Instead the
//! app asks LocationManager for updates from the "gps" provider as fast as it gives them
//! (minTime 0: most phones give 1 a second, some up to 10) with a PendingIntent (which
//! keeps the receiver running and nobody receives), and reads `getLastKnownLocation("gps")`
//! twenty times a second: a new fix is one with a new `getElapsedRealtimeNanos`; while no
//! activity exists (the process outlives it) the updates are removed. The "gps"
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

/// A fix counts as current on the screen for this long.
pub const SHOWN_FOR: Duration = Duration::from_secs(3);

/// The status line for the screen.
pub fn status_line(fix: Option<(&Fix, Instant)>, enabled: Option<bool>, now: Instant) -> String {
    match fix {
        Some((f, t)) if now.saturating_duration_since(t) < SHOWN_FOR => {
            let acc = if f.accuracy.is_finite() { format!(" ±{:.1} m", f.accuracy) } else { String::new() };
            let speed = f.velocity.map_or(String::new(), |(e, n)| format!(", {:.1} m/s", e.hypot(n)));
            format!("GPS: {:.6}, {:.6}{acc}{speed}", f.lat, f.lon)
        }
        // Location switched off after a fix: say how to get it back, not only that it went.
        _ if enabled == Some(false) => "GPS: off (turn Location on in the phone's settings)".into(),
        Some(..) => "GPS: fix lost".into(),
        None => "GPS: no fix yet".into(),
    }
}

/// What the app does with `getLastKnownLocation`, polled 20 times a second: a location
/// with a new `elapsed_ns` is a new fix (passed on once, if it is usable), the same one
/// read again is nothing new.
#[derive(Debug, Default)]
pub struct FixTracker {
    last_ns: Option<i64>,
    last: Option<(Fix, Instant)>,
}

impl FixTracker {
    /// The location read at `now` (`now_boot_ns` on CLOCK_BOOTTIME): the fix for the car,
    /// when it is new and usable.
    pub fn on_location(&mut self, loc: &LocationData, now_boot_ns: i64, now: Instant) -> Option<Fix> {
        if self.last_ns == Some(loc.elapsed_ns) {
            return None;
        }
        self.last_ns = Some(loc.elapsed_ns);
        let fix = to_fix(loc, now_boot_ns, now)?;
        self.last = Some((fix, now));
        Some(fix)
    }

    /// The screen's line: '!' in front (yellow) while there is no current fix.
    pub fn status(&self, enabled: Option<bool>, now: Instant) -> String {
        let line = status_line(self.last.as_ref().map(|(f, t)| (f, *t)), enabled, now);
        let fresh = self.last.is_some_and(|(_, t)| now.saturating_duration_since(t) < SHOWN_FOR);
        if fresh {
            line
        } else {
            format!("!{line}")
        }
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
                let pi = updates_intent(env, ctx.as_obj())?;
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

        /// Stop the updates asked for (no activity left: nothing needs the receiver, and a
        /// request made with a PendingIntent outlives the process); asked for again by
        /// the next [`Self::ensure_requested`].
        pub fn remove_updates(&mut self) -> Result<(), String> {
            if !self.requested {
                return Ok(());
            }
            let ctx = app_context()?;
            with_env(|env| {
                // The same PendingIntent (action, package, request code) as requested.
                let pi = updates_intent(env, ctx.as_obj())?;
                env.call_method(self.manager.as_obj(), jni_str!("removeUpdates"), jni_sig!("(Landroid/app/PendingIntent;)V"), &[JValue::Object(&pi)])?;
                Ok(())
            })?;
            log::info!("GNSS: location updates removed (no activity)");
            self.requested = false;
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

    /// The PendingIntent the updates are asked for and removed with. Location fills the
    /// Location into the intent's extras: it must be mutable on Android 12+
    /// (LocationManager rejects an immutable one).
    fn updates_intent<'local>(env: &mut Env<'local>, ctx: &JObject) -> JResult<JObject<'local>> {
        broadcast_intent(env, ctx, "robocar.LOCATION", 2, true)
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

    #[test]
    fn clock_skew_and_extreme_times() {
        let now = Instant::now() + Duration::from_secs(10);
        let base = loc();
        let at = |elapsed_ns: i64, now_ns: i64| to_fix(&LocationData { elapsed_ns, ..base }, now_ns, now);
        // Exactly MAX_AGE old still counts; a nanosecond more does not.
        assert!(at(0, 2_000_000_000).is_some());
        assert!(at(0, 2_000_000_001).is_none());
        // A little ahead (the clocks raced): taken as made now.
        assert_eq!(at(10_500_000_000, 10_000_000_000).unwrap().time, Some(now));
        // Far ahead (a receiver whose clock is off): also "now". The caller only passes a
        // location whose time changed, i.e. a new report, and the last-known cache does
        // not survive a reboot; refusing these would leave such a phone without GPS.
        assert_eq!(at(10_000_000_000 + 60_000_000_000, 10_000_000_000).unwrap().time, Some(now));
        assert_eq!(at(i64::MAX, 10_000_000_000).unwrap().time, Some(now));
        // No time at all (elapsedRealtimeNanos 0 on an incomplete Location) long after boot.
        assert!(at(0, 3_600_000_000_000).is_none());
        // Extremes do not overflow.
        assert!(at(i64::MIN, i64::MAX).is_none());
        assert!(at(i64::MAX, i64::MIN).is_some());
        // An Instant too early to subtract the age from: the fix is "now".
        let early = Instant::now();
        let f = to_fix(&LocationData { elapsed_ns: 0, ..base }, 1_999_999_999, early).unwrap();
        assert!(f.time.unwrap() <= early);
    }

    #[test]
    fn every_field_missing_or_not_a_number() {
        let now = Instant::now();
        let t = 10_000_000_000;
        let bare = LocationData { lat: 41.84, lon: -88.26, elapsed_ns: t, ..LocationData::default() };
        let f = to_fix(&bare, t, now).unwrap();
        assert!(f.accuracy.is_nan() && f.speed_accuracy.is_nan() && f.course_accuracy.is_nan());
        assert_eq!(f.velocity, None);
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, -1.0, 0.0] {
            let f = to_fix(&LocationData { accuracy: Some(bad), speed_accuracy: Some(bad), bearing_accuracy: Some(bad), ..loc() }, t, now).unwrap();
            assert!(f.accuracy.is_nan() && f.speed_accuracy.is_nan() && f.course_accuracy.is_nan(), "{bad}");
            // A speed or bearing that is not a number gives no velocity (the position stays).
            let f = to_fix(&LocationData { speed: Some(bad), ..loc() }, t, now).unwrap();
            assert_eq!(f.velocity, None, "speed {bad}");
            if !bad.is_finite() {
                assert_eq!(to_fix(&LocationData { bearing: Some(bad), ..loc() }, t, now).unwrap().velocity, None, "bearing {bad}");
            }
        }
        for (lat, lon) in [(f64::NAN, 0.5), (0.5, f64::NAN), (f64::INFINITY, 0.5), (0.5, f64::NEG_INFINITY), (-90.000001, 0.5), (0.5, 180.000001), (0.5, -180.1)] {
            assert!(to_fix(&LocationData { lat, lon, ..loc() }, t, now).is_none(), "{lat} {lon}");
        }
        // The edges of the map are positions.
        for (lat, lon) in [(90.0, 0.5), (-90.0, 0.5), (0.5, 180.0), (0.5, -180.0), (0.0, 1e-7)] {
            assert!(to_fix(&LocationData { lat, lon, ..loc() }, t, now).is_some(), "{lat} {lon}");
        }
    }

    #[test]
    fn bearings_all_round() {
        let now = Instant::now();
        let t = 10_000_000_000;
        let v = |b: f32| to_fix(&LocationData { bearing: Some(b), speed: Some(1.0), ..loc() }, t, now).unwrap().velocity.unwrap();
        let close = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).abs() < 1e-6 && (a.1 - b.1).abs() < 1e-6;
        assert!(close(v(0.0), (0.0, 1.0)), "north");
        assert!(close(v(270.0), (-1.0, 0.0)), "west");
        assert!(close(v(360.0), v(0.0)));
        assert!(close(v(-90.0), v(270.0)));
        assert!(close(v(720.0 + 45.0), v(45.0)));
        // A negative speed is not a speed.
        assert_eq!(to_fix(&LocationData { speed: Some(-1.0), ..loc() }, t, now).unwrap().velocity, None);
    }

    #[test]
    fn tracker_passes_each_fix_once() {
        let t0 = Instant::now();
        let ms = |m: u64| t0 + Duration::from_millis(m);
        let mut tr = FixTracker::default();
        assert_eq!(tr.status(None, t0), "!GPS: no fix yet");
        assert_eq!(tr.status(Some(false), t0), "!GPS: off (turn Location on in the phone's settings)");
        // A fix measured 0.3 s before it was read, then read again and again (20 Hz).
        let l = LocationData { elapsed_ns: 100_000_000_000, ..loc() };
        assert!(tr.on_location(&l, 100_300_000_000, ms(0)).is_some());
        for i in 1..20u64 {
            assert!(tr.on_location(&l, 100_300_000_000 + i as i64 * 50_000_000, ms(i * 50)).is_none());
        }
        assert_eq!(tr.status(Some(true), ms(1000)), "GPS: 41.840000, -88.260000 ±3.5 m, 2.0 m/s");
        // The next fix.
        let l2 = LocationData { elapsed_ns: 101_000_000_000, ..loc() };
        assert!(tr.on_location(&l2, 101_300_000_000, ms(1000)).is_some());
        // Then the receiver stops (tunnel, provider off): the last location comes back
        // forever and is not passed on again; the screen says the fix is lost.
        for i in 0..100u64 {
            assert!(tr.on_location(&l2, 101_300_000_000 + i as i64 * 50_000_000, ms(1000 + i * 50)).is_none());
        }
        assert_eq!(tr.status(Some(true), ms(4100)), "!GPS: fix lost");
        // Location switched off: the screen says how to get it back.
        assert_eq!(tr.status(Some(false), ms(4100)), "!GPS: off (turn Location on in the phone's settings)");
        // While a fix is current the line is the fix, whatever the provider says.
        assert!(tr.status(Some(false), ms(1500)).starts_with("GPS: 41.84"));
    }

    #[test]
    fn tracker_with_stale_and_bogus_locations() {
        let now = Instant::now();
        let mut tr = FixTracker::default();
        // Another app's position from an hour ago: not a fix, and not tried again.
        let old = LocationData { elapsed_ns: 1_000_000_000, ..loc() };
        assert!(tr.on_location(&old, 3_601_000_000_000, now).is_none());
        assert!(tr.on_location(&old, 3_601_000_000_000, now).is_none());
        assert_eq!(tr.status(Some(true), now), "!GPS: no fix yet");
        // Null Island, then a real fix.
        let zero = LocationData { lat: 0.0, lon: 0.0, elapsed_ns: 3_600_900_000_000, ..loc() };
        assert!(tr.on_location(&zero, 3_601_000_000_000, now).is_none());
        let good = LocationData { elapsed_ns: 3_600_950_000_000, ..loc() };
        assert!(tr.on_location(&good, 3_601_000_000_000, now).is_some());
        // A position with no accuracy or speed reads without them.
        let mut tr = FixTracker::default();
        let bare = LocationData { lat: 1.5, lon: 2.5, elapsed_ns: 5, ..LocationData::default() };
        assert!(tr.on_location(&bare, 5, now).is_some());
        assert_eq!(tr.status(None, now), "GPS: 1.500000, 2.500000");
    }

    #[test]
    fn field_model_edges() {
        assert!(magnetic_reference(0.0, 90.0, 60_000.0).is_some(), "the magnetic pole");
        assert!(magnetic_reference(0.0, -90.0, 60_000.0).is_some());
        assert!(magnetic_reference(0.0, 90.5, 60_000.0).is_none());
        assert!(magnetic_reference(0.0, 60.0, 10_000.0).is_some());
        assert!(magnetic_reference(0.0, 60.0, 9_999.0).is_none());
        assert!(magnetic_reference(0.0, 60.0, 100_000.0).is_none());
        assert!(magnetic_reference(0.0, f32::NAN, 50_000.0).is_none());
        assert!(magnetic_reference(0.0, 60.0, f32::NAN).is_none());
        assert!(magnetic_reference(f32::INFINITY, 60.0, 50_000.0).is_none());
    }
}
