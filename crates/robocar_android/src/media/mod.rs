//! The phone's own camera, motion sensors and light sensor, through the NDK (Camera2 +
//! AImageReader, ASensorManager): no Java.
//!
//! On the Pi the OAK-D Lite gave the detector an upright colour image and stereo depth from a
//! fixed mount whose tilt and field of view were configured. Here the phone can be mounted
//! any way round, so the image is rotated upright from gravity, and the camera's tilt and
//! field of view come from the accelerometer and the camera's own characteristics.
//!
//! The math (colour conversion and rotation, field of view, pitch, yaw rate, orientation)
//! builds and is tested on any machine; the NDK parts only build for Android.

pub mod camera;
pub mod light;
#[cfg(target_os = "android")]
mod ndk_abi;
pub mod orientation;
pub mod sensors;
pub mod yuv;

use std::time::{Duration, Instant};

/// The `Instant` of an Android event timestamp `event_ns`, given the same clock's reading
/// `now_ns` taken together with `now`. Timestamps from the future or more than a second old
/// (a clock mismatch rather than a late event) count as "now".
#[cfg_attr(not(target_os = "android"), allow(dead_code))]
pub(crate) fn stamp_from_ns(event_ns: i64, now_ns: i64, now: Instant) -> Instant {
    let age = now_ns.saturating_sub(event_ns);
    if (0..1_000_000_000).contains(&age) {
        now.checked_sub(Duration::from_nanos(age as u64)).unwrap_or(now)
    } else {
        now
    }
}

/// Reads `clock` (CLOCK_BOOTTIME for sensor events and REALTIME camera timestamps,
/// CLOCK_MONOTONIC for the rest) in nanoseconds.
#[cfg(target_os = "android")]
pub(crate) fn clock_ns(clock: libc::clockid_t) -> i64 {
    let mut ts = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    // SAFETY: clock_gettime only writes the timespec we pass.
    unsafe { libc::clock_gettime(clock, &mut ts) };
    ts.tv_sec * 1_000_000_000 + ts.tv_nsec
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stamps_from_event_clock() {
        let now = Instant::now() + Duration::from_secs(5);
        let s = stamp_from_ns(9_950_000_000, 10_000_000_000, now);
        assert_eq!(now - s, Duration::from_millis(50));
        assert_eq!(stamp_from_ns(10_000_000_001, 10_000_000_000, now), now);
        assert_eq!(stamp_from_ns(1, 10_000_000_000, now), now);
    }
}
