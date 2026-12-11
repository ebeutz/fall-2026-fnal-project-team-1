//! The robocar Android app: a NativeActivity (`android.app.lib_name = robocar_android`)
//! written entirely in Rust, which runs the car on a phone mounted on it: the phone's
//! camera, GNSS receiver and sensors, and the VESC and the optional LD06 lidar on USB.
//!
//! - [`media`]: the phone's camera (NDK Camera2) and motion sensors (ASensorManager);
//! - [`jni`]: the Android services without an NDK API, called through JNI (permissions,
//!   folders, the VESC on USB, GNSS, text-to-speech, input devices);
//! - [`app`]: `android_main` and the threads that tie the phone to `robocar_core::car::Car`,
//!   `robocar_vision::Detector` and `robocar_audio` (sound and the website), and the
//!   phone's own screen.
//!
//! The parts that are plain logic (USB descriptors, usbfs ioctls, GNSS fix conversion,
//! the gamepad mapping, drawing, the camera math) build and are tested on any machine
//! (`cargo test -p robocar_android`); the rest only builds for Android.

pub mod app;
pub mod jni;
pub mod media;

use std::sync::{Mutex, MutexGuard};

/// Lock `m`, also after a thread panicked while holding it: every lock in the app guards
/// plain state that stays usable, and the car must keep running.
pub(crate) fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|p| p.into_inner())
}
