//! The robocar Android app: a NativeActivity (`android.app.lib_name = robocar_android`)
//! written entirely in Rust, which turns a phone mounted on the car into what the
//! Raspberry Pi 5, the OAK-D Lite, the GNSS receiver and the LD06 lidar were.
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
