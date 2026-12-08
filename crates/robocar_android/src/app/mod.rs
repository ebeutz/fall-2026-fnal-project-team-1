//! The app: `android_main`, the threads around the car, and the phone's screen.
//!
//! Threads (all started once per process, see [`start`]; an activity that Android
//! re-creates in the same process, e.g. after a configuration change, finds them running):
//! - `android_main` ([`activity`]): lifecycle and input events (gamepad, touches),
//!   permissions; one per activity; it never waits for the car to start;
//! - `screen` ([`render`]): draws the window ~12 times a second ("starting" until the car
//!   has started); one per activity;
//! - `startup`: reads the configuration, opens the sound and text-to-speech, starts the
//!   car and the threads below, then ends;
//! - `detector`: camera frame → `Detector::process` → `Car::on_detections`;
//! - `yaw`: the motion sensors every 20 ms → `Car::on_imu` (accelerometer and gyroscope,
//!   100 Hz), `Car::on_magnetic` (50 Hz), `Car::on_pressure` (10 Hz);
//! - `vesc`: finds the VESC on USB, runs `Car::run_vesc`, reconnects;
//! - `lidar` ([`lidar`]): finds the optional LD06 lidar on USB, hands its scans to
//!   `Car::on_lidar`, reconnects;
//! - `gnss`: LocationManager → `Car::on_fix`, polled at 20 Hz (the receiver gives 1-10
//!   fixes a second); the first fix also sets the earth's field (`set_magnetic_reference`);
//! - `web`: the website (robocar_audio::web) on port 8000;
//! - `status`: permissions and addresses for the screen, once a second;
//! - `sim-vesc`, `sim-sensors` (robocar_sim): the simulated VESC and sensors, idle until
//!   the simulator is turned on;
//! - plus those of the car, the sensors, the camera and the sound.

pub mod assets;
pub mod canvas;
pub mod config;
pub mod estop;
pub mod gamepad;
pub mod lidar;
pub mod lifecycle;
pub mod map;
pub mod net;
pub mod screen;

#[cfg(target_os = "android")]
mod activity;
#[cfg(target_os = "android")]
mod render;
#[cfg(target_os = "android")]
mod start;
#[cfg(target_os = "android")]
mod workers;

/// The entry point android-activity calls on its own thread when the activity is created
/// (again for every new activity in the same process).
#[cfg(target_os = "android")]
#[no_mangle]
fn android_main(app: android_activity::AndroidApp) {
    activity::run(app);
}
