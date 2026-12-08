//! The simulated car, for the closed-loop tests and for the app's simulator.
//!
//! * [`models`]: the car (actuator lag, steering trim and play, odometry error) and the
//!   phone's sensors as numbers;
//! * [`physics`]: the car moving (a bicycle model with the speed loop's lag and limits);
//! * [`vesc`]: an emulated VESC that reads the real driver's frames through
//!   `robocar_hw::vesc` and answers telemetry (ERPM, current, tachometer);
//! * [`sensors`]: GNSS, gyroscope, accelerometer, magnetometer, barometer and the camera's
//!   detections, generated from the car's true state;
//! * [`ld06`]: the optional LD06 lidar's byte stream, measured in the world;
//! * [`world`]: cones, people, parked cars, posts, and the car's outline.
//!
//! `robocar_core/tests/drive` runs these on simulated time with the car's own control code.

pub mod ld06;
pub mod models;
pub mod physics;
pub mod rng;
pub mod sensors;
pub mod vesc;
pub mod world;

// The app's simulator: the same world in real time, driven through `Car::run_vesc`;
// and a stand-in for the camera's torch, to run the headlight without the phone.
pub mod clock;
pub mod config;
pub mod engine;
pub mod link;
pub mod simulator;
pub mod torch;

pub use config::SimConfig;
pub use simulator::{Hooks, Simulator, WithSimulator};
pub use torch::TorchStandIn;
