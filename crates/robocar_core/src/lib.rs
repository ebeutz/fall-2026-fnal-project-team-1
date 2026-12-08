//! The robocar as one process, without ROS.
//!
//! On the Raspberry Pi every part was a ROS 2 node. On the phone they are threads of the
//! app, and the topics they used are plain method calls and the types in [`msgs`]. The
//! decisions themselves are still in `robocar_autonomy`; this crate holds what the nodes
//! added around them: the controller ([`teleop`]), the website's drive page ([`remote`]), the safety governor's command mux and
//! freshness checks ([`safety`]), the navigator's state machine with its route files and
//! recording ([`navigator`]), the VESC driver ([`vesc`]), the obstacles the camera
//! gives in place of the lidar ([`obstacles`]), the optional LD06 lidar's points
//! ([`lidar`]), and the headlight's switch
//! ([`headlight`]). [`control::Control`] ties them together without threads, on a clock
//! given by the caller; [`car::Car`] runs it at 20 Hz and adds the VESC link, the voice and music, and the website's view ([`drive`]).
//!
//! Nothing here depends on Android: the app (`robocar_android`) supplies the sensors
//! (camera detections, GPS fixes, the gyroscope, the gamepad) and a byte link to the VESC
//! ([`platform::VescTransport`]), and everything is tested on any machine, including
//! closed-loop drives on simulated time (`tests/drive`).

// `!(x > 0.0)` is written on purpose all through: unlike `x <= 0.0` it is also true for
// NaN, which must never pass as a valid distance, speed or time.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod car;
pub mod config;
pub mod control;
pub mod drive;
pub mod headlight;
pub mod lidar;
pub mod msgs;
pub mod navigator;
pub mod obstacles;
pub mod platform;
pub mod remote;
pub mod safety;
pub mod teleop;
pub mod vesc;

pub use car::{Car, Dirs};
pub use config::Config;
/// The car's level frame from the phone's gravity, for whoever turns the phone's sensors into
/// `msgs::Imu` and `msgs::Magnetic` (re-exported so the app needs no dependency of its own on
/// robocar_autonomy for the host build).
pub use robocar_autonomy::inertial::LevelFrame;
