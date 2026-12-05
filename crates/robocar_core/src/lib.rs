//! The robocar as one process, without ROS.
//!
//! On the Raspberry Pi every part was a ROS 2 node. On the phone they are threads of the
//! app, and the topics they used are plain method calls and the types in [`msgs`]. The
//! decisions themselves are still in `robocar_autonomy`; this crate holds what the nodes
//! added around them (the command mux, freshness checks, the navigator's state machine,
//! route files and recording, the VESC link) and wires it all together in [`car::Car`].
//!
//! Nothing here depends on Android: the app (`robocar_android`) supplies the sensors
//! (camera detections, GPS fixes, the gyroscope, the gamepad) and a byte link to the VESC
//! ([`platform::VescTransport`]), and everything is unit-tested on any machine.

pub mod drive;
pub mod msgs;
pub mod platform;
