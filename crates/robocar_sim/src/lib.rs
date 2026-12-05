//! robocar-sim: a hardware-in-the-loop style simulator for the robocar stack.
//!
//! A simulated car drives in a simulated world, and the devices the real car carries are
//! emulated at the level the nodes talk to them: a VESC and an LD06 lidar
//! as serial ports (pseudo-terminals speaking the real wire protocols), and the OAK-D as
//! colour and depth images in which the track's yellow centre line is painted. The repo's
//! real, unmodified node binaries are pointed at these
//! and cannot tell the difference, so what is tested is what is deployed.
//!
//! The device side of each protocol is written from the vendors' own sources (cited at the
//! top of each emulator) and never from the repo's drivers; the tests then connect the two,
//! so a misunderstanding in a driver shows up as a disagreement instead of being mirrored.

pub mod camera;
pub mod geom;
pub mod ld06;
pub mod operator;
pub mod oracle;
pub mod pty;
pub mod rig;
pub mod rng;
#[cfg(feature = "ros")]
pub mod ros;
pub mod scenario;
pub mod sim;
#[cfg(feature = "ros")]
pub mod stack;
pub mod stackconf;
pub mod track;
pub mod truth;
pub mod vehicle;
pub mod vesc;
pub mod world;
