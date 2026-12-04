//! Robocar hardware support that does not depend on ROS.
//!
//! * [`config`]: the robocar configuration file (`/etc/robocar/robocar.toml`) and the
//!   built-in device identification rules for the hardware in `HARDWARE.md`.
//! * [`discovery`]: finds serial ports, joysticks and USB devices through sysfs, so a
//!   device is found by what it is (USB VID:PID, serial number, interface) rather than by a
//!   `ttyUSBn` number that changes when devices are replugged.
//! * [`serial`]: opens serial ports in raw mode.
//! * Device protocols: [`vesc`], [`ld06`], [`nmea`], [`joystick`].

pub mod config;
pub mod discovery;
pub mod joystick;
pub mod ld06;
pub mod nmea;
pub mod serial;
pub mod vesc;

pub use config::{DeviceKind, DeviceRule, RobocarConfig};
pub use discovery::{Resolution, SysRoots};
