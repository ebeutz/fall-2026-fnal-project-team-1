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

/// Deterministic pseudo-random bytes for the parsers' fuzz tests (xorshift64*).
#[cfg(test)]
pub(crate) mod fuzz {
    pub struct XorShift(pub u64);

    impl XorShift {
        pub fn next(&mut self) -> u64 {
            let mut x = self.0;
            x ^= x >> 12;
            x ^= x << 25;
            x ^= x >> 27;
            self.0 = x;
            x.wrapping_mul(0x2545_F491_4F6C_DD1D)
        }

        /// A value in `0..n` (`n` > 0).
        pub fn below(&mut self, n: usize) -> usize {
            (self.next() >> 33) as usize % n
        }

        pub fn byte(&mut self) -> u8 {
            (self.next() >> 56) as u8
        }

        /// `len` bytes; with `alphabet`, only bytes from it (so that frames and sentences
        /// that look almost right come up far more often than in uniform noise).
        pub fn bytes(&mut self, len: usize, alphabet: Option<&[u8]>) -> Vec<u8> {
            (0..len)
                .map(|_| match alphabet {
                    Some(a) => a[self.below(a.len())],
                    None => self.byte(),
                })
                .collect()
        }

        /// Cut `data` into chunks of 0..=max bytes, the way a serial read returns them.
        pub fn chunks<'a>(&mut self, mut data: &'a [u8], max: usize) -> Vec<&'a [u8]> {
            let mut out = Vec::new();
            while !data.is_empty() {
                let n = self.below(max + 1).min(data.len());
                out.push(&data[..n]);
                data = &data[n..];
            }
            out
        }
    }
}
