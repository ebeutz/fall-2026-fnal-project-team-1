//! The devices' serial protocols, without ROS and without I/O: the VESC's ([`vesc`]) and
//! the LD06 lidar's ([`ld06`]).
//!
//! On the Raspberry Pi this crate also found serial ports and joysticks through sysfs and
//! spoke the GNSS receiver's protocol. On the phone the VESC and the (optional) lidar are
//! USB devices the app opens through Android's UsbManager, and the GNSS receiver and the
//! game controller are Android's.

pub mod ld06;
pub mod vesc;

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
