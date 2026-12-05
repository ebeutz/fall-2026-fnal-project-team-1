//! A small seeded random number generator (xorshift64*), so every run of a scenario with
//! the same seed produces the same noise, and no `rand` crate is needed.

/// xorshift64* (Vigna, "An experimental exploration of Marsaglia's xorshift generators,
/// scrambled", 2016). Period 2^64 - 1; plenty for sensor noise.
#[derive(Debug, Clone)]
pub struct Rng {
    state: u64,
    /// The second value of the last Box-Muller pair.
    spare: Option<f64>,
}

impl Rng {
    pub fn new(seed: u64) -> Rng {
        // The state must not be zero; mix the seed so that small seeds differ widely.
        let mut r = Rng { state: splitmix64(seed) | 1, spare: None };
        for _ in 0..4 {
            r.next_u64();
        }
        r
    }

    /// An independent generator for a named purpose, so that adding a consumer of random
    /// numbers in one place does not change the noise somewhere else.
    pub fn fork(&self, purpose: &str) -> Rng {
        let mut h = self.state;
        for b in purpose.bytes() {
            h = splitmix64(h ^ b as u64);
        }
        Rng::new(h)
    }

    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.state = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    /// Uniform in [0, 1).
    pub fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    /// Uniform in [lo, hi).
    pub fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.uniform()
    }

    /// Uniform integer in [0, n).
    pub fn below(&mut self, n: u64) -> u64 {
        if n == 0 {
            0
        } else {
            self.next_u64() % n
        }
    }

    /// True with probability `p`.
    pub fn chance(&mut self, p: f64) -> bool {
        p > 0.0 && self.uniform() < p
    }

    /// Standard normal (Box-Muller).
    pub fn gauss(&mut self) -> f64 {
        if let Some(v) = self.spare.take() {
            return v;
        }
        let u1 = (1.0 - self.uniform()).max(f64::MIN_POSITIVE);
        let u2 = self.uniform();
        let r = (-2.0 * u1.ln()).sqrt();
        let (s, c) = (std::f64::consts::TAU * u2).sin_cos();
        self.spare = Some(r * s);
        r * c
    }

    /// Normal with the given standard deviation.
    pub fn normal(&mut self, sigma: f64) -> f64 {
        if sigma == 0.0 {
            0.0
        } else {
            sigma * self.gauss()
        }
    }
}

/// SplitMix64 finaliser: a good 64-bit mixer, also used as a stateless hash.
pub fn splitmix64(mut z: u64) -> u64 {
    z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// A stateless hash of two integer coordinates and a seed to [0, 1): procedural textures
/// and per-pixel noise that do not depend on the order pixels are drawn in.
pub fn hash2(x: i64, y: i64, seed: u64) -> f64 {
    let h = splitmix64((x as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ splitmix64((y as u64) ^ seed));
    (h >> 11) as f64 / (1u64 << 53) as f64
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn same_seed_same_sequence() {
        let (mut a, mut b) = (Rng::new(7), Rng::new(7));
        for _ in 0..100 {
            assert_eq!(a.next_u64(), b.next_u64());
        }
        let mut c = Rng::new(8);
        assert_ne!(Rng::new(7).next_u64(), c.next_u64());
    }

    #[test]
    fn forks_are_independent_and_stable() {
        let r = Rng::new(1);
        let (mut a, mut b) = (r.fork("lidar"), r.fork("camera"));
        assert_ne!(a.next_u64(), b.next_u64());
        assert_eq!(r.fork("lidar").next_u64(), r.fork("lidar").next_u64());
    }

    #[test]
    fn uniform_and_gauss_have_the_right_moments() {
        let mut r = Rng::new(42);
        let n = 200_000;
        let (mut su, mut sg, mut sg2) = (0.0, 0.0, 0.0);
        for _ in 0..n {
            let u = r.uniform();
            assert!((0.0..1.0).contains(&u));
            su += u;
            let g = r.gauss();
            sg += g;
            sg2 += g * g;
        }
        let n = n as f64;
        assert!((su / n - 0.5).abs() < 0.005);
        assert!((sg / n).abs() < 0.01);
        assert!((sg2 / n - 1.0).abs() < 0.02);
    }

    #[test]
    fn hash_is_stateless_and_spread() {
        assert_eq!(hash2(3, -4, 9), hash2(3, -4, 9));
        assert_ne!(hash2(3, -4, 9), hash2(4, -4, 9));
        let mean: f64 = (0..10_000).map(|i| hash2(i, i * 7 - 3, 1)).sum::<f64>() / 10_000.0;
        assert!((mean - 0.5).abs() < 0.02, "{mean}");
    }
}
