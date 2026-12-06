//! A small seeded generator (xorshift64*), so every simulated drive is reproducible:
//! `robocar_sim::rng`'s.

pub use robocar_sim::rng::Rng;

#[test]
fn rng_is_deterministic_and_roughly_normal() {
    let mut a = Rng::new(7);
    let mut b = Rng::new(7);
    let (mut sum, mut sq) = (0.0, 0.0);
    let n = 20_000;
    for _ in 0..n {
        let (x, y) = (a.gauss(), b.gauss());
        assert_eq!(x, y);
        sum += x;
        sq += x * x;
    }
    let mean = sum / n as f64;
    let var = sq / n as f64 - mean * mean;
    assert!(mean.abs() < 0.03 && (var - 1.0).abs() < 0.05, "mean {mean}, var {var}");
    assert_ne!(Rng::new(7).next_u64(), Rng::new(8).next_u64());
}
