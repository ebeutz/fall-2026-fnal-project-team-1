//! What the car learns about itself and its surroundings, over seeded random cases
//! (TEST-NAV): the tilt compensation against phone orientations built here, the compass's
//! hard iron and declination against an earth field built in east-north-up, the steering
//! loop's trim and gain against a car with a known servo, the slope against a known hill,
//! and the watches (light, leaving the route) against plain models of what they promise.
//!
//! ```text
//! cargo test -p robocar_autonomy --test learning -- --nocapture
//! ```

use robocar_autonomy::compass::{Compass, CompassParams, Quality, Reference};
use robocar_autonomy::grade::Grade;
use robocar_autonomy::inertial::LevelFrame;
use robocar_autonomy::lighting::{self, Light, LightWatch, DWELL};
use robocar_autonomy::steering::{SteerInput, SteeringLoop, SteeringParams};
use robocar_autonomy::watch::{Leaving, LEAVING_TIME};
use robocar_autonomy::wrap_pi;
use std::f64::consts::{PI, TAU};

/// xorshift64*: the same few lines as in `properties.rs`, so every case is reproducible
/// from its seed.
struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Rng {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    fn next(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    fn uniform(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
    fn range(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.uniform()
    }
    fn gauss(&mut self) -> f64 {
        let (u, v) = (self.uniform().max(1e-300), self.uniform());
        (-2.0 * u.ln()).sqrt() * (TAU * v).cos()
    }
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn unit(a: [f64; 3]) -> [f64; 3] {
    let n = dot(a, a).sqrt();
    [a[0] / n, a[1] / n, a[2] / n]
}

// ------------------------------------------------------------------------------------
// Tilt compensation.

/// A phone in the car, built as a mechanic would mount it: the camera looking `pitch`
/// below the horizon and `yaw` left of the car's axis, the phone turned `roll` about the
/// camera's axis (0: portrait, upright). Its device axes (Android's: x right of the
/// screen, y up it, z out of it, the camera along -z) in the car's frame (forward, left,
/// up).
struct Phone {
    x: [f64; 3],
    y: [f64; 3],
    z: [f64; 3],
}

impl Phone {
    fn new(pitch: f64, yaw: f64, roll: f64) -> Phone {
        let cam = [pitch.cos() * yaw.cos(), pitch.cos() * yaw.sin(), -pitch.sin()];
        let z = [-cam[0], -cam[1], -cam[2]];
        let up = [0.0, 0.0, 1.0];
        let a = dot(up, cam);
        let y0 = unit([up[0] - a * cam[0], up[1] - a * cam[1], up[2] - a * cam[2]]);
        let x0 = cross(y0, z);
        let (c, s) = (roll.cos(), roll.sin());
        let x = [x0[0] * c + y0[0] * s, x0[1] * c + y0[1] * s, x0[2] * c + y0[2] * s];
        let y = [-x0[0] * s + y0[0] * c, -x0[1] * s + y0[1] * c, -x0[2] * s + y0[2] * c];
        Phone { x, y, z }
    }
    /// A vector of the car's frame as the phone's sensors report it.
    fn device(&self, v: [f64; 3]) -> [f64; 3] {
        [dot(v, self.x), dot(v, self.y), dot(v, self.z)]
    }
}

/// Situation: the phone mounted at any angle (camera up to 75° below or above the horizon,
/// up to 80° aside, turned any way about the camera's axis, upside down included).
/// Expected: gravity alone (and the mount's yaw) brings every vector back to the car's
/// level frame, to rounding.
#[test]
fn the_level_frame_undoes_any_mount() {
    let mut rng = Rng::new(1);
    let mut worst = 0f64;
    for _ in 0..20_000 {
        let (pitch, yaw, roll) = (rng.range(-1.3, 1.3), rng.range(-1.4, 1.4), rng.range(-PI, PI));
        let phone = Phone::new(pitch, yaw, roll);
        let g = 9.81 * rng.range(0.5, 1.5);
        let frame = LevelFrame::new(phone.device([0.0, 0.0, g]), yaw).expect("not looking straight up or down");
        for _ in 0..4 {
            let v = [rng.range(-50.0, 50.0), rng.range(-50.0, 50.0), rng.range(-50.0, 50.0)];
            let back = frame.to_level(phone.device(v));
            for k in 0..3 {
                worst = worst.max((back[k] - v[k]).abs());
            }
        }
        // The camera's pitch below the horizon, too.
        assert!((frame.camera_pitch() - pitch).abs() < 1e-9, "pitch {pitch}: {}", frame.camera_pitch());
    }
    eprintln!("level frame: worst error {worst:.1e} µT over 80 000 vectors");
    assert!(worst < 1e-9, "{worst}");
    // Looking straight down or up: no frame (forward is not defined), not a wrong one.
    for pitch in [PI / 2.0, -PI / 2.0] {
        let phone = Phone::new(pitch, 0.0, 0.3);
        assert!(LevelFrame::new(phone.device([0.0, 0.0, 9.81]), 0.0).is_none());
    }
    for g in [[0.0; 3], [f64::NAN, 0.0, 9.8], [f64::INFINITY, 0.0, 0.0]] {
        assert!(LevelFrame::new(g, 0.0).is_none(), "{g:?}");
    }
}

// ------------------------------------------------------------------------------------
// The compass.

/// The earth's field at a car heading `yaw` (counter-clockwise from east) in its level
/// frame, built in east-north-up from the declination (east of true north) and the dip:
/// independent of `compass::field_for`.
fn earth_field(r: &Reference, yaw: f64) -> [f64; 3] {
    let h = r.strength * r.inclination.cos();
    let enu = [h * r.declination.sin(), h * r.declination.cos(), -r.strength * r.inclination.sin()];
    let forward = [yaw.cos(), yaw.sin(), 0.0];
    let left = [-yaw.sin(), yaw.cos(), 0.0];
    [dot(enu, forward), dot(enu, left), enu[2]]
}

/// One car, phone and place.
struct Magnetic {
    r: Reference,
    phone: Phone,
    frame: LevelFrame,
    /// The phone's and the car's own field (hard iron), in the phone's frame, µT.
    iron: [f64; 3],
    rng: Rng,
}

impl Magnetic {
    fn new(seed: u64) -> Magnetic {
        let mut rng = Rng::new(seed);
        let r = Reference { declination: rng.range(-0.5, 0.5), inclination: rng.range(-1.1, 1.1), strength: rng.range(30.0, 65.0) };
        let (pitch, yaw, roll) = (rng.range(-0.6, 0.6), rng.range(-0.5, 0.5), rng.range(-PI, PI));
        let phone = Phone::new(pitch, yaw, roll);
        let frame = LevelFrame::new(phone.device([0.0, 0.0, 9.81]), yaw).unwrap();
        let h = r.strength * r.inclination.cos();
        let iron = [rng.range(-h, h), rng.range(-h, h), rng.range(-30.0, 30.0)];
        Magnetic { r, phone, frame, iron, rng }
    }
    /// The magnetometer's reading at heading `yaw`, with `extra` µT more in the car's frame,
    /// and 0.5 µT of noise; taken to the level frame by gravity, as the app does.
    fn reading(&mut self, yaw: f64, extra: [f64; 3]) -> [f64; 3] {
        let e = earth_field(&self.r, yaw);
        let d = self.phone.device([e[0] + extra[0], e[1] + extra[1], e[2] + extra[2]]);
        let raw = [d[0] + self.iron[0] + 0.5 * self.rng.gauss(), d[1] + self.iron[1] + 0.5 * self.rng.gauss(), d[2] + self.iron[2] + 0.5 * self.rng.gauss()];
        self.frame.to_level(raw)
    }
    /// The hard iron in the level frame.
    fn iron_level(&self) -> [f64; 3] {
        self.frame.to_level(self.iron)
    }
}

/// Turn the car at `rate` rad/s for `secs` from heading `yaw`, magnetometer at 50 Hz, the
/// gyroscope (with 0.004 rad/s of bias left) at 100 Hz; every heading the compass gives
/// with the true heading at the middle of its averaging window.
fn turn(c: &mut Compass, m: &mut Magnetic, t0: f64, yaw0: f64, rate: f64, secs: f64, current: f64) -> (f64, f64, Vec<(f64, f64, f64)>) {
    let (mut t, mut yaw) = (t0, yaw0);
    let mut out = Vec::new();
    let mut k = 0u64;
    while t < t0 + secs {
        c.on_gyro(t, rate + 0.004 + 0.01 * m.rng.gauss());
        if k % 2 == 0 {
            let f = m.reading(yaw, [0.0; 3]);
            if let Some((h, var)) = c.on_field(t, f, current, 0.0) {
                out.push((h, var, yaw - rate * 0.1));
            }
        }
        t += 0.01;
        yaw += rate * 0.01;
        k += 1;
    }
    (t, yaw, out)
}

/// Situation: any place on earth (declination ±29°, dip ±63°, 30-65 µT), the phone at any
/// angle in its mount, its own hard iron up to the earth's horizontal field, a gyroscope
/// with bias and noise; the car turns one and a half circles, then on slowly.
/// Expected: the hard iron is learnt to within 1.5 µT (once: `take_learned`), and every
/// heading given after is the true one (true north, not magnetic) within 3°, all round.
#[test]
fn the_hard_iron_and_the_declination_whatever_the_place_and_the_mount() {
    let mut worst_iron = 0f64;
    let mut worst_heading = 0f64;
    let mut headings = 0;
    for seed in 1..=60 {
        let mut m = Magnetic::new(seed);
        let mut c = Compass::new(CompassParams::default());
        c.set_reference(m.r);
        let yaw0 = m.rng.range(-PI, PI);
        let (t, yaw, _) = turn(&mut c, &mut m, 0.0, yaw0, 0.5, 1.5 * TAU / 0.5, 0.5);
        // Nothing is given before the calibration.
        let o = c.take_learned().unwrap_or_else(|| panic!("seed {seed}: not learnt ({:?})", c.quality()));
        assert!(c.take_learned().is_none(), "handed out once");
        let truth = m.iron_level();
        let err = (0..3).map(|k| (o[k] - truth[k]).abs()).fold(0.0, f64::max);
        worst_iron = worst_iron.max(err);
        assert!(err < 1.5, "seed {seed}: hard iron {o:?}, truly {truth:?}");
        // Slowly round again: the true heading.
        let (_, _, after) = turn(&mut c, &mut m, t, yaw, 0.1, TAU / 0.1, 0.5);
        assert!(after.len() > 250, "seed {seed}: {} headings ({:?})", after.len(), c.quality());
        for (h, var, truth) in after {
            let e = wrap_pi(h - truth).abs();
            worst_heading = worst_heading.max(e);
            assert!(e < 3f64.to_radians(), "seed {seed}: heading {:.1}°, truly {:.1}°", h.to_degrees(), truth.to_degrees());
            assert!(var.sqrt() < 5f64.to_radians());
            headings += 1;
        }
    }
    eprintln!("compass: hard iron within {worst_iron:.2} µT, {headings} headings within {:.2}°", worst_heading.to_degrees());
}

/// Situation: the car circles where the field is not the earth's (indoors, by steel: 60 %
/// of the model's strength), or with the motor drawing current, or with readings that are
/// not numbers, or before the first GPS fix.
/// Expected: nothing is learnt from the first three (no heading either); the readings of
/// the fourth are kept and learnt from once the reference comes.
#[test]
fn no_calibration_from_a_disturbed_field() {
    for seed in 1..=20 {
        // Weakened field: every reading scaled down (a steel shed).
        let mut m = Magnetic::new(seed);
        m.r.strength *= 0.6;
        let reference = Reference { strength: m.r.strength / 0.6, ..m.r };
        let mut c = Compass::new(CompassParams::default());
        c.set_reference(reference);
        let (_, _, out) = turn(&mut c, &mut m, 0.0, 0.0, 0.5, 3.0 * TAU / 0.5, 0.5);
        assert!(c.offset().is_none() && out.is_empty(), "seed {seed}: learnt {:?} in a 60 % field", c.offset());

        // The motor drawing 5 A all the while.
        let mut m = Magnetic::new(seed);
        let mut c = Compass::new(CompassParams::default());
        c.set_reference(m.r);
        let (_, _, out) = turn(&mut c, &mut m, 0.0, 0.0, 0.5, 3.0 * TAU / 0.5, 5.0);
        assert!(c.offset().is_none() && out.is_empty() && c.progress() == 0.0, "seed {seed}: learnt with the motor on");

        // Readings that are not numbers, among good ones.
        let mut m = Magnetic::new(seed);
        let mut c = Compass::new(CompassParams::default());
        c.set_reference(m.r);
        for k in 0..2000 {
            let t = k as f64 * 0.02;
            c.on_gyro(t, 0.5);
            let bad = [[f64::NAN, 1.0, 1.0], [f64::INFINITY, 0.0, 0.0], [0.0, f64::NEG_INFINITY, f64::NAN]][k % 3];
            assert!(c.on_field(t, bad, 0.0, 0.0).is_none());
        }
        assert!(c.offset().is_none() && c.progress() == 0.0);
        let (_, _, _) = turn(&mut c, &mut m, 40.0, 0.0, 0.5, 1.5 * TAU / 0.5, 0.5);
        assert!(c.offset().is_some(), "seed {seed}: the good readings still count");

        // Before the reference: kept, and learnt from at its arrival.
        let mut m = Magnetic::new(seed);
        let mut c = Compass::new(CompassParams::default());
        let (t, yaw, out) = turn(&mut c, &mut m, 0.0, 0.0, 0.5, 1.2 * TAU / 0.5, 0.5);
        assert!(c.offset().is_none() && out.is_empty() && *c.quality() == Quality::NoReference);
        c.set_reference(m.r);
        turn(&mut c, &mut m, t, yaw, 0.5, 0.5, 0.5);
        let truth = m.iron_level();
        let o = c.offset().unwrap_or_else(|| panic!("seed {seed}: the readings from before the fix were dropped"));
        assert!((0..3).all(|k| (o[k] - truth[k]).abs() < 1.5), "seed {seed}: {o:?} vs {truth:?}");
    }
}

/// Situation: a calibrated compass next to steel (30 µT more, fixed to the world: a
/// parked car, rebar), or a car-fixed jump the gyroscope does not see.
/// Expected: no heading from the steel's field; the jump's headings are refused until it
/// has lasted two seconds (the gyroscope check), and the learnt offset is not touched.
#[test]
fn a_calibrated_compass_refuses_what_it_cannot_trust() {
    for seed in 1..=20 {
        let mut m = Magnetic::new(seed);
        let mut c = Compass::new(CompassParams::default());
        c.set_reference(m.r);
        let (t, yaw, _) = turn(&mut c, &mut m, 0.0, 0.0, 0.5, 1.5 * TAU / 0.5, 0.5);
        let learnt = c.take_learned().unwrap();
        // Steel: a field of 30 µT pointing (in the world) north-east and down.
        let mut t = t;
        let mut y = yaw;
        let mut given = 0;
        for k in 0..500 {
            let steel = [30.0 * (PI / 4.0 - y).cos(), 30.0 * (PI / 4.0 - y).sin(), -10.0];
            c.on_gyro(t, 0.05);
            if c.on_field(t, m.reading(y, steel), 0.5, 0.0).is_some() {
                given += 1;
            }
            let _ = k;
            t += 0.02;
            y += 0.05 * 0.02;
        }
        assert_eq!(given, 0, "seed {seed}: headings from beside the steel");
        assert!(matches!(c.quality(), Quality::Disturbed(_)), "{:?}", c.quality());
        // A jump by 30° of what the compass reads, not seen by the gyroscope: the heading
        // is held off for about two seconds.
        let mut first_after = None;
        let rot = 30f64.to_radians();
        for k in 0..300 {
            c.on_gyro(t, 0.0);
            let f = m.reading(y, [0.0; 3]);
            let mut level = f;
            if k >= 100 {
                let o = learnt;
                let (dx, dy) = (f[0] - o[0], f[1] - o[1]);
                level = [o[0] + dx * rot.cos() - dy * rot.sin(), o[1] + dx * rot.sin() + dy * rot.cos(), f[2]];
            }
            if c.on_field(t, level, 0.5, 0.0).is_some() && k >= 100 && first_after.is_none() {
                first_after = Some(k);
            }
            t += 0.02;
        }
        let k = first_after.expect("taken in the end");
        assert!(k >= 100 + 50, "seed {seed}: a jump the gyroscope did not see was taken after {} s", (k - 100) as f64 * 0.02);
        assert_eq!(c.offset(), Some(learnt), "the offset is learnt only in circles");
        assert!(c.take_learned().is_none());
    }
}

// ------------------------------------------------------------------------------------
// The steering loop.

/// A car whose servo turns the wheels to `gain·u + trim` (the true ones), with a 0.1 s
/// lag, and a gyroscope with 0.01 rad/s of noise.
struct Servo {
    trim: f64,
    gain: f64,
    wheels: f64,
}

impl Servo {
    fn yaw_rate(&mut self, u: f64, v: f64, rng: &mut Rng) -> f64 {
        let target = self.gain * u + self.trim;
        self.wheels += (1.0 - (-0.05f64 / 0.1).exp()) * (target - self.wheels);
        v * self.wheels.tan() / 0.33 + 0.01 * rng.gauss()
    }
}

fn input(t: f64, asked: f64, speed: f64, yaw_rate: Option<f64>) -> SteerInput {
    SteerInput { t, asked, speed, yaw_rate, slipping: false, side_slope: None, feedback: true, learn_trim: true, learn_gain: true }
}

/// Situation: a servo off centre by up to ±4.6° with a gain of 0.7-1.25, driven straight
/// and round bends (±8.6°) at 1.5 m/s for five minutes.
/// Expected: the trim learnt to 0.3°, the gain to 3 %, the car driving straight when
/// asked to (0.3°); and at every cycle the servo command within its reach, the trim
/// within `max_trim`, the gain within its range, the correction within its bound. The
/// learnt values survive the app's round trip (`take_learned` → `set_learned`).
#[test]
fn the_trim_and_the_gain_are_learnt_and_stay_bounded() {
    let p = SteeringParams::default();
    let max_corr = p.max_correction * 0.5 * (p.reach.1 - p.reach.0);
    let (mut worst_trim, mut worst_gain) = (0f64, 0f64);
    for seed in 1..=30 {
        let mut rng = Rng::new(seed);
        let mut car = Servo { trim: rng.range(-0.08, 0.08), gain: rng.range(0.7, 1.25), wheels: 0.0 };
        let mut s = SteeringLoop::new(p.clone());
        let mut kept = None;
        let mut straight_err = Vec::new();
        for k in 0..6000 {
            let t = k as f64 * 0.05;
            // 8 s straight, 6 s round a bend, either way.
            let phase = (t / 14.0) as i64;
            let asked = if t % 14.0 < 8.0 { 0.0 } else if phase % 2 == 0 { 0.15 } else { -0.15 };
            let u = s.update(&input(t, asked, 1.5, Some(car_rate(&mut car, s.trim(), s.gain(), s.correction(), asked, &mut rng))));
            assert!(u.is_finite() && u >= p.reach.0 && u <= p.reach.1, "seed {seed}: {u}");
            assert!(s.trim().abs() <= p.max_trim + 1e-12 && s.gain() >= p.gain_range.0 && s.gain() <= p.gain_range.1);
            assert!(s.correction().abs() <= max_corr + 1e-12, "{}", s.correction());
            if let Some(l) = s.take_learned(t) {
                kept = Some(l);
            }
            if t > 240.0 && t % 14.0 > 4.0 && t % 14.0 < 8.0 {
                straight_err.push((car.gain * u + car.trim).abs());
            }
        }
        assert!(s.trim_learnt() && s.gain_learnt(), "seed {seed}");
        let (dt, dg) = ((s.trim() - car.trim).abs(), (s.gain() / car.gain - 1.0).abs());
        worst_trim = worst_trim.max(dt);
        worst_gain = worst_gain.max(dg);
        assert!(dt < 0.3f64.to_radians(), "seed {seed}: trim {:.2}°, truly {:.2}°", s.trim().to_degrees(), car.trim.to_degrees());
        assert!(dg < 0.03, "seed {seed}: gain {:.3}, truly {:.3}", s.gain(), car.gain);
        let straight = straight_err.iter().sum::<f64>() / straight_err.len() as f64;
        assert!(straight < 0.3f64.to_radians(), "seed {seed}: drives {:.2}° off straight", straight.to_degrees());
        // Kept and read back: the same circles.
        let (trim, gain) = kept.expect("handed out to be kept");
        let mut again = SteeringLoop::new(p.clone());
        again.set_learned(trim, gain);
        assert!((again.trim() - trim).abs() < 1e-12 && (again.gain() - gain).abs() < 1e-12 && again.trim_learnt());
        assert!((trim - s.trim()).abs() < 0.2f64.to_radians() + 0.05 * car.trim.abs().max(0.01) && (gain - s.gain()).abs() < 0.03, "kept {trim} {gain}, now {} {}", s.trim(), s.gain());
    }
    eprintln!("steering: trim within {:.2}°, gain within {:.1} %", worst_trim.to_degrees(), 100.0 * worst_gain);
}

/// The yaw rate of the car for the command the loop is about to give: the loop's own
/// formula, so the plant sees the same `u` (one cycle ahead of the loop's state, as on the
/// car where the gyroscope's reading is a cycle old).
fn car_rate(car: &mut Servo, trim: f64, gain: f64, correction: f64, asked: f64, rng: &mut Rng) -> f64 {
    let p = SteeringParams::default();
    let u = ((asked - trim) / gain + correction).clamp(p.reach.0, p.reach.1);
    car.yaw_rate(u, 1.5, rng)
}

/// Situation: a servo beyond what may be learnt (trim 9°, gain 0.4 or 1.8), and inputs
/// that cannot be (time going back, NaN and infinite speeds, yaw rates and angles,
/// slipping at random) for 20 000 cycles; saved values that are not numbers or far out.
/// Expected: no NaN out, the command within reach, the trim and gain within their bounds.
#[test]
fn the_steering_loop_survives_any_input() {
    let p = SteeringParams::default();
    for seed in 1..=20 {
        let mut rng = Rng::new(seed);
        let mut car = Servo { trim: if seed % 2 == 0 { 0.16 } else { -0.16 }, gain: if seed % 3 == 0 { 0.4 } else { 1.8 }, wheels: 0.0 };
        let mut s = SteeringLoop::new(p.clone());
        let mut t = 0.0;
        for k in 0..20_000 {
            t += match k % 97 {
                0 => -1.0,
                1 => 30.0,
                _ => 0.05,
            };
            let weird = |rng: &mut Rng, x: f64| match (rng.uniform() * 40.0) as u32 {
                0 => f64::NAN,
                1 => f64::INFINITY,
                2 => f64::NEG_INFINITY,
                3 => 1e9,
                _ => x,
            };
            let a = rng.range(-0.3, 0.3);
            let asked = weird(&mut rng, a);
            let v = rng.range(-1.0, 3.0);
            let speed = weird(&mut rng, v);
            let rate = car_rate(&mut car, s.trim(), s.gain(), s.correction(), if asked.is_finite() { asked } else { 0.0 }, &mut rng);
            let mut i = input(t, asked, speed, if rng.uniform() < 0.05 { None } else { Some(weird(&mut rng, rate)) });
            i.slipping = rng.uniform() < 0.05;
            i.side_slope = if rng.uniform() < 0.1 { Some(weird(&mut rng, 0.1)) } else { None };
            let u = s.update(&i);
            assert!(u.is_finite() && u >= p.reach.0 && u <= p.reach.1, "seed {seed} cycle {k}: {u}");
            assert!(s.trim().abs() <= p.max_trim + 1e-12 && s.gain() >= p.gain_range.0 - 1e-12 && s.gain() <= p.gain_range.1 + 1e-12, "seed {seed}: {} {}", s.trim(), s.gain());
            assert!(s.correction().is_finite());
            if let Some((a, b)) = s.take_learned(t) {
                assert!(a.is_finite() && b.is_finite());
            }
            assert!(!s.describe().contains("NaN") && !s.describe().contains("inf"), "{}", s.describe());
        }
    }
    let mut s = SteeringLoop::new(p.clone());
    for (trim, gain) in [(f64::NAN, 1.0), (0.0, f64::NAN), (f64::INFINITY, 1.0)] {
        s.set_learned(trim, gain);
        assert_eq!((s.trim(), s.gain(), s.trim_learnt()), (0.0, 1.0, false), "{trim} {gain}");
    }
    s.set_learned(1.0, 9.0);
    assert_eq!((s.trim(), s.gain()), (p.max_trim, p.gain_range.1));
    s.set_learned(-1.0, -9.0);
    assert_eq!((s.trim(), s.gain()), (-p.max_trim, p.gain_range.0));
}

// ------------------------------------------------------------------------------------
// The slope.

fn pressure(h: f64) -> f64 {
    1013.25 * (1.0 - h / 44330.0).powf(5.255)
}

/// Situation: level ground, then a hill of any slope up to ±20 %, the phone mounted at
/// any tilt up to ±8°, a barometer with 0.03 hPa of noise, driven at 0.6-2 m/s.
/// Expected: on the hill the slope within 3 % (2.5 percentage points beyond the noise of
/// `grade::tests::weather_and_noise_are_not_a_slope`), never beyond ±40 %, never NaN.
#[test]
fn the_slope_of_any_hill_with_any_mount() {
    let mut worst = 0f64;
    for seed in 1..=40 {
        let mut rng = Rng::new(seed);
        let (slope, mount, v) = (rng.range(-0.2, 0.2), rng.range(-0.14, 0.14), rng.range(0.6, 2.0));
        let mut g = Grade::new();
        let (mut t, mut x) = (0.0, 0.0);
        let h = |x: f64| if x < 30.0 { 0.0 } else { slope * (x - 30.0) };
        let mut seen = Vec::new();
        while x < 90.0 {
            t += 0.05;
            x += v * 0.05;
            let local = if x < 30.0 { 0.0 } else { slope };
            g.on_tilt(t, mount - local.atan() + 0.002 * rng.gauss());
            g.on_travel(t, v * 0.05, 0.0);
            if (t / 0.05) as u64 % 2 == 0 {
                g.on_pressure(t, pressure(h(x)) + 0.03 * rng.gauss());
            }
            if let Some(gr) = g.grade(t) {
                assert!(gr.is_finite() && gr.abs() <= 0.4);
                if x > 30.0 + 2.0 * v + 8.0 {
                    seen.push(gr);
                }
            }
        }
        let e = seen.iter().map(|gr| (gr - slope).abs()).fold(0.0, f64::max);
        worst = worst.max(e);
        assert!(!seen.is_empty() && e < 0.03, "seed {seed}: slope {slope:.3}, mount {mount:.3}, at {v:.1} m/s: worst {e:.3}");
    }
    eprintln!("slope: within {:.1} % on every hill", 100.0 * worst);
}

// ------------------------------------------------------------------------------------
// The light and the watches.

/// The class boundaries and the margin of `lighting` (log10 scene light), restated.
const BOUNDS: [f64; 3] = [1.5, 0.3, -1.0];
const MARGIN: f64 = 0.2;

fn band(level: f64) -> Light {
    [Light::Day, Light::Dusk, Light::Night, Light::TooDark][BOUNDS.iter().filter(|b| level < **b).count()]
}

/// Whether `level` is beyond the margin of class `c`'s band.
fn outside(level: f64, c: Light) -> bool {
    let i = c as usize;
    let upper = if i == 0 { f64::INFINITY } else { BOUNDS[i - 1] + MARGIN };
    let lower = if i == 3 { f64::NEG_INFINITY } else { BOUNDS[i] - MARGIN };
    level > upper || level < lower
}

/// Situation: the light changing at random (walks, jumps, flicker about the boundaries,
/// gaps longer than `STALE`), from the camera or the light sensor.
/// Expected: a class changes (after the first reading) only when every reading of the
/// last `DWELL` seconds was beyond its margin and in the new class's band; a level held
/// inside a band for `DWELL` s is always reached; flicker within the margin never flips it.
#[test]
fn the_light_class_changes_only_when_it_should() {
    let mut changes = 0;
    for seed in 1..=200 {
        let mut rng = Rng::new(seed);
        let mut w = LightWatch::default();
        let mut history: Vec<(f64, f64)> = Vec::new();
        let mut level = rng.range(-2.0, 3.0);
        let mut t = 0.0;
        let mut class: Option<Light> = None;
        for _ in 0..3000 {
            t += if rng.uniform() < 0.003 { 6.0 } else { 0.1 };
            level = match (rng.uniform() * 100.0) as u32 {
                0 => rng.range(-2.5, 3.5),
                1..=5 => BOUNDS[(rng.uniform() * 3.0) as usize] + rng.range(-0.19, 0.19),
                _ => (level + 0.05 * rng.gauss()).clamp(-3.0, 4.0),
            };
            let from_camera = rng.uniform() < 0.7;
            let (b, e, iso, lux) = if from_camera {
                // brightness / (exposure s × ISO/100) = 10^level.
                (Some(0.5), Some(1000.0 * 0.5 / 10f64.powf(level)), Some(100.0), None)
            } else {
                (None, None, None, Some(10f64.powf(level + 1.5)))
            };
            let fresh = history.last().is_none_or(|h| t - h.0 >= lighting::STALE);
            if fresh {
                history.clear();
            }
            history.push((t, level));
            let got = w.update(t, b, e, iso, lux, false);
            let now = w.class(t).unwrap();
            if let Some(c) = got {
                assert_eq!(c, now);
                if !fresh {
                    let old = class.unwrap();
                    changes += 1;
                    let recent: Vec<f64> = history.iter().filter(|h| h.0 >= t - DWELL - 1e-9).map(|h| h.1).collect();
                    assert!(history.first().unwrap().0 <= t - DWELL + 1e-9, "seed {seed}: changed {old:?} -> {c:?} after less than {DWELL} s of readings");
                    assert!(recent.iter().all(|l| outside(*l, old) && band(*l) == c), "seed {seed} at {t:.1}: {old:?} -> {c:?} from {recent:?}");
                }
            }
            if fresh {
                assert_eq!(now, band(level), "the first reading is taken as it is");
            } else if let (Some(old), None) = (class, got) {
                assert_eq!(now, old, "no change without saying so");
            }
            class = Some(now);
            // Held inside a band for DWELL (plus a reading): reached.
            let held = history.iter().rev().take_while(|h| t - h.0 <= DWELL + 0.15).collect::<Vec<_>>();
            if held.len() >= 30 && held.last().is_some_and(|h| t - h.0 >= DWELL + 0.05) {
                let c = band(held[0].1);
                if held.iter().all(|h| band(h.1) == c && outside(h.1, now) || band(h.1) == c && now == c) {
                    assert_eq!(now, c, "seed {seed} at {t:.1}: held in {c:?} for {DWELL} s, still {now:?}");
                }
            }
        }
        assert_eq!(w.class(t + lighting::STALE), None, "stale without news");
    }
    eprintln!("light: {changes} changes checked");
    // Flicker about a boundary within the margin: one class all along.
    for b in BOUNDS {
        let mut w = LightWatch::default();
        let mut rng = Rng::new(7);
        w.update(0.0, None, None, None, Some(10f64.powf(b + 0.1 + 1.5)), false);
        let first = w.class(0.0).unwrap();
        for k in 1..2000 {
            let l = b + rng.range(-0.19, 0.19);
            assert_eq!(w.update(k as f64 * 0.1, None, None, None, Some(10f64.powf(l + 1.5)), false), None, "flicker at {b} flipped it");
        }
        assert_eq!(w.class(200.0), Some(first));
    }
    // Readings that cannot be: no class from them, no NaN level.
    let mut w = LightWatch::default();
    for (b, e, i, l) in [(f64::NAN, 10.0, 100.0, f64::NAN), (0.5, 0.0, 100.0, -1.0), (0.5, 10.0, f64::NAN, 0.0), (-0.1, 10.0, 100.0, f64::NEG_INFINITY)] {
        assert_eq!(w.update(0.0, Some(b), Some(e), Some(i), Some(l), false), None);
    }
    assert_eq!(w.class(0.0), None);
    assert_eq!(w.level(), None);
}

/// Situation: the car's distance from its route at random (approaching from far, swings,
/// jumps of a bad fix, steady departures), resets, and allowances of 0, NaN and more.
/// Expected: `Leaving` answers exactly when the car has been more than the allowance
/// further than its nearest (since the reset) for longer than `LEAVING_TIME`, as a plain
/// model of that sentence says.
#[test]
fn leaving_the_route_by_the_letter() {
    let mut answered = 0;
    for seed in 1..=300 {
        let mut rng = Rng::new(seed);
        let mut w = Leaving::default();
        let allowed = [10.0, 3.0, 0.0, f64::NAN, -1.0][seed as usize % 5];
        let (mut nearest, mut since): (Option<f64>, Option<f64>) = (None, None);
        let mut off: f64 = rng.range(0.0, 200.0);
        let mut t = 0.0;
        for _ in 0..2000 {
            t += 0.05;
            off = match (rng.uniform() * 200.0) as u32 {
                0 => {
                    w.reset();
                    nearest = None;
                    since = None;
                    off
                }
                1 => f64::NAN,
                2..=4 => off + rng.range(-20.0, 20.0),
                _ => (if off.is_finite() { off } else { 5.0 }) + rng.range(-0.3, 0.32),
            };
            let got = w.update(off, allowed, t);
            // The model.
            let expect = if off.is_finite() {
                let n = nearest.map_or(off.abs(), |n: f64| n.min(off.abs()));
                nearest = Some(n);
                if allowed > 0.0 && off.abs() > n + allowed {
                    let s = *since.get_or_insert(t);
                    (t - s > LEAVING_TIME).then_some(off.abs())
                } else {
                    since = None;
                    None
                }
            } else {
                None
            };
            assert_eq!(got, expect, "seed {seed} at {t:.2}: off {off}, allowed {allowed}");
            answered += got.is_some() as u32;
        }
    }
    assert!(answered > 100, "the model was exercised: {answered}");
}
