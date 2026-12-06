//! The speed cap in turns the camera does not see, checked against independent
//! computations (TEST-NAV): `visible_along_arc` against a brute-force walk along the circle
//! with its own frustum test, and the governor, over random sequences of everything it
//! hears, against the promises it makes: it never raises a speed, never turns one round,
//! never changes the steering, and the camera's view never lets it go faster than without
//! it.
//!
//! ```text
//! cargo test -p robocar_core --test turning -- --nocapture
//! ```

use robocar_core::config::SafetyConfig;
use robocar_core::msgs::Cmd;
use robocar_core::safety::{visible_along_arc, CameraView, Governor, CAMERA_NEAR};
use robocar_sim::rng::Rng;

/// The room ahead of the bumper the camera sees of the rear axle's circle of curvature `k`,
/// worked out the slow way: walk the circle in 1 mm steps by its heading (not by the closed
/// form) and test each point against the picture's edges with a dot product (not an angle).
fn brute_force(k: f64, view: &CameraView, front_x: f64, range: f64) -> f64 {
    const DS: f64 = 0.001;
    let (cx, axis) = (view.x, (view.yaw.cos(), view.yaw.sin()));
    let cos_half = (view.hfov / 2.0).cos();
    let seen = |p: (f64, f64)| {
        let v = (p.0 - cx, p.1);
        let d = v.0.hypot(v.1);
        d < CAMERA_NEAR || v.0 * axis.0 + v.1 * axis.1 >= d * cos_half
    };
    let (mut x, mut y, mut th, mut s) = (0.0f64, 0.0f64, 0.0f64, 0.0f64);
    // To the bumper first: not asked to be in view.
    while s + DS <= front_x {
        x += DS * (th + k * DS / 2.0).cos();
        y += DS * (th + k * DS / 2.0).sin();
        th += k * DS;
        s += DS;
    }
    let rest = front_x - s;
    x += rest * (th + k * rest / 2.0).cos();
    y += rest * (th + k * rest / 2.0).sin();
    th += k * rest;
    let mut room = 0.0;
    loop {
        if !seen((x, y)) {
            return (room - DS).max(0.0);
        }
        if room >= range {
            return range;
        }
        x += DS * (th + k * DS / 2.0).cos();
        y += DS * (th + k * DS / 2.0).sin();
        th += k * DS;
        room += DS;
    }
}

/// Over a grid of steering angles (both ways), fields of view, camera positions and aims,
/// bumpers and ranges: the room `visible_along_arc` gives is the brute force's to within
/// 1 cm, and never more than 5 mm beyond it (more would let the car drive into what has
/// not been looked at).
#[test]
fn visible_along_arc_matches_a_brute_force_walk() {
    let wheelbase = 0.33;
    let mut worst = (0.0f64, String::new());
    let mut cases = 0;
    for deg in [-30.0, -20.0, -14.0, -10.0, -6.0, -2.0, -0.5, 0.0, 0.5, 2.0, 6.0, 10.0, 14.0, 20.0, 30.0f64] {
        let k = deg.to_radians().tan() / wheelbase;
        for hfov in [20.0, 45.0, 65.0, 90.0, 120.0, 170.0] {
            for cam_x in [-0.3, 0.0, 0.2, 0.4, 0.7] {
                for yaw in [-70.0, -30.0, -10.0, 0.0, 10.0, 30.0, 70.0] {
                    let view = CameraView::new(hfov, cam_x, yaw);
                    for front_x in [0.1, 0.45, 0.8] {
                        for range in [1.0, 4.0, 10.0] {
                            let got = visible_along_arc(k, &view, front_x, range);
                            let want = brute_force(k, &view, front_x, range);
                            let err = got - want;
                            let what = format!("{deg}° hfov {hfov} x {cam_x} yaw {yaw} front {front_x} range {range}: {got} vs {want}");
                            assert!(got.is_finite() && (0.0..=range).contains(&got), "{what}");
                            assert!((-0.01..=0.005).contains(&err), "{what}");
                            if err.abs() > worst.0 {
                                worst = (err.abs(), what);
                            }
                            cases += 1;
                        }
                    }
                }
            }
        }
    }
    println!("{cases} cases, worst difference {:.4} m ({})", worst.0, worst.1);
}

/// Mirror images: a right turn seen by a camera aimed right is a left turn seen by one
/// aimed left; and turning more never shows more of the circle with the camera straight.
#[test]
fn visible_along_arc_is_symmetric_and_shrinks_with_the_angle() {
    let mut rng = Rng::new(11);
    for _ in 0..2000 {
        let view = CameraView::new(20.0 + 150.0 * rng.uniform(), -0.3 + rng.uniform(), -60.0 + 120.0 * rng.uniform());
        let mirror = CameraView { yaw: -view.yaw, ..view };
        let k = (rng.uniform() - 0.5) * 3.0;
        let front = 0.1 + 0.7 * rng.uniform();
        let (a, b) = (visible_along_arc(k, &view, front, 10.0), visible_along_arc(-k, &mirror, front, 10.0));
        assert!((a - b).abs() < 1e-9, "{view:?} k {k}: {a} vs {b}");
    }
    for hfov in [40.0, 65.0, 90.0] {
        let view = CameraView::new(hfov, 0.4, 0.0);
        let mut last = f64::INFINITY;
        for i in 0..=60 {
            let k = (i as f64 * 0.5f64).to_radians().tan() / 0.33;
            let v = visible_along_arc(k, &view, 0.45, 10.0);
            assert!(v <= last + 1e-9, "{hfov}°: {} m at {}° after {last}", v, i as f64 * 0.5);
            last = v;
        }
    }
    // What is not a curvature, or no picture at all, is no room; a range that is not a
    // number is no room either (it used to come back as NaN).
    let view = CameraView::default();
    assert_eq!(visible_along_arc(f64::NAN, &view, 0.45, 10.0), 0.0);
    assert_eq!(visible_along_arc(f64::INFINITY, &view, 0.45, 10.0), 0.0);
    assert_eq!(visible_along_arc(0.0, &CameraView { hfov: 0.0, ..view }, 0.45, 10.0), 0.0);
    for k in [0.0, 0.3] {
        assert!(!visible_along_arc(k, &view, 0.45, f64::NAN).is_nan());
        assert_eq!(visible_along_arc(k, &view, 0.45, -1.0), 0.0);
    }
}

/// A camera mounted further ahead than the bumper plus `CAMERA_NEAR` (a phone on a bracket
/// beyond the nose) does not see the ground just ahead of the bumper, behind its lens:
/// straight ahead counts only what it sees, as in a turn.
#[test]
fn a_camera_ahead_of_the_bumper_does_not_see_behind_itself() {
    let view = CameraView::new(65.0, 1.2, 0.0);
    let want = brute_force(0.0, &view, 0.45, 10.0);
    assert!(want < 0.5, "{want}");
    assert!((visible_along_arc(0.0, &view, 0.45, 10.0) - want).abs() < 0.01, "{}", visible_along_arc(0.0, &view, 0.45, 10.0));
}

/// Random sequences of commands (both sources, both ways, any steering), camera frames
/// (obstacles anywhere, people, frames the model did not see, gaps), emergency stops,
/// cameras, steering reaches, slopes and light, fed to two governors: as shipped, and with
/// `blind_turns` (the view not counted). Every cycle, each:
///
/// * passes the steering exactly as asked (a command that is not a number is a stop);
/// * never sends more speed than asked, nor the other way;
/// * never more than `max_speed` forwards and `max_reverse` back;
///
/// and the shipped one is never faster than the one that ignores the view.
#[test]
fn the_governor_never_raises_the_speed_nor_steers() {
    let (mut checked, mut slower) = (0usize, 0usize);
    for seed in 1..=40u64 {
        let mut rng = Rng::new(seed);
        let cfg = SafetyConfig::default();
        let mut govs = [Governor::new(cfg.clone()), Governor::new(SafetyConfig { blind_turns: true, ..cfg.clone() })];
        let mut t = 0.0;
        let mut points: Vec<(f64, f64)> = Vec::new();
        let (mut teleop, mut nav) = (None::<(Cmd, f64)>, None::<(Cmd, f64)>);
        let timeout = cfg.cmd_timeout;
        for step in 0..600 {
            t += 0.05;
            // The world changes now and then.
            if rng.uniform() < 0.05 {
                points = (0..(rng.uniform() * 6.0) as usize)
                    .flat_map(|_| {
                        let (x, y) = (0.3 + 8.0 * rng.uniform(), -3.0 + 6.0 * rng.uniform());
                        robocar_autonomy::lidar::obstacle_points(x, y, 0.1 + 0.4 * rng.uniform())
                    })
                    .collect();
            }
            if rng.uniform() < 0.9 {
                let person = (rng.uniform() < 0.1).then(|| 0.5 + 6.0 * rng.uniform());
                let checked = rng.uniform() < 0.95;
                let captured = t - 0.2 * rng.uniform();
                let p = points.clone();
                for g in govs.iter_mut() { g.on_frame(p.clone(), person, checked, captured, t); }
            }
            if rng.uniform() < 0.01 {
                let on = rng.uniform() < 0.5;
                for g in govs.iter_mut() { g.set_estop(on, t); }
            }
            if rng.uniform() < 0.02 {
                let view = CameraView::new(30.0 + 100.0 * rng.uniform(), 0.6 * rng.uniform(), -40.0 + 80.0 * rng.uniform());
                for g in govs.iter_mut() { g.set_camera(view); }
            }
            if rng.uniform() < 0.05 {
                let reach = (rng.uniform() < 0.7).then(|| (-0.3 * rng.uniform(), 0.3 * rng.uniform()));
                let driven = (rng.uniform() < 0.5).then(|| (rng.uniform() - 0.5) * 2.0);
                for g in govs.iter_mut() { g.set_steering(reach, driven); }
            }
            if rng.uniform() < 0.02 {
                let grade = (rng.uniform() < 0.7).then(|| (rng.uniform() - 0.5) * 0.4);
                let (limit, extra) = if rng.uniform() < 0.5 { (f64::INFINITY, 0.0) } else { (0.5 + 2.0 * rng.uniform(), 0.3 * rng.uniform()) };
                for g in govs.iter_mut() {
                    g.set_grade(grade);
                    g.set_light(limit, extra, "dark");
                }
            }
            let speed = match rng.uniform() {
                u if u < 0.6 => 3.0 * rng.uniform(),
                u if u < 0.85 => -1.5 * rng.uniform(),
                u if u < 0.9 => 0.0,
                u if u < 0.92 => f64::NAN,
                _ => 10.0 * (rng.uniform() - 0.3),
            };
            let steer = if rng.uniform() < 0.02 { f64::INFINITY } else { (rng.uniform() - 0.5) * 0.8 };
            let by_hand = rng.uniform() < 0.5;
            if rng.uniform() < 0.95 {
                let c = Cmd { speed, steer };
                for g in govs.iter_mut() {
                    if by_hand {
                        g.on_teleop(c, t)
                    } else {
                        g.on_nav(c, t)
                    }
                }
                *if by_hand { &mut teleop } else { &mut nav } = Some((c, t));
            }
            // What the governor follows: the controller's command while it is fresh, else
            // the navigator's (`the_controller_wins_and_old_commands_are_none`).
            let fresh = |c: Option<(Cmd, f64)>| c.filter(|(_, at)| t - at <= timeout).map(|(c, _)| c);
            let Some(cmd) = fresh(teleop).or(fresh(nav)) else { continue };
            let [a, b] = [govs[0].tick(t), govs[1].tick(t)];
            for (name, o) in [("shipped", &a), ("blind_turns", &b)] {
                let what = format!("seed {seed} step {step} {name}: asked {cmd:?}, sent {:?} ({})", o.cmd, o.status.reason);
                let out = o.cmd.expect("a command is followed");
                assert!(out.speed.is_finite() && out.steer.is_finite(), "{what}");
                if !(cmd.speed.is_finite() && cmd.steer.is_finite()) {
                    assert_eq!(out, Cmd::default(), "{what}");
                    continue;
                }
                assert_eq!(out.steer, cmd.steer, "{what}");
                assert!(out.speed.abs() <= cmd.speed.abs() + 1e-12, "{what}");
                assert!(out.speed == 0.0 || out.speed.signum() == cmd.speed.signum(), "{what}");
                assert!(out.speed <= cfg.max_speed + 1e-9 && out.speed >= -cfg.max_reverse - 1e-9, "{what}");
                checked += 1;
            }
            if cmd.speed.is_finite() && cmd.steer.is_finite() {
                let (sa, sb) = (a.cmd.map_or(0.0, |c| c.speed), b.cmd.map_or(0.0, |c| c.speed));
                assert!(sa.abs() <= sb.abs() + 1e-9, "seed {seed} step {step}: asked {cmd:?}, shipped {sa} ({}) faster than blind_turns {sb} ({})", a.status.reason, b.status.reason);
                // Reversing is not limited by what the camera sees ahead.
                if cmd.speed < 0.0 {
                    assert_eq!(sa, sb, "seed {seed} step {step}: reversing {cmd:?}: {} / {}", a.status.reason, b.status.reason);
                }
                slower += usize::from(sa.abs() < sb.abs() - 1e-9);
            }
        }
    }
    println!("{checked} commands checked; the camera's view made {slower} of them slower");
    assert!(checked > 30_000 && slower > 100, "{checked} {slower}");
}
