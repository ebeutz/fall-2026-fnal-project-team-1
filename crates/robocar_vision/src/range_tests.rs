//! Distances from synthetic scenes through `place`, with the errors a phone on the car
//! makes: the tilt off by 1-3°, the box's bottom off by 2-5 px, the field of view off by
//! 5°, children, boxes cut by the picture's edges; and the tilt while the car speeds up
//! and brakes. Each is also put through the distance as it was before (the ground alone,
//! else the size) to show what changed.
//!
//! `cargo test -p robocar_vision range_tests -- --nocapture` prints the tables.

use super::*;
use robocar_autonomy::camera_range::Optics;

const W: u32 = 640;
const H: u32 = 480;

/// The camera as it really is: 0.20 m up, `pitch` down, 66° wide.
fn truth(pitch: f64) -> Optics {
    Optics { focal_px: 320.0 / 33f64.to_radians().tan(), rows: H as f64, height: 0.20, pitch_deg: pitch, sigma_pitch_deg: 0.0, sigma_height: 0.0, sigma_focal: 0.0 }
}

/// The box a person `tall` m high and 0.45 m wide makes `ahead` m in front of the real
/// camera, `left` m to its left, its bottom `dbottom` px lower than their feet. Clipped to
/// the picture.
fn person_box(t: &Optics, ahead: f64, left: f64, tall: f64, dbottom: f64) -> BBox {
    let z = t.depth(ahead);
    let u = W as f64 / 2.0 - t.focal_px * left / z;
    let half = t.focal_px * 0.225 / z;
    let bottom = t.row(ahead, 0.0).unwrap() + dbottom;
    let top = t.row(ahead, tall).unwrap();
    BBox { x1: (u - half) as f32, y1: top.max(0.0) as f32, x2: (u + half) as f32, y2: bottom.min(H as f64) as f32 }
}

/// What the detector believes: the tilt `err` deg further down than it is (learnt
/// standing still), the field of view `hfov_err` deg wider.
fn believed(pitch: f64, err: f64, hfov_err: f64) -> (DetectorConfig, Geometry) {
    let cfg = DetectorConfig::default();
    let g = geometry_with(&cfg, Some(66.0 + hfov_err), Some((pitch + err, TiltSource::Standing)));
    (cfg, g)
}

fn person(b: BBox) -> Found {
    Found { class: "person".into(), score: 0.9, bbox: b, by_colour: false }
}

/// The distance ahead of the camera as it was placed before this change: where the box
/// meets the ground (if its bottom is in the picture and the ground there nearer than 30
/// m, `ground_depth`), else 1.7 m over the box's height.
fn legacy_ahead(g: &Geometry, b: &BBox) -> f64 {
    let cal = &g.cal;
    let (u, bottom) = (b.center_x() as f64, b.y2 as f64);
    let (z, v) = match (bottom < H as f64 - 3.0).then(|| cal.ground_depth(bottom, W, H)).flatten() {
        Some(z) => (z, bottom),
        None => (cal.focal_px(W) * 1.7 / b.height() as f64, (b.y1 + b.y2) as f64 / 2.0),
    };
    cal.to_car(u, v, z, W, H).0 - cal.x
}

fn ahead_of(o: &Detection, g: &Geometry) -> f64 {
    o.x as f64 - g.cal.x
}

/// Percentiles of the relative errors |reported / true - 1|.
fn pct(v: &mut [f64], p: f64) -> f64 {
    v.sort_by(f64::total_cmp);
    v[((v.len() - 1) as f64 * p).round() as usize]
}

/// Adults (1.7 m) and children (1.1 m), 2 to 25 m ahead, with every combination of the
/// errors: the tilt off by up to 3° either way, the box bottom 2 px high to 5 px low, the
/// field of view 5° off. With the tilt learnt standing still the detector takes its tilt
/// to be known to 0.5° (0.7° with the ground's unevenness): 2° is four of those and 3°
/// six, so these are its worst cases, not its usual ones.
#[test]
fn people_at_every_distance_with_every_error() {
    let cfg = DetectorConfig::default();
    let mut wrong = Vec::new();
    let mut check = |ok: bool, what: &str| {
        if !ok {
            wrong.push(what.to_string());
        }
    };
    println!("errors: tilt ±3°, box bottom -2..+5 px, field of view ±5°; reported/true distance ahead");
    println!("{:>6} {:>5} | {:>24} | {:>24} | in path (≤ 4 m) old / new", "tall", "true", "old: median 90% worst", "new: median 90% worst");
    for (pitch, tall) in [(0.0, 1.7), (0.0, 1.1), (6.0, 1.7)] {
        let t = truth(pitch);
        for ahead in [1.0, 2.0, 3.0, 5.0, 8.0, 10.0, 15.0, 20.0, 25.0] {
            let (mut old, mut new) = (Vec::new(), Vec::new());
            let (mut old_in, mut new_in, mut n) = (0, 0, 0);
            for err in [-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0] {
                for dbottom in [-2.0, 0.0, 2.0, 5.0] {
                    for hfov_err in [-5.0, 0.0, 5.0] {
                        let (_, g) = believed(pitch, err, hfov_err);
                        let b = person_box(&t, ahead, 0.0, tall, dbottom);
                        let o = &place(&[person(b)], &g, W, H, &cfg)[0];
                        let a = ahead_of(o, &g);
                        let l = legacy_ahead(&g, &b);
                        old.push(l / ahead);
                        new.push(a / ahead);
                        old_in += usize::from(l <= cfg.in_path_range);
                        new_in += usize::from(o.in_path);
                        n += 1;
                        let what = format!("{tall} m tall, {ahead} m ahead, camera {pitch}° down; tilt {err:+}°, bottom {dbottom:+} px, field of view {hfov_err:+}°: {o:?}");
                        check(a.is_finite() && o.distance_sigma.is_finite(), &what);
                        // Adults 10 m ahead and further are not in the path (the stop for
                        // them) with every error at once, the tilt off by up to 3°.
                        if tall > 1.5 && ahead >= 10.0 {
                            check(!o.in_path && a > cfg.in_path_range, &what);
                        }
                        // Within 3 m nobody, child or adult, is put more than 1.75 times too
                        // far with the tilt within 1°; within 2 m everyone is in the path with
                        // it off by 2°; and no-one within 3 m more than 2.2 times too far even
                        // at 3° the wrong way. A tilt that says the camera looks higher than
                        // it does sends the ground further, and the size takes a child for
                        // further too: both say too far and nothing in one box can tell. The
                        // old distance (the ground alone) was 3.2 times too far there.
                        if ahead <= 3.0 && err.abs() <= 1.0 {
                            check(a <= 1.75 * ahead, &what);
                        }
                        if ahead <= 2.0 && err.abs() <= 2.0 {
                            check(o.in_path, &what);
                        }
                        if ahead <= 3.0 {
                            check(a <= 2.2 * ahead, &what);
                        }
                        // With the tilt right (to its 0.7°), adults within 25 % at every
                        // distance and children within 35 % up to 3 m; further away the size
                        // takes a child of 1.1 m for an adult 1.55 times further, and the
                        // ground no longer says otherwise.
                        if err.abs() <= 0.5 && dbottom.abs() <= 2.0 && hfov_err == 0.0 {
                            let tol = if tall > 1.5 { 0.25 } else if ahead <= 3.0 { 0.35 } else { 0.75 };
                            check((a / ahead - 1.0).abs() <= tol, &what);
                        }
                    }
                }
            }
            let stats = |v: &mut Vec<f64>| {
                let mut e: Vec<f64> = v.iter().map(|r| (r - 1.0).abs()).collect();
                let worst = v.iter().copied().fold(1.0f64, |w, r| if (r - 1.0).abs() > (w - 1.0).abs() { r } else { w });
                format!("{:>6.0}% {:>5.0}% {:>8.2}x", 100.0 * pct(&mut e, 0.5), 100.0 * pct(&mut e, 0.9), worst)
            };
            println!("{tall:>4.1} m {ahead:>4.0} m | {} | {} | {old_in:>2}/{n} {new_in:>2}/{n}{}", stats(&mut old), stats(&mut new), if pitch > 0.0 { "  (tilted 6°)" } else { "" });
        }
    }
    assert!(wrong.is_empty(), "{} cases:\n{}", wrong.len(), wrong.join("\n"));
}

/// The same with only the tilt's error, the way the website shows it: a far adult is
/// placed by the size when the ground disagrees, a near one by the ground.
#[test]
fn which_method_wins() {
    let cfg = DetectorConfig::default();
    let t = truth(0.0);
    let at = |ahead: f64, err: f64| {
        let (_, g) = believed(0.0, err, 0.0);
        place(&[person(person_box(&t, ahead, 0.0, 1.7, 0.0))], &g, W, H, &cfg)[0].clone()
    };
    let far = at(15.0, 3.0);
    assert_eq!(far.range_method, RangeMethod::GroundRejected, "{far:?}");
    assert!(far.ground_distance < 4.0 && far.distance > 12.0, "{far:?}");
    // Their head out of the picture: the feet, and that they are not taller than people are.
    let near = at(2.0, 0.0);
    assert_eq!(near.range_method, RangeMethod::Both, "{near:?}");
    assert!((near.distance - 2.0).abs() < 0.05 && near.distance_sigma < 0.5, "{near:?}");
    let o = at(12.0, 0.0);
    println!("{}", summary(&Detections { stamp: Instant::now(), width: W, height: H, inference_ms: 1.0, objects: vec![far, near, o] }));
}

/// People cut by the picture's edges: within 0.4 m their feet are below it, and their
/// size (what is left of it) would say 2 m; their head above it, and the feet place them.
#[test]
fn people_cut_by_the_edges() {
    let cfg = DetectorConfig::default();
    let t = truth(0.0);
    let (_, g) = believed(0.0, 0.0, 0.0);
    for ahead in [0.25, 0.35] {
        let b = person_box(&t, ahead, 0.0, 1.7, 0.0);
        assert!(b.y2 >= H as f32 - 1.0 && b.y1 <= 0.0);
        let o = &place(&[person(b)], &g, W, H, &cfg)[0];
        assert!(o.distance < 0.55 && o.in_path && o.range_method == RangeMethod::Edge, "{ahead}: {o:?}");
        // Before: the size of what is in the picture.
        assert!(legacy_ahead(&g, &b) > 1.5, "{ahead}: {}", legacy_ahead(&g, &b));
    }
    for ahead in [0.6, 1.0, 2.0] {
        let b = person_box(&t, ahead, 0.0, 1.7, 0.0);
        assert!(b.y1 <= 0.0 && b.y2 < H as f32 - 3.0);
        let o = &place(&[person(b)], &g, W, H, &cfg)[0];
        assert!((ahead_of(o, &g) / ahead - 1.0).abs() < 0.03 && o.in_path, "{ahead}: {o:?}");
    }
    // Cut at the side: the same distance.
    let b = person_box(&t, 3.0, 1.2, 1.7, 0.0);
    let o = &place(&[person(BBox { x1: 0.0, ..b })], &g, W, H, &cfg)[0];
    assert!((ahead_of(o, &g) / 3.0 - 1.0).abs() < 0.05, "{o:?}");
}

/// The tilt that places things is the one learnt standing still: a 2 m/s² launch (the
/// phone's gravity leans 11.5° back, the camera seems to look up) and braking as hard
/// (it seems to look down: everything nearer) move no distance. Before, with the gravity
/// tilt smoothed over a second, braking put a person 10 m ahead within the 4 m of the
/// path, and a launch sent a person 3 m ahead off to 4.6 m.
#[test]
fn speeding_up_and_braking_do_not_move_the_distances() {
    let cfg = DetectorConfig { max_rate: 1000.0, ..DetectorConfig::default() };
    let t = truth(4.0);
    let lean = (2.0f64 / 9.81).atan().to_degrees();
    let people = [person(person_box(&t, 3.0, 0.0, 1.7, 0.0)), person(person_box(&t, 10.0, 0.0, 1.7, 0.0))];
    // `knows_motion`: the car's wheels are known (the new detector); else as before, the
    // phone's gravity alone.
    let drive = |knows_motion: bool| {
        let mut d = Detector::new(cfg.clone(), None);
        let t0 = Instant::now();
        let mut out = Vec::new();
        // 3 s standing, 2 s speeding up at 2 m/s², 1 s cruising, 2 s braking: 15 frames a
        // second.
        for i in 0..120 {
            let s = i as f64 / 15.0;
            let (standing, gravity) = match s {
                s if s < 3.0 => (s, 4.0),
                s if s < 5.0 => (0.0, 4.0 - lean),
                s if s < 6.0 => (0.0, 4.0),
                _ => (0.0, 4.0 + lean),
            };
            let pose = CameraPose { hfov_deg: Some(66.0), pitch_deg: Some(gravity), standing_s: knows_motion.then_some(standing), grade: None };
            let g = d.geometry_for(t0 + Duration::from_secs_f64(s), pose);
            out.push((s, place(&people, &g, W, H, &cfg)));
        }
        out
    };
    let ahead = |o: &Detection| o.x as f64 - cfg.camera_x;
    for (s, objs) in drive(true) {
        if s >= 2.5 {
            assert!((ahead(&objs[0]) - 3.0).abs() < 0.1 && (ahead(&objs[1]) / 10.0 - 1.0).abs() < 0.1, "{s:.2} s: {objs:?}");
            assert!(!objs[1].in_path, "{s:.2} s: {objs:?}");
        }
    }
    let before = drive(false);
    let during = |from: f64, to: f64, i: usize| before.iter().filter(|(s, _)| *s >= from && *s < to).map(|(_, o)| ahead(&o[i])).collect::<Vec<_>>();
    // Braking, before: the far person in the path; speeding up: the near one further.
    assert!(during(6.5, 8.0, 1).iter().any(|a| *a < 4.0), "{:?}", during(6.5, 8.0, 1));
    assert!(during(3.5, 5.0, 0).iter().any(|a| *a > 4.0), "{:?}", during(3.5, 5.0, 0));
    println!(
        "before: person 10 m ahead read {:.1} m at the end of braking, person 3 m ahead read {:.1} m at the end of speeding up",
        during(7.5, 8.0, 1)[0],
        during(4.5, 5.0, 0)[0]
    );
}

/// On a slope the tilt that counts is the one to the ground the car stands on: standing
/// 10 % uphill, gravity says the camera looks 5.7° less down than it does at the road.
/// With the slope known, the distances are those of level ground; once the car drives on
/// the held tilt stays.
#[test]
fn standing_on_a_slope() {
    let cfg = DetectorConfig::default();
    let mut d = Detector::new(cfg.clone(), None);
    let t0 = Instant::now();
    let slope = 0.1f64.atan().to_degrees();
    let mut g = d.geometry_for(t0, CameraPose { pitch_deg: Some(4.0 - slope), standing_s: Some(0.0), grade: Some(0.1), ..CameraPose::default() });
    assert_eq!(g.tilt, TiltSource::GravityDriving);
    assert!((g.cal.pitch_deg - 4.0).abs() < 1e-9, "{g:?}");
    for i in 0..60 {
        let s = 2.0 + i as f64 * 0.05;
        g = d.geometry_for(t0 + Duration::from_secs_f64(s), CameraPose { pitch_deg: Some(4.0 - slope), standing_s: Some(s), grade: if i < 10 { Some(0.1) } else { None }, ..CameraPose::default() });
    }
    assert_eq!(g.tilt, TiltSource::Standing);
    assert!((g.cal.pitch_deg - 4.0).abs() < 0.01, "{g:?}");
    // Off it goes, onto the level: gravity changes, the tilt does not.
    let g = d.geometry_for(t0 + Duration::from_secs(10), CameraPose { pitch_deg: Some(4.0), standing_s: Some(0.0), ..CameraPose::default() });
    assert!((g.cal.pitch_deg - 4.0).abs() < 0.01 && g.tilt == TiltSource::Standing, "{g:?}");
    d.geometry = g;
    assert!(d.calibration_summary().contains("tilted 4.0° down (learnt standing still, ±0.7°)"), "{}", d.calibration_summary());
    // With tilt_offset_deg, it is added; Recalibrate forgets the learnt one.
    d.reconfigure(DetectorConfig { tilt_offset_deg: -0.5, ..cfg });
    assert!((d.geometry.cal.pitch_deg - 3.5).abs() < 0.01 && d.calibration_summary().contains("-0.5° tilt_offset_deg"), "{}", d.calibration_summary());
    d.recalibrate();
    let g = d.geometry_for(t0 + Duration::from_secs(11), CameraPose { pitch_deg: Some(4.0), standing_s: Some(0.0), ..CameraPose::default() });
    assert_eq!(g.tilt, TiltSource::GravityDriving);
}
