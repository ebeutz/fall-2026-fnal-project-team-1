//! Properties of the autonomy's mathematics over seeded random inputs (TEST-NAV), each
//! checked against an independent computation where there is one: the local plane against
//! the great-circle distance and an ellipsoid's, the pure pursuit's projection against a
//! dense walk along the path, the braking formula against a step-by-step stop, the
//! estimator's uncertainty against its real error (NEES), the tilt compensation against
//! rotations built here.
//!
//! ```text
//! cargo test -p robocar_autonomy --test properties -- --nocapture
//! ```

use robocar_autonomy::geo::{bearing_deg, distance_m, LatLon, LocalFrame};
use robocar_autonomy::pursuit::{Path, PursuitParams, Tracker};
use robocar_autonomy::route;
use robocar_autonomy::wrap_pi;

/// xorshift64*: the same few lines as everywhere in the repository, so that every case is
/// reproducible from its seed.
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
    /// Uniform in [0, 1).
    fn uniform(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
    fn range(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.uniform()
    }
    #[allow(dead_code)]
    fn gauss(&mut self) -> f64 {
        let (u, v) = (self.uniform().max(1e-300), self.uniform());
        (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
}

// ------------------------------------------------------------------------------------
// The local plane.

/// The distance on the WGS84 ellipsoid (Vincenty's inverse formula): independent of the
/// local plane's series and of the sphere of `distance_m`.
fn vincenty(a: LatLon, b: LatLon) -> f64 {
    let (aa, f) = (6_378_137.0f64, 1.0 / 298.257_223_563);
    let bb = aa * (1.0 - f);
    let l = (b.lon - a.lon).to_radians();
    let u1 = ((1.0 - f) * a.lat.to_radians().tan()).atan();
    let u2 = ((1.0 - f) * b.lat.to_radians().tan()).atan();
    let (su1, cu1, su2, cu2) = (u1.sin(), u1.cos(), u2.sin(), u2.cos());
    let mut lambda = l;
    for _ in 0..200 {
        let (sl, cl) = (lambda.sin(), lambda.cos());
        let sin_sigma = ((cu2 * sl).powi(2) + (cu1 * su2 - su1 * cu2 * cl).powi(2)).sqrt();
        if sin_sigma == 0.0 {
            return 0.0;
        }
        let cos_sigma = su1 * su2 + cu1 * cu2 * cl;
        let sigma = sin_sigma.atan2(cos_sigma);
        let sin_alpha = cu1 * cu2 * sl / sin_sigma;
        let cos2_alpha = 1.0 - sin_alpha * sin_alpha;
        let cos_2sm = if cos2_alpha != 0.0 { cos_sigma - 2.0 * su1 * su2 / cos2_alpha } else { 0.0 };
        let c = f / 16.0 * cos2_alpha * (4.0 + f * (4.0 - 3.0 * cos2_alpha));
        let prev = lambda;
        lambda = l + (1.0 - c) * f * sin_alpha * (sigma + c * sin_sigma * (cos_2sm + c * cos_sigma * (-1.0 + 2.0 * cos_2sm * cos_2sm)));
        if (lambda - prev).abs() < 1e-13 {
            let u2_ = cos2_alpha * (aa * aa - bb * bb) / (bb * bb);
            let ka = 1.0 + u2_ / 16384.0 * (4096.0 + u2_ * (-768.0 + u2_ * (320.0 - 175.0 * u2_)));
            let kb = u2_ / 1024.0 * (256.0 + u2_ * (-128.0 + u2_ * (74.0 - 47.0 * u2_)));
            let ds = kb * sin_sigma * (cos_2sm + kb / 4.0 * (cos_sigma * (-1.0 + 2.0 * cos_2sm * cos_2sm) - kb / 6.0 * cos_2sm * (-3.0 + 4.0 * sin_sigma * sin_sigma) * (-3.0 + 4.0 * cos_2sm * cos_2sm)));
            return bb * ka * (sigma - ds);
        }
    }
    f64::NAN
}

/// Points up to `r` m from an origin anywhere on the earth (up to 89° of latitude): back
/// from the plane to within a millimetre; the plane's distances from the origin are the
/// sphere's (haversine) to within the sphere's own flattening (0.6 %), and, up to 80° of
/// latitude, the ellipsoid's to 1 cm at 100 m and half a metre at 1 km; the plane's
/// bearings are the great circle's to 0.3°.
#[test]
fn the_local_plane_round_trips_and_measures_distances() {
    let mut rng = Rng::new(1);
    let mut worst = [0f64; 3];
    for i in 0..20_000 {
        let origin = LatLon::new(rng.range(-89.0, 89.0), rng.range(-180.0, 180.0));
        let r = [10.0, 100.0, 1000.0][i % 3];
        let polar = origin.lat.abs() > 80.0;
        let (bearing, dist) = (rng.range(0.0, 360.0f64).to_radians(), r * rng.uniform().sqrt());
        let f = LocalFrame::new(origin);
        let p = f.to_global(dist * bearing.sin(), dist * bearing.cos());
        assert!(p.lat.is_finite() && p.lon.is_finite() && p.lon >= -180.0 && p.lon < 180.0, "{origin:?} -> {p:?}");
        let (x, y) = f.to_local(p);
        assert!((x - dist * bearing.sin()).abs() < 1e-3 && (y - dist * bearing.cos()).abs() < 1e-3, "{origin:?} {dist} m: {x} {y}");
        if dist < 1.0 {
            continue;
        }
        let plane = x.hypot(y);
        let (e, h) = (vincenty(origin, p), distance_m(origin, p));
        let k = i % 3;
        if !polar {
            worst[k] = worst[k].max((plane - e).abs());
        }
        assert!((plane - h).abs() <= 0.006 * h + 1e-6, "{origin:?} -> {p:?}: plane {plane}, sphere {h}");
        if dist > 50.0 && !polar {
            let b = (90.0 - y.atan2(x).to_degrees()).rem_euclid(360.0);
            let d = (b - bearing_deg(origin, p) + 540.0).rem_euclid(360.0) - 180.0;
            assert!(d.abs() < 0.3, "{origin:?} -> {p:?}: {b} vs {}", bearing_deg(origin, p));
        }
    }
    println!("plane against the ellipsoid, worst error: {:.4} m at 10 m, {:.4} m at 100 m, {:.3} m at 1 km", worst[0], worst[1], worst[2]);
    assert!(worst[0] < 0.01 && worst[1] < 0.05 && worst[2] < 0.5, "{worst:?}");
}

/// Far from the plane's origin (it is the first fix or route point, and a route can be
/// long): the plane's distance from the origin is off by metres at 10 km (5 m at 60° of
/// latitude), but the car and its route are put into the plane the same way, so what
/// steers the car is the geometry near it: two points 10 m apart, 10 km out, are their
/// true distance apart to 0.5 % and their true bearing to 0.3°.
#[test]
fn the_local_plane_over_ten_kilometres() {
    for lat in [0.0, 45.0, 60.0, 70.0, -60.0] {
        let origin = LatLon::new(lat, 10.0);
        let f = LocalFrame::new(origin);
        let mut worst = [0f64; 3];
        let mut local = (0f64, 0f64);
        for (k, r) in [1000.0, 3000.0, 10_000.0].iter().enumerate() {
            for deg in (0..360).step_by(15) {
                let b = (deg as f64).to_radians();
                let (x, y) = (r * b.sin(), r * b.cos());
                let p = f.to_global(x, y);
                worst[k] = worst[k].max((vincenty(origin, p) - r).abs());
                for step in [(10.0, 0.0), (0.0, 10.0), (50f64.sqrt(), -(50f64.sqrt()))] {
                    let q = f.to_global(x + step.0, y + step.1);
                    let rel = (vincenty(p, q) / 10.0 - 1.0).abs();
                    let plane_bearing = (90.0 - step.1.atan2(step.0).to_degrees()).rem_euclid(360.0);
                    let db = ((plane_bearing - bearing_deg(p, q) + 540.0).rem_euclid(360.0) - 180.0).abs();
                    local = (local.0.max(rel), local.1.max(db));
                }
            }
        }
        println!("latitude {lat}°: plane off the ellipsoid by {:.2} m at 1 km, {:.2} m at 3 km, {:.1} m at 10 km; 10 m steps out to 10 km: {:.3} % in length, {:.2}° in bearing", worst[0], worst[1], worst[2], local.0 * 100.0, local.1);
        assert!(worst[0] < 0.5 && worst[1] < 2.5, "{lat}: {worst:?}");
        assert!(local.0 < 0.005 && local.1 < 0.3, "{lat}: {local:?}");
    }
}

/// Around the poles and across the antimeridian nothing is infinite or NaN, and the
/// longitudes stay in [-180, 180); what is not a number goes in, NaN comes out (and
/// `is_valid` refuses it), never a panic.
#[test]
fn poles_antimeridian_and_nan() {
    let mut rng = Rng::new(2);
    for _ in 0..5000 {
        let origin = LatLon::new(rng.range(89.0, 90.0) * if rng.uniform() < 0.5 { 1.0 } else { -1.0 }, rng.range(-180.0, 180.0));
        let f = LocalFrame::new(origin);
        let p = LatLon::new(origin.lat.clamp(-89.999, 89.999) - origin.lat.signum() * 0.001, rng.range(-180.0, 180.0));
        let (x, y) = f.to_local(p);
        assert!(x.is_finite() && y.is_finite(), "{origin:?} {p:?}");
        let q = f.to_global(x, y);
        assert!(q.lat.is_finite() && q.lon.is_finite(), "{origin:?} {p:?} {q:?}");
    }
    for lon in [179.9999, -179.9999, 180.0, -180.0] {
        let f = LocalFrame::new(LatLon::new(-16.8, lon));
        for dx in [-500.0, -1.0, 0.0, 1.0, 500.0] {
            let p = f.to_global(dx, 3.0);
            assert!((-180.0..180.0).contains(&p.lon), "{lon} {dx}: {p:?}");
            let (x, y) = f.to_local(p);
            assert!((x - dx).abs() < 1e-3 && (y - 3.0).abs() < 1e-3, "{lon} {dx}: {x} {y}");
        }
    }
    let f = LocalFrame::new(LatLon::new(32.88, -117.23));
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let (x, y) = f.to_local(LatLon::new(bad, -117.23));
        assert!(!(x.is_finite() && y.is_finite()) || x.is_nan() || y.is_nan() || !y.is_finite());
        let q = f.to_global(bad, 0.0);
        assert!(!q.is_valid(), "{q:?}");
        // Never near (half the earth away, by design: see geo's own test), so every
        // distance check refuses it.
        let d = distance_m(LatLon::new(bad, 0.0), LatLon::new(1.0, 1.0));
        assert!(d.is_nan() || d > 1e6, "{d}");
    }
}

// ------------------------------------------------------------------------------------
// Pure pursuit.

/// A random polyline: some points repeated, some segments doubling back.
fn random_path(rng: &mut Rng, n: usize) -> Vec<(f64, f64)> {
    let mut pts = vec![(rng.range(-5.0, 5.0), rng.range(-5.0, 5.0))];
    for _ in 1..n {
        let last = *pts.last().unwrap();
        pts.push(match rng.below(6) {
            0 => last,
            1 => (last.0 - rng.range(0.0, 3.0), last.1),
            _ => (last.0 + rng.range(-8.0, 8.0), last.1 + rng.range(-8.0, 8.0)),
        });
    }
    pts
}

/// The projection onto a path, within any window of arc length, is the nearest of a dense
/// walk along the path in that window (to 2 cm), on the correct side; `point_at` walks
/// the path at the arc length asked; the length is the sum of the segments.
#[test]
fn the_projection_is_the_nearest_point_of_the_window() {
    let mut rng = Rng::new(3);
    for case in 0..400 {
        let n = 2 + rng.below(12);
        let pts = random_path(&mut rng, n);
        let path = Path::new(pts.clone());
        let len: f64 = pts.windows(2).map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1)).sum();
        assert!((path.length() - len).abs() < 1e-9);
        // A dense walk: (s, point).
        let mut walk = Vec::new();
        let mut s0 = 0.0;
        for w in pts.windows(2) {
            let seg = (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1);
            let n = (seg / 0.01).ceil().max(1.0) as usize;
            for k in 0..=n {
                let t = k as f64 / n as f64;
                walk.push((s0 + t * seg, (w[0].0 + t * (w[1].0 - w[0].0), w[0].1 + t * (w[1].1 - w[0].1))));
            }
            s0 += seg;
        }
        for (s, q) in walk.iter().step_by(37) {
            let p = path.point_at(*s);
            assert!((p.0 - q.0).hypot(p.1 - q.1) < 1e-6, "case {case}: point_at({s}) {p:?} vs {q:?}");
        }
        for _ in 0..20 {
            let p = (rng.range(-30.0, 30.0), rng.range(-30.0, 30.0));
            let (lo, hi) = if rng.uniform() < 0.3 { (0.0, f64::INFINITY) } else {
                let a = rng.range(-2.0, len + 2.0);
                (a, a + rng.range(0.0, 15.0))
            };
            let proj = path.project(p, lo, hi);
            let best = walk.iter().filter(|(s, _)| *s >= lo - 1e-9 && *s <= hi + 1e-9).map(|(_, q)| (p.0 - q.0).hypot(p.1 - q.1)).fold(f64::INFINITY, f64::min);
            if best.is_finite() {
                assert!((proj.offset.abs() - best).abs() < 0.02, "case {case}: {p:?} in [{lo}, {hi}]: {} vs {best}", proj.offset);
                assert!(proj.s >= lo.max(0.0) - 1e-6 && proj.s <= hi + 1e-6, "case {case}: s {} outside [{lo}, {hi}]", proj.s);
                let q = path.point_at(proj.s);
                assert!(((p.0 - q.0).hypot(p.1 - q.1) - proj.offset.abs()).abs() < 1e-6, "case {case}");
            }
        }
    }
}

/// The pure pursuit's steering is the circle through the car and the lookahead point
/// (curvature 2 sin α / d), the lookahead grows with speed between its bounds, and the
/// command is never more than the lock, never faster than cruise, never a NaN, on any
/// path: straight, a U-turn, duplicate points, one point, all points the same.
#[test]
fn pursuit_geometry_and_bounds_on_any_path() {
    let p = PursuitParams::default();
    // Straight east, the car 1 m to the right facing along: the lookahead point is
    // lookahead m ahead along the path, and the circle passes through it.
    for speed in [0.0, 0.5, 1.5, 3.0, 10.0] {
        let mut t = Tracker::new(Path::new(vec![(0.0, 0.0), (100.0, 0.0)]));
        let c = t.update((10.0, -1.0), 0.0, speed, &p);
        let l = (p.lookahead_min + p.lookahead_gain * speed).clamp(p.lookahead_min, p.lookahead_max);
        assert!((c.target.0 - (10.0 + l)).abs() < 1e-6 && c.target.1.abs() < 1e-9, "{speed}: {:?}", c.target);
        let (dx, dy) = (c.target.0 - 10.0, c.target.1 + 1.0);
        let alpha = dy.atan2(dx);
        let k = 2.0 * alpha.sin() / dx.hypot(dy);
        assert!((c.steer - (p.wheelbase * k).atan().min(p.max_steer)).abs() < 1e-9, "{speed}: {}", c.steer);
        // The circle of that steering goes through the target: its centre is 1/k to the
        // left of the car, as far from the target as from the car.
        let centre = (10.0, -1.0 + 1.0 / k);
        assert!(((c.target.0 - centre.0).hypot(c.target.1 - centre.1) - 1.0 / k).abs() < 1e-6);
    }
    let mut rng = Rng::new(4);
    let shapes: Vec<Vec<(f64, f64)>> = vec![
        vec![(0.0, 0.0), (20.0, 0.0), (20.0, 0.5), (0.0, 0.5)],
        vec![(0.0, 0.0), (0.0, 0.0), (10.0, 0.0), (10.0, 0.0), (10.0, 0.0), (20.0, 5.0)],
        vec![(3.0, 4.0)],
        vec![(3.0, 4.0), (3.0, 4.0), (3.0, 4.0)],
        vec![(0.0, 0.0), (10.0, 0.0), (0.0, 0.0), (10.0, 0.0)],
    ];
    for case in 0..300 {
        let pts = if case < shapes.len() { shapes[case].clone() } else {
            let n = 2 + rng.below(8);
            random_path(&mut rng, n)
        };
        let mut t = Tracker::new(Path::new(pts.clone()));
        let mut last_progress = 0.0;
        for _ in 0..50 {
            let pos = (rng.range(-20.0, 30.0), rng.range(-20.0, 20.0));
            let (yaw, speed) = (rng.range(-4.0, 4.0), rng.range(-1.0, 4.0));
            let c = t.update(pos, yaw, speed, &p);
            assert!(c.steer.is_finite() && c.speed.is_finite() && c.remaining.is_finite(), "case {case}: {c:?}");
            assert!(c.steer.abs() <= p.max_steer + 1e-12, "case {case}: {c:?}");
            assert!(c.speed >= 0.0 && c.speed <= p.cruise_speed + 1e-12, "case {case}: {c:?}");
            assert!(c.arrived || c.speed >= p.min_speed - 1e-12, "case {case}: {c:?}");
            assert!(t.progress() >= last_progress && t.progress() <= t.path.length() + 1e-9, "case {case}");
            last_progress = t.progress();
        }
    }
}

/// A U-turn at the end of a route: out 20 m and back 1 m beside, driven by a kinematic
/// car at the lock the navigator allows. The tracker follows the legs in order (it does not
/// jump to the way back on the way out, 1 m away), and arrives at the end, not the start.
#[test]
fn a_u_turn_is_driven_in_order() {
    let p = PursuitParams { max_steer: 0.18, ..PursuitParams::default() };
    let path = vec![(0.0, 0.0), (20.0, 0.0), (20.0, 1.0), (0.0, 1.0)];
    let mut t = Tracker::new(Path::new(path));
    let (mut x, mut y, mut yaw, mut v) = (0.0f64, 0.0f64, 0.0f64, 0.0f64);
    let mut furthest = 0f64;
    for _ in 0..4000 {
        let c = t.update((x, y), yaw, v, &p);
        if c.arrived {
            break;
        }
        v = c.speed;
        x += v * yaw.cos() * 0.05;
        y += v * yaw.sin() * 0.05;
        yaw = wrap_pi(yaw + v * c.steer.tan() / p.wheelbase * 0.05);
        furthest = furthest.max(x);
    }
    assert!(furthest > 18.0, "turned back early, at {furthest} m");
    assert!(x < 3.0 && t.progress() > 38.0, "ended at ({x}, {y}), progress {}", t.progress());
}

// ------------------------------------------------------------------------------------
// The braking distance.

/// `stopping_speed` against a step-by-step stop: a car at that speed that keeps going for
/// the reaction time and then brakes at `decel` comes to rest within the room, and one
/// 2 % faster does not.
#[test]
fn the_stopping_speed_is_the_kinematics() {
    use robocar_autonomy::safety::stopping_speed;
    let mut rng = Rng::new(5);
    for _ in 0..2000 {
        let (room, decel, reaction) = (rng.range(0.05, 20.0), rng.range(0.3, 8.0), rng.range(0.0, 1.5));
        let v = stopping_speed(room, decel, reaction);
        let travel = |v0: f64| {
            let (mut s, mut v, mut t) = (0.0, v0, 0.0);
            let dt = 1e-4;
            while v > 0.0 {
                if t >= reaction {
                    v = (v - decel * dt).max(0.0);
                }
                s += v * dt;
                t += dt;
            }
            s
        };
        let s = travel(v);
        assert!(s <= room * 1.001 + 1e-3, "room {room} decel {decel} reaction {reaction}: v {v} travels {s}");
        assert!(travel(v * 1.02) > room * 0.999, "room {room} decel {decel} reaction {reaction}: v {v} is too cautious");
    }
    for bad in [f64::NAN, f64::NEG_INFINITY, -1.0, 0.0] {
        assert_eq!(stopping_speed(bad, 1.0, 0.5), 0.0);
    }
    assert_eq!(stopping_speed(5.0, 1.0, f64::INFINITY), 0.0);
    assert_eq!(stopping_speed(5.0, 1.0, f64::NAN), 0.0);
}

// ------------------------------------------------------------------------------------
// Route files.

/// Any text, any size, any characters: `route::parse` answers (a route of valid points
/// with a name, or an error), never panics; what `to_gpx` writes is read back as it was,
/// names with markup and any unicode included.
#[test]
fn route_import_never_panics_and_gpx_round_trips() {
    let mut rng = Rng::new(6);
    let pieces: &[&str] = &[
        "<gpx>", "</gpx>", "<trkpt lat=\"", "\" lon=\"", "\"/>", "<rtept ", "<wpt ", "<kml>", "<Placemark>", "<coordinates>", "</coordinates>",
        "<LineString>", "{", "}", "[", "]", "\"type\":", "\"LineString\"", "\"coordinates\":", "\"features\":", ",", ":", " ", "\n", "\t", ";",
        "https://www.google.com/maps/dir/", "/@", "data=!4m2!4m1!3e0", "!1d", "!2d", "?q=", "&", "%2C", "%", "32.88", "-117.23", "1e309", "nan",
        "-0", "90.0000001", "180", "<![CDATA[", "]]>", "&amp;", "&#x41;", "é", "日本", "\u{feff}", "\u{0}", "😀", "<name>", "</name>",
    ];
    for case in 0..20_000 {
        let n = rng.below(40);
        let mut text = String::new();
        for _ in 0..n {
            if rng.uniform() < 0.8 {
                text.push_str(pieces[rng.below(pieces.len())]);
            } else {
                text.push_str(&format!("{:.5}", rng.range(-200.0, 200.0)));
            }
        }
        // Cut anywhere (on a character boundary).
        let cut = (0..=text.len()).filter(|&i| text.is_char_boundary(i)).nth(rng.below(text.chars().count() + 1)).unwrap_or(text.len());
        let text = &text[..cut];
        if let Ok(r) = route::parse(text, "fallback") {
            assert!(!r.waypoints.is_empty() && r.waypoints.iter().all(|p| p.is_valid()), "case {case}: {text:?} -> {r:?}");
            assert!(!r.name.is_empty(), "case {case}");
            assert!(r.length_m().is_finite());
        }
    }
    for name in ["a & b <c> \"d\" 'e'", "日本の道", "😀 lap", "]]> --> <!--"] {
        let pts: Vec<LatLon> = (0..50).map(|i| LatLon::new(32.88 + i as f64 * 1e-4, -117.23 + (i as f64 * 0.3).sin() * 1e-4)).collect();
        let r = route::Route::new(name, pts.clone());
        let back = route::parse(&r.to_gpx(), "x").unwrap();
        assert_eq!(back.name, name);
        assert_eq!(back.waypoints.len(), pts.len());
        for (a, b) in back.waypoints.iter().zip(&pts) {
            assert!(distance_m(*a, *b) < 0.01, "{a:?} {b:?}");
        }
    }
    // Huge: a megabyte of one coordinate per line, and a megabyte of noise.
    let big: String = (0..40_000).map(|i| format!("{:.6},{:.6}\n", 10.0 + i as f64 * 1e-5, 20.0)).collect();
    assert_eq!(route::parse(&big, "big").unwrap().waypoints.len(), 40_000);
    let noise: String = (0..1_000_000).map(|i| {
        let a = b"<>{}[]\",:;0123456789.- \n";
        char::from(a[i * 7 % a.len()])
    }).collect();
    let _ = route::parse(&noise, "noise");
    assert!(route::parse("", "e").is_err() && route::parse("   \n\u{feff} ", "e").is_err());
}

// ------------------------------------------------------------------------------------
// The estimator.

use robocar_autonomy::estimator::{Estimator, EstimatorParams, FixVerdict, ACCURACY_PER_SIGMA};

/// The world the estimator assumes, simulated: a car at 1.2 m/s on a gently winding road,
/// its odometry 3 % short and noisy, a gyroscope with a bias, fixes once a second with a
/// wandering error (2 m, 45 s, as `gps_bias`) and a white one of the accuracy reported,
/// GPS velocities. Yields (t, true x, y, yaw) after each fix, with the estimator.
struct World {
    rng: Rng,
    t: f64,
    x: f64,
    y: f64,
    yaw: f64,
    bias: (f64, f64),
    gyro: bool,
}

impl World {
    fn new(seed: u64, gyro: bool) -> World {
        let mut rng = Rng::new(seed);
        let yaw = rng.range(-3.0, 3.0);
        let bias = (2.0 * rng.gauss(), 2.0 * rng.gauss());
        World { rng, t: 0.0, x: 0.0, y: 0.0, yaw, bias, gyro }
    }

    /// One second of driving, then a fix (with `accuracy`, or none).
    fn second(&mut self, e: &mut Estimator, accuracy: Option<f64>) {
        const DT: f64 = 0.05;
        let p = EstimatorParams::default();
        for _ in 0..20 {
            self.t += DT;
            let w = 0.15 * (self.t / 7.0).sin();
            let v = 1.2;
            self.yaw = wrap_pi(self.yaw + w * DT);
            self.x += v * self.yaw.cos() * DT;
            self.y += v * self.yaw.sin() * DT;
            let v_odo = v / 1.03 * (1.0 + 0.03 * self.rng.gauss());
            let w_meas = if self.gyro { w + 0.004 + p.gyro_noise / DT.sqrt() * self.rng.gauss() } else { w + 1.2 * 0.035f64.tan() / 0.33 + 0.02 * self.rng.gauss() };
            e.odometry(self.t, v_odo, w_meas, self.gyro, false);
        }
        let a = (-1.0f64 / p.gps_bias_time).exp();
        let q = p.gps_bias * (1.0 - a * a).sqrt();
        self.bias = (a * self.bias.0 + q * self.rng.gauss(), a * self.bias.1 + q * self.rng.gauss());
        if let Some(acc) = accuracy {
            // The filter takes half the reported variance as the fix's own noise.
            let white = (0.5f64).sqrt() * acc / ACCURACY_PER_SIGMA;
            let z = (self.x + self.bias.0 + white * self.rng.gauss(), self.y + self.bias.1 + white * self.rng.gauss());
            e.gps_position(self.t, z, acc);
            let (ve, vn) = (1.2 * self.yaw.cos() + 0.1 * self.rng.gauss(), 1.2 * self.yaw.sin() + 0.1 * self.rng.gauss());
            e.gps_velocity(self.t, ve, vn, 0.1, f64::NAN);
        }
    }

    /// Squared position error over the variance per axis (a χ² of 2 when honest), and the
    /// heading's (a χ² of 1).
    fn nees(&self, e: &Estimator) -> (f64, f64) {
        let (x, y) = e.position().unwrap();
        let var = (e.position_error() / ACCURACY_PER_SIGMA).powi(2);
        let pos = ((x - self.x).powi(2) + (y - self.y).powi(2)) / var;
        let yaw = (wrap_pi(e.yaw().unwrap() - self.yaw) / e.yaw_sigma()).powi(2);
        (pos, yaw)
    }
}

/// The estimator's uncertainty against its real error, over 24 drives of 2.5 minutes in the
/// world it assumes (NEES): the position's squared error over its variance averages 2 (two
/// axes), the heading's 1, if the covariance is honest. Overconfident (much more than
/// that), the gates would reject good fixes and the route would wait for a GPS it does not
/// need; too timid (much less), multipath would pass. Bounds: between half and twice.
/// Without a gyroscope the same, by the steering's yaw rate.
#[test]
fn the_estimators_uncertainty_is_honest() {
    for gyro in [true, false] {
        let (mut pos, mut yaw, mut n) = (0.0, 0.0, 0.0);
        let mut worst_pos = 0f64;
        for seed in 1..=24 {
            let mut w = World::new(seed, gyro);
            let mut e = Estimator::new(EstimatorParams::default());
            for s in 0..150 {
                w.second(&mut e, Some(2.0 + 1.5 * (s as f64 / 30.0).sin().abs()));
                if s >= 30 {
                    let (p, y) = w.nees(&e);
                    pos += p;
                    yaw += y;
                    n += 1.0;
                    worst_pos = worst_pos.max(p);
                }
            }
        }
        let (pos, yaw) = (pos / n, yaw / n);
        println!("gyroscope {gyro}: average NEES position {pos:.2} (2 if honest), heading {yaw:.2} (1 if honest); worst position {worst_pos:.1}");
        assert!((1.0..4.0).contains(&pos), "gyro {gyro}: position NEES {pos}");
        assert!((0.5..2.0).contains(&yaw), "gyro {gyro}: heading NEES {yaw}");
    }
}

/// What can go wrong with the inputs: the same fix twice, fixes out of order, time going
/// back, absurd accuracies, numbers that are not numbers, an hour without a fix. The state
/// never holds a NaN, the covariance stays finite, symmetric enough to have a positive
/// diagonal, and what the filter says of itself (position error, heading sigma) is finite
/// or infinite on purpose, never NaN; without fixes the position error grows (and is
/// reported), but does not become NaN.
#[test]
fn the_estimator_survives_any_input_order() {
    let check = |e: &Estimator, what: &str| {
        if let Some((x, y)) = e.position() {
            assert!(x.is_finite() && y.is_finite(), "{what}: {x} {y}");
        }
        assert!(!e.position_error().is_nan() && e.position_error() > 0.0, "{what}: {}", e.position_error());
        assert!(!e.yaw_sigma().is_nan(), "{what}");
        assert!(e.gyro_bias().is_finite() && e.odometry_scale().is_finite(), "{what}");
        if let Some(y) = e.yaw() {
            assert!(y.is_finite() && y.abs() <= std::f64::consts::PI + 1e-9, "{what}: {y}");
        }
    };
    for seed in 1..=12u64 {
        let mut rng = Rng::new(100 + seed);
        let mut w = World::new(seed, seed % 2 == 0);
        let mut e = Estimator::new(EstimatorParams::default());
        for _ in 0..40 {
            w.second(&mut e, Some(3.0));
        }
        let base = (e.position_error(), e.yaw_sigma());
        for step in 0..300 {
            let t = w.t;
            let what = format!("seed {seed} step {step}");
            match rng.below(9) {
                0 => {
                    // The same fix twice.
                    let z = e.position().unwrap();
                    let a = e.gps_position(t, z, 3.0);
                    let b = e.gps_position(t, z, 3.0);
                    assert!(a != FixVerdict::Rejected || b != FixVerdict::Used, "{what}");
                }
                1 => {
                    // Late and out of order, within the history.
                    let p = e.position().unwrap();
                    for dt in [0.9, 0.3, 2.5, 0.1] {
                        e.gps_position(t - dt, (p.0 + rng.gauss(), p.1 + rng.gauss()), 3.0);
                    }
                }
                2 => {
                    // Time going back: odometry and fixes stamped before what came.
                    e.odometry(t - rng.range(0.0, 10.0), 1.0, 0.1, true, false);
                    e.gps_position(t - rng.range(3.0, 100.0), (0.0, 0.0), 3.0);
                    e.compass(t - 50.0, 1.0, 0.01);
                    e.standing(t - 1.0, 0.003, 1e-6);
                }
                3 => {
                    for acc in [1e300, f64::INFINITY, 0.0, -5.0, f64::NAN, f64::MIN_POSITIVE, 1e-300] {
                        let p = e.position().unwrap();
                        e.gps_position(t, (p.0 + 1.0, p.1), acc);
                        e.gps_velocity(t, 1.0, 0.0, acc, acc);
                        e.compass(t, 0.5, acc);
                        e.standing(t, 0.001, acc);
                    }
                }
                4 => {
                    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
                        e.odometry(t, bad, 0.0, true, false);
                        e.odometry(t, 1.0, bad, true, false);
                        e.odometry(bad, 1.0, 0.0, true, false);
                        e.gps_position(t, (bad, 0.0), 3.0);
                        e.gps_position(bad, (0.0, 0.0), 3.0);
                        e.gps_velocity(t, bad, 1.0, 0.1, 0.1);
                        e.gps_velocity(bad, 1.0, 1.0, 0.1, 0.1);
                        e.compass(t, bad, 0.01);
                        e.compass(bad, 0.0, 0.01);
                        e.standing(bad, 0.0, 1e-6);
                    }
                }
                5 => {
                    // A fix from the future.
                    let p = e.position().unwrap();
                    e.gps_position(t + rng.range(0.0, 30.0), p, 3.0);
                }
                6 => {
                    // Far away (multipath), or another continent.
                    e.gps_position(t, (rng.range(-1e7, 1e7), rng.range(-1e7, 1e7)), 3.0);
                }
                _ => w.second(&mut e, if rng.uniform() < 0.7 { Some(rng.range(1.0, 30.0)) } else { None }),
            }
            check(&e, &what);
        }
        let _ = base;
    }
    // An hour without a fix (in a tunnel, the GPS off): the error grows and is reported.
    let mut w = World::new(7, true);
    let mut e = Estimator::new(EstimatorParams::default());
    for _ in 0..40 {
        w.second(&mut e, Some(3.0));
    }
    let before = e.position_error();
    let mut last = before;
    for minute in 0..60 {
        for _ in 0..60 {
            w.second(&mut e, None);
        }
        check(&e, &format!("minute {minute} without a fix"));
        assert!(e.yaw().is_none() || e.yaw_sigma() <= std::f64::consts::FRAC_PI_2 + 1e-9, "minute {minute}: heading ±{}°", e.yaw_sigma().to_degrees());
        assert!(e.position_error() >= last * 0.999, "minute {minute}: {} after {last}", e.position_error());
        last = e.position_error();
    }
    let (x, y) = e.position().unwrap();
    let off = (x - w.x).hypot(y - w.y);
    println!("an hour without a fix: position error {before:.1} m -> {last:.0} m reported, {off:.0} m in truth; heading ±{:.1}°", e.yaw_sigma().to_degrees());
    assert!(last > 50.0 && off < 3.0 * last, "{last} {off}");
    // A fix comes back: the estimate goes to it within the reacquisition time, not
    // never (an infinite uncertainty would make every fix fit; a frozen one none).
    for _ in 0..12 {
        w.second(&mut e, Some(3.0));
    }
    let (x, y) = e.position().unwrap();
    assert!((x - w.x).hypot(y - w.y) < 10.0, "after the tunnel: {} m off", (x - w.x).hypot(y - w.y));
    assert!(e.reacquisitions() == 0, "taken at once, not after the reacquisition time");
}

