//! WGS84 positions and a local east-north plane for steering.

/// A position in degrees (WGS84).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LatLon {
    pub lat: f64,
    pub lon: f64,
}

impl LatLon {
    pub fn new(lat: f64, lon: f64) -> Self {
        LatLon { lat, lon }
    }

    /// Finite and in range. (0, 0) is rejected too: it is what receivers and exporters
    /// emit for "no position", never a place a robocar drives to.
    pub fn is_valid(&self) -> bool {
        self.lat.is_finite()
            && self.lon.is_finite()
            && self.lat.abs() <= 90.0
            && self.lon.abs() <= 180.0
            && !(self.lat == 0.0 && self.lon == 0.0)
    }
}

const EARTH_RADIUS_M: f64 = 6_371_008.8;

/// Great-circle distance (haversine), metres.
pub fn distance_m(a: LatLon, b: LatLon) -> f64 {
    let (p1, p2) = (a.lat.to_radians(), b.lat.to_radians());
    let dp = p2 - p1;
    let dl = (b.lon - a.lon).to_radians();
    let h = (dp / 2.0).sin().powi(2) + p1.cos() * p2.cos() * (dl / 2.0).sin().powi(2);
    2.0 * EARTH_RADIUS_M * h.sqrt().min(1.0).asin()
}

/// Initial bearing from `a` to `b`, degrees clockwise from north in [0, 360).
pub fn bearing_deg(a: LatLon, b: LatLon) -> f64 {
    let (p1, p2) = (a.lat.to_radians(), b.lat.to_radians());
    let dl = (b.lon - a.lon).to_radians();
    let y = dl.sin() * p2.cos();
    let x = p1.cos() * p2.sin() - p1.sin() * p2.cos() * dl.cos();
    (y.atan2(x).to_degrees() + 360.0) % 360.0
}

/// Compass course (degrees clockwise from north) to ENU yaw (radians counter-clockwise
/// from east), and back.
pub fn course_to_yaw(course_deg: f64) -> f64 {
    crate::wrap_pi(std::f64::consts::FRAC_PI_2 - course_deg.to_radians())
}

pub fn yaw_to_course(yaw: f64) -> f64 {
    ((std::f64::consts::FRAC_PI_2 - yaw).to_degrees() % 360.0 + 360.0) % 360.0
}

/// A local tangent plane around `origin`: x east, y north, metres. Within the few
/// kilometres a robocar drives, the error is far below GPS noise.
#[derive(Clone, Copy, Debug)]
pub struct LocalFrame {
    pub origin: LatLon,
    m_per_deg_lat: f64,
    m_per_deg_lon: f64,
}

impl LocalFrame {
    pub fn new(origin: LatLon) -> Self {
        let p = origin.lat.to_radians();
        LocalFrame {
            origin,
            m_per_deg_lat: 111_132.92 - 559.82 * (2.0 * p).cos() + 1.175 * (4.0 * p).cos(),
            m_per_deg_lon: 111_412.84 * p.cos() - 93.5 * (3.0 * p).cos(),
        }
    }

    pub fn to_local(&self, p: LatLon) -> (f64, f64) {
        (
            wrap_deg(p.lon - self.origin.lon) * self.m_per_deg_lon,
            (p.lat - self.origin.lat) * self.m_per_deg_lat,
        )
    }

    pub fn to_global(&self, x: f64, y: f64) -> LatLon {
        LatLon::new(
            self.origin.lat + y / self.m_per_deg_lat,
            wrap_deg(self.origin.lon + x / self.m_per_deg_lon.max(1e-9)),
        )
    }
}

/// Degrees of longitude wrapped to [-180, 180). Across the 180th meridian (Fiji,
/// Chukotka) two points 100 m apart differ by 359.999° of longitude: unwrapped, the local
/// plane put them 40 000 km apart and the car steered for the far side of the earth.
fn wrap_deg(d: f64) -> f64 {
    if (-180.0..180.0).contains(&d) {
        return d;
    }
    (d + 180.0).rem_euclid(360.0) - 180.0
}

#[cfg(test)]
mod tests {
    use super::*;

    // Two points on the UCSD campus, about 158 m apart.
    const A: LatLon = LatLon { lat: 32.88010, lon: -117.23400 };
    const B: LatLon = LatLon { lat: 32.88100, lon: -117.23270 };

    #[test]
    fn local_frame_matches_haversine() {
        let f = LocalFrame::new(A);
        let (x, y) = f.to_local(B);
        let d = distance_m(A, B);
        assert!((x.hypot(y) - d).abs() < 0.05, "{} vs {d}", x.hypot(y));
        let back = f.to_global(x, y);
        assert!(distance_m(back, B) < 1e-6);
        assert!(x > 0.0 && y > 0.0);
    }

    #[test]
    fn bearings_and_yaw() {
        let north = LatLon::new(A.lat + 0.001, A.lon);
        assert!(bearing_deg(A, north) < 0.01 || bearing_deg(A, north) > 359.99);
        let east = LatLon::new(A.lat, A.lon + 0.001);
        assert!((bearing_deg(A, east) - 90.0).abs() < 0.01);
        assert!(course_to_yaw(90.0).abs() < 1e-9); // east
        assert!((course_to_yaw(0.0) - std::f64::consts::FRAC_PI_2).abs() < 1e-9); // north
        assert!((yaw_to_course(course_to_yaw(237.0)) - 237.0).abs() < 1e-9);
    }

    #[test]
    fn validity() {
        assert!(A.is_valid());
        assert!(!LatLon::new(0.0, 0.0).is_valid());
        assert!(!LatLon::new(f64::NAN, 1.0).is_valid());
        assert!(!LatLon::new(91.0, 1.0).is_valid());
    }

    /// A route across the 180th meridian is as long in the local plane as on the earth,
    /// and comes back to the same longitudes.
    #[test]
    fn across_the_antimeridian() {
        let a = LatLon::new(-16.78, 179.9995);
        let b = LatLon::new(-16.78, -179.9995);
        let d = distance_m(a, b);
        assert!((d - 106.5).abs() < 1.0, "{d}");
        for origin in [a, b, LatLon::new(-16.78, 179.0), LatLon::new(-16.78, -179.0)] {
            let f = LocalFrame::new(origin);
            let (pa, pb) = (f.to_local(a), f.to_local(b));
            let local = (pa.0 - pb.0).hypot(pa.1 - pb.1);
            assert!((local - d).abs() < 0.01 * d, "origin {origin:?}: {local} vs {d}");
            // East is east: b is east of a.
            assert!(pb.0 > pa.0, "{pa:?} {pb:?}");
            for p in [a, b] {
                let (x, y) = f.to_local(p);
                let back = f.to_global(x, y);
                assert!(back.is_valid() && distance_m(back, p) < 1e-3, "{p:?} -> {back:?}");
            }
        }
        // Points either side of the meridian in degrees off by whole turns are the same.
        let f = LocalFrame::new(a);
        let (x1, _) = f.to_local(LatLon::new(-16.78, -179.9995));
        let (x2, _) = f.to_local(LatLon::new(-16.78, 180.0005));
        assert!((x1 - x2).abs() < 1e-6, "{x1} {x2}");
        // Bearings across it too.
        assert!((bearing_deg(a, b) - 90.0).abs() < 0.01);
        assert!((bearing_deg(b, a) - 270.0).abs() < 0.01);
    }

    /// Near the poles the plane still works for a car's few hundred metres (11 km from the
    /// pole: within 1 %); at the pole itself it is useless but never NaN.
    #[test]
    fn near_and_at_the_poles() {
        for lat in [89.9, -89.9, 80.0] {
            let o = LatLon::new(lat, 10.0);
            let f = LocalFrame::new(o);
            // A 100 m square around the origin.
            for (x, y) in [(100.0, 0.0), (100.0, 100.0), (0.0, 100.0), (-100.0, -100.0)] {
                let p = f.to_global(x, y);
                assert!(p.is_valid(), "{p:?}");
                let d = distance_m(o, p);
                assert!((d - f64::hypot(x, y)).abs() < 0.01 * d, "lat {lat}, ({x}, {y}): {d}");
            }
        }
        for lat in [90.0, -90.0] {
            let f = LocalFrame::new(LatLon::new(lat, 0.0));
            let (x, y) = f.to_local(LatLon::new(lat - 0.001, 90.0));
            assert!(x.is_finite() && y.is_finite());
            let p = f.to_global(5.0, -5.0);
            assert!(p.lat.is_finite() && p.lon.is_finite() && p.lon.abs() <= 180.0, "{p:?}");
        }
    }

    #[test]
    fn numbers_that_are_not_numbers() {
        let nan = LatLon::new(f64::NAN, f64::NAN);
        // Not a number is never near: half the earth away (`min` drops the NaN), which
        // every distance check refuses.
        assert!(!(distance_m(A, nan) <= 1e6), "{}", distance_m(A, nan));
        assert!(!nan.is_valid() && !LatLon::new(1.0, f64::INFINITY).is_valid() && !LatLon::new(-90.0001, 0.0).is_valid());
        assert!(LatLon::new(-90.0, -180.0).is_valid() && LatLon::new(0.0, 1e-9).is_valid());
        let f = LocalFrame::new(A);
        let (x, y) = f.to_local(nan);
        assert!(x.is_nan() && y.is_nan());
        assert!(!f.to_global(f64::NAN, 0.0).is_valid());
        // Opposite sides of the earth: half its circumference, not NaN (the haversine's
        // argument is kept within its domain).
        let far = distance_m(LatLon::new(10.0, 20.0), LatLon::new(-10.0, -160.0));
        assert!((far - std::f64::consts::PI * 6_371_008.8).abs() < 1.0, "{far}");
        for c in [0.0, 359.999, 360.0, -0.001, 720.0] {
            let y = course_to_yaw(c);
            assert!(y.abs() <= std::f64::consts::PI + 1e-12);
            assert!((0.0..360.0).contains(&yaw_to_course(y)));
        }
        assert!(course_to_yaw(f64::NAN).is_nan() && yaw_to_course(f64::NAN).is_nan());
    }
}
