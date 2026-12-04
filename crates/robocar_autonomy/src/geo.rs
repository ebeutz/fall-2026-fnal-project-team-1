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
            (p.lon - self.origin.lon) * self.m_per_deg_lon,
            (p.lat - self.origin.lat) * self.m_per_deg_lat,
        )
    }

    pub fn to_global(&self, x: f64, y: f64) -> LatLon {
        LatLon::new(
            self.origin.lat + y / self.m_per_deg_lat,
            self.origin.lon + x / self.m_per_deg_lon.max(1e-9),
        )
    }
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
}
