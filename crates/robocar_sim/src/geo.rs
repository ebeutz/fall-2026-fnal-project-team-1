//! Where the simulated world is on Earth: a geodetic anchor that ties the world's metric
//! east-north plane (x east, y north) to WGS84 latitude and longitude.
//!
//! Written from the WGS84 ellipsoid definition (NIMA TR8350.2: a = 6378137 m,
//! 1/f = 298.257223563), not from the repo's `robocar_autonomy::geo`, so a test can compare
//! the two.

/// WGS84 semi-major axis, m.
pub const WGS84_A: f64 = 6_378_137.0;
/// WGS84 flattening.
pub const WGS84_F: f64 = 1.0 / 298.257_223_563;

/// Radii of curvature at latitude `lat` (rad): `(meridional M, prime vertical N)` in m.
pub fn radii(lat: f64) -> (f64, f64) {
    let e2 = WGS84_F * (2.0 - WGS84_F);
    let s2 = lat.sin().powi(2);
    let w = (1.0 - e2 * s2).sqrt();
    (WGS84_A * (1.0 - e2) / (w * w * w), WGS84_A / w)
}

/// The world origin on Earth.
#[derive(Debug, Clone, Copy, PartialEq, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct GeoAnchor {
    /// Latitude and longitude of world (0, 0), degrees.
    pub lat: f64,
    pub lon: f64,
    /// Height of the ground above mean sea level, m.
    pub alt_msl: f64,
    /// Geoid separation there, m (ellipsoid height = MSL height + separation).
    pub geoid_sep: f64,
}

impl Default for GeoAnchor {
    /// A car park on the UCSD campus.
    fn default() -> Self {
        GeoAnchor { lat: 32.881_20, lon: -117.235_40, alt_msl: 110.0, geoid_sep: -34.5 }
    }
}

impl GeoAnchor {
    /// Latitude and longitude (degrees) of the world point (x east, y north), metres.
    pub fn to_latlon(&self, x: f64, y: f64) -> (f64, f64) {
        let lat0 = self.lat.to_radians();
        let (m0, _) = radii(lat0);
        // One refinement with the radius at the middle latitude keeps the error below a
        // millimetre over a kilometre.
        let lat1 = lat0 + y / m0;
        let (mm, nm) = radii((lat0 + lat1) / 2.0);
        let lat = lat0 + y / mm;
        let mid = (lat0 + lat) / 2.0;
        let lon = self.lon.to_radians() + x / (nm * mid.cos());
        (lat.to_degrees(), lon.to_degrees())
    }

    /// World coordinates (x east, y north) of a latitude and longitude in degrees.
    pub fn to_local(&self, lat: f64, lon: f64) -> (f64, f64) {
        let (lat0, lat) = (self.lat.to_radians(), lat.to_radians());
        let mid = (lat0 + lat) / 2.0;
        let (mm, nm) = radii(mid);
        ((lon.to_radians() - self.lon.to_radians()) * nm * mid.cos(), (lat - lat0) * mm)
    }
}

/// Compass course (degrees clockwise from north, [0, 360)) of an east-north velocity.
pub fn course_deg(east: f64, north: f64) -> f64 {
    let c = east.atan2(north).to_degrees();
    if c < 0.0 {
        c + 360.0
    } else {
        c
    }
}

/// World yaw (rad, counter-clockwise from east) of a compass heading in degrees.
pub fn heading_to_yaw(heading_deg: f64) -> f64 {
    crate::geom::wrap_pi((90.0 - heading_deg).to_radians())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn radii_at_equator_and_pole() {
        let (m, n) = radii(0.0);
        assert!((n - WGS84_A).abs() < 1e-6);
        assert!((m - 6_335_439.327).abs() < 0.01, "{m}"); // a(1-e^2)
        let (m, n) = radii(std::f64::consts::FRAC_PI_2);
        assert!((m - n).abs() < 1e-3);
        assert!((n - 6_399_593.626).abs() < 0.01, "{n}"); // a / sqrt(1-e^2)
    }

    #[test]
    fn round_trip() {
        let a = GeoAnchor::default();
        for &(x, y) in &[(0.0, 0.0), (10.0, -3.0), (-250.0, 400.0), (1000.0, 1000.0)] {
            let (lat, lon) = a.to_latlon(x, y);
            let (bx, by) = a.to_local(lat, lon);
            assert!((bx - x).abs() < 1e-4 && (by - y).abs() < 1e-4, "{x},{y} -> {bx},{by}");
        }
        let (lat, lon) = a.to_latlon(0.0, 100.0);
        assert!(lat > a.lat && (lon - a.lon).abs() < 1e-12);
        let (lat, lon) = a.to_latlon(100.0, 0.0);
        assert!(lon > a.lon && (lat - a.lat).abs() < 1e-12);
    }

    #[test]
    fn metres_per_degree_at_san_diego() {
        // One arc-minute of latitude is about a nautical mile.
        let a = GeoAnchor::default();
        let (_, y) = a.to_local(a.lat + 1.0 / 60.0, a.lon);
        assert!((y - 1848.4).abs() < 1.0, "{y}");
        let (x, _) = a.to_local(a.lat, a.lon + 1.0 / 60.0);
        assert!((x - 1852.0 * a.lat.to_radians().cos()).abs() < 5.0, "{x}");
    }

    /// The simulator's east-north plane and the navigator's must agree, or a route the
    /// simulator lays out in metres would be somewhere else for the car.
    #[test]
    fn agrees_with_the_navigators_local_frame() {
        use robocar_autonomy::geo::{distance_m, LatLon, LocalFrame};
        let a = GeoAnchor::default();
        let frame = LocalFrame::new(LatLon::new(a.lat, a.lon));
        for &(x, y) in &[(30.0, 0.0), (0.0, 30.0), (-120.0, 80.0), (300.0, -300.0)] {
            let (lat, lon) = a.to_latlon(x, y);
            let (nx, ny) = frame.to_local(LatLon::new(lat, lon));
            let d = (x - nx).hypot(y - ny);
            assert!(d < 0.002 * x.hypot(y).max(1.0), "({x},{y}) vs navigator ({nx},{ny})");
            // And with the great-circle distance the route code reports (a sphere: 0.3 %).
            let hav = distance_m(LatLon::new(a.lat, a.lon), LatLon::new(lat, lon));
            assert!((hav - x.hypot(y)).abs() < 0.004 * x.hypot(y), "{hav}");
        }
    }

    #[test]
    fn courses_and_headings() {
        assert!((course_deg(0.0, 1.0) - 0.0).abs() < 1e-9);
        assert!((course_deg(1.0, 0.0) - 90.0).abs() < 1e-9);
        assert!((course_deg(-1.0, 0.0) - 270.0).abs() < 1e-9);
        assert!((heading_to_yaw(90.0)).abs() < 1e-12, "east is yaw 0");
        assert!((heading_to_yaw(0.0) - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        assert!((heading_to_yaw(180.0) + std::f64::consts::FRAC_PI_2).abs() < 1e-12);
    }
}
