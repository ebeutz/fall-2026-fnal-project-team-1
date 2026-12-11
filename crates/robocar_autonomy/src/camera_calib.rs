//! The colour camera's geometry: where it sits, where it points and how wide it sees, and
//! where a pixel with a known depth is in the car frame. The car frame has its origin on
//! the rear axle, x forward, y left (see `lidar`).

/// The camera's calibration. Angles in degrees, distances in metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CameraCalibration {
    /// Horizontal field of view of the colour image.
    pub hfov_deg: f64,
    /// Where the optical axis points: + = left of straight ahead.
    pub yaw_deg: f64,
    /// Camera position ahead of the rear axle.
    pub x: f64,
    /// Camera height above the ground.
    pub height: f64,
    /// Tilt: + = looking down.
    pub pitch_deg: f64,
    /// Above 0 once height and pitch are known: `ground_depth` and `vision::cone_on_floor`
    /// only trust them then.
    pub ground_fits: usize,
}

impl CameraCalibration {
    /// Configured values, height and pitch not yet known (`ground_fits` 0).
    pub fn configured(hfov_deg: f64, x: f64, height: f64, pitch_deg: f64) -> CameraCalibration {
        CameraCalibration { hfov_deg, yaw_deg: 0.0, x, height, pitch_deg, ground_fits: 0 }
    }

    /// Focal length divided by the image width.
    pub fn focal_n(&self) -> f64 {
        focal_n(self.hfov_deg.to_radians())
    }

    /// Focal length in pixels for an image `width` pixels wide.
    pub fn focal_px(&self, width: u32) -> f64 {
        self.focal_n() * width as f64
    }

    /// Bearing in the car frame (rad, + = left) of image column `u`.
    pub fn bearing(&self, u: f64, width: u32) -> f64 {
        self.yaw_deg.to_radians() + ((width as f64 / 2.0 - u) / self.focal_px(width)).atan()
    }

    /// Car-frame (x, y) of the point at pixel (u, v) with depth `z` (m, along the optical
    /// axis).
    pub fn to_car(&self, u: f64, v: f64, z: f64, width: u32, height: u32) -> (f64, f64) {
        let w = width as f64;
        project(self.focal_n(), self.yaw_deg.to_radians(), self.x, self.pitch_deg.to_radians(), (u - w / 2.0) / w, (v - height as f64 / 2.0) / w, z)
    }

    /// Car-frame (x, y, height above the ground) of the point at pixel (u, v) with depth `z`.
    pub fn to_car_3d(&self, u: f64, v: f64, z: f64, width: u32, height: u32) -> (f64, f64, f64) {
        let w = width as f64;
        let (un, vn) = ((u - w / 2.0) / w, (v - height as f64 / 2.0) / w);
        let (x, y) = project(self.focal_n(), self.yaw_deg.to_radians(), self.x, self.pitch_deg.to_radians(), un, vn, z);
        let th = self.pitch_deg.to_radians();
        // up = -Y cos(th) - Z sin(th), relative to the camera.
        (x, y, self.height - vn * z / self.focal_n() * th.cos() - z * th.sin())
    }

    /// Depth (m, along the optical axis) of a point on the ground seen at row `v`: for
    /// the bottom of an object's box. None above the horizon or when height and tilt are
    /// not known (`ground_fits` 0).
    pub fn ground_depth(&self, v: f64, width: u32, height: u32) -> Option<f64> {
        if self.ground_fits == 0 {
            return None;
        }
        let vn = (v - height as f64 / 2.0) / (self.focal_n() * width as f64);
        let th = self.pitch_deg.to_radians();
        // up = -Y cos(th) - Z sin(th) with Y = vn z, Z = z; the ground is at up = -height.
        let den = vn * th.cos() + th.sin();
        (den > 0.02).then(|| self.height / den).filter(|z| *z < 30.0)
    }
}

fn focal_n(hfov: f64) -> f64 {
    0.5 / (hfov / 2.0).tan()
}

/// Car-frame (x, y) of a pixel at normalised offsets (un, vn) from the image centre
/// (divided by the image width) with optical-axis depth z, for a camera with normalised
/// focal length `fnorm`, yaw `yaw` (rad, + = left), position `cam_x` and pitch `pitch`
/// (rad, + = down).
fn project(fnorm: f64, yaw: f64, cam_x: f64, pitch: f64, un: f64, vn: f64, z: f64) -> (f64, f64) {
    // Camera coordinates: X right, Y down, Z forward.
    let (xc, yc) = (un * z / fnorm, vn * z / fnorm);
    let forward = z * pitch.cos() - yc * pitch.sin();
    let left = -xc;
    let (s, c) = yaw.sin_cos();
    (cam_x + forward * c - left * s, forward * s + left * c)
}

#[cfg(test)]
mod tests {
    use super::*;

    const W: u32 = 640;
    const H: u32 = 400;

    fn truth() -> CameraCalibration {
        CameraCalibration { hfov_deg: 62.0, yaw_deg: 3.0, x: 0.33, height: 0.22, pitch_deg: 9.0, ground_fits: 1 }
    }

    /// The image column and depth at which a camera with calibration `c` sees the car-frame
    /// point (x, y) at the height of the image's centre row.
    fn observe(c: &CameraCalibration, x: f64, y: f64) -> (f64, f64) {
        let (dx, dy) = (x - c.x, y);
        let yaw = c.yaw_deg.to_radians();
        let (fwd, left) = (dx * yaw.cos() + dy * yaw.sin(), -dx * yaw.sin() + dy * yaw.cos());
        // Centre row: vn = 0, so forward = z cos(pitch).
        let z = fwd / c.pitch_deg.to_radians().cos();
        let u = W as f64 / 2.0 - left / z * c.focal_px(W);
        (u, z)
    }

    #[test]
    fn projection_round_trips() {
        let c = truth();
        let (u, z) = observe(&c, 2.5, -0.6);
        let (x, y) = c.to_car(u, H as f64 / 2.0, z, W, H);
        assert!((x - 2.5).abs() < 1e-9 && (y + 0.6).abs() < 1e-9, "{x} {y}");
        assert!((c.bearing(W as f64 / 2.0, W) - 3f64.to_radians()).abs() < 1e-12);
    }

    #[test]
    fn ground_depth_needs_height_and_pitch() {
        let configured = CameraCalibration::configured(69.0, 0.4, 0.15, 0.0);
        assert_eq!(configured.ground_depth(380.0, W, H), None);
        let cal = CameraCalibration { height: 0.203, pitch_deg: 10.0, ground_fits: 1, ..configured };
        // The bottom row of the image is close, the horizon has no ground.
        let near = cal.ground_depth(399.0, W, H).unwrap();
        assert!(near > 0.25 && near < 0.6, "{near}");
        let f = cal.focal_px(W);
        let horizon = H as f64 / 2.0 - f * 10f64.to_radians().tan();
        assert_eq!(cal.ground_depth(horizon - 5.0, W, H), None);
    }
}
