//! Geometry that ties the phone's sensors to the camera image: where "up" is, how far the
//! back camera looks down, the yaw rate about the vertical, which way to turn the camera
//! buffer, and the field of view of the upright image.
//!
//! Android's sensor frame: x to the right of the screen, y to the top of the screen, z out of
//! the screen, in the phone's natural (portrait) orientation. The accelerometer at rest reads
//! +9.81 along the upward direction (flat face-up gives z = +9.81), and the gyroscope's rates
//! are counter-clockwise positive about each axis (right-hand rule).

/// Unit vector pointing up, in the device frame, from a (low-passed) accelerometer or gravity
/// reading. None when the reading is too small to have a direction (free fall, no data).
pub fn up_vector(g: [f64; 3]) -> Option<[f64; 3]> {
    let n = (g[0] * g[0] + g[1] * g[1] + g[2] * g[2]).sqrt();
    if !n.is_finite() || n < 1.0 {
        return None;
    }
    Some([g[0] / n, g[1] / n, g[2] / n])
}

/// How far below the horizon the back camera looks, in degrees (down positive). The back
/// camera looks along the device's -z, so its downward component is up·z: flat face-up
/// gives +90 (looking at the floor), upright gives 0, face-down gives -90.
pub fn camera_pitch_deg(up: [f64; 3]) -> f64 {
    up[2].clamp(-1.0, 1.0).asin().to_degrees()
}

/// Rotation rate about the vertical, counter-clockwise seen from above positive (rad/s): the
/// gyro vector projected on the up vector. Correct whatever way the phone is mounted.
pub fn yaw_rate(gyro: [f64; 3], up: [f64; 3]) -> f64 {
    gyro[0] * up[0] + gyro[1] * up[1] + gyro[2] * up[2]
}

/// How many degrees past the 45° boundary the phone must turn before the orientation flips,
/// so a phone mounted near a diagonal does not flicker between two orientations.
const HYSTERESIS_DEG: f64 = 15.0;

/// The phone's rotation from its natural orientation, clockwise in degrees (0, 90, 180, 270),
/// as Android's OrientationEventListener defines it: 90 means the left edge is on top. `prev`
/// is the previous answer: it is kept while the phone lies too flat to say (the screen within
/// about 27° of horizontal) and until the phone turns 15° past a diagonal.
pub fn device_orientation(prev: u32, up: [f64; 3]) -> u32 {
    let (x, y, z) = (up[0], up[1], up[2]);
    if 4.0 * (x * x + y * y) < z * z {
        return prev;
    }
    // OrientationEventListener: orientation = 90 - atan2(-Y, X) with (X, Y) = -(ax, ay).
    let angle = (90.0 - y.atan2(-x).to_degrees()).rem_euclid(360.0);
    let diff = (angle - prev as f64 + 180.0).rem_euclid(360.0) - 180.0;
    if diff.abs() <= 45.0 + HYSTERESIS_DEG {
        return prev;
    }
    ((angle / 90.0).round() as u32 % 4) * 90
}

/// The clockwise rotation (0, 90, 180, 270) that makes the back camera's buffer upright: the
/// Camera2 JPEG-orientation formula for a back camera, (SENSOR_ORIENTATION + device
/// orientation) mod 360.
pub fn image_rotation(sensor_orientation: i32, device_orientation: u32) -> u32 {
    let so = ((sensor_orientation as f64 / 90.0).round() as i64 * 90).rem_euclid(360) as u32;
    (so + device_orientation) % 360
}

/// What the camera says about its optics, enough for the field of view of a stream.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LensGeometry {
    /// LENS_INFO_AVAILABLE_FOCAL_LENGTHS[0], mm.
    pub focal_mm: f64,
    /// SENSOR_INFO_PHYSICAL_SIZE: the full pixel array, mm.
    pub physical_mm: (f64, f64),
    /// SENSOR_INFO_PIXEL_ARRAY_SIZE, pixels.
    pub pixel_array: (f64, f64),
    /// Width and height of SENSOR_INFO_ACTIVE_ARRAY_SIZE, pixels.
    pub active: (f64, f64),
}

impl LensGeometry {
    /// Horizontal field of view in degrees of a `stream` (width, height in the sensor's own
    /// orientation) once rotated clockwise by `rotation`. Camera2 fills a stream from the
    /// largest centred region of the active array with the stream's aspect ratio, so a 4:3
    /// stream from a 16:9 sensor loses some width (and the other way round some height).
    pub fn hfov_deg(&self, stream: (u32, u32), rotation: u32) -> Option<f64> {
        let (sw, sh) = (stream.0 as f64, stream.1 as f64);
        let (aw, ah) = self.active;
        if !(self.focal_mm > 0.0 && sw > 0.0 && sh > 0.0 && aw > 0.0 && ah > 0.0) {
            return None;
        }
        if !(self.pixel_array.0 > 0.0 && self.pixel_array.1 > 0.0) {
            return None;
        }
        let (used_w, used_h) = if sw / sh >= aw / ah { (aw, aw * sh / sw) } else { (ah * sw / sh, ah) };
        let mm_w = used_w * self.physical_mm.0 / self.pixel_array.0;
        let mm_h = used_h * self.physical_mm.1 / self.pixel_array.1;
        let across = if rotation % 180 == 90 { mm_h } else { mm_w };
        let fov = 2.0 * (across / (2.0 * self.focal_mm)).atan();
        (fov.is_finite() && across > 0.0).then(|| fov.to_degrees())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const G: f64 = 9.81;

    /// The up vector of an accelerometer reading in any scale (unit vectors included).
    fn up(x: f64, y: f64, z: f64) -> [f64; 3] {
        up_vector([x * G, y * G, z * G]).unwrap()
    }

    #[test]
    fn pitch_cases() {
        // Flat face-up: the back camera looks at the floor.
        assert!((camera_pitch_deg(up(0.0, 0.0, G)) - 90.0).abs() < 1e-9);
        // Upright portrait or landscape: level.
        assert!(camera_pitch_deg(up(0.0, G, 0.0)).abs() < 1e-9);
        assert!(camera_pitch_deg(up(-G, 0.0, 0.0)).abs() < 1e-9);
        // Upright but the top leaning back 10° (screen tilted up): the camera looks 10° down.
        let t = 10f64.to_radians();
        assert!((camera_pitch_deg(up(0.0, G * t.cos(), G * t.sin())) - 10.0).abs() < 1e-9);
        // Leaning forward: looking up.
        assert!((camera_pitch_deg(up(0.0, G * t.cos(), -G * t.sin())) + 10.0).abs() < 1e-9);
        assert!(up_vector([0.0, 0.0, 0.1]).is_none());
    }

    #[test]
    fn yaw_rate_about_up() {
        // Flat face-up, turning counter-clockwise seen from above: +z rotation.
        assert!((yaw_rate([0.0, 0.0, 0.5], up(0.0, 0.0, G)) - 0.5).abs() < 1e-12);
        // Portrait upright: the vertical is the device's y axis.
        assert!((yaw_rate([0.1, 0.5, 0.2], up(0.0, G, 0.0)) - 0.5).abs() < 1e-12);
        // Landscape, left edge on top (up = -x): CCW from above is a -x rotation.
        assert!((yaw_rate([-0.3, 0.0, 0.0], up(-G, 0.0, 0.0)) - 0.3).abs() < 1e-12);
        // Tilted 30° back from portrait: the projection keeps only the vertical part.
        let t = 30f64.to_radians();
        let u = up(0.0, t.cos(), t.sin());
        let w = [0.0, 0.4 * t.cos(), 0.4 * t.sin()];
        assert!((yaw_rate(w, u) - 0.4).abs() < 1e-12);
    }

    #[test]
    fn orientation_of_each_edge() {
        assert_eq!(device_orientation(0, up(0.0, G, 0.0)), 0); // portrait
        assert_eq!(device_orientation(0, up(-G, 0.0, 0.0)), 90); // left edge on top
        assert_eq!(device_orientation(0, up(0.0, -G, 0.0)), 180); // upside down
        assert_eq!(device_orientation(0, up(G, 0.0, 0.0)), 270); // right edge on top
        assert_eq!(device_orientation(90, up(0.0, G, 0.0)), 0);
        // Tilted back towards the sky but still clearly upright.
        assert_eq!(device_orientation(90, up(0.0, 0.6, 0.8)), 0);
    }

    #[test]
    fn orientation_hysteresis_and_flat() {
        let at = |deg: f64| {
            // The device orientation angle `deg` (clockwise), as an up vector.
            let r = deg.to_radians();
            up(-r.sin(), r.cos(), 0.0)
        };
        assert_eq!(device_orientation(0, at(50.0)), 0);
        assert_eq!(device_orientation(0, at(59.0)), 0);
        assert_eq!(device_orientation(0, at(61.0)), 90);
        assert_eq!(device_orientation(90, at(40.0)), 90);
        assert_eq!(device_orientation(90, at(29.0)), 0);
        assert_eq!(device_orientation(0, at(-50.0)), 0);
        assert_eq!(device_orientation(0, at(-61.0)), 270);
        assert_eq!(device_orientation(270, at(10.0)), 0);
        // Lying flat: keep what we had.
        assert_eq!(device_orientation(90, up(0.0, 0.3, 1.0)), 90);
        assert_eq!(device_orientation(180, up(0.1, 0.0, -1.0)), 180);
    }

    #[test]
    fn rotation_for_a_typical_back_camera() {
        // Most back cameras have SENSOR_ORIENTATION 90: portrait needs a quarter turn
        // clockwise, landscape with the left edge on top needs a half turn, and landscape
        // with the right edge on top (the "camera app" landscape) needs none.
        assert_eq!(image_rotation(90, 0), 90);
        assert_eq!(image_rotation(90, 90), 180);
        assert_eq!(image_rotation(90, 180), 270);
        assert_eq!(image_rotation(90, 270), 0);
        assert_eq!(image_rotation(270, 0), 270);
        assert_eq!(image_rotation(270, 90), 0);
        assert_eq!(image_rotation(0, 270), 270);
    }

    #[test]
    fn field_of_view() {
        // A 4:3 sensor, 6.4 x 4.8 mm, f = 4.4 mm: 72.06° across the long side.
        let lens = LensGeometry {
            focal_mm: 4.4,
            physical_mm: (6.4, 4.8),
            pixel_array: (4000.0, 3000.0),
            active: (4000.0, 3000.0),
        };
        let long = 2.0 * (3.2f64 / 4.4).atan().to_degrees();
        let short = 2.0 * (2.4f64 / 4.4).atan().to_degrees();
        assert!((lens.hfov_deg((640, 480), 0).unwrap() - long).abs() < 1e-9);
        assert!((lens.hfov_deg((640, 480), 180).unwrap() - long).abs() < 1e-9);
        assert!((lens.hfov_deg((640, 480), 90).unwrap() - short).abs() < 1e-9);
        assert!((lens.hfov_deg((640, 480), 270).unwrap() - short).abs() < 1e-9);
        // A 16:9 stream crops the height, not the width.
        assert!((lens.hfov_deg((1280, 720), 0).unwrap() - long).abs() < 1e-9);
        let cropped_h = 6.4 * 9.0 / 16.0;
        let want = 2.0 * (cropped_h / 2.0 / 4.4f64).atan().to_degrees();
        assert!((lens.hfov_deg((1280, 720), 90).unwrap() - want).abs() < 1e-9);
        // A 4:3 stream from a 16:9 active array crops the width.
        let wide = LensGeometry {
            focal_mm: 4.0,
            physical_mm: (8.0, 4.5),
            pixel_array: (1600.0, 900.0),
            active: (1600.0, 900.0),
        };
        let want = 2.0 * ((4.5 * 4.0 / 3.0) / 2.0 / 4.0f64).atan().to_degrees();
        assert!((wide.hfov_deg((640, 480), 0).unwrap() - want).abs() < 1e-9);
        // The active array smaller than the pixel array scales the physical size.
        let border = LensGeometry { active: (3800.0, 2850.0), ..lens };
        let want = 2.0 * ((6.4 * 0.95) / 2.0 / 4.4f64).atan().to_degrees();
        assert!((border.hfov_deg((640, 480), 0).unwrap() - want).abs() < 1e-9);
        assert!(LensGeometry { focal_mm: 0.0, ..lens }.hfov_deg((640, 480), 0).is_none());
    }
}
