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

/// The device orientation assumed until gravity says otherwise (and kept by a phone that
/// never says: no accelerometer). The app holds its screen in landscape, so this is
/// Android's usual landscape: the right edge on top (display rotation 90), the USB port on
/// the right seen from the screen.
pub const DEFAULT_DEVICE_ORIENTATION: u32 = 270;

/// The display rotation (Surface.ROTATION_*, in degrees) that shows the screen upright on a
/// phone turned `device_orientation` (clockwise, as [`device_orientation`] gives it): the
/// display turns the other way. With `sensorLandscape`, 90 for device orientation 270 and
/// 270 for 90. Only the drawing depends on it: the camera, the tilt, the compass and the
/// yaw rate come from the device's own axes and gravity, the same in either landscape.
pub fn display_rotation(device_orientation: u32) -> u32 {
    (360 - device_orientation % 360 / 90 * 90) % 360
}

/// How the phone sits, in words, for the screen: seen from the screen (from behind the car,
/// the way the back camera looks), where its USB port is.
pub fn describe(device_orientation: u32) -> &'static str {
    match device_orientation % 360 / 90 {
        0 => "portrait",
        1 => "landscape, USB port left",
        2 => "portrait, upside down",
        _ => "landscape, USB port right",
    }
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

    /// What the accelerometer makes of the car speeding up and braking: the phone upright,
    /// the back camera (-z) looking ahead. Speeding up at 2 m/s² adds 2 m/s² towards the
    /// back (+z) to the 9.81 up: the "up" leans back and the camera seems to look 11.5° up,
    /// so the ground puts everything further; braking the other way, 11.5° down, everything
    /// nearer: a person 10 m ahead read 1.2 m. Hence the tilt learnt standing still, held
    /// while driving (robocar_vision).
    #[test]
    fn speeding_up_looks_up_braking_looks_down() {
        let a = 2.0;
        let speeding_up = camera_pitch_deg(up_vector([0.0, G, -a]).unwrap());
        let braking = camera_pitch_deg(up_vector([0.0, G, a]).unwrap());
        assert!((speeding_up + 11.5).abs() < 0.1 && (braking - 11.5).abs() < 0.1, "{speeding_up} {braking}");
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

    #[test]
    fn every_sensor_and_device_orientation() {
        // (SENSOR_ORIENTATION + device orientation) mod 360 for a back camera, also for
        // sensors that are not 90 (some tablets 0, some phones 270, a few 180).
        for so in [0, 90, 180, 270] {
            for dev in [0, 90, 180, 270] {
                assert_eq!(image_rotation(so, dev), ((so as u32) + dev) % 360, "{so} {dev}");
            }
        }
        // Odd values are rounded to a quarter turn; negative and over 360 wrap.
        assert_eq!(image_rotation(89, 0), 90);
        assert_eq!(image_rotation(-90, 0), 270);
        assert_eq!(image_rotation(450, 90), 180);
        assert_eq!(image_rotation(44, 0), 0);
        assert_eq!(image_rotation(i32::MAX, 0) % 90, 0);
        assert_eq!(image_rotation(i32::MIN, 0) % 90, 0);
    }

    #[test]
    fn turning_a_full_circle_both_ways() {
        // The device angle swept in 1° steps, clockwise then back: each orientation is
        // entered 15° past its 45° boundary, left 15° past the next, and there is never a
        // jump of more than a quarter turn.
        let at = |deg: f64| {
            let r = deg.to_radians();
            [-r.sin(), r.cos(), 0.0]
        };
        let mut o = 0;
        let mut changes = Vec::new();
        for step in (0..=720).chain((0..=720).rev()) {
            let deg = step as f64;
            let next = device_orientation(o, at(deg));
            if next != o {
                let d = (next as i32 - o as i32).rem_euclid(360);
                assert!(d == 90 || d == 270, "jump {o} -> {next} at {deg}");
                // It switched once the phone was more than 60° (45 + 15) from the
                // orientation it had: in 1° steps at 61°, or at 60° when the sine and
                // cosine of the test angle round to just past it.
                let from_prev = ((deg - o as f64 + 180.0).rem_euclid(360.0) - 180.0).abs();
                assert!(from_prev == 61.0 || from_prev == 60.0, "{o} -> {next} at {deg}: {from_prev}");
                changes.push((step, next));
                o = next;
            }
        }
        // Clockwise: 90 at 61°, 180 at 151°, ...; then the way back.
        assert_eq!(&changes[..4], &[(61, 90), (151, 180), (241, 270), (331, 0)]);
        assert!(changes.len() >= 16, "{changes:?}");
    }

    #[test]
    fn tilted_but_not_flat_and_flat_at_any_heading() {
        // Up to about 63° back from upright the orientation still follows the edges...
        for tilt in [0.0f64, 30.0, 60.0] {
            let t = tilt.to_radians();
            assert_eq!(device_orientation(0, [-t.cos(), 0.0, t.sin()]), 90, "{tilt}");
        }
        // ...flatter than that it keeps the last answer, whatever way the phone faces.
        for prev in [0, 90, 180, 270] {
            for heading in (0..360).step_by(30) {
                let h = (heading as f64).to_radians();
                let up = [0.3 * h.sin(), 0.3 * h.cos(), 1.0];
                assert_eq!(device_orientation(prev, up), prev, "{prev} {heading}");
                assert_eq!(device_orientation(prev, [up[0], up[1], -1.0]), prev, "face down");
            }
        }
    }

    /// Up in the device frame of a phone turned `turned` degrees clockwise from its natural
    /// orientation (as seen from the screen), its back camera looking ahead and `pitch_deg`
    /// below the horizon: the phone tilted about its x axis, then turned about z.
    fn mounted(turned: u32, pitch_deg: f64) -> [f64; 3] {
        let (d, p) = ((turned as f64).to_radians(), pitch_deg.to_radians());
        [-d.sin() * p.cos(), d.cos() * p.cos(), p.sin()]
    }

    #[test]
    fn both_landscapes_on_the_car() {
        // (device orientation, display rotation, how it sits, the buffer's turn for a
        // sensor at 90 and at 270). USB port left: the left edge on top (90), the display
        // turned 270; USB port right: Android's usual landscape.
        let cases = [
            (0, 0, "portrait", 90, 270),
            (90, 270, "landscape, USB port left", 180, 0),
            (180, 180, "portrait, upside down", 270, 90),
            (270, 90, "landscape, USB port right", 0, 180),
        ];
        let lens = LensGeometry { focal_mm: 4.4, physical_mm: (6.4, 4.8), pixel_array: (4000.0, 3000.0), active: (4000.0, 3000.0) };
        for (turned, display, words, rot90, rot270) in cases {
            for pitch in [-5.0, 0.0, 10.0, 25.0] {
                let up = up_vector(mounted(turned, pitch).map(|v| v * G)).unwrap();
                // Found from gravity alone, whatever the app assumed before.
                for prev in [0, 90, 180, 270, DEFAULT_DEVICE_ORIENTATION] {
                    assert_eq!(device_orientation(prev, up), turned, "{turned} from {prev} at {pitch}°");
                }
                assert!((camera_pitch_deg(up) - pitch).abs() < 1e-9, "{turned}: {pitch}");
                // Turning left (counter-clockwise from above) is positive in any position.
                let w = up.map(|v| 0.4 * v);
                assert!((yaw_rate(w, up) - 0.4).abs() < 1e-12, "{turned}");
                assert!((yaw_rate(w.map(|v| -v), up) + 0.4).abs() < 1e-12, "{turned}");
            }
            assert_eq!(display_rotation(turned), display);
            assert_eq!(describe(turned), words);
            assert_eq!(image_rotation(90, turned), rot90);
            assert_eq!(image_rotation(270, turned), rot270);
            // The field of view across the upright picture: the long side in either
            // landscape, the short one in portrait.
            let want = if turned % 180 == 90 { 2.0 * (3.2f64 / 4.4).atan() } else { 2.0 * (2.4f64 / 4.4).atan() };
            assert!((lens.hfov_deg((640, 480), rot90).unwrap() - want.to_degrees()).abs() < 1e-9, "{turned}");
        }
        // Flipping between the two landscapes changes the buffer's turn by a half turn and
        // nothing else: the same field of view and tilt.
        let (left, right) = (mounted(90, 8.0), mounted(270, 8.0));
        assert_eq!(lens.hfov_deg((640, 480), image_rotation(90, 90)), lens.hfov_deg((640, 480), image_rotation(90, 270)));
        assert!((camera_pitch_deg(up_vector(left).unwrap()) - camera_pitch_deg(up_vector(right).unwrap())).abs() < 1e-12);
        assert_eq!(device_orientation(270, up_vector(left).unwrap()), 90);
        assert_eq!(device_orientation(90, up_vector(right).unwrap()), 270);
        assert_eq!(display_rotation(450), 270);
        assert_eq!(describe(DEFAULT_DEVICE_ORIENTATION), "landscape, USB port right");
    }

    /// The camera buffer turned by `image_rotation` is the world upright and not mirrored, for
    /// every sensor and phone orientation: the buffer pixel that sees the world's upper left
    /// ends up at the top left, the upper right at the top right. The buffer's axes come
    /// from the definition of SENSOR_ORIENTATION alone (the buffer turned clockwise by it
    /// is upright on the phone in its natural orientation), the world's from the phone's
    /// turn: seen from the screen, which looks the way the back camera does, up is the
    /// screen's top turned clockwise by `turned`, and right is up turned clockwise.
    #[test]
    fn the_turned_buffer_is_the_world_upright() {
        use super::super::yuv::{yuv420_to_rgb, Yuv420, YuvRange};
        // A sensor buffer, landscape as they all are: 4 x 2.
        let (w, h) = (4usize, 2usize);
        for so in [0, 90, 180, 270] {
            for turned in [0u32, 90, 180, 270] {
                let (s, d) = ((so as f64).to_radians(), (turned as f64).to_radians());
                // The buffer's x and y axes on the screen (x right, y to the top, seen from it).
                let (bx, by) = ([s.cos(), -s.sin()], [-s.sin(), -s.cos()]);
                let up = [-d.sin(), d.cos()];
                let right = [up[1], -up[0]];
                // The buffer's corner that sees the world in direction (right, up) = (u, v).
                let corner = |u: f64, v: f64| {
                    let p = [u * right[0] + v * up[0], u * right[1] + v * up[1]];
                    let (cx, cy) = (p[0] * bx[0] + p[1] * bx[1], p[0] * by[0] + p[1] * by[1]);
                    (if cx < 0.0 { 0 } else { w - 1 }, if cy < 0.0 { 0 } else { h - 1 })
                };
                let mut y = vec![0u8; w * h];
                let (ul, ur) = (corner(-1.0, 1.0), corner(1.0, 1.0));
                y[ul.1 * w + ul.0] = 250;
                y[ur.1 * w + ur.0] = 120;
                let c = vec![128u8; 2];
                let src = Yuv420 { width: w, height: h, y: &y, y_row_stride: w, y_pixel_stride: 1, u: &c, v: &c, uv_row_stride: 2, uv_pixel_stride: 1 };
                let r = image_rotation(so, turned);
                let (ow, oh, rgb) = yuv420_to_rgb(&src, r, YuvRange::Full).unwrap();
                let at = |x: usize, y: usize| rgb[(y * ow + x) * 3];
                let case = format!("sensor {so}, phone turned {turned}, rotation {r}");
                assert_eq!(at(0, 0), 250, "{case}: the world's upper left");
                assert_eq!(at(ow - 1, 0), 120, "{case}: the world's upper right (not mirrored)");
                assert_eq!(at(0, oh - 1), 0, "{case}");
                // The picture is landscape when the buffer's long side (its x) lies level.
                let level = (bx[0] * up[0] + bx[1] * up[1]).abs() < 0.5;
                assert_eq!(ow > oh, level, "{case}: {ow}x{oh}");
                // So the left of the picture is the car's left, and a bearing measured from
                // the picture's centre (+ = left, robocar_autonomy::vision) keeps its sign.
            }
        }
    }

    #[test]
    fn up_vector_edges() {
        assert!(up_vector([0.0, 0.0, 0.0]).is_none());
        assert!(up_vector([f64::NAN, 9.8, 0.0]).is_none());
        assert!(up_vector([f64::INFINITY, 0.0, 0.0]).is_none());
        assert!(up_vector([0.0, 0.99, 0.0]).is_none(), "free fall");
        let u = up_vector([0.0, 1.0, 0.0]).unwrap();
        assert_eq!(u, [0.0, 1.0, 0.0]);
        // Hard bumps (3 g) still give a direction.
        let u = up_vector([0.0, 29.4, 0.0]).unwrap();
        assert!((u[1] - 1.0).abs() < 1e-12);
        // The pitch never leaves -90..90, even for a slightly unnormalised vector.
        assert_eq!(camera_pitch_deg([0.0, 0.0, 1.0000001]), 90.0);
        assert_eq!(camera_pitch_deg([0.0, 0.0, -1.5]), -90.0);
    }

    #[test]
    fn field_of_view_edges() {
        let lens = LensGeometry { focal_mm: 4.4, physical_mm: (6.4, 4.8), pixel_array: (4000.0, 3000.0), active: (4000.0, 3000.0) };
        assert!(lens.hfov_deg((0, 480), 0).is_none());
        assert!(lens.hfov_deg((640, 0), 0).is_none());
        assert!(LensGeometry { active: (0.0, 3000.0), ..lens }.hfov_deg((640, 480), 0).is_none());
        assert!(LensGeometry { pixel_array: (0.0, 0.0), ..lens }.hfov_deg((640, 480), 0).is_none());
        assert!(LensGeometry { physical_mm: (0.0, 0.0), ..lens }.hfov_deg((640, 480), 0).is_none());
        assert!(LensGeometry { focal_mm: f64::NAN, ..lens }.hfov_deg((640, 480), 0).is_none());
        assert!(LensGeometry { focal_mm: -4.4, ..lens }.hfov_deg((640, 480), 0).is_none());
        // Rotations past 360 count like their remainder.
        assert_eq!(lens.hfov_deg((640, 480), 450), lens.hfov_deg((640, 480), 90));
        // A very wide lens stays under 180°.
        let wide = LensGeometry { focal_mm: 0.5, ..lens };
        assert!(wide.hfov_deg((640, 480), 0).unwrap() < 180.0);
    }
}
