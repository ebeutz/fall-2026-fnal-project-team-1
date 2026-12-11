//! Camera geometry for detections, and a colour detector for traffic cones.
//!
//! The YOLO model (COCO classes) knows people, vehicles, stop signs and traffic lights,
//! but not traffic cones, so cones are found by colour: saturated orange blobs whose
//! shape is roughly that of a cone. A model trained with a cone class can be used
//! instead (`[detector] class_names`); both give the same detections.

/// An axis-aligned box in image pixels.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BBox {
    pub x1: f32,
    pub y1: f32,
    pub x2: f32,
    pub y2: f32,
}

impl BBox {
    pub fn width(&self) -> f32 {
        (self.x2 - self.x1).max(0.0)
    }
    pub fn height(&self) -> f32 {
        (self.y2 - self.y1).max(0.0)
    }
    pub fn center_x(&self) -> f32 {
        (self.x1 + self.x2) / 2.0
    }
}

/// Is an object at (forward, left) m from the car's front within the band the car will
/// sweep in the next `range` metres? `half_band` is half the car's width plus margin.
pub fn in_path(forward: f64, left: f64, half_band: f64, range: f64) -> bool {
    forward > -0.2 && forward <= range && left.abs() <= half_band
}

/// HSV with hue in degrees [0, 360), saturation and value in [0, 1].
pub fn rgb_to_hsv(r: u8, g: u8, b: u8) -> (f32, f32, f32) {
    let (r, g, b) = (r as f32 / 255.0, g as f32 / 255.0, b as f32 / 255.0);
    let max = r.max(g).max(b);
    let min = r.min(g).min(b);
    let d = max - min;
    let h = if d <= 1e-6 {
        0.0
    } else if max == r {
        60.0 * (((g - b) / d).rem_euclid(6.0))
    } else if max == g {
        60.0 * ((b - r) / d + 2.0)
    } else {
        60.0 * ((r - g) / d + 4.0)
    };
    (h, if max > 0.0 { d / max } else { 0.0 }, max)
}

#[derive(Clone, Copy, Debug)]
pub struct ConeParams {
    /// Hue range of cone orange, degrees; `hue_min` may be negative (wraps through red).
    pub hue_min: f32,
    pub hue_max: f32,
    pub sat_min: f32,
    pub val_min: f32,
    /// Look at every `step`-th pixel in each direction.
    pub step: usize,
    /// Smallest blob, in sampled cells.
    pub min_cells: usize,
    /// Height / width range of a cone's box.
    pub min_aspect: f32,
    pub max_aspect: f32,
    /// Smallest fraction of the box the blob fills (a cone's triangle fills about half).
    pub min_fill: f32,
}

impl Default for ConeParams {
    fn default() -> Self {
        ConeParams { hue_min: -8.0, hue_max: 28.0, sat_min: 0.55, val_min: 0.35, step: 4, min_cells: 8, min_aspect: 0.6, max_aspect: 4.0, min_fill: 0.3 }
    }
}

/// An orange blob that looks like a cone.
#[derive(Clone, Copy, Debug)]
pub struct Blob {
    pub bbox: BBox,
    pub cells: usize,
    pub fill: f32,
    /// 0..1, from size and fill.
    pub score: f32,
}

fn is_orange(r: u8, g: u8, b: u8, p: &ConeParams) -> bool {
    let (h, s, v) = rgb_to_hsv(r, g, b);
    if s < p.sat_min || v < p.val_min {
        return false;
    }
    let h = if h > 180.0 && p.hue_min < 0.0 { h - 360.0 } else { h };
    h >= p.hue_min && h <= p.hue_max
}

/// Find cone-coloured, cone-shaped blobs in an `rgb8` image.
pub fn find_cones(rgb: &[u8], w: usize, h: usize, p: &ConeParams) -> Vec<Blob> {
    let step = p.step.max(1);
    let (gw, gh) = (w / step, h / step);
    if gw == 0 || gh == 0 || rgb.len() < w * h * 3 {
        return Vec::new();
    }
    let mut mask = vec![false; gw * gh];
    for gy in 0..gh {
        for gx in 0..gw {
            let i = ((gy * step + step / 2).min(h - 1) * w + (gx * step + step / 2).min(w - 1)) * 3;
            mask[gy * gw + gx] = is_orange(rgb[i], rgb[i + 1], rgb[i + 2], p);
        }
    }
    let mut seen = vec![false; gw * gh];
    let mut blobs = Vec::new();
    let mut stack = Vec::new();
    for start in 0..gw * gh {
        if !mask[start] || seen[start] {
            continue;
        }
        seen[start] = true;
        stack.push(start);
        let (mut x1, mut y1, mut x2, mut y2, mut cells) = (gw, gh, 0, 0, 0usize);
        while let Some(c) = stack.pop() {
            let (cx, cy) = (c % gw, c / gw);
            cells += 1;
            x1 = x1.min(cx);
            x2 = x2.max(cx);
            y1 = y1.min(cy);
            y2 = y2.max(cy);
            for dy in -1i64..=1 {
                for dx in -1i64..=1 {
                    let (nx, ny) = (cx as i64 + dx, cy as i64 + dy);
                    if nx < 0 || ny < 0 || nx >= gw as i64 || ny >= gh as i64 {
                        continue;
                    }
                    let n = ny as usize * gw + nx as usize;
                    if mask[n] && !seen[n] {
                        seen[n] = true;
                        stack.push(n);
                    }
                }
            }
        }
        let (bw, bh) = ((x2 - x1 + 1) as f32, (y2 - y1 + 1) as f32);
        let fill = cells as f32 / (bw * bh);
        let aspect = bh / bw;
        if cells < p.min_cells || fill < p.min_fill || aspect < p.min_aspect || aspect > p.max_aspect {
            continue;
        }
        let s = step as f32;
        let size_score = (cells as f32 / (p.min_cells as f32 * 4.0)).min(1.0);
        blobs.push(Blob {
            bbox: BBox { x1: x1 as f32 * s, y1: y1 as f32 * s, x2: (x2 + 1) as f32 * s, y2: (y2 + 1) as f32 * s },
            cells,
            fill,
            score: 0.4 + 0.3 * size_score + 0.3 * (fill / 0.6).min(1.0),
        });
    }
    blobs.sort_by_key(|b| std::cmp::Reverse(b.cells));
    blobs
}

/// Could a cone-coloured blob with this box be a cone standing on the floor? `cal` must
/// know the floor (`ground_fits > 0`); `z` is a measured depth of the box (m, along the
/// optical axis), if there is one.
///
/// Orange is a common colour: faces and hands in warm light, clothes, bricks, wood, a
/// sunset. What tells a cone from them is where it is: its foot is on the floor, and it
/// is between 8 cm and 1.2 m tall. With depth, the foot (the bottom of the box at that
/// depth) must be at floor level, within 8 cm plus 3 cm per metre for the errors of the
/// depth, the tilt and the box. Without depth, the bottom of the box must at least be
/// below the horizon, and the height follows from where it meets the floor. A box cut off
/// by the bottom of the image has its foot out of view: only its height is checked.
pub fn cone_on_floor(bbox: &BBox, z: Option<f64>, cal: &crate::camera_calib::CameraCalibration, width: u32, height: u32) -> bool {
    const TALLEST: f64 = 1.2;
    let (u, top, bottom) = (bbox.center_x() as f64, bbox.y1 as f64, bbox.y2 as f64);
    let cut_off = bottom >= height as f64 - 3.0;
    let z = match z {
        Some(z) => {
            let foot = cal.to_car_3d(u, bottom, z, width, height).2;
            if !cut_off && foot.abs() > 0.08 + 0.03 * z {
                return false;
            }
            z
        }
        None => match cal.ground_depth(bottom, width, height) {
            Some(z) => z,
            None => return false,
        },
    };
    let tall = cal.to_car_3d(u, top, z, width, height).2 - cal.to_car_3d(u, bottom, z, width, height).2;
    tall <= TALLEST && (cut_off || tall >= 0.08)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn in_path_is_the_band_ahead() {
        assert!(in_path(2.0, 0.2, 0.5, 4.0));
        assert!(!in_path(2.0, 0.8, 0.5, 4.0));
        assert!(!in_path(5.0, 0.0, 0.5, 4.0));
    }

    #[test]
    fn hsv() {
        let (h, s, v) = rgb_to_hsv(255, 100, 0);
        assert!((h - 23.5).abs() < 0.5 && s > 0.99 && v > 0.99);
        assert_eq!(rgb_to_hsv(10, 10, 10).1, 0.0);
    }

    #[test]
    fn finds_a_cone_and_ignores_other_shapes() {
        let (w, h) = (320usize, 200usize);
        let mut img = vec![90u8; w * h * 3]; // grey
        let mut paint = |x: usize, y: usize, c: [u8; 3]| {
            let i = (y * w + x) * 3;
            img[i..i + 3].copy_from_slice(&c);
        };
        // A triangle (cone) 40 px wide at the base, 60 px tall, at x 100..140, y 100..160.
        for y in 100..160 {
            let half = (y - 100) as f32 / 60.0 * 20.0;
            for x in 100..140 {
                if ((x as f32 + 0.5) - 120.0).abs() <= half.max(2.0) {
                    paint(x, y, [250, 90, 10]);
                }
            }
        }
        // A wide, flat orange stripe (not a cone) and a blue square.
        for y in 20..28 {
            for x in 150..300 {
                paint(x, y, [240, 120, 20]);
            }
        }
        for y in 120..160 {
            for x in 220..260 {
                paint(x, y, [20, 40, 230]);
            }
        }
        let cones = find_cones(&img, w, h, &ConeParams::default());
        assert_eq!(cones.len(), 1, "{cones:?}");
        let b = cones[0].bbox;
        assert!((b.center_x() - 120.0).abs() < 6.0 && b.y1 >= 96.0 && b.y2 <= 164.0, "{b:?}");
    }

    #[test]
    fn only_what_stands_on_the_floor_can_be_a_cone() {
        use crate::camera_calib::CameraCalibration;
        let (w, h) = (640u32, 400u32);
        let cal = CameraCalibration { height: 0.22, pitch_deg: 9.0, ground_fits: 5, ..CameraCalibration::configured(69.0, 0.33, 0.22, 9.0) };
        let (f, th) = (cal.focal_px(w), 9f64.to_radians());
        // Image row and depth of a point `ahead` of the camera, `up` above the floor.
        let see = |ahead: f64, up: f64| {
            let rel = up - cal.height;
            let (z, y) = (ahead * th.cos() - rel * th.sin(), -ahead * th.sin() - rel * th.cos());
            (h as f64 / 2.0 + f * y / z, z)
        };
        // The box of something `tall` whose foot is `foot` above the floor, `ahead`.
        let thing = |ahead: f64, foot: f64, tall: f64| {
            let ((bottom, z), (top, _)) = (see(ahead, foot), see(ahead, foot + tall));
            (BBox { x1: 300.0, y1: top as f32, x2: 340.0, y2: bottom as f32 }, z)
        };
        // Cones of 30 to 70 cm from 0.6 to 5 m, also when the depth is 4 % off, the car
        // pitches a degree, the cone stands on a 4 cm base, or there is no depth.
        for ahead in [0.6, 1.0, 2.0, 3.5, 5.0] {
            for tall in [0.3, 0.45, 0.7] {
                let (b, z) = thing(ahead, 0.0, tall);
                assert!(cone_on_floor(&b, Some(z), &cal, w, h), "{tall} m cone at {ahead} m");
                assert!(cone_on_floor(&b, Some(z * 1.04), &cal, w, h) && cone_on_floor(&b, Some(z * 0.96), &cal, w, h));
                assert!(cone_on_floor(&b, None, &cal, w, h), "{tall} m cone at {ahead} m without depth");
                let pitched = CameraCalibration { pitch_deg: 10.0, ..cal };
                assert!(cone_on_floor(&b, Some(z), &pitched, w, h));
                let (b, z) = thing(ahead, 0.04, tall);
                assert!(cone_on_floor(&b, Some(z), &cal, w, h));
            }
        }
        // A face 1.6 m up, an orange shirt, a banner overhead: not on the floor.
        for (ahead, foot, tall) in [(2.0, 1.5, 0.2), (1.5, 0.9, 0.5), (3.0, 0.5, 0.3), (4.0, 2.0, 0.5)] {
            let (b, z) = thing(ahead, foot, tall);
            assert!(!cone_on_floor(&b, Some(z), &cal, w, h), "{tall} m thing {foot} m up at {ahead} m");
        }
        // The same pixels as a cone 2 m away, but the depth says 5 m: a picture on a wall.
        let (b, _) = thing(2.0, 0.0, 0.45);
        assert!(!cone_on_floor(&b, Some(5.0), &cal, w, h));
        // Without depth: nothing above the horizon stands on the floor, and an orange wall
        // 2 m tall is no cone.
        let (b, _) = thing(3.0, 1.0, 0.4);
        assert!(!cone_on_floor(&b, None, &cal, w, h));
        let (b, z) = thing(3.0, 0.0, 2.0);
        assert!(!cone_on_floor(&b, None, &cal, w, h) && !cone_on_floor(&b, Some(z), &cal, w, h));
        // A cone so near that the image cuts its foot off is still a cone.
        let near = BBox { x1: 250.0, y1: 150.0, x2: 390.0, y2: 400.0 };
        assert!(cone_on_floor(&near, Some(0.45), &cal, w, h));
        // Values that are not numbers are no cone, and no panic.
        let nan = BBox { x1: f32::NAN, y1: f32::NAN, x2: f32::NAN, y2: f32::NAN };
        assert!(!cone_on_floor(&nan, Some(2.0), &cal, w, h) && !cone_on_floor(&b, Some(f64::NAN), &cal, w, h));
    }

    #[test]
    fn odd_boxes_and_images_do_not_panic() {
        let p = ConeParams::default();
        assert!(find_cones(&[], 0, 0, &p).is_empty());
        assert!(find_cones(&[250, 90, 10], 1, 1, &p).is_empty());
        assert!(find_cones(&[0; 100], 640, 400, &p).is_empty(), "fewer bytes than the size says");
        let orange = [250u8, 90, 10].repeat(16 * 16);
        for odd in [ConeParams { step: 0, ..p }, ConeParams { step: 1000, ..p }, ConeParams { min_cells: 0, ..p }, ConeParams { hue_min: f32::NAN, sat_min: f32::NAN, ..p }] {
            let _ = find_cones(&orange, 16, 16, &odd);
        }
    }

    #[test]
    fn a_far_cone_is_small_but_found_and_orange_walls_are_not_cones() {
        let (w, h) = (640usize, 400usize);
        let mut img = vec![90u8; w * h * 3];
        let mut paint = |x: usize, y: usize, c: [u8; 3]| {
            let i = (y * w + x) * 3;
            img[i..i + 3].copy_from_slice(&c);
        };
        // A 45 cm cone 6 m away is about 35 px tall and 22 px wide at 640 px and 69°.
        for y in 200..235 {
            let half = (y - 200) as f32 / 35.0 * 11.0;
            for x in 300..340 {
                if ((x as f32 + 0.5) - 320.0).abs() <= half.max(2.0) {
                    paint(x, y, [235, 95, 30]);
                }
            }
        }
        // An orange wall across the bottom of the image, and a wide orange banner.
        for y in 330..400 {
            for x in 0..w {
                paint(x, y, [230, 110, 40]);
            }
        }
        for y in 20..60 {
            for x in 100..500 {
                paint(x, y, [240, 100, 20]);
            }
        }
        let cones = find_cones(&img, w, h, &ConeParams::default());
        assert_eq!(cones.len(), 1, "{cones:?}");
        assert!((cones[0].bbox.center_x() - 320.0).abs() < 8.0, "{:?}", cones[0].bbox);
    }
}
