//! What the OAK-D sees: a colour image (`rgb8`) and the stereo depth aligned to it
//! (`16UC1`, millimetres along the optical axis, 0 = no depth), rendered from the world.
//!
//! The colour image is a plain pinhole view: sky, ground with a grain, walls, orange cones,
//! curbs, drop-offs, people as shaded cylinders with a head. It is good enough for a colour
//! detector and for a person to look at; it is not a photograph, and a neural network
//! trained on photographs will not recognise the people in it. For that, give the camera a
//! photograph of a person ([`CameraConfig::person_photo`]): people are then drawn as that
//! photograph standing upright against the front of the person's body and facing the
//! camera, life-size. The depth image shows the same outline at that distance; the lidar
//! and the ground truth keep the person's geometry.
//!
//! The depth image is what matters to the car, and it is modelled as stereo depth really
//! behaves (Luxonis documents the relations used here:
//! <https://docs.luxonis.com/hardware/platform/depth/configuring-stereo-depth/>):
//!
//! * depth comes from disparity, `Z = f B / d` (focal length 433 px at 640 px width for
//!   the OAK-D Lite's mono cameras, baseline 75 mm), so an error in the disparity becomes
//!   a depth error that grows with the SQUARE of the distance;
//! * without sub-pixel mode (the repo's configuration) the disparity is a whole number of
//!   pixels up to 95: depth comes in steps (12 cm at 2 m, 50 cm at 4 m) and nothing nearer
//!   than 0.34 m can be measured;
//! * where matching fails there is no depth: surfaces without texture, the sky, the strips
//!   beside a near object that only one of the two stereo cameras sees, and scattered
//!   pixels.

use crate::geom::{v3, Vec2, Vec3};
use crate::rng::hash2;
use crate::world::{Hit, Target, World};
use std::io::Write;
use std::path::Path;

#[derive(Debug, Clone, PartialEq, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CameraConfig {
    pub width: usize,
    pub height: usize,
    /// Horizontal field of view of the colour image, degrees.
    pub hfov_deg: f64,
    /// Position on the car: ahead of the rear axle, to the left, above the ground, m.
    pub x: f64,
    pub y: f64,
    pub z: f64,
    /// Where it looks: tilt (+ = down) and aim (+ = left), degrees.
    pub pitch_deg: f64,
    pub yaw_deg: f64,
    pub fps: f64,

    /// Exact depth without stereo effects (for checking geometry).
    pub ideal_depth: bool,
    /// Stereo baseline (m) and focal length of the depth computation, in pixels at an
    /// image width of 640 (scaled with the width).
    pub baseline: f64,
    pub stereo_focal_px: f64,
    /// Largest disparity searched, px (95 without extended disparity).
    pub max_disparity: f64,
    /// Sub-pixel disparity (1/8 px steps) instead of whole pixels.
    pub subpixel: bool,
    /// Matching noise, px of disparity.
    pub disparity_noise: f64,
    /// Fraction of pixels without depth for no particular reason.
    pub speckle: f64,
    /// Fraction of pixels on a textureless surface that still get a depth.
    pub textureless_fill: f64,
    /// A photograph of a person (JPEG or PNG) to draw people with, so that an image model
    /// can recognise them; without it people are drawn as plain figures. The picture has
    /// to show the person from head to feet and little else: either it is cropped that
    /// way, or the rectangle to use follows the file name as `#left,top,right,bottom` in
    /// pixels (`people/anna.jpg#190,98,275,375`). Transparent pixels of a PNG stay
    /// transparent. Also `robocar-sim run --person-photo`. See [`Sprite::load`].
    pub person_photo: Option<String>,
}

impl Default for CameraConfig {
    /// The camera `config/robocar.toml` describes, with the OAK-D Lite's stereo geometry.
    fn default() -> Self {
        CameraConfig {
            width: 640,
            height: 400,
            hfov_deg: 69.0,
            x: 0.40,
            y: 0.0,
            z: 0.20,
            pitch_deg: 0.0,
            yaw_deg: 0.0,
            fps: 15.0,
            ideal_depth: false,
            baseline: 0.075,
            stereo_focal_px: 433.0,
            max_disparity: 95.0,
            subpixel: false,
            disparity_noise: 0.2,
            speckle: 0.01,
            textureless_fill: 0.06,
            person_photo: None,
        }
    }
}

/// One rendered frame.
#[derive(Debug, Clone, PartialEq)]
pub struct Frame {
    pub width: usize,
    pub height: usize,
    /// `rgb8`: 3 bytes per pixel, rows top to bottom.
    pub rgb: Vec<u8>,
    /// Depth in mm along the optical axis, 0 = none.
    pub depth_mm: Vec<u16>,
}

impl Frame {
    pub fn pixel(&self, u: usize, v: usize) -> [u8; 3] {
        let i = (v * self.width + u) * 3;
        [self.rgb[i], self.rgb[i + 1], self.rgb[i + 2]]
    }

    pub fn depth(&self, u: usize, v: usize) -> u16 {
        self.depth_mm[v * self.width + u]
    }

    /// The depth image as `16UC1` data: little-endian, as sensor_msgs/Image carries it on
    /// the Pi.
    pub fn depth_le_bytes(&self) -> Vec<u8> {
        self.depth_mm.iter().flat_map(|d| d.to_le_bytes()).collect()
    }

    /// Binary PPM (P6) of the colour image.
    pub fn write_ppm(&self, path: &Path) -> std::io::Result<()> {
        let mut f = std::io::BufWriter::new(std::fs::File::create(path)?);
        write!(f, "P6\n{} {}\n255\n", self.width, self.height)?;
        f.write_all(&self.rgb)
    }

    /// Binary PGM (P5) of the depth in mm, 16 bits per pixel (big-endian, as Netpbm defines).
    pub fn write_depth_pgm(&self, path: &Path) -> std::io::Result<()> {
        let mut f = std::io::BufWriter::new(std::fs::File::create(path)?);
        write!(f, "P5\n{} {}\n65535\n", self.width, self.height)?;
        let bytes: Vec<u8> = self.depth_mm.iter().flat_map(|d| d.to_be_bytes()).collect();
        f.write_all(&bytes)
    }

    /// The depth as a picture to look at: near is bright, `max_m` and beyond dark, no depth
    /// black with a red tint.
    pub fn depth_preview(&self, max_m: f64) -> Vec<u8> {
        let mut out = Vec::with_capacity(self.depth_mm.len() * 3);
        for &d in &self.depth_mm {
            if d == 0 {
                out.extend_from_slice(&[60, 0, 0]);
            } else {
                let g = (255.0 * (1.0 - (d as f64 / 1000.0 / max_m).min(1.0)) + 20.0).min(255.0) as u8;
                out.extend_from_slice(&[g, g, g]);
            }
        }
        out
    }

    pub fn write_png(&self, path: &Path) -> std::io::Result<()> {
        std::fs::write(path, png_rgb(self.width, self.height, &self.rgb))
    }

    pub fn write_depth_png(&self, path: &Path, max_m: f64) -> std::io::Result<()> {
        std::fs::write(path, png_rgb(self.width, self.height, &self.depth_preview(max_m)))
    }
}

/// CRC-32 (IEEE 802.3, reflected), as PNG chunks need.
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            crc = if crc & 1 != 0 { (crc >> 1) ^ 0xEDB8_8320 } else { crc >> 1 };
        }
    }
    !crc
}

/// Adler-32, as a zlib stream ends.
pub fn adler32(data: &[u8]) -> u32 {
    let (mut a, mut b) = (1u32, 0u32);
    for &x in data {
        a = (a + x as u32) % 65_521;
        b = (b + a) % 65_521;
    }
    (b << 16) | a
}

/// A PNG of an 8-bit RGB image, stored without compression (no dependency needed, and
/// every viewer reads it).
pub fn png_rgb(width: usize, height: usize, rgb: &[u8]) -> Vec<u8> {
    // Each row gets a filter byte (0: none) in front.
    let mut raw = Vec::with_capacity((width * 3 + 1) * height);
    for row in rgb.chunks(width * 3).take(height) {
        raw.push(0);
        raw.extend_from_slice(row);
    }
    // zlib: header, "stored" deflate blocks of at most 65535 bytes, Adler-32.
    let mut z = vec![0x78, 0x01];
    let mut blocks = raw.chunks(65_535).peekable();
    while let Some(block) = blocks.next() {
        z.push(blocks.peek().is_none() as u8);
        z.extend_from_slice(&(block.len() as u16).to_le_bytes());
        z.extend_from_slice(&(!(block.len() as u16)).to_le_bytes());
        z.extend_from_slice(block);
    }
    z.extend_from_slice(&adler32(&raw).to_be_bytes());

    let mut out = vec![0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A];
    let mut chunk = |kind: &[u8; 4], data: &[u8]| {
        out.extend_from_slice(&(data.len() as u32).to_be_bytes());
        let mut body = kind.to_vec();
        body.extend_from_slice(data);
        out.extend_from_slice(&body);
        out.extend_from_slice(&crc32(&body).to_be_bytes());
    };
    let mut ihdr = Vec::new();
    ihdr.extend_from_slice(&(width as u32).to_be_bytes());
    ihdr.extend_from_slice(&(height as u32).to_be_bytes());
    ihdr.extend_from_slice(&[8, 2, 0, 0, 0]); // 8 bits, RGB, deflate, no filter, no interlace
    chunk(b"IHDR", &ihdr);
    chunk(b"IDAT", &z);
    chunk(b"IEND", &[]);
    out
}

/// The camera's place and axes in the world for one frame.
#[derive(Debug, Clone, Copy)]
pub struct View {
    pub origin: Vec3,
    /// Unit vectors: along the optical axis, to the right in the image, down in the image.
    pub forward: Vec3,
    pub right: Vec3,
    pub down: Vec3,
    /// Focal length in pixels and the image centre.
    pub focal: f64,
    pub cx: f64,
    pub cy: f64,
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x)
}

impl View {
    /// Direction of the ray through the centre of pixel (u, v). Its component along the
    /// optical axis is 1, so a hit at ray parameter `t` has depth `t`.
    pub fn ray(&self, u: usize, v: usize) -> Vec3 {
        let (xn, yn) = ((u as f64 + 0.5 - self.cx) / self.focal, (v as f64 + 0.5 - self.cy) / self.focal);
        self.forward + self.right * xn + self.down * yn
    }

    /// Image coordinates and depth of a world point (None behind the camera).
    pub fn project(&self, p: Vec3) -> Option<(f64, f64, f64)> {
        let rel = p - self.origin;
        let z = rel.dot(self.forward);
        (z > 0.02).then(|| (self.cx + self.focal * rel.dot(self.right) / z, self.cy + self.focal * rel.dot(self.down) / z, z))
    }
}

/// The sun, for shading: from the south-east, well up.
const SUN: Vec3 = Vec3 { x: 0.38, y: -0.42, z: 0.82 };

/// A picture to draw a person with: 8-bit RGBA, rows top to bottom, and smaller copies of
/// itself (each half the size of the one before), because a person 10 m away is 40 pixels
/// tall and a photograph is not.
#[derive(Debug, Clone, PartialEq)]
pub struct Sprite {
    /// Width, height, RGBA of each copy, the original first.
    levels: Vec<(usize, usize, Vec<u8>)>,
}

impl Sprite {
    pub fn from_rgba(width: usize, height: usize, rgba: Vec<u8>) -> Sprite {
        assert!(width > 0 && height > 0 && rgba.len() == width * height * 4, "a {width} x {height} picture needs {} bytes", width * height * 4);
        let mut levels = vec![(width, height, rgba)];
        loop {
            let (w, h, src) = levels.last().expect("at least the original");
            if *w < 2 || *h < 2 {
                break;
            }
            let (hw, hh) = (w / 2, h / 2);
            let mut half = Vec::with_capacity(hw * hh * 4);
            for y in 0..hh {
                for x in 0..hw {
                    // Colours count by how opaque they are, or transparent pixels would
                    // bleed their (arbitrary) colour into the outline.
                    let (mut sum, mut alpha) = ([0.0f64; 3], 0.0);
                    for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                        let i = ((y * 2 + dy) * w + x * 2 + dx) * 4;
                        let a = src[i + 3] as f64;
                        alpha += a;
                        for c in 0..3 {
                            sum[c] += src[i + c] as f64 * a;
                        }
                    }
                    for s in sum {
                        half.push(if alpha > 0.0 { (s / alpha).round() as u8 } else { 0 });
                    }
                    half.push((alpha / 4.0).round() as u8);
                }
            }
            levels.push((hw, hh, half));
        }
        Sprite { levels }
    }

    /// Read a JPEG or PNG. `spec` is the file's path, optionally followed by
    /// `#left,top,right,bottom`: the rectangle of the picture to use, in pixels.
    pub fn load(spec: &str) -> Result<Sprite, String> {
        let (path, crop) = match spec.rsplit_once('#') {
            Some((path, rect)) => {
                let n: Vec<u32> = rect.split(',').map(|s| s.trim().parse::<u32>()).collect::<Result<_, _>>().map_err(|_| format!("{spec}: after '#' come four whole numbers: left,top,right,bottom"))?;
                let &[left, top, right, bottom] = n.as_slice() else { return Err(format!("{spec}: after '#' come four whole numbers: left,top,right,bottom")) };
                (path, Some((left, top, right, bottom)))
            }
            None => (spec, None),
        };
        // By what is in the file, not by its name: a mounted file may have any name.
        let picture = image::ImageReader::open(path)
            .and_then(|reader| reader.with_guessed_format())
            .map_err(|e| format!("{path}: {e}"))?
            .decode()
            .map_err(|e| format!("{path}: {e}"))?
            .to_rgba8();
        let (left, top, right, bottom) = crop.unwrap_or((0, 0, picture.width(), picture.height()));
        if left >= right || top >= bottom || right > picture.width() || bottom > picture.height() {
            return Err(format!("{spec}: the picture is {} x {}, the rectangle does not fit in it", picture.width(), picture.height()));
        }
        let cut = image::imageops::crop_imm(&picture, left, top, right - left, bottom - top).to_image();
        Ok(Sprite::from_rgba(cut.width() as usize, cut.height() as usize, cut.into_raw()))
    }

    pub fn size(&self) -> (usize, usize) {
        (self.levels[0].0, self.levels[0].1)
    }

    /// Width over height.
    pub fn aspect(&self) -> f64 {
        self.levels[0].0 as f64 / self.levels[0].1 as f64
    }

    /// Colour and opacity (0..=1) at `(u, v)`, both 0..=1 from the top left corner, when
    /// one pixel of the image being drawn covers `texels` pixels of this picture.
    pub fn sample(&self, u: f64, v: f64, texels: f64) -> ([f64; 3], f64) {
        let level = (texels.max(1.0).log2().round() as usize).min(self.levels.len() - 1);
        let (w, h, data) = &self.levels[level];
        let (x, y) = ((u * *w as f64 - 0.5).clamp(0.0, (*w - 1) as f64), (v * *h as f64 - 0.5).clamp(0.0, (*h - 1) as f64));
        let (x0, y0) = (x.floor() as usize, y.floor() as usize);
        let (x1, y1) = ((x0 + 1).min(*w - 1), (y0 + 1).min(*h - 1));
        let (fx, fy) = (x - x0 as f64, y - y0 as f64);
        let (mut rgb, mut alpha) = ([0.0f64; 3], 0.0);
        for (px, py, weight) in [(x0, y0, (1.0 - fx) * (1.0 - fy)), (x1, y0, fx * (1.0 - fy)), (x0, y1, (1.0 - fx) * fy), (x1, y1, fx * fy)] {
            let i = (py * w + px) * 4;
            let a = data[i + 3] as f64 / 255.0 * weight;
            alpha += a;
            for c in 0..3 {
                rgb[c] += data[i + c] as f64 * a;
            }
        }
        if alpha > 0.0 {
            rgb = rgb.map(|c| c / alpha);
        }
        (rgb, alpha)
    }
}

#[derive(Debug, Clone)]
pub struct Camera {
    pub cfg: CameraConfig,
    seed: u64,
    /// Frames rendered so far (the noise differs from frame to frame).
    pub frames: u64,
    /// The photograph people are drawn with, if any.
    pub person_sprite: Option<std::sync::Arc<Sprite>>,
}

impl Camera {
    pub fn new(cfg: CameraConfig, seed: u64) -> Camera {
        Camera { cfg, seed, frames: 0, person_sprite: None }
    }

    /// Read the photograph named by [`CameraConfig::person_photo`]. Returns whether there
    /// is one.
    pub fn load_person_photo(&mut self) -> Result<bool, String> {
        self.person_sprite = match &self.cfg.person_photo {
            Some(spec) => Some(std::sync::Arc::new(Sprite::load(spec)?)),
            None => None,
        };
        Ok(self.person_sprite.is_some())
    }

    /// Where a ray meets the photograph of person `i`, and the photograph's colour there.
    /// The photograph stands upright against the front of the person's body, as tall as
    /// the person, and faces the camera.
    fn photo_hit(&self, world: &World, i: usize, sprite: &Sprite, view: &View, dir: Vec3, t_now: f64) -> Option<(Hit, [f64; 3])> {
        let p = &world.persons[i];
        let pos = p.position(t_now)?;
        let to_camera = view.origin.xy() - pos;
        if to_camera.norm() < p.radius {
            return None;
        }
        let n = to_camera.unit();
        let foot = pos + n * (p.radius * 0.8);
        let approach = dir.xy().dot(n);
        if approach > -1e-9 {
            return None;
        }
        let t = (foot - view.origin.xy()).dot(n) / approach;
        let point = view.origin + dir * t;
        if t <= 0.0 || point.z < 0.0 || point.z > p.height {
            return None;
        }
        // To the camera's right along the picture.
        let across = (point.xy() - foot).dot(Vec2 { x: -n.y, y: n.x });
        let width = p.height * sprite.aspect();
        if across.abs() > width / 2.0 {
            return None;
        }
        let texels = sprite.size().1 as f64 * t / (view.focal * p.height);
        let (rgb, alpha) = sprite.sample(across / width + 0.5, 1.0 - point.z / p.height, texels);
        (alpha >= 0.5).then(|| (Hit { t, point, normal: v3(n.x, n.y, 0.0), target: Target::Person(i), color: rgb.map(|c| c.round() as u8), textured: true }, rgb))
    }

    /// Where the camera is and looks for a car pose.
    pub fn view(&self, car_pos: Vec2, car_yaw: f64) -> View {
        let c = &self.cfg;
        let at = car_pos + Vec2 { x: c.x, y: c.y }.rotated(car_yaw);
        let (yaw, pitch) = (car_yaw + c.yaw_deg.to_radians(), c.pitch_deg.to_radians());
        let forward = v3(pitch.cos() * yaw.cos(), pitch.cos() * yaw.sin(), -pitch.sin());
        let right = v3(yaw.sin(), -yaw.cos(), 0.0);
        View {
            origin: v3(at.x, at.y, c.z),
            forward,
            right,
            down: cross(forward, right),
            focal: c.width as f64 / 2.0 / (c.hfov_deg.to_radians() / 2.0).tan(),
            cx: c.width as f64 / 2.0,
            cy: c.height as f64 / 2.0,
        }
    }

    /// Render the frame the camera takes at time `t` with the car at `car_pos`, `car_yaw`.
    pub fn render(&mut self, world: &World, t: f64, car_pos: Vec2, car_yaw: f64) -> Frame {
        let cfg = self.cfg.clone();
        let (w, h) = (cfg.width, cfg.height);
        let view = self.view(car_pos, car_yaw);
        let frame_seed = self.seed ^ self.frames.wrapping_mul(0x9E37_79B9_7F4A_7C15);
        self.frames += 1;

        // Which pixels each object can cover: the box around its corners on the screen.
        let full = (0usize, w, 0usize, h);
        let screen_box = |(lo, hi): (Vec3, Vec3)| -> (usize, usize, usize, usize) {
            let (mut u0, mut u1, mut v0, mut v1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
            for i in 0..8 {
                let corner = v3(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z });
                // A corner beside or behind the camera: anything goes.
                let Some((u, v, _)) = view.project(corner) else { return full };
                (u0, u1, v0, v1) = (u0.min(u), u1.max(u), v0.min(v), v1.max(v));
            }
            let clamp = |x: f64, max: usize| x.clamp(0.0, max as f64) as usize;
            (clamp(u0 - 1.0, w), clamp(u1 + 2.0, w), clamp(v0 - 1.0, h), clamp(v1 + 2.0, h))
        };
        let mut candidates: Vec<(Target, (usize, usize, usize, usize))> = Vec::new();
        for i in 0..world.walls.len() {
            candidates.push((Target::Wall(i), screen_box(world.wall_bounds(i))));
        }
        for i in 0..world.obstacles.len() {
            candidates.push((Target::Obstacle(i), screen_box(world.obstacle_bounds(i))));
        }
        let sprite = self.person_sprite.clone();
        for i in 0..world.persons.len() {
            if let Some((mut lo, mut hi)) = world.person_bounds(i, t) {
                if let Some(sprite) = &sprite {
                    // The photograph may be wider than the body it stands against.
                    let p = &world.persons[i];
                    let extra = ((p.height * sprite.aspect() / 2.0).hypot(p.radius) - p.radius).max(0.0);
                    (lo, hi) = (v3(lo.x - extra, lo.y - extra, lo.z), v3(hi.x + extra, hi.y + extra, hi.z));
                }
                candidates.push((Target::Person(i), screen_box((lo, hi))));
            }
        }
        candidates.retain(|(_, (u0, u1, v0, v1))| u0 < u1 && v0 < v1);

        let light = world.light_at(t);
        let mut rgb = vec![0u8; w * h * 3];
        // True depth along the optical axis (infinite: sky) and whether stereo can match there.
        let mut depth = vec![f64::INFINITY; w * h];
        let mut textured = vec![false; w * h];
        for v in 0..h {
            for u in 0..w {
                let dir = view.ray(u, v);
                let mut best: Option<Hit> = world.ground_hit(view.origin, dir);
                // The colour of a photograph, which is used as it is.
                let mut photo: Option<[f64; 3]> = None;
                for &(target, (u0, u1, v0, v1)) in &candidates {
                    if u < u0 || u >= u1 || v < v0 || v >= v1 {
                        continue;
                    }
                    let (hit, color) = match (target, &sprite) {
                        (Target::Wall(i), _) => (world.wall_hit(i, view.origin, dir), None),
                        (Target::Obstacle(i), _) => (world.obstacle_hit(i, view.origin, dir), None),
                        (Target::Person(i), None) => (world.person_hit(i, view.origin, dir, t), None),
                        (Target::Person(i), Some(sprite)) => self.photo_hit(world, i, sprite, &view, dir, t).unzip(),
                        _ => (None, None),
                    };
                    if let Some(hit) = hit {
                        if best.is_none_or(|b| hit.t < b.t) {
                            best = Some(hit);
                            photo = color;
                        }
                    }
                }
                let i = v * w + u;
                let grain = hash_gauss(i as i64, 1, frame_seed) * light.noise;
                let (mut gain, mut add) = (1.0, 0.0);
                let color = match best {
                    Some(hit) => {
                        depth[i] = hit.t;
                        textured[i] = hit.textured;
                        if matches!(hit.target, Target::Ground | Target::Drop(_)) {
                            (gain, add) = world.floor_light(hit.point.xy(), t);
                        }
                        photo.unwrap_or_else(|| shade(&hit, self.seed))
                    }
                    None => sky(dir),
                };
                for c in 0..3 {
                    let lit = (color[c] * gain + add).min(255.0) * light.level * light.tint[c];
                    rgb[i * 3 + c] = (lit + grain).clamp(0.0, 255.0) as u8;
                }
            }
        }

        let depth_mm = if cfg.ideal_depth { depth.iter().map(|&z| if z.is_finite() { (z * 1000.0).round().min(65_535.0) as u16 } else { 0 }).collect() } else { stereo_depth(&cfg, &depth, &textured, frame_seed) };
        Frame { width: w, height: h, rgb, depth_mm }
    }
}

/// Colour of a surface point: its own colour, a grain if it has texture, and the light.
fn shade(hit: &Hit, seed: u64) -> [f64; 3] {
    let sun = SUN.unit();
    let light = 0.5 + 0.5 * hit.normal.dot(sun).max(0.0);
    let p = hit.point;
    let tex = if hit.textured {
        // A fine grain (2.5 cm) and larger patches (40 cm), fixed to the surface.
        let cell = |s: f64| (((p.x / s).floor() as i64).wrapping_mul(7919) + (p.z / s).floor() as i64, (p.y / s).floor() as i64);
        let (a, b) = (cell(0.025), cell(0.4));
        0.86 + 0.2 * hash2(a.0, a.1, seed) + 0.08 * hash2(b.0, b.1, seed ^ 0x55)
    } else {
        1.0
    };
    [0, 1, 2].map(|c| hit.color[c] as f64 * light * tex)
}

/// The sky: paler towards the horizon.
fn sky(dir: Vec3) -> [f64; 3] {
    let up = (dir.z / dir.norm()).clamp(0.0, 1.0);
    let f = (1.0 - up).powi(3);
    [120.0 + 85.0 * f, 165.0 + 55.0 * f, 228.0 + 8.0 * f]
}

/// A standard normal from two uniform hashes.
fn hash_gauss(i: i64, salt: i64, seed: u64) -> f64 {
    let u1 = (1.0 - hash2(i, salt, seed)).max(1e-12);
    let u2 = hash2(i, salt + 1, seed);
    (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
}

/// Turn true depth into what a stereo pair measures.
fn stereo_depth(cfg: &CameraConfig, depth: &[f64], textured: &[bool], seed: u64) -> Vec<u16> {
    let (w, h) = (cfg.width, cfg.height);
    let fb = cfg.stereo_focal_px * (w as f64 / 640.0) * cfg.baseline;
    let mut out = vec![0u16; w * h];
    for v in 0..h {
        // Disparity along the row; 0 for the sky.
        let disparity: Vec<f64> = (0..w).map(|u| if depth[v * w + u].is_finite() { fb / depth[v * w + u] } else { 0.0 }).collect();
        // Background beside a nearer object is seen by the colour camera in the middle but
        // hidden from one of the two stereo cameras either side of it (from the left one
        // on the object's right, from the right one on its left), so there is nothing to
        // match: a strip without depth on both sides, each half as wide as the
        // disparities differ. (Unaligned depth, in the right camera's view, has the whole
        // strip on the object's right.)
        let mut hidden = vec![false; w];
        for u in 1..w {
            let jump = disparity[u] - disparity[u - 1];
            let strip = (jump.abs() / 2.0).round() as usize;
            if jump >= 1.0 {
                hidden[u.saturating_sub(strip)..u].fill(true);
            } else if jump <= -1.0 {
                hidden[u..(u + strip).min(w)].fill(true);
            }
        }
        for u in 0..w {
            let i = v * w + u;
            let d = disparity[u];
            if d <= 0.0 || hidden[u] || d > cfg.max_disparity {
                continue;
            }
            if !textured[i] && hash2(i as i64, 2, seed) >= cfg.textureless_fill {
                continue;
            }
            if hash2(i as i64, 3, seed) < cfg.speckle {
                continue;
            }
            let noisy = d + cfg.disparity_noise * hash_gauss(i as i64, 4, seed);
            let measured = if cfg.subpixel { (noisy * 8.0).round() / 8.0 } else { noisy.round() };
            if measured < if cfg.subpixel { 0.5 } else { 1.0 } {
                continue;
            }
            out[i] = (fb / measured * 1000.0).round().min(65_535.0) as u16;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::v2;
    use crate::world::{drop_off, keyframes, wall, Obstacle, Person, CONCRETE};
    use robocar_autonomy::camera_calib::{fit_ground, CameraCalibration};
    use robocar_autonomy::depth_scan::{depth_scan, DepthScanParams};

    fn ideal() -> CameraConfig {
        CameraConfig { ideal_depth: true, ..Default::default() }
    }

    fn is_orange(p: [u8; 3]) -> bool {
        p[0] > 100 && p[0] as f64 > 1.7 * p[1] as f64 && p[2] < 40
    }

    /// The camera sits 0.40 m ahead of the rear axle, so a car at (-0.40, 0) facing east
    /// has it over the origin.
    const CAR: Vec2 = v2(-0.40, 0.0);

    #[test]
    fn a_cone_two_metres_ahead_is_at_the_image_centre_with_its_depth() {
        let world = World { obstacles: vec![Obstacle::cone("cone", v2(2.0, 0.0))], ..Default::default() };
        let frame = Camera::new(ideal(), 1).render(&world, 0.0, CAR, 0.0);
        assert_eq!((frame.rgb.len(), frame.depth_mm.len()), (640 * 400 * 3, 640 * 400));
        // The camera looks level from 0.20 m: the centre ray meets the cone where its
        // radius is 3.5 cm, 1.965 m away.
        for (u, v) in [(319, 199), (320, 200)] {
            assert!(is_orange(frame.pixel(u, v)), "{:?}", frame.pixel(u, v));
            assert!((frame.depth(u, v) as i32 - 1965).abs() <= 3, "{}", frame.depth(u, v));
        }
        // Its foot is on the ground at row 200 + f * 0.2 / 1.925 (f = 465.6 px): 248; its
        // tip, 0.10 m above the camera, at row 177.
        assert!(is_orange(frame.pixel(320, 244)));
        assert!(!is_orange(frame.pixel(320, 252)) && !is_orange(frame.pixel(320, 172)));
        assert!(is_orange(frame.pixel(320, 180)));
        // 7.5 cm wide at the base (17 px either side at 2 m), 3.5 cm at the centre (8 px).
        assert!(is_orange(frame.pixel(326, 200)) && !is_orange(frame.pixel(331, 200)));
        assert!(is_orange(frame.pixel(334, 244)) && !is_orange(frame.pixel(342, 244)));
        // Beside it: ground below the horizon (with its depth), sky above (without).
        assert_eq!(frame.depth(100, 100), 0);
        let ground = frame.depth(100, 300) as f64 / 1000.0;
        assert!((ground - 0.2 * 465.6 / 100.5).abs() < 0.01, "{ground}");
        let (sky_px, ground_px) = (frame.pixel(100, 100), frame.pixel(100, 300));
        assert!(sky_px[2] > 200 && sky_px[2] > sky_px[0]);
        assert!(ground_px[0].abs_diff(ground_px[2]) < 25, "asphalt is grey: {ground_px:?}");
    }

    /// The geometry is the one the repo's calibration assumes: its back-projection of a
    /// pixel and its depth lands on the point that was rendered, for a tilted camera on a
    /// car anywhere in the world.
    #[test]
    fn the_repos_calibration_back_projects_to_the_rendered_points() {
        let cfg = CameraConfig { pitch_deg: 8.0, z: 0.31, x: 0.33, ..ideal() };
        let world = World {
            walls: vec![wall("w", v2(13.0, 0.0), v2(10.0, 9.0))],
            obstacles: vec![Obstacle::boxed("box", "box", v2(11.2, 5.9), 0.4, 0.4, 0.3, 0.0, 0.25, CONCRETE)],
            ..Default::default()
        };
        let (car_pos, car_yaw) = (v2(10.0, 5.0), 0.7);
        let mut cam = Camera::new(cfg.clone(), 2);
        let frame = cam.render(&world, 0.0, car_pos, car_yaw);
        let view = cam.view(car_pos, car_yaw);
        let cal = CameraCalibration::configured(cfg.hfov_deg, cfg.x, cfg.z, cfg.pitch_deg);
        let mut checked = 0;
        for v in (5..400).step_by(23) {
            for u in (5..640).step_by(31) {
                let mm = frame.depth(u, v);
                if mm == 0 {
                    continue;
                }
                let z = mm as f64 / 1000.0;
                // Where the simulator put that pixel, in the car's frame.
                let p = view.origin + view.ray(u, v) * z;
                let rel = (p.xy() - car_pos).rotated(-car_yaw);
                // Where the repo's calibration says it is (pixel centres are at +0.5).
                let (x, y, up) = cal.to_car_3d(u as f64 + 0.5, v as f64 + 0.5, z, 640, 400);
                assert!((x - rel.x).abs() < 0.005 && (y - rel.y).abs() < 0.005 && (up - p.z).abs() < 0.005, "pixel ({u}, {v}): repo ({x:.3}, {y:.3}, {up:.3}), rendered ({:.3}, {:.3}, {:.3})", rel.x, rel.y, p.z);
                checked += 1;
            }
        }
        assert!(checked > 150, "{checked}");
        // And a world point projects to the pixel whose ray goes through it.
        let (u, v, z) = view.project(v3(11.2, 5.9, 0.25)).unwrap();
        let back = view.origin + view.ray(u as usize, v as usize) * z;
        assert!((back - v3(11.2, 5.9, 0.25)).norm() < 0.01);
    }

    #[test]
    fn stereo_depth_is_quantised_and_noisier_with_the_square_of_distance() {
        // Walls square to the camera at 2 m and 4 m, one on each half of the image.
        let world = World { walls: vec![wall("near", v2(2.0, 0.0), v2(2.0, 5.0)), wall("far", v2(4.0, -5.0), v2(4.0, 0.0))], ..Default::default() };
        let stats = |cfg: CameraConfig| {
            let frame = Camera::new(cfg, 3).render(&world, 0.0, CAR, 0.0);
            let sample = |us: std::ops::Range<usize>| -> Vec<f64> { us.flat_map(|u| (60..180).map(move |v| (u, v))).map(|(u, v)| frame.depth(u, v)).filter(|&d| d != 0).map(|d| d as f64 / 1000.0).collect() };
            // The near wall is on the left (y > 0), the far one on the right.
            (sample(100..250), sample(400..550))
        };
        let sd = |v: &[f64], mean: f64| (v.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / v.len() as f64).sqrt();

        // Whole-pixel disparity (the repo's setting): 433 * 0.075 / d for d = 16, 17 and 8.
        let (near, far) = stats(CameraConfig::default());
        let fb = 433.0 * 0.075;
        assert!(near.iter().all(|z| [fb / 16.0, fb / 17.0].iter().any(|q| (z - q).abs() < 0.001)), "steps of 12 cm at 2 m");
        assert!(far.iter().all(|z| [fb / 7.0, fb / 8.0, fb / 9.0].iter().any(|q| (z - q).abs() < 0.001)), "steps of 50 cm at 4 m");
        assert!(far.iter().filter(|z| (**z - fb / 8.0).abs() < 0.001).count() > far.len() * 8 / 10);

        // Sub-pixel: noise of 0.2 px of disparity is z^2 / (f B) * 0.2: 2.5 cm at 2 m and
        // four times that at 4 m.
        let (near, far) = stats(CameraConfig { subpixel: true, ..Default::default() });
        let (sd_near, sd_far) = (sd(&near, 2.0), sd(&far, 4.0));
        assert!((sd_near - 0.025).abs() < 0.008, "{sd_near}");
        assert!((sd_far - 0.10).abs() < 0.03, "{sd_far}");
        assert!(sd_far / sd_near > 3.0 && sd_far / sd_near < 5.0);
        // About 1 % of the pixels have no depth.
        assert!(near.len() > 150 * 120 * 97 / 100 && near.len() < 150 * 120);
    }

    #[test]
    fn stereo_has_holes_where_matching_fails() {
        let mut blank = wall("blank", v2(3.0, 0.0), v2(3.0, 5.0));
        blank.textured = false;
        let world = World {
            walls: vec![blank, wall("textured", v2(3.0, -5.0), v2(3.0, 0.0))],
            // A pole 1 m ahead, a little to the right, in front of the textured wall.
            obstacles: vec![Obstacle::cylinder("pole", "pole", v2(1.0, -0.2), 0.04, 0.0, 2.0, CONCRETE)],
            ..Default::default()
        };
        let frame = Camera::new(CameraConfig::default(), 4).render(&world, 0.0, CAR, 0.0);
        let valid = |us: std::ops::Range<usize>, vs: std::ops::Range<usize>| {
            let n = us.len() * vs.len();
            us.flat_map(|u| vs.clone().map(move |v| (u, v))).filter(|&(u, v)| frame.depth(u, v) != 0).count() as f64 / n as f64
        };
        // The blank wall (left half) has almost no depth, the textured one nearly all.
        assert!(valid(60..260, 60..180) < 0.1);
        assert!(valid(520..620, 60..180) > 0.97);
        // The sky has none.
        let open = Camera::new(CameraConfig::default(), 4).render(&World::default(), 0.0, CAR, 0.0);
        assert!(open.depth_mm[..640 * 190].iter().all(|&d| d == 0));
        // The pole is at columns 394 to 432 (1 m away: disparity 32); the wall behind it
        // (disparity 11) has a strip of about 11 px without depth either side of the pole.
        assert!(frame.depth(410, 150) > 900 && frame.depth(410, 150) < 1100);
        let holes = |us: std::ops::Range<usize>| us.filter(|&u| frame.depth(u, 150) == 0).count();
        assert_eq!((holes(384..393), holes(434..443)), (9, 9));
        assert!(valid(350..380, 100..180) > 0.95 && valid(447..477, 100..180) > 0.95, "the wall is measured beyond the strips");

        // Nearer than 0.34 m (disparity over 95) there is no depth either.
        let close = World { walls: vec![wall("close", v2(0.25, -5.0), v2(0.25, 5.0))], ..Default::default() };
        let frame = Camera::new(CameraConfig::default(), 4).render(&close, 0.0, CAR, 0.0);
        assert!(frame.depth_mm.iter().all(|&d| d == 0));
    }

    /// What the car's own software makes of the picture: the repo's depth obstacle scan
    /// has to find a curb and a drop-off (neither visible to the lidar) in the rendered
    /// depth, and nothing on an empty floor, with depth as coarse as the real camera's.
    #[test]
    fn the_repos_depth_scan_finds_a_curb_and_a_drop_off() {
        let cfg = CameraConfig::default();
        let cal = CameraCalibration::configured(cfg.hfov_deg, cfg.x, cfg.z, cfg.pitch_deg);
        let scan_of = |world: &World| {
            let frame = Camera::new(cfg.clone(), 5).render(world, 0.0, v2(0.0, 0.0), 0.0);
            depth_scan(&frame.depth_le_bytes(), 640, 400, 640, &cal, &DepthScanParams::default()).unwrap()
        };
        let range_at = |scan: &robocar_autonomy::depth_scan::DepthScan, deg: f64| {
            let i = ((deg.to_radians() as f32 - scan.angle_min) / scan.angle_increment).floor() as usize;
            scan.ranges[i]
        };

        // An empty car park: no obstacle anywhere.
        let empty = scan_of(&World::default());
        assert!(empty.ranges.iter().all(|r| r.is_infinite()), "false obstacles on a flat floor: {:?}", empty.ranges.iter().filter(|r| r.is_finite()).collect::<Vec<_>>());

        // A curb 10 cm high across the way, its near face 1.5 m ahead of the rear axle.
        let curb = World { obstacles: vec![Obstacle::boxed("curb", "curb", v2(1.6, 0.0), 0.2, 4.0, 0.0, 0.0, 0.10, CONCRETE)], ..Default::default() };
        let scan = scan_of(&curb);
        for deg in [-20.0, 0.0, 20.0] {
            let want = 1.5 / f64::to_radians(deg).cos();
            let got = range_at(&scan, deg) as f64;
            // Depth comes in steps of 5 cm at 1.1 m from the camera.
            assert!((got - want).abs() < 0.12, "curb at {deg} degrees: {got} instead of {want}");
        }

        // A drop-off (0.5 m down) beginning 1.8 m ahead of the rear axle.
        let dock = World { drops: vec![drop_off("dock", v2(1.8, -5.0), v2(8.0, 5.0), 0.5)], ..Default::default() };
        let scan = scan_of(&dock);
        assert!(scan.drop_points > 100);
        let got = range_at(&scan, 0.0) as f64;
        assert!((got - 1.8).abs() < 0.25, "edge of the drop: {got}");
    }

    /// The detector learns the camera's height and tilt from the floor it sees
    /// (`auto_calibrate`), then uses them to tell floor from obstacle. Mount the simulated
    /// camera differently from what the configuration says and let the repo's calibrator
    /// watch the rendered depth as the node does: it has to find the true mounting, and
    /// the floor must not turn into obstacles.
    ///
    /// Measured over 40 frames while writing this: a single fit is rough (the plane
    /// through three points, never refined: height within 3 cm, tilt within 3 degrees of
    /// the truth), the median the node keeps is good (3 mm, 0.2 degrees).
    #[test]
    fn the_repos_calibrator_learns_the_mounting_from_the_rendered_floor() {
        use robocar_autonomy::camera_calib::AutoCalibrator;
        let cfg = CameraConfig { z: 0.26, pitch_deg: 6.0, ..Default::default() };
        let mut cam = Camera::new(cfg.clone(), 6);
        let configured = CameraCalibration::configured(cfg.hfov_deg, cfg.x, 0.20, 0.0);
        let mut auto = AutoCalibrator::new(configured, None);
        let mut last = Vec::new();
        for _ in 0..9 {
            last = cam.render(&World::default(), 0.0, v2(0.0, 0.0), 0.0).depth_le_bytes();
            let g = fit_ground(&last, 640, 400, 640, cfg.hfov_deg).expect("a floor is found");
            assert!((g.height - 0.26).abs() < 0.05 && (g.pitch_deg - 6.0).abs() < 4.0 && g.roll_deg.abs() < 3.0, "{g:?}");
            auto.add_ground(g);
        }
        assert!(auto.cal.ground_fits > 0);
        assert!((auto.cal.height - 0.26).abs() < 0.01, "height {}", auto.cal.height);
        assert!((auto.cal.pitch_deg - 6.0).abs() < 0.6, "pitch {}", auto.cal.pitch_deg);
        let scan = depth_scan(&last, 640, 400, 640, &auto.cal, &DepthScanParams::default()).unwrap();
        assert!(scan.ranges.iter().all(|r| r.is_infinite()), "the floor is seen as an obstacle");
        // With the configured (wrong) mounting the same floor is full of obstacles or
        // drops: the reason the node waits for the first fits.
        let wrong = depth_scan(&last, 640, 400, 640, &configured, &DepthScanParams::default()).unwrap();
        assert!(wrong.ranges.iter().any(|r| r.is_finite()));
    }

    #[test]
    fn people_and_walls_are_in_the_picture_and_frames_differ_in_noise_only() {
        let world = World {
            walls: vec![wall("back", v2(6.0, -6.0), v2(6.0, 6.0))],
            persons: vec![Person::new("p", keyframes(&[(1.0, 3.0, 0.0), (5.0, 3.0, 0.0)]), false)],
            ..Default::default()
        };
        let mut cam = Camera::new(CameraConfig { subpixel: true, ..Default::default() }, 7);
        let before = cam.render(&world, 0.0, CAR, 0.0);
        let with = cam.render(&world, 2.0, CAR, 0.0);
        // Before the person appears the centre shows the wall at 6 m, then the person's
        // legs (dark) at 2.8 m.
        assert!((before.depth(320, 200) as f64 / 1000.0 - 6.0).abs() < 1.0);
        assert!((with.depth(320, 200) as f64 / 1000.0 - 2.8).abs() < 0.15, "{}", with.depth(320, 200));
        let legs = with.pixel(320, 200);
        assert!(legs.iter().all(|&c| c < 90), "{legs:?}");
        // The shirt is above the camera's 0.2 m by 0.65 m or more: row 200 - f * 0.9 / 2.8.
        let shirt = with.pixel(320, 60);
        assert!(shirt[2] > shirt[0] + 20, "{shirt:?}");
        // Two frames of the same scene: the same picture up to sensor noise.
        let again = cam.render(&world, 2.0, CAR, 0.0);
        assert_ne!(with.rgb, again.rgb);
        let max_diff = with.rgb.iter().zip(&again.rgb).map(|(a, b)| a.abs_diff(*b)).max().unwrap();
        // Gaussian grain of 1.5 grey levels a frame by day: the difference of two frames
        // has 2.1, and the largest of 256 000 pixels' differences is about five times that.
        assert!(max_diff <= 14, "{max_diff}");
        // The same seed and frame number give the same frame.
        let mut twin = Camera::new(CameraConfig { subpixel: true, ..Default::default() }, 7);
        assert_eq!(twin.render(&world, 0.0, CAR, 0.0), before);
    }

    #[test]
    fn image_files() {
        // Published check values.
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        assert_eq!(adler32(b"Wikipedia"), 0x11E6_0398);
        let cfg = CameraConfig { width: 64, height: 40, ..Default::default() };
        let world = World { obstacles: vec![Obstacle::cone("c", v2(1.5, 0.0))], ..Default::default() };
        let frame = Camera::new(cfg, 8).render(&world, 0.0, CAR, 0.0);
        let dir = tempfile::tempdir().unwrap();
        frame.write_ppm(&dir.path().join("f.ppm")).unwrap();
        frame.write_depth_pgm(&dir.path().join("f.pgm")).unwrap();
        frame.write_png(&dir.path().join("f.png")).unwrap();
        frame.write_depth_png(&dir.path().join("d.png"), 8.0).unwrap();
        let ppm = std::fs::read(dir.path().join("f.ppm")).unwrap();
        assert!(ppm.starts_with(b"P6\n64 40\n255\n") && ppm.len() == 13 + 64 * 40 * 3);
        assert_eq!(&ppm[13..], &frame.rgb[..]);
        let pgm = std::fs::read(dir.path().join("f.pgm")).unwrap();
        assert!(pgm.starts_with(b"P5\n64 40\n65535\n") && pgm.len() == 15 + 64 * 40 * 2);
        // The first pixel with depth, big-endian.
        let i = frame.depth_mm.iter().position(|&d| d != 0).unwrap();
        assert_eq!(u16::from_be_bytes([pgm[15 + 2 * i], pgm[16 + 2 * i]]), frame.depth_mm[i]);
        assert_eq!(frame.depth_le_bytes()[2 * i..2 * i + 2], frame.depth_mm[i].to_le_bytes());
        // PNG: signature, IHDR with the size, one stored IDAT, IEND.
        let png = std::fs::read(dir.path().join("f.png")).unwrap();
        assert_eq!(&png[..8], &[0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A]);
        assert_eq!(&png[12..16], b"IHDR");
        assert_eq!((u32::from_be_bytes(png[16..20].try_into().unwrap()), u32::from_be_bytes(png[20..24].try_into().unwrap())), (64, 40));
        assert_eq!(crc32(&png[12..29]), u32::from_be_bytes(png[29..33].try_into().unwrap()));
        assert_eq!(&png[png.len() - 8..png.len() - 4], b"IEND");
        // Raw size plus zlib and chunk overhead.
        assert_eq!(png.len(), 8 + 25 + (12 + 2 + 5 + (64 * 3 + 1) * 40 + 4) + 12);
    }

    /// A picture 40 x 120: red above, green below, the 11 columns on the left transparent
    /// (and white, which must never show).
    fn flag() -> Sprite {
        let (w, h) = (40, 120);
        let mut rgba = Vec::new();
        for y in 0..h {
            for x in 0..w {
                let top = y < h / 2;
                rgba.extend_from_slice(&if x < 11 { [255, 255, 255, 0] } else { [if top { 230 } else { 20 }, if top { 20 } else { 200 }, 20, 255] });
            }
        }
        Sprite::from_rgba(w, h, rgba)
    }

    fn is_red(p: [u8; 3]) -> bool {
        p[0] > 200 && p[1] < 50
    }

    fn is_green(p: [u8; 3]) -> bool {
        p[1] > 170 && p[0] < 50
    }

    #[test]
    fn a_person_is_drawn_with_the_photograph_when_there_is_one() {
        // A person 1.8 m tall 3 m ahead, seen from half their height.
        let mut person = Person::new("p", keyframes(&[(0.0, 3.0, 0.0)]), true);
        person.height = 1.8;
        let world = World { persons: vec![person], ..Default::default() };
        let mut cam = Camera::new(CameraConfig { z: 0.9, ..ideal() }, 9);
        cam.person_sprite = Some(std::sync::Arc::new(flag()));
        let frame = cam.render(&world, 0.0, CAR, 0.0);
        // The picture stands against the front of the body (3 m - 0.8 * 0.25 m = 2.8 m
        // away): 1.8 m are 299 px there (f = 465.6 px), and a third of that across.
        let at_picture = |u: usize, v: usize| (frame.depth(u, v) as i32 - 2800).abs() <= 2;
        assert!(is_red(frame.pixel(330, 150)) && at_picture(330, 150), "{:?} {}", frame.pixel(330, 150), frame.depth(330, 150));
        assert!(is_green(frame.pixel(330, 250)) && at_picture(330, 250), "{:?} {}", frame.pixel(330, 250), frame.depth(330, 250));
        // Head and feet: 150 px above and below the centre row.
        assert!(is_red(frame.pixel(330, 55)) && !is_red(frame.pixel(330, 45)));
        assert!(is_green(frame.pixel(330, 345)) && !is_green(frame.pixel(330, 355)));
        // 50 px either side of the centre column, and the left quarter of that is
        // transparent: the sky shows through (no depth), and the ground below the horizon.
        assert!(at_picture(365, 150) && frame.depth(375, 150) == 0);
        assert!(at_picture(300, 150) && frame.depth(285, 150) == 0 && frame.depth(265, 150) == 0);
        assert!(frame.depth(285, 250) > 5000 && !is_green(frame.pixel(285, 250)));
        // Nothing of the plain figure is left: its shirt would be blue at the centre.
        assert!(is_red(frame.pixel(320, 190)));

        // From far away the picture is drawn from its smaller copies, and stays a picture.
        let far = World { persons: vec![Person::new("p", keyframes(&[(0.0, 12.2, 0.0)]), true)], ..Default::default() };
        let frame = cam.render(&far, 0.0, CAR, 0.0);
        // 12 m to the picture: 1.7 m are 66 px; the camera is 0.9 m up: rows 169 to 235.
        assert!(is_red(frame.pixel(322, 180)) && is_green(frame.pixel(322, 225)), "{:?} {:?}", frame.pixel(322, 180), frame.pixel(322, 225));
        assert!((frame.depth(322, 180) as i32 - 12_000).abs() <= 2);
    }

    #[test]
    fn a_photograph_is_read_from_a_file_and_cut_to_the_rectangle_asked_for() {
        // 8 x 6, every pixel its own colour.
        let rgb: Vec<u8> = (0..6u8).flat_map(|y| (0..8u8).flat_map(move |x| [x * 30, y * 40, 7])).collect();
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("p.png");
        std::fs::write(&path, png_rgb(8, 6, &rgb)).unwrap();
        let path = path.to_str().unwrap();

        let whole = Sprite::load(path).unwrap();
        assert_eq!(whole.size(), (8, 6));
        assert_eq!(whole.sample(0.5 / 8.0, 0.5 / 6.0, 1.0), ([0.0, 0.0, 7.0], 1.0));
        assert_eq!(whole.sample(7.5 / 8.0, 5.5 / 6.0, 1.0), ([210.0, 200.0, 7.0], 1.0));

        let cut = Sprite::load(&format!("{path}#2,1,6,5")).unwrap();
        assert_eq!((cut.size(), cut.aspect()), ((4, 4), 1.0));
        assert_eq!(cut.sample(0.5 / 4.0, 0.5 / 4.0, 1.0), ([60.0, 40.0, 7.0], 1.0));
        assert_eq!(cut.sample(3.5 / 4.0, 3.5 / 4.0, 1.0), ([150.0, 160.0, 7.0], 1.0));
        // Two pixels of the picture to one of the image: the average of each 2 x 2 block.
        assert_eq!(cut.sample(0.25, 0.25, 2.0), ([75.0, 60.0, 7.0], 1.0));

        for bad in [format!("{path}#2,1,9,5"), format!("{path}#4,1,4,5"), format!("{path}#1,2,3"), format!("{path}#a,b,c,d"), format!("{}/none.png", dir.path().display())] {
            assert!(Sprite::load(&bad).is_err(), "{bad}");
        }
        let mut cam = Camera::new(CameraConfig { person_photo: Some(format!("{path}#2,1,6,5")), ..Default::default() }, 1);
        assert_eq!(cam.load_person_photo(), Ok(true));
        assert_eq!(cam.person_sprite.as_deref(), Some(&cut));
        cam.cfg.person_photo = None;
        assert_eq!((cam.load_person_photo(), cam.person_sprite.is_none()), (Ok(false), true));
    }

    #[test]
    fn transparent_pixels_do_not_colour_the_outline_of_the_smaller_copies() {
        let s = flag();
        // Column 10 is transparent and white, column 11 opaque and red: at half size they
        // share a pixel, which is half opaque and as red as before.
        let red = |rgb: [f64; 3]| rgb.iter().zip([230.0, 20.0, 20.0]).all(|(a, b)| (a - b).abs() < 1e-9);
        let (rgb, alpha) = s.sample(5.5 / 20.0, 0.25, 2.0);
        assert!((alpha - 0.5).abs() < 0.01 && red(rgb), "{rgb:?} {alpha}");
        // So is what lies between a transparent and an opaque pixel of the original.
        let (rgb, alpha) = s.sample(11.0 / 40.0, 0.25, 1.0);
        assert!((alpha - 0.5).abs() < 1e-9 && red(rgb), "{rgb:?} {alpha}");
        assert_eq!(s.sample(0.05, 0.25, 4.0).1, 0.0);
        // However small it is drawn, something is left of it.
        assert!(s.sample(0.9, 0.9, 64.0).1 > 0.5);
    }
}
