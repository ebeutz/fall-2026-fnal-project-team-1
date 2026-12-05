//! Finding the track's yellow centre line in the colour image, and placing it on the
//! ground in the car frame (x forward of the rear axle, y to the left).
//!
//! Nothing here is a fixed colour threshold or a region of interest set by hand:
//!
//! 1. **Where the floor is.** The camera calibration (`camera_calib`: height and tilt from
//!    the floor in the stereo depth) says which rows of the image show the floor and how
//!    far away each one is. Rows above `max_range` (and above the horizon) are not looked
//!    at. Without a floor (`ground_fits == 0`) nothing can be placed, and nothing is.
//! 2. **Colour relative to the floor.** The image is sampled on a grid of 2 x 2 pixel
//!    blocks (about 320 x 200 on the OAK-D's 640 x 400). Each block's colour is divided,
//!    channel by channel, by the median colour of the floor around it (bands of rows, cut
//!    into four tiles across, unless a tile is mostly line). That removes the colour and
//!    the brightness of the light: sunlight, shade under a blue sky, warm sodium or cold
//!    LED street lights and indoor lamps all leave a grey floor grey, and the paint keeps
//!    the colour it has relative to the floor. Each block becomes three numbers
//!    ([`Feature`]): hue and saturation in an opponent-colour plane (yellow is about 80°,
//!    cone orange about 50°, white and grey have no saturation) and its brightness
//!    relative to the floor.
//! 3. **The colour gate** is the learnt colour of this line ([`ColourModel`], see
//!    `line_colour`) when there is one, always inside a broad prior for yellow
//!    ([`PRIOR`]). The prior keeps orange cones, white lines and the floor out whatever
//!    is learnt.
//! 4. **Shape and place, not colour, decide what is line.** Blocks that pass are grouped
//!    into connected marks. Each mark is placed on the ground; a mark wider than a line
//!    (a yellowish patch of floor, a leaf pile) or one that stands above the floor in the
//!    stereo depth (a yellow bag, a box, a shoe) is dropped. Then a **marcher** walks the
//!    marks from the one nearest the car, 10 cm at a time, keeping its direction, and
//!    jumps gaps of up to `max_gap` along the way it was going: that bridges the dashes,
//!    follows curves, and goes straight across where a figure-eight crosses itself.
//!
//! The result ([`LineFix`]) is the line as points on the ground about 0.1 m apart, the
//! offset and direction of the line at the car, its curvature, how much of it was seen,
//! and the pixels of the marks it was made of, from which `line_colour` learns.

use crate::camera_calib::CameraCalibration;

/// Hue (deg), saturation and log brightness of a block relative to the floor around it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Feature {
    pub hue: f64,
    pub sat: f64,
    /// ln(brightness / floor brightness).
    pub lnl: f64,
}

impl Feature {
    /// `bal`: the block's colour divided channel by channel by the floor's.
    pub fn from_balanced(bal: [f64; 3]) -> Option<Feature> {
        let sum = bal[0] + bal[1] + bal[2];
        if !(sum > 0.03) {
            return None;
        }
        let c1 = (bal[0] - bal[1]) / sum;
        let c2 = ((bal[0] + bal[1]) / 2.0 - bal[2]) / sum;
        Some(Feature { hue: c2.atan2(c1).to_degrees(), sat: c1.hypot(c2), lnl: (sum / 3.0).ln() })
    }

    /// The balanced colour of a feature (the inverse of `from_balanced`).
    pub fn to_balanced(&self) -> [f64; 3] {
        let sum = 3.0 * self.lnl.exp();
        let (c1, c2) = (self.sat * self.hue.to_radians().cos(), self.sat * self.hue.to_radians().sin());
        let m = sum * (1.0 + c2) / 3.0;
        [m + c1 * sum / 2.0, m - c1 * sum / 2.0, m - c2 * sum]
    }
}

/// A broad prior for the yellow of road and track paint, relative to the floor: from
/// amber (70°, yellower than any cone orange, which is 40 to 55°) to greenish yellow, at
/// least slightly saturated, and not much darker than the floor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Prior {
    pub hue_min: f64,
    pub hue_max: f64,
    pub sat_min: f64,
    pub lnl_min: f64,
}

pub const PRIOR: Prior = Prior { hue_min: 62.0, hue_max: 120.0, sat_min: 0.10, lnl_min: -0.8 };

impl Prior {
    pub fn admits(&self, f: &Feature) -> bool {
        f.hue >= self.hue_min && f.hue <= self.hue_max && f.sat >= self.sat_min && f.lnl >= self.lnl_min
    }
}

/// A learnt line colour: a Gaussian in (hue, saturation, ln brightness).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ColourModel {
    pub mean: [f64; 3],
    /// Covariance, row by row.
    pub cov: [[f64; 3]; 3],
}

/// Smallest and largest standard deviations a learnt colour may have: hue (deg),
/// saturation, ln brightness. Below the smallest, camera noise would throw out good
/// line; above the largest, the model would be no better than the prior.
pub const SIGMA_MIN: [f64; 3] = [2.5, 0.025, 0.06];
pub const SIGMA_MAX: [f64; 3] = [12.0, 0.15, 0.5];

impl ColourModel {
    pub fn vector(f: &Feature) -> [f64; 3] {
        [f.hue, f.sat, f.lnl]
    }

    /// Squared Mahalanobis distance of a feature from the model.
    pub fn distance2(&self, f: &Feature) -> f64 {
        let d = [f.hue - self.mean[0], f.sat - self.mean[1], f.lnl - self.mean[2]];
        match invert3(&self.cov) {
            Some(inv) => (0..3).map(|i| (0..3).map(|j| d[i] * inv[i][j] * d[j]).sum::<f64>()).sum(),
            None => f64::INFINITY,
        }
    }

    /// The covariance with each standard deviation held within [`SIGMA_MIN`], [`SIGMA_MAX`].
    pub fn bounded(mut self) -> ColourModel {
        for i in 0..3 {
            let s = self.cov[i][i].max(0.0).sqrt();
            let t = s.clamp(SIGMA_MIN[i], SIGMA_MAX[i]);
            let k = if s > 1e-12 { t / s } else { 0.0 };
            for j in 0..3 {
                self.cov[i][j] *= k;
                self.cov[j][i] *= k;
            }
            if s <= 1e-12 {
                self.cov[i][i] = t * t;
            }
        }
        // Correlations a little under 1, so the matrix stays invertible.
        for i in 0..3 {
            for j in 0..3 {
                if i != j {
                    let lim = 0.95 * (self.cov[i][i] * self.cov[j][j]).sqrt();
                    self.cov[i][j] = self.cov[i][j].clamp(-lim, lim);
                }
            }
        }
        self
    }
}

pub(crate) fn invert3(m: &[[f64; 3]; 3]) -> Option<[[f64; 3]; 3]> {
    let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    if !(det.abs() > 1e-300) {
        return None;
    }
    let c = |a: usize, b: usize, c: usize, d: usize| m[a][b] * m[c][d] - m[a][d] * m[c][b];
    let inv = [
        [c(1, 1, 2, 2), -c(0, 1, 2, 2), c(0, 1, 1, 2)],
        [-c(1, 0, 2, 2), c(0, 0, 2, 2), -c(0, 0, 1, 2)],
        [c(1, 0, 2, 1), -c(0, 0, 2, 1), c(0, 0, 1, 1)],
    ];
    Some(inv.map(|row| row.map(|v| v / det)))
}

/// How far (squared Mahalanobis) from a learnt colour a block may be and still count.
pub const GATE2: f64 = 14.0;

/// Which colours count as line in a frame.
#[derive(Clone, Copy, Debug)]
pub struct Gate {
    pub prior: Prior,
    pub model: Option<ColourModel>,
}

impl Gate {
    pub fn admits(&self, f: &Feature) -> bool {
        self.prior.admits(f) && self.model.is_none_or(|m| m.distance2(f) <= GATE2)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct LineParams {
    /// Farthest point looked at, m along the ground from the camera.
    pub max_range: f64,
    /// Longest gap bridged between two marks, m (the gap between dashes, a worn bit).
    pub max_gap: f64,
    /// A mark wider than this (m on the ground) is not line.
    pub max_width: f64,
    /// Steps of the marcher, m.
    pub step: f64,
    /// Longest line followed, m.
    pub max_length: f64,
}

impl Default for LineParams {
    fn default() -> Self {
        LineParams { max_range: 4.0, max_gap: 1.0, max_width: 0.22, step: 0.1, max_length: 8.0 }
    }
}

/// Access to an aligned 16UC1 depth image (millimetres, little-endian, 0 = none).
#[derive(Clone, Copy, Debug)]
pub struct DepthImage<'a> {
    pub data: &'a [u8],
    pub width: usize,
    pub height: usize,
    /// Row length in pixels.
    pub stride: usize,
}

impl DepthImage<'_> {
    /// Depth in metres at colour pixel (u, v) of a `w` x `h` colour image.
    fn at(&self, u: usize, v: usize, w: usize, h: usize) -> Option<f64> {
        let (x, y) = (u * self.width / w.max(1), v * self.height / h.max(1));
        if x >= self.width || y >= self.height {
            return None;
        }
        let i = (y * self.stride + x) * 2;
        let mm = u16::from_le_bytes([*self.data.get(i)?, *self.data.get(i + 1)?]);
        (mm > 0).then(|| mm as f64 / 1000.0)
    }

    fn usable(&self) -> bool {
        self.width > 0 && self.height > 0 && self.stride >= self.width && self.data.len() >= self.stride * self.height * 2
    }
}

/// One mark (connected blocks of line colour) on the ground.
#[derive(Clone, Debug)]
pub struct Mark {
    /// Ground points (car frame) of its blocks, and the blocks' features.
    pub points: Vec<(f64, f64)>,
    pub features: Vec<Feature>,
    /// Length along its main axis and width across it, m.
    pub length: f64,
    pub width: f64,
    pub centre: (f64, f64),
    /// Main axis (unit vector).
    pub axis: (f64, f64),
    /// Why it was dropped, if it was.
    pub rejected: Option<&'static str>,
    /// How yellow the blocks around it are, relative to its own yellowness.
    pub surround: f64,
}

/// The line found in one frame.
#[derive(Clone, Debug, Default)]
pub struct LineFix {
    pub found: bool,
    /// Along the line, nearest the car first, about `step` apart (car frame, m).
    pub points: Vec<(f64, f64)>,
    pub offset: f64,
    pub heading: f64,
    pub curvature: f64,
    /// Length of line seen, m.
    pub range: f64,
    /// Marks the line was made of.
    pub segments: usize,
    pub confidence: f64,
    /// The camera knows the floor: lines can be placed at all.
    pub camera_ready: bool,
    /// Features of the blocks of the marks the line was made of.
    pub features: Vec<Feature>,
    /// The floor's median colour (raw RGB) in this frame.
    pub floor: [f64; 3],
    /// Every line-coloured mark found, line or not (for tests and for the annotated image).
    pub marks: Vec<Mark>,
    /// Image blocks (u, v, in pixels) of the line, for the annotated image.
    pub pixels: Vec<(u32, u32)>,
}

/// The image sampled in 2 x 2 blocks below the horizon, with the floor colour per tile.
struct Grid {
    step: usize,
    gw: usize,
    /// First grid row that shows floor within range.
    gy0: usize,
    gh: usize,
    /// Feature per block (None: too dark to tell).
    feat: Vec<Option<Feature>>,
    /// Ground depth (m along the optical axis) of each grid row.
    z: Vec<f64>,
    floor: [f64; 3],
    /// Per band of rows: the least saturation that is not camera noise (three times the
    /// median saturation of the floor relative to itself).
    noise_sat: Vec<f64>,
}

const TILES_ACROSS: usize = 4;
const BAND_ROWS: usize = 12;

/// Per-channel histograms of 8-bit values.
#[derive(Clone)]
struct Hist {
    h: [[u32; 256]; 3],
    n: u32,
}

impl Hist {
    fn new() -> Hist {
        Hist { h: [[0; 256]; 3], n: 0 }
    }

    fn add(&mut self, c: [f32; 3]) {
        for ch in 0..3 {
            self.h[ch][(c[ch] + 0.5).clamp(0.0, 255.0) as usize] += 1;
        }
        self.n += 1;
    }

    /// Median of each channel, interpolated within the bin (dark floors have few levels).
    fn median(&self) -> [f64; 3] {
        [0, 1, 2].map(|ch| {
            let half = self.n as f64 / 2.0;
            let mut acc = 0.0;
            for (i, &c) in self.h[ch].iter().enumerate() {
                let next = acc + c as f64;
                if next >= half && c > 0 {
                    return i as f64 - 0.5 + (half - acc) / c as f64;
                }
                acc = next;
            }
            128.0
        })
    }
}

/// Saturation of colour `c` relative to `reference` (no hue: cheaper than a Feature).
fn rel_sat(c: [f32; 3], reference: [f64; 3]) -> f64 {
    let b = [0, 1, 2].map(|ch| c[ch] as f64 / reference[ch].max(1.0));
    let sum = b[0] + b[1] + b[2];
    if sum <= 1e-6 {
        return 0.0;
    }
    ((b[0] - b[1]) / sum).hypot(((b[0] + b[1]) / 2.0 - b[2]) / sum)
}

/// Median of saturations in [0, 0.5) (bins of 0.005).
fn median_sat(sats: &[f64]) -> f64 {
    let mut h = [0u32; 100];
    for &s in sats {
        h[((s / 0.005) as usize).min(99)] += 1;
    }
    let mut acc = 0;
    for (i, &c) in h.iter().enumerate() {
        acc += c;
        if acc as usize * 2 >= sats.len() {
            return (i as f64 + 0.5) * 0.005;
        }
    }
    0.5
}

impl Grid {
    fn build(rgb: &[u8], w: usize, h: usize, cal: &CameraCalibration, max_range: f64) -> Option<Grid> {
        let step = (w / 320).max(1);
        let (gw, gh) = (w / step, h / step);
        if gw < 8 || gh < 8 || rgb.len() < w * h * 3 {
            return None;
        }
        // Floor rows: the ground is in range there.
        let (wu, hu) = (w as u32, h as u32);
        let mut z = vec![f64::INFINITY; gh];
        let mut gy0 = gh;
        for (gy, zz) in z.iter_mut().enumerate() {
            let v = (gy * step) as f64 + step as f64 / 2.0;
            if let Some(d) = cal.ground_depth(v, wu, hu) {
                // Distance along the ground, from the camera.
                let (x, _) = cal.to_car(w as f64 / 2.0, v, d, wu, hu);
                if x - cal.x <= max_range && d > 0.05 {
                    *zz = d;
                    gy0 = gy0.min(gy);
                }
            }
        }
        if gy0 + 4 >= gh {
            return None;
        }
        let rows = gh - gy0;
        let mut block = vec![[0f32; 3]; gw * rows];
        for gy in 0..rows {
            let y0 = (gy0 + gy) * step;
            for gx in 0..gw {
                let x0 = gx * step;
                let mut s = [0u32; 3];
                for dy in 0..step {
                    let row = (y0 + dy) * w;
                    for dx in 0..step {
                        let i = (row + x0 + dx) * 3;
                        s[0] += rgb[i] as u32;
                        s[1] += rgb[i + 1] as u32;
                        s[2] += rgb[i + 2] as u32;
                    }
                }
                let n = (step * step) as f32;
                block[gy * gw + gx] = [s[0] as f32 / n, s[1] as f32 / n, s[2] as f32 / n];
            }
        }
        // Floor colour per tile: the median of each channel over the blocks whose colour
        // is plain relative to the band's median (so neither the line, where it fills
        // much of a tile close to the camera, nor a coloured patch tints the floor).
        // "Plain" is measured against the camera noise, in every direction alike, so
        // that leaving blocks out does not itself shift the floor's colour.
        let bands = rows.div_ceil(BAND_ROWS);
        let tile_w = gw.div_ceil(TILES_ACROSS);
        let mut tile_ref = vec![[0f64; 3]; bands * TILES_ACROSS];
        let mut all = Hist::new();
        let mut sats = Vec::with_capacity(gw * BAND_ROWS);
        for b in 0..bands {
            let band_rows = b * BAND_ROWS..((b + 1) * BAND_ROWS).min(rows);
            let mut band = Hist::new();
            for gy in band_rows.clone() {
                for gx in 0..gw {
                    band.add(block[gy * gw + gx]);
                }
            }
            let band_med = band.median();
            sats.clear();
            for gy in band_rows.clone() {
                for gx in 0..gw {
                    sats.push(rel_sat(block[gy * gw + gx], band_med));
                }
            }
            let plain = (2.5 * median_sat(&sats)).max(0.08);
            let mut tiles = vec![Hist::new(); TILES_ACROSS];
            for (k, gy) in band_rows.enumerate() {
                for gx in 0..gw {
                    if sats[k * gw + gx] <= plain {
                        let c = block[gy * gw + gx];
                        tiles[gx / tile_w].add(c);
                        all.add(c);
                    }
                }
            }
            for (ti, t) in tiles.iter().enumerate() {
                tile_ref[b * TILES_ACROSS + ti] = if t.n < 16 { band_med } else { t.median() };
            }
        }
        let floor = if all.n > 0 { all.median() } else { [128.0; 3] };
        let mut feat = vec![None; gw * rows];
        for gy in 0..rows {
            let b = gy / BAND_ROWS;
            for gx in 0..gw {
                let r = tile_ref[b * TILES_ACROSS + gx / tile_w];
                let c = block[gy * gw + gx];
                // A floor so dark that its colour is noise tells nothing.
                if r.iter().sum::<f64>() < 9.0 {
                    continue;
                }
                let bal = [0, 1, 2].map(|ch| c[ch] as f64 / r[ch].max(3.0));
                feat[gy * gw + gx] = Feature::from_balanced(bal);
            }
        }
        let noise_sat = (0..bands)
            .map(|b| {
                let s: Vec<f64> = feat[b * BAND_ROWS * gw..((b + 1) * BAND_ROWS).min(rows) * gw].iter().flatten().map(|f| f.sat).collect();
                if s.is_empty() { 1.0 } else { 2.5 * median_sat(&s) }
            })
            .collect();
        Some(Grid { step, gw, gy0, gh, feat, z, floor, noise_sat })
    }

    fn rows(&self) -> usize {
        self.gh - self.gy0
    }

    /// Pixel centre of block (gx, gy) (gy counted from gy0).
    fn pixel(&self, gx: usize, gy: usize) -> (f64, f64) {
        ((gx * self.step) as f64 + self.step as f64 / 2.0, ((gy + self.gy0) * self.step) as f64 + self.step as f64 / 2.0)
    }
}

/// Find the line in an `rgb8` image `w` x `h`. `prev`: the line of the frame before (car
/// frame), to keep to the same line when there are several candidates.
pub fn find_line(rgb: &[u8], w: usize, h: usize, depth: Option<DepthImage>, cal: &CameraCalibration, gate: &Gate, prev: Option<&[(f64, f64)]>, p: &LineParams) -> LineFix {
    let mut fix = LineFix::default();
    if cal.ground_fits == 0 {
        return fix;
    }
    fix.camera_ready = true;
    let Some(grid) = Grid::build(rgb, w, h, cal, p.max_range) else { return fix };
    fix.floor = grid.floor;
    let depth = depth.filter(|d| d.usable());
    let (gw, rows) = (grid.gw, grid.rows());
    let (wu, hu) = (w as u32, h as u32);
    let mask: Vec<bool> = grid.feat.iter().enumerate().map(|(i, f)| f.as_ref().is_some_and(|f| f.sat >= grid.noise_sat[i / gw / BAND_ROWS] && gate.admits(f))).collect();

    // Connected marks (8-neighbours).
    let mut seen = vec![false; gw * rows];
    // Which mark a block belongs to (its number + 1), or is next to (u32::MAX - number - 1).
    let mut stamp = vec![0u32; gw * rows];
    let mut stack = Vec::new();
    let mut marks: Vec<(Mark, Vec<usize>)> = Vec::new();
    // Ground footprint of one block per grid row: across (m per block at that depth) and
    // along (the ground distance between this row and the next).
    let along: Vec<f64> = (0..rows)
        .map(|gy| {
            let (u, v) = grid.pixel(gw / 2, gy);
            let z0 = grid.z[gy + grid.gy0];
            let x0 = cal.to_car(u, v, z0, wu, hu).0;
            let v1 = v + grid.step as f64;
            match cal.ground_depth(v1, wu, hu) {
                Some(z1) => (x0 - cal.to_car(u, v1, z1, wu, hu).0).abs(),
                None => 0.3,
            }
        })
        .collect();
    let focal = cal.focal_px(wu);
    for start in 0..gw * rows {
        if !mask[start] || seen[start] {
            continue;
        }
        seen[start] = true;
        stack.push(start);
        let mut cells = Vec::new();
        while let Some(c) = stack.pop() {
            cells.push(c);
            let (cx, cy) = ((c % gw) as i64, (c / gw) as i64);
            for dy in -1..=1 {
                for dx in -1..=1 {
                    let (nx, ny) = (cx + dx, cy + dy);
                    if nx < 0 || ny < 0 || nx >= gw as i64 || ny >= rows as i64 {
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
        if cells.len() < 2 {
            continue;
        }
        let mut pts = Vec::with_capacity(cells.len());
        let mut feats = Vec::with_capacity(cells.len());
        let mut area = 0.0;
        let (mut above, mut with_depth) = (0, 0);
        for &c in &cells {
            let (gx, gy) = (c % gw, c / gw);
            let (u, v) = grid.pixel(gx, gy);
            let z = grid.z[gy + grid.gy0];
            pts.push(cal.to_car(u, v, z, wu, hu));
            if let Some(f) = grid.feat[c] {
                feats.push(f);
            }
            area += along[gy] * grid.step as f64 * z / focal;
            if let Some(d) = depth.and_then(|d| d.at(u as usize, v as usize, w, h)) {
                with_depth += 1;
                // Nearer than the floor there: something standing on it.
                if d < 0.85 * z - 0.05 {
                    above += 1;
                }
            }
        }
        let n = pts.len() as f64;
        let centre = (pts.iter().map(|p| p.0).sum::<f64>() / n, pts.iter().map(|p| p.1).sum::<f64>() / n);
        let (mut sxx, mut sxy, mut syy) = (0.0, 0.0, 0.0);
        for p in &pts {
            let (dx, dy) = (p.0 - centre.0, p.1 - centre.1);
            sxx += dx * dx;
            sxy += dx * dy;
            syy += dy * dy;
        }
        let ang = 0.5 * (2.0 * sxy).atan2(sxx - syy);
        let axis = (ang.cos(), ang.sin());
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for p in &pts {
            let s = (p.0 - centre.0) * axis.0 + (p.1 - centre.1) * axis.1;
            lo = lo.min(s);
            hi = hi.max(s);
        }
        let dist = (centre.0 - cal.x).hypot(centre.1);
        // One block's footprint is added to the extent: a mark of one row is not 0 m long.
        let length = hi - lo + along[cells[0] / gw].min(0.3) * 0.5;
        // Width two ways: area over length (a solid mark), and the spread across a curve
        // fitted along it (a mark broken up by noise, like a yellowish patch of floor in
        // dim light, has little area but is still wide).
        let mut m = [[0.0; 3]; 3];
        let mut r = [0.0; 3];
        let sl: Vec<(f64, f64)> = pts.iter().map(|p| {
            let (dx, dy) = (p.0 - centre.0, p.1 - centre.1);
            (dx * axis.0 + dy * axis.1, -dx * axis.1 + dy * axis.0)
        }).collect();
        for &(s, l) in &sl {
            let row = [1.0, s, s * s];
            for i in 0..3 {
                for j in 0..3 {
                    m[i][j] += row[i] * row[j];
                }
                r[i] += row[i] * l;
            }
        }
        let spread = match invert3(&m) {
            Some(inv) if sl.len() >= 6 => {
                let c: Vec<f64> = (0..3).map(|i| (0..3).map(|j| inv[i][j] * r[j]).sum()).collect();
                let ss: f64 = sl.iter().map(|&(s, l)| (l - c[0] - c[1] * s - c[2] * s * s).powi(2)).sum();
                (12.0 * ss / sl.len() as f64).sqrt()
            }
            _ => 0.0,
        };
        let width = (area / length.max(0.02)).max(spread);
        // What is around it: paint lies on floor, so the blocks next to a line are as
        // yellow as the floor (not at all, relative to it). Bits of a yellowish patch
        // that the noise broke up are surrounded by more of the patch. Measured as the
        // mean of the signed yellowness (c2, which noise averages away) of a ring of
        // blocks two to four blocks out, against the mark's own.
        let yellowness = |f: &Feature| f.sat * f.hue.to_radians().sin();
        let own = feats.iter().map(yellowness).sum::<f64>() / feats.len().max(1) as f64;
        let stamp_id = marks.len() as u32 + 1;
        for &c in &cells {
            stamp[c] = stamp_id;
        }
        let (mut ring_sum, mut ring_n) = (0.0, 0);
        for &c in &cells {
            let (cx, cy) = ((c % gw) as i64, (c / gw) as i64);
            for dy in -4..=4i64 {
                for dx in -4..=4i64 {
                    if dx.abs().max(dy.abs()) < 2 {
                        continue;
                    }
                    let (nx, ny) = (cx + dx, cy + dy);
                    if nx < 0 || ny < 0 || nx >= gw as i64 || ny >= rows as i64 {
                        continue;
                    }
                    let n = ny as usize * gw + nx as usize;
                    if stamp[n] == stamp_id || stamp[n] == u32::MAX - stamp_id {
                        continue;
                    }
                    stamp[n] = u32::MAX - stamp_id;
                    if let Some(f) = &grid.feat[n] {
                        ring_sum += yellowness(f);
                        ring_n += 1;
                    }
                }
            }
        }
        let ring = if ring_n >= 8 { ring_sum / ring_n as f64 } else { 0.0 };
        let rejected = if with_depth >= 4 && above * 10 > with_depth * 3 {
            Some("stands above the floor")
        } else if ring > 0.4 * own {
            Some("part of a yellowish patch")
        } else if width > p.max_width + 0.03 * dist {
            Some("too wide for a line")
        } else if length < 0.04 {
            Some("too small")
        } else {
            None
        };
        marks.push((Mark { points: pts, features: feats, length, width, centre, axis, rejected, surround: ring / own.max(1e-6) }, cells));
    }

    // March along the marks.
    let good: Vec<usize> = (0..marks.len()).filter(|&i| marks[i].0.rejected.is_none()).collect();
    let cell = 0.1;
    let mut index: std::collections::HashMap<(i64, i64), Vec<(usize, usize)>> = std::collections::HashMap::new();
    for &mi in &good {
        for (pi, q) in marks[mi].0.points.iter().enumerate() {
            index.entry(((q.0 / cell).floor() as i64, (q.1 / cell).floor() as i64)).or_default().push((mi, pi));
        }
    }
    let near = |c: (f64, f64), r: f64, out: &mut Vec<(usize, usize)>| {
        out.clear();
        let (x0, x1) = (((c.0 - r) / cell).floor() as i64, ((c.0 + r) / cell).floor() as i64);
        let (y0, y1) = (((c.1 - r) / cell).floor() as i64, ((c.1 + r) / cell).floor() as i64);
        for ix in x0..=x1 {
            for iy in y0..=y1 {
                if let Some(v) = index.get(&(ix, iy)) {
                    for &(mi, pi) in v {
                        let q = marks[mi].0.points[pi];
                        if (q.0 - c.0).hypot(q.1 - c.1) <= r {
                            out.push((mi, pi));
                        }
                    }
                }
            }
        }
    };
    // Seeds: the near end of each good mark.
    let cam = (cal.x, 0.0);
    let mut seeds: Vec<(f64, usize)> = good
        .iter()
        .map(|&mi| {
            let m = &marks[mi].0;
            let nearest = m.points.iter().map(|q| (q.0 - cam.0).hypot(q.1 - cam.1)).fold(f64::INFINITY, f64::min);
            // Keep to the line of the frame before, if there was one.
            let off_prev = prev.filter(|l| l.len() >= 2).map(|l| m.points.iter().step_by(3).map(|q| dist_to_polyline(*q, l)).fold(f64::INFINITY, f64::min)).unwrap_or(0.0);
            (nearest + 3.0 * off_prev.min(1.5) - 0.3 * m.length.min(1.0), mi)
        })
        .collect();
    seeds.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut best: Option<(f64, Vec<(f64, f64)>, Vec<usize>)> = None;
    let mut buf = Vec::new();
    for &(_, mi) in seeds.iter().take(4) {
        let m = &marks[mi].0;
        // Start at its end nearest the camera, heading away from the camera along it.
        let start = *m.points.iter().min_by(|a, b| (a.0 - cam.0).hypot(a.1 - cam.1).total_cmp(&(b.0 - cam.0).hypot(b.1 - cam.1))).unwrap();
        near(start, 0.12, &mut buf);
        let mut pos = mean_of(&buf, &marks).unwrap_or(start);
        let radial = ((m.centre.0 - cam.0), (m.centre.1 - cam.1));
        let mut dir = if m.length > 0.12 { m.axis } else { unit(radial) };
        if dir.0 * radial.0 + dir.1 * radial.1 < 0.0 && m.length > 0.12 || (m.length <= 0.12 && dir.0 * (m.centre.0 - start.0) + dir.1 * (m.centre.1 - start.1) < 0.0 && m.length > 0.05) {
            dir = (-dir.0, -dir.1);
        }
        // A mark lying across the view: its axis is no better than the direction of the
        // line before.
        if let Some(l) = prev.filter(|l| l.len() >= 2) {
            let pd = unit((l[l.len().min(4) - 1].0 - l[0].0, l[l.len().min(4) - 1].1 - l[0].1));
            if m.length < 0.25 && dir.0 * pd.0 + dir.1 * pd.1 < 0.5 {
                dir = pd;
            }
        }
        let mut line = vec![pos];
        let mut used = vec![mi];
        let mut turn = 0.0f64;
        let mut walked = 0.0;
        while walked < p.max_length {
            let mut found = None;
            let mut k = 1;
            while (k as f64) * p.step <= p.max_gap + 1e-9 {
                let d = k as f64 * p.step;
                // Along the arc the line was bending on.
                let a = turn * d / 2.0;
                let dd = rotate(dir, a);
                let probe = (pos.0 + dd.0 * d, pos.1 + dd.1 * d);
                let r = if k == 1 { 0.12 } else { 0.12 + 0.12 * d };
                near(probe, r, &mut buf);
                // Only points ahead.
                buf.retain(|&(mj, pj)| {
                    let q = marks[mj].0.points[pj];
                    (q.0 - pos.0) * dir.0 + (q.1 - pos.1) * dir.1 > 0.5 * d
                });
                if let Some(c) = mean_of(&buf, &marks).filter(|_| k == 1 || buf.len() >= 2) {
                    found = Some((c, d));
                    for &(mj, _) in &buf {
                        if !used.contains(&mj) {
                            used.push(mj);
                        }
                    }
                    break;
                }
                k += 1;
            }
            let Some((c, d)) = found else { break };
            let nd = unit((c.0 - pos.0, c.1 - pos.1));
            // Limit the turn per step: a line bends no tighter than a car can follow.
            let mut a = (dir.0 * nd.1 - dir.1 * nd.0).atan2(dir.0 * nd.0 + dir.1 * nd.1);
            let lim = 0.9 * d.max(p.step);
            a = a.clamp(-lim, lim);
            let new_dir = rotate(dir, a);
            turn = 0.6 * turn + 0.4 * (a / d);
            let np = (pos.0 + new_dir.0 * d, pos.1 + new_dir.1 * d);
            // Pulled towards the measured centre sideways only.
            let side = (c.0 - np.0) * -new_dir.1 + (c.1 - np.1) * new_dir.0;
            pos = (np.0 - new_dir.1 * side * 0.9, np.1 + new_dir.0 * side * 0.9);
            dir = new_dir;
            if (pos.0 - cal.x).hypot(pos.1) > p.max_range + 0.5 {
                break;
            }
            // Fill a bridged gap with points `step` apart.
            let last = *line.last().unwrap();
            let gap = (pos.0 - last.0).hypot(pos.1 - last.1);
            let n = (gap / p.step).round().max(1.0) as usize;
            for i in 1..=n {
                let t = i as f64 / n as f64;
                line.push((last.0 + (pos.0 - last.0) * t, last.1 + (pos.1 - last.1) * t));
            }
            walked += d;
        }
        let length = (line.len() as f64 - 1.0) * p.step;
        let off_prev = prev.filter(|l| l.len() >= 2).map(|l| line.iter().take(10).map(|q| dist_to_polyline(*q, l)).sum::<f64>() / line.len().min(10) as f64).unwrap_or(0.0);
        let score = length - 2.0 * off_prev.min(1.0);
        if best.as_ref().is_none_or(|b| score > b.0) {
            best = Some((score, line, used));
        }
    }
    fix.marks = marks.iter().map(|(m, _)| m.clone()).collect();
    let Some((_, line, used)) = best else { return fix };
    let range = (line.len() as f64 - 1.0) * p.step;
    let mark_len: f64 = used.iter().map(|&i| marks[i].0.length).sum();
    // A lone speck is not a line: at least 25 cm of paint, or two marks in a row.
    if mark_len < 0.25 && used.len() < 2 {
        return fix;
    }
    let line = smooth(&line);
    let (offset, heading, curvature) = describe(&line);
    for &i in &used {
        fix.features.extend_from_slice(&marks[i].0.features);
        for &c in &marks[i].1 {
            let (u, v) = grid.pixel(c % gw, c / gw);
            fix.pixels.push((u as u32, v as u32));
        }
    }
    let colour_fit = match gate.model {
        Some(m) => {
            let n = fix.features.len().max(1) as f64;
            fix.features.iter().map(|f| (-m.distance2(f) / 6.0).exp()).sum::<f64>() / n
        }
        None => 0.6,
    };
    fix.found = true;
    fix.confidence = ((range / 1.5).min(1.0) * (0.5 + 0.5 * colour_fit)).clamp(0.0, 1.0);
    fix.points = line;
    fix.offset = offset;
    fix.heading = heading;
    fix.curvature = curvature;
    fix.range = range;
    fix.segments = used.len();
    fix
}

fn unit(v: (f64, f64)) -> (f64, f64) {
    let n = v.0.hypot(v.1);
    if n < 1e-12 {
        (1.0, 0.0)
    } else {
        (v.0 / n, v.1 / n)
    }
}

fn rotate(v: (f64, f64), a: f64) -> (f64, f64) {
    let (s, c) = a.sin_cos();
    (v.0 * c - v.1 * s, v.0 * s + v.1 * c)
}

fn mean_of(found: &[(usize, usize)], marks: &[(Mark, Vec<usize>)]) -> Option<(f64, f64)> {
    if found.is_empty() {
        return None;
    }
    let n = found.len() as f64;
    let (sx, sy) = found.iter().fold((0.0, 0.0), |a, &(mi, pi)| {
        let q = marks[mi].0.points[pi];
        (a.0 + q.0, a.1 + q.1)
    });
    Some((sx / n, sy / n))
}

/// Shortest distance from a point to a polyline.
pub fn dist_to_polyline(p: (f64, f64), line: &[(f64, f64)]) -> f64 {
    if line.len() == 1 {
        return (p.0 - line[0].0).hypot(p.1 - line[0].1);
    }
    line.windows(2).map(|s| dist_to_segment(p, s[0], s[1])).fold(f64::INFINITY, f64::min)
}

fn dist_to_segment(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let l2 = dx * dx + dy * dy;
    let t = if l2 < 1e-12 { 0.0 } else { (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0) };
    (p.0 - a.0 - t * dx).hypot(p.1 - a.1 - t * dy)
}

/// A light moving average along the line (the ends stay).
fn smooth(line: &[(f64, f64)]) -> Vec<(f64, f64)> {
    if line.len() < 5 {
        return line.to_vec();
    }
    let mut out = line.to_vec();
    for i in 1..line.len() - 1 {
        let (a, b, c) = (line[i - 1], line[i], line[i + 1]);
        out[i] = ((a.0 + 2.0 * b.0 + c.0) / 4.0, (a.1 + 2.0 * b.1 + c.1) / 4.0);
    }
    out
}

/// Offset of the line at the rear axle (+ = left), its heading there and its curvature:
/// the rate of change of its direction along the first two metres (a straight line
/// fitted to direction against distance along the line, so that circles of any size
/// come out right).
pub fn describe(line: &[(f64, f64)]) -> (f64, f64, f64) {
    if line.len() < 2 {
        let p = line.first().copied().unwrap_or((0.0, 0.0));
        return (p.1, 0.0, 0.0);
    }
    // Direction: the main axis of the first 0.8 m (the first mark can be cut off at the
    // edge of the image, so its first points alone may point the wrong way).
    let first = &line[..line.len().min(9)];
    let n = first.len() as f64;
    let a = (first.iter().map(|q| q.0).sum::<f64>() / n, first.iter().map(|q| q.1).sum::<f64>() / n);
    let (mut sxx, mut sxy, mut syy) = (0.0, 0.0, 0.0);
    for q in first {
        let (dx, dy) = (q.0 - a.0, q.1 - a.1);
        sxx += dx * dx;
        sxy += dx * dy;
        syy += dy * dy;
    }
    let ang = 0.5 * (2.0 * sxy).atan2(sxx - syy);
    let mut dir = (ang.cos(), ang.sin());
    let along = (first[first.len() - 1].0 - first[0].0, first[first.len() - 1].1 - first[0].1);
    if dir.0 * along.0 + dir.1 * along.1 < 0.0 {
        dir = (-dir.0, -dir.1);
    }
    let heading = dir.1.atan2(dir.0);
    // Direction of each chord two points long, against distance along the line.
    let mut samples = Vec::new();
    let (mut s, mut prev_ang) = (0.0, heading);
    for i in 0..line.len().saturating_sub(2) {
        if s > 2.0 {
            break;
        }
        let (p, q) = (line[i], line[i + 2]);
        let ang = prev_ang + crate::wrap_pi((q.1 - p.1).atan2(q.0 - p.0) - prev_ang);
        let len = (q.0 - p.0).hypot(q.1 - p.1);
        samples.push((s + len / 2.0, ang));
        prev_ang = ang;
        s += (line[i + 1].0 - p.0).hypot(line[i + 1].1 - p.1);
    }
    let curvature = if samples.len() >= 4 {
        let n = samples.len() as f64;
        let (ms, ma) = (samples.iter().map(|v| v.0).sum::<f64>() / n, samples.iter().map(|v| v.1).sum::<f64>() / n);
        let (sxy, sxx) = samples.iter().fold((0.0, 0.0), |acc, v| (acc.0 + (v.0 - ms) * (v.1 - ma), acc.1 + (v.0 - ms).powi(2)));
        if sxx > 1e-9 {
            sxy / sxx
        } else {
            0.0
        }
    } else {
        0.0
    };
    // Signed distance from the rear axle (origin) to the line's first chord, extended.
    (a.1 * dir.0 - a.0 * dir.1, heading, curvature)
}

#[cfg(test)]
pub(crate) mod testimg {
    //! Synthetic camera images of a floor with paint on it, seen through a calibrated
    //! camera, for the tests here and in `line_colour` and `follow`.
    use super::*;

    pub const W: usize = 640;
    pub const H: usize = 400;

    pub fn camera() -> CameraCalibration {
        CameraCalibration { ground_fits: 5, ..CameraCalibration::configured(69.0, 0.40, 0.20, 10.0) }
    }

    /// The light: a colour per channel (multiplies everything) and camera noise (sd).
    #[derive(Clone, Copy, Debug)]
    pub struct Light {
        pub tint: [f64; 3],
        pub noise: f64,
        /// How much the light washes out colours (0..1): a narrow spectrum like a sodium
        /// lamp's makes paint look greyer relative to the floor, which no white balance
        /// or floor reference takes out.
        pub desat: f64,
    }

    pub const DAY: Light = Light { tint: [1.0, 1.0, 1.0], noise: 2.0, desat: 0.0 };
    /// High-pressure sodium street light after the camera's auto exposure: orange, noisy.
    pub const SODIUM: Light = Light { tint: [1.0, 0.72, 0.38], noise: 7.0, desat: 0.45 };
    /// Cold LED light, dim and noisy.
    pub const LED_NIGHT: Light = Light { tint: [0.55, 0.62, 0.75], noise: 8.0, desat: 0.2 };
    pub const LAMP: Light = Light { tint: [1.0, 0.85, 0.62], noise: 4.0, desat: 0.1 };

    /// What lies on the floor at car-frame (x, y): Some(colour) for paint or objects.
    pub type Paint<'a> = &'a dyn Fn(f64, f64) -> Option<[f64; 3]>;

    /// Render: floor of colour `floor` with a grain, `paint` on it, shade where `shade`
    /// says (factor and tint), the sky above the horizon.
    pub fn render(cal: &CameraCalibration, floor: [f64; 3], paint: Paint, light: Light, shade: &dyn Fn(f64, f64) -> f64, seed: u64) -> Vec<u8> {
        let mut out = vec![0u8; W * H * 3];
        let mut rng = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
        let mut noise = || {
            // Sum of uniforms: about normal, sd 1.
            let mut s = 0.0;
            for _ in 0..3 {
                rng ^= rng << 13;
                rng ^= rng >> 7;
                rng ^= rng << 17;
                s += (rng >> 11) as f64 / (1u64 << 53) as f64 - 0.5;
            }
            s * 2.0
        };
        for v in 0..H {
            for u in 0..W {
                let i = (v * W + u) * 3;
                let c = match cal.ground_depth(v as f64 + 0.5, W as u32, H as u32) {
                    Some(z) if z < 60.0 => {
                        let (x, y) = cal.to_car(u as f64 + 0.5, v as f64 + 0.5, z, W as u32, H as u32);
                        let grain = 1.0 + 0.06 * (((x * 41.0).floor() * 7.0 + (y * 41.0).floor() * 13.0).sin());
                        let base = paint(x, y).unwrap_or(floor.map(|c| c * grain));
                        let grey = (base[0] + base[1] + base[2]) / 3.0;
                        let base = base.map(|c| c + (grey - c) * light.desat);
                        let s = shade(x, y);
                        // Shade is lit by the blue sky only.
                        let sky_tint = if s < 1.0 { [0.9, 0.97, 1.15] } else { [1.0, 1.0, 1.0] };
                        [0, 1, 2].map(|ch| base[ch] * s * sky_tint[ch])
                    }
                    _ => [150.0, 180.0, 230.0],
                };
                for ch in 0..3 {
                    out[i + ch] = (c[ch] * light.tint[ch] + light.noise * noise()).clamp(0.0, 255.0) as u8;
                }
            }
        }
        out
    }

    pub const YELLOW: [f64; 3] = [235.0, 195.0, 35.0];
    pub const ASPHALT: [f64; 3] = [95.0, 95.0, 100.0];

    /// A dashed line along a path given as y(x), `width` wide, dashes `dash` long with
    /// `gap` between them (measured along x).
    pub fn dashed(path: impl Fn(f64) -> f64, width: f64, dash: f64, gap: f64, colour: [f64; 3]) -> impl Fn(f64, f64) -> Option<[f64; 3]> {
        move |x, y| {
            let on = (x.rem_euclid(dash + gap)) < dash;
            (on && (y - path(x)).abs() <= width / 2.0).then_some(colour)
        }
    }

    pub fn no_shade(_: f64, _: f64) -> f64 {
        1.0
    }
}

#[cfg(test)]
mod tests {
    use super::testimg::*;
    use super::*;

    fn prior_gate() -> Gate {
        Gate { prior: PRIOR, model: None }
    }

    fn find(img: &[u8], cal: &CameraCalibration) -> LineFix {
        find_line(img, W, H, None, cal, &prior_gate(), None, &LineParams::default())
    }

    /// The line's lateral position at x, from the points found.
    fn y_at(fix: &LineFix, x: f64) -> Option<f64> {
        fix.points.windows(2).find(|s| (s[0].0 - x) * (s[1].0 - x) <= 0.0).map(|s| {
            let t = if (s[1].0 - s[0].0).abs() < 1e-9 { 0.0 } else { (x - s[0].0) / (s[1].0 - s[0].0) };
            s[0].1 + t * (s[1].1 - s[0].1)
        })
    }

    #[test]
    fn features_put_yellow_apart_from_orange_white_and_grey() {
        let f = |c: [f64; 3]| Feature::from_balanced([c[0] / 95.0, c[1] / 95.0, c[2] / 100.0]).unwrap();
        let yellow = f(YELLOW);
        assert!(PRIOR.admits(&yellow) && (75.0..90.0).contains(&yellow.hue), "{yellow:?}");
        assert!(PRIOR.admits(&f([200.0, 175.0, 60.0])), "mustard");
        assert!(PRIOR.admits(&f([245.0, 235.0, 150.0])), "pale yellow");
        assert!(!PRIOR.admits(&f([255.0, 103.0, 0.0])), "cone orange: {:?}", f([255.0, 103.0, 0.0]));
        assert!(!PRIOR.admits(&f([250.0, 130.0, 20.0])), "deep orange");
        assert!(!PRIOR.admits(&f([235.0, 235.0, 240.0])), "white paint");
        assert!(!PRIOR.admits(&f([95.0, 96.0, 100.0])), "the floor");
        // And back.
        let b = yellow.to_balanced();
        let again = Feature::from_balanced(b).unwrap();
        assert!((again.hue - yellow.hue).abs() < 1e-9 && (again.sat - yellow.sat).abs() < 1e-9 && (again.lnl - yellow.lnl).abs() < 1e-9);
    }

    #[test]
    fn a_straight_dashed_line_is_found_where_it_is_and_the_dashes_are_bridged() {
        let cal = camera();
        let paint = dashed(|_| 0.12, 0.05, 0.3, 0.3, YELLOW);
        let img = render(&cal, ASPHALT, &paint, DAY, &no_shade, 1);
        let t = std::time::Instant::now();
        let fix = find(&img, &cal);
        let ms = t.elapsed().as_secs_f64() * 1e3;
        assert!(fix.found, "{:?}", fix.marks.iter().map(|m| (m.length, m.width, m.rejected)).collect::<Vec<_>>());
        assert!(fix.segments >= 3, "dashes bridged: {} marks", fix.segments);
        assert!(fix.range > 2.0, "{} m seen", fix.range);
        assert!((fix.offset - 0.12).abs() < 0.03, "offset {}", fix.offset);
        assert!(fix.heading.abs() < 0.03 && fix.curvature.abs() < 0.08, "{} {}", fix.heading, fix.curvature);
        for x in [1.0, 1.5, 2.5] {
            let y = y_at(&fix, x).unwrap();
            assert!((y - 0.12).abs() < 0.03, "y at {x}: {y}");
        }
        eprintln!("straight dashed line found in {ms:.1} ms (debug build)");
    }

    #[test]
    fn curves_both_ways_are_followed_and_their_curvature_measured() {
        let cal = camera();
        for (r, side) in [(2.0, 1.0), (2.0, -1.0), (3.5, 1.0), (1.3, -1.0)] {
            let paint = move |x: f64, y: f64| -> Option<[f64; 3]> {
                // Distance to the circle, dashes by angle.
                let (cx, cy) = (0.6, side * r);
                let d = ((x - cx).hypot(y - cy) - r).abs();
                let ang = (x - cx).atan2(-(y - cy) * side);
                let s = ang * r;
                (d <= 0.025 && s.rem_euclid(0.6) < 0.35).then_some(YELLOW)
            };
            let img = render(&cal, ASPHALT, &paint, DAY, &no_shade, 2);
            let fix = find(&img, &cal);
            assert!(fix.found && fix.range > 1.2, "r {r} side {side}: {fix:?}");
            assert!((fix.curvature - side / r).abs() < 0.25 / r + 0.05, "r {r}: curvature {} wanted {}", fix.curvature, side / r);
            for q in &fix.points {
                let d = (q.0 - 0.6).hypot(q.1 - side * r) - r;
                assert!(d.abs() < 0.02 + 0.015 * q.0, "r {r}: point {q:?} is {d} from the line");
            }
        }
    }

    #[test]
    fn found_in_shade_at_night_and_under_coloured_light() {
        let cal = camera();
        let paint = dashed(|x| 0.05 * x, 0.05, 0.3, 0.3, YELLOW);
        // Shade across half the image (a building or a tree), on the near part.
        let shade = |x: f64, y: f64| if x < 1.6 && y > -0.1 { 0.35 } else { 1.0 };
        for (name, light, sh) in [("day", DAY, &no_shade as &dyn Fn(f64, f64) -> f64), ("shade", DAY, &shade), ("sodium", SODIUM, &no_shade), ("led night", LED_NIGHT, &no_shade), ("lamp", LAMP, &shade)] {
            // At night the camera's exposure leaves a dim, noisy image.
            let light = if name.contains("night") { Light { tint: light.tint.map(|c| c * 0.6), ..light } } else { light };
            let img = render(&cal, ASPHALT, &paint, light, sh, 3);
            let fix = find(&img, &cal);
            assert!(fix.found && fix.range > 1.5, "{name}: {} m", fix.range);
            let y = y_at(&fix, 1.5).unwrap_or(f64::NAN);
            assert!((y - 0.075).abs() < 0.04, "{name}: y at 1.5 m {y}");
        }
    }

    #[test]
    fn orange_cones_white_lines_a_yellowish_patch_and_raised_yellow_things_are_not_line() {
        let cal = camera();
        // No line: a cone-orange stripe, white side lines, a broad yellowish patch.
        let paint = |x: f64, y: f64| -> Option<[f64; 3]> {
            if (y - 0.0).abs() < 0.03 && x < 3.0 {
                Some([250.0, 100.0, 10.0])
            } else if (y.abs() - 0.6).abs() < 0.03 {
                Some([235.0, 235.0, 235.0])
            } else if (x - 2.0).abs() < 0.5 && (y - 0.3).abs() < 0.2 {
                Some([150.0, 140.0, 80.0])
            } else {
                None
            }
        };
        let img = render(&cal, ASPHALT, &paint, DAY, &no_shade, 4);
        let fix = find(&img, &cal);
        assert!(!fix.found, "{:?}", fix.points);
        // Under sodium light the white lines look as yellow as paint does in daylight:
        // relative to the floor they are still white. (The yellowish patch is left out
        // here: in dim sodium light its washed-out colour is lost in the camera noise.)
        let no_patch = |x: f64, y: f64| paint(x, y).filter(|c| c[2] < 50.0 || c[2] > 200.0);
        let img = render(&cal, ASPHALT, &no_patch, SODIUM, &no_shade, 4);
        let fix = find(&img, &cal);
        assert!(!fix.found, "{:?} {:?}", fix.points, fix.marks.iter().map(|m| (m.centre, m.length, m.width, m.surround, m.rejected)).collect::<Vec<_>>());

        // A yellow box standing on the floor 1.5 m ahead: in the colour image it looks
        // like paint stretching away (the box's side seen as if on the floor), but the
        // stereo depth puts it 1.5 m away, nearer than the floor there.
        let paint = |x: f64, y: f64| -> Option<[f64; 3]> { (x > 1.5 && x < 5.0 && y.abs() < 0.03 * x).then_some(YELLOW) };
        let img = render(&cal, ASPHALT, &paint, DAY, &no_shade, 5);
        assert!(find(&img, &cal).found, "without depth it looks like line");
        let mut depth = vec![0u8; W * H * 2];
        for v in 0..H {
            for u in 0..W {
                let z = match cal.ground_depth(v as f64 + 0.5, W as u32, H as u32) {
                    Some(z) => {
                        let (x, y) = cal.to_car(u as f64 + 0.5, v as f64 + 0.5, z, W as u32, H as u32);
                        if paint(x, y).is_some() {
                            1.5 / cal.pitch_deg.to_radians().cos()
                        } else {
                            z
                        }
                    }
                    None => continue,
                };
                let mm = (z * 1000.0).min(65000.0) as u16;
                depth[(v * W + u) * 2..(v * W + u) * 2 + 2].copy_from_slice(&mm.to_le_bytes());
            }
        }
        let d = DepthImage { data: &depth, width: W, height: H, stride: W };
        let fix = find_line(&img, W, H, Some(d), &cal, &prior_gate(), None, &LineParams::default());
        assert!(!fix.found, "it stands above the floor: {:?}", fix.marks.iter().map(|m| m.rejected).collect::<Vec<_>>());
    }

    #[test]
    fn a_figure_eight_crossing_is_crossed_straight() {
        let cal = camera();
        // The line goes straight ahead; another crosses it at right angles 1.8 m ahead.
        let paint = |x: f64, y: f64| -> Option<[f64; 3]> { ((y.abs() < 0.025 && x.rem_euclid(0.6) < 0.4) || ((x - 1.8).abs() < 0.025 && y.rem_euclid(0.6) < 0.4)).then_some(YELLOW) };
        let img = render(&cal, ASPHALT, &paint, DAY, &no_shade, 6);
        let fix = find(&img, &cal);
        assert!(fix.found && fix.range > 2.5, "{} m", fix.range);
        for q in &fix.points {
            assert!(q.1.abs() < 0.08, "went off along the crossing line: {q:?}");
        }
    }

    #[test]
    fn keeps_to_the_line_it_had_when_another_appears() {
        let cal = camera();
        // Two parallel lines (a second track beside this one), 0.9 m apart.
        let paint = |x: f64, y: f64| -> Option<[f64; 3]> { ((y - 0.35).abs() < 0.025 || (y + 0.55).abs() < 0.025).then_some(YELLOW).filter(|_| x.rem_euclid(0.6) < 0.35) };
        let img = render(&cal, ASPHALT, &paint, DAY, &no_shade, 7);
        let prev: Vec<(f64, f64)> = (0..30).map(|i| (0.8 + i as f64 * 0.1, -0.55)).collect();
        let fix = find_line(&img, W, H, None, &cal, &prior_gate(), Some(&prev), &LineParams::default());
        assert!(fix.found && (fix.offset + 0.55).abs() < 0.05, "{} {:?} {:?}", fix.offset, fix.points, fix.marks.iter().map(|m| (m.centre, m.length, m.width, m.rejected)).collect::<Vec<_>>());
        let prev: Vec<(f64, f64)> = (0..30).map(|i| (0.8 + i as f64 * 0.1, 0.35)).collect();
        let fix = find_line(&img, W, H, None, &cal, &prior_gate(), Some(&prev), &LineParams::default());
        assert!(fix.found && (fix.offset - 0.35).abs() < 0.05, "{} {} {:?}", fix.offset, fix.heading, &fix.points[..fix.points.len().min(12)]);
    }

    #[test]
    fn nothing_without_the_floor_and_nothing_in_an_empty_view() {
        let cal = camera();
        let img = render(&cal, ASPHALT, &|_, _| None, DAY, &no_shade, 8);
        let fix = find(&img, &cal);
        assert!(fix.camera_ready && !fix.found);
        let paint = dashed(|_| 0.0, 0.05, 0.3, 0.3, YELLOW);
        let img = render(&cal, ASPHALT, &paint, DAY, &no_shade, 8);
        let unknown = CameraCalibration { ground_fits: 0, ..cal };
        let fix = find(&img, &unknown);
        assert!(!fix.camera_ready && !fix.found);
    }

    #[test]
    fn a_light_concrete_floor_and_a_pale_line_still_work() {
        let cal = camera();
        let paint = dashed(|_| -0.1, 0.05, 0.3, 0.3, [240.0, 225.0, 140.0]);
        let img = render(&cal, [175.0, 170.0, 162.0], &paint, DAY, &no_shade, 9);
        let fix = find(&img, &cal);
        assert!(fix.found && (fix.offset + 0.1).abs() < 0.04, "{fix:?}");
    }
}
