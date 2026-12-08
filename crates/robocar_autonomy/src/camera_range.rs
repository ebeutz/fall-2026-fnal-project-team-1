//! How far away an object is, from one picture of a camera that has no depth: where its box
//! meets the ground, and how big the box is. Each is a measurement with an explicit error
//! model, and the two are combined so that neither a far person comes near nor a near one
//! goes far.
//!
//! **Where the box meets the ground.** The bottom row of the box is a ray `α` below the
//! horizontal (the camera's tilt plus the row's angle below the image centre); it meets
//! the ground `h / tan α` ahead. With the lens only `h` = 0.20 m up, the angles are tiny (a
//! person 10 m ahead is 1.15° below the horizon), and the error in the distance grows as
//! z²·σα/h: the measurement is good near and nearly worthless far. Its errors are those of
//! the angle, so it is compared in angle: `σα² = σtilt² + (σrow/f)² + (σf/f · β)²`, plus
//! the camera height's error (`σh/h` of the angle).
//! - `σtilt`: how well the tilt is known (from where it comes: learnt standing still,
//!   gravity, configured), plus the ground ahead not being quite the plane the car stands
//!   on (a crown, a dip);
//! - `σrow`: the box's bottom edge, `EDGE_PX` + `EDGE_REL` of the box height (the model's
//!   boxes run a few pixels loose at the feet);
//! - `σf`: the focal length (the field of view), relative.
//!
//! **The box's size.** A person is about 1.7 m tall: the box's height in pixels says how
//! far. Children, people sitting or bending are smaller, so the size over-estimates the
//! distance far more often than it under-estimates it: the error is lopsided
//! (`SizePrior::smaller` and `larger`, in log), plus the edges' pixels. Good to 15-35 %
//! at every distance.
//!
//! **Together.** The distance with the least misfit (the sum of the squared residuals,
//! each over its σ) over a grid of distances. When even the best distance leaves more
//! misfit than the two can have by chance (`CHI2_REJECT`, 1 % false alarms), one of them
//! is wrong, and which one is decided for safety:
//! - the ground says further than the size: the size is kept (the nearer);
//! - the ground says nearer, and further than `GROUND_TRUSTED` (2 m): the size is kept.
//!   This is a tilt error seen at a distance (braking, a sensor or mount offset, a slope
//!   ahead) and the case of the car that stopped for people far away: 2° of tilt error put
//!   a person 10 m ahead at 3.6 m;
//! - the ground says nearer than 2 m: the ground is kept. A tilt that far off would take
//!   more than 4° of error, a person that much smaller than the size says (a toddler, a
//!   person lying down) is what must not go far.
//!
//! So the ground can only make a distance shorter than the size when the two agree, and
//! a near person (feet in the picture, nearer than 2 m) is never moved away by their size.
//!
//! **Cut boxes.** A box cut by the bottom of the picture has its feet below it: the
//! object is nearer than where the bottom row meets the ground (`Edge`), whatever its
//! size says (it used to be placed by its size, a person within 0.5 m at 2 m). A box cut by
//! the top has its full height above it: the size only says how far it can be at most. And
//! for every box, nothing of its class is taller than `SizePrior::max`: a bound too. Bounds
//! only ever shorten a distance.

/// σ of a box edge, pixels, plus `EDGE_REL` of the box's height.
pub const EDGE_PX: f64 = 2.0;
pub const EDGE_REL: f64 = 0.02;
/// Misfit (χ², one degree of freedom) above which ground and size disagree: 1 % of the
/// time by chance.
pub const CHI2_REJECT: f64 = 6.63;
/// σ (log) of a box that may be part of the object being smaller than the whole.
pub const PART_SMALLER: f64 = 1.0;
/// A ground distance nearer than this is never rejected for the size's (m).
pub const GROUND_TRUSTED: f64 = 2.0;
/// The distances considered, m.
const GRID_MIN: f64 = 0.1;
const GRID_MAX: f64 = 150.0;
/// Step of the grid in log distance (0.4 %).
const GRID_STEP: f64 = 0.004;

/// Which measurement gave a distance.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RangeMethod {
    /// No distance.
    #[default]
    None,
    /// Where the box meets the ground (no size known, or the size disagreed near).
    Ground,
    /// The box's size (no ground contact: above the horizon, or not on the ground).
    Size,
    /// Both, combined.
    Both,
    /// The size; the ground disagreed and was dropped.
    GroundRejected,
    /// The ground, near; the size disagreed and was dropped.
    SizeRejected,
    /// A bound from a box cut by the picture's edge, or from the tallest the class can be.
    Edge,
}

impl RangeMethod {
    /// A word for the screen and the website.
    pub fn label(self) -> &'static str {
        match self {
            RangeMethod::None => "",
            RangeMethod::Ground => "ground",
            RangeMethod::Size => "size",
            RangeMethod::Both => "ground+size",
            RangeMethod::GroundRejected => "size, ground rejected",
            RangeMethod::SizeRejected => "ground, size rejected",
            RangeMethod::Edge => "cut by the edge",
        }
    }
}

/// The camera for one picture: what places a box on the ground, and how well each part of
/// it is known.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Optics {
    /// Focal length, pixels.
    pub focal_px: f64,
    /// The picture's height, pixels; the principal point is taken at its middle.
    pub rows: f64,
    /// The lens above the ground, m.
    pub height: f64,
    /// Tilt, + = down, deg.
    pub pitch_deg: f64,
    /// σ of the tilt (with the ground ahead's own unevenness), deg.
    pub sigma_pitch_deg: f64,
    /// σ of the height, m.
    pub sigma_height: f64,
    /// σ of the focal length, relative.
    pub sigma_focal: f64,
}

impl Optics {
    fn cy(&self) -> f64 {
        self.rows / 2.0
    }

    /// The row at which a point `ahead` m in front of the lens (horizontally, along where
    /// it looks) and `up` m above the ground appears. None behind the lens.
    pub fn row(&self, ahead: f64, up: f64) -> Option<f64> {
        let th = self.pitch_deg.to_radians();
        let down = self.height - up;
        let z = ahead * th.cos() + down * th.sin();
        let y = -ahead * th.sin() + down * th.cos();
        (z > 1e-3).then(|| self.cy() + self.focal_px * y / z)
    }

    /// The depth along the optical axis of the ground point `ahead` m in front.
    pub fn depth(&self, ahead: f64) -> f64 {
        let th = self.pitch_deg.to_radians();
        ahead * th.cos() + self.height * th.sin()
    }

    /// The ray through `row`, rad below the horizontal, and its angle below the image
    /// centre.
    fn depression(&self, row: f64) -> (f64, f64) {
        let beta = ((row - self.cy()) / self.focal_px).atan();
        (self.pitch_deg.to_radians() + beta, beta)
    }

    /// σ² of the depression angle of a box edge at angle `beta` below the image centre,
    /// `px` pixels uncertain (without the height's part).
    fn sigma2(&self, beta: f64, px: f64) -> f64 {
        let (s, c) = beta.sin_cos();
        self.sigma_pitch_deg.to_radians().powi(2) + (px * c * c / self.focal_px).powi(2) + (self.sigma_focal * s * c).powi(2)
    }

    /// How far ahead the ground seen at `row` is (None at or above the horizon).
    pub fn ground_at(&self, row: f64) -> Option<f64> {
        let (alpha, _) = self.depression(row);
        (alpha > 1e-6 && alpha < std::f64::consts::FRAC_PI_2).then(|| self.height / alpha.tan())
    }

    fn usable(&self) -> bool {
        [self.focal_px, self.rows, self.height, self.pitch_deg, self.sigma_pitch_deg, self.sigma_height, self.sigma_focal].iter().all(|v| v.is_finite())
            && self.focal_px > 0.0
            && self.rows > 0.0
            && self.height > 0.0
    }
}

/// What is known of the size of a class of objects.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SizePrior {
    /// Typical height, m.
    pub height: f64,
    /// σ of the log of the real height over `height`, for objects smaller than typical
    /// (children, people sitting: the size then says too far) and larger.
    pub smaller: f64,
    pub larger: f64,
    /// The tallest the class can be, m (people with raised arms).
    pub max: f64,
}

/// The size of each class the detector places (COCO names; "traffic cone" and "cone" are
/// `cone_height` tall), None for a class with no typical size. People: 1.7 m, but children
/// and people sitting are smaller (the size then says too far: σ 0.35 in log, a child of
/// 1.1 m is 1.2 σ), tall adults a little larger (σ 0.15), none taller than 2.3 m with an
/// arm raised. Vehicles, animals and signs vary more both ways.
pub fn class_prior(class: &str, cone_height: f64) -> Option<SizePrior> {
    let p = |height: f64, smaller: f64, larger: f64, max: f64| SizePrior { height, smaller, larger, max };
    Some(match class {
        "person" => p(1.7, 0.35, 0.15, 2.3),
        "bicycle" => p(1.0, 0.3, 0.3, 1.5),
        "car" => p(1.5, 0.25, 0.3, 2.6),
        "motorcycle" => p(1.2, 0.25, 0.25, 1.7),
        "bus" => p(3.0, 0.2, 0.3, 4.5),
        "truck" => p(2.5, 0.4, 0.4, 4.5),
        "stop sign" => p(0.75, 0.25, 0.25, 1.2),
        "traffic light" => p(0.9, 0.4, 0.4, 1.6),
        "dog" => p(0.5, 0.6, 0.5, 1.0),
        "cat" => p(0.3, 0.3, 0.3, 0.5),
        "traffic cone" | "cone" if cone_height > 0.0 && cone_height.is_finite() => p(cone_height, 0.4, 0.4, 2.2 * cone_height),
        _ => return None,
    })
}

/// One object's box, rows in pixels.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Seen {
    pub top: f64,
    pub bottom: f64,
    /// The box touches the top or the bottom of the picture.
    pub cut_top: bool,
    pub cut_bottom: bool,
    /// The box may show only part of the object's height (a person sitting or lying,
    /// wider than tall; a box of colour, which a cone's bands and tip cut): then it may be
    /// much smaller than the class's size and still be near (`PART_SMALLER`).
    pub part: bool,
}

/// A distance ahead of the lens (horizontally, along where it looks), m.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Range {
    pub ahead: f64,
    /// The 68 % interval.
    pub near: f64,
    pub far: f64,
    pub method: RangeMethod,
    /// The ground's and the size's own distances, for the diagnostics.
    pub ground: Option<f64>,
    pub size: Option<f64>,
}

impl Range {
    /// Half the 68 % interval, m.
    pub fn sigma(&self) -> f64 {
        (self.far - self.near) / 2.0
    }
}

/// The ground's measurement: the depression of the box's bottom, and its σ² without the
/// height's part.
#[derive(Clone, Copy)]
struct GroundTerm {
    alpha: f64,
    sigma2: f64,
}

impl GroundTerm {
    fn misfit(&self, o: &Optics, ahead: f64) -> f64 {
        let a = (o.height / ahead).atan();
        let (s, c) = a.sin_cos();
        let s2 = self.sigma2 + (o.sigma_height / o.height * s * c).powi(2);
        (self.alpha - a).powi(2) / s2
    }

    fn ahead(&self, o: &Optics) -> f64 {
        if self.alpha > 1e-6 {
            o.height / self.alpha.tan()
        } else {
            f64::INFINITY
        }
    }
}

/// The size's measurement: the box's height in pixels and its σ in log.
#[derive(Clone, Copy)]
struct SizeTerm {
    pixels: f64,
    prior: SizePrior,
    sigma_px: f64,
}

impl SizeTerm {
    fn misfit(&self, o: &Optics, ahead: f64) -> f64 {
        let predicted = match (o.row(ahead, 0.0), o.row(ahead, self.prior.height)) {
            (Some(b), Some(t)) if b - t > 1e-6 => b - t,
            _ => return f64::INFINITY,
        };
        let r = (self.pixels / predicted).ln();
        let side = if r < 0.0 { self.prior.smaller } else { self.prior.larger };
        r * r / (side * side + self.sigma_px * self.sigma_px)
    }
}

/// A box cut by the top of the picture, its bottom in it: the object reaches above the
/// top row, so it is at least as tall as that row is high where it stands. Being taller
/// than its class is unlikely (`SizePrior::larger`): this keeps a person whose head is out
/// of the picture from being placed far by a tilt error.
#[derive(Clone, Copy)]
struct TopTerm {
    /// The top row's ray above the horizontal, rad, and its σ².
    elev: f64,
    sigma2: f64,
    prior: SizePrior,
}

impl TopTerm {
    fn misfit(&self, o: &Optics, ahead: f64) -> f64 {
        let up = o.height + ahead * self.elev.tan();
        if !(up > self.prior.height) {
            return 0.0;
        }
        let r = (up / self.prior.height).ln();
        let geo = ahead * self.sigma2.sqrt() / self.elev.cos().powi(2) / up;
        r * r / (self.prior.larger.powi(2) + geo * geo)
    }
}

/// The best distance on the grid for `misfit`, its misfit and its 68 % interval (where the
/// misfit is within 1 of the least).
fn best(grid: &[f64], misfit: impl Fn(usize) -> f64) -> Option<(f64, f64, f64, f64)> {
    let m: Vec<f64> = (0..grid.len()).map(&misfit).collect();
    let i = (0..m.len()).filter(|&i| m[i].is_finite()).min_by(|&a, &b| m[a].total_cmp(&m[b]))?;
    let min = m[i];
    // A parabola through the neighbours, in log distance.
    let mut at = grid[i].ln();
    if i > 0 && i + 1 < m.len() && m[i - 1].is_finite() && m[i + 1].is_finite() {
        let den = m[i - 1] - 2.0 * min + m[i + 1];
        if den > 1e-12 {
            at += 0.5 * GRID_STEP * (m[i - 1] - m[i + 1]) / den;
        }
    }
    let lo = (0..=i).rev().take_while(|&k| m[k] <= min + 1.0).last().unwrap_or(i);
    let hi = (i..m.len()).take_while(|&k| m[k] <= min + 1.0).last().unwrap_or(i);
    Some((at.exp(), min, grid[lo], grid[hi]))
}

/// The distance ahead of an object standing on the ground, from its box (see the module's
/// documentation). `prior`: its class's size, if known. None when nothing places it.
pub fn estimate(o: &Optics, s: &Seen, prior: Option<&SizePrior>) -> Option<Range> {
    if !o.usable() || !s.top.is_finite() || !s.bottom.is_finite() {
        return None;
    }
    let pixels = s.bottom - s.top;
    let px = EDGE_PX + EDGE_REL * pixels.max(0.0);
    let ground = (!s.cut_bottom)
        .then(|| {
            let (alpha, beta) = o.depression(s.bottom);
            GroundTerm { alpha, sigma2: o.sigma2(beta, px) }
        })
        // Clearly above the horizon: not on this ground (a balcony, a bad box).
        .filter(|g| g.alpha > -3.0 * g.sigma2.sqrt());
    let prior = prior.filter(|p| p.height > 0.0 && p.smaller > 0.0 && p.larger > 0.0);
    let size = prior
        .filter(|_| !s.cut_top && !s.cut_bottom && pixels >= 4.0)
        .map(|p| SizeTerm { pixels, prior: SizePrior { smaller: if s.part { p.smaller.max(PART_SMALLER) } else { p.smaller }, ..*p }, sigma_px: std::f64::consts::SQRT_2 * px / pixels });
    let top = prior.filter(|_| s.cut_top && !s.cut_bottom && ground.is_some()).map(|p| {
        let (alpha, beta) = o.depression(s.top);
        TopTerm { elev: -alpha, sigma2: o.sigma2(beta, px), prior: *p }
    });

    // The bounds: nearer than where the bottom row meets the ground for a box cut by it,
    // and never further than the tallest of its class would look this big.
    let mut bound = f64::INFINITY;
    if s.cut_bottom {
        let (alpha, beta) = o.depression(o.rows);
        let alpha = alpha - 2.0 * o.sigma2(beta, px).sqrt();
        if alpha > 1e-6 {
            bound = o.height / alpha.tan();
        }
    }
    let grid: Vec<f64> = {
        let n = ((GRID_MAX / GRID_MIN).ln() / GRID_STEP).ceil() as usize + 1;
        (0..n).map(|i| GRID_MIN * (i as f64 * GRID_STEP).exp()).collect()
    };
    if let Some(p) = prior.filter(|p| p.max > 0.0 && pixels >= 4.0) {
        // The furthest distance at which the tallest one would still be this tall in the
        // picture (one pixel σ of slack).
        let visible = pixels - px;
        if let Some(&far) = grid.iter().rev().find(|&&a| matches!((o.row(a, 0.0), o.row(a, p.max)), (Some(b), Some(t)) if b - t >= visible)) {
            bound = bound.min(far);
        }
    }

    let ground_ahead = ground.map(|g| g.ahead(o));
    let size_ahead = size.and_then(|t| best(&grid, |i| t.misfit(o, grid[i]))).map(|b| b.0);
    let pick = |method: RangeMethod, g: bool, z: bool| {
        best(&grid, |i| {
            let a = grid[i];
            (if g { ground.map_or(0.0, |t| t.misfit(o, a)) } else { 0.0 }) + (if z { size.map_or(0.0, |t| t.misfit(o, a)) + top.map_or(0.0, |t| t.misfit(o, a)) } else { 0.0 })
        })
        .map(|(ahead, misfit, near, far)| (ahead, misfit, near, far, method))
    };
    let chosen = match (ground, size.is_some() || top.is_some()) {
        (Some(_), true) => {
            let both = pick(RangeMethod::Both, true, true);
            match both {
                Some(b) if b.1 <= CHI2_REJECT => Some(b),
                _ => {
                    let g = ground_ahead.unwrap_or(f64::INFINITY);
                    if g < size_ahead.unwrap_or(f64::INFINITY) && g < GROUND_TRUSTED {
                        pick(RangeMethod::SizeRejected, true, false)
                    } else {
                        pick(RangeMethod::GroundRejected, false, true)
                    }
                }
            }
        }
        (Some(_), false) => pick(RangeMethod::Ground, true, false),
        (None, true) => pick(RangeMethod::Size, false, true),
        (None, false) => None,
    };
    let range = |ahead: f64, near: f64, far: f64, method| Range { ahead, near, far, method, ground: ground_ahead.filter(|g| g.is_finite()), size: size_ahead };
    match chosen {
        Some((ahead, _, near, far, method)) if ahead <= bound => Some(range(ahead, near.min(ahead), far.max(ahead).min(bound), method)),
        Some((_, _, near, _, _)) => Some(range(bound, near.min(bound), bound, RangeMethod::Edge)),
        None if bound.is_finite() => Some(range(bound, 0.0, bound, RangeMethod::Edge)),
        None => None,
    }
}

/// The depth (along the optical axis) of an object that does not stand on the ground (a
/// sign, a traffic light), from its size alone: `pixels` tall with focal length
/// `focal_px`.
pub fn size_depth(focal_px: f64, pixels: f64, prior: &SizePrior) -> Option<Range> {
    if !(pixels >= 4.0 && focal_px > 0.0 && prior.height > 0.0) || !focal_px.is_finite() {
        return None;
    }
    let z = focal_px * prior.height / pixels;
    let rel = (EDGE_PX + EDGE_REL * pixels) * std::f64::consts::SQRT_2 / pixels;
    let (smaller, larger) = (prior.smaller.hypot(rel), prior.larger.hypot(rel));
    Some(Range { ahead: z, near: z * (-smaller).exp(), far: z * larger.exp(), method: RangeMethod::Size, ground: None, size: Some(z) })
}

#[cfg(test)]
mod tests {
    use super::*;

    const PERSON: SizePrior = SizePrior { height: 1.7, smaller: 0.35, larger: 0.15, max: 2.3 };

    #[test]
    fn the_person_prior_is_the_one_tested_here() {
        assert_eq!(class_prior("person", 0.45), Some(PERSON));
        assert_eq!(class_prior("cone", 0.45).map(|p| p.height), Some(0.45));
        assert!(class_prior("cone", f64::NAN).is_none() && class_prior("chair", 0.45).is_none());
    }

    /// A phone 0.20 m up, level, 640x480 at 66°, its tilt known to 0.86° (learnt standing
    /// still, with the ground's unevenness).
    fn phone() -> Optics {
        Optics { focal_px: 320.0 / 33f64.to_radians().tan(), rows: 480.0, height: 0.20, pitch_deg: 0.0, sigma_pitch_deg: 0.86, sigma_height: 0.014, sigma_focal: 0.02 }
    }

    /// The box of something `tall` m high `ahead` m in front of `truth`, its bottom
    /// `dbottom` px lower.
    fn seen(truth: &Optics, ahead: f64, tall: f64, dbottom: f64) -> Seen {
        let (b, t) = (truth.row(ahead, 0.0).unwrap() + dbottom, truth.row(ahead, tall).unwrap());
        let (cut_top, cut_bottom) = (t <= 1.0, b >= truth.rows - 1.0);
        Seen { top: t.max(0.0), bottom: b.min(truth.rows), cut_top, cut_bottom, part: false }
    }

    #[test]
    fn exact_boxes_give_exact_distances() {
        let o = phone();
        for ahead in [1.0, 2.0, 5.0, 10.0, 20.0, 40.0] {
            let r = estimate(&o, &seen(&o, ahead, 1.7, 0.0), Some(&PERSON)).unwrap();
            assert!((r.ahead / ahead - 1.0).abs() < 0.002, "{ahead}: {r:?}");
            assert!(r.near <= ahead && r.far >= ahead, "{ahead}: {r:?}");
        }
        // Tilted, high, looking down.
        let o = Optics { pitch_deg: 15.0, height: 1.2, ..phone() };
        let r = estimate(&o, &seen(&o, 6.0, 1.7, 0.0), Some(&PERSON)).unwrap();
        assert!((r.ahead / 6.0 - 1.0).abs() < 0.002 && r.method == RangeMethod::Both, "{r:?}");
    }

    #[test]
    fn the_ground_is_good_near_and_poor_far() {
        let o = phone();
        let near = estimate(&o, &seen(&o, 2.0, 1.7, 0.0), None).unwrap();
        let far = estimate(&o, &seen(&o, 15.0, 1.7, 0.0), None).unwrap();
        assert!(near.method == RangeMethod::Ground && near.sigma() / 2.0 < 0.3, "{near:?}");
        assert!(far.sigma() / 15.0 > 0.5, "{far:?}");
        // The size alone: the same relative error at every distance.
        let s = estimate(&o, &Seen { cut_bottom: true, ..seen(&o, 15.0, 1.7, 0.0) }, Some(&PERSON));
        assert!(s.is_some_and(|r| r.method == RangeMethod::Edge), "{s:?}");
    }

    #[test]
    fn a_tilt_error_does_not_bring_a_far_person_near() {
        // The camera thinks it looks 2-3° further down than it does (braking, an offset).
        let truth = phone();
        for err in [1.0, 2.0, 3.0] {
            let thinks = Optics { pitch_deg: err, ..truth };
            for ahead in [10.0, 15.0, 20.0, 25.0] {
                let r = estimate(&thinks, &seen(&truth, ahead, 1.7, 0.0), Some(&PERSON)).unwrap();
                let ground = thinks.ground_at(truth.row(ahead, 0.0).unwrap()).unwrap();
                assert!(r.ahead > 0.55 * ahead && r.ahead > 5.0, "{err}° at {ahead} m: {r:?} (the ground alone {ground:.1} m)");
            }
        }
    }

    #[test]
    fn a_near_child_is_not_sent_away() {
        let o = phone();
        for ahead in [0.8, 1.5, 2.5] {
            let r = estimate(&o, &seen(&o, ahead, 1.1, 0.0), Some(&PERSON)).unwrap();
            assert!(r.ahead < 1.2 * ahead, "{ahead}: {r:?}");
            // Even with the tilt 2° off the wrong way (looking less down than it does).
            let thinks = Optics { pitch_deg: -2.0, ..o };
            let r = estimate(&thinks, &seen(&o, ahead, 1.1, 0.0), Some(&PERSON)).unwrap();
            assert!(r.ahead < 1.6 * ahead, "{ahead}: {r:?}");
        }
        // A toddler lying down (wider than tall) 1.5 m ahead: the ground.
        let r = estimate(&o, &Seen { part: true, ..seen(&o, 1.5, 0.3, 0.0) }, Some(&PERSON)).unwrap();
        assert!((r.ahead - 1.5).abs() < 0.15, "{r:?}");
    }

    #[test]
    fn boxes_cut_by_the_edges_give_bounds() {
        let o = phone();
        // Feet below the picture: nearer than where its bottom row meets the ground
        // (0.41 m level), whatever the size says.
        let s = Seen { top: 80.0, bottom: 480.0, cut_top: false, cut_bottom: true, part: false };
        let r = estimate(&o, &s, Some(&PERSON)).unwrap();
        assert!(r.ahead < 0.5 && r.method == RangeMethod::Edge, "{r:?}");
        // Head above the picture, feet in it: the ground, capped by the size.
        let r = estimate(&o, &seen(&o, 1.0, 1.7, 0.0), Some(&PERSON)).unwrap();
        assert!((r.ahead - 1.0).abs() < 0.05, "{r:?}");
        // Above the horizon and nothing known of the size: nothing.
        assert!(estimate(&o, &Seen { top: 40.0, bottom: 100.0, cut_top: false, cut_bottom: false, part: false }, None).is_none());
    }

    #[test]
    fn numbers_that_make_no_sense_place_nothing() {
        let o = phone();
        let s = seen(&o, 3.0, 1.7, 0.0);
        assert!(estimate(&Optics { focal_px: f64::NAN, ..o }, &s, Some(&PERSON)).is_none());
        assert!(estimate(&Optics { height: 0.0, ..o }, &s, Some(&PERSON)).is_none());
        assert!(estimate(&o, &Seen { bottom: f64::NAN, ..s }, Some(&PERSON)).is_none());
        assert!(size_depth(500.0, 2.0, &PERSON).is_none());
        let z = size_depth(500.0, 100.0, &PERSON).unwrap();
        assert!((z.ahead - 8.5).abs() < 1e-9 && z.near < 8.5 && z.far > 8.5);
    }
}
