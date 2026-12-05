//! The object model before and after it runs, the same for every engine: LibreYOLO9t
//! (YOLOv9-T: LibreYOLO's port of MultimediaTechLab/YOLO's weights, COCO, MIT). The camera
//! frame is letterboxed into the model's input as LibreYOLO prepares images for YOLOv9, and
//! the model's raw head is decoded into boxes in the frame's pixels as LibreYOLO's
//! post-processing does (multi-label, class-wise non-maximum suppression).
//!
//! The model ends at its head (robocar_tflite cuts the export's decoding tail off, see
//! `robocar_tflite::network_output`): per anchor 4 x 16 box logits (DFL: each side of the
//! box, left, top, right, bottom, as a distribution over 0..15 grid cells) and one logit
//! per class. Anchors are the centres of the cells of the stride 8, 16 and 32 grids, in
//! that order, each grid row by row; they follow from the input size, so the network can
//! run at any multiple of 32 (on the phone 480x640: the camera's whole frame).

use anyhow::{bail, Result};
use image::RgbImage;

/// The 80 COCO class names, indexed by `Det::cls`.
pub const COCO: [&str; 80] = [
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat", "traffic light", "fire hydrant", "stop sign",
    "parking meter", "bench", "bird", "cat", "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe", "backpack", "umbrella",
    "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove", "skateboard",
    "surfboard", "tennis racket", "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange",
    "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch", "potted plant", "bed", "dining table", "toilet", "tv",
    "laptop", "mouse", "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink", "refrigerator", "book", "clock", "vase",
    "scissors", "teddy bear", "hair drier", "toothbrush",
];

/// Bins per box side (DFL).
pub const BINS: usize = 16;
/// The strides of the head's grids, in the order of its anchors.
pub const STRIDES: [usize; 3] = [8, 16, 32];
/// Non-maximum suppression: a box overlapping a better one of its class by more is dropped
/// (LibreYOLO's default).
pub const IOU: f32 = 0.45;
/// At most this many objects per frame (LibreYOLO's `max_det`).
pub const MAX_DET: usize = 300;

/// One output tensor of the model.
#[derive(Clone, Debug, PartialEq)]
pub struct Output {
    pub name: String,
    pub shape: Vec<usize>,
    pub data: Vec<f32>,
}

/// One detection: corners in pixels of the frame, score (0..1) and class index.
#[derive(Clone, Debug, PartialEq)]
pub struct Det {
    pub x1: f32,
    pub y1: f32,
    pub x2: f32,
    pub y2: f32,
    pub score: f32,
    pub cls: usize,
}

/// A frame letterboxed into the model's input.
pub struct Letterbox {
    /// NCHW, 1 x 3 x H x W, RGB scaled to 0..1.
    pub input: Vec<f32>,
    /// Model pixels per frame pixel.
    pub scale: f32,
    /// Where the frame sits in the input: padding left and above, model pixels.
    pub pad_x: u32,
    pub pad_y: u32,
}

/// Letterbox `img` into a `w` x `h` input as LibreYOLO does for YOLOv9: scaled to fit
/// (sizes rounded down), bilinear as OpenCV's INTER_LINEAR (pixel centres, no
/// smoothing), centred (the geometry MultimediaTechLab trained the weights with), the rest
/// grey (114), RGB / 255. A camera frame of the input's size goes in as it is.
pub fn letterbox(img: &RgbImage, w: usize, h: usize) -> Letterbox {
    let (w0, h0) = (img.width() as usize, img.height() as usize);
    if w0 == 0 || h0 == 0 {
        // No picture: all padding (the bilinear taps below need a pixel to read).
        return Letterbox { input: vec![114.0 / 255.0; 3 * w * h], scale: 1.0, pad_x: (w / 2) as u32, pad_y: (h / 2) as u32 };
    }
    let r = (w as f64 / w0.max(1) as f64).min(h as f64 / h0.max(1) as f64);
    let (nw, nh) = (((w0 as f64 * r) as usize).clamp(1, w), ((h0 as f64 * r) as usize).clamp(1, h));
    let (px, py) = ((w - nw) / 2, (h - nh) / 2);
    let plane = w * h;
    let mut input = vec![114.0 / 255.0; 3 * plane];
    let src = img.as_raw();
    if (nw, nh) == (w0, h0) {
        for y in 0..nh {
            for x in 0..nw {
                let (s, d) = ((y * w0 + x) * 3, (y + py) * w + x + px);
                for c in 0..3 {
                    input[c * plane + d] = src[s + c] as f32 / 255.0;
                }
            }
        }
    } else {
        // Source coordinate of a destination pixel centre, and the two neighbours' weights.
        let taps = |n: usize, n0: usize| -> Vec<(usize, usize, f32)> {
            let k = n0 as f32 / n as f32;
            (0..n)
                .map(|i| {
                    let s = ((i as f32 + 0.5) * k - 0.5).max(0.0);
                    let a = (s as usize).min(n0 - 1);
                    (a, (a + 1).min(n0 - 1), s - a as f32)
                })
                .collect()
        };
        let (tx, ty) = (taps(nw, w0), taps(nh, h0));
        for (y, &(y0, y1, fy)) in ty.iter().enumerate() {
            for (x, &(x0, x1, fx)) in tx.iter().enumerate() {
                let d = (y + py) * w + x + px;
                for c in 0..3 {
                    let p = |xx: usize, yy: usize| src[(yy * w0 + xx) * 3 + c] as f32;
                    let top = p(x0, y0) + (p(x1, y0) - p(x0, y0)) * fx;
                    let bottom = p(x0, y1) + (p(x1, y1) - p(x0, y1)) * fx;
                    input[c * plane + d] = (top + (bottom - top) * fy) / 255.0;
                }
            }
        }
    }
    Letterbox { input, scale: r as f32, pad_x: px as u32, pad_y: py as u32 }
}

/// The anchors of an `h` x `w` input: (x, y, stride), x and y in grid cells (the cell's
/// centre), in the head's order.
pub fn anchors(h: usize, w: usize) -> Vec<(f32, f32, f32)> {
    let mut a = Vec::new();
    for s in STRIDES {
        for y in 0..h / s {
            for x in 0..w / s {
                a.push((x as f32 + 0.5, y as f32 + 0.5, s as f32));
            }
        }
    }
    a
}

/// The model's head, either way round: [1, channels, anchors] (ONNX's, from tract) or
/// [1, anchors, channels] (from TensorFlow Lite, which keeps the NHWC order).
pub struct Head<'a> {
    data: &'a [f32],
    channels: usize,
    anchors: usize,
    anchors_first: bool,
}

impl<'a> Head<'a> {
    /// The head in `o` of a model with `anchors` anchors.
    pub fn new(o: &'a Output, anchors: usize) -> Result<Head<'a>> {
        let (anchors_first, channels) = match o.shape[..] {
            [1, a, c] if a == anchors => (true, c),
            [1, c, a] if a == anchors => (false, c),
            _ => bail!("output {} has shape {:?}: not a head of {anchors} anchors", o.name, o.shape),
        };
        if channels <= 4 * BINS {
            bail!("output {} has shape {:?}: not 4 x {BINS} box channels and classes", o.name, o.shape);
        }
        if o.data.len() != channels * anchors {
            bail!("output {} has {} values for shape {:?}", o.name, o.data.len(), o.shape);
        }
        Ok(Head { data: &o.data, channels, anchors, anchors_first })
    }
    pub fn classes(&self) -> usize {
        self.channels - 4 * BINS
    }
    /// Channel `c` of anchor `i`.
    fn at(&self, c: usize, i: usize) -> f32 {
        if self.anchors_first {
            self.data[i * self.channels + c]
        } else {
            self.data[c * self.anchors + i]
        }
    }
    /// The logit of class `c` at anchor `i`.
    pub fn logit(&self, c: usize, i: usize) -> f32 {
        self.at(4 * BINS + c, i)
    }
    /// The box of anchor `i` at `anchor` (x, y, stride), x1 y1 x2 y2 in input pixels: each
    /// side's distance from the anchor is the expectation of its bins' softmax.
    pub fn bbox(&self, i: usize, anchor: (f32, f32, f32)) -> [f32; 4] {
        let mut d = [0f32; 4];
        for (k, d) in d.iter_mut().enumerate() {
            let l: [f32; BINS] = std::array::from_fn(|j| self.at(k * BINS + j, i));
            let m = l.iter().fold(f32::NEG_INFINITY, |m, &v| m.max(v));
            let (mut sum, mut weighted) = (0f32, 0f32);
            for (j, &v) in l.iter().enumerate() {
                let e = (v - m).exp();
                sum += e;
                weighted += j as f32 * e;
            }
            *d = weighted / sum;
        }
        let (ax, ay, s) = anchor;
        [(ax - d[0]) * s, (ay - d[1]) * s, (ax + d[2]) * s, (ay + d[3]) * s]
    }
}

/// The detections of at least `conf` in the model's head, in the pixels of the `w0` x `h0`
/// frame that `lb` was made from, for an `h` x `w` input. As LibreYOLO: every class of an
/// anchor whose score passes gives a detection (multi-label); boxes are moved back out of
/// the letterbox and clipped to the frame, empty ones dropped; then non-maximum
/// suppression per class, at most `MAX_DET`. A box is only worked out for an anchor with a
/// score that passes, and a score only for a logit that passes: the rest of the 6300
/// anchors cost a comparison each.
pub fn decode(outputs: &[Output], conf: f32, lb: &Letterbox, [h, w]: [usize; 2], w0: u32, h0: u32) -> Result<Vec<Det>> {
    let Some(o) = outputs.first() else { bail!("the model has no output") };
    let anchors = anchors(h, w);
    let head = Head::new(o, anchors.len())?;
    // A threshold that is not a number would let every logit pass (`l < NaN` is false,
    // so nothing is skipped): hundreds of thousands of objects, all "found".
    if conf.is_nan() {
        bail!("the minimum score is not a number");
    }
    // sigmoid(x) >= conf  <=>  x >= ln(conf / (1 - conf)).
    let conf = conf.clamp(1e-6, 1.0);
    let min_logit = if conf >= 1.0 { f32::INFINITY } else { (conf / (1.0 - conf)).ln() };
    let (r, px, py) = (lb.scale, lb.pad_x as f32, lb.pad_y as f32);
    let fx = |v: f32| ((v - px) / r).clamp(0.0, w0 as f32);
    let fy = |v: f32| ((v - py) / r).clamp(0.0, h0 as f32);
    let mut dets = Vec::new();
    for (i, &anchor) in anchors.iter().enumerate() {
        let mut bbox = None;
        for c in 0..head.classes() {
            let l = head.logit(c, i);
            // NaN never passes.
            if l.is_nan() || l < min_logit {
                continue;
            }
            let score = 1.0 / (1.0 + (-l).exp());
            let b = *bbox.get_or_insert_with(|| head.bbox(i, anchor));
            let d = Det { x1: fx(b[0]), y1: fy(b[1]), x2: fx(b[2]), y2: fy(b[3]), score, cls: c };
            if d.x2 > d.x1 && d.y2 > d.y1 {
                dets.push(d);
            }
        }
    }
    Ok(nms(dets))
}

fn iou(a: &Det, b: &Det) -> f32 {
    let w = (a.x2.min(b.x2) - a.x1.max(b.x1)).max(0.0);
    let h = (a.y2.min(b.y2) - a.y1.max(b.y1)).max(0.0);
    let inter = w * h;
    inter / ((a.x2 - a.x1) * (a.y2 - a.y1) + (b.x2 - b.x1) * (b.y2 - b.y1) - inter + 1e-6)
}

/// Class-wise non-maximum suppression (`IOU`), highest score first, at most `MAX_DET`.
pub fn nms(mut dets: Vec<Det>) -> Vec<Det> {
    dets.sort_by(|a, b| b.score.total_cmp(&a.score));
    let mut keep: Vec<Det> = Vec::new();
    for d in dets {
        if keep.len() == MAX_DET {
            break;
        }
        if keep.iter().all(|k| k.cls != d.cls || iou(k, &d) <= IOU) {
            keep.push(d);
        }
    }
    keep
}

/// The number of classes the model at `engine` finds: its head, from a blank frame (which
/// also checks the engine runs and its output is a head for its input size).
pub fn classes(engine: &dyn crate::engine::Engine) -> Result<usize> {
    let [_, _, h, w] = engine.input_shape();
    let lb = letterbox(&RgbImage::new(64, 64), w, h);
    let out = engine.run(&lb.input)?;
    decode(&out, 0.5, &lb, [h, w], 64, 64)?;
    Ok(Head::new(&out[0], anchors(h, w).len())?.classes())
}

/// Letterbox, run, decode: the detections of at least `conf` in `img`, in its pixels.
pub fn detect(engine: &dyn crate::engine::Engine, img: &RgbImage, conf: f32) -> Result<Vec<Det>> {
    let [_, _, h, w] = engine.input_shape();
    let lb = letterbox(img, w, h);
    let out = engine.run(&lb.input)?;
    decode(&out, conf, &lb, [h, w], img.width(), img.height())
}

/// A head of an `h` x `w` input ([1, channels, anchors]) that finds the given objects:
/// (class, box x1 y1 x2 y2 in input pixels, score), each at the stride-16 anchor nearest
/// its centre. Nothing else scores above 0.0001.
#[cfg(test)]
pub(crate) fn fake_head(h: usize, w: usize, classes: usize, objects: &[(usize, [f32; 4], f32)]) -> Output {
    let anchors = anchors(h, w);
    let (n, ch) = (anchors.len(), 4 * BINS + classes);
    let mut data = vec![-10.0; ch * n];
    for &(cls, b, score) in objects {
        let (cx, cy) = ((b[0] + b[2]) / 2.0, (b[1] + b[3]) / 2.0);
        let (gx, gy) = ((cx / 16.0) as usize, (cy / 16.0) as usize);
        let i = (h / 8) * (w / 8) + gy * (w / 16) + gx;
        let (ax, ay) = (gx as f32 + 0.5, gy as f32 + 0.5);
        let sides = [ax - b[0] / 16.0, ay - b[1] / 16.0, b[2] / 16.0 - ax, b[3] / 16.0 - ay];
        for (k, d) in sides.into_iter().enumerate() {
            // Two neighbouring bins whose expectation is d.
            let (lo, f) = (d.floor() as usize, d - d.floor());
            for j in 0..BINS {
                let p = if j == lo { 1.0 - f } else if j == lo + 1 { f } else { 0.0 };
                data[(k * BINS + j) * n + i] = if p > 0.0 { p.ln() } else { -60.0 };
            }
        }
        for c in 0..classes {
            data[(4 * BINS + c) * n + i] = if c == cls { (score / (1.0 - score)).ln() } else { -10.0 };
        }
    }
    Output { name: "head".into(), shape: vec![1, ch, n], data }
}

#[cfg(test)]
mod tests {
    use super::*;
    use image::Rgb;

    #[test]
    fn letterboxes_a_camera_frame_into_the_model_input() {
        // The camera's 640x480 frame into the phone's 480x640 input: as it is.
        let mut img = RgbImage::from_pixel(640, 480, Rgb([0, 0, 51]));
        img.put_pixel(3, 2, Rgb([255, 0, 0]));
        let lb = letterbox(&img, 640, 480);
        assert_eq!((lb.scale, lb.pad_x, lb.pad_y), (1.0, 0, 0));
        assert!((lb.input[2 * 640 * 480] - 0.2).abs() < 1e-6 && lb.input[2 * 640 + 3] == 1.0, "RGB / 255, NCHW");
        // Into a square 640x640 input: 80 rows of grey above and below.
        let lb = letterbox(&img, 640, 640);
        assert_eq!((lb.scale, lb.pad_x, lb.pad_y), (1.0, 0, 80));
        let at = |c: usize, x: usize, y: usize| lb.input[c * 640 * 640 + y * 640 + x];
        assert!((at(0, 10, 50) - 114.0 / 255.0).abs() < 1e-6 && (at(0, 10, 600) - 114.0 / 255.0).abs() < 1e-6, "grey padding");
        assert!(at(0, 3, 82) == 1.0 && (at(2, 300, 300) - 0.2).abs() < 1e-6);
        // Scaled down by half: each pixel the mean of a 2x2 block, as OpenCV's bilinear.
        let mut img = RgbImage::from_pixel(1280, 960, Rgb([0, 0, 0]));
        img.put_pixel(0, 0, Rgb([200, 0, 0]));
        img.put_pixel(1, 1, Rgb([100, 0, 0]));
        let lb = letterbox(&img, 640, 480);
        assert_eq!((lb.scale, lb.pad_x, lb.pad_y), (0.5, 0, 0));
        assert!((lb.input[0] - 75.0 / 255.0).abs() < 1e-6, "{}", lb.input[0] * 255.0);
    }

    #[test]
    fn anchors_follow_the_input_size() {
        assert_eq!(anchors(640, 640).len(), 8400);
        let a = anchors(480, 640);
        assert_eq!(a.len(), 60 * 80 + 30 * 40 + 15 * 20);
        assert_eq!((a[0], a[81], a[4800], a[6299]), ((0.5, 0.5, 8.0), (1.5, 1.5, 8.0), (0.5, 0.5, 16.0), (19.5, 14.5, 32.0)));
    }

    #[test]
    fn decodes_boxes_into_frame_pixels_and_drops_overlaps() {
        // A 640x480 frame letterboxed into a 640x640 input: 80 rows above.
        let lb = Letterbox { input: vec![], scale: 1.0, pad_x: 0, pad_y: 80 };
        let out = fake_head(
            640,
            640,
            80,
            &[
                // A person, and a weaker box over most of it: one person.
                (0, [290.0, 180.0, 350.0, 380.0], 0.9),
                (0, [294.0, 150.0, 354.0, 350.0], 0.6),
                // A car elsewhere, kept.
                (2, [500.0, 300.0, 600.0, 360.0], 0.5),
                // Too weak.
                (11, [100.0, 100.0, 120.0, 120.0], 0.2),
            ],
        );
        let dets = decode(std::slice::from_ref(&out), 0.35, &lb, [640, 640], 640, 480).unwrap();
        assert_eq!(dets.iter().map(|d| (d.cls, (d.score * 100.0).round())).collect::<Vec<_>>(), [(0, 90.0), (2, 50.0)], "{dets:?}");
        let p = &dets[0];
        assert!((p.x1 - 290.0).abs() < 1e-3 && (p.y1 - 100.0).abs() < 1e-3 && (p.x2 - 350.0).abs() < 1e-3 && (p.y2 - 300.0).abs() < 1e-3, "{p:?}");
        // The same anchors first, as TensorFlow Lite gives them.
        let (ch, n) = (out.shape[1], out.shape[2]);
        let data = (0..n * ch).map(|k| out.data[(k % ch) * n + k / ch]).collect();
        let t = Output { name: "head".into(), shape: vec![1, n, ch], data };
        assert_eq!(decode(&[t], 0.35, &lb, [640, 640], 640, 480).unwrap(), dets);
        // Two classes of one anchor both pass: two detections (multi-label).
        let out = fake_head(480, 640, 80, &[(0, [100.0, 100.0, 200.0, 300.0], 0.8)]);
        let mut both = out.clone();
        let i = 60 * 80 + (200 / 16) * 40 + 150 / 16;
        both.data[(4 * BINS + 1) * out.shape[2] + i] = 0.0;
        let dets = decode(&[both], 0.35, &Letterbox { input: vec![], scale: 1.0, pad_x: 0, pad_y: 0 }, [480, 640], 640, 480).unwrap();
        assert_eq!(dets.iter().map(|d| d.cls).collect::<Vec<_>>(), [0, 1]);
        // Boxes reaching into the padding end at the frame's edge.
        let out = fake_head(640, 640, 80, &[(0, [10.0, 40.0, 70.0, 300.0], 0.9)]);
        let d = &decode(&[out], 0.35, &lb, [640, 640], 640, 480).unwrap()[0];
        assert!(d.y1 == 0.0 && (d.x1 - 10.0).abs() < 1e-3, "{d:?}");
    }

    #[test]
    fn odd_outputs_are_errors_not_panics() {
        let lb = Letterbox { input: vec![], scale: 1.0, pad_x: 0, pad_y: 0 };
        let out = |shape: Vec<usize>, len: usize| Output { name: "o".into(), shape, data: vec![0.5; len] };
        assert!(decode(&[], 0.3, &lb, [64, 64], 64, 64).is_err());
        assert!(decode(&[out(vec![1, 144, 84], 100)], 0.3, &lb, [64, 64], 64, 64).is_err(), "too few values");
        assert!(decode(&[out(vec![1, 144, 85], 144 * 85)], 0.3, &lb, [64, 64], 64, 64).is_err(), "not the anchors of the input");
        assert!(decode(&[out(vec![1, 64, 84], 64 * 84)], 0.3, &lb, [64, 64], 64, 64).is_err(), "no classes");
        let nan = Output { name: "o".into(), shape: vec![1, 144, 84], data: vec![f32::NAN; 144 * 84] };
        assert!(decode(&[nan], 0.3, &lb, [64, 64], 64, 64).unwrap().is_empty());
    }
}
