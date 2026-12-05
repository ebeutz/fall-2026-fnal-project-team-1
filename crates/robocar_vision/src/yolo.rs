//! YOLO before and after the model, the same for every engine: the camera frame
//! letterboxed into the model's input, and the model's output decoded into boxes in the
//! frame's pixels. Ported from yolo_vk's `detect` (which did this around the Pi's GPU
//! engine), so the boxes are those the Pi found in the same picture.

use anyhow::{bail, Result};
use image::{imageops::FilterType, RgbImage};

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

/// One output tensor of the model, as the ONNX model defines it.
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

/// Letterbox `img` into a `w` x `h` input (like Ultralytics): scaled to fit, centred, the
/// rest grey (114).
pub fn letterbox(img: &RgbImage, w: usize, h: usize) -> Letterbox {
    let (w0, h0) = img.dimensions();
    let r = (w as f32 / w0.max(1) as f32).min(h as f32 / h0.max(1) as f32);
    let (nw, nh) = (((w0 as f32 * r).round() as u32).clamp(1, w as u32), ((h0 as f32 * r).round() as u32).clamp(1, h as u32));
    let resized;
    let src = if (nw, nh) == (w0, h0) {
        img
    } else {
        resized = image::imageops::resize(img, nw, nh, FilterType::Triangle);
        &resized
    };
    let (px, py) = ((w as u32 - nw) / 2, (h as u32 - nh) / 2);
    let mut input = vec![114.0 / 255.0; 3 * w * h];
    let plane = w * h;
    for (x, y, p) in src.enumerate_pixels() {
        let i = (y + py) as usize * w + (x + px) as usize;
        for c in 0..3 {
            input[c * plane + i] = p[c] as f32 / 255.0;
        }
    }
    Letterbox { input, scale: r, pad_x: px, pad_y: py }
}

/// The detections of at least `conf` in the model's outputs, in the pixels of the
/// `w0` x `h0` frame that `lb` was made from. Two output layouts are understood:
/// - [1, 4 + classes, N]: per anchor a box (cx, cy, w, h) and every class's score (0..1),
///   as yolo_vk's YOLO26n export has it; overlapping boxes are then dropped per class
///   (non-maximum suppression).
/// - [1, N, 6]: boxes already chosen by the model (x1, y1, x2, y2, score, class), as an
///   end-to-end (NMS-free) export has them.
pub fn decode(outputs: &[Output], conf: f32, lb: &Letterbox, w0: u32, h0: u32) -> Result<Vec<Det>> {
    let Some(o) = outputs.first() else { bail!("the model has no output") };
    let (r, px, py) = (lb.scale, lb.pad_x as f32, lb.pad_y as f32);
    let fx = |v: f32| ((v - px) / r).clamp(0.0, w0 as f32);
    let fy = |v: f32| ((v - py) / r).clamp(0.0, h0 as f32);
    let shape: Vec<usize> = o.shape.iter().copied().skip_while(|&d| d == 1).collect();
    let (rows, cols) = match shape[..] {
        [a, b] => (a, b),
        [a] => (1, a),
        _ => bail!("output {} has shape {:?}: not a detector's", o.name, o.shape),
    };
    if o.data.len() < rows * cols {
        bail!("output {} has {} values for shape {:?}", o.name, o.data.len(), o.shape);
    }
    let d = &o.data;
    let mut dets = Vec::new();
    if cols == 6 && rows != 6 {
        // End to end: the model has done the suppression.
        for b in d.chunks_exact(6).take(rows) {
            let score = b[4];
            if score.is_nan() || score < conf || b[5].is_nan() || b[5] < 0.0 {
                continue;
            }
            dets.push(Det { x1: fx(b[0]), y1: fy(b[1]), x2: fx(b[2]), y2: fy(b[3]), score, cls: b[5] as usize });
        }
        dets.sort_by(|a, b| b.score.total_cmp(&a.score));
        return Ok(dets);
    }
    if rows <= 4 {
        bail!("output {} has shape {:?}: not a detector's", o.name, o.shape);
    }
    let (classes, n) = (rows - 4, cols);
    for i in 0..n {
        let (mut best, mut cls) = (0f32, 0usize);
        for c in 0..classes {
            let s = d[(4 + c) * n + i];
            if s > best {
                best = s;
                cls = c;
            }
        }
        if best < conf {
            continue;
        }
        let (cx, cy, bw, bh) = (d[i], d[n + i], d[2 * n + i], d[3 * n + i]);
        dets.push(Det { x1: fx(cx - bw / 2.0), y1: fy(cy - bh / 2.0), x2: fx(cx + bw / 2.0), y2: fy(cy + bh / 2.0), score: best, cls });
    }
    Ok(nms(dets))
}

fn iou(a: &Det, b: &Det) -> f32 {
    let w = (a.x2.min(b.x2) - a.x1.max(b.x1)).max(0.0);
    let h = (a.y2.min(b.y2) - a.y1.max(b.y1)).max(0.0);
    let inter = w * h;
    inter / ((a.x2 - a.x1) * (a.y2 - a.y1) + (b.x2 - b.x1) * (b.y2 - b.y1) - inter + 1e-6)
}

/// Class-wise non-maximum suppression (IoU 0.45), highest score first.
pub fn nms(mut dets: Vec<Det>) -> Vec<Det> {
    dets.sort_by(|a, b| b.score.total_cmp(&a.score));
    let mut keep: Vec<Det> = Vec::new();
    for d in dets {
        if keep.iter().all(|k| k.cls != d.cls || iou(k, &d) < 0.45) {
            keep.push(d);
        }
    }
    keep
}

/// Letterbox, run, decode: the detections of at least `conf` in `img`, in its pixels.
pub fn detect(engine: &dyn crate::engine::Engine, img: &RgbImage, conf: f32) -> Result<Vec<Det>> {
    let [_, _, h, w] = engine.input_shape();
    let lb = letterbox(img, w, h);
    let out = engine.run(&lb.input)?;
    decode(&out, conf, &lb, img.width(), img.height())
}

#[cfg(test)]
mod tests {
    use super::*;
    use image::Rgb;

    #[test]
    fn letterboxes_a_camera_frame_into_the_model_input() {
        // A 640x480 frame into 640x384: scaled to 512x384, 64 px of grey either side.
        let mut img = RgbImage::from_pixel(640, 480, Rgb([255, 0, 0]));
        img.put_pixel(0, 0, Rgb([0, 255, 0]));
        let lb = letterbox(&img, 640, 384);
        assert_eq!((lb.scale, lb.pad_x, lb.pad_y), (0.8, 64, 0));
        assert_eq!(lb.input.len(), 3 * 640 * 384);
        let at = |c: usize, x: usize, y: usize| lb.input[c * 640 * 384 + y * 640 + x];
        assert!((at(0, 10, 100) - 114.0 / 255.0).abs() < 1e-6 && (at(0, 630, 300) - 114.0 / 255.0).abs() < 1e-6, "grey padding");
        assert!((at(0, 320, 200) - 1.0).abs() < 1e-6 && at(1, 320, 200) == 0.0 && at(2, 320, 200) == 0.0, "red, scaled to 0..1, NCHW");
        // A frame of the input's size goes in as it is.
        let lb = letterbox(&RgbImage::from_pixel(640, 384, Rgb([0, 0, 51])), 640, 384);
        assert_eq!((lb.scale, lb.pad_x, lb.pad_y), (1.0, 0, 0));
        assert!((lb.input[2 * 640 * 384] - 0.2).abs() < 1e-6);
    }

    /// A [1, 4 + classes, n] output with the given anchors (cx, cy, w, h, class, score).
    fn raw(classes: usize, anchors: &[(f32, f32, f32, f32, usize, f32)]) -> Output {
        let n = anchors.len();
        let mut data = vec![0.0; (4 + classes) * n];
        for (i, &(cx, cy, w, h, c, s)) in anchors.iter().enumerate() {
            data[i] = cx;
            data[n + i] = cy;
            data[2 * n + i] = w;
            data[3 * n + i] = h;
            data[(4 + c) * n + i] = s;
        }
        Output { name: "output0".into(), shape: vec![1, 4 + classes, n], data }
    }

    #[test]
    fn decodes_boxes_into_frame_pixels_and_drops_overlaps() {
        let lb = Letterbox { input: vec![], scale: 0.8, pad_x: 64, pad_y: 0 };
        let out = raw(
            80,
            &[
                // A person, and a weaker box over most of it: one person.
                (320.0, 192.0, 80.0, 160.0, 0, 0.9),
                (322.0, 194.0, 80.0, 160.0, 0, 0.6),
                // A car where the person is: another class, kept.
                (320.0, 192.0, 80.0, 160.0, 2, 0.5),
                // Too weak.
                (100.0, 100.0, 20.0, 20.0, 11, 0.2),
            ],
        );
        let dets = decode(&[out], 0.35, &lb, 640, 480).unwrap();
        assert_eq!(dets.len(), 2, "{dets:?}");
        let p = &dets[0];
        assert_eq!((p.cls, p.score), (0, 0.9));
        // x: (280 - 64) / 0.8 = 270, y: 112 / 0.8 = 140.
        assert!((p.x1 - 270.0).abs() < 1e-3 && (p.y1 - 140.0).abs() < 1e-3 && (p.x2 - 370.0).abs() < 1e-3 && (p.y2 - 340.0).abs() < 1e-3, "{p:?}");
        assert_eq!(dets[1].cls, 2);
        // Boxes reaching into the padding end at the frame's edge.
        let out = raw(80, &[(40.0, 192.0, 60.0, 500.0, 0, 0.9)]);
        let d = &decode(&[out], 0.35, &lb, 640, 480).unwrap()[0];
        assert!(d.x1 == 0.0 && d.y1 == 0.0 && d.y2 == 480.0, "{d:?}");
    }

    #[test]
    fn decodes_an_end_to_end_output() {
        let lb = Letterbox { input: vec![], scale: 1.0, pad_x: 0, pad_y: 0 };
        let data = vec![10.0, 20.0, 30.0, 60.0, 0.8, 0.0, 5.0, 5.0, 9.0, 9.0, 0.1, 3.0, 100.0, 50.0, 140.0, 90.0, 0.5, 11.0];
        let dets = decode(&[Output { name: "output0".into(), shape: vec![1, 3, 6], data }], 0.35, &lb, 640, 384).unwrap();
        assert_eq!(dets.iter().map(|d| (d.cls, d.score)).collect::<Vec<_>>(), [(0, 0.8), (11, 0.5)]);
        assert_eq!((dets[1].x1, dets[1].y2), (100.0, 90.0));
    }

    #[test]
    fn odd_outputs_are_errors_not_panics() {
        let lb = Letterbox { input: vec![], scale: 1.0, pad_x: 0, pad_y: 0 };
        let out = |shape: Vec<usize>, len: usize| Output { name: "o".into(), shape, data: vec![0.5; len] };
        assert!(decode(&[], 0.3, &lb, 64, 64).is_err());
        assert!(decode(&[out(vec![1, 84, 10], 100)], 0.3, &lb, 64, 64).is_err(), "too few values");
        assert!(decode(&[out(vec![1, 3, 10], 30)], 0.3, &lb, 64, 64).is_err(), "no classes");
        assert!(decode(&[out(vec![2, 84, 10, 3], 84 * 60)], 0.3, &lb, 64, 64).is_err());
        let nan = Output { name: "o".into(), shape: vec![1, 84, 4], data: vec![f32::NAN; 84 * 4] };
        assert!(decode(&[nan], 0.3, &lb, 64, 64).unwrap().is_empty());
    }
}
