//! `onnx2tflite <in.onnx> <out.tflite> [--size HxW] [--f32] [--output <tensor>]`: the build
//! step that turns the detector's ONNX export (LibreYOLO9t) into the file the app runs with
//! TensorFlow Lite (see robocar_tflite::convert).
//!
//! - `--size HxW`: the input's height and width, default 480x640: the camera's landscape
//!   frame (640x480) goes in whole, with no letterbox padding to compute. A YOLO's strides
//!   go up to 32, so both must be multiples of 32.
//! - `--f32`: float32 weights; by default they are float16 (half the file, the precision
//!   the GPU delegate computes in anyway), turned back into float32 by DEQUANTIZE ops when
//!   the model loads.
//! - `--output <tensor>`: the ONNX tensor to end the graph at; by default the graph's
//!   output, or for a detector export the input of its post-processing tail (box decoding,
//!   top-k), which the app does in Rust.

const USAGE: &str = "usage: onnx2tflite <in.onnx> <out.tflite> [--size HxW (default 480x640)] [--f32] [--output <tensor>]";

/// The camera's frame, landscape: 640 wide, 480 high.
const DEFAULT_SIZE: [usize; 2] = [480, 640];

fn main() {
    let mut options = robocar_tflite::Options { size: Some(DEFAULT_SIZE), ..Default::default() };
    let mut files = Vec::new();
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--f32" => options.fp16 = false,
            "--output" => options.output = Some(args.next().unwrap_or_else(|| fail(USAGE))),
            "--size" => options.size = Some(size(&args.next().unwrap_or_else(|| fail(USAGE)))),
            _ if a.starts_with("--") => fail(USAGE),
            _ => files.push(a),
        }
    }
    let [input, output] = &files[..] else { fail(USAGE) };
    match robocar_tflite::convert_file(input.as_ref(), output.as_ref(), &options) {
        Ok(summary) => println!("{output}: {summary}"),
        Err(e) => fail(&format!("onnx2tflite: {e}")),
    }
}

/// "480x640" -> [480, 640] (height, width).
fn size(s: &str) -> [usize; 2] {
    let parsed = s.split_once('x').and_then(|(h, w)| Some([h.parse::<usize>().ok()?, w.parse::<usize>().ok()?]));
    match parsed {
        Some(hw) if hw.iter().all(|&v| v > 0 && v % 32 == 0) => hw,
        _ => fail(&format!("--size {s}: give HxW, both multiples of 32 (e.g. 480x640)")),
    }
}

fn fail(message: &str) -> ! {
    eprintln!("{message}");
    std::process::exit(2);
}
