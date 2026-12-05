//! `onnx2tflite [--fp32] [--output <tensor>] <in.onnx> <out.tflite>`: the build step that
//! turns the YOLO model into the file the app runs with TensorFlow Lite (see
//! robocar_tflite::convert). Weights are float16 unless --fp32; --output picks the ONNX
//! tensor to end the graph at (by default the graph's output, or for an end-to-end
//! detector the input of its top-k selection).

const USAGE: &str = "usage: onnx2tflite [--fp32] [--output <tensor>] <in.onnx> <out.tflite>";

fn main() {
    let mut options = robocar_tflite::Options::default();
    let mut files = Vec::new();
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--fp32" => options.fp16 = false,
            "--output" => options.output = Some(args.next().unwrap_or_else(|| fail(USAGE))),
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

fn fail(message: &str) -> ! {
    eprintln!("{message}");
    std::process::exit(2);
}
