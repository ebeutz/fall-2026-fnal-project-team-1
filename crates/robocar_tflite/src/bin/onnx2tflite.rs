//! `onnx2tflite <in.onnx> <out.tflite>`: the build step that turns the YOLO model into the
//! file the app runs with TensorFlow Lite (see robocar_tflite::convert).

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let [_, input, output] = &args[..] else {
        eprintln!("usage: onnx2tflite <in.onnx> <out.tflite>");
        std::process::exit(2);
    };
    match robocar_tflite::convert_file(input.as_ref(), output.as_ref()) {
        Ok(summary) => println!("{output}: {summary}"),
        Err(e) => {
            eprintln!("onnx2tflite: {e}");
            std::process::exit(1);
        }
    }
}
