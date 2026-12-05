//! The `onnx2tflite` build step as the APK build runs it: what it accepts, what it refuses
//! (sizes that are not multiples of 32, bad arguments, missing files), and that it writes
//! a .tflite file. The small ONNX model is written here with prost (the few fields of
//! onnx.proto it needs); with ROBOCAR_TEST_ONNX the real model is converted too.

use prost::Message;
use std::process::Command;

#[derive(Clone, PartialEq, Message)]
struct ModelProto {
    #[prost(int64, tag = "1")]
    ir_version: i64,
    #[prost(message, optional, tag = "7")]
    graph: Option<GraphProto>,
    #[prost(message, repeated, tag = "8")]
    opset_import: Vec<OperatorSetId>,
}

#[derive(Clone, PartialEq, Message)]
struct OperatorSetId {
    #[prost(string, tag = "1")]
    domain: String,
    #[prost(int64, tag = "2")]
    version: i64,
}

#[derive(Clone, PartialEq, Message)]
struct GraphProto {
    #[prost(message, repeated, tag = "1")]
    node: Vec<NodeProto>,
    #[prost(message, repeated, tag = "5")]
    initializer: Vec<TensorProto>,
    #[prost(message, repeated, tag = "11")]
    input: Vec<ValueInfo>,
    #[prost(message, repeated, tag = "12")]
    output: Vec<ValueInfo>,
}

#[derive(Clone, PartialEq, Message)]
struct NodeProto {
    #[prost(string, repeated, tag = "1")]
    input: Vec<String>,
    #[prost(string, repeated, tag = "2")]
    output: Vec<String>,
    #[prost(string, tag = "3")]
    name: String,
    #[prost(string, tag = "4")]
    op_type: String,
    #[prost(message, repeated, tag = "5")]
    attribute: Vec<AttributeProto>,
}

#[derive(Clone, PartialEq, Message)]
struct AttributeProto {
    #[prost(string, tag = "1")]
    name: String,
    #[prost(int64, repeated, tag = "8")]
    ints: Vec<i64>,
    #[prost(int32, tag = "20")]
    r#type: i32,
}

#[derive(Clone, PartialEq, Message)]
struct TensorProto {
    #[prost(int64, repeated, tag = "1")]
    dims: Vec<i64>,
    #[prost(int32, tag = "2")]
    data_type: i32,
    #[prost(float, repeated, tag = "4")]
    float_data: Vec<f32>,
    #[prost(string, tag = "8")]
    name: String,
}

#[derive(Clone, PartialEq, Message)]
struct ValueInfo {
    #[prost(string, tag = "1")]
    name: String,
    #[prost(message, optional, tag = "2")]
    r#type: Option<TypeProto>,
}

#[derive(Clone, PartialEq, Message)]
struct TypeProto {
    #[prost(message, optional, tag = "1")]
    tensor_type: Option<TensorTypeProto>,
}

#[derive(Clone, PartialEq, Message)]
struct TensorTypeProto {
    #[prost(int32, tag = "1")]
    elem_type: i32,
    #[prost(message, optional, tag = "2")]
    shape: Option<ShapeProto>,
}

#[derive(Clone, PartialEq, Message)]
struct ShapeProto {
    #[prost(message, repeated, tag = "1")]
    dim: Vec<DimProto>,
}

#[derive(Clone, PartialEq, Message)]
struct DimProto {
    #[prost(int64, optional, tag = "1")]
    dim_value: Option<i64>,
    #[prost(string, optional, tag = "2")]
    dim_param: Option<String>,
}

/// A 3x3 stride-2 convolution of an image whose batch, height and width are open.
fn small_model() -> Vec<u8> {
    let dim = |v: Option<i64>| DimProto { dim_value: v, dim_param: v.is_none().then(|| "n".to_string()) };
    let input = ValueInfo {
        name: "images".into(),
        r#type: Some(TypeProto { tensor_type: Some(TensorTypeProto { elem_type: 1, shape: Some(ShapeProto { dim: vec![dim(None), dim(Some(3)), dim(None), dim(None)] }) }) }),
    };
    let ints = |name: &str, v: &[i64]| AttributeProto { name: name.into(), ints: v.to_vec(), r#type: 7 };
    let conv = NodeProto {
        input: vec!["images".into(), "w".into()],
        output: vec!["y".into()],
        name: "conv".into(),
        op_type: "Conv".into(),
        attribute: vec![ints("kernel_shape", &[3, 3]), ints("strides", &[2, 2]), ints("pads", &[1; 4])],
    };
    let w = TensorProto { dims: vec![4, 3, 3, 3], data_type: 1, float_data: (0..108).map(|i| (i as f32 * 0.37).sin()).collect(), name: "w".into() };
    let g = GraphProto { node: vec![conv], initializer: vec![w], input: vec![input], output: vec![ValueInfo { name: "y".into(), r#type: None }] };
    ModelProto { ir_version: 8, graph: Some(g), opset_import: vec![OperatorSetId { domain: String::new(), version: 17 }] }.encode_to_vec()
}

fn run(args: &[&str]) -> (i32, String, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_onnx2tflite")).args(args).output().unwrap();
    (out.status.code().unwrap_or(-1), String::from_utf8_lossy(&out.stdout).into_owned(), String::from_utf8_lossy(&out.stderr).into_owned())
}

#[test]
fn converts_and_refuses_what_it_should() {
    let dir = std::env::temp_dir().join(format!("robocar_onnx2tflite_cli_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let onnx = dir.join("small.onnx");
    std::fs::write(&onnx, small_model()).unwrap();
    let (input, out) = (onnx.to_str().unwrap(), dir.join("small.tflite"));
    let output = out.to_str().unwrap();

    // The default size (the camera's 480x640), another multiple of 32, float32.
    for (args, shape) in [(vec![], "[1, 240, 320, 4]"), (vec!["--size", "64x96"], "[1, 32, 48, 4]"), (vec!["--size", "32x32", "--f32"], "[1, 16, 16, 4]")] {
        let _ = std::fs::remove_file(&out);
        let mut all = vec![input, output];
        all.extend(args.iter());
        let (code, stdout, stderr) = run(&all);
        assert_eq!(code, 0, "{args:?}: {stderr}");
        assert!(stdout.contains(&format!("output y {shape}")) && stdout.contains(if args.contains(&"--f32") { "float32" } else { "float16" }), "{stdout}");
        let file = std::fs::read(&out).unwrap();
        assert_eq!(&file[4..8], b"TFL3");
    }
    // An explicit output tensor.
    let (code, stdout, _) = run(&[input, output, "--output", "y"]);
    assert!(code == 0 && stdout.contains("(the graph cut at y)"), "{stdout}");

    // Refused, with exit code 2 and a reason: sizes that are not multiples of 32 (the
    // YOLO head's anchors need them), zero, not a size; bad arguments; files.
    for size in ["470x640", "480x630", "0x640", "480", "480x", "x640", "-32x64", "axb", "480X640"] {
        let (code, _, stderr) = run(&[input, output, "--size", size]);
        assert_eq!(code, 2, "--size {size}");
        assert!(stderr.contains("both multiples of 32"), "--size {size}: {stderr}");
    }
    for args in [vec![], vec![input], vec![input, output, "extra"], vec![input, output, "--fp8"], vec![input, output, "--size"], vec![input, output, "--output"]] {
        let (code, _, stderr) = run(&args);
        assert!(code == 2 && stderr.starts_with("usage: onnx2tflite"), "{args:?}: {code} {stderr}");
    }
    let (code, _, stderr) = run(&["/nonexistent/model.onnx", output]);
    assert!(code == 2 && stderr.contains("onnx2tflite: /nonexistent/model.onnx:"), "{stderr}");
    let (code, _, stderr) = run(&[input, "/nonexistent/dir/out.tflite"]);
    assert!(code == 2 && stderr.contains("/nonexistent/dir/out.tflite"), "{stderr}");
    let (code, _, stderr) = run(&[input, output, "--output", "nowhere"]);
    assert!(code == 2 && stderr.contains("has no tensor nowhere"), "{stderr}");
    std::fs::write(dir.join("bad.onnx"), b"not a model").unwrap();
    let (code, _, stderr) = run(&[dir.join("bad.onnx").to_str().unwrap(), output]);
    assert!(code == 2 && stderr.contains("onnx2tflite: "), "{stderr}");
    let _ = std::fs::remove_dir_all(&dir);
}

/// The real model through the build step, as scripts/build-apk.sh runs it.
#[test]
fn converts_the_real_model() {
    let Some(onnx) = std::env::var_os("ROBOCAR_TEST_ONNX") else {
        eprintln!("ROBOCAR_TEST_ONNX not set: skipping");
        return;
    };
    let out = std::env::temp_dir().join(format!("robocar_onnx2tflite_real_{}.tflite", std::process::id()));
    let (code, stdout, stderr) = run(&[onnx.to_str().unwrap(), out.to_str().unwrap()]);
    let size = std::fs::metadata(&out).map(|m| m.len()).unwrap_or(0);
    let _ = std::fs::remove_file(&out);
    assert_eq!(code, 0, "{stderr}");
    eprintln!("{stdout}");
    // The head, anchors first (6300 anchors at 480x640, 4 x 16 + 80 channels), cut from
    // the export's decoding; float16 weights: a few MB.
    assert!(stdout.contains("input images [1, 480, 640, 3] (NHWC)") && stdout.contains("[1, 6300, 144]") && stdout.contains("the graph cut at"), "{stdout}");
    assert!((2_000_000..12_000_000).contains(&size), "{size} bytes");
}
