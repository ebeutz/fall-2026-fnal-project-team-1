//! The conversion checked against tract on the host: small ONNX graphs built here, one per
//! kind of op the model uses, and the real model when ROBOCAR_TEST_ONNX names it. Each is
//! run by tract (the ONNX semantics) and by `interp` on the converted graph (TFLite's
//! semantics); the outputs must agree. With ROBOCAR_TFLITE_LIB set the real model also
//! runs through the TensorFlow Lite library.

use crate::onnx::{AttributeProto, DimProto, GraphProto, ModelProto, NodeProto, OperatorSetId, ShapeProto, TensorProto, TensorTypeProto, TypeProto, ValueInfo};
use crate::{convert, flatbuf, interp, nd, onnx};
use prost::Message;
use tract_onnx::prelude::*;

/// Deterministic pseudo-random values in [-1, 1).
fn noise(n: usize, seed: u64) -> Vec<f32> {
    let mut s = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
    (0..n)
        .map(|_| {
            s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((s >> 40) as f32 / (1u64 << 24) as f32) * 2.0 - 1.0
        })
        .collect()
}

fn value_info(name: &str, shape: &[usize]) -> ValueInfo {
    let dim = shape.iter().map(|&d| DimProto { dim_value: Some(d as i64), dim_param: None }).collect();
    ValueInfo { name: name.into(), r#type: Some(TypeProto { tensor_type: Some(TensorTypeProto { elem_type: 1, shape: Some(ShapeProto { dim }) }) }) }
}

fn floats(name: &str, shape: &[usize], v: Vec<f32>) -> TensorProto {
    TensorProto { name: name.into(), dims: shape.iter().map(|&d| d as i64).collect(), data_type: 1, float_data: v, ..Default::default() }
}

fn int64s(name: &str, v: &[i64]) -> TensorProto {
    TensorProto { name: name.into(), dims: vec![v.len() as i64], data_type: 7, int64_data: v.to_vec(), ..Default::default() }
}

fn ints_attr(name: &str, v: &[i64]) -> AttributeProto {
    AttributeProto { name: name.into(), ints: v.to_vec(), r#type: 7, ..Default::default() }
}

fn int_attr(name: &str, v: i64) -> AttributeProto {
    AttributeProto { name: name.into(), i: v, r#type: 2, ..Default::default() }
}

fn str_attr(name: &str, v: &str) -> AttributeProto {
    AttributeProto { name: name.into(), s: v.as_bytes().to_vec(), r#type: 3, ..Default::default() }
}

fn node(op: &str, inputs: &[&str], outputs: &[&str], attribute: Vec<AttributeProto>) -> NodeProto {
    NodeProto {
        op_type: op.into(),
        name: format!("{op}_{}", outputs[0]),
        input: inputs.iter().map(|s| s.to_string()).collect(),
        output: outputs.iter().map(|s| s.to_string()).collect(),
        attribute,
        ..Default::default()
    }
}

/// A one-input ONNX model (opset 17) of `nodes`.
fn model(nodes: Vec<NodeProto>, initializer: Vec<TensorProto>, input: (&str, &[usize]), outputs: &[&str]) -> Vec<u8> {
    let g = GraphProto {
        node: nodes,
        initializer,
        input: vec![value_info(input.0, input.1)],
        output: outputs.iter().map(|o| ValueInfo { name: o.to_string(), r#type: None }).collect(),
    };
    let m = ModelProto { ir_version: 8, graph: Some(g), opset_import: vec![OperatorSetId { domain: String::new(), version: 17 }] };
    m.encode_to_vec()
}

type Outs = Vec<(Vec<usize>, Vec<f32>)>;

fn tract_run(bytes: &[u8], shape: &[usize], x: &[f32]) -> Outs {
    tract_run_to(bytes, shape, x, None)
}

/// tract, up to the tensor `output` if given.
fn tract_run_to(bytes: &[u8], shape: &[usize], x: &[f32], output: Option<&str>) -> Outs {
    let mut m = tract_onnx::onnx().model_for_read(&mut &bytes[..]).unwrap();
    if let Some(o) = output {
        m = m.with_outputs_by_name([o]).unwrap();
    }
    let m = m.into_optimized().unwrap().into_runnable().unwrap();
    let out = m.run(tvec!(Tensor::from_shape(shape, x).unwrap().into())).unwrap();
    out.iter()
        .map(|t| {
            let t = t.cast_to::<f32>().unwrap();
            (t.shape().to_vec(), t.try_as_plain_ram().unwrap().as_slice::<f32>().unwrap().to_vec())
        })
        .collect()
}

/// Converted, written as a .tflite file, and run by the reference interpreter. The input
/// is NCHW as for tract.
fn ours(bytes: &[u8], shape: &[usize], x: &[f32]) -> Outs {
    ours_with(bytes, shape, x, false).0
}

/// The same, with float16 weights if `fp16`; also returns the output chosen (an
/// end-to-end detector's cut) and the TFLite graph.
fn ours_with(bytes: &[u8], shape: &[usize], x: &[f32], fp16: bool) -> (Outs, Option<String>, crate::ir::Graph) {
    let mut src = onnx::parse(bytes).unwrap();
    let cut = convert::select_output(&mut src, None).unwrap();
    let mut g = convert::convert(&src).unwrap();
    if fp16 {
        g.fp16_weights();
    }
    let _ = flatbuf::write(&g, "test");
    let input = if shape.len() == 4 { nd::transpose(x, shape, &[0, 2, 3, 1]).0 } else { x.to_vec() };
    let outs = interp::run(&g, &[input]);
    let outs = g.outputs.iter().zip(outs).map(|(&t, v)| (g.tensors[t].shape.clone(), v)).collect();
    (outs, cut, g)
}

fn max_err(a: &Outs, b: &Outs) -> f32 {
    assert_eq!(a.len(), b.len());
    let mut m = 0f32;
    for ((sa, va), (sb, vb)) in a.iter().zip(b) {
        assert_eq!(sa, sb, "output shapes differ");
        for (x, y) in va.iter().zip(vb) {
            m = m.max((x - y).abs());
        }
    }
    m
}

/// Runs both and checks they agree to `tol`.
fn check(bytes: Vec<u8>, shape: &[usize], tol: f32) {
    let x = noise(shape.iter().product(), 7);
    let (a, b) = (tract_run(&bytes, shape, &x), ours(&bytes, shape, &x));
    let e = max_err(&a, &b);
    assert!(e <= tol, "max abs error {e}");
}

/// Conv (+ bias) and SiLU as the model has them: `k`x`k`, `stride`, padding k/2, `group`.
fn conv_silu(c: usize, o: usize, k: usize, stride: usize, group: usize, bias: bool) -> Vec<u8> {
    let w = floats("w", &[o, c / group, k, k], noise(o * c / group * k * k, 1));
    let p = (k / 2) as i64;
    let attrs = vec![ints_attr("kernel_shape", &[k as i64; 2]), ints_attr("strides", &[stride as i64; 2]), ints_attr("pads", &[p; 4]), int_attr("group", group as i64), ints_attr("dilations", &[1, 1])];
    let mut inits = vec![w];
    let mut ins = vec!["x", "w"];
    if bias {
        inits.push(floats("b", &[o], noise(o, 2)));
        ins.push("b");
    }
    let nodes = vec![node("Conv", &ins, &["y"], attrs), node("Sigmoid", &["y"], &["s"], vec![]), node("Mul", &["y", "s"], &["z"], vec![])];
    model(nodes, inits, ("x", &[1, c, 10, 14]), &["z"])
}

#[test]
fn convolutions() {
    check(conv_silu(5, 7, 3, 1, 1, true), &[1, 5, 10, 14], 1e-5);
    // Stride 2: ONNX pads 1 before, TFLite's SAME would pad after (an explicit PAD).
    check(conv_silu(5, 7, 3, 2, 1, true), &[1, 5, 10, 14], 1e-5);
    check(conv_silu(5, 7, 1, 1, 1, false), &[1, 5, 10, 14], 1e-5);
    // Depthwise, also with a channel multiplier.
    check(conv_silu(6, 6, 3, 1, 6, true), &[1, 6, 10, 14], 1e-5);
    check(conv_silu(6, 12, 3, 2, 6, true), &[1, 6, 10, 14], 1e-5);
}

#[test]
fn pooling_resize_concat_split() {
    let pool = |i: &str, o: &str| node("MaxPool", &[i], &[o], vec![ints_attr("kernel_shape", &[5, 5]), ints_attr("strides", &[1, 1]), ints_attr("pads", &[2; 4])]);
    let nodes = vec![
        pool("x", "p1"),
        pool("p1", "p2"),
        node("Concat", &["x", "p1", "p2"], &["c"], vec![int_attr("axis", 1)]),
        node("Split", &["c", "sizes"], &["s1", "s2"], vec![int_attr("axis", 1)]),
        node("Resize", &["s2", "", "scales"], &["r"], vec![str_attr("mode", "nearest"), str_attr("coordinate_transformation_mode", "asymmetric"), str_attr("nearest_mode", "floor")]),
        node("Split", &["s1"], &["e1", "e2"], vec![int_attr("axis", 1)]),
        node("Add", &["e1", "bias"], &["a"], vec![]),
    ];
    let inits = vec![int64s("sizes", &[4, 8]), floats("scales", &[4], vec![1.0, 1.0, 2.0, 2.0]), floats("bias", &[1, 2, 1, 1], vec![0.5, -1.0])];
    check(model(nodes, inits, ("x", &[1, 4, 6, 10]), &["r", "a", "e2"]), &[1, 4, 6, 10], 1e-6);
}

/// The attention block of YOLO26 (model.10): Reshape, Split on axis 2, Transpose, MatMul,
/// Softmax, back to an image and added to a convolution of it.
#[test]
fn attention() {
    let (c, h, w) = (8, 3, 5);
    let nodes = vec![
        node("Reshape", &["x", "shape1"], &["r"], vec![]),
        node("Split", &["r", "qkv"], &["q", "k", "v"], vec![int_attr("axis", 2)]),
        node("Mul", &["q", "scale"], &["qs"], vec![]),
        node("Transpose", &["qs"], &["qt"], vec![ints_attr("perm", &[0, 1, 3, 2])]),
        node("MatMul", &["qt", "k"], &["att"], vec![]),
        node("Softmax", &["att"], &["sm"], vec![int_attr("axis", -1)]),
        node("Transpose", &["sm"], &["smt"], vec![ints_attr("perm", &[0, 1, 3, 2])]),
        node("MatMul", &["v", "smt"], &["o"], vec![]),
        node("Reshape", &["o", "shape2"], &["img"], vec![]),
        node("Reshape", &["v", "shape2v"], &["vimg"], vec![]),
        node("Conv", &["vimg", "pw", "pb"], &["pe"], vec![ints_attr("kernel_shape", &[3, 3]), ints_attr("pads", &[1; 4]), int_attr("group", 8)]),
        node("Add", &["img", "pe"], &["y"], vec![]),
    ];
    let inits = vec![
        int64s("shape1", &[1, 2, 8, (h * w) as i64]),
        int64s("qkv", &[2, 2, 4]),
        floats("scale", &[], vec![0.7]),
        int64s("shape2", &[1, 8, h as i64, w as i64]),
        int64s("shape2v", &[1, 8, h as i64, w as i64]),
        floats("pw", &[8, 1, 3, 3], noise(72, 3)),
        floats("pb", &[8], noise(8, 4)),
    ];
    // The block's input is an image computed by the model (NHWC inside), as in YOLO26.
    let pre = node("Conv", &["x0", "w0"], &["x"], vec![ints_attr("kernel_shape", &[1, 1])]);
    let mut all = vec![pre];
    all.extend(nodes);
    let mut init = vec![floats("w0", &[2 * c, c, 1, 1], noise(2 * c * c, 5))];
    init.extend(inits);
    check(model(all, init, ("x0", &[1, c, h, w]), &["y"]), &[1, c, h, w], 1e-5);
}

/// The detection head (model.23): images flattened, joined, sliced, boxes decoded with
/// constant anchors and strides.
#[test]
fn head() {
    let n = 6 * 10;
    let nodes = vec![
        node("Reshape", &["x", "s"], &["r"], vec![]),
        node("Concat", &["r", "r"], &["c"], vec![int_attr("axis", -1)]),
        node("Slice", &["c", "st0", "en0", "ax"], &["a"], vec![]),
        node("Slice", &["c", "st1", "en1", "ax"], &["b"], vec![]),
        node("Sub", &["anchors", "a"], &["lt"], vec![]),
        node("Add", &["anchors", "b"], &["rb"], vec![]),
        node("Add", &["lt", "rb"], &["sum"], vec![]),
        node("Div", &["sum", "two"], &["mid"], vec![]),
        node("Sub", &["rb", "lt"], &["wh"], vec![]),
        node("Concat", &["mid", "wh"], &["box"], vec![int_attr("axis", 1)]),
        node("Mul", &["box", "strides"], &["y"], vec![]),
        node("Sigmoid", &["c"], &["score"], vec![]),
    ];
    let inits = vec![
        int64s("s", &[1, 4, -1]),
        int64s("st0", &[0]),
        int64s("en0", &[2]),
        int64s("st1", &[2]),
        int64s("en1", &[4]),
        int64s("ax", &[1]),
        floats("anchors", &[1, 2, 2 * n], noise(4 * n, 9)),
        floats("two", &[], vec![2.0]),
        floats("strides", &[1, 2 * n], noise(2 * n, 10)),
    ];
    let pre = node("Conv", &["x0", "w0"], &["x"], vec![ints_attr("kernel_shape", &[1, 1])]);
    let mut all = vec![pre];
    all.extend(nodes);
    let mut init = vec![floats("w0", &[4, 3, 1, 1], noise(12, 11))];
    init.extend(inits);
    check(model(all, init, ("x0", &[1, 3, 6, 10]), &["y", "score"]), &[1, 3, 6, 10], 1e-5);
}

/// Shape arithmetic on constants disappears from the TFLite graph.
#[test]
fn folds_shape_chains() {
    let nodes = vec![
        node("Conv", &["x", "w"], &["y"], vec![ints_attr("kernel_shape", &[1, 1])]),
        node("Shape", &["y"], &["shape"], vec![]),
        node("Gather", &["shape", "i0"], &["n"], vec![int_attr("axis", 0)]),
        node("Unsqueeze", &["n", "ax0"], &["n1"], vec![]),
        node("Gather", &["shape", "i1"], &["c"], vec![int_attr("axis", 0)]),
        node("Unsqueeze", &["c", "ax0"], &["c1"], vec![]),
        node("Concat", &["n1", "c1", "m1"], &["target"], vec![int_attr("axis", 0)]),
        node("Reshape", &["y", "target"], &["z"], vec![]),
    ];
    let scalar = |name: &str, v: i64| TensorProto { name: name.into(), data_type: 7, int64_data: vec![v], ..Default::default() };
    let inits = vec![floats("w", &[4, 3, 1, 1], noise(12, 12)), scalar("i0", 0), scalar("i1", 1), int64s("ax0", &[0]), int64s("m1", &[-1])];
    let bytes = model(nodes, inits, ("x", &[1, 3, 4, 5]), &["z"]);
    let g = convert::convert(&onnx::parse(&bytes).unwrap()).unwrap();
    assert_eq!(g.nodes.len(), 3, "{:?}", g.nodes.iter().map(|n| &n.op).collect::<Vec<_>>());
    check(bytes, &[1, 3, 4, 5], 1e-6);
}

/// The tail of an end-to-end detector (Ultralytics' YOLO26 export) is cut off at the head's
/// [1, anchors, 4 + classes], which comes out of NHWC images without a single TRANSPOSE.
#[test]
fn cuts_an_end_to_end_tail() {
    let nodes = vec![
        node("Conv", &["x", "w"], &["y"], vec![ints_attr("kernel_shape", &[1, 1])]),
        node("Reshape", &["y", "s"], &["r"], vec![]),
        node("Transpose", &["r"], &["t"], vec![ints_attr("perm", &[0, 2, 1])]),
        node("Split", &["t", "parts"], &["box", "cls"], vec![int_attr("axis", -1)]),
        node("ReduceMax", &["cls"], &["m"], vec![ints_attr("axes", &[-1]), int_attr("keepdims", 0)]),
        node("TopK", &["m", "k"], &["v", "i"], vec![int_attr("axis", -1)]),
        node("Gather", &["box", "i"], &["sel"], vec![int_attr("axis", 1)]),
    ];
    let inits = vec![floats("w", &[6, 3, 1, 1], noise(18, 13)), int64s("s", &[1, 6, -1]), int64s("parts", &[4, 2]), int64s("k", &[5])];
    let bytes = model(nodes, inits, ("x", &[1, 3, 4, 5]), &["v", "sel"]);
    let x = noise(60, 14);
    let (out, cut, g) = ours_with(&bytes, &[1, 3, 4, 5], &x, false);
    assert_eq!(cut.as_deref(), Some("t"));
    assert!(!g.nodes.iter().any(|n| n.op == crate::ir::Op::Transpose), "{:?}", g.nodes.iter().map(|n| &n.op).collect::<Vec<_>>());
    let e = max_err(&tract_run_to(&bytes, &[1, 3, 4, 5], &x, Some("t")), &out);
    assert!(e < 1e-5, "max abs error {e}");
}

#[test]
fn float16_weights() {
    let bytes = conv_silu(5, 7, 3, 2, 1, true);
    let x = noise(5 * 10 * 14, 7);
    let (out, _, g) = ours_with(&bytes, &[1, 5, 10, 14], &x, true);
    assert!(g.nodes.iter().filter(|n| n.op == crate::ir::Op::Dequantize).count() == 2, "weights and bias");
    let e = max_err(&tract_run(&bytes, &[1, 5, 10, 14], &x), &out);
    assert!(e > 0.0 && e < 1e-2, "max abs error {e}");
}

/// The model's input shape, NCHW.
fn input_shape(bytes: &[u8]) -> Vec<usize> {
    onnx::parse(bytes).unwrap().inputs[0].1.clone()
}

/// A photo if ROBOCAR_TEST_PHOTO names one, else a smooth picture with edges (so that not
/// all scores are ~0), letterboxed into the model's input (gray 114 around it), NCHW 0..1.
fn picture(shape: &[usize]) -> Vec<f32> {
    let (h, w) = (shape[2] as u32, shape[3] as u32);
    let Some(path) = std::env::var_os("ROBOCAR_TEST_PHOTO") else {
        return (0..3 * h * w)
            .map(|i| {
                let (c, y, x) = (i / (h * w), (i / w) % h, i % w);
                let blob = if (x / 80 + y / 64 + c) % 3 == 0 { 0.8 } else { 0.2 };
                (blob + 0.1 * ((x as f32 * 0.05).sin() + (y as f32 * 0.07).cos())).clamp(0.0, 1.0)
            })
            .collect();
    };
    let img = image::open(path).unwrap().to_rgb8();
    let r = (w as f32 / img.width() as f32).min(h as f32 / img.height() as f32);
    let (nw, nh) = ((img.width() as f32 * r).round() as u32, (img.height() as f32 * r).round() as u32);
    let small = image::imageops::resize(&img, nw, nh, image::imageops::FilterType::Triangle);
    let (px, py) = ((w - nw) / 2, (h - nh) / 2);
    let mut x = vec![114.0 / 255.0; (3 * w * h) as usize];
    for (sx, sy, p) in small.enumerate_pixels() {
        for c in 0..3 {
            x[((c * h + sy + py) * w + sx + px) as usize] = p[c as usize] as f32 / 255.0;
        }
    }
    x
}

/// (box x1 y1 x2 y2, class, score) of the anchors of a [1, anchors, 4 + classes] head
/// output whose best score is at least 0.25, best first, as the end-to-end tail selects.
fn detections(o: &[f32], width: usize) -> Vec<([f32; 4], usize, f32)> {
    let mut d: Vec<([f32; 4], usize, f32)> = o
        .chunks_exact(width)
        .filter_map(|a| {
            let (cls, score) = a[4..].iter().copied().enumerate().fold((0, 0f32), |m, (c, s)| if s > m.1 { (c, s) } else { m });
            (score >= 0.25).then(|| ([a[0], a[1], a[2], a[3]], cls, score))
        })
        .collect();
    d.sort_by(|a, b| b.2.total_cmp(&a.2));
    d
}

/// Checks two detection lists agree: same classes and boxes (to `px` pixels), except for
/// detections whose score is so close to the threshold that a rounding difference can
/// put them on either side.
fn same_detections(a: &[([f32; 4], usize, f32)], b: &[([f32; 4], usize, f32)], px: f32) {
    let firm = |d: &&([f32; 4], usize, f32)| d.2 >= 0.27;
    let close = |p: &([f32; 4], usize, f32), q: &([f32; 4], usize, f32)| p.1 == q.1 && p.0.iter().zip(&q.0).all(|(u, v)| (u - v).abs() <= px);
    for p in a.iter().filter(firm) {
        assert!(b.iter().any(|q| close(p, q)), "{p:?} missing from {b:?}");
    }
    for q in b.iter().filter(firm) {
        assert!(a.iter().any(|p| close(p, q)), "{q:?} missing from {a:?}");
    }
}

fn show(name: &str, d: &[([f32; 4], usize, f32)]) {
    eprintln!("  {name}: {}", d.iter().map(|(b, c, s)| format!("{c}@{s:.3}[{:.0} {:.0} {:.0} {:.0}]", b[0], b[1], b[2], b[3])).collect::<Vec<_>>().join(" "));
}

/// The real model through the converter and the reference interpreter, float32 and
/// float16 weights, against tract up to the same tensor:
/// ROBOCAR_TEST_ONNX=<yolo26n.onnx> [ROBOCAR_TEST_PHOTO=<photo.jpg>] cargo test --release.
#[test]
fn yolo26n() {
    let Some(path) = std::env::var_os("ROBOCAR_TEST_ONNX") else {
        eprintln!("ROBOCAR_TEST_ONNX not set: skipping the real model");
        return;
    };
    let bytes = std::fs::read(path).unwrap();
    let shape = input_shape(&bytes);
    let x = picture(&shape);
    let (out32, cut, _) = ours_with(&bytes, &shape, &x, false);
    let reference = tract_run_to(&bytes, &shape, &x, cut.as_deref());
    let width = *reference[0].0.last().unwrap();
    let want = detections(&reference[0].1, width);
    show("tract", &want);
    for (fp16, out) in [(false, out32), (true, ours_with(&bytes, &shape, &x, true).0)] {
        let e = max_err(&reference, &out);
        let score_err = reference[0].1.chunks_exact(width).zip(out[0].1.chunks_exact(width)).flat_map(|(p, q)| p[4..].iter().zip(&q[4..])).fold(0f32, |m, (p, q)| m.max((p - q).abs()));
        let got = detections(&out[0].1, width);
        eprintln!("yolo26n, {} weights: interpreter vs tract max abs error {e} (boxes, pixels), {score_err} (scores); {} vs {} detections", if fp16 { "float16" } else { "float32" }, want.len(), got.len());
        show("interpreter", &got);
        assert!(e < if fp16 { 2.0 } else { 1e-2 }, "max abs error {e}");
        same_detections(&want, &got, if fp16 { 2.0 } else { 0.1 });
    }
}

/// The converted model run by the real TensorFlow Lite library (XNNPACK on the CPU), float32
/// and float16 weights, against tract, on a photo: ROBOCAR_TFLITE_LIB=<libtensorflowlite_c.so>
/// ROBOCAR_TEST_ONNX=<yolo26n.onnx> ROBOCAR_TEST_PHOTO=<photo.jpg> cargo test --release.
#[test]
fn yolo26n_with_tflite() {
    let (true, Some(onnx_path), Some(_)) = (std::env::var_os("ROBOCAR_TFLITE_LIB").is_some(), std::env::var_os("ROBOCAR_TEST_ONNX"), std::env::var_os("ROBOCAR_TEST_PHOTO")) else {
        eprintln!("ROBOCAR_TFLITE_LIB, ROBOCAR_TEST_ONNX or ROBOCAR_TEST_PHOTO not set: skipping");
        return;
    };
    let bytes = std::fs::read(&onnx_path).unwrap();
    let shape = input_shape(&bytes);
    let x = picture(&shape);
    let mut src = onnx::parse(&bytes).unwrap();
    let cut = convert::select_output(&mut src, None).unwrap();
    let reference = tract_run_to(&bytes, &shape, &x, cut.as_deref());
    let width = *reference[0].0.last().unwrap();
    let want = detections(&reference[0].1, width);
    show("tract", &want);
    for fp16 in [false, true] {
        let tfl = std::env::temp_dir().join(format!("robocar_tflite_test_{}_{fp16}.tflite", std::process::id()));
        let summary = crate::convert_file(onnx_path.as_ref(), &tfl, &crate::Options { fp16, output: None }).unwrap();
        eprintln!("{summary}; {} bytes", std::fs::metadata(&tfl).unwrap().len());
        let m = crate::Model::load(&tfl, crate::Accelerator::Cpu, 4).unwrap();
        if fp16 {
            // The model loaded through the whole fallback chain (here no NPU, no GPU delegate).
            let auto = crate::Model::load(&tfl, crate::Accelerator::Auto, 2).unwrap();
            eprintln!("TensorFlow Lite, Auto: {}", auto.device());
        }
        std::fs::remove_file(&tfl).unwrap();
        eprintln!("TensorFlow Lite: {}", m.device());
        assert_eq!(m.input_shape()[..], shape[..]);
        let t = std::time::Instant::now();
        let runs = 5;
        let mut ours = Vec::new();
        for _ in 0..runs {
            ours = m.run(&x).unwrap();
        }
        eprintln!("TensorFlow Lite run: {:.1} ms", t.elapsed().as_secs_f64() * 1000.0 / runs as f64);
        assert_eq!(ours.len(), 1);
        let e = max_err(&reference, &vec![(ours[0].shape.clone(), ours[0].data.clone())]);
        let got = detections(&ours[0].data, width);
        eprintln!("{} weights: max abs error {e}; tract {} detections, TensorFlow Lite {}", if fp16 { "float16" } else { "float32" }, want.len(), got.len());
        show("TensorFlow Lite", &got);
        assert!(e < if fp16 { 2.0 } else { 1e-2 }, "max abs error {e}");
        same_detections(&want, &got, if fp16 { 2.0 } else { 0.1 });
    }
}

#[test]
fn zz_dump() {
    let Some(p) = std::env::var_os("DUMP_ONNX") else { return };
    let g = onnx::parse(&std::fs::read(p).unwrap()).unwrap();
    eprintln!("opset {} inputs {:?} outputs {:?}", g.opset, g.inputs, g.outputs);
    for n in &g.nodes {
        let attrs: Vec<String> = n.attribute.iter().map(|a| format!("{}={:?}{}{}", a.name, a.ints, if a.i != 0 { format!(" i{}", a.i) } else { String::new() }, if a.f != 0.0 { format!(" f{}", a.f) } else { String::new() })).collect();
        let ins: Vec<String> = n.input.iter().map(|i| match g.consts.get(i) { Some(c) => format!("{i}{:?}", c.shape), None => i.clone() }).collect();
        eprintln!("{} {} {:?} -> {:?} {}", n.op_type, n.name, ins, n.output, attrs.join(" "));
    }
}
