//! The conversion checked against tract on the host: small ONNX graphs built here, one per
//! kind of op the detector uses, and the real model (LibreYOLO9t) when ROBOCAR_TEST_ONNX
//! names it. Each is run by tract (the ONNX semantics) and by `interp` on the converted
//! graph (TFLite's semantics); the outputs must agree. With ROBOCAR_TFLITE_LIB set the real
//! model also runs through the TensorFlow Lite library. (The detections the engines give
//! are compared in robocar_vision, which decodes them.)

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
    tract_at(bytes, shape, x, None)
}

/// Converted, written as a .tflite file, and run by the reference interpreter. The input
/// is NCHW as for tract.
fn ours(bytes: &[u8], shape: &[usize], x: &[f32]) -> Outs {
    ours_with(bytes, shape, x, false).0
}

/// The same, at `shape` (the model's input may leave it open), with float16 weights if
/// `fp16`; the outputs put back in ONNX's order. Also returns the output chosen (a
/// detector's cut) and the TFLite graph.
fn ours_with(bytes: &[u8], shape: &[usize], x: &[f32], fp16: bool) -> (Outs, Option<String>, crate::ir::Graph) {
    let mut src = onnx::parse(bytes).unwrap();
    if shape.len() == 4 {
        convert::set_input_size(&mut src, Some([shape[2], shape[3]])).unwrap();
    }
    let cut = convert::select_output(&mut src, None).unwrap();
    let (mut g, layouts) = convert::convert(&src).unwrap();
    if fp16 {
        g.fp16_weights();
    }
    let _ = flatbuf::write(&g, "test");
    let input = if shape.len() == 4 { nd::transpose(x, shape, &[0, 2, 3, 1]).0 } else { x.to_vec() };
    let outs = interp::run(&g, &[input]);
    let outs = g.outputs.iter().zip(outs).zip(&layouts).map(|((&t, v), l)| onnx_order(&g.tensors[t].shape, v, l)).collect();
    (outs, cut, g)
}

/// An output as the TFLite graph stores it (stored axis i is ONNX axis `layout[i]`), put
/// back in ONNX's order.
fn onnx_order(stored: &[usize], v: Vec<f32>, layout: &[usize]) -> (Vec<usize>, Vec<f32>) {
    let perm: Vec<usize> = (0..layout.len()).map(|a| layout.iter().position(|&l| l == a).unwrap()).collect();
    let (v, shape) = nd::transpose(&v, stored, &perm);
    (shape, v)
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

/// An attention block: Reshape, Split on axis 2, Transpose, MatMul, Softmax, back to an
/// image and added to a convolution of it.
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
    // The block's input is an image computed by the model (NHWC inside).
    let pre = node("Conv", &["x0", "w0"], &["x"], vec![ints_attr("kernel_shape", &[1, 1])]);
    let mut all = vec![pre];
    all.extend(nodes);
    let mut init = vec![floats("w0", &[2 * c, c, 1, 1], noise(2 * c * c, 5))];
    init.extend(inits);
    check(model(all, init, ("x0", &[1, c, h, w]), &["y"]), &[1, c, h, w], 1e-5);
}

/// A detection head: images flattened, joined, sliced, boxes decoded with constant anchors
/// and strides.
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
    let (g, _) = convert::convert(&onnx::parse(&bytes).unwrap()).unwrap();
    assert_eq!(g.nodes.len(), 2, "{:?}", g.nodes.iter().map(|n| &n.op).collect::<Vec<_>>());
    check(bytes, &[1, 3, 4, 5], 1e-6);
}

/// The selection tail of an end-to-end detector is cut off at the head's [1, anchors, 4 +
/// classes], which comes out of NHWC images without a single TRANSPOSE.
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
    let e = max_err(&tract_at(&bytes, &[1, 3, 4, 5], &x, Some("t")), &out);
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

/// LibreYOLO9t's ops that the other tests do not have: AveragePool 2x2 stride 1 (before
/// each stride-2 convolution), and a grouped (not depthwise) convolution.
#[test]
fn average_pool_and_grouped_convolution() {
    let nodes = vec![
        node("AveragePool", &["x"], &["p"], vec![ints_attr("kernel_shape", &[2, 2]), ints_attr("strides", &[1, 1]), ints_attr("pads", &[0; 4]), int_attr("count_include_pad", 1)]),
        node("Conv", &["p", "w"], &["y"], vec![ints_attr("kernel_shape", &[3, 3]), ints_attr("strides", &[2, 2]), ints_attr("pads", &[1; 4])]),
        node("Conv", &["y", "gw", "gb"], &["z"], vec![ints_attr("kernel_shape", &[3, 3]), ints_attr("pads", &[1; 4]), int_attr("group", 4)]),
    ];
    let inits = vec![floats("w", &[8, 4, 3, 3], noise(288, 20)), floats("gw", &[12, 2, 3, 3], noise(216, 21)), floats("gb", &[12], noise(12, 22))];
    check(model(nodes, inits, ("x", &[1, 4, 10, 12]), &["z"]), &[1, 4, 10, 12], 1e-5);
}

/// A DFL box decoder after the head (as LibreYOLO9t's export has it, with anchors made for
/// the export's size) is cut off at the head's raw [1, 4 * bins + classes, anchors], which
/// comes out anchors first and without a TRANSPOSE; the input size can then change.
#[test]
fn cuts_a_dfl_tail_and_runs_at_another_size() {
    let (bins, classes) = (4, 3);
    let ch = 4 * bins + classes;
    let nodes = vec![
        node("Conv", &["x", "w"], &["y"], vec![ints_attr("kernel_shape", &[1, 1])]),
        node("Reshape", &["y", "s"], &["head"], vec![]),
        node("Split", &["head", "parts"], &["box", "cls"], vec![int_attr("axis", 1)]),
        node("Reshape", &["box", "s4"], &["bins"], vec![]),
        node("Softmax", &["bins"], &["p"], vec![int_attr("axis", 2)]),
        node("Mul", &["p", "arange"], &["pw"], vec![]),
        node("ReduceSum", &["pw", "ax2"], &["dist"], vec![int_attr("keepdims", 0)]),
        node("Mul", &["dist", "anchors"], &["boxes"], vec![]),
        node("Sigmoid", &["cls"], &["scores"], vec![]),
        node("Concat", &["boxes", "scores"], &["output"], vec![int_attr("axis", 1)]),
    ];
    let inits = vec![
        floats("w", &[ch, 3, 1, 1], noise(ch * 3, 23)),
        int64s("s", &[1, ch as i64, -1]),
        int64s("parts", &[4 * bins as i64, classes as i64]),
        int64s("s4", &[1, 4, bins as i64, -1]),
        floats("arange", &[1, 1, bins, 1], (0..bins).map(|i| i as f32).collect()),
        int64s("ax2", &[2]),
        floats("anchors", &[1, 4, 20], noise(80, 24)),
    ];
    // Exported for 4x5 (20 anchors), with a dynamic batch.
    let mut bytes = model(nodes, inits, ("x", &[1, 3, 4, 5]), &["output"]);
    let mut m = ModelProto::decode(&bytes[..]).unwrap();
    m.graph.as_mut().unwrap().input[0].r#type.as_mut().unwrap().tensor_type.as_mut().unwrap().shape.as_mut().unwrap().dim[0] = DimProto { dim_value: None, dim_param: Some("batch".into()) };
    bytes = m.encode_to_vec();
    assert_eq!(crate::network_output(&bytes).unwrap().as_deref(), Some("head"));
    // Run at 8x6: 48 anchors.
    let x = noise(3 * 8 * 6, 25);
    let (out, cut, g) = ours_with(&bytes, &[1, 3, 8, 6], &x, false);
    assert_eq!(cut.as_deref(), Some("head"));
    assert_eq!(g.tensors[g.outputs[0]].shape, [1, 48, ch], "anchors first");
    assert!(!g.nodes.iter().any(|n| n.op == crate::ir::Op::Transpose), "{:?}", g.nodes.iter().map(|n| &n.op).collect::<Vec<_>>());
    let want = tract_at(&bytes, &[1, 3, 8, 6], &x, Some("head"));
    let e = max_err(&want, &out);
    assert!(e < 1e-5, "max abs error {e}");
}

/// tract at the input shape `shape` (the model's may differ), up to `output` if given.
fn tract_at(bytes: &[u8], shape: &[usize], x: &[f32], output: Option<&str>) -> Outs {
    let mut m = tract_onnx::onnx().model_for_read(&mut &bytes[..]).unwrap();
    if let Some(o) = output {
        // What comes after the output goes, so that it is not analysed at this size.
        m = m.with_outputs_by_name([o]).unwrap().into_compact().unwrap();
    }
    // The export's shapes of its values are for its own size: forgotten, worked out again.
    for id in 0..m.nodes().len() {
        for o in 0..m.node(id).outputs.len() {
            m.set_outlet_fact(OutletId::new(id, o), InferenceFact::default()).unwrap();
        }
    }
    m.set_input_fact(0, f32::fact(shape).into()).unwrap();
    let m = m.into_optimized().unwrap().into_runnable().unwrap();
    let out = m.run(tvec!(Tensor::from_shape(shape, x).unwrap().into())).unwrap();
    out.iter()
        .map(|t| {
            let t = t.cast_to::<f32>().unwrap();
            (t.shape().to_vec(), t.try_as_plain_ram().unwrap().as_slice::<f32>().unwrap().to_vec())
        })
        .collect()
}

/// The input sizes of a real model's runs: ROBOCAR_TEST_SIZE=HxW[,HxW...], else the
/// camera's 480x640.
fn sizes() -> Vec<[usize; 2]> {
    let parse = |s: &str| s.split_once('x').map(|(h, w)| [h.trim().parse().unwrap(), w.trim().parse().unwrap()]);
    match std::env::var("ROBOCAR_TEST_SIZE") {
        Ok(v) => v.split(',').filter_map(parse).collect(),
        Err(_) => vec![[480, 640]],
    }
}

/// A photo if ROBOCAR_TEST_PHOTO names one (the first, if it is a comma-separated list as
/// robocar_vision's test takes), else a smooth picture with edges, letterboxed into the
/// model's input (gray 114 around it), NCHW 0..1.
fn picture(shape: &[usize]) -> Vec<f32> {
    let (h, w) = (shape[2] as u32, shape[3] as u32);
    let Some(path) = std::env::var("ROBOCAR_TEST_PHOTO").ok().and_then(|p| p.split(',').next().map(String::from)) else {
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
    let (nw, nh) = ((img.width() as f32 * r) as u32, (img.height() as f32 * r) as u32);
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

/// The largest differences of two [1, 4 * 16 + classes, anchors] heads, as they matter:
/// in the class scores (after the sigmoid; logits far below zero may differ more, and mean
/// nothing), and in the box sides (each side's expected bin of its 16, in grid cells) of
/// the anchors that see something (a score of 0.1 or more in `a`): an anchor on the
/// background has flat bins, whose expectation any rounding moves.
fn head_errors(a: &Outs, b: &Outs) -> (f32, f32) {
    let (shape, va) = &a[0];
    assert_eq!(shape, &b[0].0, "output shapes differ");
    let vb = &b[0].1;
    let (c, n) = (shape[1], shape[2]);
    let side = |v: &[f32], i: usize, k: usize| {
        let l: Vec<f32> = (0..16).map(|j| v[(k * 16 + j) * n + i]).collect();
        let m = l.iter().fold(f32::MIN, |m, &x| m.max(x));
        let e: Vec<f32> = l.iter().map(|x| (x - m).exp()).collect();
        e.iter().enumerate().map(|(j, p)| j as f32 * p).sum::<f32>() / e.iter().sum::<f32>()
    };
    let sigmoid = |x: f32| 1.0 / (1.0 + (-x).exp());
    let (mut boxes, mut scores) = (0f32, 0f32);
    for i in 0..n {
        let mut best = 0f32;
        for ch in 64..c {
            best = best.max(sigmoid(va[ch * n + i]));
            scores = scores.max((sigmoid(va[ch * n + i]) - sigmoid(vb[ch * n + i])).abs());
        }
        if best >= 0.1 {
            for k in 0..4 {
                boxes = boxes.max((side(va, i, k) - side(vb, i, k)).abs());
            }
        }
    }
    (boxes, scores)
}

/// The real model at its input sizes (see `sizes`), converted and run by the reference
/// interpreter with float32 and float16 weights, against tract up to the same tensor:
/// ROBOCAR_TEST_ONNX=<LibreYOLO9t.onnx> [ROBOCAR_TEST_PHOTO=<photo.jpg>]
/// [ROBOCAR_TEST_SIZE=480x640,640x640] cargo test --release.
#[test]
fn real_model() {
    let Some(path) = std::env::var_os("ROBOCAR_TEST_ONNX") else {
        eprintln!("ROBOCAR_TEST_ONNX not set: skipping the real model");
        return;
    };
    let bytes = std::fs::read(path).unwrap();
    for [h, w] in sizes() {
        let shape = [1, 3, h, w];
        let x = picture(&shape);
        let (out32, cut, _) = ours_with(&bytes, &shape, &x, false);
        let reference = tract_at(&bytes, &shape, &x, cut.as_deref());
        for (fp16, out) in [(false, out32), (true, ours_with(&bytes, &shape, &x, true).0)] {
            let (eb, ec) = head_errors(&reference, &out);
            eprintln!("{h}x{w}, {} weights: interpreter vs tract, max abs error {eb} (box sides, grid cells), {ec} (class scores)", if fp16 { "float16" } else { "float32" });
            let (tb, ts) = if fp16 { (0.25, 0.03) } else { (1e-3, 1e-3) };
            assert!(eb < tb && ec < ts, "max abs error {eb}, {ec}");
        }
    }
}

/// The converted model run by the real TensorFlow Lite library (XNNPACK on the CPU), with
/// float32 and float16 weights, against tract: ROBOCAR_TFLITE_LIB=<libtensorflowlite_c.so>
/// ROBOCAR_TEST_ONNX=<LibreYOLO9t.onnx> [ROBOCAR_TEST_PHOTO=<photo.jpg>]
/// [ROBOCAR_TEST_SIZE=480x640,640x640] cargo test --release.
#[test]
fn real_model_with_tflite() {
    let (true, Some(onnx_path)) = (std::env::var_os("ROBOCAR_TFLITE_LIB").is_some(), std::env::var_os("ROBOCAR_TEST_ONNX")) else {
        eprintln!("ROBOCAR_TFLITE_LIB or ROBOCAR_TEST_ONNX not set: skipping");
        return;
    };
    let bytes = std::fs::read(&onnx_path).unwrap();
    for [h, w] in sizes() {
        let shape = [1, 3, h, w];
        let x = picture(&shape);
        let mut src = onnx::parse(&bytes).unwrap();
        convert::set_input_size(&mut src, Some([h, w])).unwrap();
        let cut = convert::select_output(&mut src, None).unwrap();
        let (_, layouts) = convert::convert(&src).unwrap();
        let reference = tract_at(&bytes, &shape, &x, cut.as_deref());
        for fp16 in [false, true] {
            let tfl = std::env::temp_dir().join(format!("robocar_tflite_test_{}_{fp16}.tflite", std::process::id()));
            let summary = crate::convert_file(onnx_path.as_ref(), &tfl, &crate::Options { fp16, output: None, size: Some([h, w]) }).unwrap();
            eprintln!("{summary}; {} bytes", std::fs::metadata(&tfl).unwrap().len());
            let m = crate::Model::load(&tfl, crate::Accelerator::Cpu, 4).unwrap();
            if fp16 {
                // The model loaded through the whole fallback chain (here no NPU, no GPU delegate).
                let auto = crate::Model::load(&tfl, crate::Accelerator::Auto, 2).unwrap();
                eprintln!("TensorFlow Lite, Auto: {}", auto.device());
            }
            std::fs::remove_file(&tfl).unwrap();
            eprintln!("TensorFlow Lite: {}", m.device());
            assert_eq!(m.input_shape(), shape);
            let t = std::time::Instant::now();
            let runs = 10;
            let mut ours = Vec::new();
            for _ in 0..runs {
                ours = m.run(&x).unwrap();
            }
            eprintln!("TensorFlow Lite run: {:.1} ms", t.elapsed().as_secs_f64() * 1000.0 / runs as f64);
            let o = ours.remove(0);
            let out = vec![onnx_order(&o.shape, o.data, &layouts[0])];
            let (eb, ec) = head_errors(&reference, &out);
            eprintln!("{h}x{w}, {} weights: TensorFlow Lite vs tract, max abs error {eb} (box sides, grid cells), {ec} (class scores)", if fp16 { "float16" } else { "float32" });
            let (tb, ts) = if fp16 { (0.25, 0.03) } else { (1e-3, 1e-3) };
            assert!(eb < tb && ec < ts, "max abs error {eb}, {ec}");
        }
    }
}

// ---------------------------------------------------------------------------------------
// Every situation the converter can meet: the attribute variants of each op LibreYOLO9t
// and other plausible exports use, against tract; what it refuses, with a clear error;
// damaged files; float16; the graph cut; and the files it writes, read back (and, with
// ROBOCAR_TFLITE_LIB, run by TensorFlow Lite itself).
// ---------------------------------------------------------------------------------------

/// `model` with another opset.
fn model_opset(nodes: Vec<NodeProto>, initializer: Vec<TensorProto>, input: (&str, &[usize]), outputs: &[&str], opset: i64) -> Vec<u8> {
    let mut m = ModelProto::decode(&model(nodes, initializer, input, outputs)[..]).unwrap();
    m.opset_import[0].version = opset;
    m.encode_to_vec()
}

/// A Conv with the given attributes (kernel `kh` x `kw`, `c` -> `o` channels, `group`)
/// on a `h` x `w` image, then SiLU.
fn conv_model(c: usize, o: usize, [kh, kw]: [usize; 2], group: usize, bias: bool, attrs: Vec<AttributeProto>, [h, w]: [usize; 2]) -> Vec<u8> {
    let wt = floats("w", &[o, c / group, kh, kw], noise(o * c / group * kh * kw, 31));
    let mut attrs = attrs;
    attrs.push(ints_attr("kernel_shape", &[kh as i64, kw as i64]));
    attrs.push(int_attr("group", group as i64));
    let (mut inits, mut ins) = (vec![wt], vec!["x", "w"]);
    if bias {
        inits.push(floats("b", &[o], noise(o, 32)));
        ins.push("b");
    }
    let nodes = vec![node("Conv", &ins, &["y"], attrs), node("Sigmoid", &["y"], &["s"], vec![]), node("Mul", &["y", "s"], &["z"], vec![])];
    model(nodes, inits, ("x", &[1, c, h, w]), &["z"])
}

/// The conversion error of `bytes` (at the model's own size).
fn convert_error(bytes: &[u8]) -> String {
    match crate::convert(bytes, &crate::Options { fp16: false, ..Default::default() }) {
        Ok(_) => panic!("converted, but should not have"),
        Err(e) => e,
    }
}

#[test]
fn convolution_padding_stride_and_kernel_variants() {
    let pads = |p: [i64; 4]| ints_attr("pads", &p);
    let strides = |s: [i64; 2]| ints_attr("strides", &s);
    let auto = |a: &str| str_attr("auto_pad", a);
    // (kernel, attributes, why)
    let cases: Vec<([usize; 2], Vec<AttributeProto>, &str)> = vec![
        ([3, 3], vec![pads([1; 4])], "3x3 stride 1, SAME"),
        ([3, 3], vec![pads([1; 4]), strides([2, 2])], "stride 2 with ONNX's symmetric pads: an explicit PAD"),
        ([3, 3], vec![pads([0, 0, 1, 1]), strides([2, 2])], "pads after only: TFLite's SAME (on even sizes)"),
        ([3, 3], vec![pads([2, 0, 0, 1])], "asymmetric explicit pads"),
        ([1, 3], vec![pads([0, 1, 0, 1]), strides([1, 2])], "1x3, strides 1x2"),
        ([3, 1], vec![pads([1, 0, 1, 0]), strides([2, 1])], "3x1, strides 2x1"),
        ([5, 5], vec![pads([2; 4]), strides([2, 2])], "5x5 stride 2"),
        ([3, 3], vec![auto("SAME_UPPER")], "auto_pad SAME_UPPER"),
        ([3, 3], vec![auto("SAME_UPPER"), strides([2, 2])], "auto_pad SAME_UPPER, stride 2"),
        ([3, 3], vec![auto("SAME_LOWER"), strides([2, 2])], "auto_pad SAME_LOWER, stride 2"),
        ([3, 3], vec![auto("VALID"), strides([2, 2])], "auto_pad VALID"),
        ([1, 1], vec![strides([2, 2])], "strided 1x1, no pads attribute"),
        ([2, 2], vec![strides([2, 2])], "2x2 stride 2 (a patchify stem)"),
        ([3, 3], vec![], "no pads: VALID"),
    ];
    for (k, attrs, why) in cases {
        for hw in [[10, 14], [9, 13], [7, 7]] {
            for bias in [true, false] {
                let bytes = conv_model(4, 6, k, 1, bias, attrs.clone(), hw);
                let x = noise(4 * hw[0] * hw[1], 33);
                let e = max_err(&tract_run(&bytes, &[1, 4, hw[0], hw[1]], &x), &ours(&bytes, &[1, 4, hw[0], hw[1]], &x));
                assert!(e <= 1e-5, "{why}, {hw:?}, bias {bias}: max abs error {e}");
            }
        }
    }
    // Groups: dense (1), grouped (2, 4: made dense), depthwise (8), depthwise with a
    // multiplier (8 -> 16), each strided and padded.
    for (o, group) in [(8, 1), (8, 2), (12, 4), (8, 8), (16, 8)] {
        let bytes = conv_model(8, o, [3, 3], group, true, vec![pads([1; 4]), strides([2, 2])], [9, 12]);
        check(bytes, &[1, 8, 9, 12], 1e-5);
    }
}

#[test]
fn pooling_variants() {
    let pool = |op: &str, k: [i64; 2], attrs: Vec<AttributeProto>| {
        let mut a = vec![ints_attr("kernel_shape", &k)];
        a.extend(attrs);
        model(vec![node(op, &["x"], &["y"], a)], vec![], ("x", &[1, 3, 9, 12]), &["y"])
    };
    let cases = vec![
        ("MaxPool", [5, 5], vec![ints_attr("pads", &[2; 4]), ints_attr("strides", &[1, 1]), ints_attr("dilations", &[1, 1])], "SPP's 5x5"),
        ("MaxPool", [3, 3], vec![ints_attr("strides", &[2, 2])], "3x3 stride 2 VALID"),
        ("MaxPool", [2, 2], vec![ints_attr("strides", &[2, 2])], "2x2 stride 2 on odd sizes"),
        ("MaxPool", [3, 3], vec![str_attr("auto_pad", "SAME_UPPER"), ints_attr("strides", &[2, 2])], "SAME_UPPER stride 2"),
        ("MaxPool", [1, 3], vec![ints_attr("pads", &[0, 1, 0, 1])], "1x3 SAME"),
        ("AveragePool", [2, 2], vec![ints_attr("strides", &[1, 1])], "2x2 stride 1 (LibreYOLO9t)"),
        ("AveragePool", [3, 3], vec![ints_attr("strides", &[2, 2]), int_attr("ceil_mode", 0)], "3x3 stride 2 VALID"),
        ("AveragePool", [3, 3], vec![str_attr("auto_pad", "SAME_UPPER"), int_attr("count_include_pad", 0)], "SAME without the padding in the mean"),
        ("AveragePool", [3, 3], vec![ints_attr("pads", &[1; 4]), int_attr("count_include_pad", 0)], "explicit SAME pads, not counted"),
    ];
    for (op, k, attrs, why) in cases {
        let bytes = pool(op, k, attrs);
        let x = noise(3 * 9 * 12, 34);
        let e = max_err(&tract_run(&bytes, &[1, 3, 9, 12], &x), &ours(&bytes, &[1, 3, 9, 12], &x));
        assert!(e <= 1e-6, "{op} {why}: max abs error {e}");
    }
}

/// What the converter cannot translate exactly is refused, naming the node and why.
#[test]
fn unsupported_variants_are_clear_errors() {
    let pool = |op: &str, attrs: Vec<AttributeProto>| model(vec![node(op, &["x"], &["y"], attrs)], vec![], ("x", &[1, 3, 8, 8]), &["y"]);
    let k3 = || ints_attr("kernel_shape", &[3, 3]);
    let resize = |attrs: Vec<AttributeProto>| {
        model(vec![node("Resize", &["x", "", "scales"], &["y"], attrs)], vec![floats("scales", &[4], vec![1.0, 1.0, 2.0, 2.0])], ("x", &[1, 3, 4, 4]), &["y"])
    };
    let nearest = |coord: &str, mode: &str| vec![str_attr("mode", "nearest"), str_attr("coordinate_transformation_mode", coord), str_attr("nearest_mode", mode)];
    let slice = |starts: i64, ends: i64, steps: i64| {
        model(
            vec![node("Slice", &["x", "st", "en", "ax", "sp"], &["y"], vec![])],
            vec![int64s("st", &[starts]), int64s("en", &[ends]), int64s("ax", &[1]), int64s("sp", &[steps])],
            ("x", &[1, 3, 8, 8]),
            &["y"],
        )
    };
    let cases: Vec<(Vec<u8>, &str)> = vec![
        (conv_model(4, 4, [3, 3], 1, true, vec![ints_attr("dilations", &[2, 2])], [8, 8]), "dilated kernels are not supported"),
        (conv_model(4, 4, [3, 3], 1, true, vec![str_attr("auto_pad", "SAME_SIDEWAYS")], [8, 8]), "auto_pad SAME_SIDEWAYS is not supported"),
        (conv_model(4, 4, [3, 3], 1, true, vec![ints_attr("pads", &[1, 1])], [8, 8]), "are not 2-D"),
        (conv_model(4, 4, [3, 3], 1, true, vec![ints_attr("pads", &[-1, 0, 0, 0])], [8, 8]), "negative pads"),
        (conv_model(4, 4, [9, 9], 1, true, vec![], [8, 8]), "kernel larger than the padded input"),
        (conv_model(4, 4, [3, 3], 1, true, vec![ints_attr("strides", &[2])], [8, 8]), "strides [2] are not 2-D"),
        (pool("MaxPool", vec![k3(), int_attr("ceil_mode", 1), ints_attr("strides", &[2, 2])]), "ceil_mode is not supported"),
        (pool("MaxPool", vec![k3(), ints_attr("pads", &[1; 4]), ints_attr("strides", &[2, 2])]), "neither SAME nor VALID"),
        (pool("MaxPool", vec![k3(), str_attr("auto_pad", "SAME_LOWER"), ints_attr("strides", &[2, 2])]), "neither SAME nor VALID"),
        (pool("MaxPool", vec![k3(), int_attr("storage_order", 1)]), "indices are not supported"),
        (pool("MaxPool", vec![ints_attr("kernel_shape", &[3])]), "is not 2-D"),
        (pool("MaxPool", vec![]), "no kernel_shape"),
        (pool("AveragePool", vec![k3(), ints_attr("pads", &[1; 4]), int_attr("count_include_pad", 1)]), "count_include_pad"),
        (resize(vec![str_attr("mode", "linear")]), "Resize linear"),
        (resize(nearest("half_pixel", "floor")), "only nearest/asymmetric/floor"),
        (resize(nearest("asymmetric", "round_prefer_floor")), "only nearest/asymmetric/floor"),
        (model(vec![node("Resize", &["x", "", "scales"], &["y"], nearest("asymmetric", "floor"))], vec![floats("scales", &[4], vec![1.0, 1.0, 1.5, 1.5])], ("x", &[1, 3, 3, 3]), &["y"]), "not whole output sizes"),
        (model(vec![node("Resize", &["x", "", "scales"], &["y"], nearest("asymmetric", "floor"))], vec![floats("scales", &[4], vec![1.0, 2.0, 1.0, 1.0])], ("x", &[1, 3, 4, 4]), &["y"]), "only H and W can be resized"),
        (model(vec![node("Resize", &["x"], &["y"], nearest("asymmetric", "floor"))], vec![], ("x", &[1, 3, 4, 4]), &["y"]), "without scales or sizes"),
        (slice(0, 3, -1), "only positive Slice steps"),
        (slice(5, 2, 1), "empty Slice"),
        (model(vec![node("LeakyRelu", &["x"], &["y"], vec![])], vec![], ("x", &[1, 3, 8, 8]), &["y"]), "the ONNX op LeakyRelu is not supported"),
        (model(vec![node("Softmax", &["x"], &["y"], vec![int_attr("axis", 2)])], vec![], ("x", &[1, 3, 8, 8]), &["y"]), "Softmax over axis 2"),
        (model_opset(vec![node("Softmax", &["x"], &["y"], vec![int_attr("axis", 1)])], vec![], ("x", &[1, 3, 8, 8]), &["y"], 11), "opset < 13"),
        (model(vec![node("Concat", &["x", "x"], &["y"], vec![int_attr("axis", 4)])], vec![], ("x", &[1, 3, 8, 8]), &["y"]), "axis 4 out of range"),
        (model(vec![node("Split", &["x"], &["a", "b"], vec![int_attr("axis", 1)])], vec![], ("x", &[1, 3, 8, 8]), &["a", "b"]), "3 does not split into 2"),
        (model(vec![node("MatMul", &["x", "x"], &["y"], vec![])], vec![], ("x", &[1, 3, 8, 7]), &["y"]), "MatMul of"),
        (model(vec![node("Identity", &["x"], &["y"], vec![])], vec![], ("x", &[1, 3, 8, 8]), &["y"]), "is an input or another output"),
        (model(vec![node("Conv", &["x", "x"], &["y"], vec![])], vec![], ("x", &[1, 3, 8, 8]), &["y"]), "x must be a constant"),
        (model(vec![node("Conv", &["x", "w"], &["y"], vec![])], vec![floats("w", &[4, 3, 3], vec![0.0; 36])], ("x", &[1, 3, 8, 8]), &["y"]), "are not 2-D convolution weights"),
        (model(vec![node("Conv", &["x", "w"], &["y"], vec![int_attr("group", 2)])], vec![floats("w", &[4, 2, 1, 1], vec![0.0; 8])], ("x", &[1, 3, 8, 8]), &["y"]), "group 2 with 3 input channels"),
    ];
    for (bytes, want) in cases {
        let e = convert_error(&bytes);
        assert!(e.contains(want), "{e:?} does not say {want:?}");
        // The node is named: "<name> (<op>): ...".
        assert!(e.contains(" (") || e.starts_with("output"), "{e:?} does not name the node");
    }
}

/// Broadcast operands of every shape against an image the graph stores as NHWC, either
/// way round, and constants of higher rank than the image.
#[test]
fn broadcasting_shapes() {
    let (c, h, w) = (4, 5, 6);
    let shapes: Vec<Vec<usize>> = vec![vec![], vec![1], vec![w], vec![h, 1], vec![h, w], vec![c, 1, 1], vec![1, c, 1, 1], vec![1, 1, h, w], vec![1, c, h, w], vec![c, h, 1], vec![1, 1, 1, c, 1, 1]];
    for shape in &shapes {
        for op in ["Add", "Sub", "Mul", "Div"] {
            for const_first in [false, true] {
                let n: usize = shape.iter().product();
                // Away from zero, for Div.
                let v: Vec<f32> = noise(n, 35).iter().map(|x| if *x >= 0.0 { x + 0.5 } else { x - 0.5 }).collect();
                let k = floats("k", shape, v);
                let ins = if const_first { ["k", "y"] } else { ["y", "k"] };
                let nodes = vec![node("Conv", &["x", "w"], &["y"], vec![ints_attr("kernel_shape", &[1, 1])]), node(op, &ins, &["z"], vec![])];
                let bytes = model(nodes, vec![floats("w", &[c, 3, 1, 1], noise(3 * c, 36)), k], ("x", &[1, 3, h, w]), &["z"]);
                let x = noise(3 * h * w, 37);
                let (a, b) = (tract_run(&bytes, &[1, 3, h, w], &x), ours(&bytes, &[1, 3, h, w], &x));
                assert_eq!(a[0].0, b[0].0, "{op} with a constant {shape:?}: shapes");
                // Relative: a constant divided by a value near 0 is large.
                let e = a[0].1.iter().zip(&b[0].1).map(|(p, q)| (p - q).abs() / (1.0 + p.abs())).fold(0f32, f32::max);
                assert!(e <= 1e-5, "{op} with a constant {shape:?} (first: {const_first}): max relative error {e}");
            }
        }
    }
    // Two computed operands: an image and a [1, C, 1, 1] of it (a global pooling-like
    // slice), and a plain 3-D value with a 1-D one.
    let nodes = vec![
        node("Conv", &["x", "w"], &["y"], vec![ints_attr("kernel_shape", &[1, 1])]),
        node("Slice", &["y", "s0", "s1", "ax"], &["corner"], vec![]),
        node("Mul", &["y", "corner"], &["z"], vec![]),
    ];
    let inits = vec![floats("w", &[c, 3, 1, 1], noise(3 * c, 38)), int64s("s0", &[0, 0]), int64s("s1", &[1, 1]), int64s("ax", &[2, 3])];
    check(model(nodes, inits, ("x", &[1, 3, h, w]), &["z"]), &[1, 3, h, w], 1e-5);
    check(model(vec![node("Add", &["x", "b"], &["y"], vec![])], vec![floats("b", &[7], noise(7, 39))], ("x", &[2, 3, 7]), &["y"]), &[2, 3, 7], 1e-6);
}

/// Negative axes everywhere an axis is given, and Slice's clamping rules.
#[test]
fn negative_axes_and_slice_bounds() {
    let conv = || node("Conv", &["x", "w"], &["y"], vec![ints_attr("kernel_shape", &[1, 1])]);
    let w = || floats("w", &[6, 3, 1, 1], noise(18, 40));
    let big = i64::MAX;
    // (nodes after the conv, initializers, outputs)
    let cases: Vec<(Vec<NodeProto>, Vec<TensorProto>, Vec<&str>)> = vec![
        (vec![node("Concat", &["y", "y"], &["z"], vec![int_attr("axis", -3)])], vec![], vec!["z"]),
        (vec![node("Concat", &["y", "y"], &["z"], vec![int_attr("axis", -1)])], vec![], vec!["z"]),
        (vec![node("Split", &["y", "sz"], &["a", "b"], vec![int_attr("axis", -3)])], vec![int64s("sz", &[2, 4])], vec!["a", "b"]),
        (vec![node("Split", &["y"], &["a", "b"], vec![int_attr("axis", -2)])], vec![], vec!["a", "b"]),
        (vec![node("Split", &["y"], &["a", "b"], vec![int_attr("axis", -1)])], vec![], vec!["a", "b"]),
        // Slices: negative starts and ends, ends past the end, steps, negative axes.
        (vec![node("Slice", &["y", "st", "en", "ax", "sp"], &["z"], vec![])], vec![int64s("st", &[-5, 1]), int64s("en", &[big, -1]), int64s("ax", &[-3, -1]), int64s("sp", &[2, 1])], vec!["z"]),
        (vec![node("Slice", &["y", "st", "en", "ax", "sp"], &["z"], vec![])], vec![int64s("st", &[-100]), int64s("en", &[100]), int64s("ax", &[2]), int64s("sp", &[3])], vec!["z"]),
        (vec![node("Slice", &["y", "st", "en"], &["z"], vec![])], vec![int64s("st", &[0, 1, 1, 0]), int64s("en", &[1, 5, 4, 3])], vec!["z"]),
        (vec![node("Transpose", &["y"], &["t"], vec![ints_attr("perm", &[0, 3, 1, 2])]), node("Softmax", &["t"], &["z"], vec![int_attr("axis", -1)])], vec![], vec!["z"]),
        (vec![node("Softmax", &["y"], &["z"], vec![int_attr("axis", -1)])], vec![], vec!["z"]),
        (vec![node("Flatten", &["y"], &["z"], vec![int_attr("axis", -2)])], vec![], vec!["z"]),
        (vec![node("Flatten", &["y"], &["z"], vec![])], vec![], vec!["z"]),
        (vec![node("Unsqueeze", &["y", "ua"], &["u"], vec![]), node("Squeeze", &["u", "sa"], &["z"], vec![])], vec![int64s("ua", &[-1, 0]), int64s("sa", &[0])], vec!["z"]),
        (vec![node("Transpose", &["y"], &["z"], vec![])], vec![], vec!["z"]),
    ];
    for (i, (nodes, inits, outs)) in cases.into_iter().enumerate() {
        let mut all = vec![conv()];
        all.extend(nodes);
        let mut init = vec![w()];
        init.extend(inits);
        let bytes = model(all, init, ("x", &[1, 3, 6, 8]), &outs);
        let x = noise(3 * 6 * 8, 41);
        let e = max_err(&tract_run(&bytes, &[1, 3, 6, 8], &x), &ours(&bytes, &[1, 3, 6, 8], &x));
        assert!(e <= 1e-5, "case {i}: max abs error {e}");
    }
}

#[test]
fn resize_and_reshape_variants() {
    let nearest = || vec![str_attr("mode", "nearest"), str_attr("coordinate_transformation_mode", "asymmetric"), str_attr("nearest_mode", "floor")];
    // Sizes instead of scales; unequal scales.
    check(model(vec![node("Resize", &["x", "", "", "sizes"], &["y"], nearest())], vec![int64s("sizes", &[1, 3, 8, 15])], ("x", &[1, 3, 4, 5]), &["y"]), &[1, 3, 4, 5], 0.0);
    check(model(vec![node("Resize", &["x", "", "scales"], &["y"], nearest())], vec![floats("scales", &[4], vec![1.0, 1.0, 2.0, 3.0])], ("x", &[1, 3, 4, 5]), &["y"]), &[1, 3, 4, 5], 0.0);
    // Opset 10: Resize(x, scales), asymmetric by default.
    check(model_opset(vec![node("Resize", &["x", "scales"], &["y"], vec![str_attr("mode", "nearest")])], vec![floats("scales", &[4], vec![1.0, 1.0, 2.0, 2.0])], ("x", &[1, 3, 4, 5]), &["y"], 10), &[1, 3, 4, 5], 0.0);
    // Reshape: 0 copies a dimension, -1 is inferred; Unsqueeze with the axes as an
    // attribute (before opset 13).
    let conv = node("Conv", &["x", "w"], &["y"], vec![ints_attr("kernel_shape", &[1, 1])]);
    let nodes = vec![conv.clone(), node("Reshape", &["y", "s"], &["r"], vec![]), node("Reshape", &["r", "s2"], &["z"], vec![])];
    check(model(nodes, vec![floats("w", &[6, 3, 1, 1], noise(18, 42)), int64s("s", &[0, 0, -1]), int64s("s2", &[0, 2, 3, -1])], ("x", &[1, 3, 4, 5]), &["z"]), &[1, 3, 4, 5], 1e-6);
    let nodes = vec![conv, node("Unsqueeze", &["y"], &["u"], vec![ints_attr("axes", &[2])]), node("Squeeze", &["u"], &["z"], vec![ints_attr("axes", &[2])])];
    check(model_opset(nodes, vec![floats("w", &[6, 3, 1, 1], noise(18, 43))], ("x", &[1, 3, 4, 5]), &["z"], 11), &[1, 3, 4, 5], 1e-6);
}

/// Shape arithmetic of every kind the exports use folds away, with the constants as
/// initializers or as Constant nodes (of each attribute form).
#[test]
fn constant_folding_variants() {
    let constant = |name: &str, attr: AttributeProto| node("Constant", &[], &[name], vec![attr]);
    let tensor = |t: TensorProto| AttributeProto { name: "value".into(), t: Some(t), r#type: 4, ..Default::default() };
    let nodes = vec![
        node("Conv", &["x", "w"], &["y"], vec![ints_attr("kernel_shape", &[1, 1])]),
        // Shape with start and end (opset 15): [C, H].
        node("Shape", &["y"], &["ch"], vec![int_attr("start", 1), int_attr("end", -1)]),
        constant("neg1", AttributeProto { name: "value_ints".into(), ints: vec![-1], r#type: 7, ..Default::default() }),
        constant("idx", tensor(TensorProto { name: "idx".into(), data_type: 7, int64_data: vec![-1], ..Default::default() })),
        node("Gather", &["ch", "idx"], &["h"], vec![]),
        node("Cast", &["h"], &["hf"], vec![int_attr("to", 1)]),
        constant("two", AttributeProto { name: "value_float".into(), f: 2.0, r#type: 1, ..Default::default() }),
        node("Div", &["hf", "two"], &["half"], vec![]),
        node("Cast", &["half"], &["hi"], vec![int_attr("to", 7)]),
        node("Unsqueeze", &["hi", "ax0"], &["hv"], vec![]),
        node("Concat", &["one", "hv", "neg1"], &["target"], vec![int_attr("axis", 0)]),
        node("Reshape", &["y", "target"], &["r"], vec![]),
        // A constant made by ConstantOfShape, sliced, transposed and added.
        node("ConstantOfShape", &["kshape"], &["k"], vec![tensor(floats("v", &[1], vec![0.25]))]),
        node("Slice", &["k", "s0", "s1", "s2"], &["ks"], vec![]),
        node("Transpose", &["ks"], &["kt"], vec![ints_attr("perm", &[0, 2, 1])]),
        node("Add", &["r", "kt"], &["z"], vec![]),
    ];
    let inits = vec![
        floats("w", &[4, 3, 1, 1], noise(12, 44)),
        int64s("ax0", &[0]),
        int64s("one", &[1]),
        int64s("kshape", &[1, 40, 3]),
        int64s("s0", &[0]),
        int64s("s1", &[1]),
        int64s("s2", &[2]),
    ];
    // y [1, 4, 6, 5] -> r [1, 3, 40] (H / 2 = 3); k [1, 40, 3] -> ks [1, 40, 1] -> kt [1, 1, 40].
    let bytes = model(nodes, inits, ("x", &[1, 3, 6, 5]), &["z"]);
    let (g, _) = convert::convert(&onnx::parse(&bytes).unwrap()).unwrap();
    let ops: Vec<_> = g.nodes.iter().map(|n| n.op.clone()).collect();
    assert!(!ops.iter().any(|o| matches!(o, crate::ir::Op::Concat { .. } | crate::ir::Op::StridedSlice)), "the shape arithmetic is gone: {ops:?}");
    check(bytes, &[1, 3, 6, 5], 1e-6);
}

#[test]
fn dynamic_dimensions() {
    let dims = |v: &[Option<i64>]| v.iter().map(|&d| DimProto { dim_value: d, dim_param: if d.is_none() { Some("n".into()) } else { None } }).collect::<Vec<_>>();
    let with_input_dims = |d: Vec<DimProto>| {
        let mut m = ModelProto::decode(&conv_silu(3, 4, 3, 1, 1, true)[..]).unwrap();
        m.graph.as_mut().unwrap().input[0].r#type.as_mut().unwrap().tensor_type.as_mut().unwrap().shape.as_mut().unwrap().dim = d;
        m.encode_to_vec()
    };
    // Batch, height and width open: needs a size, then runs at it (batch 1).
    let bytes = with_input_dims(dims(&[None, Some(3), None, None]));
    let e = crate::convert(&bytes, &crate::Options::default()).unwrap_err();
    assert!(e.contains("dynamic shape [1, 3, 0, 0]") && e.contains("give its size"), "{e}");
    let x = noise(3 * 12 * 9, 45);
    let (out, _, _) = ours_with(&bytes, &[1, 3, 12, 9], &x, false);
    assert_eq!(out[0].0, [1, 4, 12, 9]);
    assert!(max_err(&tract_run(&bytes, &[1, 3, 12, 9], &x), &out) < 1e-5);
    // A zero size, an input without a shape, an absurd size.
    let e = crate::convert(&bytes, &crate::Options { size: Some([0, 64]), ..Default::default() }).unwrap_err();
    assert!(e.contains("input size 0x64"), "{e}");
    let mut m = ModelProto::decode(&bytes[..]).unwrap();
    m.graph.as_mut().unwrap().input[0].r#type = None;
    assert!(convert_error(&m.encode_to_vec()).contains("has no shape"));
    let e = convert_error(&with_input_dims(dims(&[Some(1), Some(3), Some(1 << 40), Some(8)])));
    assert!(e.contains("too large"), "{e}");
    // Any size the strides do not divide still converts (the CLI asks for multiples of
    // 32, which a YOLO's anchors need): outputs round up as ONNX's do.
    let bytes = conv_model(3, 4, [3, 3], 1, true, vec![ints_attr("pads", &[1; 4]), ints_attr("strides", &[2, 2])], [8, 8]);
    let x = noise(3 * 13 * 7, 46);
    let (out, _, _) = ours_with(&bytes, &[1, 3, 13, 7], &x, false);
    assert_eq!(out[0].0, [1, 4, 7, 4]);
    assert!(max_err(&tract_run(&bytes, &[1, 3, 13, 7], &x), &out) < 1e-5);
}

/// Damaged or hand-made files are errors, never panics: every prefix of a model, random
/// bytes, and graphs that break the rules one at a time.
#[test]
fn malformed_files_are_errors_not_panics() {
    assert!(convert_error(&[]).contains("no graph"));
    for seed in 0..50 {
        let bytes: Vec<u8> = noise(64 + seed as usize * 7, seed).iter().map(|v| (v * 127.0 + 128.0) as u8).collect();
        assert!(crate::convert(&bytes, &crate::Options::default()).is_err(), "random bytes {seed} converted");
    }
    let good = conv_silu(5, 7, 3, 2, 1, true);
    assert!(crate::convert(&good, &crate::Options::default()).is_ok());
    for len in 0..good.len() {
        // Ok or Err, but no panic; the whole file converts.
        let _ = crate::convert(&good[..len], &crate::Options::default());
    }
    let x = || ("x", &[1usize, 3, 4, 4][..]);
    let id = |inits: Vec<TensorProto>| model(vec![node("Add", &["x", "k"], &["y"], vec![])], inits, x(), &["y"]);
    let raw = |dims: Vec<i64>, data_type: i32, raw_data: Vec<u8>| TensorProto { name: "k".into(), dims, data_type, raw_data, ..Default::default() };
    let cases: Vec<(Vec<u8>, &str)> = vec![
        (id(vec![floats("k", &[3, 1, 1], vec![1.0, 2.0])]), "2 values for shape [3, 1, 1]"),
        (id(vec![raw(vec![2], 1, vec![0; 7])]), "1 values for shape [2]"),
        (id(vec![raw(vec![-1], 1, vec![])]), "negative dimension"),
        (id(vec![raw(vec![1 << 40, 1 << 40], 1, vec![])]), "too large"),
        (id(vec![raw(vec![1], 16, vec![0, 0])]), "unsupported data type 16"),
        (id(vec![TensorProto { name: "k".into(), dims: vec![1], data_type: 1, data_location: 1, ..Default::default() }]), "external data"),
        (model(vec![node("Add", &["x", "nowhere"], &["y"], vec![])], vec![], x(), &["y"]), "unknown value nowhere"),
        (model(vec![node("Add", &["x"], &["y"], vec![])], vec![], x(), &["y"]), "1 input(s), 2 needed"),
        (model(vec![node("Sigmoid", &[], &["y"], vec![])], vec![], x(), &["y"]), "0 input(s), 1 needed"),
        (model(vec![node("Concat", &["", ""], &["y"], vec![])], vec![], x(), &["y"]), "input(s)"),
        // A node with no output is never needed: the graph's output is then unknown.
        (model(vec![NodeProto { op_type: "Sigmoid".into(), input: vec!["x".into()], ..Default::default() }], vec![], x(), &["y"]), "output y: unknown value y"),
        (model(vec![], vec![], x(), &[]), "0 outputs: nothing to run"),
        (model(vec![node("Constant", &[], &["k"], vec![]), node("Add", &["x", "k"], &["y"], vec![])], vec![], x(), &["y"]), "Constant Constant_k has no value"),
        (model(vec![NodeProto { op_type: "Constant".into(), name: "c".into(), ..Default::default() }], vec![], x(), &["y"]), "Constant c has no output"),
        (model(vec![node("Transpose", &["x"], &["y"], vec![ints_attr("perm", &[0, 0, 1, 2])])], vec![], x(), &["y"]), "not a permutation"),
        (model(vec![node("Transpose", &["x"], &["y"], vec![ints_attr("perm", &[0, 1])])], vec![], x(), &["y"]), "not a permutation"),
        (model(vec![node("Slice", &["x", "st", "en", "ax"], &["y"], vec![])], vec![int64s("st", &[0, 0]), int64s("en", &[1]), int64s("ax", &[1])], x(), &["y"]), "Slice with 2 starts, 1 ends"),
        (model(vec![node("Slice", &["k", "st", "en", "ax"], &["c"], vec![]), node("Add", &["x", "c"], &["y"], vec![])], vec![floats("k", &[4], vec![0.0; 4]), int64s("st", &[0]), int64s("en", &[1]), int64s("ax", &[0, 0])], x(), &["y"]), "Slice with 1 starts"),
        (model(vec![node("Conv", &["x", "w", "b"], &["y"], vec![])], vec![floats("w", &[2, 3, 1, 1], vec![0.0; 6]), floats("b", &[3], vec![0.0; 3])], x(), &["y"]), "3 biases for 2 output channels"),
        (model(vec![node("ConstantOfShape", &["s"], &["k"], vec![AttributeProto { name: "value".into(), t: Some(floats("v", &[0], vec![])), r#type: 4, ..Default::default() }]), node("Add", &["x", "k"], &["y"], vec![])], vec![int64s("s", &[4])], x(), &["y"]), "must be one number"),
        (model(vec![node("Reshape", &["k", "s"], &["c"], vec![]), node("Add", &["x", "c"], &["y"], vec![])], vec![floats("k", &[4], vec![0.0; 4]), int64s("s", &[3])], x(), &["y"]), "cannot reshape [4] to [3]"),
        (model(vec![node("Reshape", &["x", "s"], &["y"], vec![])], vec![int64s("s", &[5, -1])], x(), &["y"]), "cannot infer -1"),
        (model(vec![node("Split", &["x", "sz"], &["a", "b"], vec![int_attr("axis", 1)])], vec![int64s("sz", &[4, -1])], x(), &["a", "b"]), "do not fit 3"),
        (model(vec![node("Gather", &["k", "i"], &["c"], vec![]), node("Add", &["x", "c"], &["y"], vec![])], vec![floats("k", &[4], vec![0.0; 4]), int64s("i", &[9])], x(), &["y"]), "Gather index 9 out of range"),
        (model(vec![node("Cast", &["k"], &["c"], vec![int_attr("to", 8)]), node("Add", &["x", "c"], &["y"], vec![])], vec![floats("k", &[1], vec![0.0])], x(), &["y"]), "Cast to type 8"),
    ];
    for (i, (bytes, want)) in cases.into_iter().enumerate() {
        let e = convert_error(&bytes);
        assert!(e.contains(want), "case {i}: {e:?} does not say {want:?}");
    }
}

/// Constants beyond float16's range stay float32 (they would become infinities); the
/// rest is float16, scalars float32.
#[test]
fn float16_keeps_what_it_cannot_hold_in_float32() {
    let nodes = vec![node("Conv", &["x", "w", "b"], &["y"], vec![ints_attr("kernel_shape", &[1, 1])]), node("Mul", &["y", "big"], &["z"], vec![]), node("Div", &["z", "s"], &["out"], vec![])];
    let inits = vec![floats("w", &[4, 3, 1, 1], noise(12, 47)), floats("b", &[4], noise(4, 48)), floats("big", &[4, 1, 1], vec![1e5, -2e5, 3.0, 7e4]), floats("s", &[], vec![1e5])];
    let bytes = model(nodes, inits, ("x", &[1, 3, 4, 4]), &["out"]);
    let x = noise(48, 49);
    let (out, _, g) = ours_with(&bytes, &[1, 3, 4, 4], &x, true);
    assert!(out[0].1.iter().all(|v| v.is_finite()), "{:?}", out[0].1);
    let e = max_err(&tract_run(&bytes, &[1, 3, 4, 4], &x), &out);
    assert!(e < 1e-2, "max abs error {e}");
    let f16: Vec<&str> = g.tensors.iter().filter(|t| t.dtype == crate::ir::Dtype::F16).map(|t| t.name.as_str()).collect();
    assert_eq!(f16, ["w/fp16", "w/bias/fp16"], "the weights and the bias only");
    // The fp16 file is smaller.
    let (a, _) = crate::convert(&conv_silu(16, 32, 3, 1, 1, true), &crate::Options { fp16: false, ..Default::default() }).unwrap();
    let (b, _) = crate::convert(&conv_silu(16, 32, 3, 1, 1, true), &crate::Options::default()).unwrap();
    assert!(b.len() < a.len() * 6 / 10, "{} vs {}", b.len(), a.len());
}

#[test]
fn graph_cut_choices() {
    // No tail: the graph's own output.
    let plain = conv_silu(3, 4, 3, 1, 1, true);
    assert_eq!(crate::network_output(&plain).unwrap(), None);
    let (_, summary) = crate::convert(&plain, &crate::Options::default()).unwrap();
    assert!(!summary.contains("cut"), "{summary}");
    // An explicit output: a tensor of the graph, not the input, not a name it lacks.
    let opts = |o: &str| crate::Options { output: Some(o.into()), ..Default::default() };
    let (_, summary) = crate::convert(&plain, &opts("y")).unwrap();
    assert!(summary.contains("(the graph cut at y)") && summary.contains("output y [1, 10, 14, 4]"), "{summary}");
    assert!(crate::convert(&plain, &opts("nowhere")).unwrap_err().contains("has no tensor nowhere"));
    assert!(crate::convert(&plain, &opts("x")).unwrap_err().contains("is an input"));
    // A NonMaxSuppression tail (an export with NMS inside) is cut where it starts.
    let nodes = vec![
        node("Conv", &["x", "w"], &["y"], vec![ints_attr("kernel_shape", &[1, 1])]),
        node("Reshape", &["y", "s"], &["boxes"], vec![]),
        node("Transpose", &["boxes"], &["bt"], vec![ints_attr("perm", &[0, 2, 1])]),
        node("NonMaxSuppression", &["bt", "bt"], &["sel"], vec![]),
    ];
    let bytes = model(nodes, vec![floats("w", &[4, 3, 1, 1], noise(12, 50)), int64s("s", &[1, 4, -1])], ("x", &[1, 3, 4, 5]), &["sel"]);
    assert_eq!(crate::network_output(&bytes).unwrap().as_deref(), Some("bt"));
    assert!(crate::convert(&bytes, &crate::Options::default()).is_ok());
}

/// The fields of a written .tflite file that a reader checks, read back with the
/// flatbuffers crate's raw tables: identifier, schema version, one subgraph whose
/// tensors and ops point at buffers, tensors and op codes that exist, and every buffer's
/// data 16-byte aligned (the schema's force_align, so TFLite can use the weights in
/// place).
fn check_tflite_file(file: &[u8]) {
    use flatbuffers::{ForwardsUOffset, Table, Vector};
    assert_eq!(&file[4..8], b"TFL3");
    let root = u32::from_le_bytes(file[..4].try_into().unwrap()) as usize;
    // SAFETY (all the reads below): offsets inside `file`, written by flatbuf::write.
    let model = unsafe { Table::new(file, root) };
    let slot = |i: u16| 4 + 2 * i;
    unsafe {
        assert_eq!(model.get::<u32>(slot(0), Some(0)), Some(3), "schema version");
        let codes = model.get::<ForwardsUOffset<Vector<ForwardsUOffset<Table>>>>(slot(1), None).unwrap();
        let subgraphs = model.get::<ForwardsUOffset<Vector<ForwardsUOffset<Table>>>>(slot(2), None).unwrap();
        let buffers = model.get::<ForwardsUOffset<Vector<ForwardsUOffset<Table>>>>(slot(4), None).unwrap();
        assert_eq!(subgraphs.len(), 1);
        let empty = buffers.get(0).get::<ForwardsUOffset<Vector<u8>>>(slot(0), None);
        assert!(empty.is_none_or(|v| v.is_empty()), "buffer 0 is the empty sentinel");
        for b in buffers.iter().skip(1) {
            let data = b.get::<ForwardsUOffset<Vector<u8>>>(slot(0), None).expect("a buffer with data");
            let at = data.bytes().as_ptr() as usize - file.as_ptr() as usize;
            assert_eq!(at % 16, 0, "buffer data at {at}");
        }
        let sg = subgraphs.get(0);
        let tensors = sg.get::<ForwardsUOffset<Vector<ForwardsUOffset<Table>>>>(slot(0), None).unwrap();
        for t in tensors.iter() {
            assert!((t.get::<u32>(slot(2), Some(0)).unwrap() as usize) < buffers.len());
            let shape = t.get::<ForwardsUOffset<Vector<i32>>>(slot(0), None).unwrap();
            assert!(shape.iter().all(|d| d > 0), "{:?}", shape.iter().collect::<Vec<_>>());
            assert!(t.get::<ForwardsUOffset<&str>>(slot(3), None).is_some(), "named");
        }
        for io in [1, 2] {
            let v = sg.get::<ForwardsUOffset<Vector<i32>>>(slot(io), None).unwrap();
            assert!(!v.is_empty() && v.iter().all(|i| (i as usize) < tensors.len()));
        }
        let ops = sg.get::<ForwardsUOffset<Vector<ForwardsUOffset<Table>>>>(slot(3), None).unwrap();
        for op in ops.iter() {
            assert!((op.get::<u32>(slot(0), Some(0)).unwrap() as usize) < codes.len());
            for io in [1, 2] {
                let v = op.get::<ForwardsUOffset<Vector<i32>>>(slot(io), None).unwrap();
                assert!(v.iter().all(|i| (i as usize) < tensors.len()));
            }
        }
    }
}

/// The small graphs of these tests, for the checks of the written file.
fn small_models() -> Vec<(&'static str, Vec<u8>, Vec<usize>)> {
    let pool = node("MaxPool", &["x"], &["p"], vec![ints_attr("kernel_shape", &[5, 5]), ints_attr("pads", &[2; 4])]);
    let resize = node("Resize", &["p", "", "scales"], &["r"], vec![str_attr("mode", "nearest"), str_attr("coordinate_transformation_mode", "asymmetric"), str_attr("nearest_mode", "floor")]);
    let pool_resize = model(vec![pool, resize], vec![floats("scales", &[4], vec![1.0, 1.0, 2.0, 2.0])], ("x", &[1, 4, 6, 10]), &["r"]);
    let split = model(
        vec![node("Split", &["x", "sz"], &["a", "b"], vec![int_attr("axis", 1)]), node("Concat", &["b", "a"], &["c"], vec![int_attr("axis", 1)]), node("AveragePool", &["c"], &["y"], vec![ints_attr("kernel_shape", &[2, 2])])],
        vec![int64s("sz", &[1, 3])],
        ("x", &[1, 4, 6, 10]),
        &["y"],
    );
    vec![
        ("conv stride 2", conv_silu(5, 7, 3, 2, 1, true), vec![1, 5, 10, 14]),
        ("depthwise", conv_silu(6, 12, 3, 2, 6, true), vec![1, 6, 10, 14]),
        ("grouped", conv_model(8, 12, [3, 3], 4, true, vec![ints_attr("pads", &[1; 4])], [9, 12]), vec![1, 8, 9, 12]),
        ("pool and resize", pool_resize, vec![1, 4, 6, 10]),
        ("unequal split, concat, average pool", split, vec![1, 4, 6, 10]),
        ("big constant", {
            let nodes = vec![node("Conv", &["x", "w"], &["y"], vec![ints_attr("kernel_shape", &[1, 1])]), node("Mul", &["y", "big"], &["z"], vec![])];
            model(nodes, vec![floats("w", &[2, 3, 1, 1], noise(6, 51)), floats("big", &[2, 1, 1], vec![1e5, 1e-3])], ("x", &[1, 3, 4, 4]), &["z"])
        }, vec![1, 3, 4, 4]),
    ]
}

#[test]
fn written_files_are_well_formed() {
    for (name, bytes, _) in small_models() {
        for fp16 in [false, true] {
            let (file, _) = crate::convert(&bytes, &crate::Options { fp16, ..Default::default() }).unwrap_or_else(|e| panic!("{name}: {e}"));
            check_tflite_file(&file);
        }
    }
}

/// Every small graph, written as a .tflite file, loaded and run by the TensorFlow Lite
/// library (XNNPACK and its own kernels) and compared with this crate's interpreter:
/// the file is one TFLite reads, and means what the interpreter thinks it means.
/// ROBOCAR_TFLITE_LIB=<libtensorflowlite_c.so>.
#[test]
fn tensorflow_lite_runs_every_small_graph() {
    if std::env::var_os("ROBOCAR_TFLITE_LIB").is_none() {
        eprintln!("ROBOCAR_TFLITE_LIB not set: skipping");
        return;
    }
    let mut all = small_models();
    // And the graphs of the other tests that have one 4-D input.
    all.push(("attention-like", {
        let nodes = vec![
            node("Conv", &["x0", "w0"], &["x"], vec![ints_attr("kernel_shape", &[1, 1])]),
            node("Reshape", &["x", "s1"], &["r"], vec![]),
            node("Split", &["r", "qkv"], &["q", "k", "v"], vec![int_attr("axis", 2)]),
            node("Transpose", &["q"], &["qt"], vec![ints_attr("perm", &[0, 1, 3, 2])]),
            node("MatMul", &["qt", "k"], &["att"], vec![]),
            node("Softmax", &["att"], &["sm"], vec![int_attr("axis", -1)]),
            node("Transpose", &["sm"], &["smt"], vec![ints_attr("perm", &[0, 1, 3, 2])]),
            node("MatMul", &["v", "smt"], &["o"], vec![]),
            node("Reshape", &["o", "s2"], &["img"], vec![]),
            node("Sub", &["img", "x0"], &["d"], vec![]),
            node("Div", &["d", "two"], &["y"], vec![]),
        ];
        let inits = vec![floats("w0", &[8, 4, 1, 1], noise(32, 52)), int64s("s1", &[1, 2, 4, 15]), int64s("qkv", &[1, 1, 2]), int64s("s2", &[1, 4, 3, 5]), floats("two", &[], vec![2.0])];
        model(nodes, inits, ("x0", &[1, 4, 3, 5]), &["y"])
    }, vec![1, 4, 3, 5]));
    for (name, bytes, shape) in all {
        for fp16 in [false, true] {
            let options = crate::Options { fp16, ..Default::default() };
            let file = std::env::temp_dir().join(format!("robocar_tflite_small_{}_{}_{fp16}.tflite", std::process::id(), name.replace(' ', "_")));
            let (tfl, _) = crate::convert(&bytes, &options).unwrap();
            std::fs::write(&file, tfl).unwrap();
            let m = crate::Model::load(&file, crate::Accelerator::Cpu, 1);
            std::fs::remove_file(&file).unwrap();
            let m = m.unwrap_or_else(|e| panic!("{name}, fp16 {fp16}: {e}"));
            assert_eq!(m.input_shape().to_vec(), shape, "{name}");
            let x = noise(shape.iter().product(), 53);
            let got = m.run(&x).unwrap();
            let want = crate::reference_run(&bytes, &options, &x).unwrap();
            assert_eq!(got.len(), want.len(), "{name}");
            for (g, w) in got.iter().zip(&want) {
                assert_eq!((&g.name, &g.shape), (&w.name, &w.shape), "{name}");
                let e = g.data.iter().zip(&w.data).map(|(a, b)| (a - b).abs() / (1.0 + b.abs())).fold(0f32, f32::max);
                assert!(e < 1e-4, "{name}, fp16 {fp16}: TensorFlow Lite vs the interpreter, max relative error {e}");
            }
        }
    }
}

/// The runtime with the real library: files that are missing, empty, not a model or cut
/// short are errors (no crash), a failed load does not spoil the next, a wrong input is
/// refused, accelerators the host does not have fall back to the CPU and say why, and the
/// model can be used from other threads, one inference at a time.
#[test]
fn tensorflow_lite_runtime_situations() {
    if std::env::var_os("ROBOCAR_TFLITE_LIB").is_none() {
        eprintln!("ROBOCAR_TFLITE_LIB not set: skipping");
        return;
    }
    let dir = std::env::temp_dir().join(format!("robocar_tflite_runtime_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let (good, _) = crate::convert(&conv_silu(5, 7, 3, 2, 1, true), &crate::Options::default()).unwrap();
    let path = dir.join("good.tflite");
    std::fs::write(&path, &good).unwrap();
    let load = |p: &std::path::Path| crate::Model::load(p, crate::Accelerator::Cpu, 2);
    // Missing, empty, garbage, truncated at several places, and with its header damaged.
    let e = load(&dir.join("missing.tflite")).err().unwrap();
    assert!(e.contains("cannot read") && e.contains("missing.tflite"), "{e}");
    let mut bad: Vec<(&str, Vec<u8>)> = vec![("empty", vec![]), ("garbage", noise(5000, 54).iter().map(|v| (v * 100.0) as i8 as u8).collect())];
    for cut in [8, 64, good.len() / 2, good.len() - 16] {
        bad.push(("truncated", good[..cut].to_vec()));
    }
    let mut header = good.clone();
    header[0..4].copy_from_slice(&u32::MAX.to_le_bytes());
    bad.push(("bad root offset", header));
    for (what, bytes) in bad {
        let p = dir.join("bad.tflite");
        std::fs::write(&p, &bytes).unwrap();
        let e = load(&p).err().unwrap_or_else(|| panic!("{what} ({} bytes) loaded", bytes.len()));
        assert!(e.contains("cannot read"), "{what}: {e}");
    }
    // After all that, the good file loads.
    let m = load(&path).unwrap();
    assert_eq!(m.input_shape(), [1, 5, 10, 14]);
    assert!(m.device().starts_with("XNNPACK CPU, 2 threads"), "{}", m.device());
    let e = m.run(&[0.0; 10]).unwrap_err();
    assert!(e.contains("10 values"), "{e}");
    // Accelerators the host has not: the CPU, with the reason in the device line.
    for accel in [crate::Accelerator::Npu, crate::Accelerator::Gpu, crate::Accelerator::Auto] {
        let m = crate::Model::load(&path, accel, 1).unwrap();
        let d = m.device();
        assert!(d.starts_with("XNNPACK CPU, 1 thread,") && (d.contains("NNAPI") || d.contains("GPU")), "{accel:?}: {d}");
    }
    // One model, used from several threads at once: the same answers.
    let m = std::sync::Arc::new(m);
    let x = noise(5 * 10 * 14, 55);
    let want = m.run(&x).unwrap();
    let threads: Vec<_> = (0..4)
        .map(|_| {
            let (m, x) = (m.clone(), x.clone());
            std::thread::spawn(move || (0..20).map(|_| m.run(&x).unwrap()).collect::<Vec<_>>())
        })
        .collect();
    for t in threads {
        assert!(t.join().unwrap().iter().all(|o| *o == want));
    }
    // Loaded on one thread, run and dropped on another.
    let m = load(&path).unwrap();
    std::thread::spawn(move || {
        m.run(&noise(5 * 10 * 14, 56)).unwrap();
        drop(m);
    })
    .join()
    .unwrap();
    let _ = std::fs::remove_dir_all(&dir);
}
