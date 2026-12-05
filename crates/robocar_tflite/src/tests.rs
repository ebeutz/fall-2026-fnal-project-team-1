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

/// A photo if ROBOCAR_TEST_PHOTO names one, else a smooth picture with edges, letterboxed
/// into the model's input (gray 114 around it), NCHW 0..1.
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
