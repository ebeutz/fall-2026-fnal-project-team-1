//! ONNX graph -> TFLite graph (`ir`).
//!
//! Shapes are static: every value's shape is worked out here, once. Nodes whose inputs are
//! all constant are evaluated here (constant folding: Shape/Gather/Concat/Unsqueeze chains,
//! weight arithmetic), so the TFLite file only does the work that depends on the image.
//!
//! Layout: ONNX images are NCHW, TFLite's convolutions, pools and resizes are NHWC (and the
//! GPU delegate works in NHWC). So each value remembers how its tensor is stored (`Layout`,
//! a permutation of the ONNX axes): images come out of convolutions as NHWC, and ops that
//! only care about elements (Sigmoid, Add, Concat/Split/Slice with their axes moved, ...)
//! work on them as they are. An ONNX Transpose only changes the permutation (no op), and a
//! Reshape that merges axes that are neighbours in memory is a plain RESHAPE (the detection
//! head flattens NHWC images into [N, H*W, C] this way, with no TRANSPOSE at all). Other
//! ops whose meaning depends on the memory order (Reshape, MatMul) get the value in ONNX
//! order through one TRANSPOSE, made at most once per value. Constant operands are
//! permuted here instead, at no run-time cost.

use crate::ir::{Dtype, Graph, Op, Padding};
use crate::nd;
use crate::onnx::{self, Const, NodeProto};
use std::collections::{HashMap, HashSet};

/// How a value's tensor is stored: stored axis i is the ONNX axis `layout[i]`. The identity
/// is ONNX's own order; [0, 2, 3, 1] is an NCHW image stored as NHWC.
type Layout = Vec<usize>;

fn plain(rank: usize) -> Layout {
    (0..rank).collect()
}

fn nhwc() -> Layout {
    vec![0, 2, 3, 1]
}

fn is_plain(layout: &[usize]) -> bool {
    layout.iter().enumerate().all(|(i, &a)| i == a)
}

/// A value computed by the TFLite graph: its tensor, how that tensor is laid out, and its
/// shape in ONNX's terms.
#[derive(Clone, Debug)]
struct Dyn {
    t: usize,
    layout: Layout,
    shape: Vec<usize>,
}

enum Value {
    Const(Const),
    Dyn(Dyn),
}

fn stored_shape(shape: &[usize], layout: &[usize]) -> Vec<usize> {
    layout.iter().map(|&a| shape[a]).collect()
}

/// Where ONNX axis `axis` is in the stored tensor.
fn stored_axis(axis: usize, layout: &[usize]) -> usize {
    layout.iter().position(|&a| a == axis).expect("a layout is a permutation")
}

/// The layout of `to` when a value of shape `from`, stored as `layout`, is reshaped to it
/// by a RESHAPE of the stored tensor: possible when every axis of `to` is a run of
/// neighbouring axes of `from` (merged, or kept), and each run lies in memory in the same
/// order. None otherwise (the reshape needs the value in ONNX order).
fn merged_layout(from: &[usize], to: &[usize], layout: &[usize]) -> Option<Layout> {
    let mut groups: Vec<Vec<usize>> = Vec::new();
    let mut i = 0;
    for &d in to {
        let mut g = Vec::new();
        if d == 1 {
            if from.get(i) == Some(&1) {
                g.push(i);
                i += 1;
            }
        } else {
            let mut p = 1;
            while p < d && i < from.len() {
                p *= from[i];
                g.push(i);
                i += 1;
            }
            if p != d {
                return None;
            }
        }
        groups.push(g);
    }
    if from[i..].iter().any(|&d| d != 1) {
        return None;
    }
    // Axes of size 1 can be anywhere in memory; the others must be neighbours in order.
    let mut key = Vec::new();
    let mut last = 0;
    for g in &groups {
        let pos: Vec<usize> = g.iter().filter(|&&a| from[a] != 1).map(|&a| stored_axis(a, layout)).collect();
        if pos.windows(2).any(|w| w[1] != w[0] + 1) {
            return None;
        }
        if let Some(&p) = pos.first() {
            last = 2 * p + 1;
        }
        key.push(last);
    }
    let mut order: Vec<usize> = (0..to.len()).collect();
    order.sort_by_key(|&j| (key[j], j));
    Some(order)
}

/// A Transpose's `perm` (default: the axes reversed), which must be a permutation of the
/// `rank` axes.
fn perm(n: &NodeProto, rank: usize) -> Result<Vec<usize>, String> {
    let p: Vec<usize> = match n.ints("perm") {
        Some(p) => p.iter().map(|&a| norm_axis(a, rank)).collect::<Result<_, _>>()?,
        None => (0..rank).rev().collect(),
    };
    let mut sorted = p.clone();
    sorted.sort();
    if sorted != (0..rank).collect::<Vec<_>>() {
        return Err(format!("perm {p:?} is not a permutation of {rank} axes"));
    }
    Ok(p)
}

/// Slice's starts, ends, axes and steps must be as many each.
fn slice_lengths(starts: &[i64], ends: &[i64], axes: &[i64], steps: &[i64]) -> Result<(), String> {
    if ends.len() != starts.len() || axes.len() != starts.len() || steps.len() != starts.len() {
        return Err(format!("Slice with {} starts, {} ends, {} axes and {} steps", starts.len(), ends.len(), axes.len(), steps.len()));
    }
    Ok(())
}

fn norm_axis(a: i64, rank: usize) -> Result<usize, String> {
    let r = rank as i64;
    if a < -r || a >= r {
        return Err(format!("axis {a} out of range for rank {rank}"));
    }
    Ok(if a < 0 { (a + r) as usize } else { a as usize })
}

struct Converter<'a> {
    src: &'a onnx::Graph,
    g: Graph,
    values: HashMap<String, Value>,
    /// TRANSPOSEs already made: (tensor, layout wanted) -> tensor.
    relaid: HashMap<(usize, Layout), usize>,
}

/// Fixes the inputs' dynamic dimensions (0 in `onnx::Graph`): a dynamic batch is 1, and
/// `size` ([H, W]) sets the height and width of every 4-D (NCHW) input, dynamic or not.
/// The TFLite graph has static shapes, and a detector made of convolutions runs at any size
/// its strides divide: exported square, it can run at the camera's aspect instead, with no
/// pixels spent on letterbox padding.
pub fn set_input_size(g: &mut onnx::Graph, size: Option<[usize; 2]>) -> Result<(), String> {
    for (name, shape) in &mut g.inputs {
        if shape.first() == Some(&0) {
            shape[0] = 1;
        }
        if let (Some([h, w]), 4) = (size, shape.len()) {
            if h == 0 || w == 0 {
                return Err(format!("input size {h}x{w}"));
            }
            shape[2] = h;
            shape[3] = w;
        }
        if shape.contains(&0) {
            return Err(format!("input {name} has a dynamic shape {shape:?} (0 = dynamic): give its size"));
        }
    }
    Ok(())
}

/// The ops that start the selection tail of an end-to-end (NMS-free) detector export.
const SELECTION_OPS: [&str; 2] = ["TopK", "NonMaxSuppression"];

/// Chooses the graph's output and drops the nodes it does not need. With `output`, that
/// tensor is the output. Without, a detector export's post-processing tail is cut off where
/// it starts, at the last tensor that everything after it is computed from (with
/// constants). Two kinds of tail are recognised:
/// - Box decoding with a distribution focal loss (DFL) head, as anchor-free YOLO exports
///   (YOLOv8/v9/11; LibreYOLO9t) end: Split into box and class channels, a Softmax over
///   each side's 16 bins, the expectation (Mul or 1x1 Conv by 0..15, ReduceSum), then
///   anchor points and strides. The cut is at the head's raw [1, 4 * 16 + classes,
///   anchors] (for LibreYOLO9t, `/head/Concat_23_output_0`); the caller decodes it.
/// - The selection of an end-to-end detector (ReduceMax -> TopK -> Gather ...): the cut
///   is at its [1, anchors, 4 + classes]; the caller does the top-k selection.
///
/// Why cut rather than translate the tail: the anchor points and strides are constants
/// made for the export's input size, so the graph would only be right at that size; the
/// Softmax runs over a middle axis (TFLite's only takes the last, so TRANSPOSEs around
/// it); TOPK_V2 and GATHER exist in TFLite, but the GPU delegate has neither and NPUs
/// rarely do, so the graph would end in a CPU partition, with a copy out of the
/// accelerator in the middle of the frame anyway. Decoding in Rust costs next to nothing:
/// the box of an anchor is only worked out once one of its class scores passes the
/// threshold. Returns the output chosen when it is not the graph's own.
pub fn select_output(g: &mut onnx::Graph, output: Option<&str>) -> Result<Option<String>, String> {
    let cut = match output {
        Some(o) => Some(o.to_string()),
        None => tail_input(g),
    };
    if let Some(o) = &cut {
        let known = g.inputs.iter().any(|(n, _)| n == o) || g.nodes.iter().any(|n| n.output.contains(o));
        if !known {
            return Err(format!("the graph has no tensor {o}"));
        }
        g.outputs = vec![o.clone()];
    }
    // Only the nodes the outputs need.
    let mut need: HashSet<String> = g.outputs.iter().cloned().collect();
    let mut keep = vec![false; g.nodes.len()];
    for (i, n) in g.nodes.iter().enumerate().rev() {
        if n.output.iter().any(|o| need.contains(o)) {
            keep[i] = true;
            need.extend(n.input.iter().cloned());
        }
    }
    let mut k = keep.into_iter();
    g.nodes.retain(|_| k.next().unwrap_or(false));
    Ok(cut)
}

/// Whether `n` is the Softmax of a DFL box decoder: its result is weighted by the bin
/// numbers 0, 1, 2, ... (a Mul, or a Conv as in Ultralytics' exports).
fn is_dfl_softmax(g: &onnx::Graph, n: &NodeProto) -> bool {
    let arange = |name: &String| g.consts.get(name).is_some_and(|c| c.as_f32().len() >= 2 && c.as_f32().iter().enumerate().all(|(i, &v)| v == i as f32));
    n.op_type == "Softmax"
        && g.nodes.iter().any(|m| matches!(m.op_type.as_str(), "Mul" | "Conv") && m.input.contains(&n.output[0]) && m.input.iter().any(arange))
}

/// The input of a post-processing tail (see `select_output`): the last single output of a
/// node before the tail's first op that the rest of the graph only reads (with constants
/// and its own results).
fn tail_input(g: &onnx::Graph) -> Option<String> {
    let first = g.nodes.iter().position(|n| SELECTION_OPS.contains(&n.op_type.as_str()) || is_dfl_softmax(g, n))?;
    (0..first).rev().find_map(|j| {
        let [x] = &g.nodes[j].output[..] else { return None };
        let rest = &g.nodes[j + 1..];
        let later: HashSet<&str> = rest.iter().flat_map(|n| n.output.iter().map(String::as_str)).collect();
        let only_x = rest.iter().all(|n| n.input.iter().all(|i| i.is_empty() || i == x || g.consts.contains_key(i) || later.contains(i.as_str())));
        only_x.then(|| x.clone())
    })
}

/// Converts a parsed ONNX graph (static shapes: see `set_input_size`). 4-D inputs become
/// NHWC tensors of the TFLite graph (the runtime transposes the caller's NCHW input).
/// Outputs come out as the graph stores them, without a last TRANSPOSE to ONNX's order:
/// an image NHWC, a detector head flattened from NHWC images anchors first ([1, anchors,
/// channels] for ONNX's [1, channels, anchors]). Moving 1-2 MB once more per frame on
/// the accelerator is a cost for nothing when the caller can read either order; the
/// output's shape says which it is. Also returns each output's layout (stored axis i is
/// ONNX axis `layout[i]`).
pub fn convert(src: &onnx::Graph) -> Result<(Graph, Vec<Vec<usize>>), String> {
    if src.inputs.is_empty() || src.outputs.is_empty() {
        return Err(format!("the graph has {} inputs and {} outputs: nothing to run", src.inputs.len(), src.outputs.len()));
    }
    let values = src.consts.iter().map(|(k, v)| (k.clone(), Value::Const(v.clone()))).collect();
    let mut c = Converter { src, g: Graph::default(), values, relaid: HashMap::new() };
    for (name, shape) in &src.inputs {
        let layout = if shape.len() == 4 { nhwc() } else { plain(shape.len()) };
        let t = c.g.add_tensor(name, stored_shape(shape, &layout), Dtype::F32, None);
        c.g.inputs.push(t);
        c.values.insert(name.clone(), Value::Dyn(Dyn { t, layout, shape: shape.clone() }));
    }
    for n in &src.nodes {
        c.node(n).map_err(|e| format!("{} ({}): {e}", n.name, n.op_type))?;
    }
    let mut layouts = Vec::new();
    for name in &src.outputs {
        let d = c.dyn_of(name).map_err(|e| format!("output {name}: {e}"))?;
        let t = d.t;
        layouts.push(d.layout);
        if c.g.inputs.contains(&t) || c.g.outputs.contains(&t) {
            return Err(format!("output {name} is an input or another output"));
        }
        c.g.tensors[t].name = name.clone();
        c.g.outputs.push(t);
    }
    Ok((prune(c.g), layouts))
}

/// Drops the nodes nothing needs and the tensors nothing uses.
fn prune(g: Graph) -> Graph {
    let mut need: HashSet<usize> = g.outputs.iter().copied().collect();
    let mut keep = vec![false; g.nodes.len()];
    for (i, n) in g.nodes.iter().enumerate().rev() {
        if n.outputs.iter().any(|o| need.contains(o)) {
            keep[i] = true;
            need.extend(n.inputs.iter().copied());
        }
    }
    let nodes: Vec<_> = g.nodes.into_iter().zip(keep).filter(|(_, k)| *k).map(|(n, _)| n).collect();
    let mut used = vec![false; g.tensors.len()];
    for &t in g.inputs.iter().chain(&g.outputs).chain(nodes.iter().flat_map(|n| n.inputs.iter().chain(&n.outputs))) {
        used[t] = true;
    }
    let mut remap = vec![usize::MAX; g.tensors.len()];
    let mut tensors = Vec::new();
    for (i, t) in g.tensors.into_iter().enumerate() {
        if used[i] {
            remap[i] = tensors.len();
            tensors.push(t);
        }
    }
    let r = |v: &[usize]| v.iter().map(|&t| remap[t]).collect::<Vec<_>>();
    Graph {
        nodes: nodes.iter().map(|n| crate::ir::Node { op: n.op.clone(), inputs: r(&n.inputs), outputs: r(&n.outputs) }).collect(),
        inputs: r(&g.inputs),
        outputs: r(&g.outputs),
        tensors,
    }
}

impl Converter<'_> {
    fn value(&self, name: &str) -> Result<&Value, String> {
        self.values.get(name).ok_or_else(|| format!("unknown value {name}"))
    }
    fn dyn_of(&self, name: &str) -> Result<Dyn, String> {
        match self.value(name)? {
            Value::Dyn(d) => Ok(d.clone()),
            Value::Const(_) => Err(format!("{name} is a constant here, which is not supported")),
        }
    }
    fn const_of(&self, name: &str) -> Result<&Const, String> {
        match self.value(name)? {
            Value::Const(c) => Ok(c),
            Value::Dyn(_) => Err(format!("{name} must be a constant")),
        }
    }
    /// An optional constant input (absent or empty name: None).
    fn opt_const(&self, n: &NodeProto, i: usize) -> Result<Option<&Const>, String> {
        match n.input.get(i) {
            Some(name) if !name.is_empty() => Ok(Some(self.const_of(name)?)),
            _ => Ok(None),
        }
    }
    fn shape_of(&self, name: &str) -> Result<Vec<usize>, String> {
        Ok(match self.value(name)? {
            Value::Const(c) => c.shape.clone(),
            Value::Dyn(d) => d.shape.clone(),
        })
    }

    /// The tensor of `d` in layout `want`, through a TRANSPOSE if it is stored otherwise.
    fn relayout(&mut self, d: &Dyn, want: &[usize]) -> Result<usize, String> {
        if d.layout == want {
            return Ok(d.t);
        }
        if want.len() != d.shape.len() {
            return Err(format!("a {}-D value cannot be stored as {want:?}", d.shape.len()));
        }
        if let Some(&t) = self.relaid.get(&(d.t, want.to_vec())) {
            return Ok(t);
        }
        // Stored axis i of the result is stored axis perm[i] of the value.
        let perm: Vec<usize> = want.iter().map(|&a| stored_axis(a, &d.layout)).collect();
        let suffix = if is_plain(want) { "onnx".to_string() } else { format!("{want:?}") };
        let name = format!("{}/{suffix}", self.g.tensors[d.t].name);
        let t = self.g.add_tensor(&name, stored_shape(&d.shape, want), Dtype::F32, None);
        let p = self.g.ints(&format!("{name}/perm"), &perm);
        self.g.node(Op::Transpose, vec![d.t, p], vec![t]);
        self.relaid.insert((d.t, want.to_vec()), t);
        Ok(t)
    }

    /// A new value computed by the graph, named after the ONNX output.
    fn output(&mut self, name: &str, shape: Vec<usize>, layout: Layout) -> usize {
        let t = self.g.add_tensor(name, stored_shape(&shape, &layout), Dtype::F32, None);
        self.values.insert(name.to_string(), Value::Dyn(Dyn { t, layout, shape }));
        t
    }

    /// A constant as a float tensor in `layout`. Unless that is ONNX's order, it is first
    /// given the layout's rank (leading 1s, as broadcasting does), then permuted. Leading
    /// 1s are dropped again when `drop_ones` (broadcast operands), so a per-channel
    /// constant ends up as [C], the form TFLite's (and the GPU delegate's) broadcasting
    /// handles best.
    fn const_tensor(&mut self, name: &str, c: &Const, layout: &[usize], drop_ones: bool) -> Result<usize, String> {
        let mut shape = c.shape.clone();
        let mut v = c.as_f32();
        if !is_plain(layout) {
            if shape.len() > layout.len() {
                return Err(format!("constant {name} {shape:?} cannot be broadcast to a {}-D value", layout.len()));
            }
            while shape.len() < layout.len() {
                shape.insert(0, 1);
            }
            (v, shape) = nd::transpose(&v, &shape, layout);
        }
        if drop_ones {
            while shape.first() == Some(&1) {
                shape.remove(0);
            }
        }
        Ok(self.g.const_f32(name, shape, v))
    }

    fn node(&mut self, n: &NodeProto) -> Result<(), String> {
        // The inputs every op below reads without asking (a damaged or hand-made graph may
        // leave them out: an error, not an index out of bounds).
        let needed = match n.op_type.as_str() {
            "Conv" | "Add" | "Sub" | "Mul" | "Div" | "MatMul" | "Reshape" | "Gather" => 2,
            _ => 1,
        };
        if n.input.len() < needed || n.input.iter().all(|i| i.is_empty()) {
            return Err(format!("{} input(s), {needed} needed", n.input.len()));
        }
        if let Some(outs) = self.fold(n)? {
            for (name, c) in n.output.iter().zip(outs) {
                self.values.insert(name.clone(), Value::Const(c));
            }
            return Ok(());
        }
        let out = n.output.first().ok_or("node has no output")?.clone();
        match n.op_type.as_str() {
            "Identity" | "Dropout" => {
                let d = self.dyn_of(&n.input[0])?;
                self.values.insert(out, Value::Dyn(d));
            }
            "Conv" => self.conv(n)?,
            "MaxPool" => self.pool(n, false)?,
            "AveragePool" => self.pool(n, true)?,
            "Sigmoid" => {
                let x = self.dyn_of(&n.input[0])?;
                let y = self.output(&out, x.shape.clone(), x.layout.clone());
                self.g.node(Op::Logistic, vec![x.t], vec![y]);
            }
            "Add" => self.binary(n, Op::Add)?,
            "Sub" => self.binary(n, Op::Sub)?,
            "Mul" => self.binary(n, Op::Mul)?,
            "Div" => self.binary(n, Op::Div)?,
            "Concat" => self.concat(n)?,
            "Split" => self.split(n)?,
            "Slice" => self.slice(n)?,
            "Resize" | "Upsample" => self.resize(n)?,
            "Reshape" | "Flatten" | "Squeeze" | "Unsqueeze" => self.reshape(n)?,
            "Transpose" => self.transpose(n)?,
            "MatMul" => self.matmul(n)?,
            "Softmax" => self.softmax(n)?,
            op => return Err(format!("the ONNX op {op} is not supported")),
        }
        Ok(())
    }

    fn binary(&mut self, n: &NodeProto, op: Op) -> Result<(), String> {
        let out_shape = nd::broadcast_shape(&self.shape_of(&n.input[0])?, &self.shape_of(&n.input[1])?)?;
        let r = out_shape.len();
        // The layout of a computed operand of the result's rank, an image's if there is one
        // (the next op is likely a convolution).
        let layouts: Vec<Layout> = n.input[..2]
            .iter()
            .filter_map(|i| match self.values.get(i) {
                Some(Value::Dyn(d)) if d.shape.len() == r => Some(d.layout.clone()),
                _ => None,
            })
            .collect();
        let layout = layouts.iter().find(|l| !is_plain(l)).or(layouts.first()).cloned().unwrap_or_else(|| plain(r));
        let mut ins = Vec::new();
        for (i, name) in n.input[..2].iter().enumerate() {
            let other_rank = self.shape_of(&n.input[1 - i])?.len();
            let t = match self.value(name)? {
                Value::Dyn(d) => {
                    let d = d.clone();
                    if d.shape.len() == r {
                        self.relayout(&d, &layout)?
                    } else if is_plain(&layout) {
                        self.relayout(&d, &plain(d.shape.len()))?
                    } else {
                        return Err(format!("cannot broadcast {:?} against a value stored as {layout:?}", d.shape));
                    }
                }
                Value::Const(c) => {
                    // Dropping leading 1s keeps the result's shape only if the other operand
                    // has at least this rank.
                    let c = c.clone();
                    self.const_tensor(name, &c, &layout, other_rank >= c.shape.len())?
                }
            };
            ins.push(t);
        }
        let y = self.output(&n.output[0], out_shape, layout);
        self.g.node(op, ins, vec![y]);
        Ok(())
    }

    /// ONNX pads -> TFLite padding: SAME or VALID when they are the same thing, else an
    /// explicit PAD (zeros) and VALID. Returns the padding, the explicit pads
    /// [top, left, bottom, right] (zeros when none are needed) and the output size.
    fn padding(n: &NodeProto, input: [usize; 2], kernel: [usize; 2], stride: [usize; 2]) -> Result<(Padding, [usize; 4], [usize; 2]), String> {
        let same = |i: usize| {
            let out = input[i].div_ceil(stride[i]);
            let total = ((out - 1) * stride[i] + kernel[i]).saturating_sub(input[i]);
            (total / 2, total - total / 2, out)
        };
        let pads: [usize; 4] = match n.string("auto_pad", "NOTSET").as_str() {
            "NOTSET" => match n.ints("pads") {
                Some(p) if p.len() == 4 => {
                    if p.iter().any(|&x| x < 0) {
                        return Err("negative pads".into());
                    }
                    [p[0] as usize, p[1] as usize, p[2] as usize, p[3] as usize]
                }
                Some(p) if !p.is_empty() => return Err(format!("pads {p:?} are not 2-D")),
                _ => [0; 4],
            },
            "VALID" => [0; 4],
            "SAME_UPPER" => {
                let (h, w) = (same(0), same(1));
                [h.0, w.0, h.1, w.1]
            }
            "SAME_LOWER" => {
                let (h, w) = (same(0), same(1));
                [h.1, w.1, h.0, w.0]
            }
            p => return Err(format!("auto_pad {p} is not supported")),
        };
        let out = |i: usize| -> Result<usize, String> {
            let padded = input[i] + pads[i] + pads[i + 2];
            if padded < kernel[i] {
                return Err("kernel larger than the padded input".into());
            }
            Ok((padded - kernel[i]) / stride[i] + 1)
        };
        let out = [out(0)?, out(1)?];
        if pads == [0; 4] {
            return Ok((Padding::Valid, [0; 4], out));
        }
        let (h, w) = (same(0), same(1));
        if [h.0, w.0, h.1, w.1] == pads && out == [h.2, w.2] {
            return Ok((Padding::Same, [0; 4], out));
        }
        Ok((Padding::Valid, pads, out))
    }

    fn kernel_attrs(n: &NodeProto) -> Result<[usize; 2], String> {
        let s = n.ints("strides").unwrap_or_else(|| vec![1, 1]);
        if n.ints("dilations").is_some_and(|d| d.iter().any(|&d| d != 1)) {
            return Err("dilated kernels are not supported".into());
        }
        match s[..] {
            [h, w] if h > 0 && w > 0 => Ok([h as usize, w as usize]),
            _ => Err(format!("strides {s:?} are not 2-D")),
        }
    }

    fn conv(&mut self, n: &NodeProto) -> Result<(), String> {
        let x = self.dyn_of(&n.input[0])?;
        let w = self.const_of(&n.input[1])?.clone();
        let [o, ig, kh, kw] = w.shape[..] else {
            return Err(format!("weights {:?} are not 2-D convolution weights", w.shape));
        };
        if x.shape.len() != 4 {
            return Err(format!("input {:?} is not an image", x.shape));
        }
        let c = x.shape[1];
        let bias = match self.opt_const(n, 2)? {
            Some(b) => b.as_f32(),
            None => vec![0.0; o],
        };
        if bias.len() != o {
            return Err(format!("{} biases for {o} output channels", bias.len()));
        }
        let stride = Self::kernel_attrs(n)?;
        let (padding, pads, [oh, ow]) = Self::padding(n, [x.shape[2], x.shape[3]], [kh, kw], stride)?;
        let group = n.int("group", 1) as usize;
        let wv = w.as_f32();
        let name = &n.input[1];
        let (op, wt) = if group == 1 && ig == c {
            // ONNX [O, I, kh, kw] -> TFLite [O, kh, kw, I]
            let (v, s) = nd::transpose(&wv, &w.shape, &[0, 2, 3, 1]);
            (Op::Conv2d { stride, padding }, self.g.const_f32(name, s, v))
        } else if group == c && ig == 1 && o % c == 0 {
            // Depthwise: ONNX output channel o reads input channel o / m, as TFLite's does.
            // ONNX [C*m, 1, kh, kw] -> TFLite [1, kh, kw, C*m]
            let (v, s) = nd::transpose(&wv, &w.shape, &[1, 2, 3, 0]);
            (Op::DepthwiseConv2d { stride, padding, multiplier: o / c }, self.g.const_f32(name, s, v))
        } else if group > 1 && c % group == 0 && ig == c / group && o % group == 0 {
            // Grouped, not depthwise (LibreYOLO9t's box branch: 64 channels in 4 groups).
            // TFLite's CONV_2D only takes groups in recent kernels, NNAPI's CONV_2D never
            // (it has a separate GROUPED_CONV_2D) and the GPU delegate depends on its
            // version. So the weights become one dense filter, zero between the groups: a
            // plain convolution every delegate runs, at `group` times this layer's
            // arithmetic, rather than SPLIT + `group` convolutions + CONCATENATION (more
            // ops to launch, and more memory traffic).
            let (og, k) = (o / group, kh * kw);
            let mut dense = vec![0f32; o * c * k];
            for oc in 0..o {
                let first = oc / og * ig;
                dense[(oc * c + first) * k..][..ig * k].copy_from_slice(&wv[oc * ig * k..][..ig * k]);
            }
            let (v, s) = nd::transpose(&dense, &[o, c, kh, kw], &[0, 2, 3, 1]);
            (Op::Conv2d { stride, padding }, self.g.const_f32(name, s, v))
        } else {
            return Err(format!("group {group} with {c} input channels and weights {:?} is not supported", w.shape));
        };
        let b = self.g.const_f32(&format!("{name}/bias"), vec![o], bias);
        let mut xt = self.relayout(&x, &nhwc())?;
        if pads != [0; 4] {
            xt = self.pad(xt, &x.shape, pads)?;
        }
        let y = self.output(&n.output[0], vec![x.shape[0], o, oh, ow], nhwc());
        self.g.node(op, vec![xt, wt, b], vec![y]);
        Ok(())
    }

    /// Zero padding of an NHWC image (`shape` is its NCHW shape) by [top, left, bottom, right].
    fn pad(&mut self, xt: usize, shape: &[usize], [t, l, b, r]: [usize; 4]) -> Result<usize, String> {
        let name = format!("{}/pad", self.g.tensors[xt].name);
        let p = self.g.const_i32(&format!("{name}/paddings"), vec![4, 2], [0, 0, t, b, l, r, 0, 0].map(|v| v as i32).to_vec());
        let out = vec![shape[0], shape[2] + t + b, shape[3] + l + r, shape[1]];
        let y = self.g.add_tensor(&name, out, Dtype::F32, None);
        self.g.node(Op::Pad, vec![xt, p], vec![y]);
        Ok(y)
    }

    fn pool(&mut self, n: &NodeProto, avg: bool) -> Result<(), String> {
        let x = self.dyn_of(&n.input[0])?;
        let k = n.ints("kernel_shape").ok_or("no kernel_shape")?;
        let [kh, kw] = k[..] else { return Err(format!("kernel {k:?} is not 2-D")) };
        let filter = [kh as usize, kw as usize];
        let stride = Self::kernel_attrs(n)?;
        if n.int("storage_order", 0) != 0 || n.output.len() > 1 {
            return Err("MaxPool indices are not supported".into());
        }
        let (padding, pads, out) = Self::padding(n, [x.shape[2], x.shape[3]], filter, stride)?;
        if pads != [0; 4] {
            // Zero padding would change the maximum of negative values, and the mean.
            return Err(format!("pads {pads:?} are neither SAME nor VALID"));
        }
        if avg && padding == Padding::Same && n.int("count_include_pad", 0) != 0 {
            // TFLite leaves the padding out of the mean.
            return Err("count_include_pad with padding is not supported".into());
        }
        if n.int("ceil_mode", 0) != 0 {
            return Err("ceil_mode is not supported".into());
        }
        let xt = self.relayout(&x, &nhwc())?;
        let y = self.output(&n.output[0], vec![x.shape[0], x.shape[1], out[0], out[1]], nhwc());
        let op = if avg { Op::AvgPool2d { stride, filter, padding } } else { Op::MaxPool2d { stride, filter, padding } };
        self.g.node(op, vec![xt], vec![y]);
        Ok(())
    }

    fn concat(&mut self, n: &NodeProto) -> Result<(), String> {
        let ins: Vec<&String> = n.input.iter().filter(|s| !s.is_empty()).collect();
        let rank = self.shape_of(ins[0])?.len();
        let axis = norm_axis(n.int("axis", 0), rank)?;
        // The layout of the first computed input.
        let layout = ins
            .iter()
            .find_map(|i| match self.values.get(*i) {
                Some(Value::Dyn(d)) => Some(d.layout.clone()),
                _ => None,
            })
            .unwrap_or_else(|| plain(rank));
        let mut ts = Vec::new();
        let mut shape = self.shape_of(ins[0])?;
        shape[axis] = 0;
        for name in ins {
            let s = self.shape_of(name)?;
            if s.len() != rank || (0..rank).any(|d| d != axis && s[d] != shape[d]) {
                return Err(format!("shapes {s:?} and {shape:?} do not join on axis {axis}"));
            }
            shape[axis] += s[axis];
            let t = match self.value(name)? {
                Value::Dyn(d) => {
                    let d = d.clone();
                    self.relayout(&d, &layout)?
                }
                Value::Const(c) => {
                    let c = c.clone();
                    self.const_tensor(name, &c, &layout, false)?
                }
            };
            ts.push(t);
        }
        let axis = stored_axis(axis, &layout);
        let y = self.output(&n.output[0], shape, layout);
        self.g.node(Op::Concat { axis }, ts, vec![y]);
        Ok(())
    }

    fn split(&mut self, n: &NodeProto) -> Result<(), String> {
        let x = self.dyn_of(&n.input[0])?;
        let axis = norm_axis(n.int("axis", 0), x.shape.len())?;
        let dim = x.shape[axis];
        let parts = n.output.len();
        let sizes: Vec<i64> = match (self.opt_const(n, 1)?, n.ints("split")) {
            (Some(c), _) => c.as_i64()?,
            (None, Some(s)) => s,
            (None, None) if dim % parts == 0 => vec![(dim / parts) as i64; parts],
            _ => return Err(format!("{dim} does not split into {parts} equal parts")),
        };
        if sizes.len() != parts || sizes.iter().any(|&s| s <= 0) || sizes.iter().sum::<i64>() != dim as i64 {
            return Err(format!("split sizes {sizes:?} do not fit {dim}"));
        }
        let sizes: Vec<usize> = sizes.iter().map(|&s| s as usize).collect();
        let ax = stored_axis(axis, &x.layout);
        let stored = stored_shape(&x.shape, &x.layout);
        let equal = sizes.iter().all(|&s| s == sizes[0]);
        let at = self.g.const_i32(&format!("{}/axis", n.output[0]), vec![], vec![ax as i32]);
        let mut ys = Vec::new();
        let mut begin = 0;
        for (name, &s) in n.output.iter().zip(&sizes) {
            let mut shape = x.shape.clone();
            shape[axis] = s;
            let y = self.output(name, shape, x.layout.clone());
            if !equal {
                // Unequal parts as one STRIDED_SLICE each rather than SPLIT_V, which
                // NNAPI (and so the NNAPI delegate) does not have.
                let (mut b, mut e) = (vec![0; stored.len()], stored.clone());
                (b[ax], e[ax]) = (begin, begin + s);
                let bt = self.g.ints(&format!("{name}/begin"), &b);
                let et = self.g.ints(&format!("{name}/end"), &e);
                let st = self.g.ints(&format!("{name}/strides"), &vec![1; stored.len()]);
                self.g.node(Op::StridedSlice, vec![x.t, bt, et, st], vec![y]);
            }
            begin += s;
            ys.push(y);
        }
        if equal {
            self.g.node(Op::Split { num: parts }, vec![at, x.t], ys);
        }
        Ok(())
    }

    fn slice(&mut self, n: &NodeProto) -> Result<(), String> {
        let x = self.dyn_of(&n.input[0])?;
        let r = x.shape.len();
        let get = |c: Option<&Const>, attr: &str| -> Result<Option<Vec<i64>>, String> {
            match c {
                Some(c) => Ok(Some(c.as_i64()?)),
                None => Ok(n.ints(attr)),
            }
        };
        let starts = get(self.opt_const(n, 1)?, "starts")?.ok_or("no starts")?;
        let ends = get(self.opt_const(n, 2)?, "ends")?.ok_or("no ends")?;
        let axes = get(self.opt_const(n, 3)?, "axes")?.unwrap_or_else(|| (0..starts.len() as i64).collect());
        let steps = self.opt_const(n, 4)?.map(|c| c.as_i64()).transpose()?.unwrap_or_else(|| vec![1; starts.len()]);
        slice_lengths(&starts, &ends, &axes, &steps)?;
        let (mut begin, mut end, mut stride) = ((0..r).map(|_| 0).collect::<Vec<i64>>(), x.shape.iter().map(|&d| d as i64).collect::<Vec<_>>(), vec![1i64; r]);
        let mut shape = x.shape.clone();
        for (i, &a) in axes.iter().enumerate() {
            let a = norm_axis(a, r)?;
            let d = x.shape[a] as i64;
            if steps[i] <= 0 {
                return Err("only positive Slice steps are supported".into());
            }
            let clamp = |v: i64| if v < 0 { (v + d).max(0) } else { v.min(d) };
            let (s, e) = (clamp(starts[i]), clamp(ends[i]));
            let count = if e > s { (e - s + steps[i] - 1) / steps[i] } else { 0 };
            (begin[a], end[a], stride[a]) = (s, s + (count - 1).max(0) * steps[i] + 1, steps[i]);
            if count == 0 {
                return Err("empty Slice".into());
            }
            shape[a] = count as usize;
        }
        // In the stored order.
        let st = |v: &[i64]| -> Vec<i32> { x.layout.iter().map(|&a| v[a] as i32).collect() };
        let base = &n.output[0];
        let bt = self.g.const_i32(&format!("{base}/begin"), vec![r], st(&begin));
        let et = self.g.const_i32(&format!("{base}/end"), vec![r], st(&end));
        let ct = self.g.const_i32(&format!("{base}/strides"), vec![r], st(&stride));
        let y = self.output(base, shape, x.layout.clone());
        self.g.node(Op::StridedSlice, vec![x.t, bt, et, ct], vec![y]);
        Ok(())
    }

    fn resize(&mut self, n: &NodeProto) -> Result<(), String> {
        let x = self.dyn_of(&n.input[0])?;
        if x.shape.len() != 4 {
            return Err(format!("only images can be resized, not {:?}", x.shape));
        }
        let mode = n.string("mode", "nearest");
        let coord = n.string("coordinate_transformation_mode", if n.op_type == "Upsample" || self.src.opset < 11 { "asymmetric" } else { "half_pixel" });
        let nearest = n.string("nearest_mode", "round_prefer_floor");
        // TFLite's RESIZE_NEAREST_NEIGHBOR (no align_corners, no half_pixel_centers) reads
        // in = floor(out * in_size / out_size): ONNX's asymmetric + floor when the scale is
        // exactly out_size / in_size.
        if mode != "nearest" || coord != "asymmetric" || (nearest != "floor" && self.src.opset >= 11) {
            return Err(format!("Resize {mode}/{coord}/{nearest} is not supported (only nearest/asymmetric/floor)"));
        }
        let scales_at = if n.op_type == "Upsample" || self.src.opset < 11 { 1 } else { 2 };
        let scales = self.opt_const(n, scales_at)?.filter(|c| c.len() > 0).map(|c| c.as_f32());
        let sizes = self.opt_const(n, 3)?.filter(|c| c.len() > 0).map(|c| c.as_i64()).transpose()?;
        let out: Vec<usize> = match (sizes, scales) {
            (Some(s), _) => s.iter().map(|&v| v as usize).collect(),
            (None, Some(sc)) => {
                let out: Vec<usize> = x.shape.iter().zip(&sc).map(|(&d, &s)| (d as f32 * s).floor() as usize).collect();
                if out.iter().zip(&x.shape).zip(&sc).any(|((&o, &d), &s)| o as f32 / d as f32 != s) {
                    return Err(format!("scales {sc:?} are not whole output sizes"));
                }
                out
            }
            _ => return Err("Resize without scales or sizes".into()),
        };
        if out.len() != 4 || out[0] != x.shape[0] || out[1] != x.shape[1] {
            return Err(format!("only H and W can be resized ({:?} -> {out:?})", x.shape));
        }
        let xt = self.relayout(&x, &nhwc())?;
        let st = self.g.ints(&format!("{}/size", n.output[0]), &out[2..]);
        let y = self.output(&n.output[0], out, nhwc());
        self.g.node(Op::ResizeNearest, vec![xt, st], vec![y]);
        Ok(())
    }

    /// Reshape and the ops that are one (Flatten, Squeeze, Unsqueeze).
    fn reshape(&mut self, n: &NodeProto) -> Result<(), String> {
        let x = self.dyn_of(&n.input[0])?;
        let shape = self.reshaped(n, &x.shape)?;
        if shape.iter().product::<usize>() != x.shape.iter().product::<usize>() {
            return Err(format!("cannot reshape {:?} to {shape:?}", x.shape));
        }
        let (xt, layout) = match merged_layout(&x.shape, &shape, &x.layout) {
            Some(layout) => (x.t, layout),
            None => (self.relayout(&x, &plain(x.shape.len()))?, plain(shape.len())),
        };
        let st = self.g.ints(&format!("{}/shape", n.output[0]), &stored_shape(&shape, &layout));
        let y = self.output(&n.output[0], shape, layout);
        self.g.node(Op::Reshape, vec![xt, st], vec![y]);
        Ok(())
    }

    /// The output shape of a Reshape-like node on an input of shape `x`.
    fn reshaped(&self, n: &NodeProto, x: &[usize]) -> Result<Vec<usize>, String> {
        let total: usize = x.iter().product();
        // Squeeze/Unsqueeze axes (an input from opset 13, an attribute before), sorted.
        let axes = |rank: usize| -> Result<Vec<usize>, String> {
            let a = match self.opt_const(n, 1)? {
                Some(c) => c.as_i64()?,
                None => n.ints("axes").unwrap_or_default(),
            };
            let mut a = a.iter().map(|&a| norm_axis(a, rank)).collect::<Result<Vec<_>, _>>()?;
            a.sort();
            Ok(a)
        };
        let axes_count = match self.opt_const(n, 1)? {
            Some(c) => c.len(),
            None => n.ints("axes").map(|a| a.len()).unwrap_or(0),
        };
        match n.op_type.as_str() {
            "Reshape" => {
                let want = self.const_of(&n.input[1])?.as_i64()?;
                let allow_zero = n.int("allowzero", 0) != 0;
                let mut s: Vec<i64> = want.iter().enumerate().map(|(i, &v)| if v == 0 && !allow_zero { x.get(i).map(|&d| d as i64).unwrap_or(0) } else { v }).collect();
                if let Some(i) = s.iter().position(|&v| v == -1) {
                    let known: i64 = s.iter().filter(|&&v| v != -1).product();
                    if known == 0 || total as i64 % known != 0 {
                        return Err(format!("cannot infer -1 in {want:?} for {x:?}"));
                    }
                    s[i] = total as i64 / known;
                }
                if s.iter().any(|&v| v < 0) {
                    return Err(format!("bad shape {want:?}"));
                }
                Ok(s.iter().map(|&v| v as usize).collect())
            }
            "Flatten" => {
                // axis is in [-r, r]: a negative one counts from the rank (-1 is r - 1), not
                // from r + 1 as norm_axis(_, r + 1) would.
                let r = x.len() as i64;
                let a = n.int("axis", 1);
                let a = if a < 0 { a + r + 1 } else { a };
                if !(0..=r).contains(&a) {
                    return Err(format!("Flatten axis {} out of range for rank {r}", n.int("axis", 1)));
                }
                let a = a as usize;
                Ok(vec![x[..a].iter().product(), x[a..].iter().product()])
            }
            "Squeeze" => {
                let a = axes(x.len())?;
                Ok(x.iter().enumerate().filter(|(i, &d)| if a.is_empty() { d != 1 } else { !a.contains(i) }).map(|(_, &d)| d).collect())
            }
            "Unsqueeze" => {
                let a = axes(x.len() + axes_count)?;
                let mut s = x.to_vec();
                for &i in &a {
                    s.insert(i, 1);
                }
                Ok(s)
            }
            op => Err(format!("{op} is not a reshape")),
        }
    }

    fn transpose(&mut self, n: &NodeProto) -> Result<(), String> {
        let x = self.dyn_of(&n.input[0])?;
        let r = x.shape.len();
        let perm = perm(n, r)?;
        let shape: Vec<usize> = perm.iter().map(|&p| x.shape[p]).collect();
        // No op: the same tensor, with ONNX axis a of the input being axis inverse[a] of
        // the output. A TRANSPOSE is made where (if) an op needs another layout.
        let mut inverse = vec![0; r];
        for (i, &p) in perm.iter().enumerate() {
            inverse[p] = i;
        }
        let layout = x.layout.iter().map(|&a| inverse[a]).collect();
        self.values.insert(n.output[0].clone(), Value::Dyn(Dyn { t: x.t, layout, shape }));
        Ok(())
    }

    fn matmul(&mut self, n: &NodeProto) -> Result<(), String> {
        let (sa, sb) = (self.shape_of(&n.input[0])?, self.shape_of(&n.input[1])?);
        if sa.len() < 2 || sa.len() != sb.len() || sa[sa.len() - 1] != sb[sb.len() - 2] {
            return Err(format!("MatMul of {sa:?} and {sb:?} is not supported"));
        }
        let r = sa.len();
        let mut shape = nd::broadcast_shape(&sa[..r - 2], &sb[..r - 2])?;
        shape.extend([sa[r - 2], sb[r - 1]]);
        let mut ins = Vec::new();
        for name in &n.input[..2] {
            ins.push(match self.value(name)? {
                Value::Dyn(d) => {
                    let d = d.clone();
                    self.relayout(&d, &plain(r))?
                }
                Value::Const(c) => {
                    let c = c.clone();
                    self.const_tensor(name, &c, &plain(r), false)?
                }
            });
        }
        let y = self.output(&n.output[0], shape, plain(r));
        self.g.node(Op::BatchMatMul, ins, vec![y]);
        Ok(())
    }

    fn softmax(&mut self, n: &NodeProto) -> Result<(), String> {
        let x = self.dyn_of(&n.input[0])?;
        let r = x.shape.len();
        let axis = norm_axis(n.int("axis", if self.src.opset >= 13 { -1 } else { 1 }), r)?;
        // Before opset 13 Softmax works on the input flattened at `axis`: the same thing
        // only for the last axis.
        if self.src.opset < 13 && axis != r - 1 {
            return Err("Softmax (opset < 13) over more than the last axis".into());
        }
        // TFLite's SOFTMAX works on the last stored axis.
        let layout = if stored_axis(axis, &x.layout) == r - 1 {
            x.layout.clone()
        } else if axis == r - 1 {
            plain(r)
        } else {
            return Err(format!("Softmax over axis {axis} of {:?} is not supported", x.shape));
        };
        let xt = self.relayout(&x, &layout)?;
        let y = self.output(&n.output[0], x.shape.clone(), layout);
        self.g.node(Op::Softmax, vec![xt], vec![y]);
        Ok(())
    }

    /// Evaluates a node whose inputs are all constants (and Shape, which needs only the
    /// shape). None: the node is not foldable and becomes part of the graph.
    fn fold(&self, n: &NodeProto) -> Result<Option<Vec<Const>>, String> {
        if n.op_type == "Shape" {
            let s = self.shape_of(&n.input[0])?;
            let r = s.len() as i64;
            let clampi = |v: i64| (if v < 0 { v + r } else { v }).clamp(0, r) as usize;
            let (a, b) = (clampi(n.int("start", 0)), clampi(n.int("end", r)));
            let v: Vec<i64> = s[a..b.max(a)].iter().map(|&d| d as i64).collect();
            return Ok(Some(vec![Const::i64(vec![v.len()], v)]));
        }
        let ins: Vec<Option<&Const>> = n.input.iter().map(|i| if i.is_empty() { None } else { self.values.get(i).and_then(|v| if let Value::Const(c) = v { Some(c) } else { None }) }).collect();
        let all_const = n.input.iter().zip(&ins).all(|(name, c)| name.is_empty() || c.is_some());
        if !all_const || ins.first().is_none_or(|c| c.is_none()) {
            return Ok(None);
        }
        let x = ins[0].unwrap();
        let int = matches!(x.data, onnx::Data::I64(_));
        let make = |shape: Vec<usize>, v: Vec<f64>, int: bool| if int { Const::i64(shape, v.iter().map(|&x| x as i64).collect()) } else { Const::f32(shape, v.iter().map(|&x| x as f32).collect()) };
        let vals = |c: &Const| -> Vec<f64> {
            match &c.data {
                onnx::Data::F32(v) => v.iter().map(|&x| x as f64).collect(),
                onnx::Data::I64(v) => v.iter().map(|&x| x as f64).collect(),
            }
        };
        let out = match n.op_type.as_str() {
            "Identity" => x.clone(),
            "Cast" => match n.int("to", 1) {
                1 | 10 | 11 => Const::f32(x.shape.clone(), x.as_f32()),
                6 | 7 | 2 | 3 | 5 | 12 | 13 => make(x.shape.clone(), vals(x).iter().map(|v| v.trunc()).collect(), true),
                9 => make(x.shape.clone(), vals(x).iter().map(|&v| (v != 0.0) as i64 as f64).collect(), true),
                t => return Err(format!("Cast to type {t} is not supported")),
            },
            "Add" | "Sub" | "Mul" | "Div" => {
                let y = ins.get(1).copied().flatten().ok_or("missing operand")?;
                let int = int && matches!(y.data, onnx::Data::I64(_));
                let f = match n.op_type.as_str() {
                    "Add" => |a: f64, b: f64| a + b,
                    "Sub" => |a: f64, b: f64| a - b,
                    "Mul" => |a: f64, b: f64| a * b,
                    _ if int => |a: f64, b: f64| (a / b).trunc(),
                    _ => |a: f64, b: f64| ((a as f32) / (b as f32)) as f64,
                };
                let (v, s) = nd::binary(&vals(x), &x.shape, &vals(y), &y.shape, f)?;
                make(s, v, int)
            }
            "Sigmoid" => make(x.shape.clone(), vals(x).iter().map(|&v| 1.0 / (1.0 + (-v).exp())).collect(), false),
            "Concat" => {
                let parts: Vec<&Const> = ins.iter().flatten().copied().collect();
                let int = parts.iter().all(|c| matches!(c.data, onnx::Data::I64(_)));
                let vs: Vec<Vec<f64>> = parts.iter().map(|c| vals(c)).collect();
                let axis = norm_axis(n.int("axis", 0), x.shape.len())?;
                let p: Vec<(&[f64], &[usize])> = vs.iter().zip(&parts).map(|(v, c)| (&v[..], &c.shape[..])).collect();
                let (v, s) = nd::concat(&p, axis)?;
                make(s, v, int)
            }
            "Reshape" | "Squeeze" | "Unsqueeze" | "Flatten" => {
                let s = self.reshaped(n, &x.shape)?;
                if s.iter().product::<usize>() != x.len() {
                    return Err(format!("cannot reshape {:?} to {s:?}", x.shape));
                }
                make(s, vals(x), int)
            }
            "Transpose" => {
                let perm = perm(n, x.shape.len())?;
                let (v, s) = nd::transpose(&vals(x), &x.shape, &perm);
                make(s, v, int)
            }
            "Gather" => {
                let idx = ins.get(1).copied().flatten().ok_or("missing indices")?;
                let axis = norm_axis(n.int("axis", 0), x.shape.len())?;
                let d = x.shape[axis] as i64;
                let outer: usize = x.shape[..axis].iter().product();
                let inner: usize = x.shape[axis + 1..].iter().product();
                let xv = vals(x);
                let mut v = Vec::new();
                for o in 0..outer {
                    for &i in &idx.as_i64()? {
                        let i = if i < 0 { i + d } else { i };
                        if !(0..d).contains(&i) {
                            return Err(format!("Gather index {i} out of range"));
                        }
                        let at = (o * d as usize + i as usize) * inner;
                        v.extend_from_slice(&xv[at..at + inner]);
                    }
                }
                let mut s = x.shape[..axis].to_vec();
                s.extend(&idx.shape);
                s.extend(&x.shape[axis + 1..]);
                make(s, v, int)
            }
            "ConstantOfShape" => {
                let s: Vec<usize> = x.as_i64()?.iter().map(|&d| d as usize).collect();
                let value = n.attr("value").and_then(|a| a.t.as_ref()).map(onnx::decode_tensor).transpose()?.unwrap_or(Const::f32(vec![1], vec![0.0]));
                let int = matches!(value.data, onnx::Data::I64(_));
                let &[v] = &vals(&value)[..] else { return Err("ConstantOfShape: the value must be one number".into()) };
                if x.as_i64()?.iter().any(|&d| d < 0) {
                    return Err(format!("ConstantOfShape of {:?}", x.as_i64()?));
                }
                make(s.clone(), vec![v; s.iter().product()], int)
            }
            "Slice" => {
                let get = |i: usize| ins.get(i).copied().flatten().map(|c| c.as_i64()).transpose();
                let r = x.shape.len();
                let starts = get(1)?.ok_or("no starts")?;
                let ends = get(2)?.ok_or("no ends")?;
                let axes = get(3)?.unwrap_or_else(|| (0..starts.len() as i64).collect());
                let steps = get(4)?.unwrap_or_else(|| vec![1; starts.len()]);
                slice_lengths(&starts, &ends, &axes, &steps)?;
                let (mut begin, mut step, mut count) = (vec![0; r], vec![1; r], x.shape.clone());
                for (i, &a) in axes.iter().enumerate() {
                    let a = norm_axis(a, r)?;
                    let d = x.shape[a] as i64;
                    if steps[i] <= 0 {
                        return Err("only positive Slice steps are supported".into());
                    }
                    let clamp = |v: i64| if v < 0 { (v + d).max(0) } else { v.min(d) };
                    let (s, e) = (clamp(starts[i]), clamp(ends[i]));
                    (begin[a], step[a], count[a]) = (s as usize, steps[i] as usize, if e > s { ((e - s + steps[i] - 1) / steps[i]) as usize } else { 0 });
                }
                make(count.clone(), nd::strided(&vals(x), &x.shape, &begin, &step, &count), int)
            }
            _ => return Ok(None),
        };
        Ok(Some(vec![out]))
    }
}
