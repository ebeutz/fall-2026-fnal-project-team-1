//! The converter's output: a TensorFlow Lite graph in memory, before it is written as a
//! flatbuffer (`flatbuf`). Shapes are TFLite's (4-D images NHWC), every op is one TFLite
//! builtin op with TFLite's input order, so the writer and the test interpreter are plain
//! translations of it.

#[derive(Clone, Debug, PartialEq)]
pub enum Data {
    F32(Vec<f32>),
    I32(Vec<i32>),
    /// IEEE half floats, as bits.
    F16(Vec<u16>),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Dtype {
    F32,
    I32,
    F16,
}

#[derive(Clone, Debug)]
pub struct Tensor {
    pub name: String,
    pub shape: Vec<usize>,
    pub dtype: Dtype,
    /// Constant tensors (weights, shapes, axes) carry their values.
    pub data: Option<Data>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Padding {
    /// Output size ceil(in / stride); the padding a kernel needs is split with the odd
    /// pixel at the end (bottom/right), which is not where ONNX puts it for stride 2.
    Same,
    Valid,
}

/// One TFLite builtin op. The comment lists its inputs in TFLite's order. No op carries a
/// fused activation: the model's only activation is SiLU, which TFLite cannot fuse.
#[derive(Clone, Debug, PartialEq)]
pub enum Op {
    /// x [N,H,W,C], weights [O,kh,kw,C], bias [O].
    Conv2d { stride: [usize; 2], padding: Padding },
    /// x [N,H,W,C], weights [1,kh,kw,C*m], bias [C*m].
    DepthwiseConv2d { stride: [usize; 2], padding: Padding, multiplier: usize },
    /// x [N,H,W,C]; SAME padding never takes the padded positions into the maximum.
    MaxPool2d { stride: [usize; 2], filter: [usize; 2], padding: Padding },
    /// x [N,H,W,C]; SAME padding leaves the padded positions out of the mean.
    AvgPool2d { stride: [usize; 2], filter: [usize; 2], padding: Padding },
    /// x, paddings int32 [rank, 2] (before, after); pads with zeros.
    Pad,
    Logistic,
    /// a, b with numpy broadcasting.
    Add,
    Sub,
    Mul,
    Div,
    /// inputs...
    Concat { axis: usize },
    /// axis int32 scalar, x (note the order) -> `num` equal parts.
    Split { num: usize },
    /// x, begin, end, strides (int32 [rank] each), no masks.
    StridedSlice,
    /// x [N,H,W,C], size int32 [2] (new H, new W); in = floor(out * in_size / out_size).
    ResizeNearest,
    /// x, new shape int32 [rank].
    Reshape,
    /// x, perm int32 [rank]: out dim i = in dim perm[i].
    Transpose,
    /// a [..., M, K], b [..., K, N].
    BatchMatMul,
    /// over the last axis, beta 1.
    Softmax,
    /// float16 constant -> float32.
    Dequantize,
}

#[derive(Clone, Debug)]
pub struct Node {
    pub op: Op,
    pub inputs: Vec<usize>,
    pub outputs: Vec<usize>,
}

#[derive(Clone, Debug, Default)]
pub struct Graph {
    pub tensors: Vec<Tensor>,
    pub nodes: Vec<Node>,
    pub inputs: Vec<usize>,
    pub outputs: Vec<usize>,
}

impl Graph {
    pub fn add_tensor(&mut self, name: &str, shape: Vec<usize>, dtype: Dtype, data: Option<Data>) -> usize {
        self.tensors.push(Tensor { name: name.to_string(), shape, dtype, data });
        self.tensors.len() - 1
    }
    pub fn const_f32(&mut self, name: &str, shape: Vec<usize>, v: Vec<f32>) -> usize {
        debug_assert_eq!(shape.iter().product::<usize>(), v.len());
        self.add_tensor(name, shape, Dtype::F32, Some(Data::F32(v)))
    }
    pub fn const_i32(&mut self, name: &str, shape: Vec<usize>, v: Vec<i32>) -> usize {
        debug_assert_eq!(shape.iter().product::<usize>(), v.len());
        self.add_tensor(name, shape, Dtype::I32, Some(Data::I32(v)))
    }
    /// A 1-D int32 constant (shapes, axes, sizes).
    pub fn ints(&mut self, name: &str, v: &[usize]) -> usize {
        self.const_i32(name, vec![v.len()], v.iter().map(|&x| x as i32).collect())
    }
    pub fn node(&mut self, op: Op, inputs: Vec<usize>, outputs: Vec<usize>) {
        self.nodes.push(Node { op, inputs, outputs });
    }

    /// Stores the float constants (weights, biases, anchors) as float16, each turned back
    /// into float32 by a DEQUANTIZE at the start of the graph: what TensorFlow's float16
    /// quantization (and Ultralytics' TFLite export) writes. The file is half the size; the
    /// GPU delegate and XNNPACK fold these DEQUANTIZEs and keep the weights in float16 or
    /// float32 as they prefer; the arithmetic stays float32 (or the GPU's float16). Scalars
    /// stay float32: they are no size, and some (the attention scale) are not exact in
    /// float16. So does a constant with a value beyond float16's range (65504), which
    /// would turn into infinity and every output that depends on it into inf or NaN.
    pub fn fp16_weights(&mut self) {
        let fits = |x: f32| !x.is_finite() || x.abs() <= half::f16::MAX.to_f32();
        let mut dequantize = Vec::new();
        for t in 0..self.tensors.len() {
            let half: Vec<u16> = match &self.tensors[t].data {
                Some(Data::F32(v)) if v.len() > 1 && v.iter().all(|&x| fits(x)) => v.iter().map(|&x| half::f16::from_f32(x).to_bits()).collect(),
                _ => continue,
            };
            let name = format!("{}/fp16", self.tensors[t].name);
            let src = self.add_tensor(&name, self.tensors[t].shape.clone(), Dtype::F16, Some(Data::F16(half)));
            self.tensors[t].data = None;
            dequantize.push(Node { op: Op::Dequantize, inputs: vec![src], outputs: vec![t] });
        }
        dequantize.append(&mut self.nodes);
        self.nodes = dequantize;
    }
}
