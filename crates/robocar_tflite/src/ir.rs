//! The converter's output: a TensorFlow Lite graph in memory, before it is written as a
//! flatbuffer (`flatbuf`). Shapes are TFLite's (4-D images NHWC), every op is one TFLite
//! builtin op with TFLite's input order, so the writer and the test interpreter are plain
//! translations of it.

#[derive(Clone, Debug, PartialEq)]
pub enum Data {
    F32(Vec<f32>),
    I32(Vec<i32>),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Dtype {
    F32,
    I32,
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
    /// x, sizes int32 [num], axis int32 scalar.
    SplitV { num: usize },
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
}
