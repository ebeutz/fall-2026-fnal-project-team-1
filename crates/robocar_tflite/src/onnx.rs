//! A minimal ONNX reader: the few protobuf messages and fields of onnx.proto
//! (github.com/onnx/onnx, Apache-2.0) the converter needs, decoded with prost. Field numbers
//! are those of onnx.proto; everything else in the file is skipped.

use prost::Message;
use std::collections::HashMap;

#[derive(Clone, PartialEq, Message)]
pub struct ModelProto {
    #[prost(int64, tag = "1")]
    pub ir_version: i64,
    #[prost(message, optional, tag = "7")]
    pub graph: Option<GraphProto>,
    #[prost(message, repeated, tag = "8")]
    pub opset_import: Vec<OperatorSetId>,
}

#[derive(Clone, PartialEq, Message)]
pub struct OperatorSetId {
    #[prost(string, tag = "1")]
    pub domain: String,
    #[prost(int64, tag = "2")]
    pub version: i64,
}

#[derive(Clone, PartialEq, Message)]
pub struct GraphProto {
    #[prost(message, repeated, tag = "1")]
    pub node: Vec<NodeProto>,
    #[prost(message, repeated, tag = "5")]
    pub initializer: Vec<TensorProto>,
    #[prost(message, repeated, tag = "11")]
    pub input: Vec<ValueInfo>,
    #[prost(message, repeated, tag = "12")]
    pub output: Vec<ValueInfo>,
}

#[derive(Clone, PartialEq, Message)]
pub struct NodeProto {
    #[prost(string, repeated, tag = "1")]
    pub input: Vec<String>,
    #[prost(string, repeated, tag = "2")]
    pub output: Vec<String>,
    #[prost(string, tag = "3")]
    pub name: String,
    #[prost(string, tag = "4")]
    pub op_type: String,
    #[prost(message, repeated, tag = "5")]
    pub attribute: Vec<AttributeProto>,
    #[prost(string, tag = "7")]
    pub domain: String,
}

#[derive(Clone, PartialEq, Message)]
pub struct AttributeProto {
    #[prost(string, tag = "1")]
    pub name: String,
    #[prost(float, tag = "2")]
    pub f: f32,
    #[prost(int64, tag = "3")]
    pub i: i64,
    #[prost(bytes = "vec", tag = "4")]
    pub s: Vec<u8>,
    #[prost(message, optional, tag = "5")]
    pub t: Option<TensorProto>,
    #[prost(float, repeated, tag = "7")]
    pub floats: Vec<f32>,
    #[prost(int64, repeated, tag = "8")]
    pub ints: Vec<i64>,
    /// AttributeType: 1 float, 2 int, 3 string, 4 tensor, 6 floats, 7 ints.
    #[prost(int32, tag = "20")]
    pub r#type: i32,
}

#[derive(Clone, PartialEq, Message)]
pub struct TensorProto {
    #[prost(int64, repeated, tag = "1")]
    pub dims: Vec<i64>,
    #[prost(int32, tag = "2")]
    pub data_type: i32,
    #[prost(float, repeated, tag = "4")]
    pub float_data: Vec<f32>,
    #[prost(int32, repeated, tag = "5")]
    pub int32_data: Vec<i32>,
    #[prost(int64, repeated, tag = "7")]
    pub int64_data: Vec<i64>,
    #[prost(string, tag = "8")]
    pub name: String,
    #[prost(bytes = "vec", tag = "9")]
    pub raw_data: Vec<u8>,
    #[prost(double, repeated, tag = "10")]
    pub double_data: Vec<f64>,
    /// 1 = EXTERNAL: the data is in another file, which this reader does not follow.
    #[prost(int32, tag = "14")]
    pub data_location: i32,
}

#[derive(Clone, PartialEq, Message)]
pub struct ValueInfo {
    #[prost(string, tag = "1")]
    pub name: String,
    #[prost(message, optional, tag = "2")]
    pub r#type: Option<TypeProto>,
}

#[derive(Clone, PartialEq, Message)]
pub struct TypeProto {
    #[prost(message, optional, tag = "1")]
    pub tensor_type: Option<TensorTypeProto>,
}

#[derive(Clone, PartialEq, Message)]
pub struct TensorTypeProto {
    #[prost(int32, tag = "1")]
    pub elem_type: i32,
    #[prost(message, optional, tag = "2")]
    pub shape: Option<ShapeProto>,
}

#[derive(Clone, PartialEq, Message)]
pub struct ShapeProto {
    #[prost(message, repeated, tag = "1")]
    pub dim: Vec<DimProto>,
}

#[derive(Clone, PartialEq, Message)]
pub struct DimProto {
    #[prost(int64, optional, tag = "1")]
    pub dim_value: Option<i64>,
    #[prost(string, optional, tag = "2")]
    pub dim_param: Option<String>,
}

/// A constant tensor. Floats and integers are kept apart because the converter needs the
/// integers exactly (shapes, indices) and the floats as f32 (weights).
#[derive(Clone, Debug, PartialEq)]
pub enum Data {
    F32(Vec<f32>),
    I64(Vec<i64>),
}

#[derive(Clone, Debug, PartialEq)]
pub struct Const {
    pub shape: Vec<usize>,
    pub data: Data,
}

impl Const {
    pub fn f32(shape: Vec<usize>, v: Vec<f32>) -> Const {
        Const { shape, data: Data::F32(v) }
    }
    pub fn i64(shape: Vec<usize>, v: Vec<i64>) -> Const {
        Const { shape, data: Data::I64(v) }
    }
    pub fn len(&self) -> usize {
        match &self.data {
            Data::F32(v) => v.len(),
            Data::I64(v) => v.len(),
        }
    }
    /// The values as f32 (integers converted).
    pub fn as_f32(&self) -> Vec<f32> {
        match &self.data {
            Data::F32(v) => v.clone(),
            Data::I64(v) => v.iter().map(|&x| x as f32).collect(),
        }
    }
    /// The values as integers; floats only if they are whole numbers.
    pub fn as_i64(&self) -> Result<Vec<i64>, String> {
        match &self.data {
            Data::I64(v) => Ok(v.clone()),
            Data::F32(v) if v.iter().all(|x| x.fract() == 0.0) => Ok(v.iter().map(|&x| x as i64).collect()),
            Data::F32(_) => Err("expected integers, found floats".into()),
        }
    }
}

fn chunks<const N: usize>(raw: &[u8]) -> impl Iterator<Item = [u8; N]> + '_ {
    raw.chunks_exact(N).map(|c| c.try_into().unwrap())
}

/// ONNX TensorProto.DataType values this reader understands.
const FLOAT: i32 = 1;
const UINT8: i32 = 2;
const INT8: i32 = 3;
const INT32: i32 = 6;
const INT64: i32 = 7;
const BOOL: i32 = 9;
const DOUBLE: i32 = 11;

pub fn decode_tensor(t: &TensorProto) -> Result<Const, String> {
    if t.data_location == 1 {
        return Err(format!("tensor {}: external data is not supported", t.name));
    }
    // A negative or absurd dimension is a damaged file, not a shape: an error, rather than
    // a wrapped-around size (or an overflowing product) that panics further on.
    if t.dims.iter().any(|&d| d < 0) {
        return Err(format!("tensor {}: negative dimension in {:?}", t.name, t.dims));
    }
    let shape: Vec<usize> = t.dims.iter().map(|&d| d as usize).collect();
    let Some(want) = shape.iter().try_fold(1usize, |a, &d| a.checked_mul(d)) else {
        return Err(format!("tensor {}: shape {:?} is too large", t.name, t.dims));
    };
    let raw = &t.raw_data[..];
    let have_raw = !raw.is_empty();
    let data = match t.data_type {
        FLOAT if have_raw => Data::F32(chunks::<4>(raw).map(f32::from_le_bytes).collect()),
        FLOAT => Data::F32(t.float_data.clone()),
        DOUBLE if have_raw => Data::F32(chunks::<8>(raw).map(|b| f64::from_le_bytes(b) as f32).collect()),
        DOUBLE => Data::F32(t.double_data.iter().map(|&v| v as f32).collect()),
        INT64 if have_raw => Data::I64(chunks::<8>(raw).map(i64::from_le_bytes).collect()),
        INT64 => Data::I64(t.int64_data.clone()),
        INT32 if have_raw => Data::I64(chunks::<4>(raw).map(|b| i32::from_le_bytes(b) as i64).collect()),
        // int32_data also carries the smaller integer types and bool.
        INT32 | UINT8 | INT8 | BOOL if !have_raw => Data::I64(t.int32_data.iter().map(|&v| v as i64).collect()),
        UINT8 | BOOL => Data::I64(raw.iter().map(|&b| b as i64).collect()),
        INT8 => Data::I64(raw.iter().map(|&b| b as i8 as i64).collect()),
        dt => return Err(format!("tensor {}: unsupported data type {dt}", t.name)),
    };
    let c = Const { shape, data };
    if c.len() != want {
        return Err(format!("tensor {}: {} values for shape {:?}", t.name, c.len(), c.shape));
    }
    Ok(c)
}

/// The graph as the converter takes it: the nodes in order, the constants (initializers
/// and Constant nodes) by name, the inputs with their shapes and the output names.
pub struct Graph {
    pub nodes: Vec<NodeProto>,
    pub consts: HashMap<String, Const>,
    pub inputs: Vec<(String, Vec<usize>)>,
    pub outputs: Vec<String>,
    /// The version of the default ("ai.onnx") operator set.
    pub opset: i64,
}

pub fn parse(bytes: &[u8]) -> Result<Graph, String> {
    let m = ModelProto::decode(bytes).map_err(|e| format!("not an ONNX file: {e}"))?;
    let opset = m.opset_import.iter().find(|o| o.domain.is_empty() || o.domain == "ai.onnx").map(|o| o.version).unwrap_or(0);
    let g = m.graph.ok_or("the ONNX file has no graph")?;
    let mut consts = HashMap::new();
    for t in &g.initializer {
        consts.insert(t.name.clone(), decode_tensor(t)?);
    }
    let mut nodes = Vec::new();
    for n in g.node {
        if n.op_type == "Constant" {
            let out = n.output.first().ok_or_else(|| format!("Constant {} has no output", n.name))?;
            consts.insert(out.clone(), constant_value(&n)?);
        } else {
            nodes.push(n);
        }
    }
    let mut inputs = Vec::new();
    for v in g.input.iter().filter(|v| !consts.contains_key(&v.name)) {
        let dims = v.r#type.as_ref().and_then(|t| t.tensor_type.as_ref()).and_then(|t| t.shape.as_ref()).ok_or_else(|| format!("input {} has no shape", v.name))?;
        // TFLite stores dimensions as int32.
        if dims.dim.iter().any(|d| d.dim_value.is_some_and(|v| v > i32::MAX as i64)) {
            return Err(format!("input {} is too large", v.name));
        }
        // A dynamic dimension (a name, or no value) is 0 here, for the caller to fix.
        let shape = dims.dim.iter().map(|d| d.dim_value.filter(|&v| v > 0).unwrap_or(0) as usize).collect();
        inputs.push((v.name.clone(), shape));
    }
    let outputs = g.output.iter().map(|v| v.name.clone()).collect();
    Ok(Graph { nodes, consts, inputs, outputs, opset })
}

/// The value of a Constant node: its `value` tensor, or (opset 12+) one of `value_float`,
/// `value_floats`, `value_int`, `value_ints`, as other exporters than PyTorch write them.
fn constant_value(n: &NodeProto) -> Result<Const, String> {
    for a in &n.attribute {
        match a.name.as_str() {
            "value" => {
                if let Some(t) = &a.t {
                    return decode_tensor(t);
                }
            }
            "value_float" => return Ok(Const::f32(vec![], vec![a.f])),
            "value_floats" => return Ok(Const::f32(vec![a.floats.len()], a.floats.clone())),
            "value_int" => return Ok(Const::i64(vec![], vec![a.i])),
            "value_ints" => return Ok(Const::i64(vec![a.ints.len()], a.ints.clone())),
            _ => {}
        }
    }
    Err(format!("Constant {} has no value this reader understands", n.name))
}

impl NodeProto {
    pub fn attr(&self, name: &str) -> Option<&AttributeProto> {
        self.attribute.iter().find(|a| a.name == name)
    }
    pub fn int(&self, name: &str, default: i64) -> i64 {
        self.attr(name).map(|a| a.i).unwrap_or(default)
    }
    pub fn ints(&self, name: &str) -> Option<Vec<i64>> {
        self.attr(name).map(|a| a.ints.clone())
    }
    pub fn string(&self, name: &str, default: &str) -> String {
        self.attr(name).map(|a| String::from_utf8_lossy(&a.s).into_owned()).unwrap_or_else(|| default.to_string())
    }
}
