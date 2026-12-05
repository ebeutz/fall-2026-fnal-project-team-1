//! The object detector on the phone with TensorFlow Lite (LiteRT).
//!
//! Two halves:
//! - `convert` (and the `onnx2tflite` binary, run at build time on the host): an ONNX export
//!   (LibreYOLO9t's) becomes a .tflite file of TFLite builtin ops that the phone's GPU
//!   delegate and NNAPI can take whole: float16 weights (DEQUANTIZEd to float32, as an
//!   Android float16 export has them), image input NHWC (TFLite's layout, and the GPU
//!   delegate's) at a fixed size of the caller's choice, and the export's post-processing
//!   tail left out (see `convert::select_output`).
//! - `Model` (on the phone): runs that file through libtensorflowlite_c.so, loaded at run
//!   time, on the NPU (NNAPI delegate), the GPU (GPU delegate) or the CPU (XNNPACK).
//!   Its input is NCHW like the ONNX model's, so callers do not change with the backend.

mod convert;
mod flatbuf;
mod ir;
mod nd;
mod onnx;
mod runtime;

#[cfg(any(test, feature = "reference"))]
mod interp;
#[cfg(test)]
mod tests;

pub use runtime::{nnapi_devices, Accelerator, Model, NnapiDevice, Output};

use std::path::Path;

/// Written into the .tflite file's description.
const DESCRIPTION: &str = "robocar onnx2tflite: 4-D inputs are NHWC (the ONNX model's NCHW, transposed)";

/// How to convert.
#[derive(Clone, Debug)]
pub struct Options {
    /// Weights as float16 (the default) or float32.
    pub fp16: bool,
    /// The ONNX tensor to output instead of the graph's own outputs. None: the graph's
    /// outputs, or for a detector export the input of its post-processing tail.
    pub output: Option<String>,
    /// The input's height and width ([H, W]); None: the export's own (an error if it
    /// leaves them open). A dynamic batch is 1.
    pub size: Option<[usize; 2]>,
}

impl Default for Options {
    fn default() -> Options {
        Options { fp16: true, output: None, size: None }
    }
}

/// The ONNX graph as the converter takes it: parsed, its input size fixed, its outputs
/// chosen. Also returns the output chosen when it is not the graph's own.
fn prepare(onnx_bytes: &[u8], options: &Options) -> Result<(onnx::Graph, Option<String>), String> {
    let mut g = onnx::parse(onnx_bytes)?;
    convert::set_input_size(&mut g, options.size)?;
    let cut = convert::select_output(&mut g, options.output.as_deref())?;
    Ok((g, cut))
}

fn translate(g: &onnx::Graph, options: &Options) -> Result<ir::Graph, String> {
    let (mut t, _) = convert::convert(g)?;
    if options.fp16 {
        t.fp16_weights();
    }
    Ok(t)
}

/// ONNX model bytes -> .tflite file bytes, and a short summary of what is in it.
pub fn convert(onnx_bytes: &[u8], options: &Options) -> Result<(Vec<u8>, String), String> {
    let (g, cut) = prepare(onnx_bytes, options)?;
    let t = translate(&g, options)?;
    let mut counts = std::collections::BTreeMap::new();
    for n in &t.nodes {
        let name = format!("{:?}", n.op);
        let name = name.split([' ', '{']).next().unwrap_or("").to_string();
        *counts.entry(name).or_insert(0) += 1;
    }
    let ops: Vec<String> = counts.iter().map(|(k, v)| format!("{k} {v}")).collect();
    let io = |ts: &[usize]| ts.iter().map(|&i| format!("{} {:?}", t.tensors[i].name, t.tensors[i].shape)).collect::<Vec<_>>().join(", ");
    let summary = format!(
        "{} ONNX nodes -> {} TFLite ops ({}), {} weights; input {} (NHWC); output {}{}",
        g.nodes.len(),
        t.nodes.len(),
        ops.join(", "),
        if options.fp16 { "float16" } else { "float32" },
        io(&t.inputs),
        io(&t.outputs),
        cut.map(|c| format!(" (the graph cut at {c})")).unwrap_or_default()
    );
    Ok((flatbuf::write(&t, DESCRIPTION), summary))
}

/// Converts the ONNX file `input` into the .tflite file `output`; returns the summary.
pub fn convert_file(input: &Path, output: &Path, options: &Options) -> Result<String, String> {
    let bytes = std::fs::read(input).map_err(|e| format!("{}: {e}", input.display()))?;
    let (tflite, summary) = convert(&bytes, options)?;
    std::fs::write(output, tflite).map_err(|e| format!("{}: {e}", output.display()))?;
    Ok(summary)
}

/// The tensor `convert` ends an ONNX model at when it cuts off a post-processing tail
/// (None: the model's own outputs), so that another runtime (tract, on the host) can run
/// the same network and its callers decode one kind of output.
pub fn network_output(onnx_bytes: &[u8]) -> Result<Option<String>, String> {
    let mut g = onnx::parse(onnx_bytes)?;
    convert::select_output(&mut g, None)
}

/// The model converted as `convert` would, then run by this crate's own interpreter of
/// TFLite's semantics (plain loops: slow, for tests) on one NCHW input. The outputs are
/// those `Model::run` gives for the .tflite file.
#[cfg(any(test, feature = "reference"))]
pub fn reference_run(onnx_bytes: &[u8], options: &Options, input: &[f32]) -> Result<Vec<Output>, String> {
    let (g, _) = prepare(onnx_bytes, options)?;
    let t = translate(&g, options)?;
    let &[x] = &t.inputs[..] else { return Err("the reference runs models of one input".into()) };
    let shape = &t.tensors[x].shape;
    if shape.iter().product::<usize>() != input.len() {
        return Err(format!("{} input values for {shape:?}", input.len()));
    }
    // NCHW -> NHWC, as `Model::run` does.
    let nhwc = if shape.len() == 4 {
        let (n, h, w, c) = (shape[0], shape[1], shape[2], shape[3]);
        let mut v = vec![0f32; input.len()];
        for b in 0..n {
            for ch in 0..c {
                for y in 0..h {
                    for xx in 0..w {
                        v[((b * h + y) * w + xx) * c + ch] = input[((b * c + ch) * h + y) * w + xx];
                    }
                }
            }
        }
        v
    } else {
        input.to_vec()
    };
    let outs = interp::run(&t, &[nhwc]);
    Ok(t.outputs.iter().zip(outs).map(|(&o, data)| Output { name: t.tensors[o].name.clone(), shape: t.tensors[o].shape.clone(), data }).collect())
}
