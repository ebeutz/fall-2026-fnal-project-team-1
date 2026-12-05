//! YOLO26n on the phone with TensorFlow Lite (LiteRT).
//!
//! Two halves:
//! - `convert` (and the `onnx2tflite` binary, run at build time on the host): Ultralytics'
//!   ONNX export becomes a .tflite file of TFLite builtin ops that the phone's GPU delegate
//!   and NNAPI can take whole: float16 weights (DEQUANTIZEd to float32, as Ultralytics' own
//!   TFLite export has them), image input NHWC (TFLite's layout, and the GPU delegate's),
//!   and an end-to-end export's top-k selection left out (see `convert::select_output`).
//! - `Model` (on the phone): runs that file through libtensorflowlite_c.so, loaded at run
//!   time, on the NPU (NNAPI delegate), the GPU (GPU delegate) or the CPU (XNNPACK).
//!   Its input is NCHW like the ONNX model's, so callers do not change with the backend.

mod convert;
mod flatbuf;
mod ir;
mod nd;
mod onnx;
mod runtime;

#[cfg(test)]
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
    /// outputs, or for an end-to-end detector the input of its selection tail.
    pub output: Option<String>,
}

impl Default for Options {
    fn default() -> Options {
        Options { fp16: true, output: None }
    }
}

/// ONNX model bytes -> .tflite file bytes, and a short summary of what is in it.
pub fn convert(onnx_bytes: &[u8], options: &Options) -> Result<(Vec<u8>, String), String> {
    let mut g = onnx::parse(onnx_bytes)?;
    let cut = convert::select_output(&mut g, options.output.as_deref())?;
    let mut t = convert::convert(&g)?;
    if options.fp16 {
        t.fp16_weights();
    }
    let mut counts = std::collections::BTreeMap::new();
    for n in &t.nodes {
        let name = format!("{:?}", n.op);
        let name = name.split([' ', '{']).next().unwrap_or("").to_string();
        *counts.entry(name).or_insert(0) += 1;
    }
    let ops: Vec<String> = counts.iter().map(|(k, v)| format!("{k} {v}")).collect();
    let io = |ts: &[usize]| ts.iter().map(|&i| format!("{} {:?}", t.tensors[i].name, t.tensors[i].shape)).collect::<Vec<_>>().join(", ");
    let summary = format!(
        "{} ONNX nodes -> {} TFLite ops ({}), {} weights; input {}; output {}{}",
        g.nodes.len(),
        t.nodes.len(),
        ops.join(", "),
        if options.fp16 { "float16" } else { "float32" },
        io(&t.inputs),
        io(&t.outputs),
        cut.map(|c| format!(" (cut at {c})")).unwrap_or_default()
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
