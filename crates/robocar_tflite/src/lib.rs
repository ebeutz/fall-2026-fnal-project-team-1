//! YOLO26n on the phone with TensorFlow Lite (LiteRT).
//!
//! Two halves:
//! - `convert` (and the `onnx2tflite` binary, run at build time on the host): the ONNX model
//!   becomes a .tflite file of TFLite builtin ops, float32. Its image input is NHWC (TFLite's
//!   layout, and the GPU delegate's); its outputs keep the ONNX shapes.
//! - `Model` (on the phone): runs that file through libtensorflowlite_c.so, loaded at run
//!   time, on the NPU (NNAPI delegate), the GPU (GPU delegate) or the CPU (XNNPACK).
//!   Its input is NCHW like the ONNX model's, so callers do not change with the backend.
//!
//! Replaces the Pi's yolo_vk (Vulkan kernels written for the Pi 5's GPU): phones have
//! their own GPU/NPU drivers, which TFLite's delegates reach.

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

/// ONNX model bytes -> .tflite file bytes, and a one-line summary of the ops in it.
pub fn convert(onnx_bytes: &[u8]) -> Result<(Vec<u8>, String), String> {
    let g = onnx::parse(onnx_bytes)?;
    let t = convert::convert(&g)?;
    let mut counts = std::collections::BTreeMap::new();
    for n in &t.nodes {
        let name = format!("{:?}", n.op);
        let name = name.split([' ', '{']).next().unwrap_or("").to_string();
        *counts.entry(name).or_insert(0) += 1;
    }
    let ops: Vec<String> = counts.iter().map(|(k, v)| format!("{k} {v}")).collect();
    let summary = format!("{} ONNX nodes -> {} TFLite ops ({}), {} tensors", g.nodes.len(), t.nodes.len(), ops.join(", "), t.tensors.len());
    Ok((flatbuf::write(&t, DESCRIPTION), summary))
}

/// Converts the ONNX file `input` into the .tflite file `output`; returns the summary.
pub fn convert_file(input: &Path, output: &Path) -> Result<String, String> {
    let bytes = std::fs::read(input).map_err(|e| format!("{}: {e}", input.display()))?;
    let (tflite, summary) = convert(&bytes)?;
    std::fs::write(output, tflite).map_err(|e| format!("{}: {e}", output.display()))?;
    Ok(summary)
}
