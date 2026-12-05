//! What runs the model: TensorFlow Lite on the phone, tract on any other machine.
//!
//! On the Raspberry Pi the model ran on the GPU through yolo_vk (WGSL kernels on Mesa's
//! v3dv driver), which only the Pi's GPU could run well. On the phone it runs through
//! TensorFlow Lite (`robocar_tflite`: the ONNX model translated into a .tflite file when
//! the APK is built, run by the phone's NPU/TPU through NNAPI, its GPU delegate, or XNNPACK on its CPU). tract, a
//! pure-Rust ONNX runtime, runs the ONNX file on the CPU of any other machine: the
//! reference for the tests and for trying the detector on a desktop. It is never built
//! into the APK.
//!
//! Both only run the model: the letterbox before it and the decoding after it are the
//! same code for both (`yolo`).

use crate::yolo::Output;
use crate::Accelerator;
use anyhow::Result;

/// A model, loaded and ready to run. (Not `Send`: it is made and used on the model's
/// own thread, see `model`.)
pub trait Engine {
    /// Run the model on one input (NCHW, 1 x 3 x H x W, 0..1) and return its outputs as
    /// the ONNX model defines them.
    fn run(&self, input: &[f32]) -> Result<Vec<Output>>;
    /// [1, 3, H, W].
    fn input_shape(&self) -> [usize; 4];
    /// What it runs on, for the screen and the logs: the device robocar_tflite reports,
    /// "tract CPU, 4 threads".
    fn name(&self) -> String;
}

/// Load the model at `path` (on Android the .tflite file, elsewhere the .onnx file) with
/// the engine of this platform. `accel` picks TensorFlow Lite's delegate (tract has only
/// the CPU); `threads` is the number of CPU threads for a model on the CPU.
pub fn load(path: &std::path::Path, accel: Accelerator, threads: usize) -> Result<Box<dyn Engine>, String> {
    #[cfg(target_os = "android")]
    {
        use robocar_tflite::Accelerator as A;
        let accel = match accel {
            Accelerator::Auto => A::Auto,
            Accelerator::Npu => A::Npu,
            Accelerator::Gpu => A::Gpu,
            Accelerator::Cpu => A::Cpu,
        };
        Ok(Box::new(tflite::Tflite(robocar_tflite::Model::load(path, accel, threads.max(1))?)))
    }
    #[cfg(not(target_os = "android"))]
    {
        let _ = accel;
        Ok(Box::new(tract::Tract::load(path, threads).map_err(|e| format!("{e:#}"))?))
    }
}

#[cfg(target_os = "android")]
mod tflite {
    use super::*;

    pub struct Tflite(pub robocar_tflite::Model);

    impl Engine for Tflite {
        fn run(&self, input: &[f32]) -> Result<Vec<Output>> {
            let out = self.0.run(input).map_err(anyhow::Error::msg)?;
            Ok(out.into_iter().map(|o| Output { name: o.name, shape: o.shape, data: o.data }).collect())
        }
        fn input_shape(&self) -> [usize; 4] {
            self.0.input_shape()
        }
        fn name(&self) -> String {
            self.0.device()
        }
    }
}

#[cfg(not(target_os = "android"))]
pub mod tract {
    use super::*;
    use anyhow::Context as _;
    use tract_onnx::prelude::*;
    use tract_onnx::prelude::tract_linalg::multithread::{multithread_tract_scope, Executor};

    type Plan = Arc<TypedRunnableModel>;

    pub struct Tract {
        plan: Plan,
        input: [usize; 4],
        outputs: Vec<String>,
        pool: Executor,
        threads: usize,
    }

    /// The input size when the model leaves it open (YOLO exports with dynamic axes).
    const DEFAULT_INPUT: [usize; 4] = [1, 3, 384, 640];

    impl Tract {
        /// Load and optimise the model once, for its fixed input size.
        pub fn load(path: &std::path::Path, threads: usize) -> Result<Tract> {
            let mut model = tract_onnx::onnx().model_for_path(path).with_context(|| format!("read {}", path.display()))?;
            let fact = model.input_fact(0)?.clone();
            let mut input = DEFAULT_INPUT;
            if let Some(shape) = fact.shape.as_concrete_finite()? {
                if shape.len() == 4 {
                    input.copy_from_slice(&shape);
                }
            }
            model.set_input_fact(0, f32::fact(input).into())?;
            let model = model.into_optimized()?;
            let outputs = model.output_outlets()?.iter().map(|o| model.outlet_label(*o).map(String::from).unwrap_or_else(|| model.node(o.node).name.clone())).collect();
            let plan = model.into_runnable()?;
            let threads = threads.max(1);
            let pool = if threads > 1 { Executor::multithread_with_name(threads, "tract") } else { Executor::SingleThread };
            Ok(Tract { plan, input, outputs, pool, threads })
        }
    }

    impl Engine for Tract {
        fn run(&self, input: &[f32]) -> Result<Vec<Output>> {
            let x = Tensor::from_shape(&self.input, input)?;
            let out = multithread_tract_scope(self.pool.clone(), || self.plan.run(tvec!(x.into())))?;
            out.iter()
                .zip(&self.outputs)
                .map(|(t, name)| {
                    let t = t.cast_to::<f32>()?;
                    Ok(Output { name: name.clone(), shape: t.shape().to_vec(), data: t.try_as_plain_ram()?.as_slice::<f32>()?.to_vec() })
                })
                .collect()
        }
        fn input_shape(&self) -> [usize; 4] {
            self.input
        }
        fn name(&self) -> String {
            format!("tract CPU, {} thread{}", self.threads, if self.threads == 1 { "" } else { "s" })
        }
    }
}
