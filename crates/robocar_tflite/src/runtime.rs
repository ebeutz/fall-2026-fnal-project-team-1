//! Runs a .tflite file made by `onnx2tflite` through the TensorFlow Lite C library
//! (tensorflow/lite/core/c/c_api.h), with a delegate where the phone has one.
//!
//! The library is opened at run time (dlopen), not linked: the APK carries
//! libtensorflowlite_c.so in lib/arm64-v8a, the host names it in ROBOCAR_TFLITE_LIB, and
//! without it the crate still builds and its tests still run. The GPU delegate is looked
//! up in the same library, then in libtensorflowlite_gpu_delegate.so next to it.
//!
//! Delegates, in the order `Accelerator::Auto` tries them:
//! - NPU/TPU: TFLite's NNAPI delegate, pinned to one NNAPI device of type ACCELERATOR (an
//!   Edge TPU, a Qualcomm or MediaTek NPU) with NNAPI's CPU fallback disallowed, so only
//!   the accelerator takes ops (the rest stays on TFLite's CPU kernels).
//! - GPU: TFLite's GPU delegate (OpenCL, else OpenGL ES: the delegate's own choice).
//! - CPU: XNNPACK with N threads.
//!
//! A delegate that cannot be applied, or takes no op at all, is skipped for the next one,
//! and `device()` says why. How many ops a delegate took is counted by a probe delegate
//! of our own (`Probe`): the C API has no call for the execution plan.
//!
//! Threads: with the GPU delegate on OpenGL ES the GL context belongs to the thread that
//! loaded the model, so load and run the model on the same thread.

use std::ffi::{c_char, c_int, c_void, CStr, CString};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::Instant;

use libloading::Library;

/// One output of the model, named after the ONNX tensor, in the layout the .tflite graph
/// stores it in (`shape` says which: a detector head is anchors first, see
/// `convert::convert`).
#[derive(Clone, Debug, PartialEq)]
pub struct Output {
    pub name: String,
    pub shape: Vec<usize>,
    pub data: Vec<f32>,
}

/// Which hardware should run the model. Every choice falls back to the CPU (XNNPACK)
/// when its delegate cannot be applied, so the car keeps its detector.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Accelerator {
    /// NPU, then GPU, then CPU.
    Auto,
    /// The NNAPI delegate on a dedicated ML accelerator (TPU/NPU).
    Npu,
    /// The GPU delegate.
    Gpu,
    /// XNNPACK on the CPU.
    Cpu,
}

type Ptr = *mut c_void;
type Status = c_int;
const OK: Status = 0;
/// kTfLiteFloat32
const FLOAT32: c_int = 1;

/// The option structs of the delegates, as plain bytes. Their C definitions grow from one
/// TFLite release to the next; this buffer is larger than any of them, so the library can
/// fill in (Default) and read (Create) as many fields as its version has. Only fields
/// whose offsets have not changed since TF 2.12 are written. All of them are over 16
/// bytes, so the Default functions return them through memory, as they return this.
#[repr(C, align(8))]
#[derive(Clone, Copy)]
struct Options([u8; 1024]);

impl Options {
    fn set_i32(&mut self, offset: usize, v: i32) {
        self.0[offset..offset + 4].copy_from_slice(&v.to_ne_bytes());
    }
    fn set_ptr(&mut self, offset: usize, p: *const c_char) {
        self.0[offset..offset + size_of::<usize>()].copy_from_slice(&(p as usize).to_ne_bytes());
    }
}

/// TfLiteNnapiDelegateOptions (nnapi_delegate_c_api.h): execution_preference (enum) at
/// 0, accelerator_name at 8, cache_dir 16, model_token 24, disallow_nnapi_cpu 32,
/// allow_fp16 36, max_number_delegated_partitions 40.
mod nnapi_opt {
    pub const PREFERENCE: usize = 0;
    pub const ACCELERATOR_NAME: usize = 8;
    pub const DISALLOW_CPU: usize = 32;
    pub const ALLOW_FP16: usize = 36;
    /// ExecutionPreference::kSustainedSpeed
    pub const SUSTAINED_SPEED: i32 = 2;
}

/// TfLiteGpuDelegateOptionsV2 (delegates/gpu/delegate_options.h):
/// is_precision_loss_allowed 0, inference_preference 4, inference_priority1..3 8/12/16.
mod gpu_opt {
    pub const PRECISION_LOSS: usize = 0;
    pub const PREFERENCE: usize = 4;
    pub const PRIORITY1: usize = 8;
    pub const PRIORITY2: usize = 12;
    pub const PRIORITY3: usize = 16;
    /// TFLITE_GPU_INFERENCE_PREFERENCE_SUSTAINED_SPEED
    pub const SUSTAINED_SPEED: i32 = 1;
    /// TFLITE_GPU_INFERENCE_PRIORITY_AUTO / MAX_PRECISION / MIN_LATENCY / MIN_MEMORY_USAGE
    pub const AUTO: i32 = 0;
    pub const MIN_LATENCY: i32 = 2;
}

/// TfLiteXNNPackDelegateOptions: num_threads (int32) at 0.
const XNNPACK_THREADS: usize = 0;

type DefaultFn = unsafe extern "C" fn() -> Options;
type CreateFn = unsafe extern "C" fn(*const Options) -> Ptr;
type DeleteFn = unsafe extern "C" fn(Ptr);

/// A delegate's three entry points.
#[derive(Clone, Copy)]
struct DelegateApi {
    default: DefaultFn,
    create: CreateFn,
    delete: DeleteFn,
}

/// The C API, loaded.
struct Api {
    model_create_from_file: unsafe extern "C" fn(*const c_char) -> Ptr,
    model_delete: unsafe extern "C" fn(Ptr),
    options_create: unsafe extern "C" fn() -> Ptr,
    options_delete: unsafe extern "C" fn(Ptr),
    options_set_num_threads: unsafe extern "C" fn(Ptr, i32),
    options_add_delegate: unsafe extern "C" fn(Ptr, Ptr),
    interpreter_create: unsafe extern "C" fn(Ptr, Ptr) -> Ptr,
    interpreter_delete: unsafe extern "C" fn(Ptr),
    allocate_tensors: unsafe extern "C" fn(Ptr) -> Status,
    invoke: unsafe extern "C" fn(Ptr) -> Status,
    input_count: unsafe extern "C" fn(Ptr) -> i32,
    input_tensor: unsafe extern "C" fn(Ptr, i32) -> Ptr,
    output_count: unsafe extern "C" fn(Ptr) -> i32,
    output_tensor: unsafe extern "C" fn(Ptr, i32) -> Ptr,
    tensor_type: unsafe extern "C" fn(Ptr) -> c_int,
    tensor_num_dims: unsafe extern "C" fn(Ptr) -> i32,
    tensor_dim: unsafe extern "C" fn(Ptr, i32) -> i32,
    tensor_name: unsafe extern "C" fn(Ptr) -> *const c_char,
    copy_from_buffer: unsafe extern "C" fn(Ptr, *const c_void, usize) -> Status,
    copy_to_buffer: unsafe extern "C" fn(Ptr, *mut c_void, usize) -> Status,
    version: unsafe extern "C" fn() -> *const c_char,
    /// For the probe delegate (`Probe`), if the library has the opaque delegate API.
    probe: Option<ProbeApi>,
    xnnpack: Option<DelegateApi>,
    nnapi: Option<DelegateApi>,
    gpu: Option<DelegateApi>,
    /// Kept open for as long as the function pointers above are used.
    _libs: Vec<Library>,
}

/// # Safety
/// `T` must be the symbol's C signature.
unsafe fn sym<T: Copy>(lib: &Library, name: &str) -> Result<T, String> {
    let n = format!("{name}\0");
    lib.get::<T>(n.as_bytes()).map(|s| *s).map_err(|e| format!("{name}: {e}"))
}

unsafe fn delegate_api(lib: &Library, default: &str, create: &str, delete: &str) -> Option<DelegateApi> {
    Some(DelegateApi { default: sym(lib, default).ok()?, create: sym(lib, create).ok()?, delete: sym(lib, delete).ok()? })
}

fn library_path() -> PathBuf {
    std::env::var_os("ROBOCAR_TFLITE_LIB").map(PathBuf::from).unwrap_or_else(|| "libtensorflowlite_c.so".into())
}

impl Api {
    fn load() -> Result<Api, String> {
        Api::load_from(&library_path())
    }

    fn load_from(path: &Path) -> Result<Api, String> {
        // SAFETY: loading TensorFlow Lite runs its static initializers, which are fine to
        // run in any thread; every symbol below is declared with its c_api.h signature.
        unsafe {
            let lib = Library::new(path).map_err(|e| format!("cannot load {}: {e}", path.display()))?;
            let gpu_names = ("TfLiteGpuDelegateOptionsV2Default", "TfLiteGpuDelegateV2Create", "TfLiteGpuDelegateV2Delete");
            let mut libs = Vec::new();
            let mut gpu = delegate_api(&lib, gpu_names.0, gpu_names.1, gpu_names.2);
            if gpu.is_none() {
                let gpu_lib = path.with_file_name("libtensorflowlite_gpu_delegate.so");
                let gpu_path = if gpu_lib.exists() { gpu_lib } else { "libtensorflowlite_gpu_delegate.so".into() };
                if let Ok(l) = Library::new(&gpu_path) {
                    gpu = delegate_api(&l, gpu_names.0, gpu_names.1, gpu_names.2);
                    libs.push(l);
                }
            }
            let mut api = Api {
                model_create_from_file: sym(&lib, "TfLiteModelCreateFromFile")?,
                model_delete: sym(&lib, "TfLiteModelDelete")?,
                options_create: sym(&lib, "TfLiteInterpreterOptionsCreate")?,
                options_delete: sym(&lib, "TfLiteInterpreterOptionsDelete")?,
                options_set_num_threads: sym(&lib, "TfLiteInterpreterOptionsSetNumThreads")?,
                options_add_delegate: sym(&lib, "TfLiteInterpreterOptionsAddDelegate")?,
                interpreter_create: sym(&lib, "TfLiteInterpreterCreate")?,
                interpreter_delete: sym(&lib, "TfLiteInterpreterDelete")?,
                allocate_tensors: sym(&lib, "TfLiteInterpreterAllocateTensors")?,
                invoke: sym(&lib, "TfLiteInterpreterInvoke")?,
                input_count: sym(&lib, "TfLiteInterpreterGetInputTensorCount")?,
                input_tensor: sym(&lib, "TfLiteInterpreterGetInputTensor")?,
                output_count: sym(&lib, "TfLiteInterpreterGetOutputTensorCount")?,
                output_tensor: sym(&lib, "TfLiteInterpreterGetOutputTensor")?,
                tensor_type: sym(&lib, "TfLiteTensorType")?,
                tensor_num_dims: sym(&lib, "TfLiteTensorNumDims")?,
                tensor_dim: sym(&lib, "TfLiteTensorDim")?,
                tensor_name: sym(&lib, "TfLiteTensorName")?,
                copy_from_buffer: sym(&lib, "TfLiteTensorCopyFromBuffer")?,
                copy_to_buffer: sym(&lib, "TfLiteTensorCopyToBuffer")?,
                version: sym(&lib, "TfLiteVersion")?,
                probe: (|| {
                    Some(ProbeApi {
                        create: sym(&lib, "TfLiteOpaqueDelegateCreate").ok()?,
                        delete: sym(&lib, "TfLiteOpaqueDelegateDelete").ok()?,
                        plan: sym(&lib, "TfLiteOpaqueContextGetExecutionPlan").ok()?,
                        node: sym(&lib, "TfLiteOpaqueContextGetNodeAndRegistration").ok()?,
                        code: sym(&lib, "TfLiteOperatorGetBuiltInCode").ok()?,
                    })
                })(),
                xnnpack: delegate_api(&lib, "TfLiteXNNPackDelegateOptionsDefault", "TfLiteXNNPackDelegateCreate", "TfLiteXNNPackDelegateDelete"),
                nnapi: delegate_api(&lib, "TfLiteNnapiDelegateOptionsDefault", "TfLiteNnapiDelegateCreate", "TfLiteNnapiDelegateDelete"),
                gpu,
                _libs: Vec::new(),
            };
            libs.insert(0, lib);
            api._libs = libs;
            Ok(api)
        }
    }
}

/// One NNAPI device, as Android lists it (API 29+).
#[derive(Clone, Debug)]
pub struct NnapiDevice {
    pub name: String,
    /// ANEURALNETWORKS_DEVICE_*: 1 other, 2 CPU, 3 GPU, 4 accelerator.
    pub kind: i32,
}

/// NNAPI's devices (libneuralnetworks.so, Android 10+); empty elsewhere.
pub fn nnapi_devices() -> Vec<NnapiDevice> {
    // SAFETY: the signatures are those of NeuralNetworks.h (API 29); the device handles
    // and names are owned by the runtime and live as long as the process.
    unsafe {
        let Ok(lib) = Library::new("libneuralnetworks.so") else { return Vec::new() };
        let f = || -> Result<Vec<NnapiDevice>, String> {
            let count: unsafe extern "C" fn(*mut u32) -> c_int = sym(&lib, "ANeuralNetworks_getDeviceCount")?;
            let get: unsafe extern "C" fn(u32, *mut Ptr) -> c_int = sym(&lib, "ANeuralNetworks_getDevice")?;
            let name: unsafe extern "C" fn(Ptr, *mut *const c_char) -> c_int = sym(&lib, "ANeuralNetworksDevice_getName")?;
            let kind: unsafe extern "C" fn(Ptr, *mut i32) -> c_int = sym(&lib, "ANeuralNetworksDevice_getType")?;
            let mut n = 0u32;
            if count(&mut n) != 0 {
                return Err("getDeviceCount failed".into());
            }
            let mut out = Vec::new();
            for i in 0..n {
                let (mut d, mut p, mut k) = (std::ptr::null_mut(), std::ptr::null(), 0i32);
                if get(i, &mut d) != 0 || name(d, &mut p) != 0 || p.is_null() || kind(d, &mut k) != 0 {
                    continue;
                }
                out.push(NnapiDevice { name: CStr::from_ptr(p).to_string_lossy().into_owned(), kind: k });
            }
            Ok(out)
        };
        // Libraries of the platform are never unloaded, so the names stay valid.
        let devices = f().unwrap_or_default();
        std::mem::forget(lib);
        devices
    }
}

/// Runs `f` with this process's stderr (fd 2) going into a pipe; returns what was written.
/// TFLite writes its log lines (delegate created, OpenCL or OpenGL, ops a delegate does
/// not support, errors) there as well as to logcat. Other threads' stderr is caught too
/// for that moment; an app's stderr goes nowhere anyway.
fn capture_stderr<T>(f: impl FnOnce() -> T) -> (T, String) {
    use std::io::Read;
    use std::os::fd::FromRawFd;
    // One capture at a time in the process: two at once (models loading on two threads)
    // would each save the other's pipe as "the old stderr" and put it back, so that one
    // pipe never closed and its reader (and the load) waited forever.
    static ONE_AT_A_TIME: Mutex<()> = Mutex::new(());
    let _one = ONE_AT_A_TIME.lock().unwrap_or_else(|e| e.into_inner());
    // SAFETY: plain fd juggling; every fd made here is closed or owned by a File.
    unsafe {
        let mut fds = [0 as c_int; 2];
        if libc::pipe(fds.as_mut_ptr()) != 0 {
            return (f(), String::new());
        }
        let saved = libc::dup(2);
        libc::dup2(fds[1], 2);
        libc::close(fds[1]);
        let mut reader = std::fs::File::from_raw_fd(fds[0]);
        // Drained while `f` runs, so a long log cannot fill the pipe and block TFLite.
        let drain = std::thread::spawn(move || {
            let mut s = Vec::new();
            let _ = reader.read_to_end(&mut s);
            String::from_utf8_lossy(&s).into_owned()
        });
        let out = f();
        libc::dup2(saved, 2);
        libc::close(saved);
        (out, drain.join().unwrap_or_default())
    }
}

/// What a delegate took is not in the C API, so it is measured with a delegate of our own,
/// applied after the real one: TFLite calls its Prepare with the execution plan as the
/// real delegate left it, where each node is either one of the delegate's kernels
/// (builtin code DELEGATE) or an op left to the CPU. It takes nothing itself.
#[derive(Clone, Copy)]
struct ProbeApi {
    create: unsafe extern "C" fn(*const DelegateBuilder) -> Ptr,
    delete: DeleteFn,
    plan: unsafe extern "C" fn(Ptr, *mut *const c_int) -> Status,
    node: unsafe extern "C" fn(Ptr, c_int, *mut Ptr, *mut Ptr) -> Status,
    code: unsafe extern "C" fn(Ptr) -> c_int,
}

/// TfLiteOpaqueDelegateBuilder (core/c/common.h).
#[repr(C)]
struct DelegateBuilder {
    data: *mut c_void,
    prepare: Option<unsafe extern "C" fn(Ptr, Ptr, *mut c_void) -> Status>,
    copy_from_buffer_handle: Option<unsafe extern "C" fn()>,
    copy_to_buffer_handle: Option<unsafe extern "C" fn()>,
    free_buffer_handle: Option<unsafe extern "C" fn()>,
    flags: i64,
}

/// kTfLiteBuiltinDelegate
const BUILTIN_DELEGATE: c_int = 51;

/// The probe's findings: delegate kernels and the builtin codes of the other nodes in the
/// plan; None until run.
struct Probe {
    api: ProbeApi,
    counts: Option<(usize, Vec<c_int>)>,
}

unsafe extern "C" fn probe_prepare(context: Ptr, _delegate: Ptr, data: *mut c_void) -> Status {
    // SAFETY: `data` is the Probe given to the builder, alive while the delegate is; the
    // plan is a TfLiteIntArray { int size; int data[]; } owned by the context.
    let probe = &mut *(data as *mut Probe);
    let mut plan: *const c_int = std::ptr::null();
    if (probe.api.plan)(context, &mut plan) != OK || plan.is_null() {
        return OK;
    }
    let (mut kernels, mut others) = (0, Vec::new());
    for i in 0..*plan {
        let (mut node, mut reg) = (std::ptr::null_mut(), std::ptr::null_mut());
        if (probe.api.node)(context, *plan.add(1 + i as usize), &mut node, &mut reg) != OK || reg.is_null() {
            return OK;
        }
        match (probe.api.code)(reg) {
            BUILTIN_DELEGATE => kernels += 1,
            code => others.push(code),
        }
    }
    probe.counts = Some((kernels, others));
    OK
}

impl Probe {
    /// A probe delegate (to add to the interpreter options last) and where its findings
    /// will be. The Box must outlive the delegate.
    fn new(api: &Api) -> Option<(Ptr, Box<Probe>)> {
        let api = api.probe?;
        let mut probe = Box::new(Probe { api, counts: None });
        let b = DelegateBuilder {
            data: (&mut *probe as *mut Probe).cast(),
            prepare: Some(probe_prepare),
            copy_from_buffer_handle: None,
            copy_to_buffer_handle: None,
            free_buffer_handle: None,
            flags: 0,
        };
        // SAFETY: Create copies the builder.
        let d = unsafe { (api.create)(&b) };
        (!d.is_null()).then_some((d, probe))
    }
}

/// The number of ops in the model at `path`: the plan a probe sees with no other delegate.
fn count_ops(api: &Api, path: &CStr) -> Option<usize> {
    let (d, probe) = Probe::new(api)?;
    // SAFETY: create/delete pairs of the C API; the interpreter is deleted before the probe.
    unsafe {
        let model = (api.model_create_from_file)(path.as_ptr());
        let options = (api.options_create)();
        (api.options_add_delegate)(options, d);
        let interp = if model.is_null() { std::ptr::null_mut() } else { (api.interpreter_create)(model, options) };
        if !interp.is_null() {
            (api.interpreter_delete)(interp);
        }
        (api.options_delete)(options);
        if !model.is_null() {
            (api.model_delete)(model);
        }
        (api.probe?.delete)(d);
    }
    probe.counts.as_ref().map(|(k, o)| k + o.len())
}

/// TFLite's name of a builtin op this crate writes (`flatbuf::builtin_code`).
fn op_name(code: c_int) -> String {
    let name = match code {
        0 => "ADD",
        2 => "CONCATENATION",
        3 => "CONV_2D",
        4 => "DEPTHWISE_CONV_2D",
        14 => "LOGISTIC",
        17 => "MAX_POOL_2D",
        18 => "MUL",
        22 => "RESHAPE",
        25 => "SOFTMAX",
        34 => "PAD",
        39 => "TRANSPOSE",
        41 => "SUB",
        42 => "DIV",
        45 => "STRIDED_SLICE",
        49 => "SPLIT",
        97 => "RESIZE_NEAREST_NEIGHBOR",
        126 => "BATCH_MATMUL",
        c => return format!("op {c}"),
    };
    name.into()
}

/// "XNNPACK CPU, 4 threads", "XNNPACK CPU, 1 thread": what runs the model on the CPU.
fn cpu_label(what: &str, threads: usize) -> String {
    format!("{what}, {threads} thread{}", if threads == 1 { "" } else { "s" })
}

/// "LOGISTIC x2, SUB" for the ops a delegate left.
fn left_ops(codes: &[c_int]) -> String {
    let mut counts: Vec<(c_int, usize)> = Vec::new();
    for &c in codes {
        match counts.iter_mut().find(|(k, _)| *k == c) {
            Some((_, n)) => *n += 1,
            None => counts.push((c, 1)),
        }
    }
    counts.iter().map(|&(c, n)| if n == 1 { op_name(c) } else { format!("{} x{n}", op_name(c)) }).collect::<Vec<_>>().join(", ")
}

/// `attempt` on each choice in `order` until one works: what it made, and why the ones
/// before it did not (each logged). Err: every reason.
fn first_that_works<T>(order: &[Choice], mut attempt: impl FnMut(Choice) -> Result<T, String>) -> Result<(T, Vec<String>), String> {
    let mut skipped = Vec::new();
    for &choice in order {
        match attempt(choice) {
            Ok(t) => return Ok((t, skipped)),
            Err(why) => {
                log::warn!("TensorFlow Lite: {why}");
                skipped.push(why);
            }
        }
    }
    Err(skipped.join("; "))
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Choice {
    Npu,
    Gpu,
    Cpu,
}

/// An interpreter with its delegate. Everything is freed in Drop, interpreter first.
struct Interp {
    interp: Ptr,
    options: Ptr,
    model: Ptr,
    delegate: Option<(Ptr, DeleteFn)>,
    /// The NNAPI device name given to the delegate, kept for as long as the delegate.
    _accel_name: Option<CString>,
    /// The probe delegate and its findings, kept for as long as the interpreter.
    probe: Option<(Ptr, Box<Probe>)>,
}

// SAFETY: a TfLiteInterpreter may be used from any thread, one at a time (the Mutex in
// Model); see the note on OpenGL ES at the top.
unsafe impl Send for Interp {}

/// A .tflite model ready to run. Send + Sync; runs one inference at a time.
pub struct Model {
    /// Shared with the attempts that came before (see `load`).
    api: Arc<Api>,
    interp: Mutex<Interp>,
    device: String,
    /// The ONNX model's input, NCHW.
    input_shape: [usize; 4],
}

// SAFETY: the Api is only function pointers and the libraries they live in.
unsafe impl Send for Api {}
unsafe impl Sync for Api {}

impl Model {
    /// Loads a .tflite file made by `onnx2tflite` and makes it ready to run on `accel`
    /// (falling back as described in the module doc), with `threads` CPU threads for
    /// whatever runs on the CPU. Runs one warm-up inference, whose time `device()` reports.
    pub fn load(path: &Path, accel: Accelerator, threads: usize) -> Result<Model, String> {
        let api = Arc::new(Api::load()?);
        let threads = threads.max(1);
        // The path's own bytes: a lossy UTF-8 conversion would name another file.
        let cpath = CString::new(std::os::unix::ffi::OsStrExt::as_bytes(path.as_os_str())).map_err(|e| format!("{}: {e}", path.display()))?;
        let order: &[Choice] = match accel {
            Accelerator::Auto => &[Choice::Npu, Choice::Gpu, Choice::Cpu],
            Accelerator::Npu => &[Choice::Npu, Choice::Cpu],
            Accelerator::Gpu => &[Choice::Gpu, Choice::Cpu],
            Accelerator::Cpu => &[Choice::Cpu],
        };
        let total = count_ops(&api, &cpath);
        let (mut m, skipped) = first_that_works(order, |choice| {
            let (interp, device) = Self::try_load(&api, &cpath, choice, threads, total)?;
            let mut m = Model { api: api.clone(), interp: Mutex::new(interp), device, input_shape: [0; 4] };
            m.input_shape = m.check_io()?;
            // A delegate can take the graph and still fail when it runs (a driver that
            // cannot compile a kernel, a GPU out of memory): that one is skipped too, and
            // the model dropped (freeing its delegate) before the next is tried.
            let input = vec![0.5f32; m.input_shape.iter().product()];
            let t = Instant::now();
            m.run(&input).map_err(|e| format!("{}: warm-up run failed: {e}", m.device))?;
            m.device += &format!(", {} ms", t.elapsed().as_millis());
            Ok(m)
        })?;
        if !skipped.is_empty() {
            m.device += &format!(" ({})", skipped.join("; "));
        }
        Ok(m)
    }

    /// Makes the interpreter with the delegate of `choice`. Ok: the interpreter and the
    /// device line; Err: why this choice cannot run the model.
    fn try_load(api: &Api, path: &CStr, choice: Choice, threads: usize, total: Option<usize>) -> Result<(Interp, String), String> {
        // The delegate's options, and what to call the device.
        let mut accel_name = None;
        let (delegate, label) = match choice {
            Choice::Npu => {
                let d = api.nnapi.ok_or("no NNAPI delegate in the TensorFlow Lite library")?;
                let devices = nnapi_devices();
                // A dedicated accelerator; an NNAPI GPU only when the GPU delegate is missing
                // (it knows the GPU better than most NNAPI GPU drivers).
                let pick = devices.iter().find(|d| d.kind == 4).or_else(|| devices.iter().find(|d| d.kind == 3 && api.gpu.is_none()));
                let Some(dev) = pick else {
                    let list: Vec<String> = devices.iter().map(|d| format!("{} (type {})", d.name, d.kind)).collect();
                    return Err(format!("NNAPI: no accelerator among [{}]", list.join(", ")));
                };
                let name = CString::new(dev.name.clone()).map_err(|e| e.to_string())?;
                // SAFETY: Default fills a TfLiteNnapiDelegateOptions into the larger buffer.
                let mut o = unsafe { (d.default)() };
                o.set_i32(nnapi_opt::PREFERENCE, nnapi_opt::SUSTAINED_SPEED);
                o.set_ptr(nnapi_opt::ACCELERATOR_NAME, name.as_ptr());
                o.set_i32(nnapi_opt::DISALLOW_CPU, 1);
                o.set_i32(nnapi_opt::ALLOW_FP16, 1);
                let kind = if dev.kind == 4 { "TPU/NPU" } else { "GPU" };
                // SAFETY: the options are read during Create; the name is copied by the delegate.
                let p = unsafe { (d.create)(&o) };
                accel_name = Some(name);
                (Some((p, d.delete)), format!("NNAPI {} ({kind})", dev.name))
            }
            Choice::Gpu => {
                let d = api.gpu.ok_or("no GPU delegate in the TensorFlow Lite library")?;
                // SAFETY: as above, for TfLiteGpuDelegateOptionsV2.
                let mut o = unsafe { (d.default)() };
                o.set_i32(gpu_opt::PRECISION_LOSS, 1);
                o.set_i32(gpu_opt::PREFERENCE, gpu_opt::SUSTAINED_SPEED);
                o.set_i32(gpu_opt::PRIORITY1, gpu_opt::MIN_LATENCY);
                o.set_i32(gpu_opt::PRIORITY2, gpu_opt::AUTO);
                o.set_i32(gpu_opt::PRIORITY3, gpu_opt::AUTO);
                let p = unsafe { (d.create)(&o) };
                (Some((p, d.delete)), "GPU delegate".to_string())
            }
            Choice::Cpu => match api.xnnpack {
                Some(d) => {
                    // SAFETY: as above, for TfLiteXNNPackDelegateOptions.
                    let mut o = unsafe { (d.default)() };
                    o.set_i32(XNNPACK_THREADS, threads as i32);
                    let p = unsafe { (d.create)(&o) };
                    (Some((p, d.delete)), cpu_label("XNNPACK CPU", threads))
                }
                None => (None, cpu_label("CPU", threads)),
            },
        };
        if let Some((p, _)) = delegate {
            if p.is_null() {
                return Err(format!("{label}: the delegate could not be created"));
            }
        }
        // SAFETY: the C API's create/delete pairs; every pointer is checked for null and
        // freed on every path (Interp's owner frees the rest).
        unsafe {
            let probe = if delegate.is_some() { Probe::new(api) } else { None };
            let free_delegates = || {
                if let Some((p, del)) = delegate {
                    del(p)
                }
                if let (Some((p, _)), Some(pa)) = (&probe, api.probe) {
                    (pa.delete)(*p)
                }
            };
            let model = (api.model_create_from_file)(path.as_ptr());
            if model.is_null() {
                free_delegates();
                return Err(format!("TensorFlow Lite {} cannot read {}", CStr::from_ptr((api.version)()).to_string_lossy(), path.to_string_lossy()));
            }
            let options = (api.options_create)();
            (api.options_set_num_threads)(options, threads as i32);
            if let Some((p, _)) = delegate {
                (api.options_add_delegate)(options, p);
            }
            // Last, so that it sees what the real delegate did.
            if let Some((p, _)) = &probe {
                (api.options_add_delegate)(options, *p);
            }
            let (interp, log) = capture_stderr(|| {
                let i = (api.interpreter_create)(model, options);
                if !i.is_null() && (api.allocate_tensors)(i) != OK {
                    (api.interpreter_delete)(i);
                    return std::ptr::null_mut();
                }
                i
            });
            for l in log.lines() {
                log::info!("TensorFlow Lite: {l}");
            }
            let fail = |why: String| {
                if !interp.is_null() {
                    (api.interpreter_delete)(interp);
                }
                free_delegates();
                (api.options_delete)(options);
                (api.model_delete)(model);
                let errors: Vec<&str> = log.lines().filter(|l| l.contains("ERROR")).collect();
                Err(if errors.is_empty() { why } else { format!("{why}: {}", errors.join(" ")) })
            };
            if interp.is_null() {
                return fail(format!("{label}: the interpreter could not be made"));
            }
            let mut device = label;
            if choice == Choice::Gpu {
                if log.contains("OpenCL") {
                    device += " (OpenCL)";
                } else if log.contains("OpenGL") {
                    device += " (OpenGL ES)";
                }
            }
            // (ops the delegate took, ops in the model, the ops it left)
            let taken = probe.as_ref().and_then(|(_, p)| p.counts.as_ref()).zip(total).map(|((_, others), total)| (total.saturating_sub(others.len()), total, left_ops(others)));
            if choice != Choice::Cpu {
                match taken {
                    Some((0, _, _)) => return fail(format!("{device}: took none of the ops")),
                    Some((n, total, _)) if n == total => device += &format!(", {n}/{total} ops"),
                    Some((n, total, left)) => device += &format!(", {n}/{total} ops (CPU: {left})"),
                    None => device += ", partial delegation unknown",
                }
            } else {
                if delegate.is_none() && log.contains("XNNPACK") {
                    // The library applies XNNPACK by itself.
                    device = cpu_label("XNNPACK CPU", threads);
                }
                // Ops XNNPACK does not take run on TFLite's slower built-in kernels.
                if let Some((n, total, left)) = taken.filter(|(n, total, _)| n < total) {
                    device += &format!(", {n}/{total} ops on XNNPACK (not: {left})");
                }
            }
            Ok((Interp { interp, options, model, delegate, _accel_name: accel_name, probe }, device))
        }
    }

    /// Checks the model has one float input [1,H,W,3]-like NHWC image and float outputs;
    /// returns the input as NCHW.
    fn check_io(&self) -> Result<[usize; 4], String> {
        let it = self.interp.lock().unwrap();
        let a = &self.api;
        // SAFETY: tensors of a live interpreter, indices within the counts.
        unsafe {
            if (a.input_count)(it.interp) != 1 {
                return Err("the model must have exactly one input".into());
            }
            let t = (a.input_tensor)(it.interp, 0);
            let dims: Vec<usize> = (0..(a.tensor_num_dims)(t)).map(|d| (a.tensor_dim)(t, d) as usize).collect();
            if (a.tensor_type)(t) != FLOAT32 || dims.len() != 4 {
                return Err(format!("the input must be a float32 NHWC image, not {dims:?}"));
            }
            for i in 0..(a.output_count)(it.interp) {
                if (a.tensor_type)((a.output_tensor)(it.interp, i)) != FLOAT32 {
                    return Err(format!("output {i} is not float32"));
                }
            }
            Ok([dims[0], dims[3], dims[1], dims[2]])
        }
    }

    /// Runs the model on `input`, NCHW (1x3xHxW, as the ONNX model takes it); returns the
    /// outputs (see `Output`).
    pub fn run(&self, input: &[f32]) -> Result<Vec<Output>, String> {
        let [n, c, h, w] = self.input_shape;
        if input.len() != n * c * h * w {
            return Err(format!("input has {} values, the model takes {:?}", input.len(), self.input_shape));
        }
        // The .tflite input is NHWC (see onnx2tflite).
        let mut nhwc = vec![0f32; input.len()];
        for b in 0..n {
            for ch in 0..c {
                let plane = &input[(b * c + ch) * h * w..][..h * w];
                for (i, &v) in plane.iter().enumerate() {
                    nhwc[(b * h * w + i) * c + ch] = v;
                }
            }
        }
        let it = self.interp.lock().map_err(|_| "the model failed in another thread")?;
        let a = &self.api;
        // SAFETY: tensors of a live interpreter; the copies are bounds-checked by TFLite
        // against the byte sizes given.
        unsafe {
            let t = (a.input_tensor)(it.interp, 0);
            if (a.copy_from_buffer)(t, nhwc.as_ptr().cast(), nhwc.len() * 4) != OK {
                return Err("input size does not match the model".into());
            }
            if (a.invoke)(it.interp) != OK {
                return Err("TensorFlow Lite: Invoke failed (see the log)".into());
            }
            (0..(a.output_count)(it.interp))
                .map(|i| {
                    let t = (a.output_tensor)(it.interp, i);
                    let shape: Vec<usize> = (0..(a.tensor_num_dims)(t)).map(|d| (a.tensor_dim)(t, d) as usize).collect();
                    let mut data = vec![0f32; shape.iter().product()];
                    if (a.copy_to_buffer)(t, data.as_mut_ptr().cast(), data.len() * 4) != OK {
                        return Err(format!("output {i}: size mismatch"));
                    }
                    let name = CStr::from_ptr((a.tensor_name)(t)).to_string_lossy().into_owned();
                    Ok(Output { name, shape, data })
                })
                .collect()
        }
    }

    /// What runs the model, for the status line: e.g. "GPU delegate (OpenCL), 368/368 ops,
    /// 18 ms" or "XNNPACK CPU, 4 threads, 95 ms (GPU delegate: ...)" (the warm-up time).
    pub fn device(&self) -> String {
        self.device.clone()
    }

    /// The ONNX model's input shape, NCHW.
    pub fn input_shape(&self) -> [usize; 4] {
        self.input_shape
    }
}

impl Drop for Model {
    fn drop(&mut self) {
        let it = self.interp.get_mut().unwrap_or_else(|e| e.into_inner());
        // SAFETY: each pointer was made by the matching create call and is freed once,
        // the interpreter before the delegate it uses.
        unsafe {
            (self.api.interpreter_delete)(it.interp);
            if let Some((p, del)) = it.delegate {
                del(p);
            }
            if let (Some((p, _)), Some(pa)) = (&it.probe, self.api.probe) {
                (pa.delete)(*p);
            }
            (self.api.options_delete)(it.options);
            (self.api.model_delete)(it.model);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stderr_is_captured() {
        // Straight to fd 2: the test harness captures eprintln! before it gets there.
        let (v, log) = capture_stderr(|| {
            let msg = b"hello from stderr\n";
            unsafe { libc::write(2, msg.as_ptr().cast(), msg.len()) };
            7
        });
        assert_eq!(v, 7);
        assert!(log.contains("hello from stderr"), "{log:?}");
    }

    /// Captures on several threads at once each get their own lines and all end (they
    /// used to swap each other's saved stderr, and one waited forever for its pipe to
    /// close: two models loading at once hung).
    #[test]
    fn stderr_captures_on_several_threads_all_end() {
        let threads: Vec<_> = (0..8)
            .map(|i| {
                std::thread::spawn(move || {
                    for _ in 0..20 {
                        let (_, log) = capture_stderr(|| {
                            let msg = format!("thread {i}\n");
                            unsafe { libc::write(2, msg.as_ptr().cast(), msg.len()) };
                            std::thread::yield_now();
                        });
                        // (Other tests' TensorFlow Lite may log in between.)
                        let ours: Vec<&str> = log.lines().filter(|l| l.starts_with("thread ")).collect();
                        assert_eq!(ours, [format!("thread {i}")]);
                    }
                })
            })
            .collect();
        let end = std::time::Instant::now() + std::time::Duration::from_secs(20);
        for t in threads {
            while !t.is_finished() {
                assert!(std::time::Instant::now() < end, "a capture never ended");
                std::thread::sleep(std::time::Duration::from_millis(5));
            }
            t.join().unwrap();
        }
    }

    #[test]
    fn a_missing_or_wrong_library_is_an_error() {
        let e = Api::load_from(Path::new("/nonexistent/libtensorflowlite_c.so")).err().unwrap();
        assert!(e.starts_with("cannot load /nonexistent/libtensorflowlite_c.so"), "{e}");
        // A library that is not TensorFlow Lite: the first symbol it lacks is named. (The C
        // library by its glibc name; on a host without one there is nothing to check.)
        let e = Api::load_from(Path::new("libc.so.6")).err().unwrap();
        assert!(e.starts_with("TfLiteModelCreateFromFile") || e.starts_with("cannot load libc.so.6"), "{e}");
    }

    /// The fallback order: each choice is tried until one works (loading, checking and
    /// the warm-up run all count), and why the ones before failed is kept.
    #[test]
    fn the_first_choice_that_works_is_taken() {
        let mut tried = Vec::new();
        let (got, skipped) = first_that_works(&[Choice::Npu, Choice::Gpu, Choice::Cpu], |c| {
            tried.push(c);
            match c {
                Choice::Npu => Err("NNAPI: no accelerator".to_string()),
                Choice::Gpu => Err("GPU delegate: warm-up run failed: Invoke failed".to_string()),
                Choice::Cpu => Ok("cpu"),
            }
        })
        .unwrap();
        assert_eq!((got, tried), ("cpu", vec![Choice::Npu, Choice::Gpu, Choice::Cpu]));
        assert_eq!(skipped, ["NNAPI: no accelerator", "GPU delegate: warm-up run failed: Invoke failed"]);
        let (_, skipped) = first_that_works(&[Choice::Gpu, Choice::Cpu], |_| Ok::<_, String>(1)).unwrap();
        assert!(skipped.is_empty());
        let e = first_that_works(&[Choice::Gpu, Choice::Cpu], |c| Err::<(), _>(format!("{c:?} failed"))).unwrap_err();
        assert_eq!(e, "Gpu failed; Cpu failed");
    }

    /// "1 thread", not "1 threads" (the status line said so on a phone set to one thread).
    #[test]
    fn thread_counts_in_the_device_line() {
        assert_eq!(cpu_label("XNNPACK CPU", 1), "XNNPACK CPU, 1 thread");
        assert_eq!(cpu_label("XNNPACK CPU", 4), "XNNPACK CPU, 4 threads");
        assert_eq!(cpu_label("CPU", 0), "CPU, 0 threads");
    }

    #[test]
    fn op_names_for_the_status_line() {
        assert_eq!(left_ops(&[14, 14, 41, 3, 14, 999]), "LOGISTIC x3, SUB, CONV_2D, op 999");
        assert_eq!(left_ops(&[]), "");
    }
}
