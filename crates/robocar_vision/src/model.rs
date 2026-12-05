//! The GPU model on a thread of its own.
//!
//! Loading the model takes a while (about 20 s the first time, while the driver compiles
//! the kernels), and a GPU can fail in ways the frame loop cannot handle in line: an
//! error, a panic (wgpu's answer to a validation or internal error) or a call into the
//! driver that never returns. None of that may stop the cone detector or `scan/depth`.
//! So the model is loaded and run by its own thread, and the frame loop only ever waits a
//! bounded time for it. After a failure the model is loaded again, later and later (up to
//! a minute apart). A thread stuck in the driver is left behind, a few times at most.

use image::RgbImage;
use std::any::Any;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicU8, Ordering};
use std::sync::{mpsc, Arc};
use std::time::{Duration, Instant};

/// What the model has for one frame.
#[derive(Debug, PartialEq)]
pub enum Answer<T> {
    Done(T),
    /// Still loading, or waiting to be loaded again after a failure.
    NotReady,
    /// The model failed on this frame; why.
    Failed(String),
}

/// Failed frames in a row before the model is loaded afresh.
const MAX_FAILURES: u32 = 3;
/// Threads left stuck in the driver before the model is given up until the node restarts
/// (each keeps its GPU buffers).
const MAX_STUCK: u32 = 3;

const LOADING: u8 = 0;
const READY: u8 = 1;
const FAILED: u8 = 2;

type Job = (Arc<RgbImage>, f32);
type Run<M, T> = dyn Fn(&M, &RgbImage, f32) -> anyhow::Result<T> + Send + Sync;

struct Worker<T> {
    status: Arc<AtomicU8>,
    jobs: mpsc::Sender<Job>,
    answers: mpsc::Receiver<Result<T, String>>,
}

enum State<T> {
    Running(Worker<T>),
    /// Load (again) at this time.
    Idle(Instant),
    /// Given up until the node restarts.
    Off,
}

/// A model of type `M` that turns an image and a minimum score into a `T`.
pub struct GpuModel<M, T> {
    load: Arc<dyn Fn() -> Option<M> + Send + Sync>,
    run: Arc<Run<M, T>>,
    state: State<T>,
    /// Longest wait for one frame.
    pub timeout: Duration,
    /// Wait before loading again after a failure: the first, and the longest it grows to.
    pub retry: (Duration, Duration),
    /// Loads since the last frame that worked.
    reloads: u32,
    failures: u32,
    stuck: u32,
}

impl<M: 'static, T: Send + 'static> GpuModel<M, T> {
    /// Start loading with `load` (None: it failed, and has logged why). `run` is one frame.
    pub fn start(
        load: impl Fn() -> Option<M> + Send + Sync + 'static,
        run: impl Fn(&M, &RgbImage, f32) -> anyhow::Result<T> + Send + Sync + 'static,
    ) -> GpuModel<M, T> {
        let retry = (Duration::from_secs(5), Duration::from_secs(60));
        GpuModel {
            load: Arc::new(load),
            run: Arc::new(run),
            state: State::Idle(Instant::now()),
            timeout: Duration::from_secs(3),
            retry,
            reloads: 0,
            failures: 0,
            stuck: 0,
        }
    }

    fn spawn(&self) -> Worker<T> {
        let status = Arc::new(AtomicU8::new(LOADING));
        let (jobs, job_rx) = mpsc::channel::<Job>();
        let (answer_tx, answers) = mpsc::channel();
        let (load, run, st) = (self.load.clone(), self.run.clone(), status.clone());
        let thread = std::thread::Builder::new().name("gpu-model".into()).spawn(move || {
            let loaded = catch_unwind(AssertUnwindSafe(|| load())).unwrap_or_else(|p| {
                log::error!("loading the GPU model panicked: {}", panic_text(&*p));
                None
            });
            let Some(model) = loaded else {
                st.store(FAILED, Ordering::SeqCst);
                return;
            };
            st.store(READY, Ordering::SeqCst);
            // Ends when the frame loop lets go of this worker; the model is dropped here.
            for (img, conf) in job_rx {
                let answer = catch_unwind(AssertUnwindSafe(|| run(&model, &img, conf)))
                    .unwrap_or_else(|p| Err(anyhow::anyhow!("panic: {}", panic_text(&*p))))
                    .map_err(|e| format!("{e:#}"));
                drop(img);
                if answer_tx.send(answer).is_err() {
                    break;
                }
            }
        });
        if let Err(e) = thread {
            log::error!("cannot start the GPU model's thread: {e}");
            status.store(FAILED, Ordering::SeqCst);
        }
        Worker { status, jobs, answers }
    }

    /// Run the model on `img`. Returns at once while the model is not loaded, and after
    /// `timeout` at the latest.
    pub fn detect(&mut self, img: &Arc<RgbImage>, conf: f32) -> Answer<T> {
        if let State::Idle(at) = self.state {
            if Instant::now() < at {
                return Answer::NotReady;
            }
            self.state = State::Running(self.spawn());
        }
        let State::Running(w) = &self.state else { return Answer::NotReady };
        match w.status.load(Ordering::SeqCst) {
            LOADING => return Answer::NotReady,
            FAILED => {
                self.retire(false);
                return Answer::NotReady;
            }
            _ => {}
        }
        let answer = match w.jobs.send((img.clone(), conf)) {
            Ok(()) => w.answers.recv_timeout(self.timeout),
            Err(_) => Err(mpsc::RecvTimeoutError::Disconnected),
        };
        match answer {
            Ok(Ok(t)) => {
                self.failures = 0;
                self.reloads = 0;
                Answer::Done(t)
            }
            Ok(Err(e)) => {
                self.failures += 1;
                if self.failures >= MAX_FAILURES {
                    self.retire(false);
                }
                Answer::Failed(e)
            }
            Err(mpsc::RecvTimeoutError::Timeout) => {
                self.retire(true);
                Answer::Failed(format!("no answer from the GPU in {:.1} s", self.timeout.as_secs_f64()))
            }
            Err(mpsc::RecvTimeoutError::Disconnected) => {
                self.retire(false);
                Answer::Failed("the GPU model's thread ended".into())
            }
        }
    }

    /// Let go of the worker and plan the next load. Its thread ends and drops the model
    /// once its job queue is gone, unless it is `stuck` in the driver.
    fn retire(&mut self, stuck: bool) {
        self.failures = 0;
        self.stuck += u32::from(stuck);
        if self.stuck >= MAX_STUCK {
            log::error!("the GPU stopped answering {MAX_STUCK} times: no GPU model until the node restarts");
            self.state = State::Off;
            return;
        }
        // Twice as long after every load that did not lead to a good frame.
        let wait = self.retry.0.saturating_mul(1 << self.reloads.min(16)).min(self.retry.1);
        self.reloads += 1;
        log::warn!("loading the GPU model again in {:.0} s", wait.as_secs_f64());
        self.state = State::Idle(Instant::now() + wait);
    }
}

/// The message of a caught panic.
pub fn panic_text(p: &(dyn Any + Send)) -> String {
    p.downcast_ref::<&str>().map(|s| s.to_string()).or_else(|| p.downcast_ref::<String>().cloned()).unwrap_or_else(|| "(no message)".into())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicU32;
    use std::sync::Mutex;

    fn frame() -> Arc<RgbImage> {
        Arc::new(RgbImage::new(4, 4))
    }

    /// Ask until the model answers something other than NotReady.
    fn wait<M: 'static>(m: &mut GpuModel<M, u32>) -> Answer<u32> {
        let end = Instant::now() + Duration::from_secs(10);
        loop {
            match m.detect(&frame(), 0.5) {
                Answer::NotReady if Instant::now() < end => std::thread::sleep(Duration::from_millis(2)),
                a => return a,
            }
        }
    }

    fn quick<M: 'static>(mut m: GpuModel<M, u32>) -> GpuModel<M, u32> {
        m.retry = (Duration::from_millis(5), Duration::from_millis(20));
        m.timeout = Duration::from_millis(100);
        m
    }

    #[test]
    fn frames_do_not_wait_for_the_model_to_load() {
        let (go, gate) = mpsc::channel::<()>();
        let gate = Mutex::new(gate);
        let mut m = quick(GpuModel::start(
            move || {
                gate.lock().unwrap().recv().ok();
                Some(7u32)
            },
            |m: &u32, img: &RgbImage, _| Ok(*m + img.width()),
        ));
        let t = Instant::now();
        for _ in 0..50 {
            assert_eq!(m.detect(&frame(), 0.5), Answer::NotReady);
        }
        assert!(t.elapsed() < Duration::from_millis(500));
        go.send(()).unwrap();
        assert_eq!(wait(&mut m), Answer::Done(11));
    }

    #[test]
    fn a_failed_load_is_tried_again() {
        let loads = Arc::new(AtomicU32::new(0));
        let n = loads.clone();
        let mut m = quick(GpuModel::start(
            // The first load fails, the second panics, the third works.
            move || match n.fetch_add(1, Ordering::SeqCst) {
                0 => None,
                1 => panic!("driver fault"),
                _ => Some(1u32),
            },
            |m: &u32, _: &RgbImage, _| Ok(*m),
        ));
        assert_eq!(wait(&mut m), Answer::Done(1));
        assert_eq!(loads.load(Ordering::SeqCst), 3);
    }

    #[test]
    fn an_error_or_a_panic_fails_the_frame_and_then_reloads_the_model() {
        let loads = Arc::new(AtomicU32::new(0));
        let n = loads.clone();
        let calls = AtomicU32::new(0);
        let mut m = quick(GpuModel::start(
            move || Some(n.fetch_add(1, Ordering::SeqCst)),
            // The first model works once, then fails for good; the one loaded after it works.
            move |m: &u32, _: &RgbImage, _| match (*m, calls.fetch_add(1, Ordering::SeqCst)) {
                (0, 0) => Ok(100),
                (0, 1) => anyhow::bail!("device lost"),
                (0, _) => panic!("wgpu error: validation"),
                (m, _) => Ok(200 + m),
            },
        ));
        // A panic takes its time (the message, with RUST_BACKTRACE the whole trace): the
        // answer to this frame must not be "no answer" because the machine was busy.
        m.timeout = Duration::from_secs(10);
        assert_eq!(wait(&mut m), Answer::Done(100));
        assert_eq!(m.detect(&frame(), 0.5), Answer::Failed("device lost".into()));
        for _ in 1..MAX_FAILURES {
            assert_eq!(m.detect(&frame(), 0.5), Answer::Failed("panic: wgpu error: validation".into()));
        }
        assert_eq!(wait(&mut m), Answer::Done(201));
        assert_eq!(loads.load(Ordering::SeqCst), 2);
    }

    #[test]
    fn a_call_that_never_returns_does_not_hold_the_frames() {
        let loads = Arc::new(AtomicU32::new(0));
        let n = loads.clone();
        let mut m = quick(GpuModel::start(
            move || Some(n.fetch_add(1, Ordering::SeqCst)),
            |_: &u32, _: &RgbImage, _| loop {
                std::thread::park();
            },
        ));
        for i in 0..MAX_STUCK {
            let t = Instant::now();
            assert!(matches!(wait(&mut m), Answer::Failed(e) if e.starts_with("no answer")), "round {i}");
            assert!(t.elapsed() < Duration::from_secs(2));
        }
        // Three threads are stuck: the model stays off, and asking costs nothing.
        std::thread::sleep(Duration::from_millis(50));
        assert_eq!(m.detect(&frame(), 0.5), Answer::NotReady);
        assert_eq!(loads.load(Ordering::SeqCst), MAX_STUCK);
    }
}
