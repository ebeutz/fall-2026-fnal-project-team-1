//! The object model on a thread of its own.
//!
//! Loading the model takes a while (seconds: tract optimises the graph, NNAPI compiles it
//! for the phone's accelerator), and an accelerator driver can fail in ways the frame
//! loop cannot handle in line: an error, a panic or a call into the driver that never
//! returns. None of that may stop the cone detector. So the model is loaded and run by
//! its own thread, and the frame loop only ever waits a bounded time for it. After a
//! failure the model is loaded again, later and later (up to a minute apart). A thread
//! stuck in the driver is left behind; a few at most may be stuck at once, and one that
//! comes back (the driver stalled rather than hung) no longer counts.

use image::RgbImage;
use std::any::Any;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicU32, AtomicU8, Ordering};
use std::sync::{mpsc, Arc, Mutex};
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

/// How the model is doing, for the phone's screen and the website.
#[derive(Clone, Debug, PartialEq)]
pub enum Status {
    Loading,
    /// Loaded; what it runs on.
    Ready(String),
    /// It failed (why), and is loaded again at the given time.
    Retrying(String, Instant),
    /// Given up while `MAX_STUCK` of its calls are stuck in the driver (until one of them
    /// returns, or the app restarts); why.
    Off(String),
}

/// Failed frames in a row before the model is loaded afresh.
const MAX_FAILURES: u32 = 3;
/// Threads stuck in the driver at once before the model is given up (each keeps its
/// buffers): until one of them returns, or the app restarts.
const MAX_STUCK: u32 = 3;

const LOADING: u8 = 0;
const READY: u8 = 1;
const FAILED: u8 = 2;

/// A worker thread's life (`Worker::life`): working, let go of by the frame loop while in a
/// call that had not returned (counted as stuck), or ended.
const WORKING: u8 = 0;
const ABANDONED: u8 = 1;
const ENDED: u8 = 2;

type Job = (Arc<RgbImage>, f32);
type Run<M, T> = dyn Fn(&M, &RgbImage, f32) -> anyhow::Result<T> + Send + Sync;
type Load<M> = dyn Fn() -> Result<(M, String), String> + Send + Sync;

struct Worker<T> {
    status: Arc<AtomicU8>,
    /// What the model runs on once loaded, or why it could not be loaded.
    about: Arc<Mutex<String>>,
    jobs: mpsc::Sender<Job>,
    answers: mpsc::Receiver<Result<T, String>>,
    /// WORKING, ABANDONED or ENDED.
    life: Arc<AtomicU8>,
}

enum State<T> {
    Running(Worker<T>),
    /// Load (again) at this time.
    Idle(Instant),
    /// Given up while `MAX_STUCK` calls are stuck.
    Off,
}

/// A model of type `M` that turns an image and a minimum score into a `T`.
pub struct Model<M, T> {
    load: Arc<Load<M>>,
    run: Arc<Run<M, T>>,
    state: State<T>,
    /// Longest wait for one frame.
    pub timeout: Duration,
    /// Wait before loading again after a failure: the first, and the longest it grows to.
    pub retry: (Duration, Duration),
    /// Loads since the last frame that worked.
    reloads: u32,
    failures: u32,
    /// Threads in a call now that they were let go of in: not ended since.
    stuck: Arc<AtomicU32>,
    /// Why the model was last let go of.
    why: Option<String>,
}

impl<M: 'static, T: Send + 'static> Model<M, T> {
    /// Start loading with `load`, which returns the model and what it runs on, or why it
    /// failed. `run` is one frame.
    pub fn start(
        load: impl Fn() -> Result<(M, String), String> + Send + Sync + 'static,
        run: impl Fn(&M, &RgbImage, f32) -> anyhow::Result<T> + Send + Sync + 'static,
    ) -> Model<M, T> {
        let retry = (Duration::from_secs(5), Duration::from_secs(60));
        Model {
            load: Arc::new(load),
            run: Arc::new(run),
            state: State::Idle(Instant::now()),
            timeout: Duration::from_secs(3),
            retry,
            reloads: 0,
            failures: 0,
            stuck: Arc::new(AtomicU32::new(0)),
            why: None,
        }
    }

    /// How the model is doing.
    pub fn status(&self) -> Status {
        match &self.state {
            State::Running(w) => match w.status.load(Ordering::SeqCst) {
                LOADING => Status::Loading,
                READY => Status::Ready(w.about.lock().unwrap().clone()),
                // Failed, and retired at the next frame: it is loaded again after the wait
                // `retire` will plan (it said "trying again in 0 s" until that frame).
                _ => Status::Retrying(w.about.lock().unwrap().clone(), Instant::now() + self.next_wait()),
            },
            State::Idle(at) => match &self.why {
                Some(why) => Status::Retrying(why.clone(), *at),
                None => Status::Loading,
            },
            State::Off => Status::Off(self.why.clone().unwrap_or_default()),
        }
    }

    fn spawn(&self) -> Worker<T> {
        let status = Arc::new(AtomicU8::new(LOADING));
        let (jobs, job_rx) = mpsc::channel::<Job>();
        let (answer_tx, answers) = mpsc::channel();
        let about = Arc::new(Mutex::new(String::new()));
        let life = Arc::new(AtomicU8::new(WORKING));
        let (load, run, st, ab) = (self.load.clone(), self.run.clone(), status.clone(), about.clone());
        let ended = Ended { life: life.clone(), stuck: self.stuck.clone() };
        let thread = std::thread::Builder::new().name("model".into()).spawn(move || {
            // Dropped however the thread ends, after its model.
            let _ended = ended;
            let loaded = catch_unwind(AssertUnwindSafe(|| load())).unwrap_or_else(|p| Err(format!("loading panicked: {}", panic_text(&*p))));
            let model = match loaded {
                Ok((model, on)) => {
                    *ab.lock().unwrap() = on;
                    model
                }
                Err(e) => {
                    log::error!("cannot load the model: {e}");
                    *ab.lock().unwrap() = e;
                    st.store(FAILED, Ordering::SeqCst);
                    return;
                }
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
            log::error!("cannot start the model's thread: {e}");
            *about.lock().unwrap() = format!("cannot start its thread: {e}");
            status.store(FAILED, Ordering::SeqCst);
        }
        Worker { status, about, jobs, answers, life }
    }

    /// Run the model on `img`. Returns at once while the model is not loaded, and after
    /// `timeout` at the latest.
    pub fn detect(&mut self, img: &Arc<RgbImage>, conf: f32) -> Answer<T> {
        if matches!(self.state, State::Off) && self.stuck.load(Ordering::SeqCst) < MAX_STUCK {
            // A stuck call came back: the driver answers again. Loaded again after the
            // usual wait.
            log::warn!("a stuck call to the model returned: loading it again");
            self.state = State::Idle(Instant::now() + self.next_wait());
        }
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
                let why = w.about.lock().unwrap().clone();
                self.retire(false, why);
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
                    self.retire(false, e.clone());
                }
                Answer::Failed(e)
            }
            Err(mpsc::RecvTimeoutError::Timeout) => {
                let e = format!("no answer from the model in {:.1} s", self.timeout.as_secs_f64());
                self.retire(true, e.clone());
                Answer::Failed(e)
            }
            Err(mpsc::RecvTimeoutError::Disconnected) => {
                let e = "the model's thread ended".to_string();
                self.retire(false, e.clone());
                Answer::Failed(e)
            }
        }
    }

    /// The wait before the next load: twice as long after every load that did not lead to a
    /// good frame.
    fn next_wait(&self) -> Duration {
        self.retry.0.saturating_mul(1 << self.reloads.min(16)).min(self.retry.1)
    }

    /// Let go of the worker and plan the next load. Its thread ends and drops the model
    /// once its job queue is gone, unless it is `stuck` in the driver.
    fn retire(&mut self, stuck: bool, why: String) {
        self.failures = 0;
        self.why = Some(why);
        if let (true, State::Running(w)) = (stuck, &self.state) {
            // Counted before it is marked, so that a thread ending just now never takes off
            // what was not added; and not counted if it has already ended.
            self.stuck.fetch_add(1, Ordering::SeqCst);
            if w.life.swap(ABANDONED, Ordering::SeqCst) == ENDED {
                self.stuck.fetch_sub(1, Ordering::SeqCst);
            }
        }
        if self.stuck.load(Ordering::SeqCst) >= MAX_STUCK {
            log::error!("{MAX_STUCK} calls to the model are stuck: no model until one of them returns");
            self.state = State::Off;
            return;
        }
        let wait = self.next_wait();
        self.reloads += 1;
        log::warn!("loading the model again in {:.0} s", wait.as_secs_f64());
        self.state = State::Idle(Instant::now() + wait);
    }
}

/// Dropped when a worker's thread ends: a thread that was counted as stuck is no longer.
struct Ended {
    life: Arc<AtomicU8>,
    stuck: Arc<AtomicU32>,
}

impl Drop for Ended {
    fn drop(&mut self) {
        if self.life.swap(ENDED, Ordering::SeqCst) == ABANDONED {
            self.stuck.fetch_sub(1, Ordering::SeqCst);
        }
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
    fn wait<M: 'static>(m: &mut Model<M, u32>) -> Answer<u32> {
        let end = Instant::now() + Duration::from_secs(10);
        loop {
            match m.detect(&frame(), 0.5) {
                Answer::NotReady if Instant::now() < end => std::thread::sleep(Duration::from_millis(2)),
                a => return a,
            }
        }
    }

    fn quick<M: 'static>(mut m: Model<M, u32>) -> Model<M, u32> {
        m.retry = (Duration::from_millis(5), Duration::from_millis(20));
        m.timeout = Duration::from_millis(100);
        m
    }

    #[test]
    fn frames_do_not_wait_for_the_model_to_load() {
        let (go, gate) = mpsc::channel::<()>();
        let gate = Mutex::new(gate);
        let mut m = quick(Model::start(
            move || {
                gate.lock().unwrap().recv().ok();
                Ok((7u32, "test".into()))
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
        let mut m = quick(Model::start(
            // The first load fails, the second panics, the third works.
            move || match n.fetch_add(1, Ordering::SeqCst) {
                0 => Err("no such file".into()),
                1 => panic!("driver fault"),
                _ => Ok((1u32, "test".into())),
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
        let mut m = quick(Model::start(
            move || Ok((n.fetch_add(1, Ordering::SeqCst), "test".into())),
            // The first model works once, then fails for good; the one loaded after it works.
            move |m: &u32, _: &RgbImage, _| match (*m, calls.fetch_add(1, Ordering::SeqCst)) {
                (0, 0) => Ok(100),
                (0, 1) => anyhow::bail!("device lost"),
                (0, _) => panic!("driver error"),
                (m, _) => Ok(200 + m),
            },
        ));
        // A panic takes its time (the message, with RUST_BACKTRACE the whole trace): the
        // answer to this frame must not be "no answer" because the machine was busy.
        m.timeout = Duration::from_secs(10);
        assert_eq!(wait(&mut m), Answer::Done(100));
        assert_eq!(m.detect(&frame(), 0.5), Answer::Failed("device lost".into()));
        for _ in 1..MAX_FAILURES {
            assert_eq!(m.detect(&frame(), 0.5), Answer::Failed("panic: driver error".into()));
        }
        assert_eq!(wait(&mut m), Answer::Done(201));
        assert_eq!(loads.load(Ordering::SeqCst), 2);
    }

    /// The model is loaded and run on one thread, its own: the GPU delegate's OpenGL
    /// context belongs to the thread that loaded the model.
    #[test]
    fn the_model_is_loaded_and_run_on_its_own_thread() {
        let mut m = quick(Model::start(
            || Ok((std::thread::current().id(), "test".into())),
            |loaded_on: &std::thread::ThreadId, _: &RgbImage, _| {
                let here = std::thread::current();
                anyhow::ensure!(here.id() == *loaded_on && here.name() == Some("model"), "run on {:?}, loaded on {loaded_on:?}", here.id());
                Ok(7)
            },
        ));
        for _ in 0..5 {
            assert_eq!(wait(&mut m), Answer::Done(7));
        }
        // Not the caller's thread either (it is not named "model").
        assert_ne!(std::thread::current().name(), Some("model"));
    }

    #[test]
    fn a_call_that_never_returns_does_not_hold_the_frames() {
        let loads = Arc::new(AtomicU32::new(0));
        let n = loads.clone();
        let mut m = quick(Model::start(
            move || Ok((n.fetch_add(1, Ordering::SeqCst), "test".into())),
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
        assert!(matches!(m.status(), Status::Off(e) if e.starts_with("no answer")), "{:?}", m.status());
        // And stays off: they never come back.
        std::thread::sleep(Duration::from_millis(200));
        for _ in 0..10 {
            assert_eq!(m.detect(&frame(), 0.5), Answer::NotReady);
        }
        assert_eq!(loads.load(Ordering::SeqCst), MAX_STUCK);
    }

    /// A model whose calls stall for longer than `timeout` and then return (a driver that
    /// stalls, a phone throttled when hot): each stall is a stuck thread only until it
    /// returns. The model used to be switched off for good after MAX_STUCK such stalls,
    /// hours apart or not: the car then drove on without looking for people until the app
    /// was restarted. Now it is loaded again once a stuck call returns, and never more than
    /// MAX_STUCK threads are left in the driver at once.
    #[test]
    fn calls_that_come_back_late_do_not_switch_the_model_off_for_good() {
        /// A model that counts the live ones.
        struct Live(u32, Arc<AtomicU32>);
        impl Drop for Live {
            fn drop(&mut self) {
                self.1.fetch_sub(1, Ordering::SeqCst);
            }
        }
        let (loads, live) = (Arc::new(AtomicU32::new(0)), Arc::new(AtomicU32::new(0)));
        let (n, l) = (loads.clone(), live.clone());
        let mut m = quick(Model::start(
            move || {
                l.fetch_add(1, Ordering::SeqCst);
                Ok((Live(n.fetch_add(1, Ordering::SeqCst), l.clone()), "test".into()))
            },
            // The first MAX_STUCK models stall 400 ms on each frame (the timeout is 100 ms);
            // the ones after that answer.
            |m: &Live, _: &RgbImage, _| {
                if m.0 < MAX_STUCK {
                    std::thread::sleep(Duration::from_millis(400));
                }
                Ok(m.0)
            },
        ));
        for i in 0..MAX_STUCK {
            assert!(matches!(wait(&mut m), Answer::Failed(e) if e.starts_with("no answer")), "round {i}");
        }
        assert!(matches!(m.status(), Status::Off(_)), "{:?}", m.status());
        assert!(live.load(Ordering::SeqCst) <= MAX_STUCK);
        // They return, end and drop their models; the model is loaded again and answers.
        assert_eq!(wait(&mut m), Answer::Done(MAX_STUCK));
        let end = Instant::now() + Duration::from_secs(5);
        while live.load(Ordering::SeqCst) != 1 && Instant::now() < end {
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(live.load(Ordering::SeqCst), 1, "the stalled threads have ended and dropped their models");
        assert!(matches!(m.status(), Status::Ready(_)), "{:?}", m.status());
    }

    /// Stalls that come back, over and over: the model keeps being loaded again, and the
    /// threads left in the driver at once never exceed MAX_STUCK.
    #[test]
    fn endless_stalls_never_leave_more_than_max_stuck_threads() {
        let (busy, most) = (Arc::new(AtomicU32::new(0)), Arc::new(AtomicU32::new(0)));
        let loads = Arc::new(AtomicU32::new(0));
        let (b, mo, n) = (busy.clone(), most.clone(), loads.clone());
        let mut m = quick(Model::start(
            move || Ok((n.fetch_add(1, Ordering::SeqCst), "test".into())),
            move |_: &u32, _: &RgbImage, _| {
                let now = b.fetch_add(1, Ordering::SeqCst) + 1;
                mo.fetch_max(now, Ordering::SeqCst);
                std::thread::sleep(Duration::from_millis(250));
                b.fetch_sub(1, Ordering::SeqCst);
                Ok(0)
            },
        ));
        let end = Instant::now() + Duration::from_secs(3);
        while Instant::now() < end {
            let _ = m.detect(&frame(), 0.5);
            std::thread::sleep(Duration::from_millis(2));
        }
        assert!(most.load(Ordering::SeqCst) <= MAX_STUCK, "{} threads in the driver at once", most.load(Ordering::SeqCst));
        assert!(loads.load(Ordering::SeqCst) > MAX_STUCK + 1, "loaded again after the stalls: {}", loads.load(Ordering::SeqCst));
    }
}
