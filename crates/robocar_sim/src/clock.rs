//! A simulated clock for the whole car: `Car` with the [`crate::Simulator`], its control
//! thread, the simulated VESC's link and sensors, all on simulated time (`Car::start_on`).
//!
//! The clock's threads take turns: exactly one runs at a time, and the time moves only when
//! the one running waits ([`Clock::sleep`]), to when the first waiting thread is due (ties:
//! the one that began to wait first). So a run depends on nothing but its inputs (not on the
//! machine's load, nor on how the system schedules threads), and an hour of driving takes
//! as long as the car's computation in it.
//!
//! Every thread that waits on the clock must be one of its own: the one that made it, or
//! one started by [`Clock::spawn`]. None may wait on it while holding a lock that another
//! needs (the car's code does not), or the run stops: a thread that has waited for its turn
//! for [`STALL`] of real time panics, saying which thread has it.
//!
//! [`VirtualClock::end`] ends a run: the threads it started leave at their next wait (their
//! loops never end by themselves), and the time then moves for the one that made it
//! whenever it waits.

use robocar_core::platform::Clock;
use std::cell::RefCell;
use std::collections::{BTreeMap, HashMap};
use std::io;
use std::panic::{catch_unwind, resume_unwind, AssertUnwindSafe};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, Weak};
use std::time::{Duration, Instant};

/// The longest a thread waits for its turn (real time) before the run counts as stuck.
pub const STALL: Duration = Duration::from_secs(120);

/// The id of the thread that made the clock.
const OWNER: usize = 0;

thread_local! {
    /// This thread's clocks (their addresses) and its id on each: a test's thread can own
    /// several, one after the other.
    static ME: RefCell<Vec<(usize, usize)>> = const { RefCell::new(Vec::new()) };
}

fn register(key: usize, id: usize) {
    ME.with(|m| {
        let mut m = m.borrow_mut();
        m.retain(|(k, _)| *k != key);
        m.push((key, id));
    });
}

/// How a thread started by the clock leaves when the run ends (not a failure).
struct Ended;

struct Thread {
    name: String,
    turn: Arc<Condvar>,
}

#[derive(Default)]
struct State {
    /// The time since `base`.
    now: Duration,
    /// Waiting threads by (when due, order of waiting).
    queue: BTreeMap<(Duration, u64), usize>,
    seq: u64,
    /// Whose turn it is.
    running: Option<usize>,
    threads: HashMap<usize, Thread>,
    next_id: usize,
    ended: bool,
    /// What the threads that panicked said.
    panics: Vec<String>,
    /// Turns taken so far.
    turns: u64,
}

pub struct VirtualClock {
    /// Itself, for the threads it starts.
    this: Weak<VirtualClock>,
    base: Instant,
    st: Mutex<State>,
}

fn message(p: &(dyn std::any::Any + Send)) -> String {
    p.downcast_ref::<&str>().map(|s| s.to_string()).or_else(|| p.downcast_ref::<String>().cloned()).unwrap_or_else(|| "a panic".into())
}

impl VirtualClock {
    /// A clock at time 0 (an Instant of now), the calling thread its first and running one.
    pub fn new() -> Arc<VirtualClock> {
        let clock = Arc::new_cyclic(|this| VirtualClock { this: this.clone(), base: Instant::now(), st: Mutex::new(State::default()) });
        {
            let mut st = clock.lock();
            st.threads.insert(OWNER, Thread { name: "owner".into(), turn: Arc::new(Condvar::new()) });
            st.next_id = OWNER + 1;
            st.running = Some(OWNER);
        }
        register(clock.key(), OWNER);
        clock
    }

    fn key(&self) -> usize {
        self as *const VirtualClock as usize
    }

    fn lock(&self) -> MutexGuard<'_, State> {
        self.st.lock().unwrap_or_else(|p| p.into_inner())
    }

    /// This thread's id on this clock.
    fn me(&self) -> usize {
        match ME.with(|m| m.borrow().iter().find(|(k, _)| *k == self.key()).map(|(_, id)| *id)) {
            Some(id) => id,
            None => panic!("a thread that is not the clock's waits on it ({:?})", std::thread::current().name()),
        }
    }

    /// The simulated time since the clock was made.
    pub fn elapsed(&self) -> Duration {
        self.lock().now
    }

    /// Turns taken so far (each wait of a thread is one): what a run cost.
    pub fn turns(&self) -> u64 {
        self.lock().turns
    }

    /// The threads now started and not yet left, besides the one that made the clock.
    pub fn threads(&self) -> usize {
        self.lock().threads.len() - 1
    }

    /// What the clock's threads that panicked said.
    pub fn panics(&self) -> Vec<String> {
        self.lock().panics.clone()
    }

    /// End the run: the clock's threads leave at their next wait.
    pub fn end(&self) {
        let mut st = self.lock();
        st.ended = true;
        for t in st.threads.values() {
            t.turn.notify_all();
        }
    }

    /// The first waiting thread's turn, if nobody has it.
    fn dispatch(st: &mut State) {
        if st.running.is_some() {
            return;
        }
        if let Some(((due, _), id)) = st.queue.pop_first() {
            st.now = st.now.max(due);
            st.running = Some(id);
            st.turns += 1;
            if let Some(t) = st.threads.get(&id) {
                t.turn.notify_all();
            }
        }
    }

    /// Wait for `id`'s turn; false if the run ended first.
    fn wait_turn<'a>(&'a self, mut st: MutexGuard<'a, State>, id: usize) -> (MutexGuard<'a, State>, bool) {
        let turn = st.threads[&id].turn.clone();
        let since = Instant::now();
        loop {
            if st.running == Some(id) {
                return (st, true);
            }
            if st.ended && id != OWNER {
                return (st, false);
            }
            let (g, _) = turn.wait_timeout(st, Duration::from_secs(1)).unwrap_or_else(|p| p.into_inner());
            st = g;
            if since.elapsed() > STALL && st.running != Some(id) {
                let who = st.running.and_then(|r| st.threads.get(&r)).map_or("nobody".to_string(), |t| t.name.clone());
                drop(st);
                panic!("the simulated clock is stuck: '{who}' has had the turn for {STALL:?} of real time");
            }
        }
    }
}

impl Clock for VirtualClock {
    fn now(&self) -> Instant {
        self.base + self.lock().now
    }

    fn sleep(&self, d: Duration) {
        let me = self.me();
        let mut st = self.lock();
        if st.ended {
            if me == OWNER {
                st.now += d;
                return;
            }
            drop(st);
            resume_unwind(Box::new(Ended));
        }
        let due = st.now + d;
        let seq = st.seq;
        st.seq += 1;
        st.queue.insert((due, seq), me);
        if st.running == Some(me) {
            st.running = None;
        }
        Self::dispatch(&mut st);
        let (st, ok) = self.wait_turn(st, me);
        if !ok {
            drop(st);
            resume_unwind(Box::new(Ended));
        }
    }

    fn spawn(&self, name: &str, f: Box<dyn FnOnce() + Send>) -> io::Result<()> {
        // Only the thread whose turn it is starts others (the run stays the same).
        self.me();
        let clock = self.this.upgrade().expect("the clock exists");
        let id = {
            let mut st = self.lock();
            let id = st.next_id;
            st.next_id += 1;
            st.threads.insert(id, Thread { name: name.to_string(), turn: Arc::new(Condvar::new()) });
            let seq = st.seq;
            st.seq += 1;
            let now = st.now;
            st.queue.insert((now, seq), id);
            id
        };
        let key = self.key();
        let started = std::thread::Builder::new().name(name.into()).spawn(move || {
            register(key, id);
            let st = clock.lock();
            let (st, ok) = clock.wait_turn(st, id);
            drop(st);
            if ok {
                if let Err(p) = catch_unwind(AssertUnwindSafe(f)) {
                    if !p.is::<Ended>() {
                        let what = message(&*p);
                        clock.lock().panics.push(what);
                    }
                }
            }
            let mut st = clock.lock();
            st.threads.remove(&id);
            st.queue.retain(|_, t| *t != id);
            if st.running == Some(id) {
                st.running = None;
                Self::dispatch(&mut st);
            }
        });
        if let Err(e) = started {
            let mut st = self.lock();
            st.threads.remove(&id);
            st.queue.retain(|_, t| *t != id);
            return Err(e);
        }
        Ok(())
    }
}
