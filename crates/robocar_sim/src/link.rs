//! The simulated VESC as a byte link: what `Car::run_vesc` drives in place of the USB
//! VESC. Each write and read first runs the world up to the clock's time, so the car moves
//! in real time (or on whatever clock the link is given: the car's, see `Car::clock`).

use crate::engine::Engine;
use robocar_core::platform::{Clock, VescTransport};
use std::io;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

/// The longest a read waits before looking again, s.
const POLL: Duration = Duration::from_millis(2);

pub struct SimLink {
    engine: Arc<Mutex<Engine>>,
    /// Set when the simulation ends: the link fails, and `run_vesc` returns.
    stop: Arc<AtomicBool>,
    clock: Arc<dyn Clock>,
    /// The engine's time 0 on `clock`.
    epoch: Instant,
}

pub(crate) fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|p| p.into_inner())
}

impl SimLink {
    /// A link to `engine`, whose time 0 is `epoch` on `clock`; it fails once `stop` is set.
    pub fn new(engine: Arc<Mutex<Engine>>, stop: Arc<AtomicBool>, clock: Arc<dyn Clock>, epoch: Instant) -> SimLink {
        SimLink { engine, stop, clock, epoch }
    }

    /// The engine's time now, s.
    fn t(&self) -> f64 {
        self.clock.now().saturating_duration_since(self.epoch).as_secs_f64()
    }

    fn check(&self) -> io::Result<()> {
        if self.stop.load(Ordering::SeqCst) {
            return Err(io::Error::new(io::ErrorKind::NotConnected, "the simulation has ended"));
        }
        Ok(())
    }
}

impl VescTransport for SimLink {
    fn write_all(&mut self, data: &[u8]) -> io::Result<()> {
        self.check()?;
        let t = self.t();
        let mut e = lock(&self.engine);
        e.advance_to(t);
        e.write(data);
        Ok(())
    }

    fn read(&mut self, buf: &mut [u8], timeout: Duration) -> io::Result<usize> {
        let until = self.clock.now() + timeout;
        loop {
            self.check()?;
            {
                let t = self.t();
                let mut e = lock(&self.engine);
                e.advance_to(t);
                if e.has_reply() {
                    return Ok(e.read(buf));
                }
            }
            let now = self.clock.now();
            if now >= until {
                return Ok(0);
            }
            self.clock.sleep(POLL.min(until - now));
        }
    }
}
