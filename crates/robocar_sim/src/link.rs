//! The simulated VESC as a byte link: what `Car::run_vesc` drives in place of the USB
//! VESC. Each write and read first runs the world up to the clock's time, so the car moves
//! in real time (or on whatever clock the link is given).

use crate::engine::Engine;
use robocar_core::platform::VescTransport;
use std::io;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::Duration;

/// The longest a read waits before looking again, s.
const POLL: Duration = Duration::from_millis(2);

pub struct SimLink {
    engine: Arc<Mutex<Engine>>,
    /// Set when the simulation ends: the link fails, and `run_vesc` returns.
    stop: Arc<AtomicBool>,
    clock: Arc<dyn Fn() -> f64 + Send + Sync>,
}

pub(crate) fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|p| p.into_inner())
}

impl SimLink {
    /// A link to `engine` on `clock` (s since the engine's epoch); it fails once `stop` is
    /// set.
    pub fn new(engine: Arc<Mutex<Engine>>, stop: Arc<AtomicBool>, clock: Arc<dyn Fn() -> f64 + Send + Sync>) -> SimLink {
        SimLink { engine, stop, clock }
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
        let mut e = lock(&self.engine);
        e.advance_to((self.clock)());
        e.write(data);
        Ok(())
    }

    fn read(&mut self, buf: &mut [u8], timeout: Duration) -> io::Result<usize> {
        let until = std::time::Instant::now() + timeout;
        loop {
            self.check()?;
            {
                let mut e = lock(&self.engine);
                e.advance_to((self.clock)());
                if e.has_reply() {
                    return Ok(e.read(buf));
                }
            }
            let now = std::time::Instant::now();
            if now >= until {
                return Ok(0);
            }
            std::thread::sleep(POLL.min(until - now));
        }
    }
}
