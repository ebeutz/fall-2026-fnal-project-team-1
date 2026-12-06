//! What the platform (the Android app, or a test) provides to the car.

use robocar_autonomy::audio_policy::Mood;
use std::io;
use std::time::{Duration, Instant};

/// The car's clock: the time, waiting, and starting the car's own threads. The app runs on
/// [`WallClock`]. A test can run the whole car (`Car` and the simulator) on a simulated
/// clock instead (`robocar_sim::clock::VirtualClock`), which moves only while every thread
/// of the car waits: an hour of driving takes seconds, and every run of it is the same.
pub trait Clock: Send + Sync {
    fn now(&self) -> Instant;
    /// Wait `d` on this clock.
    fn sleep(&self, d: Duration);
    /// Start one of the car's threads, named `name`, running `f`.
    fn spawn(&self, name: &str, f: Box<dyn FnOnce() + Send>) -> io::Result<()>;
}

/// The real time, and the system's threads.
pub struct WallClock;

impl Clock for WallClock {
    fn now(&self) -> Instant {
        Instant::now()
    }
    fn sleep(&self, d: Duration) {
        std::thread::sleep(d);
    }
    fn spawn(&self, name: &str, f: Box<dyn FnOnce() + Send>) -> io::Result<()> {
        std::thread::Builder::new().name(name.into()).spawn(f).map(drop)
    }
}

/// A byte link to the VESC: on the phone, the bulk endpoints of its USB CDC-ACM data
/// interface; in tests, an emulated VESC.
pub trait VescTransport: Send {
    /// Write all of `data`.
    fn write_all(&mut self, data: &[u8]) -> io::Result<()>;
    /// Read what has arrived, waiting at most `timeout`. Ok(0) means nothing arrived in
    /// that time (not end of file); an error means the link is gone (reconnect).
    fn read(&mut self, buf: &mut [u8], timeout: Duration) -> io::Result<usize>;
}

/// Where the car's voice and music go (robocar_audio::audio::Audio implements it).
pub trait AudioSink: Send + Sync {
    /// One of the car's own announcements ("Person ahead. Stopping.").
    fn announce(&self, text: &str);
    /// The driving situation changed: switch to its music.
    fn set_mood(&self, mood: Mood);
    /// Called a few times a second.
    fn tick(&self);
}

/// No sound at all (tests, or no audio device).
pub struct Silent;

impl AudioSink for Silent {
    fn announce(&self, _: &str) {}
    fn set_mood(&self, _: Mood) {}
    fn tick(&self) {}
}
