//! What the platform (the Android app, or a test) provides to the car.

use robocar_autonomy::audio_policy::Mood;
use std::io;
use std::time::Duration;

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
