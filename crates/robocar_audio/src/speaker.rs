//! The phone's sound output, kept open.
//!
//! On the Pi the speaker was opened once and kept for the life of the node. On Android an
//! output stream (AAudio, through rodio and cpal) is closed for good when the audio route
//! changes under it: headphones or a Bluetooth speaker connecting or going away, or the
//! audio server restarting. A stream opened once would leave the car mute until the app
//! restarts. `Speaker` therefore hands out one mixer that stays valid, and a thread of its
//! own opens the default output again whenever the current one fails. While there is no
//! output the mixer is not drained: music waits where it was, and speech gives up after its
//! stall timeout (see `audio::play_to_end`).

use std::num::NonZero;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use rodio::mixer::{Mixer, MixerSource};
use rodio::{CpalError, CpalErrorKind, DeviceSinkBuilder, MixerDeviceSink, Source};

/// The mixer's format; the output device converts it to its own.
const CHANNELS: u16 = 2;
const RATE: u32 = 48_000;
/// Time between two attempts to open the output again.
const REOPEN_EVERY: Duration = Duration::from_secs(2);
/// Samples taken from the shared mixer under one lock (5 ms).
const CHUNK: usize = 480;

/// The default sound output, reopened after failures until dropped.
pub struct Speaker {
    mixer: Mixer,
    stop: Arc<AtomicBool>,
}

impl Speaker {
    /// Open the default output device. An error means there is none right now; the car
    /// then runs without sound, as on a Pi without a speaker.
    pub fn open() -> Result<Speaker, String> {
        let (mixer, source) = rodio::mixer::mixer(NonZero::new(CHANNELS).expect("non-zero"), NonZero::new(RATE).expect("non-zero"));
        let source = Arc::new(Mutex::new(source));
        let stop = Arc::new(AtomicBool::new(false));
        let (opened_tx, opened_rx) = mpsc::sync_channel(1);
        let thread_stop = stop.clone();
        // The output stream is opened and dropped on this thread only: cpal's streams are
        // not `Send` on every platform.
        thread::Builder::new()
            .name("speaker".into())
            .spawn(move || {
                let broken = Arc::new(AtomicBool::new(false));
                let first = open_output(&source, &broken);
                let ok = first.is_ok();
                let _ = opened_tx.send(first.as_ref().map(|_| ()).map_err(Clone::clone));
                if ok {
                    keep_open(first.ok(), &source, &broken, &thread_stop);
                }
            })
            .map_err(|e| format!("cannot start the speaker thread: {e}"))?;
        opened_rx.recv().map_err(|_| "the speaker thread ended".to_string())??;
        Ok(Speaker { mixer, stop })
    }

    /// Where to play sound (for `Audio::new`). Valid for as long as the speaker exists.
    pub fn mixer(&self) -> Mixer {
        self.mixer.clone()
    }
}

impl Drop for Speaker {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

fn keep_open(mut sink: Option<MixerDeviceSink>, source: &Arc<Mutex<MixerSource>>, broken: &Arc<AtomicBool>, stop: &AtomicBool) {
    let mut last_attempt = Instant::now();
    let mut said_failure = false;
    while !stop.load(Ordering::Relaxed) {
        thread::sleep(Duration::from_millis(200));
        if broken.swap(false, Ordering::Relaxed) && sink.take().is_some() {
            log::warn!("sound output lost: opening it again");
        }
        if sink.is_none() && last_attempt.elapsed() >= REOPEN_EVERY {
            last_attempt = Instant::now();
            match open_output(source, broken) {
                Ok(s) => {
                    log::info!("sound output open again");
                    sink = Some(s);
                    said_failure = false;
                }
                Err(e) if !said_failure => {
                    log::warn!("no sound output yet ({e}); trying every {} s", REOPEN_EVERY.as_secs());
                    said_failure = true;
                }
                Err(_) => {}
            }
        }
    }
}

/// Open the default output and feed it from the shared mixer.
fn open_output(source: &Arc<Mutex<MixerSource>>, broken: &Arc<AtomicBool>) -> Result<MixerDeviceSink, String> {
    let broken = broken.clone();
    let on_error = move |e: CpalError| match e.kind() {
        // Glitches, and a route change the stream followed by itself: it still plays.
        CpalErrorKind::Xrun | CpalErrorKind::DeviceChanged | CpalErrorKind::RealtimeDenied => log::debug!("sound output: {e}"),
        _ => {
            log::warn!("sound output failed: {e}");
            broken.store(true, Ordering::Relaxed);
        }
    };
    let mut sink = DeviceSinkBuilder::from_default_device()
        .map_err(|e| e.to_string())?
        .with_error_callback(on_error)
        .open_sink_or_fallback()
        .map_err(|e| e.to_string())?;
    sink.log_on_drop(false);
    sink.mixer().add(Feed { source: source.clone(), buf: Vec::with_capacity(CHUNK), pos: 0 });
    Ok(sink)
}

/// The shared mixer as a source of one output stream. It never ends (silence when nothing
/// plays): the stream's own mixer would drop a source that ended.
struct Feed {
    source: Arc<Mutex<MixerSource>>,
    buf: Vec<f32>,
    pos: usize,
}

impl Iterator for Feed {
    type Item = f32;

    fn next(&mut self) -> Option<f32> {
        if self.pos == self.buf.len() {
            let mut s = self.source.lock().unwrap_or_else(|p| p.into_inner());
            self.buf.clear();
            self.buf.extend((0..CHUNK).map(|_| s.next().unwrap_or(0.0)));
            self.pos = 0;
        }
        self.pos += 1;
        Some(self.buf[self.pos - 1])
    }
}

impl Source for Feed {
    fn current_span_len(&self) -> Option<usize> {
        None
    }
    fn channels(&self) -> rodio::ChannelCount {
        NonZero::new(CHANNELS).expect("non-zero")
    }
    fn sample_rate(&self) -> rodio::SampleRate {
        NonZero::new(RATE).expect("non-zero")
    }
    fn total_duration(&self) -> Option<Duration> {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_feed_plays_the_shared_mixer_and_never_ends() {
        let (mixer, source) = rodio::mixer::mixer(NonZero::new(CHANNELS).unwrap(), NonZero::new(RATE).unwrap());
        let mut feed = Feed { source: Arc::new(Mutex::new(source)), buf: Vec::new(), pos: 0 };
        // Nothing playing: silence, not the end.
        assert!((0..2 * CHUNK).all(|_| feed.next() == Some(0.0)));
        // A sound added to the mixer comes out of the feed.
        mixer.add(rodio::source::SineWave::new(440.0).amplify(0.5).take_duration(Duration::from_millis(50)));
        let peak = (0..4 * CHUNK).map(|_| feed.next().unwrap().abs()).fold(0.0f32, f32::max);
        assert!(peak > 0.1, "peak {peak}");
        // Over: silence again.
        let tail: Vec<f32> = (0..RATE as usize).map(|_| feed.next().unwrap()).collect();
        assert!(tail[tail.len() - 2 * CHUNK..].iter().all(|v| *v == 0.0));
    }
}
