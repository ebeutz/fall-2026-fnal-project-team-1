//! Music playback and text-to-speech, shared by the website and the car (`robocar_core`
//! talks to it through [`AudioHandle`]).
//!
//! Ported from github.com/ebeutz/Autonomous-Robocar-Sound (src/audio.rs), with:
//! * situation music: tracks in `music/<mood>/` (idle, manual, cruise, caution, stopped,
//!   arrived) play automatically when the driving situation changes ("auto DJ"), one
//!   after another; tracks directly in `music/` are the fallback for empty folders;
//! * a queue for voice announcements, so the car's own announcements and typed messages
//!   are spoken one after the other instead of being dropped;
//! * running without a sound device (the website still drives the car).
//!
//! Speech is rendered to a WAV file by a [`Synthesizer`] and played through the same mixer
//! as the music. On the Pi that was always espeak-ng; on the phone the app supplies one
//! built on Android's TextToSpeech, and [`Espeak`] remains for Linux (tests, the desktop
//! stub). The WAV files go to a private folder under a directory the app gives, since an
//! Android app cannot write the system temp directory.

use std::collections::VecDeque;
use std::error::Error;
use std::fs::{self, DirBuilder, File};
use std::io::{BufReader, Write};
use std::os::unix::fs::DirBuilderExt;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant};

use robocar_autonomy::audio_policy::Mood;
use robocar_core::platform::AudioSink;
use rodio::mixer::Mixer;
use rodio::{Decoder, Player, Source};

/// Longest text-to-speech message accepted, in characters.
pub const MAX_SPEECH_CHARS: usize = 300;
/// The music files played (and accepted by the website's upload), by extension.
pub const AUDIO_EXTENSIONS: [&str; 4] = ["mp3", "wav", "ogg", "flac"];
const ESPEAK_TIMEOUT: Duration = Duration::from_secs(15);
const MAX_QUEUE: usize = 4;
/// How long past its own length a spoken message may take before the sound output
/// counts as hung.
const STALL_MARGIN: Duration = Duration::from_secs(3);
/// Assumed length of a spoken message when the file does not tell.
const LONGEST_SPEECH: Duration = Duration::from_secs(60);
/// One of the car's own announcements is dropped when it could not be spoken within
/// this time: "Person ahead. Stopping." a minute late is wrong, not late.
const ANNOUNCEMENT_MAX_AGE: Duration = Duration::from_secs(10);
/// Shortest time between two situation tracks started because the last one ended.
const MUSIC_MIN_GAP: Duration = Duration::from_secs(1);
/// When no situation track could be played, the time until the next attempt.
const MUSIC_RETRY: Duration = Duration::from_secs(30);

/// Result of a command sent to the audio system.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    Accepted,
    SpeechRejected,
    SpeechInProgress,
    InvalidVolume,
    UnknownTrack,
    UnknownAction,
    PlaybackFailed,
    NoAudioDevice,
    /// The phone has no text-to-speech voice (see [`Synthesizer::unavailable`]).
    SpeechUnavailable,
    /// Pause with nothing playing.
    NothingPlaying,
}

impl Outcome {
    const ALL: [Outcome; 10] = [
        Outcome::Accepted,
        Outcome::SpeechRejected,
        Outcome::SpeechInProgress,
        Outcome::InvalidVolume,
        Outcome::UnknownTrack,
        Outcome::UnknownAction,
        Outcome::PlaybackFailed,
        Outcome::NoAudioDevice,
        Outcome::SpeechUnavailable,
        Outcome::NothingPlaying,
    ];

    /// Short identifier used in redirect URLs.
    pub fn code(self) -> &'static str {
        match self {
            Outcome::Accepted => "ok",
            Outcome::SpeechRejected => "speech-rejected",
            Outcome::SpeechInProgress => "speech-busy",
            Outcome::InvalidVolume => "bad-volume",
            Outcome::UnknownTrack => "bad-track",
            Outcome::UnknownAction => "bad-action",
            Outcome::PlaybackFailed => "playback-failed",
            Outcome::NoAudioDevice => "no-audio",
            Outcome::SpeechUnavailable => "no-speech",
            Outcome::NothingPlaying => "nothing-playing",
        }
    }

    pub fn from_code(code: &str) -> Option<Outcome> {
        Outcome::ALL.into_iter().find(|o| o.code() == code)
    }

    pub fn message(self) -> &'static str {
        match self {
            Outcome::Accepted => "Command accepted",
            Outcome::SpeechRejected => "Busy or invalid message (1–300 characters)",
            Outcome::SpeechInProgress => "Speech in progress",
            Outcome::InvalidVolume => "Invalid volume",
            Outcome::UnknownTrack => "Unknown track",
            Outcome::UnknownAction => "Unknown action",
            Outcome::PlaybackFailed => "Could not play track",
            Outcome::NoAudioDevice => "No sound output on the phone",
            Outcome::SpeechUnavailable => "Speech is not available: the phone has no text-to-speech voice",
            Outcome::NothingPlaying => "Nothing is playing",
        }
    }

    pub fn http_status(self) -> u16 {
        match self {
            Outcome::Accepted => 200,
            Outcome::SpeechRejected | Outcome::SpeechInProgress | Outcome::NothingPlaying => 409,
            Outcome::InvalidVolume | Outcome::UnknownTrack | Outcome::UnknownAction => 400,
            Outcome::PlaybackFailed | Outcome::NoAudioDevice => 500,
            Outcome::SpeechUnavailable => 503,
        }
    }
}

/// Snapshot of the audio system for status displays.
pub struct Status {
    /// The music folder (its `<mood>/` subfolders hold the situation music).
    pub music_dir: PathBuf,
    pub tracks: Vec<String>,
    pub track: Option<String>,
    pub speaking: bool,
    pub playing: bool,
    pub paused: bool,
    pub volume: f64,
    pub auto_music: bool,
    pub announcements: bool,
    pub mood: Option<Mood>,
    pub queued: usize,
    pub device: bool,
}

/// How speech is produced.
#[derive(Clone, Debug)]
pub struct Voice {
    /// Language or voice name: an espeak-ng voice ("en-us") for [`Espeak`]; Android's
    /// TextToSpeech reads the same text as a language tag (en-US).
    pub voice: String,
    /// Words per minute (80..400); [`NORMAL_RATE`] is the usual speed.
    pub rate: u32,
}

/// espeak-ng's usual speed, in words per minute.
pub const NORMAL_RATE: u32 = 165;

impl Voice {
    /// The rate as a multiple of the usual speed, for synthesizers that take one
    /// (Android's `TextToSpeech.setSpeechRate`: 1.0 is normal).
    pub fn speed_factor(&self) -> f32 {
        self.rate.clamp(80, 400) as f32 / NORMAL_RATE as f32
    }
}

impl Default for Voice {
    fn default() -> Self {
        Voice { voice: "en-us".into(), rate: NORMAL_RATE }
    }
}

/// Renders text to speech.
pub trait Synthesizer: Send + Sync {
    /// Write `text`, spoken with `voice`, to the WAV file `wav` (which does not exist yet).
    /// Called on the speech thread, one message at a time; it may block until the file is
    /// complete, but should give up after some seconds.
    fn synthesize(&self, text: &str, wav: &Path, voice: &Voice) -> Result<(), Box<dyn Error>>;

    /// Why nothing can be spoken at all (no text-to-speech engine on the phone, no
    /// espeak-ng), if so: a message is then refused with [`Outcome::SpeechUnavailable`]
    /// instead of being accepted and failing unheard on the speech thread.
    fn unavailable(&self) -> Option<String> {
        None
    }
}

struct State {
    music: Option<Player>,
    track: Option<String>,
    playing: bool,
    paused: bool,
    speaking: bool,
    volume: f64,
    auto_music: bool,
    announcements: bool,
    mood: Option<Mood>,
    queue: VecDeque<Queued>,
    seed: u64,
    /// `tick` starts no situation track before this time.
    music_retry: Option<Instant>,
}

/// A message waiting to be spoken.
struct Queued {
    text: String,
    /// Not worth saying after this time (the car's own announcements).
    expires: Option<Instant>,
}

/// The next message worth saying: announcements that waited too long are dropped.
fn next_message(queue: &mut VecDeque<Queued>, now: Instant) -> Option<String> {
    while let Some(q) = queue.pop_front() {
        if q.expires.is_some_and(|t| now > t) {
            log::info!("not said, too late: {}", q.text);
            continue;
        }
        return Some(q.text);
    }
    None
}

pub struct Audio {
    mixer: Option<Mixer>,
    music_dir: PathBuf,
    voice: Mutex<Voice>,
    synth: Box<dyn Synthesizer>,
    temp_dir: PathBuf,
    state: Mutex<State>,
}

impl Audio {
    /// `mixer` is None when no sound output could be opened (see `speaker::Speaker`).
    /// Speech is rendered by `synth` into private folders created under `temp_dir` (on
    /// Android the app's cache directory).
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        mixer: Option<Mixer>,
        music_dir: PathBuf,
        voice: Voice,
        volume: f64,
        auto_music: bool,
        announcements: bool,
        synth: Box<dyn Synthesizer>,
        temp_dir: PathBuf,
    ) -> Audio {
        let seed = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(1, |d| d.as_nanos() as u64) | 1;
        Audio {
            mixer,
            music_dir,
            voice: Mutex::new(voice),
            synth,
            temp_dir,
            state: Mutex::new(State {
                music: None,
                track: None,
                playing: false,
                paused: false,
                speaking: false,
                // NaN (`volume = nan` in robocar.toml) would stay NaN through clamp.
                volume: if volume.is_nan() { 0.0 } else { volume.clamp(0.0, 1.0) },
                auto_music,
                announcements,
                mood: None,
                queue: VecDeque::new(),
                seed,
                music_retry: None,
            }),
        }
    }

    fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    pub fn music_dir(&self) -> &Path {
        &self.music_dir
    }

    /// Audio files in the music directory and its mood folders ("cruise/song.mp3"),
    /// sorted by name.
    pub fn tracks(&self) -> Vec<String> {
        let mut tracks = audio_files(&self.music_dir);
        for m in Mood::ALL {
            tracks.extend(audio_files(&self.music_dir.join(m.folder())).into_iter().map(|t| format!("{}/{t}", m.folder())));
        }
        tracks.sort();
        tracks
    }

    pub fn status(&self) -> Status {
        let tracks = self.tracks();
        let s = self.lock();
        let busy = s.music.as_ref().is_some_and(|p| !p.empty());
        Status {
            music_dir: self.music_dir.clone(),
            tracks,
            track: s.track.clone(),
            speaking: s.speaking,
            playing: s.playing && (s.paused || s.speaking || busy),
            paused: s.paused,
            volume: s.volume,
            auto_music: s.auto_music,
            announcements: s.announcements,
            mood: s.mood,
            queued: s.queue.len(),
            device: self.mixer.is_some(),
        }
    }

    pub fn set_volume(&self, volume: f64) -> Outcome {
        if !(0.0..=1.0).contains(&volume) {
            return Outcome::InvalidVolume;
        }
        let mut s = self.lock();
        s.volume = volume;
        if let Some(player) = &s.music {
            player.set_volume(s.volume as f32);
        }
        Outcome::Accepted
    }

    /// Play a track chosen on the page. This turns the situation music off: the person
    /// picked the music.
    pub fn play(&self, track: Option<&str>) -> Outcome {
        let mut s = self.lock();
        // What was asked for first: with no such track (or no music at all) "Speech in
        // progress" said to wait for something that would fail after the wait anyway.
        let Some(track) = track.filter(|t| self.tracks().iter().any(|known| known == t)) else {
            return Outcome::UnknownTrack;
        };
        if s.speaking {
            return Outcome::SpeechInProgress;
        }
        s.auto_music = false;
        self.start_track(&mut s, track)
    }

    /// Hold the lock across the file open so the speech check and the track change
    /// happen atomically.
    fn start_track(&self, s: &mut State, track: &str) -> Outcome {
        let Some(mixer) = &self.mixer else {
            return Outcome::NoAudioDevice;
        };
        let decoder = match open_audio(&self.music_dir.join(track)) {
            Ok(decoder) => decoder,
            Err(e) => {
                log::warn!("could not play {track}: {e}");
                return Outcome::PlaybackFailed;
            }
        };
        let player = Player::connect_new(mixer);
        player.set_volume(s.volume as f32);
        player.append(decoder);
        if s.speaking {
            player.pause();
        }
        // Replacing the old player drops it, which stops the previous track.
        s.music = Some(player);
        s.track = Some(track.to_owned());
        s.playing = true;
        s.paused = false;
        Outcome::Accepted
    }

    /// Pause the music playing. With nothing playing nothing changes: it used to set
    /// "paused" all the same, which held back the situation music (it starts nothing while
    /// paused) until someone thought of pressing Resume for music that never played.
    pub fn pause(&self) -> Outcome {
        let mut s = self.lock();
        if s.paused {
            return Outcome::Accepted;
        }
        let Some(player) = s.music.as_ref().filter(|p| s.playing && !p.empty()) else {
            return Outcome::NothingPlaying;
        };
        player.pause();
        s.paused = true;
        Outcome::Accepted
    }

    pub fn resume(&self) -> Outcome {
        let mut s = self.lock();
        s.paused = false;
        if !s.speaking {
            if let Some(player) = &s.music {
                player.play();
            }
        }
        Outcome::Accepted
    }

    pub fn stop(&self) -> Outcome {
        let mut s = self.lock();
        s.music = None;
        s.track = None;
        s.playing = false;
        s.paused = false;
        s.auto_music = false;
        Outcome::Accepted
    }

    /// Situation music on or off. Turning it on starts the current mood's music.
    pub fn set_auto_music(&self, on: bool) -> Outcome {
        let mut s = self.lock();
        s.auto_music = on;
        if on {
            if let Some(m) = s.mood {
                self.play_mood(&mut s, m);
            }
        }
        Outcome::Accepted
    }

    pub fn set_announcements(&self, on: bool) -> Outcome {
        let mut s = self.lock();
        s.announcements = on;
        if !on {
            // The car's own announcements wait no more; what a person typed is still said
            // (it used to be dropped with them).
            s.queue.retain(|q| q.expires.is_none());
        }
        Outcome::Accepted
    }

    /// The voice for the next messages (`[audio] voice` and `speech_rate`, changed on the
    /// website's Settings page).
    pub fn set_voice(&self, voice: Voice) {
        *self.voice.lock().unwrap_or_else(|p| p.into_inner()) = voice;
    }

    /// The driving situation changed: switch to its music if the auto DJ is on.
    pub fn set_mood(&self, m: Mood) {
        let mut s = self.lock();
        s.mood = Some(m);
        if s.auto_music && !s.paused {
            self.play_mood(&mut s, m);
        }
    }

    fn play_mood(&self, s: &mut State, m: Mood) {
        if self.mixer.is_none() {
            return;
        }
        let now = Instant::now();
        s.music_retry = Some(now + MUSIC_MIN_GAP);
        let mut pool: Vec<String> = audio_files(&self.music_dir.join(m.folder())).into_iter().map(|t| format!("{}/{t}", m.folder())).collect();
        if pool.is_empty() {
            pool = audio_files(&self.music_dir);
        }
        if pool.is_empty() {
            return;
        }
        // Another track than the one playing, if there is a choice: a random one of the
        // others first, the one playing last. A file that cannot be played is skipped.
        let (mut others, same): (Vec<String>, Vec<String>) = pool.into_iter().partition(|t| s.track.as_ref() != Some(t));
        if !others.is_empty() {
            s.seed ^= s.seed << 13;
            s.seed ^= s.seed >> 7;
            s.seed ^= s.seed << 17;
            let first = (s.seed % others.len() as u64) as usize;
            others.rotate_left(first);
        }
        for pick in others.iter().chain(&same) {
            if self.start_track(s, pick) == Outcome::Accepted {
                log::info!("situation '{}': playing {pick}", m.folder());
                return;
            }
        }
        // Nothing here can be played (start_track said why): do not try, and log, five
        // times a second.
        s.music_retry = Some(now + MUSIC_RETRY);
    }

    /// Called a few times a second: the next situation track when one ends.
    pub fn tick(&self) {
        let mut s = self.lock();
        if s.auto_music && !s.paused && !s.speaking {
            let ended = s.music.as_ref().is_none_or(|p| p.empty());
            if ended && s.music_retry.is_none_or(|t| Instant::now() >= t) {
                if let Some(m) = s.mood {
                    self.play_mood(&mut s, m);
                }
            }
        }
    }

    /// Queue a text-to-speech message from a person (the website). Music pauses while it
    /// is spoken.
    pub fn speak(self: &Arc<Self>, text: &str) -> Outcome {
        self.enqueue(text, None)
    }

    /// Queue an announcement made by the car itself; dropped while announcements are
    /// off, and when it could not be spoken soon enough to still be true.
    pub fn announce(self: &Arc<Self>, text: &str) -> Outcome {
        if !self.lock().announcements {
            return Outcome::Accepted;
        }
        self.enqueue(text, Some(Instant::now() + ANNOUNCEMENT_MAX_AGE))
    }

    fn enqueue(self: &Arc<Self>, text: &str, expires: Option<Instant>) -> Outcome {
        if text.trim().is_empty() || text.chars().count() > MAX_SPEECH_CHARS {
            return Outcome::SpeechRejected;
        }
        if self.mixer.is_none() {
            return Outcome::NoAudioDevice;
        }
        if let Some(why) = self.synth.unavailable() {
            log::warn!("not said ({why}): {}", text.trim());
            return Outcome::SpeechUnavailable;
        }
        let text = text.trim();
        let mut s = self.lock();
        // The same words already waiting are not queued again: a quick phrase tapped five
        // times, or the car repeating itself, used to fill the queue with copies (said one
        // after the other) and push out everything else waiting, a person's message included.
        // The one waiting stays where it is, and keeps the later of the two expiries.
        if let Some(q) = s.queue.iter_mut().find(|q| q.text == text) {
            q.expires = q.expires.zip(expires).map(|(a, b)| a.max(b));
            return Outcome::Accepted;
        }
        if s.queue.len() >= MAX_QUEUE {
            s.queue.pop_front();
        }
        s.queue.push_back(Queued { text: text.to_owned(), expires });
        if s.speaking {
            return Outcome::Accepted;
        }
        let audio = Arc::clone(self);
        let spawned = thread::Builder::new().name("speech".into()).spawn(move || audio.run_speech());
        if let Err(e) = spawned {
            log::warn!("speech failed: {e}");
            s.queue.clear();
            return Outcome::SpeechRejected;
        }
        s.speaking = true;
        if let Some(player) = &s.music {
            player.pause();
        }
        Outcome::Accepted
    }

    /// Speak the queue empty, then resume the music. Taking the next message and
    /// clearing `speaking` happen under one lock, so nothing queued meanwhile is lost.
    fn run_speech(&self) {
        loop {
            let text = {
                let mut s = self.lock();
                match next_message(&mut s.queue, Instant::now()) {
                    Some(t) => t,
                    None => {
                        s.speaking = false;
                        if s.playing && !s.paused {
                            if let Some(player) = &s.music {
                                player.play();
                            }
                        }
                        return;
                    }
                }
            };
            // A panic in the synthesizer (a JNI binding, say) used to end this thread
            // with `speaking` still set: the music stayed paused, every track was refused
            // ("Speech in progress") and nothing was said again until a restart.
            match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| self.say(&text))) {
                Ok(Ok(())) => {}
                Ok(Err(e)) => log::warn!("speech failed: {e}"),
                Err(_) => log::error!("speech failed: the text-to-speech engine panicked"),
            }
        }
    }

    fn say(&self, text: &str) -> Result<(), Box<dyn Error>> {
        let mixer = self.mixer.as_ref().ok_or("no audio device")?;
        let dir = PrivateTempDir::create(&self.temp_dir)?;
        let wav = dir.path().join("speech.wav");
        self.synth.synthesize(text, &wav, &self.voice.lock().unwrap_or_else(|p| p.into_inner()).clone())?;
        let volume = self.lock().volume as f32;
        let start = Instant::now();
        play_to_end(mixer, &wav, volume, STALL_MARGIN)?;
        log::info!("said ({:.1} s): {text}", start.elapsed().as_secs_f64());
        Ok(())
    }
}

/// Play a sound file and wait until it is over, but not forever: a sound output that
/// stopped taking sound (on the Pi a USB speaker that hung or was unplugged; on the phone
/// an output stream that is being reopened) would otherwise leave the car "speaking" for
/// good, with the music paused and nothing said ever again.
fn play_to_end(mixer: &Mixer, file: &Path, volume: f32, margin: Duration) -> Result<(), Box<dyn Error>> {
    let decoder = open_audio(file)?;
    let length = decoder.total_duration().unwrap_or(LONGEST_SPEECH);
    let player = Player::connect_new(mixer);
    player.set_volume(volume);
    player.append(decoder);
    let deadline = Instant::now() + length + margin;
    while !player.empty() {
        if Instant::now() >= deadline {
            // Dropping the player discards what was left of the message.
            return Err(format!("the sound device took no sound for {:.1} s", (length + margin).as_secs_f64()).into());
        }
        thread::sleep(Duration::from_millis(20));
    }
    Ok(())
}

/// Audio files directly inside `dir`, sorted by name.
fn audio_files(dir: &Path) -> Vec<String> {
    let Ok(entries) = fs::read_dir(dir) else {
        return Vec::new();
    };
    let mut tracks: Vec<String> = entries
        .flatten()
        .filter(|e| e.file_type().is_ok_and(|t| t.is_file()))
        .filter_map(|e| e.file_name().into_string().ok())
        .filter(|name| {
            Path::new(name)
                .extension()
                .and_then(|ext| ext.to_str())
                .is_some_and(|ext| AUDIO_EXTENSIONS.contains(&ext.to_ascii_lowercase().as_str()))
        })
        .collect();
    tracks.sort();
    tracks
}

fn open_audio(path: &Path) -> Result<Decoder<BufReader<File>>, Box<dyn Error>> {
    Ok(Decoder::try_from(File::open(path)?)?)
}

/// Speech from the espeak-ng program (Linux: tests and the desktop stub; the Pi's voice).
pub struct Espeak;

impl Synthesizer for Espeak {
    fn synthesize(&self, text: &str, wav: &Path, voice: &Voice) -> Result<(), Box<dyn Error>> {
        espeak(text, wav, voice)
    }

    /// Whether espeak-ng can be started, asked once.
    fn unavailable(&self) -> Option<String> {
        static MISSING: std::sync::OnceLock<Option<String>> = std::sync::OnceLock::new();
        MISSING
            .get_or_init(|| match Command::new("espeak-ng").arg("--version").stdin(Stdio::null()).stdout(Stdio::null()).stderr(Stdio::null()).status() {
                Ok(_) => None,
                Err(e) => Some(format!("could not start espeak-ng: {e}")),
            })
            .clone()
    }
}

fn espeak(text: &str, wav: &Path, voice: &Voice) -> Result<(), Box<dyn Error>> {
    let mut child = Command::new("espeak-ng")
        .arg("-v")
        .arg(&voice.voice)
        .arg("-s")
        .arg(voice.rate.clamp(80, 400).to_string())
        .arg("-w")
        .arg(wav)
        .arg("--stdin")
        .stdin(Stdio::piped())
        .stdout(Stdio::null())
        .spawn()
        .map_err(|e| format!("could not start espeak-ng: {e}"))?;
    let written = child.stdin.take().map(|mut stdin| stdin.write_all(text.as_bytes()));
    let deadline = Instant::now() + ESPEAK_TIMEOUT;
    let status = loop {
        if let Some(status) = child.try_wait()? {
            break status;
        }
        if Instant::now() >= deadline {
            let _ = child.kill();
            let _ = child.wait();
            return Err("espeak-ng timed out".into());
        }
        thread::sleep(Duration::from_millis(50));
    };
    if let Some(Err(e)) = written {
        return Err(format!("could not send text to espeak-ng: {e}").into());
    }
    if !status.success() {
        return Err(format!("espeak-ng exited with {status}").into());
    }
    Ok(())
}

/// A directory only this user can access, removed when dropped.
struct PrivateTempDir(PathBuf);

impl PrivateTempDir {
    /// A new directory inside `base` (created if missing).
    fn create(base: &Path) -> std::io::Result<PrivateTempDir> {
        static COUNTER: AtomicU64 = AtomicU64::new(0);
        fs::create_dir_all(base)?;
        let nanos = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.subsec_nanos());
        loop {
            let n = COUNTER.fetch_add(1, Ordering::Relaxed);
            let path = base.join(format!("robocar-speech-{}-{nanos}-{n}", std::process::id()));
            match DirBuilder::new().mode(0o700).create(&path) {
                Ok(()) => return Ok(PrivateTempDir(path)),
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
                Err(e) => return Err(e),
            }
        }
    }

    fn path(&self) -> &Path {
        &self.0
    }
}

impl Drop for PrivateTempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

/// The car's sound as `robocar_core` sees it: its announcements, the music for the driving
/// situation, and the regular tick. On the Pi the ROS node of robocar-audio did this itself.
pub struct AudioHandle(pub Arc<Audio>);

impl AudioSink for AudioHandle {
    fn announce(&self, text: &str) {
        self.0.announce(text);
    }

    fn set_mood(&self, mood: Mood) {
        self.0.set_mood(mood);
    }

    fn tick(&self) {
        self.0.tick();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An Audio that cannot speak (no espeak-ng needed), with its temp files in `dir`.
    fn test_audio(mixer: Option<Mixer>, dir: &Path) -> Audio {
        Audio::new(mixer, dir.to_path_buf(), Voice::default(), 0.5, true, true, Box::new(Espeak), dir.join("tmp"))
    }

    #[test]
    fn lists_tracks_in_mood_folders() {
        let dir = std::env::temp_dir().join(format!("robocar-audio-test-{}", std::process::id()));
        fs::create_dir_all(dir.join("cruise")).unwrap();
        fs::write(dir.join("a.mp3"), b"").unwrap();
        fs::write(dir.join("notes.txt"), b"").unwrap();
        fs::write(dir.join("cruise/b.OGG"), b"").unwrap();
        let a = test_audio(None, &dir);
        assert_eq!(a.tracks(), vec!["a.mp3".to_string(), "cruise/b.OGG".to_string()]);
        // Without a device nothing plays, but nothing breaks either.
        assert_eq!(a.play(Some("a.mp3")), Outcome::NoAudioDevice);
        assert_eq!(a.play(Some("../etc/passwd")), Outcome::UnknownTrack);
        a.set_mood(Mood::Cruise);
        a.tick();
        assert_eq!(a.status().mood, Some(Mood::Cruise));
        assert!(!a.status().device);
        fs::remove_dir_all(&dir).unwrap();
    }

    /// A silent WAV file of the given length.
    fn write_wav(path: &Path, seconds: f64) {
        let rate = 8000u32;
        let bytes = (seconds * rate as f64) as u32 * 2;
        let mut b = Vec::new();
        b.extend(b"RIFF");
        b.extend((36 + bytes).to_le_bytes());
        b.extend(b"WAVEfmt ");
        b.extend(16u32.to_le_bytes());
        b.extend(1u16.to_le_bytes()); // PCM
        b.extend(1u16.to_le_bytes()); // mono
        b.extend(rate.to_le_bytes());
        b.extend((rate * 2).to_le_bytes());
        b.extend(2u16.to_le_bytes());
        b.extend(16u16.to_le_bytes());
        b.extend(b"data");
        b.extend(bytes.to_le_bytes());
        b.resize(b.len() + bytes as usize, 0);
        fs::write(path, b).unwrap();
    }

    fn test_dir(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("robocar-audio-test-{tag}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(dir.join("cruise")).unwrap();
        dir
    }

    /// A sound device that takes sound as fast as it comes.
    fn fast_device() -> Mixer {
        let (mixer, out) = rodio::mixer::mixer(std::num::NonZero::new(1).unwrap(), std::num::NonZero::new(8000).unwrap());
        thread::spawn(move || {
            let mut out = out;
            loop {
                if out.next().is_none() {
                    thread::sleep(Duration::from_millis(1));
                }
            }
        });
        mixer
    }

    #[test]
    fn a_hung_sound_device_does_not_hold_speech_forever() {
        let dir = test_dir("hung");
        let wav = dir.join("speech.wav");
        write_wav(&wav, 0.2);

        // Nobody takes the samples: what a USB speaker that hung looks like from here.
        let (hung, _never_read) = rodio::mixer::mixer(std::num::NonZero::new(1).unwrap(), std::num::NonZero::new(8000).unwrap());
        let start = Instant::now();
        let result = play_to_end(&hung, &wav, 1.0, Duration::from_millis(300));
        assert!(result.is_err(), "playing into a hung device must give up");
        assert!(start.elapsed() >= Duration::from_millis(500), "gave up before the message could have been spoken");
        assert!(start.elapsed() < Duration::from_secs(5), "took {:?}", start.elapsed());

        // A working device: over as soon as the samples are taken.
        let start = Instant::now();
        play_to_end(&fast_device(), &wav, 1.0, Duration::from_secs(10)).unwrap();
        assert!(start.elapsed() < Duration::from_secs(5), "took {:?}", start.elapsed());
        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn late_announcements_are_dropped_and_typed_messages_kept() {
        let t0 = Instant::now();
        let q = |text: &str, expires: Option<Instant>| Queued { text: text.into(), expires };
        let mut queue = VecDeque::from([
            q("Person ahead. Stopping.", Some(t0 + ANNOUNCEMENT_MAX_AGE)),
            q("typed by a person", None),
            q("We have arrived at the destination.", Some(t0 + Duration::from_secs(30))),
        ]);
        // In time: spoken in order.
        let mut fresh = VecDeque::from([q("Person ahead. Stopping.", Some(t0 + ANNOUNCEMENT_MAX_AGE))]);
        assert_eq!(next_message(&mut fresh, t0 + Duration::from_secs(9)).as_deref(), Some("Person ahead. Stopping."));
        // 20 s later (a long typed message was being spoken): the person has long gone.
        let late = t0 + Duration::from_secs(20);
        assert_eq!(next_message(&mut queue, late).as_deref(), Some("typed by a person"));
        assert_eq!(next_message(&mut queue, late).as_deref(), Some("We have arrived at the destination."));
        assert_eq!(next_message(&mut queue, late), None);
    }

    #[test]
    fn situation_music_skips_files_that_cannot_be_played() {
        let dir = test_dir("skip");
        write_wav(&dir.join("cruise/good.wav"), 0.05);
        fs::write(dir.join("cruise/broken.wav"), b"this is not a sound file").unwrap();
        let a = test_audio(Some(fast_device()), &dir);
        // Whichever file is tried first, the playable one ends up playing...
        a.set_mood(Mood::Cruise);
        assert_eq!(a.status().track.as_deref(), Some("cruise/good.wav"));
        // ...and when it is over it plays again: the only other choice is broken.
        let wait_until_over = || {
            let limit = Instant::now() + Duration::from_secs(5);
            while !a.lock().music.as_ref().unwrap().empty() {
                assert!(Instant::now() < limit, "the track never ended");
                thread::sleep(Duration::from_millis(5));
            }
            a.lock().music_retry = None;
        };
        for _ in 0..3 {
            wait_until_over();
            a.tick();
            assert_eq!(a.status().track.as_deref(), Some("cruise/good.wav"));
            assert!(a.lock().playing);
        }

        // Only unplayable files: one attempt, then quiet for a while instead of a retry
        // (and a warning in the log) five times a second.
        wait_until_over();
        fs::remove_file(dir.join("cruise/good.wav")).unwrap();
        a.tick();
        let retry = a.lock().music_retry.expect("a time for the next attempt");
        assert!(retry > Instant::now() + MUSIC_RETRY - Duration::from_secs(5));
        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn no_sound_device_means_no_situation_music_attempts() {
        let dir = test_dir("nodevice");
        write_wav(&dir.join("cruise/good.wav"), 0.05);
        let a = test_audio(None, &dir);
        a.set_mood(Mood::Cruise);
        a.tick();
        // Nothing was started or scheduled (it used to log "playing ..." on every tick).
        assert!(a.lock().music_retry.is_none());
        assert_eq!(a.status().track, None);
        fs::remove_dir_all(&dir).unwrap();
    }

    /// Writes a short silent WAV and remembers what it was asked.
    struct FakeSynth(Mutex<Vec<(String, PathBuf)>>);

    impl Synthesizer for Arc<FakeSynth> {
        fn synthesize(&self, text: &str, wav: &Path, _: &Voice) -> Result<(), Box<dyn Error>> {
            self.0.lock().unwrap().push((text.to_string(), wav.to_path_buf()));
            write_wav(wav, 0.1);
            Ok(())
        }
    }

    #[test]
    fn speech_is_synthesized_into_the_given_temp_dir_and_played() {
        let dir = test_dir("speech");
        let synth = Arc::new(FakeSynth(Mutex::new(Vec::new())));
        let cache = dir.join("cache");
        let a = Arc::new(Audio::new(Some(fast_device()), dir.clone(), Voice::default(), 0.5, true, true, Box::new(synth.clone()), cache.clone()));
        let car: &dyn AudioSink = &AudioHandle(a.clone());
        let wait_until_quiet = || {
            let limit = Instant::now() + Duration::from_secs(5);
            while a.status().speaking {
                assert!(Instant::now() < limit, "still speaking");
                thread::sleep(Duration::from_millis(5));
            }
        };
        car.announce("Person ahead. Stopping.");
        assert_eq!(a.speak("Hello"), Outcome::Accepted);
        wait_until_quiet();
        let said = synth.0.lock().unwrap().clone();
        assert_eq!(said.iter().map(|(t, _)| t.as_str()).collect::<Vec<_>>(), ["Person ahead. Stopping.", "Hello"]);
        for (_, wav) in &said {
            assert!(wav.starts_with(&cache), "{wav:?}");
            assert!(!wav.exists() && !wav.parent().unwrap().exists(), "not cleaned up: {wav:?}");
        }
        // Announcements off: the car's own are dropped, a person's are still said.
        a.set_announcements(false);
        car.announce("Stop sign ahead.");
        assert!(!a.status().speaking);
        assert_eq!(a.speak("Thank you!"), Outcome::Accepted);
        wait_until_quiet();
        assert_eq!(synth.0.lock().unwrap().len(), 3);
        // The car's mood reaches the music through the handle.
        car.set_mood(Mood::Arrived);
        car.tick();
        assert_eq!(a.status().mood, Some(Mood::Arrived));
        fs::remove_dir_all(&dir).unwrap();
    }

    /// What the phone's app uses when Android has no text-to-speech engine.
    struct NoVoice;

    impl Synthesizer for NoVoice {
        fn synthesize(&self, _: &str, _: &Path, _: &Voice) -> Result<(), Box<dyn Error>> {
            Err("no text-to-speech".into())
        }

        fn unavailable(&self) -> Option<String> {
            Some("no text-to-speech".into())
        }
    }

    #[test]
    fn without_a_voice_speech_is_refused_not_accepted() {
        let dir = test_dir("novoice");
        let a = Arc::new(Audio::new(Some(fast_device()), dir.clone(), Voice::default(), 0.5, true, true, Box::new(NoVoice), dir.join("tmp")));
        // It used to say "Command accepted" for a message nobody would hear.
        assert_eq!(a.speak("Hello"), Outcome::SpeechUnavailable);
        assert_eq!(Outcome::SpeechUnavailable.message(), "Speech is not available: the phone has no text-to-speech voice");
        assert_eq!(a.announce("Starting the route."), Outcome::SpeechUnavailable);
        let st = a.status();
        assert!(!st.speaking && st.queued == 0);
        // Text that is not a message at all is still refused as such.
        assert_eq!(a.speak(""), Outcome::SpeechRejected);
        // Music is not held back by a voice that never speaks.
        write_wav(&dir.join("song.wav"), 1.0);
        assert_eq!(a.play(Some("song.wav")), Outcome::Accepted);
        assert!(!a.status().speaking);
        fs::remove_dir_all(&dir).unwrap();
    }

    /// Speaks (slowly) whatever it is given.
    struct SlowSynth;

    impl Synthesizer for SlowSynth {
        fn synthesize(&self, _: &str, wav: &Path, _: &Voice) -> Result<(), Box<dyn Error>> {
            thread::sleep(Duration::from_millis(300));
            write_wav(wav, 0.05);
            Ok(())
        }
    }

    #[test]
    fn play_says_what_is_wrong_with_the_track_before_waiting_for_the_voice() {
        let dir = test_dir("playorder");
        let a = Arc::new(Audio::new(Some(fast_device()), dir.clone(), Voice::default(), 0.5, false, true, Box::new(SlowSynth), dir.join("tmp")));
        assert_eq!(a.speak("A long message"), Outcome::Accepted);
        assert!(a.status().speaking);
        // No music on the phone at all: "Speech in progress" sent the person to wait for
        // something that could not happen afterwards either.
        assert_eq!(a.play(None), Outcome::UnknownTrack);
        assert_eq!(a.play(Some("")), Outcome::UnknownTrack);
        assert_eq!(a.play(Some("nothing.mp3")), Outcome::UnknownTrack);
        // A real track waits for the voice, as before.
        write_wav(&dir.join("song.wav"), 1.0);
        assert_eq!(a.play(Some("song.wav")), Outcome::SpeechInProgress);
        // (The voice writes its files in the folder until it is done.)
        let limit = Instant::now() + Duration::from_secs(5);
        while a.status().speaking {
            assert!(Instant::now() < limit, "still speaking");
            thread::sleep(Duration::from_millis(10));
        }
        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn pause_with_nothing_playing_does_not_hold_back_the_situation_music() {
        let dir = test_dir("pausenothing");
        write_wav(&dir.join("cruise/song.wav"), 5.0);
        let a = test_audio(Some(fast_device()), &dir);
        assert_eq!(a.pause(), Outcome::NothingPlaying);
        assert!(!a.status().paused, "nothing to pause, nothing paused");
        // It used to stay "paused": the situation music then never started.
        a.set_mood(Mood::Cruise);
        assert_eq!(a.status().track.as_deref(), Some("cruise/song.wav"));
        assert!(a.status().playing && !a.status().paused);
        // With music playing, pause pauses (and a second tap changes nothing).
        assert_eq!(a.pause(), Outcome::Accepted);
        assert_eq!(a.pause(), Outcome::Accepted);
        assert!(a.status().paused && a.status().playing);
        assert_eq!(a.resume(), Outcome::Accepted);
        assert!(!a.status().paused);
        // Stopped: nothing to pause again.
        assert_eq!(a.stop(), Outcome::Accepted);
        assert_eq!(a.pause(), Outcome::NothingPlaying);
        assert!(!a.status().paused);
        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn speed_factor_is_relative_to_the_usual_rate() {
        assert_eq!(Voice::default().speed_factor(), 1.0);
        assert_eq!(Voice { voice: "en-us".into(), rate: 10_000 }.speed_factor(), 400.0 / 165.0);
    }

    #[test]
    fn outcome_codes_round_trip() {
        for o in Outcome::ALL {
            assert_eq!(Outcome::from_code(o.code()), Some(o));
        }
        assert_eq!(Outcome::from_code("nope"), None);
    }
}
