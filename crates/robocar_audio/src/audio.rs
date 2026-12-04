//! Music playback and text-to-speech, shared by the web interface and the ROS 2 side.
//!
//! Ported from github.com/ebeutz/Autonomous-Robocar-Sound (src/audio.rs), with:
//! * situation music: tracks in `music/<mood>/` (idle, manual, cruise, caution, stopped,
//!   arrived) play automatically when the driving situation changes ("auto DJ"), one
//!   after another; tracks directly in `music/` are the fallback for empty folders;
//! * a queue for voice announcements, so the car's own announcements and typed messages
//!   are spoken one after the other instead of being dropped;
//! * running without a sound device (the website still drives the car).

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
use rodio::mixer::Mixer;
use rodio::{Decoder, Player};

/// Longest text-to-speech message accepted, in characters.
pub const MAX_SPEECH_CHARS: usize = 300;
const AUDIO_EXTENSIONS: [&str; 4] = ["mp3", "wav", "ogg", "flac"];
const ESPEAK_TIMEOUT: Duration = Duration::from_secs(15);
const MAX_QUEUE: usize = 4;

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
}

impl Outcome {
    const ALL: [Outcome; 8] = [
        Outcome::Accepted,
        Outcome::SpeechRejected,
        Outcome::SpeechInProgress,
        Outcome::InvalidVolume,
        Outcome::UnknownTrack,
        Outcome::UnknownAction,
        Outcome::PlaybackFailed,
        Outcome::NoAudioDevice,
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
            Outcome::NoAudioDevice => "No sound device on the car",
        }
    }

    pub fn http_status(self) -> u16 {
        match self {
            Outcome::Accepted => 200,
            Outcome::SpeechRejected | Outcome::SpeechInProgress => 409,
            Outcome::InvalidVolume | Outcome::UnknownTrack | Outcome::UnknownAction => 400,
            Outcome::PlaybackFailed | Outcome::NoAudioDevice => 500,
        }
    }
}

/// Snapshot of the audio system for status displays.
pub struct Status {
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
    /// espeak-ng voice, e.g. "en-us".
    pub voice: String,
    /// Words per minute.
    pub rate: u32,
}

impl Default for Voice {
    fn default() -> Self {
        Voice { voice: "en-us".into(), rate: 165 }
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
    queue: VecDeque<String>,
    seed: u64,
}

pub struct Audio {
    mixer: Option<Mixer>,
    music_dir: PathBuf,
    voice: Voice,
    state: Mutex<State>,
}

impl Audio {
    /// `mixer` is None when no sound device could be opened.
    pub fn new(mixer: Option<Mixer>, music_dir: PathBuf, voice: Voice, volume: f64, auto_music: bool, announcements: bool) -> Audio {
        let seed = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(1, |d| d.as_nanos() as u64) | 1;
        Audio {
            mixer,
            music_dir,
            voice,
            state: Mutex::new(State {
                music: None,
                track: None,
                playing: false,
                paused: false,
                speaking: false,
                volume: volume.clamp(0.0, 1.0),
                auto_music,
                announcements,
                mood: None,
                queue: VecDeque::new(),
                seed,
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
        if s.speaking {
            return Outcome::SpeechInProgress;
        }
        let Some(track) = track.filter(|t| self.tracks().iter().any(|known| known == t)) else {
            return Outcome::UnknownTrack;
        };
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

    pub fn pause(&self) -> Outcome {
        let mut s = self.lock();
        if let Some(player) = &s.music {
            player.pause();
        }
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
            s.queue.clear();
        }
        Outcome::Accepted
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
        let mut pool: Vec<String> = audio_files(&self.music_dir.join(m.folder())).into_iter().map(|t| format!("{}/{t}", m.folder())).collect();
        if pool.is_empty() {
            pool = audio_files(&self.music_dir);
        }
        if pool.is_empty() {
            return;
        }
        // Another track than the one playing, if there is a choice.
        if pool.len() > 1 {
            if let Some(cur) = &s.track {
                pool.retain(|t| t != cur);
            }
        }
        s.seed ^= s.seed << 13;
        s.seed ^= s.seed >> 7;
        s.seed ^= s.seed << 17;
        let pick = pool[(s.seed % pool.len() as u64) as usize].clone();
        log::info!("situation '{}': playing {pick}", m.folder());
        let _ = self.start_track(s, &pick);
    }

    /// Called a few times a second: the next situation track when one ends.
    pub fn tick(&self) {
        let mut s = self.lock();
        if s.auto_music && !s.paused && !s.speaking {
            let ended = s.music.as_ref().is_none_or(|p| p.empty());
            if ended {
                if let Some(m) = s.mood {
                    self.play_mood(&mut s, m);
                }
            }
        }
    }

    /// Queue a text-to-speech message from a person (web page, `tts_request`). Music
    /// pauses while it is spoken.
    pub fn speak(self: &Arc<Self>, text: &str) -> Outcome {
        if text.trim().is_empty() || text.chars().count() > MAX_SPEECH_CHARS {
            return Outcome::SpeechRejected;
        }
        if self.mixer.is_none() {
            return Outcome::NoAudioDevice;
        }
        self.enqueue(text.trim().to_owned())
    }

    /// Queue an announcement made by the car itself; dropped while announcements are off.
    pub fn announce(self: &Arc<Self>, text: &str) -> Outcome {
        if !self.lock().announcements {
            return Outcome::Accepted;
        }
        self.speak(text)
    }

    fn enqueue(self: &Arc<Self>, text: String) -> Outcome {
        let mut s = self.lock();
        if s.queue.len() >= MAX_QUEUE {
            s.queue.pop_front();
        }
        s.queue.push_back(text);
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
                match s.queue.pop_front() {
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
            if let Err(e) = self.say(&text) {
                log::warn!("speech failed: {e}");
            }
        }
    }

    fn say(&self, text: &str) -> Result<(), Box<dyn Error>> {
        let mixer = self.mixer.as_ref().ok_or("no audio device")?;
        let dir = PrivateTempDir::create()?;
        let wav = dir.path().join("speech.wav");
        synthesize(text, &wav, &self.voice)?;
        let decoder = open_audio(&wav)?;
        let player = Player::connect_new(mixer);
        player.set_volume(self.lock().volume as f32);
        player.append(decoder);
        let start = Instant::now();
        player.sleep_until_end();
        log::info!("said ({:.1} s): {text}", start.elapsed().as_secs_f64());
        Ok(())
    }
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

/// Render `text` to a WAV file with espeak-ng.
fn synthesize(text: &str, wav: &Path, voice: &Voice) -> Result<(), Box<dyn Error>> {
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
    fn create() -> std::io::Result<PrivateTempDir> {
        static COUNTER: AtomicU64 = AtomicU64::new(0);
        let base = std::env::temp_dir();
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lists_tracks_in_mood_folders() {
        let dir = std::env::temp_dir().join(format!("robocar-audio-test-{}", std::process::id()));
        fs::create_dir_all(dir.join("cruise")).unwrap();
        fs::write(dir.join("a.mp3"), b"").unwrap();
        fs::write(dir.join("notes.txt"), b"").unwrap();
        fs::write(dir.join("cruise/b.OGG"), b"").unwrap();
        let a = Audio::new(None, dir.clone(), Voice::default(), 0.5, true, true);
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

    #[test]
    fn outcome_codes_round_trip() {
        for o in Outcome::ALL {
            assert_eq!(Outcome::from_code(o.code()), Some(o));
        }
        assert_eq!(Outcome::from_code("nope"), None);
    }
}
