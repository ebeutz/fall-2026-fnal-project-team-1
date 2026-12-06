//! The sound engine through its public API: music folders in every state, playing and
//! pausing, the volume's edges, the speech queue (order, overflow, long text, announcements
//! switched off), a text-to-speech engine that fails, writes garbage or panics, and no
//! sound output at all.

mod common;

use std::path::Path;
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use common::*;
use robocar_audio::audio::{Audio, AudioHandle, Outcome, Voice, MAX_SPEECH_CHARS};
use robocar_autonomy::audio_policy::Mood;
use robocar_core::platform::AudioSink;

fn audio_in(dir: &Path, sound: bool, synth: &Arc<FakeSynth>) -> Arc<Audio> {
    let mixer = sound.then(fast_device);
    Arc::new(Audio::new(mixer, dir.join("music"), Voice::default(), 0.5, true, true, Box::new(SharedSynth(synth.clone())), dir.join("cache")))
}

fn wait_quiet(a: &Audio) {
    let limit = Instant::now() + Duration::from_secs(10);
    while a.status().speaking {
        assert!(Instant::now() < limit, "still speaking after 10 s");
        thread::sleep(Duration::from_millis(5));
    }
}

/// Wait until the engine has been asked for `n` messages (the speech thread is busy).
fn wait_asked(synth: &FakeSynth, n: usize) {
    let limit = Instant::now() + Duration::from_secs(10);
    while synth.said.lock().unwrap().len() < n {
        assert!(Instant::now() < limit, "the speech thread never started");
        thread::sleep(Duration::from_millis(1));
    }
}

fn write(path: &Path, data: &[u8]) {
    std::fs::create_dir_all(path.parent().unwrap()).unwrap();
    std::fs::write(path, data).unwrap();
}

#[test]
fn the_mood_folders_are_the_ones_the_readme_names() {
    let names: Vec<&str> = Mood::ALL.iter().map(|m| m.folder()).collect();
    assert_eq!(names, ["idle", "manual", "cruise", "caution", "stopped", "arrived"]);
}

#[test]
fn music_folders_missing_empty_odd_and_full() {
    let dir = TempDir::new("tracks");
    let synth = FakeSynth::new(SynthMode::Ok);
    let a = audio_in(dir.path(), true, &synth);
    let m = dir.path().join("music");
    // No music folder at all (the app could not create it): nothing, and nothing breaks.
    assert!(a.tracks().is_empty());
    a.set_mood(Mood::Cruise);
    a.tick();
    assert_eq!(a.status().track, None);
    // Empty folders.
    for mood in Mood::ALL {
        std::fs::create_dir_all(m.join(mood.folder())).unwrap();
    }
    assert!(a.tracks().is_empty());
    // Every kind of name.
    write(&m.join("root.MP3"), b"");
    write(&m.join("cruise/Ünïcødé 🎵 song.flac"), b"");
    write(&m.join("cruise/b.Ogg"), b"");
    write(&m.join("idle/a.wav"), b"");
    write(&m.join("idle/notes.txt"), b"");
    write(&m.join("idle/cover.jpg"), b"");
    write(&m.join("idle/noext"), b"");
    write(&m.join("idle/.mp3"), b""); // a dotfile, not a track
    std::fs::create_dir_all(m.join("idle/folder.mp3")).unwrap();
    write(&m.join("rock/elsewhere.mp3"), b""); // not a situation's folder
    write(&m.join("cruise/deeper/x.mp3"), b""); // not directly in it
    #[cfg(unix)]
    {
        use std::os::unix::ffi::OsStrExt;
        // A name that is not UTF-8 (copied from an old FAT stick): skipped, not a panic.
        write(&m.join("cruise").join(std::ffi::OsStr::from_bytes(b"bad\xff.mp3")), b"");
        std::os::unix::fs::symlink(m.join("idle/a.wav"), m.join("idle/link.wav")).unwrap();
    }
    assert_eq!(a.tracks(), vec!["cruise/b.Ogg", "cruise/Ünïcødé 🎵 song.flac", "idle/a.wav", "root.MP3"]);
    let st = a.status();
    assert_eq!(st.tracks.len(), 4);
    assert_eq!(st.music_dir, m);
}

#[test]
fn playing_by_hand_with_good_broken_vanished_and_unicode_files() {
    let dir = TempDir::new("play");
    let synth = FakeSynth::new(SynthMode::Ok);
    let a = audio_in(dir.path(), true, &synth);
    let m = dir.path().join("music");
    write(&m.join("cruise/Ünïcødé 🎵.wav"), &wav_bytes(5.0));
    write(&m.join("broken.mp3"), b"ID3 but not really an mp3");
    write(&m.join("empty.wav"), b"");
    write(&m.join("gone.ogg"), b"");
    assert_eq!(a.play(Some("cruise/Ünïcødé 🎵.wav")), Outcome::Accepted);
    let st = a.status();
    assert!(st.playing && !st.paused && !st.auto_music, "picking a track turns situation music off");
    assert_eq!(st.track.as_deref(), Some("cruise/Ünïcødé 🎵.wav"));
    // Files that are not sound: refused, and the track playing goes on.
    assert_eq!(a.play(Some("broken.mp3")), Outcome::PlaybackFailed);
    assert_eq!(a.play(Some("empty.wav")), Outcome::PlaybackFailed);
    std::fs::remove_file(m.join("gone.ogg")).unwrap();
    assert_eq!(a.play(Some("gone.ogg")), Outcome::UnknownTrack);
    assert_eq!(a.status().track.as_deref(), Some("cruise/Ünïcødé 🎵.wav"));
    assert!(a.status().playing);
    // Names that are not tracks.
    for t in [None, Some(""), Some("../music/broken.mp3"), Some("/etc/passwd"), Some("cruise"), Some("cruise/"), Some("CRUISE/Ünïcødé 🎵.wav")] {
        assert_eq!(a.play(t), Outcome::UnknownTrack, "{t:?}");
    }
    // Pause, resume, stop.
    assert_eq!(a.pause(), Outcome::Accepted);
    assert!(a.status().paused && a.status().playing);
    assert_eq!(a.resume(), Outcome::Accepted);
    assert!(!a.status().paused);
    assert_eq!(a.stop(), Outcome::Accepted);
    let st = a.status();
    assert!(!st.playing && st.track.is_none() && !st.auto_music);
    // Stopping with nothing playing is fine; pausing says there is nothing to pause, and
    // pauses nothing (it used to set "paused", which held back the situation music).
    assert_eq!(a.pause(), Outcome::NothingPlaying);
    assert!(!a.status().paused);
    assert_eq!(a.stop(), Outcome::Accepted);
    assert_eq!(a.resume(), Outcome::Accepted);
}

#[test]
fn volume_edges() {
    let dir = TempDir::new("volume");
    let synth = FakeSynth::new(SynthMode::Ok);
    let a = audio_in(dir.path(), false, &synth);
    for ok in [0.0, -0.0, 1.0, 0.5, f64::MIN_POSITIVE] {
        assert_eq!(a.set_volume(ok), Outcome::Accepted, "{ok}");
        assert_eq!(a.status().volume, ok);
    }
    for bad in [-0.01, 1.000_001, f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 100.0] {
        assert_eq!(a.set_volume(bad), Outcome::InvalidVolume, "{bad}");
        assert_eq!(a.status().volume, f64::MIN_POSITIVE, "a refused volume changed it");
    }
    // At construction (from robocar.toml) the volume is brought into 0..1, NaN included.
    for (given, used) in [(-1.0, 0.0), (7.0, 1.0), (f64::INFINITY, 1.0), (f64::NEG_INFINITY, 0.0), (0.3, 0.3)] {
        let a = Audio::new(None, dir.path().into(), Voice::default(), given, true, true, Box::new(SharedSynth(synth.clone())), dir.path().join("c"));
        assert_eq!(a.status().volume, used, "{given}");
    }
    let a = Audio::new(None, dir.path().into(), Voice::default(), f64::NAN, true, true, Box::new(SharedSynth(synth.clone())), dir.path().join("c"));
    let v = a.status().volume;
    assert!((0.0..=1.0).contains(&v), "a NaN volume stayed NaN ({v}): the page shows 0 %, the JSON null, and the mixer multiplies by NaN");
}

#[test]
fn situation_music_follows_the_mood_and_the_switches() {
    let dir = TempDir::new("moods");
    let synth = FakeSynth::new(SynthMode::Ok);
    let a = audio_in(dir.path(), true, &synth);
    let m = dir.path().join("music");
    write(&m.join("cruise/c.wav"), &wav_bytes(5.0));
    write(&m.join("fallback.wav"), &wav_bytes(5.0));
    a.set_mood(Mood::Cruise);
    assert_eq!(a.status().track.as_deref(), Some("cruise/c.wav"));
    assert_eq!(a.status().mood, Some(Mood::Cruise));
    // An empty situation folder: the files directly in music/.
    a.set_mood(Mood::Stopped);
    assert_eq!(a.status().track.as_deref(), Some("fallback.wav"));
    // Off: the mood is remembered, the music does not change.
    assert_eq!(a.set_auto_music(false), Outcome::Accepted);
    a.set_mood(Mood::Cruise);
    assert_eq!(a.status().track.as_deref(), Some("fallback.wav"));
    // On again: the current situation's music at once.
    assert_eq!(a.set_auto_music(true), Outcome::Accepted);
    assert_eq!(a.status().track.as_deref(), Some("cruise/c.wav"));
    // Paused by hand: a new situation does not start music behind the person's back.
    a.pause();
    a.set_mood(Mood::Stopped);
    assert_eq!(a.status().track.as_deref(), Some("cruise/c.wav"));
    assert!(a.status().paused);
    a.resume();
    // A track picked by hand stays: situation music is off.
    a.play(Some("fallback.wav"));
    a.set_mood(Mood::Arrived);
    a.tick();
    assert_eq!(a.status().track.as_deref(), Some("fallback.wav"));
    // Stop turns it off too.
    a.set_auto_music(true);
    a.stop();
    a.set_mood(Mood::Cruise);
    a.tick();
    assert_eq!(a.status().track, None);
}

#[test]
fn no_sound_output_refuses_sound_and_keeps_everything_else() {
    let dir = TempDir::new("nodev");
    let synth = FakeSynth::new(SynthMode::Ok);
    let a = audio_in(dir.path(), false, &synth);
    write(&dir.path().join("music/a.wav"), &wav_bytes(0.1));
    assert_eq!(a.speak("Hello"), Outcome::NoAudioDevice);
    assert_eq!(a.announce("Person ahead. Stopping."), Outcome::NoAudioDevice);
    assert_eq!(a.play(Some("a.wav")), Outcome::NoAudioDevice);
    assert_eq!(a.set_volume(0.2), Outcome::Accepted);
    assert_eq!(a.set_announcements(false), Outcome::Accepted);
    // Invalid text is still invalid.
    assert_eq!(a.speak(""), Outcome::SpeechRejected);
    let st = a.status();
    assert!(!st.device && !st.speaking && st.queued == 0);
    assert!(synth.said.lock().unwrap().is_empty());
}

#[test]
fn speech_text_limits() {
    let dir = TempDir::new("text");
    let synth = FakeSynth::new(SynthMode::Ok);
    let a = audio_in(dir.path(), true, &synth);
    assert_eq!(MAX_SPEECH_CHARS, 300);
    for bad in [String::new(), " ".into(), "\n\t\r".into(), "x".repeat(301), "é".repeat(301), "\u{1F697}".repeat(301)] {
        assert_eq!(a.speak(&bad), Outcome::SpeechRejected, "{} chars", bad.chars().count());
        assert_eq!(a.announce(&bad), Outcome::SpeechRejected);
    }
    // 300 characters of any width, and text padded with spaces (trimmed for the voice).
    assert_eq!(a.speak(&"\u{1F697}".repeat(300)), Outcome::Accepted);
    assert_eq!(a.speak("   padded   "), Outcome::Accepted);
    assert_eq!(a.speak("line one\nline two <b>&amp; \"quotes\"</b>"), Outcome::Accepted);
    wait_quiet(&a);
    let said = synth.said.lock().unwrap().clone();
    assert_eq!(said[1], "padded");
    assert_eq!(said[2], "line one\nline two <b>&amp; \"quotes\"</b>");
}

#[test]
fn the_speech_queue_keeps_order_and_drops_the_oldest_when_full() {
    let dir = TempDir::new("queue");
    let synth = FakeSynth::new(SynthMode::Ok);
    *synth.delay.lock().unwrap() = Duration::from_millis(150);
    let a = audio_in(dir.path(), true, &synth);
    assert_eq!(a.speak("first"), Outcome::Accepted);
    // While "first" is being said, seven more: the queue holds four.
    wait_asked(&synth, 1);
    for i in 2..=8 {
        assert_eq!(a.speak(&format!("message {i}")), Outcome::Accepted);
    }
    assert_eq!(a.status().queued, 4);
    assert!(a.status().speaking);
    wait_quiet(&a);
    assert_eq!(*synth.said.lock().unwrap(), ["first", "message 5", "message 6", "message 7", "message 8"]);
    assert_eq!(a.status().queued, 0);
}

#[test]
fn announcements_off_drop_the_cars_own_but_keep_what_people_typed() {
    let dir = TempDir::new("announce");
    let synth = FakeSynth::new(SynthMode::Ok);
    *synth.delay.lock().unwrap() = Duration::from_millis(150);
    let a = audio_in(dir.path(), true, &synth);
    let car: &dyn AudioSink = &AudioHandle(a.clone());
    assert_eq!(a.speak("typed first"), Outcome::Accepted);
    wait_asked(&synth, 1);
    car.announce("Obstacle ahead. Going around it.");
    assert_eq!(a.speak("typed second"), Outcome::Accepted);
    // Switched off while those wait: the car's announcement goes, the person's stays.
    a.set_announcements(false);
    car.announce("Stop sign ahead.");
    assert_eq!(a.announce("Emergency stop."), Outcome::Accepted, "dropped quietly, not an error");
    wait_quiet(&a);
    assert_eq!(*synth.said.lock().unwrap(), ["typed first", "typed second"]);
    a.set_announcements(true);
    car.announce("We have arrived at the destination.");
    wait_quiet(&a);
    assert_eq!(synth.said.lock().unwrap().last().map(String::as_str), Some("We have arrived at the destination."));
    assert!(a.status().announcements);
}

#[test]
fn music_pauses_while_the_car_speaks_and_comes_back() {
    let dir = TempDir::new("duck");
    let synth = FakeSynth::new(SynthMode::Ok);
    *synth.delay.lock().unwrap() = Duration::from_millis(200);
    let a = audio_in(dir.path(), true, &synth);
    write(&dir.path().join("music/song.wav"), &wav_bytes(10.0));
    assert_eq!(a.play(Some("song.wav")), Outcome::Accepted);
    assert_eq!(a.speak("Hello"), Outcome::Accepted);
    let st = a.status();
    assert!(st.speaking && st.playing && !st.paused);
    // A track cannot be started over the voice.
    assert_eq!(a.play(Some("song.wav")), Outcome::SpeechInProgress);
    wait_quiet(&a);
    let st = a.status();
    assert!(st.playing && !st.paused && st.track.as_deref() == Some("song.wav"));
    assert_eq!(a.play(Some("song.wav")), Outcome::Accepted);
    // Paused by hand before speaking: still paused after.
    a.pause();
    a.speak("Again");
    wait_quiet(&a);
    assert!(a.status().paused);
}

/// The text-to-speech engine fails, writes something that is not sound, or panics. The
/// car must not stay "speaking" for good: that would keep the music paused, refuse every
/// track ("Speech in progress") and never say anything again.
#[test]
fn a_failing_or_panicking_synthesizer_does_not_silence_the_car_for_good() {
    for mode in [SynthMode::Fail, SynthMode::Garbage, SynthMode::Panic] {
        let dir = TempDir::new("synth-fail");
        let synth = FakeSynth::new(mode);
        let a = audio_in(dir.path(), true, &synth);
        write(&dir.path().join("music/song.wav"), &wav_bytes(10.0));
        assert_eq!(a.play(Some("song.wav")), Outcome::Accepted);
        assert_eq!(a.speak("one"), Outcome::Accepted, "{mode:?}");
        assert_eq!(a.speak("two"), Outcome::Accepted, "{mode:?}");
        let limit = Instant::now() + Duration::from_secs(5);
        while a.status().speaking && Instant::now() < limit {
            thread::sleep(Duration::from_millis(5));
        }
        let st = a.status();
        assert!(!st.speaking, "{mode:?}: still 'speaking' after the engine failed");
        assert!(st.playing && !st.paused, "{mode:?}: the music did not come back");
        assert_eq!(a.play(Some("song.wav")), Outcome::Accepted, "{mode:?}");
        // The engine works again: speech works again.
        *synth.mode.lock().unwrap() = SynthMode::Ok;
        assert_eq!(a.speak("three"), Outcome::Accepted);
        wait_quiet(&a);
        let said = synth.said.lock().unwrap().clone();
        assert_eq!(said.last().map(String::as_str), Some("three"), "{mode:?}: {said:?}");
        // Nothing is left behind in the cache folder.
        let left: Vec<_> = std::fs::read_dir(dir.path().join("cache")).map(|d| d.flatten().map(|e| e.file_name()).collect()).unwrap_or_default();
        assert!(left.is_empty(), "{mode:?}: {left:?}");
    }
}

#[test]
fn a_cache_folder_that_cannot_be_written_only_costs_the_voice() {
    let dir = TempDir::new("nocache");
    let synth = FakeSynth::new(SynthMode::Ok);
    // The "cache folder" is a file: no private folder can be made in it.
    std::fs::write(dir.path().join("cache"), b"").unwrap();
    let a = audio_in(dir.path(), true, &synth);
    assert_eq!(a.speak("hello"), Outcome::Accepted);
    wait_quiet(&a);
    assert!(synth.said.lock().unwrap().is_empty());
    assert_eq!(a.speak("again"), Outcome::Accepted);
    wait_quiet(&a);
}

/// The phone's output, opened as the app does. Without a sound device (CI) it reports an
/// error at once; with one it plays. Either way it answers.
#[test]
fn the_speaker_opens_or_says_why_without_hanging() {
    let (tx, rx) = std::sync::mpsc::channel();
    thread::spawn(move || {
        let result = robocar_audio::Speaker::open().map(|s| {
            let mixer = s.mixer();
            mixer.add(rodio::source::Zero::new(std::num::NonZero::new(1).unwrap(), std::num::NonZero::new(8000).unwrap()));
            drop(s);
        });
        let _ = tx.send(result.map_err(|e| e.to_string()));
    });
    match rx.recv_timeout(Duration::from_secs(20)) {
        Ok(Ok(())) => {}
        Ok(Err(e)) => assert!(!e.is_empty()),
        Err(_) => panic!("Speaker::open hung"),
    }
}

/// A burst of the same words (a quick phrase tapped again and again, the car repeating an
/// announcement) waits once. Copies used to fill the queue, were said one after the other,
/// and pushed out what else was waiting, a person's message included.
#[test]
fn a_burst_of_the_same_words_waits_once_and_pushes_nothing_out() {
    let dir = TempDir::new("burst");
    let synth = FakeSynth::new(SynthMode::Ok);
    *synth.delay.lock().unwrap() = Duration::from_millis(150);
    let a = audio_in(dir.path(), true, &synth);
    let car: &dyn AudioSink = &AudioHandle(a.clone());
    assert_eq!(a.speak("first"), Outcome::Accepted);
    wait_asked(&synth, 1);
    assert_eq!(a.speak("Please let me through."), Outcome::Accepted);
    for _ in 0..6 {
        assert_eq!(a.speak("Excuse me, please."), Outcome::Accepted);
        car.announce("Person ahead. Stopping.");
        assert_eq!(a.speak("  Excuse me, please.  "), Outcome::Accepted);
    }
    assert_eq!(a.status().queued, 3);
    wait_quiet(&a);
    assert_eq!(*synth.said.lock().unwrap(), ["first", "Please let me through.", "Excuse me, please.", "Person ahead. Stopping."]);
    // Once said, the same words can be said again.
    assert_eq!(a.speak("Excuse me, please."), Outcome::Accepted);
    wait_quiet(&a);
    assert_eq!(synth.said.lock().unwrap().last().map(String::as_str), Some("Excuse me, please."));
    // A person's words that the car also announces are kept as the person's: they do not
    // expire with the car's.
    *synth.delay.lock().unwrap() = Duration::from_millis(300);
    assert_eq!(a.speak("long one"), Outcome::Accepted);
    wait_asked(&synth, 6);
    car.announce("Thank you!");
    assert_eq!(a.speak("Thank you!"), Outcome::Accepted);
    wait_quiet(&a);
    assert_eq!(synth.said.lock().unwrap().last().map(String::as_str), Some("Thank you!"));
}
