//! The car's voice: Android's TextToSpeech in place of espeak-ng.
//!
//! `TextToSpeech.synthesizeToFile` renders into a WAV file in the app's cache, which
//! robocar_audio then plays like any other sound. The engine writes a zeroed 44-byte
//! header first, the audio, and the real RIFF header when it is done; so the file is
//! complete once it starts with "RIFF....WAVE". The engine binds in the background after
//! `new TextToSpeech(context, null)` (a null OnInitListener is allowed); until then calls
//! return ERROR and are retried.

use std::path::Path;
use std::time::{Duration, Instant};

/// How long one message may take, engine start included.
pub const TIMEOUT: Duration = Duration::from_secs(15);
/// Pause between synthesizeToFile calls while the engine is not bound yet.
pub const RETRY: Duration = Duration::from_millis(250);
/// How often the file is looked at while the engine writes it.
pub const POLL: Duration = Duration::from_millis(30);
/// `TextToSpeech.SUCCESS`.
pub const SUCCESS: i32 = 0;

/// Whether the engine has finished the file: the real header is written last.
pub fn wav_complete(head: &[u8]) -> bool {
    head.len() >= 12 && &head[0..4] == b"RIFF" && &head[8..12] == b"WAVE"
}

/// The first 12 bytes of the file (fewer if it is shorter or missing).
pub fn read_head(wav: &Path) -> Vec<u8> {
    use std::io::Read;
    let mut head = Vec::with_capacity(12);
    if let Ok(f) = std::fs::File::open(wav) {
        let _ = f.take(12).read_to_end(&mut head);
    }
    head
}

/// One message: `start` (one synthesizeToFile call: the engine's return code) until the
/// engine takes it, retried every `retry` while it answers ERROR (not bound yet), then
/// waits for `wav` to be complete, all within `timeout`.
pub fn synthesize_with(
    mut start: impl FnMut() -> Result<i32, String>,
    text: &str,
    wav: &Path,
    timeout: Duration,
    retry: Duration,
    poll: Duration,
) -> Result<(), String> {
    let deadline = Instant::now() + timeout;
    loop {
        match start() {
            Ok(SUCCESS) => break,
            // ERROR (-1): not bound to the engine yet.
            Ok(code) if Instant::now() < deadline => log::debug!("synthesizeToFile: {code}, retrying"),
            Ok(code) => return Err(format!("text-to-speech not ready (synthesizeToFile returned {code})")),
            Err(e) => return Err(format!("synthesizeToFile: {e}")),
        }
        std::thread::sleep(retry);
    }
    loop {
        if wav_complete(&read_head(wav)) {
            return Ok(());
        }
        if Instant::now() >= deadline {
            return Err(format!("text-to-speech did not finish {text:?} in {} s", timeout.as_secs_f32()));
        }
        std::thread::sleep(poll);
    }
}

#[cfg(target_os = "android")]
pub use android::AndroidTts;

#[cfg(target_os = "android")]
mod android {
    use super::{synthesize_with, POLL, RETRY, TIMEOUT};
    use crate::jni::{app_context, caught, with_env};
    use ::jni::objects::JObject;
    use ::jni::refs::Global;
    use ::jni::{jni_sig, jni_str, JValue};
    use robocar_audio::{Synthesizer, Voice};
    use std::error::Error;
    use std::path::Path;
    use std::sync::atomic::{AtomicU64, Ordering};
    use std::sync::Mutex;

    pub struct AndroidTts {
        tts: Global<JObject<'static>>,
        /// The voice last set on the engine (language and rate), to set it only on change.
        applied: Mutex<Option<(String, u32)>>,
        utterance: AtomicU64,
    }

    impl AndroidTts {
        /// Start the default text-to-speech engine (it binds in the background).
        pub fn new() -> Result<AndroidTts, String> {
            let ctx = app_context()?;
            let tts = with_env(|env| {
                let tts = env.new_object(
                    jni_str!("android/speech/tts/TextToSpeech"),
                    jni_sig!("(Landroid/content/Context;Landroid/speech/tts/TextToSpeech$OnInitListener;)V"),
                    &[JValue::Object(ctx.as_obj()), JValue::Object(&JObject::null())],
                )?;
                env.new_global_ref(&tts)
            })?;
            Ok(AndroidTts { tts, applied: Mutex::new(None), utterance: AtomicU64::new(0) })
        }

        /// Set language and speed when they changed. setLanguage fails until the engine is
        /// bound, so it is tried again with the next message.
        fn apply_voice(&self, voice: &Voice) -> Result<(), String> {
            let mut applied = self.applied.lock().unwrap_or_else(|p| p.into_inner());
            let want = (voice.voice.clone(), voice.rate);
            if applied.as_ref() == Some(&want) {
                return Ok(());
            }
            let tts = self.tts.as_obj();
            let ok = with_env(|env| {
                let r = env.call_method(tts, jni_str!("setSpeechRate"), jni_sig!("(F)I"), &[JValue::Float(voice.speed_factor())]);
                caught(env, r).map_err(|e| ::jni::errors::Error::ParseFailed(format!("setSpeechRate: {e}")))?;
                // "en-us" is a language tag as Locale reads it (case does not matter).
                let tag = env.new_string(voice.voice.replace('_', "-"))?;
                let locale = env
                    .call_static_method(
                        jni_str!("java/util/Locale"),
                        jni_str!("forLanguageTag"),
                        jni_sig!("(Ljava/lang/String;)Ljava/util/Locale;"),
                        &[JValue::Object(&tag)],
                    )?
                    .l()?;
                let r = env.call_method(tts, jni_str!("setLanguage"), jni_sig!("(Ljava/util/Locale;)I"), &[JValue::Object(&locale)]);
                // LANG_AVAILABLE (0) and better are >= 0; LANG_MISSING_DATA -1, NOT_SUPPORTED -2.
                Ok(caught(env, r).ok().and_then(|v| v.i().ok()).unwrap_or(-2))
            })?;
            if ok >= 0 {
                *applied = Some(want);
            } else {
                log::debug!("text-to-speech: language {:?} not set ({ok}; the engine may still be starting)", voice.voice);
            }
            Ok(())
        }

        /// One synthesizeToFile call; the engine's return code.
        fn start(&self, text: &str, wav: &Path, id: &str) -> Result<i32, String> {
            let tts = self.tts.as_obj();
            with_env(|env| {
                let text = env.new_string(text)?;
                let path = env.new_string(wav.to_string_lossy())?;
                let file = env.new_object(jni_str!("java/io/File"), jni_sig!("(Ljava/lang/String;)V"), &[JValue::Object(&path)])?;
                let params = env.new_object(jni_str!("android/os/Bundle"), jni_sig!("()V"), &[])?;
                let id = env.new_string(id)?;
                env.call_method(
                    tts,
                    jni_str!("synthesizeToFile"),
                    jni_sig!("(Ljava/lang/CharSequence;Landroid/os/Bundle;Ljava/io/File;Ljava/lang/String;)I"),
                    &[JValue::Object(&text), JValue::Object(&params), JValue::Object(&file), JValue::Object(&id)],
                )?
                .i()
            })
        }
    }

    impl Synthesizer for AndroidTts {
        fn synthesize(&self, text: &str, wav: &Path, voice: &Voice) -> Result<(), Box<dyn Error>> {
            let id = format!("robocar-{}", self.utterance.fetch_add(1, Ordering::Relaxed));
            let start = || {
                if let Err(e) = self.apply_voice(voice) {
                    log::warn!("text-to-speech voice: {e}");
                }
                let _ = std::fs::remove_file(wav);
                self.start(text, wav, &id)
            };
            synthesize_with(start, text, wav, TIMEOUT, RETRY, POLL).map_err(Into::into)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Seek, SeekFrom, Write};
    use std::path::PathBuf;

    /// A fresh file name under the target's temporary folder (no tempfile dependency).
    fn temp(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("robocar-tts-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join(name);
        let _ = std::fs::remove_file(&p);
        p
    }

    /// The 44-byte header the engine writes last (16-bit mono 22050 Hz PCM).
    fn header(data_len: u32) -> Vec<u8> {
        let mut h = Vec::new();
        h.extend_from_slice(b"RIFF");
        h.extend_from_slice(&(36 + data_len).to_le_bytes());
        h.extend_from_slice(b"WAVEfmt ");
        h.extend_from_slice(&16u32.to_le_bytes());
        h.extend_from_slice(&[1, 0, 1, 0]);
        h.extend_from_slice(&22050u32.to_le_bytes());
        h.extend_from_slice(&44100u32.to_le_bytes());
        h.extend_from_slice(&[2, 0, 16, 0]);
        h.extend_from_slice(b"data");
        h.extend_from_slice(&data_len.to_le_bytes());
        assert_eq!(h.len(), 44);
        h
    }

    const MS: Duration = Duration::from_millis(1);

    #[test]
    fn header_checks() {
        let h = header(100);
        assert!(wav_complete(&h));
        assert!(wav_complete(&h[..12]));
        // Every shorter piece (a header being written) is not complete.
        for n in 0..12 {
            assert!(!wav_complete(&h[..n]), "{n} bytes");
        }
        // The engine's placeholder: 44 zero bytes.
        assert!(!wav_complete(&[0u8; 44]));
        // Other RIFF kinds and big-endian RIFX are not the engine's WAV.
        assert!(!wav_complete(b"RIFX\0\0\0\0WAVE"));
        assert!(!wav_complete(b"RIFF\0\0\0\0AVI "));
        assert!(!wav_complete(b"RF64\xff\xff\xff\xffWAVE"));
        // Only the magic is checked: the format (rate, channels, bits) is the player's.
        let mut odd = header(0);
        odd[22] = 2; // stereo
        assert!(wav_complete(&odd));
    }

    #[test]
    fn reading_the_head_of_files() {
        let p = temp("head.wav");
        assert!(read_head(&p).is_empty(), "missing file");
        std::fs::write(&p, b"RIF").unwrap();
        assert_eq!(read_head(&p), b"RIF");
        let mut big = header(1 << 16);
        big.resize(44 + (1 << 16), 7);
        std::fs::write(&p, &big).unwrap();
        assert_eq!(read_head(&p), &big[..12]);
        // A folder where the file should be: nothing read, no panic.
        let d = temp("a-folder.wav");
        std::fs::create_dir_all(&d).unwrap();
        assert!(!wav_complete(&read_head(&d)));
    }

    #[test]
    fn engine_not_bound_yet_then_ready() {
        let p = temp("bound.wav");
        let mut calls = 0;
        let start = || {
            calls += 1;
            if calls < 3 {
                return Ok(-1);
            }
            std::fs::write(&p, header(0)).unwrap();
            Ok(SUCCESS)
        };
        synthesize_with(start, "hello", &p, Duration::from_secs(5), MS, MS).unwrap();
        assert_eq!(calls, 3);
    }

    #[test]
    fn engine_missing() {
        // No engine installed (or it never binds): ERROR until the deadline.
        let p = temp("missing.wav");
        let t = Instant::now();
        let e = synthesize_with(|| Ok(-1), "hello", &p, 50 * MS, 5 * MS, MS).unwrap_err();
        assert!(e.contains("not ready") && e.contains("-1"), "{e}");
        assert!(t.elapsed() >= 50 * MS && t.elapsed() < Duration::from_secs(2));
        // A Java exception from the call ends it at once.
        let mut calls = 0;
        let e = synthesize_with(
            || {
                calls += 1;
                Err("java.lang.IllegalStateException: shut down".to_string())
            },
            "hello",
            &p,
            Duration::from_secs(5),
            MS,
            MS,
        )
        .unwrap_err();
        assert!(e.starts_with("synthesizeToFile: java.lang.IllegalStateException"), "{e}");
        assert_eq!(calls, 1);
    }

    #[test]
    fn growing_file_is_waited_for() {
        // The engine's way: the zeroed placeholder, the audio in pieces, the real header last.
        let p = temp("growing.wav");
        let writer_path = p.clone();
        let start = move || {
            let path = writer_path.clone();
            std::thread::spawn(move || {
                let mut f = std::fs::File::create(&path).unwrap();
                f.write_all(&[0u8; 44]).unwrap();
                for _ in 0..5 {
                    std::thread::sleep(10 * MS);
                    f.write_all(&[1u8; 1000]).unwrap();
                }
                f.seek(SeekFrom::Start(0)).unwrap();
                f.write_all(&header(5000)).unwrap();
            });
            Ok(SUCCESS)
        };
        synthesize_with(start, "growing", &p, Duration::from_secs(10), MS, MS).unwrap();
        let bytes = std::fs::read(&p).unwrap();
        assert!(wav_complete(&bytes));
    }

    #[test]
    fn never_finishes_or_wrong_file() {
        // The placeholder is written and the engine dies: the deadline ends the wait.
        let p = temp("stuck.wav");
        let q = p.clone();
        let e = synthesize_with(
            move || {
                std::fs::write(&q, [0u8; 44 + 500]).unwrap();
                Ok(SUCCESS)
            },
            "stuck",
            &p,
            40 * MS,
            MS,
            5 * MS,
        )
        .unwrap_err();
        assert!(e.contains("did not finish \"stuck\""), "{e}");
        // Accepted, but no file ever appears.
        let p = temp("never.wav");
        assert!(synthesize_with(|| Ok(SUCCESS), "x", &p, 20 * MS, MS, MS).is_err());
        // A file that is not a WAV at all.
        let p = temp("notwav.wav");
        let q = p.clone();
        assert!(synthesize_with(
            move || {
                std::fs::write(&q, b"<html>error</html>").unwrap();
                Ok(SUCCESS)
            },
            "x",
            &p,
            20 * MS,
            MS,
            MS
        )
        .is_err());
    }

    #[test]
    fn a_finished_file_counts_even_at_the_deadline() {
        // The engine answered on the last retry: a complete file is still taken.
        let p = temp("late.wav");
        let q = p.clone();
        let start = move || {
            std::thread::sleep(30 * MS);
            std::fs::write(&q, header(0)).unwrap();
            Ok(SUCCESS)
        };
        synthesize_with(start, "late", &p, 10 * MS, MS, MS).unwrap();
    }
}
