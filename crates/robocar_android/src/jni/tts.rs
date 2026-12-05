//! The car's voice: Android's TextToSpeech in place of espeak-ng.
//!
//! `TextToSpeech.synthesizeToFile` renders into a WAV file in the app's cache, which
//! robocar_audio then plays like any other sound. The engine writes a zeroed 44-byte
//! header first, the audio, and the real RIFF header when it is done; so the file is
//! complete once it starts with "RIFF....WAVE". The engine binds in the background after
//! `new TextToSpeech(context, null)` (a null OnInitListener is allowed); until then calls
//! return ERROR and are retried.

use super::{app_context, caught, with_env};
use ::jni::objects::JObject;
use ::jni::refs::Global;
use ::jni::{jni_sig, jni_str, JValue};
use robocar_audio::{Synthesizer, Voice};
use std::error::Error;
use std::path::Path;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Mutex;
use std::time::{Duration, Instant};

/// How long one message may take, engine start included.
const TIMEOUT: Duration = Duration::from_secs(15);
/// `TextToSpeech.SUCCESS`.
const SUCCESS: i32 = 0;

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

/// Whether the engine has finished the file: the real header is written last.
pub fn wav_complete(head: &[u8]) -> bool {
    head.len() >= 12 && &head[0..4] == b"RIFF" && &head[8..12] == b"WAVE"
}

fn read_head(wav: &Path) -> Vec<u8> {
    use std::io::Read;
    let mut head = Vec::with_capacity(12);
    if let Ok(f) = std::fs::File::open(wav) {
        let _ = f.take(12).read_to_end(&mut head);
    }
    head
}

impl Synthesizer for AndroidTts {
    fn synthesize(&self, text: &str, wav: &Path, voice: &Voice) -> Result<(), Box<dyn Error>> {
        let deadline = Instant::now() + TIMEOUT;
        let id = format!("robocar-{}", self.utterance.fetch_add(1, Ordering::Relaxed));
        loop {
            if let Err(e) = self.apply_voice(voice) {
                log::warn!("text-to-speech voice: {e}");
            }
            let _ = std::fs::remove_file(wav);
            match self.start(text, wav, &id) {
                Ok(SUCCESS) => break,
                // ERROR (-1): not bound to the engine yet.
                Ok(code) if Instant::now() < deadline => log::debug!("synthesizeToFile: {code}, retrying"),
                Ok(code) => return Err(format!("text-to-speech not ready (synthesizeToFile returned {code})").into()),
                Err(e) => return Err(format!("synthesizeToFile: {e}").into()),
            }
            std::thread::sleep(Duration::from_millis(250));
        }
        loop {
            if wav_complete(&read_head(wav)) {
                return Ok(());
            }
            if Instant::now() >= deadline {
                return Err(format!("text-to-speech did not finish {:?} in {} s", text, TIMEOUT.as_secs()).into());
            }
            std::thread::sleep(Duration::from_millis(30));
        }
    }
}
