//! The `[audio]` table of robocar.toml.
//!
//! On the Pi these were the ROS parameters of robocar-audio. `music_dir` and `routes_dir`
//! are gone (the app's own folders are used), and so is `alsa_card`: Android picks the
//! output itself (the phone's speaker, or whatever is connected to it).

use serde::Deserialize;

use crate::audio::{Voice, NORMAL_RATE};

#[derive(Deserialize, Clone, Debug, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct AudioConfig {
    /// Start volume, 0..1.
    pub volume: f64,
    /// Play music by driving situation at start.
    pub auto_music: bool,
    /// Voice announcements at start.
    pub announcements: bool,
    /// Announce what the camera sees (stop signs, cones, people).
    pub announce_detections: bool,
    /// Language of the voice: an espeak-ng voice or a language tag ("en-us").
    pub voice: String,
    /// Speech speed, words per minute (165 is normal).
    pub speech_rate: u32,
    /// Address of the phone website.
    pub listen: String,
}

impl Default for AudioConfig {
    fn default() -> Self {
        AudioConfig {
            volume: 0.6,
            auto_music: true,
            announcements: true,
            announce_detections: true,
            voice: "en-us".into(),
            speech_rate: NORMAL_RATE,
            listen: "0.0.0.0:8000".into(),
        }
    }
}

impl AudioConfig {
    /// The `[audio]` table of a whole robocar.toml (the other tables belong to other
    /// parts of the car and are not looked at). No `[audio]` table: the defaults.
    pub fn from_toml(text: &str) -> Result<AudioConfig, String> {
        let mut table: toml::Table = toml::from_str(text).map_err(|e| format!("robocar.toml: {e}"))?;
        let cfg: AudioConfig = match table.remove("audio") {
            None => return Ok(AudioConfig::default()),
            Some(audio) => audio.try_into().map_err(|e| format!("robocar.toml [audio]: {e}"))?,
        };
        // "volume = 60" (meaning 60 %) used to play at full volume without a word, and
        // "volume = nan" stayed NaN.
        if !(0.0..=1.0).contains(&cfg.volume) {
            return Err(format!("robocar.toml [audio]: volume must be from 0 to 1 (0.6 is 60 %), not {}", cfg.volume));
        }
        Ok(cfg)
    }

    pub fn voice(&self) -> Voice {
        Voice { voice: self.voice.clone(), rate: self.speech_rate.clamp(80, 400) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_only_the_audio_table() {
        let text = r#"
            [vesc]
            whatever = 1
            [audio]
            volume = 0.3
            voice = "de"
            speech_rate = 1000
            [detector]
            conf = 0.5
        "#;
        let c = AudioConfig::from_toml(text).unwrap();
        assert_eq!(c.volume, 0.3);
        assert_eq!(c.voice().voice, "de");
        assert_eq!(c.voice().rate, 400);
        // Keys not given keep their defaults.
        assert!(c.auto_music && c.announcements && c.announce_detections);
        assert_eq!(c.listen, "0.0.0.0:8000");
        assert_eq!(AudioConfig::from_toml("[vesc]\nx = 1").unwrap(), AudioConfig::default());
    }

    #[test]
    fn mistakes_are_reported_not_ignored() {
        // A Pi-era key, a typo, a wrong type and broken TOML.
        for bad in ["[audio]\nalsa_card = \"Device\"", "[audio]\nvolumee = 0.5", "[audio]\nvolume = \"loud\"", "[audio\n"] {
            assert!(AudioConfig::from_toml(bad).is_err(), "{bad:?}");
        }
        let e = AudioConfig::from_toml("[audio]\nalsa_card = \"Device\"").unwrap_err();
        assert!(e.contains("[audio]") && e.contains("alsa_card"), "{e}");
    }
}
