//! Putting a new `robocar.toml` in force while the app runs (the Settings page's "Apply"),
//! without *Force stop*: the car is rebuilt with its new tables (`Car::reconfigure`: the
//! emergency stop engaged, the car standing), the sound takes its new switches and voice,
//! the detector its new thresholds, and the headlight its switch and thresholds. The
//! website, the camera, the USB link to the VESC and the simulator keep running. What
//! cannot change while running ([`crate::live`] is false) waits for the next start.

use crate::{load, Loaded};
use robocar_audio::settings::ConfigApp;
use robocar_audio::Audio;
use robocar_core::car::Car;
use robocar_vision::DetectorConfig;
use serde::Serialize;
use std::sync::Arc;
use std::time::Duration;

/// How long "Apply" waits for the car to stand after the emergency stop, s.
pub const STAND_WAIT: Duration = Duration::from_secs(5);

/// What a new file is put in force on.
pub struct Live {
    pub car: Arc<Car>,
    pub audio: Arc<Audio>,
    /// Hands the detector its new settings (the app's detector thread takes them before
    /// its next frame); None where there is no detector (the PC harness).
    pub detector: Option<Box<dyn Fn(DetectorConfig) + Send + Sync>>,
    /// How to restart the app, for the settings that need it.
    pub restart_how: String,
}

fn same<T: Serialize>(a: &T, b: &T) -> bool {
    toml::Value::try_from(a).ok() == toml::Value::try_from(b).ok()
}

impl Live {
    /// Put `new` in force, `old` having been. The emergency stop must be engaged; waits up
    /// to [`STAND_WAIT`] for the car to stand. Ok: what was done.
    pub fn put_in_force(&self, old: &Loaded, new: &Loaded) -> Result<String, String> {
        let mut done = Vec::new();
        if !same(&old.core, &new.core) {
            if !self.car.wait_standing(STAND_WAIT) {
                return Err("the car is still moving: nothing applied; apply again once it stands".into());
            }
            self.car.reconfigure(new.core.clone())?;
            done.push("the car's settings ([vesc] [teleop] [safety] [navigator] [lidar])");
        }
        let (a, b) = (&old.audio, &new.audio);
        if a.volume != b.volume {
            self.audio.set_volume(b.volume);
            done.push("the volume");
        }
        if a.auto_music != b.auto_music {
            self.audio.set_auto_music(b.auto_music);
            done.push("situation music");
        }
        if a.announcements != b.announcements {
            self.audio.set_announcements(b.announcements);
            done.push("announcements");
        }
        if a.announce_detections != b.announce_detections {
            self.car.set_announce_detections(b.announce_detections);
            done.push("announcing what the camera sees");
        }
        if a.voice != b.voice || a.speech_rate != b.speech_rate {
            self.audio.set_voice(b.voice());
            done.push("the voice");
        }
        // The headlight: the camera takes it through its open session. A new `torch` is
        // the start mode and switches it now too; new thresholds alone keep the switch as
        // it was turned while running.
        let (a, b) = (&old.camera, &new.camera);
        if a.torch != b.torch || !same(&(a.torch_on_lux, a.torch_off_lux), &(b.torch_on_lux, b.torch_off_lux)) {
            let mut settings = b.headlight();
            if a.torch == b.torch {
                settings.mode = self.car.headlight().mode();
            }
            self.car.configure_headlight(settings, true);
            done.push("the headlight");
        }
        if !same(&old.detector, &new.detector) {
            if let Some(d) = &self.detector {
                d(new.detector.clone());
                done.push("the detector's settings");
            }
        }
        Ok(if done.is_empty() { "nothing to change while running".to_string() } else { format!("in force now: {}", done.join(", ")) })
    }
}

impl ConfigApp for Live {
    fn check(&self, text: &str) -> Vec<String> {
        crate::check(text)
    }

    fn defaults(&self) -> toml::Table {
        crate::defaults()
    }

    fn live(&self, table: &str, key: &str) -> bool {
        crate::live(table, key)
    }

    fn apply(&self, running: &str, text: &str) -> Result<String, String> {
        self.put_in_force(&load(running), &load(text))
    }

    fn restart_how(&self) -> String {
        self.restart_how.clone()
    }

    fn retired(&self, table: &str, key: &str) -> bool {
        robocar_core::config::retired(table, key)
    }
}
