//! `robocar.toml` as the app reads it, in one place for the app and the website's Settings
//! page: [`load`] is what the app does with the file at its start (each part's own loader,
//! an error putting that table on its defaults), [`check`] is every complaint the same
//! loaders have about a text (for refusing to save it), [`defaults`] are the code's
//! defaults, [`live`] says which keys can change while the app runs, and [`Live`] puts a
//! new file in force (see `apply`).

pub mod apply;
pub mod camera;
pub mod split;

pub use apply::Live;
pub use camera::CameraConfig;

use robocar_audio::AudioConfig;
use robocar_core::config::Config;
use robocar_sim::SimConfig;
use robocar_vision::DetectorConfig;
use serde::Serialize;

/// The file packed into the APK, with every key documented.
pub const SHIPPED: &str = include_str!("../../../config/robocar.toml");

/// Every part's settings, and what was wrong (the parts concerned run on their defaults).
#[derive(Clone, Debug)]
pub struct Loaded {
    pub core: Config,
    pub audio: AudioConfig,
    pub detector: DetectorConfig,
    pub camera: CameraConfig,
    pub sim: SimConfig,
    pub errors: Vec<String>,
}

/// Read every table of `text` as the app does at its start.
pub fn load(text: &str) -> Loaded {
    let mut errors = Vec::new();
    let s = split::split(text);
    errors.extend(s.errors.iter().cloned());
    let core = split::core_config(text, &mut errors);
    let audio = AudioConfig::from_toml(text).unwrap_or_else(|e| {
        errors.push(e);
        AudioConfig::default()
    });
    // Values it cannot use (a camera view out of range): their defaults, and said.
    let (audio, audio_errors) = audio.checked();
    errors.extend(audio_errors);
    let detector: DetectorConfig = toml::Value::Table(s.detector.clone()).try_into().unwrap_or_else(|e| {
        errors.push(format!("robocar.toml [detector]: {e}"));
        DetectorConfig::default()
    });
    // Values it cannot use (nan, a camera not above the ground): as above.
    let (detector, detector_errors) = detector.checked();
    errors.extend(detector_errors);
    let camera: CameraConfig = toml::Value::Table(s.camera.clone()).try_into().unwrap_or_else(|e| {
        errors.push(format!("robocar.toml [camera]: {e}"));
        CameraConfig::default()
    });
    let (sim, sim_errors) = SimConfig::from_table(&s.simulator);
    errors.extend(sim_errors);
    Loaded { core, audio, detector, camera, sim, errors }
}

fn table_of<T: Serialize>(v: &T) -> toml::Table {
    match toml::Value::try_from(v) {
        Ok(toml::Value::Table(t)) => t,
        _ => toml::Table::new(),
    }
}

/// The keys whose values `checked` changes (each as "[table] key = value makes no sense:
/// the car would use ..."): the car's own tables replace values that would take a limit
/// away and only say so in the log; the website refuses them.
fn replaced<T: Serialize>(table: &str, read: &T, checked: &T) -> Vec<String> {
    let (a, b) = (table_of(read), table_of(checked));
    a.iter()
        .filter(|(k, v)| b.get(*k).is_some_and(|w| w != *v && !(matches!((v, w), (toml::Value::Float(x), toml::Value::Float(y)) if x.is_nan() && y.is_nan()))))
        .map(|(k, v)| format!("robocar.toml [{table}] {k} = {v} makes no sense: the car would use {}", b[k]))
        .collect()
}

/// Every complaint the app's loaders have about `text`: those `load` reports (the screen
/// shows them), and the values the car's tables would quietly replace (`checked`). Empty:
/// the app uses the file as it is.
pub fn check(text: &str) -> Vec<String> {
    let loaded = load(text);
    let mut errors = loaded.errors;
    if errors.is_empty() {
        let c = &loaded.core;
        errors.extend(replaced("vesc", &c.vesc, &c.vesc.checked()));
        errors.extend(replaced("safety", &c.safety, &c.safety.checked()));
    }
    errors
}

/// The code's defaults, table by table.
pub fn defaults() -> toml::Table {
    let mut t = table_of(&Config::default());
    t.insert("detector".into(), toml::Value::Table(table_of(&DetectorConfig::default())));
    t.insert("audio".into(), toml::Value::Table(table_of(&AudioConfig::default())));
    t.insert("camera".into(), toml::Value::Table(table_of(&CameraConfig::default())));
    t.insert("simulator".into(), toml::Value::Table(table_of(&SimConfig::default())));
    t
}

/// Whether a change of `[table] key` takes effect while the app runs ([`Live::apply`]):
/// the car's tables, `[lidar]` with them (the car is rebuilt with them, see
/// `Car::reconfigure`; the app's lidar thread looks again within 2 s after "off"), the detector's
/// thresholds and geometry, the sound's switches and voice, the headlight (`[camera]`
/// `torch`, `torch_on_lux`, `torch_off_lux`: the camera takes them through its open
/// session). The rest at the app's next start: the model (`accelerator`, `threads`,
/// `class_names`) and where the camera sits (`camera_x`, `camera_yaw_deg`, `hfov_deg`: the
/// phone's sensors and the simulator take them at the start), the camera stream (the rest
/// of `[camera]`), the website itself (`listen`, its camera view) and the simulator
/// (`[simulator]`). A key not named here (a new one) needs a restart until it is.
pub fn live(table: &str, key: &str) -> bool {
    match table {
        "vesc" | "teleop" | "safety" | "navigator" | "lidar" => true,
        "detector" => !matches!(key, "accelerator" | "threads" | "class_names" | "camera_x" | "camera_yaw_deg" | "hfov_deg"),
        "audio" => matches!(key, "volume" | "auto_music" | "announcements" | "announce_detections" | "voice" | "speech_rate"),
        "camera" => matches!(key, "torch" | "torch_on_lux" | "torch_off_lux"),
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_shipped_file_is_clean_and_its_values_are_the_defaults() {
        assert_eq!(check(SHIPPED), Vec::<String>::new());
        let shipped: toml::Table = SHIPPED.parse().unwrap();
        let d = defaults();
        for (t, keys) in &shipped {
            for (k, v) in keys.as_table().unwrap() {
                let dv = d[t].get(k).unwrap_or_else(|| panic!("[{t}] {k} has no default"));
                let same = match (v, dv) {
                    (toml::Value::Float(a), toml::Value::Float(b)) => a == b || *a as f32 == *b as f32,
                    (toml::Value::Integer(a), toml::Value::Float(b)) => *a as f64 == *b,
                    (a, b) => a == b,
                };
                assert!(same, "[{t}] {k}: shipped {v}, default {dv}");
            }
        }
        // An optional key without a default is absent, not null.
        assert!(!d["simulator"].as_table().unwrap().contains_key("start_lat"));
    }

    #[test]
    fn complaints_name_the_key() {
        for (text, table, key) in [
            ("[teleop]\nmax_speed = nan\n", "[teleop]", "max_speed"),
            ("[teleop]\nmax_speed = \"fast\"\n", "[teleop]", "max_speed"),
            ("[teleop]\nmax_sped = 1.0\n", "[teleop]", "max_sped"),
            ("[vesc]\ncmd_timeout = 5.0\n", "[vesc]", "cmd_timeout"),
            ("[safety]\nperson_radius = -1.0\n", "[safety]", "person_radius"),
            ("[detector]\ncamera_height = -0.2\n", "[detector]", "camera_height"),
            ("[simulator]\ngps_noise = 500.0\n", "[simulator]", "gps_noise"),
            ("[audio]\nvolume = 2.0\n", "[audio]", "volume"),
            ("[camera]\nfps = \"x\"\n", "[camera]", "fps"),
        ] {
            let e = check(text);
            assert!(e.iter().any(|e| e.contains(table) && e.contains(key)), "{text}: {e:?}");
        }
        assert_eq!(check("[nodes]\na = 1\n").len(), 1);
        assert!(check("[vesc\n").iter().all(|e| e.starts_with("robocar.toml")) && !check("[vesc\n").is_empty());
    }

    #[test]
    fn what_applies_live() {
        assert!(live("teleop", "max_speed") && live("vesc", "anything_new") && live("audio", "volume") && live("detector", "conf"));
        // The lidar's whole table: its pose, its mask, "auto" / "on" / "off".
        assert!(live("lidar", "enabled") && live("lidar", "yaw_deg") && live("lidar", "mask") && live("lidar", "lost_speed"));
        // The camera's height and tilt correction apply to the next frame (the detector's
        // `reconfigure`), keeping the tilt learnt standing still.
        assert!(live("detector", "camera_height") && live("detector", "tilt_offset_deg") && live("detector", "camera_pitch_deg"));
        assert!(!live("audio", "listen") && !live("detector", "accelerator") && !live("camera", "fps") && !live("simulator", "enabled") && !live("audio", "a_new_key"));
        // The headlight: live; the rest of the camera's table waits for a restart.
        assert!(live("camera", "torch") && live("camera", "torch_on_lux") && live("camera", "torch_off_lux"));
        assert!(!live("camera", "width") && !live("camera", "height") && !live("camera", "a_new_key"));
    }
}
