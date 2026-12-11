//! Splitting `robocar.toml` into the parts each crate parses. The code is in
//! `robocar_config::split` (so the website's Settings page checks a file with exactly the
//! code the app reads it with); the app uses `choose_text`, re-exported here, and the tests
//! stay with the app.

pub use robocar_config::split::choose_text;
#[cfg(test)]
use robocar_config::split::{core_config, split, to_text, wrapped, ALL_TABLES};
#[cfg(test)]
use toml::Table;

#[cfg(test)]
mod tests {
    use super::*;

    const FILE: &str = r#"
[vesc]
speed_to_erpm_gain = 4614.0
[safety]
blind_speed = 0.0
[navigator.extra]
x = 1
[detector]
conf = 0.35
[audio]
volume = 0.6
[camera]
width = 640
[nodes.old]
a = 1
"#;

    #[test]
    fn each_part_gets_its_tables() {
        let s = split(FILE);
        assert_eq!(s.detector["conf"].as_float(), Some(0.35));
        assert_eq!(s.camera["width"].as_integer(), Some(640));
        assert_eq!(s.errors, vec!["robocar.toml: unknown table [nodes] (ignored)"]);
    }

    #[test]
    fn syntax_error_means_defaults() {
        let s = split("[vesc\nx = ");
        assert_eq!(s.errors.len(), 1);
        assert!(s.errors[0].starts_with("robocar.toml: "), "{}", s.errors[0]);
        assert!(s.detector.is_empty() && s.camera.is_empty());
        let s = split("camera = 3");
        assert_eq!(s.errors, vec!["robocar.toml: `camera` must be a table ([camera])"]);
    }

    #[test]
    fn tables_as_documents() {
        let s = split(FILE);
        let t: Table = to_text(&s.camera).parse().unwrap();
        assert_eq!(t["width"].as_integer(), Some(640));
        let t: Table = wrapped("camera", &s.camera).parse().unwrap();
        assert_eq!(t["camera"]["width"].as_integer(), Some(640));
    }

    /// The file packed into the APK has only known tables, and its [camera] table parses.
    #[test]
    fn shipped_file_splits_cleanly() {
        let s = split(include_str!("../../../../config/robocar.toml"));
        assert!(s.errors.is_empty(), "{:?}", s.errors);
        let cam: crate::media::camera::CameraConfig = toml::Value::Table(s.camera).try_into().unwrap();
        assert_eq!(cam, crate::media::camera::CameraConfig::default());
        assert!(!s.detector.is_empty());
        // The shipped [simulator] is off, every key the default.
        let (sim, errors) = robocar_sim::SimConfig::from_table(&s.simulator);
        assert!(errors.is_empty(), "{errors:?}");
        assert_eq!(sim, robocar_sim::SimConfig::default());
        assert!(!sim.enabled);
    }

    #[test]
    fn the_simulator_table() {
        let s = split("[simulator]\nenabled = true\ngps_noise = -2\n[camera]\nfps = 10\n");
        assert!(s.errors.is_empty(), "{:?}", s.errors);
        let (sim, errors) = robocar_sim::SimConfig::from_table(&s.simulator);
        assert!(sim.enabled && sim.gps_noise == 3.0);
        assert_eq!(errors.len(), 1, "{errors:?}");
        assert!(errors[0].contains("[simulator] gps_noise"), "{errors:?}");
        let s = split("simulator = true\n");
        assert_eq!(s.errors, vec!["robocar.toml: `simulator` must be a table ([simulator])"]);
        assert!(s.simulator.is_empty());
    }


    use std::path::Path;

    #[test]
    fn the_users_file_or_the_apks() {
        let path = Path::new("/sdcard/Android/data/edu.ucsd.robocar/files/robocar.toml");
        let mut errors = Vec::new();
        assert_eq!(choose_text(Ok("[vesc]".into()), path, Some("apk".into()), &mut errors), "[vesc]");
        assert!(errors.is_empty());
        // Missing (shared storage not mounted), unreadable (permissions), not UTF-8.
        for e in [
            std::io::Error::from(std::io::ErrorKind::NotFound),
            std::io::Error::from(std::io::ErrorKind::PermissionDenied),
            std::io::Error::new(std::io::ErrorKind::InvalidData, "stream did not contain valid UTF-8"),
        ] {
            let mut errors = Vec::new();
            assert_eq!(choose_text(Err(e), path, Some("apk".into()), &mut errors), "apk");
            assert_eq!(errors.len(), 1, "{errors:?}");
            assert!(errors[0].contains("robocar.toml") && errors[0].contains("using the APK's"), "{errors:?}");
        }
        // Neither: all defaults, and the screen says so.
        let mut errors = Vec::new();
        assert_eq!(choose_text(Err(std::io::ErrorKind::NotFound.into()), path, None, &mut errors), "");
        assert_eq!(errors.len(), 2);
        // Reading a real file that is not UTF-8 gives the error that is reported.
        let dir = std::env::temp_dir().join(format!("robocar-config-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let f = dir.join("robocar.toml");
        std::fs::write(&f, b"[vesc]\nspeed_to_erpm_gain = 4614.0 # \xe9t\xe9 in Latin-1\n").unwrap();
        let mut errors = Vec::new();
        assert_eq!(choose_text(std::fs::read_to_string(&f), &f, Some("apk".into()), &mut errors), "apk");
        assert_eq!(errors.len(), 1);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn an_error_in_one_table_keeps_the_others() {
        let text = "[vesc]\nspeed_to_erpm_gain = 1234.5\n[teleop]\nmax_sped = 3.0\n[safety]\n[navigator]\n";
        let mut errors = Vec::new();
        let cfg = core_config(text, &mut errors);
        // Regression: Config::from_toml failed as a whole, the calibrated gain went back to
        // the default.
        assert_eq!(cfg.vesc.speed_to_erpm_gain, 1234.5);
        assert_eq!(errors.len(), 1, "{errors:?}");
        assert!(errors[0].contains("[teleop]") && errors[0].contains("max_sped"), "{errors:?}");
        let d = robocar_core::Config::default();
        assert_eq!(cfg.teleop.max_speed, d.teleop.max_speed);
        // A table that is not a table, a wrong type.
        let mut errors = Vec::new();
        let cfg = core_config("teleop = 3\n[vesc]\nspeed_to_erpm_gain = \"fast\"\n[safety]\nblind_speed = 0.25\n", &mut errors);
        assert_eq!(errors.len(), 2, "{errors:?}");
        assert_eq!(cfg.vesc.speed_to_erpm_gain, d.vesc.speed_to_erpm_gain);
        assert_eq!(cfg.safety.blind_speed, 0.25);
        // NaN is refused (it slips through every limit), and only its table is lost.
        let mut errors = Vec::new();
        let cfg = core_config("[vesc]\nspeed_to_erpm_gain = 1234.5\n[safety]\nblind_speed = nan\n", &mut errors);
        assert_eq!(errors.len(), 1, "{errors:?}");
        assert!(errors[0].contains("[safety]") && errors[0].contains("blind_speed"), "{errors:?}");
        assert_eq!(cfg.vesc.speed_to_erpm_gain, 1234.5);
        assert_eq!(cfg.safety.blind_speed, d.safety.blind_speed);
        // A syntax error: everything on its defaults, nothing reported twice (split says it).
        let mut errors = Vec::new();
        let cfg = core_config("[vesc\nspeed_to_erpm_gain = 1", &mut errors);
        assert!(errors.is_empty());
        assert_eq!(cfg.vesc.speed_to_erpm_gain, d.vesc.speed_to_erpm_gain);
        // The same values as Config::from_toml when there is no error.
        let shipped = include_str!("../../../../config/robocar.toml");
        let mut errors = Vec::new();
        let ours = core_config(shipped, &mut errors);
        let theirs = robocar_core::Config::from_toml(shipped).unwrap();
        assert!(errors.is_empty());
        assert_eq!(format!("{:?}", (ours.vesc, ours.teleop, ours.safety, ours.navigator)), format!("{:?}", (theirs.vesc, theirs.teleop, theirs.safety, theirs.navigator)));
    }

    #[test]
    fn errors_in_the_apps_own_tables() {
        // A typo in [camera] leaves [detector] alone, and the other way round.
        let s = split("[camera]\nwidht = 640\n[detector]\nconf = 0.4\n");
        assert!(s.errors.is_empty());
        assert!(toml::Value::Table(s.camera.clone()).try_into::<crate::media::camera::CameraConfig>().is_err());
        assert_eq!(s.detector["conf"].as_float(), Some(0.4));
        let s = split("detector = [1, 2]\n[camera]\nfps = 10\n");
        assert_eq!(s.errors, vec!["robocar.toml: `detector` must be a table ([detector])"]);
        let cam: crate::media::camera::CameraConfig = toml::Value::Table(s.camera).try_into().unwrap();
        assert_eq!(cam.fps, 10);
    }

    #[test]
    fn files_as_editors_save_them() {
        // Empty, a byte-order mark (Windows Notepad), CRLF line ends, comments only.
        for text in ["", "\u{feff}[camera]\r\nfps = 12\r\n", "# nothing\n", "[camera]\r\nfps = 12\r\n"] {
            let s = split(text);
            assert!(s.errors.is_empty(), "{text:?}: {:?}", s.errors);
            let mut errors = Vec::new();
            core_config(text, &mut errors);
            assert!(errors.is_empty());
        }
        assert_eq!(split("\u{feff}[camera]\r\nfps = 12\r\n").camera["fps"].as_integer(), Some(12));
        // Binary junk is a syntax error, not a panic.
        let s = split("\0\u{1}\u{fffd}[[[");
        assert_eq!(s.errors.len(), 1);
        // Every known table at once, and an empty table of each.
        let all: String = ALL_TABLES.iter().map(|t| format!("[{t}]\n")).collect();
        assert!(split(&all).errors.is_empty());
    }
}
