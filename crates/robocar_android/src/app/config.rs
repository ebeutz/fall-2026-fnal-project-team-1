//! Splitting `robocar.toml` into the parts each crate parses.
//!
//! On the Pi every node read its own `[nodes.<name>.params]`. On the phone one file has a
//! table per part: `[vesc] [teleop] [safety] [navigator]` (robocar_core), `[detector]`
//! (robocar_vision), `[audio]` (robocar_audio), `[camera]` (the app's camera).
//! robocar_core and robocar_audio pick their tables from the whole text themselves; the
//! detector and camera tables are taken out here. Errors are collected for the screen; the
//! part with the error then runs on its defaults.

use toml::Table;

/// Every table the app knows.
pub const ALL_TABLES: [&str; 7] = ["vesc", "teleop", "safety", "navigator", "detector", "audio", "camera"];

#[derive(Debug, Default)]
pub struct Split {
    pub detector: Table,
    pub camera: Table,
    /// Problems found while splitting (a syntax error, an unknown table).
    pub errors: Vec<String>,
}

/// Split the file. A syntax error leaves every part empty (all defaults).
pub fn split(text: &str) -> Split {
    let doc: Table = match text.parse() {
        Ok(t) => t,
        Err(e) => return Split { errors: vec![format!("robocar.toml: {e}")], ..Split::default() },
    };
    let mut s = Split::default();
    for key in doc.keys() {
        if !ALL_TABLES.contains(&key.as_str()) {
            s.errors.push(format!("robocar.toml: unknown table [{key}] (ignored)"));
        }
    }
    for (name, slot) in [("detector", &mut s.detector), ("camera", &mut s.camera)] {
        match doc.get(name) {
            None => {}
            Some(toml::Value::Table(t)) => *slot = t.clone(),
            Some(_) => s.errors.push(format!("robocar.toml: `{name}` must be a table ([{name}])")),
        }
    }
    s
}

/// A table as a TOML document of its own, with the table's keys at the top level.
pub fn to_text(t: &Table) -> String {
    toml::to_string(t).unwrap_or_default()
}

/// A table as `name`'s document: `[name]` and its keys.
pub fn wrapped(name: &str, t: &Table) -> String {
    let mut doc = Table::new();
    doc.insert(name.to_string(), toml::Value::Table(t.clone()));
    toml::to_string(&doc).unwrap_or_default()
}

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
    }

}
