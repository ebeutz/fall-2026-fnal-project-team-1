//! Splitting `robocar.toml` into the parts each crate parses (moved here from the app,
//! `robocar_android::app::config`, which re-exports it, so the website checks a file with
//! the code the app reads it with).
//!
//! On the Pi every node read its own `[nodes.<name>.params]`. On the phone one file has a
//! table per part: `[vesc] [teleop] [safety] [navigator]` (robocar_core), `[detector]`
//! (robocar_vision), `[audio]` (robocar_audio), `[camera]` (the app's camera),
//! `[simulator]` (robocar_sim). robocar_core and robocar_audio pick their tables from the
//! whole text themselves; the detector, camera and simulator tables are taken out here.
//! Errors are collected for the screen; the part with the error then runs on its defaults.

use toml::Table;

/// Every table the app knows.
pub const ALL_TABLES: [&str; 9] = ["vesc", "teleop", "safety", "navigator", "lidar", "detector", "audio", "camera", "simulator"];

#[derive(Debug, Default)]
pub struct Split {
    pub detector: Table,
    pub camera: Table,
    pub simulator: Table,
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
    for (name, slot) in [("detector", &mut s.detector), ("camera", &mut s.camera), ("simulator", &mut s.simulator)] {
        match doc.get(name) {
            None => {}
            Some(toml::Value::Table(t)) => *slot = t.clone(),
            Some(_) => s.errors.push(format!("robocar.toml: `{name}` must be a table ([{name}])")),
        }
    }
    s
}

/// The text of robocar.toml: the user's copy (`user`, read from `path`) or, when it
/// cannot be read, the APK's (`asset`). Either way out is said in `errors`, so the screen
/// shows that the user's edits are not in force (an unreadable file, e.g. not UTF-8 after
/// an editor saved it in another encoding, used to fall back to the APK's silently).
pub fn choose_text(user: std::io::Result<String>, path: &std::path::Path, asset: Option<String>, errors: &mut Vec<String>) -> String {
    match user {
        Ok(t) => t,
        Err(e) => {
            log::warn!("{}: {e}; using the APK's robocar.toml", path.display());
            errors.push(format!("{}: {e}; using the APK's robocar.toml", path.display()));
            asset.unwrap_or_else(|| {
                errors.push("robocar.toml is not in the APK either: every part runs on its defaults".into());
                String::new()
            })
        }
    }
}

/// robocar_core's tables, each parsed on its own (`Config::from_toml_tables`): an error in
/// one (a typo in `[teleop]`) puts that table on its defaults and keeps the others.
/// (`Config::from_toml` gives up on the whole file at the first error, which put a
/// calibrated `[vesc]` back on the uncalibrated defaults because of a mistake in another
/// table.) A syntax error in the file leaves every table on its defaults and is not listed
/// here: `split` reports it.
pub fn core_config(text: &str, errors: &mut Vec<String>) -> robocar_core::Config {
    if text.parse::<Table>().is_err() {
        return robocar_core::Config::default();
    }
    let (cfg, table_errors) = robocar_core::Config::from_toml_tables(text);
    errors.extend(table_errors);
    cfg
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

