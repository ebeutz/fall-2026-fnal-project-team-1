//! The `[detector]` table of the robocar.toml packed into the APK must parse, be the
//! defaults, name every key, and every mistake in it must be an error (the app shows it on
//! the screen and runs the detector on its defaults).

use robocar_vision::{Accelerator, DetectorConfig};

const SHIPPED: &str = include_str!("../../../config/robocar.toml");

fn shipped_table() -> toml::Table {
    let doc: toml::Table = SHIPPED.parse().unwrap();
    doc["detector"].as_table().unwrap().clone()
}

fn read(table: toml::Table) -> Result<DetectorConfig, toml::de::Error> {
    toml::Value::Table(table).try_into()
}

/// The field names of a struct, from its pretty `Debug` output (one field a line, four
/// spaces in).
fn debug_fields(pretty: &str) -> Vec<String> {
    pretty
        .lines()
        .filter_map(|l| l.strip_prefix("    "))
        .filter(|l| !l.starts_with(' '))
        .filter_map(|l| l.split_once(':'))
        .map(|(k, _)| k.to_string())
        .filter(|k| k.chars().all(|c| c.is_ascii_alphanumeric() || c == '_'))
        .collect()
}

#[test]
fn shipped_detector_table_parses_to_the_defaults() {
    let cfg = read(shipped_table()).expect("[detector]");
    assert_eq!(cfg.accelerator, Accelerator::Auto);
    assert_eq!(cfg, DetectorConfig::default());
}

/// The README: "every key documented there". A field missing from the file would still
/// parse to the defaults above, unseen.
#[test]
fn shipped_detector_table_names_every_key() {
    let mut fields = debug_fields(&format!("{:#?}", DetectorConfig::default()));
    fields.sort();
    let mut keys: Vec<String> = shipped_table().keys().cloned().collect();
    keys.sort();
    assert_eq!(keys, fields, "config/robocar.toml [detector] and DetectorConfig differ");
    // Every key is optional.
    assert_eq!(read(toml::Table::new()).unwrap(), DetectorConfig::default());
}

/// A typo or a key of another table is an error naming it, not silently the default; so
/// is a value of the wrong type.
#[test]
fn unknown_keys_and_wrong_types_are_errors() {
    for key in ["confidence", "conff", "Conf", "camera_heigth", "volume", "model"] {
        let mut t = shipped_table();
        t.insert(key.to_string(), toml::Value::Float(0.5));
        let e = read(t).expect_err(key).to_string();
        assert!(e.contains(key), "{key}: {e}");
    }
    for (key, value) in [("conf", "\"high\""), ("classes", "\"person\""), ("accelerator", "\"tpu\""), ("threads", "-1"), ("threads", "2.5"), ("cone_detector", "1"), ("camera_height", "\"20 cm\"")] {
        let mut t = shipped_table();
        let v: toml::Table = format!("x = {value}").parse().unwrap();
        t.insert(key.to_string(), v["x"].clone());
        assert!(read(t).is_err(), "{key} = {value}");
    }
    for (name, want) in [("auto", Accelerator::Auto), ("npu", Accelerator::Npu), ("gpu", Accelerator::Gpu), ("cpu", Accelerator::Cpu)] {
        let mut t = shipped_table();
        t.insert("accelerator".into(), toml::Value::String(name.into()));
        assert_eq!(read(t).unwrap().accelerator, want);
    }
}
