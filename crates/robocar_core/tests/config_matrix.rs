//! Every key of the car's tables in `config/robocar.toml` (`[vesc]`, `[teleop]`, `[safety]`,
//! `[navigator]`) against `Config::from_toml`: the shipped file is the defaults and names
//! every key, each key refuses a value of the wrong type and each table an unknown key
//! (naming it), missing tables are the defaults, and what happens to numbers that are NaN,
//! negative, zero or huge.
//!
//! (What the governor does with such numbers is `safety::tests::no_nonsense_setting_removes_a_limit`.)

use robocar_core::config::Config;

const SHIPPED: &str = include_str!("../../../config/robocar.toml");
const TABLES: [&str; 4] = ["vesc", "teleop", "safety", "navigator"];

fn shipped() -> toml::Table {
    SHIPPED.parse().unwrap()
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

/// One table's part of a `Config`, pretty-printed.
fn table_debug(c: &Config, table: &str) -> String {
    match table {
        "vesc" => format!("{:#?}", c.vesc),
        "teleop" => format!("{:#?}", c.teleop),
        "safety" => format!("{:#?}", c.safety),
        _ => format!("{:#?}", c.navigator),
    }
}

/// `[table]` with one key set to `value` (TOML text).
fn one(table: &str, key: &str, value: &str) -> String {
    format!("[{table}]\n{key} = {value}\n")
}

/// Every (table, key, shipped value) of the car's tables.
fn shipped_keys() -> Vec<(&'static str, String, toml::Value)> {
    let doc = shipped();
    TABLES.iter().flat_map(|t| doc[*t].as_table().unwrap().iter().map(move |(k, v)| (*t, k.clone(), v.clone()))).collect()
}

/// The README: "`config/robocar.toml` is the shipped one, with every key documented; the
/// defaults in the code are the same values". (One deliberate difference is allowed for
/// nothing: `fix_timeout` is 3.0 in both.)
#[test]
fn the_shipped_tables_are_the_defaults_and_name_every_key() {
    let parsed = Config::from_toml(SHIPPED).expect("config/robocar.toml");
    let default = Config::default();
    let doc = shipped();
    for t in TABLES {
        assert_eq!(table_debug(&parsed, t), table_debug(&default, t), "[{t}] in config/robocar.toml differs from the defaults in the code");
        let mut fields = debug_fields(&table_debug(&default, t));
        fields.sort();
        let mut keys: Vec<String> = doc[t].as_table().unwrap().keys().cloned().collect();
        keys.sort();
        assert_eq!(keys, fields, "[{t}]: keys in the file vs fields in the code");
    }
    // Every key is optional: missing tables, empty tables, an empty file.
    for text in ["", "[vesc]\n[teleop]\n[safety]\n[navigator]\n", "# only a comment\n", "[detector]\nconf = 0.1\n[audio]\n[camera]\n"] {
        let c = Config::from_toml(text).unwrap_or_else(|e| panic!("{text:?}: {e}"));
        for t in TABLES {
            assert_eq!(table_debug(&c, t), table_debug(&default, t), "{text:?}");
        }
    }
}

/// The shipped file, written back out and read again, is the same configuration (an editor
/// that reformats the file loses nothing).
#[test]
fn the_shipped_file_round_trips() {
    let doc = shipped();
    let again = toml::to_string(&doc).unwrap();
    let (a, b) = (Config::from_toml(SHIPPED).unwrap(), Config::from_toml(&again).unwrap());
    for t in TABLES {
        assert_eq!(table_debug(&a, t), table_debug(&b, t));
    }
    // Each table alone, with every key, also parses on its own.
    for t in TABLES {
        let mut only = toml::Table::new();
        only.insert(t.to_string(), doc[t].clone());
        Config::from_toml(&toml::to_string(&only).unwrap()).unwrap_or_else(|e| panic!("[{t}] alone: {e}"));
    }
}

#[test]
fn every_key_refuses_a_value_of_the_wrong_type() {
    for (t, key, value) in shipped_keys() {
        let wrong: &[&str] = match value {
            toml::Value::Float(_) => &["\"1.0\"", "true", "[1.0]", "{ x = 1.0 }", "1979-05-27"],
            toml::Value::Integer(_) => &["\"3\"", "3.5", "true", "-1", "4294967296"],
            toml::Value::Boolean(_) => &["\"true\"", "1", "0", "\"yes\""],
            toml::Value::String(_) => &["1", "true", "[\"a\"]"],
            ref other => panic!("[{t}] {key}: unexpected {other:?}"),
        };
        for w in wrong {
            let e = Config::from_toml(&one(t, &key, w)).expect_err(&format!("[{t}] {key} = {w}"));
            assert!(e.contains(&format!("[{t}]")), "[{t}] {key} = {w}: {e}");
        }
    }
}

/// The error says which key has the wrong type: "invalid type: string, expected f64" on
/// the phone's screen does not say which of the 90 keys to fix.
#[test]
fn a_wrong_type_names_the_key() {
    for (t, key, value) in shipped_keys() {
        let w = if value.is_str() { "1" } else { "\"x\"" };
        let e = Config::from_toml(&one(t, &key, w)).unwrap_err();
        assert!(e.contains(key.as_str()), "[{t}] {key} = {w}: {e}");
    }
}

#[test]
fn integers_are_taken_for_decimal_keys() {
    // `max_speed = 3` is what people write.
    for (t, key, value) in shipped_keys() {
        if let toml::Value::Float(f) = value {
            if f.fract() == 0.0 && f.abs() < 1e15 {
                Config::from_toml(&one(t, &key, &format!("{}", f as i64))).unwrap_or_else(|e| panic!("[{t}] {key} = {}: {e}", f as i64));
            }
        }
    }
}

#[test]
fn unknown_keys_and_misshapen_tables_are_named() {
    for t in TABLES {
        for key in ["typo_key", "Max_Speed", "max-speed", "routes_dir", "\"with space\""] {
            let e = Config::from_toml(&one(t, key, "1")).expect_err(&format!("[{t}] {key}"));
            assert!(e.contains(&format!("[{t}]")) && e.contains(key.trim_matches('"')), "[{t}] {key}: {e}");
        }
        let e = Config::from_toml(&format!("[{t}.sub]\nx = 1\n")).expect_err(t);
        assert!(e.contains("sub"), "[{t}.sub]: {e}");
        for not_a_table in ["3", "\"x\"", "[1, 2]", "true"] {
            let e = Config::from_toml(&format!("{t} = {not_a_table}\n")).expect_err(t);
            assert!(e.contains("not a table"), "{t} = {not_a_table}: {e}");
        }
        assert!(Config::from_toml(&format!("[[{t}]]\nx = 1\n")).is_err(), "[[{t}]]");
    }
    // Broken TOML.
    for broken in ["[vesc", "[vesc]\nmax_erpm = ", "[vesc]\nmax_erpm = 1\nmax_erpm = 2", "[vesc]\n[vesc]", "= 3", "[safety]\ndecel = 1.0.0"] {
        assert!(Config::from_toml(broken).is_err(), "{broken:?}");
    }
    // Tables of other parts are not looked at, whatever is in them.
    let c = Config::from_toml("[detector]\nnonsense = \"x\"\n[audio]\nvolume = \"loud\"\n[camera]\n[elsewhere]\nx = 1\n").unwrap();
    assert_eq!(c.teleop.max_speed, 1.0);
}

/// How each number takes negative, zero, huge and infinite values (NaN is refused, see
/// `nan_is_reported`). The parser checks types, not ranges: these all parse, and the parts
/// using them must cope (the governor's own test covers `[safety]`). Pinned here so that a
/// change is a decision.
#[test]
fn numbers_parse_whatever_their_size() {
    for (t, key, value) in shipped_keys() {
        let vals: &[&str] = match value {
            toml::Value::Float(_) => &["0.0", "-0.0", "-1.0", "1e300", "-1e300", "5e-324", "inf", "-inf"],
            toml::Value::Integer(_) => &["0", "4294967295"],
            _ => continue,
        };
        for v in vals {
            // The one range the parser checks: the website's dead-man timeout (a decision:
            // a lost phone must not drive on for long, nor Wi-Fi hiccups stop the car).
            if (t, key.as_str()) == ("teleop", "web_timeout") {
                let e = Config::from_toml(&one(t, &key, v)).unwrap_err();
                assert!(e.contains("web_timeout") && e.contains("0.2 to 1"), "{e}");
                continue;
            }
            Config::from_toml(&one(t, &key, v)).unwrap_or_else(|e| panic!("[{t}] {key} = {v}: {e}"));
        }
    }
    for ok in ["0.2", "0.4", "1.0"] {
        assert!(Config::from_toml(&one("teleop", "web_timeout", ok)).is_ok(), "{ok}");
    }
    // A table with an error runs on its defaults, as any.
    let (c, errors) = Config::from_toml_tables("[teleop]\nmax_speed = 0.5\nweb_timeout = 5.0\n");
    assert_eq!((errors.len(), c.teleop.max_speed, c.teleop.web_timeout), (1, 1.0, 0.4));
    let c = Config::from_toml("[safety]\nmax_speed = 1e300\ndecel = -1.0\n[navigator]\ncruise_speed = 0.0\n").unwrap();
    assert_eq!((c.safety.max_speed, c.safety.decel, c.navigator.cruise_speed), (1e300, -1.0, 0.0));
}

/// No key of the car's tables has NaN as a meaning, and NaN slips through comparisons
/// (`x.min(NaN)` is `x`): `nan` should be reported like a value of the wrong type.
#[test]
fn nan_is_reported() {
    for (t, key, value) in shipped_keys() {
        if value.is_float() {
            assert!(Config::from_toml(&one(t, &key, "nan")).is_err(), "[{t}] {key} = nan was accepted");
        }
    }
}

/// The README and the shipped file say "A table with an error runs on its defaults": one
/// mistake in `[teleop]` should not also throw away the `[safety]` settings measured for
/// this car. (Before `Config::from_toml_tables`, `Config::from_toml` gave one error for the
/// whole file and the app ran all four tables on their defaults.)
#[test]
fn an_error_in_one_table_keeps_the_others() {
    let text = "[safety]\ndecel = 1.5\nmax_speed = 1.0\n[teleop]\nmax_sped = 2.0\n";
    // The error is reported...
    let e = Config::from_toml(text).unwrap_err();
    assert!(e.contains("[teleop]") && e.contains("max_sped"));
    // ...but the [safety] settings must survive it: `from_toml_tables` gives the tables
    // that are right with the errors of the others (`from_toml` is one Result for the file).
    let (c, errors) = Config::from_toml_tables(text);
    assert_eq!(errors.len(), 1, "{errors:?}");
    assert!(errors[0].contains("[teleop]") && errors[0].contains("max_sped"), "{errors:?}");
    assert_eq!((c.safety.decel, c.safety.max_speed), (1.5, 1.0), "the measured [safety] values were dropped");
}

/// Keys that must agree across tables (README: "keep them the same") do in the shipped file.
#[test]
fn the_car_outline_agrees_across_tables() {
    let c = Config::from_toml(SHIPPED).unwrap();
    assert_eq!(c.safety.half_width, c.navigator.half_width);
    assert_eq!(c.safety.front_x, c.navigator.front_x);
    assert_eq!(c.safety.rear_x, c.navigator.rear_x);
    assert_eq!(c.safety.wheelbase, c.navigator.wheelbase);
    assert_eq!(c.vesc.wheelbase, c.safety.wheelbase);
    assert_eq!(c.safety.max_steering, c.navigator.max_steering);
    let detector: toml::Table = shipped()["detector"].as_table().unwrap().clone();
    assert_eq!(detector["half_width"].as_float(), Some(c.safety.half_width));
    // [safety] max_steering is the servo's full lock to the right, as its comment works out.
    let right = (c.vesc.servo_max - c.vesc.steering_angle_to_servo_offset) / -c.vesc.steering_angle_to_servo_gain;
    assert!((right.abs() - c.safety.max_steering).abs() < 0.01, "{right}");
    // The documented minimum speed: 900 erpm / speed_to_erpm_gain.
    assert!((900.0 / c.vesc.speed_to_erpm_gain - c.safety.min_speed).abs() < 0.01);
}
