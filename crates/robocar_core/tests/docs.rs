//! The documentation against the code: README.md, OBJECTIVES.md, HARDWARE.md and the
//! comments of `config/robocar.toml` say things the code can check, and these tests make
//! them fail when the two drift apart.
//!
//! - every link and `#anchor` resolves;
//! - every table of `config/robocar.toml` names every field of the struct that reads it
//!   (all eight tables, from the structs' source: `robocar_core` cannot depend on the
//!   crates that own `[detector]`, `[audio]`, `[camera]` and `[simulator]`), and nothing else;
//! - every "`key` (value)" in the README is that key's shipped value;
//! - every "`key` under `[table]`" names a key of that table;
//! - the speeds the README and the shipped file give for turning (the governor's limit for
//!   what the camera sees of a turn) are what the governor does;
//! - the crate table, the workspace's default members, the build script's options and
//!   environment variables, and the commands of the Development section name things that
//!   exist.
//!
//! (That the shipped values are the code's defaults is `config_matrix.rs` here and
//! `tests/shipped_config.rs` or the config module's tests in each crate.)

use robocar_core::config::{Config, NavConfig, SafetyConfig};
use robocar_core::msgs::Cmd;
use robocar_core::safety::{visible_along_arc, CameraView, Governor};
use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

const README: &str = include_str!("../../../README.md");
const OBJECTIVES: &str = include_str!("../../../OBJECTIVES.md");
const HARDWARE: &str = include_str!("../../../HARDWARE.md");
const SHIPPED: &str = include_str!("../../../config/robocar.toml");
const BUILD_APK: &str = include_str!("../../../scripts/build-apk.sh");
const WORKSPACE: &str = include_str!("../../../Cargo.toml");

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// The text outside ``` fences (headings and links in code blocks are not headings and
/// links).
fn prose(md: &str) -> String {
    let mut out = String::new();
    let mut fenced = false;
    for line in md.lines() {
        if line.trim_start().starts_with("```") {
            fenced = !fenced;
            continue;
        }
        if !fenced {
            out.push_str(line);
            out.push('\n');
        }
    }
    out
}

/// The text with every run of white space (line breaks, a list item's indent) one space.
fn words(text: &str) -> String {
    text.split_whitespace().collect::<Vec<_>>().join(" ")
}

/// GitHub's anchor for a heading: lower case, letters, digits, `-` and `_` kept, spaces
/// made `-`, everything else dropped; a repeated heading gets `-1`, `-2`, ...
fn anchors(md: &str) -> BTreeSet<String> {
    let mut seen: BTreeMap<String, usize> = BTreeMap::new();
    let mut out = BTreeSet::new();
    for line in prose(md).lines() {
        let Some(text) = line.strip_prefix('#').map(|l| l.trim_start_matches('#')) else { continue };
        if !text.starts_with(' ') {
            continue;
        }
        let text = text.trim().replace('`', "");
        let slug: String = text
            .to_lowercase()
            .chars()
            .filter_map(|c| match c {
                ' ' => Some('-'),
                c if c.is_alphanumeric() || c == '-' || c == '_' => Some(c),
                _ => None,
            })
            .collect();
        let n = seen.entry(slug.clone()).or_insert(0);
        out.insert(if *n == 0 { slug.clone() } else { format!("{slug}-{n}") });
        *n += 1;
    }
    out
}

/// The targets of `[text](target)` links outside code.
fn links(md: &str) -> Vec<String> {
    let text = prose(md);
    let mut out = Vec::new();
    let mut rest = text.as_str();
    while let Some(i) = rest.find("](") {
        rest = &rest[i + 2..];
        if let Some(end) = rest.find(')') {
            out.push(rest[..end].to_string());
        }
    }
    out
}

#[test]
fn every_link_and_anchor_resolves() {
    let docs = [("README.md", README), ("OBJECTIVES.md", OBJECTIVES), ("HARDWARE.md", HARDWARE)];
    let by_name: BTreeMap<&str, BTreeSet<String>> = docs.iter().map(|(n, t)| (*n, anchors(t))).collect();
    // The anchors the docs are known to use exist (the slug rule itself is right).
    for a in ["known-limits", "first-drive-what-only-the-car-can-settle", "simulator-trying-the-app-without-the-car", "safety-governor", "steering-by-the-gyroscope", "how-this-was-tested", "at-night", "ci"] {
        assert!(by_name["README.md"].contains(a), "README has no heading for #{a}");
    }
    let mut checked = 0;
    for (name, text) in docs {
        for target in links(text) {
            if target.starts_with("http://") || target.starts_with("https://") || target.starts_with("mailto:") {
                continue;
            }
            let (file, anchor) = target.split_once('#').unwrap_or((target.as_str(), ""));
            let doc = if file.is_empty() { name } else { file };
            if !file.is_empty() {
                assert!(root().join(file).exists(), "{name}: link to {target}: {file} does not exist");
            }
            if !anchor.is_empty() {
                let known = by_name.get(doc).unwrap_or_else(|| panic!("{name}: link to {target}: an anchor in a file not checked here"));
                assert!(known.contains(anchor), "{name}: link to {target}: no such heading in {doc}");
            }
            checked += 1;
        }
    }
    assert!(checked >= 15, "only {checked} links found");
}

/// The `pub` fields of `struct name` in Rust source (one field a line).
fn struct_fields(src: &str, name: &str) -> BTreeSet<String> {
    let start = src.find(&format!("pub struct {name} {{")).unwrap_or_else(|| panic!("no struct {name}"));
    let body = &src[start..];
    let body = &body[..body.find("\n}").unwrap()];
    body.lines()
        .filter_map(|l| l.trim().strip_prefix("pub "))
        .filter_map(|l| l.split_once(':'))
        .map(|(k, _)| k.trim().to_string())
        .filter(|k| k.chars().all(|c| c.is_ascii_alphanumeric() || c == '_'))
        .collect()
}

/// The keys of `[table]` in the shipped file, with those only shown in a comment
/// (`# start_lat = 32.88`: an optional key without a default).
fn shipped_keys(table: &str) -> BTreeSet<String> {
    let start = SHIPPED.find(&format!("\n[{table}]\n")).unwrap_or_else(|| panic!("no [{table}]")) + 1;
    let body = &SHIPPED[start + table.len() + 2..];
    let body = &body[..body.find("\n[").unwrap_or(body.len())];
    body.lines()
        .map(|l| l.trim_start_matches('#').trim())
        .filter_map(|l| l.split_once(" = "))
        .map(|(k, _)| k.trim().to_string())
        .filter(|k| !k.is_empty() && k.chars().all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_'))
        .collect()
}

/// Every table of the app, the struct that reads it and where that struct is.
const TABLES: [(&str, &str, &str); 9] = [
    ("vesc", "VescConfig", include_str!("../src/config.rs")),
    ("teleop", "TeleopConfig", include_str!("../src/config.rs")),
    ("safety", "SafetyConfig", include_str!("../src/config.rs")),
    ("navigator", "NavConfig", include_str!("../src/config.rs")),
    ("lidar", "LidarConfig", include_str!("../src/lidar.rs")),
    ("detector", "DetectorConfig", include_str!("../../robocar_vision/src/lib.rs")),
    ("audio", "AudioConfig", include_str!("../../robocar_audio/src/config.rs")),
    ("camera", "CameraConfig", include_str!("../../robocar_config/src/camera.rs")),
    ("simulator", "SimConfig", include_str!("../../robocar_sim/src/config.rs")),
];

/// The README: "`config/robocar.toml` is the shipped one, with every key documented".
/// Every field of every table is in the file (an optional one without a default as a
/// comment), and the file has no key the code does not read (an unknown key is an error
/// on the phone's screen). The tables are the ones the app splits the file into.
#[test]
fn the_shipped_file_names_every_field_of_every_table() {
    let doc: toml::Table = SHIPPED.parse().unwrap();
    let tables: BTreeSet<&str> = doc.keys().map(String::as_str).collect();
    assert_eq!(tables, TABLES.iter().map(|t| t.0).collect(), "the tables of config/robocar.toml");
    let app = include_str!("../../robocar_config/src/split.rs");
    for (table, _, _) in TABLES {
        assert!(app.contains(&format!("\"{table}\"")), "the app does not know [{table}]");
    }
    for (table, name, src) in TABLES {
        let fields = struct_fields(src, name);
        let keys = shipped_keys(table);
        assert_eq!(keys, fields, "[{table}] in config/robocar.toml vs the fields of {name}");
        // The keys that are set (not only in a comment) parse as the table's.
        for k in doc[table].as_table().unwrap().keys() {
            assert!(fields.contains(k), "[{table}] {k}");
        }
    }
    // The README's list of tables is the file's.
    let config_section = &README[README.find("## Configuration").unwrap()..];
    let config_section = &config_section[..config_section.find("\n## ").unwrap()];
    for (table, _, _) in TABLES {
        assert!(config_section.contains(&format!("`[{table}]`")), "README, Configuration: [{table}] is not listed");
    }
}

/// An unknown key in the car's tables is reported and names the key (the README: "an
/// unknown key or a value of the wrong type is shown on the screen, and that table runs on
/// its defaults"), and the other tables keep their values.
#[test]
fn an_unknown_key_is_reported_not_ignored() {
    for table in ["vesc", "teleop", "safety", "navigator"] {
        // Another table, set right, keeps its value.
        let other = if table == "safety" { "[teleop]\nturbo_speed = 1.7\n" } else { "[safety]\ndecel = 1.7\n" };
        let text = format!("[{table}]\nmax_sppeed = 1.0\n{other}");
        let (cfg, errors) = Config::from_toml_tables(&text);
        assert_eq!(errors.len(), 1, "[{table}]: {errors:?}");
        assert!(errors[0].contains(&format!("[{table}]")) && errors[0].contains("max_sppeed"), "[{table}]: {errors:?}");
        assert!(cfg.teleop.turbo_speed == 1.7 || cfg.safety.decel == 1.7, "[{table}]: the other table lost its value");
        assert!(Config::from_toml(&text).is_err(), "[{table}]");
    }
}

/// Numbers in `text` after "`key` (" or "`key` " (`max_speed` (1.0 m/s), `person_radius`
/// 0.3 m): (key, number).
fn quoted_values(text: &str) -> Vec<(String, f64)> {
    let flat = words(text);
    let mut out = Vec::new();
    let parts: Vec<&str> = flat.split('`').collect();
    // Odd parts are inside backticks.
    for i in (1..parts.len().saturating_sub(1)).step_by(2) {
        let key = parts[i];
        if key.is_empty() || !key.chars().all(|c| c.is_ascii_lowercase() || c == '_') {
            continue;
        }
        let after = parts[i + 1];
        let after = after.strip_prefix(" (").or_else(|| after.strip_prefix(' ')).unwrap_or("");
        let num: String = after.chars().take_while(|c| c.is_ascii_digit() || *c == '.' || *c == '-').collect();
        let num = num.trim_end_matches('.');
        if let Ok(v) = num.parse::<f64>() {
            out.push((key.to_string(), v));
        }
    }
    out
}

/// Every "`key` (value)" in the README is the shipped value of that key (in one of the
/// tables that have it: `max_speed` is 1.0 under `[teleop]` and 3.0 under `[safety]`).
/// Names in backticks that are not keys of robocar.toml (`s_pid_min_erpm`, a VESC setting)
/// are left alone.
#[test]
fn every_value_the_readme_gives_for_a_key_is_the_shipped_one() {
    let doc: toml::Table = SHIPPED.parse().unwrap();
    let mut values: BTreeMap<String, Vec<f64>> = BTreeMap::new();
    for (_, t) in doc.iter() {
        for (k, v) in t.as_table().unwrap() {
            let x = match v {
                toml::Value::Float(f) => *f,
                toml::Value::Integer(i) => *i as f64,
                _ => continue,
            };
            values.entry(k.clone()).or_default().push(x);
        }
    }
    let mut checked = 0;
    for (doc_name, text) in [("README.md", README), ("HARDWARE.md", HARDWARE), ("OBJECTIVES.md", OBJECTIVES)] {
        for (key, v) in quoted_values(&prose(text)) {
            let Some(shipped) = values.get(&key) else { continue };
            assert!(shipped.iter().any(|s| (s - v).abs() < 1e-9), "{doc_name}: `{key}` ({v}): the shipped value is {shipped:?}");
            checked += 1;
        }
    }
    assert!(checked >= 30, "only {checked} values found");
    // The parsing itself.
    assert_eq!(quoted_values("up to `max_speed` (1.0 m/s), `person_radius` 0.3 m, `x`: 4"), vec![("max_speed".into(), 1.0), ("person_radius".into(), 0.3)]);
}

/// "`key` under `[table]`" (and "`key = value` under `[table]`") names a key of that table.
#[test]
fn every_key_the_readme_puts_under_a_table_is_there() {
    let doc: toml::Table = SHIPPED.parse().unwrap();
    let flat = words(&prose(README));
    let mut checked = 0;
    let mut rest = flat.as_str();
    while let Some(i) = rest.find(" under `[") {
        let before = &rest[..i];
        let table = &rest[i + 9..];
        let table = &table[..table.find(']').unwrap()];
        rest = &rest[i + 9..];
        // The nearest `...` before it, skipping a parenthesis: `key` (0.2) under ...
        let before = before.trim_end();
        let before = if before.ends_with(')') { before[..before.rfind('(').unwrap()].trim_end() } else { before };
        let before = before.trim_end_matches(',');
        let Some(code) = before.strip_suffix('`') else { continue };
        let code = &code[code.rfind('`').unwrap() + 1..];
        let key = code.split(" = ").next().unwrap();
        let section = doc.get(table).and_then(|t| t.as_table()).unwrap_or_else(|| panic!("README: no table [{table}]"));
        assert!(section.contains_key(key) || shipped_keys(table).contains(key), "README: `{code}` under `[{table}]`: [{table}] has no {key}");
        if let Some((_, value)) = code.split_once(" = ") {
            let v: toml::Table = format!("x = {value}").parse().unwrap();
            assert_eq!(v["x"].type_str(), section[key].type_str(), "README: `{code}`");
        }
        checked += 1;
    }
    assert!(checked >= 8, "only {checked} found");
}

/// What the governor allows at `deg` of steering, the controller asking for 3 m/s: frames
/// from a camera that runs, each 0.2 s old (as `safety::turning_blind`).
fn turn(deg: f64) -> (f64, f64) {
    let mut g = Governor::new(SafetyConfig::default());
    g.set_camera(CameraView::default());
    for i in 0..=20 {
        let t = i as f64 * 0.05;
        g.on_frame(Vec::new(), None, true, t - 0.2, t);
    }
    g.on_teleop(Cmd { speed: 3.0, steer: deg.to_radians() }, 1.0);
    let o = g.tick(1.0);
    (o.cmd.unwrap().speed, o.visible.unwrap())
}

/// The numbers right after each `prefix` in `text`.
fn after(text: &str, prefix: &str) -> Vec<f64> {
    text.match_indices(prefix)
        .map(|(i, _)| {
            let s: String = text[i + prefix.len()..].chars().take_while(|c| c.is_ascii_digit() || *c == '.').collect();
            s.trim_end_matches('.').parse().unwrap_or(f64::NAN)
        })
        .collect()
}

/// The numbers right before each `suffix` in `text`.
fn before(text: &str, suffix: &str) -> Vec<f64> {
    text.match_indices(suffix)
        .map(|(i, _)| {
            let head = &text[..i];
            let start = head.char_indices().rev().find(|(_, c)| !(c.is_ascii_digit() || *c == '.')).map_or(0, |(j, c)| j + c.len_utf8());
            head[start..].parse().unwrap_or(f64::NAN)
        })
        .collect()
}

/// The README (Safety governor, Detours, Known limits) and the shipped file's comments give
/// the numbers for turning: they are what the governor and the navigator do with the
/// shipped settings, to the precision the text gives (speeds within 0.1 m/s, as the frame's
/// age on a phone is not exactly the 0.2 s used here; angles within about half a degree;
/// circles and distances rounded to 0.1 m). Each phrase is there (`count`) and each number
/// it gives is right.
#[test]
fn the_turning_numbers_in_the_docs_are_the_governors() {
    let (v5, _) = turn(5.0);
    let (v10, _) = turn(10.0);
    let tenths = || (0..=300).map(|i| i as f64 * 0.1);
    // Where the camera sees none of the circle (only the ground just below the lens), and
    // where the car stands.
    let none_seen = tenths().find(|&d| turn(d).1 < robocar_core::safety::CAMERA_NEAR).unwrap();
    let stands = tenths().find(|&d| turn(d).0 == 0.0).unwrap();
    // The navigator's limit: the widest angle that leaves `avoid_min_free` of its circle in
    // view (as `Navigator::turn_limits`), the circle that is, and how much earlier a detour
    // starts (the difference to the lock's circle).
    let n = NavConfig::default();
    let mut limit = 0.0;
    let mut a: f64 = 0.0025;
    while visible_along_arc(a.tan() / n.wheelbase, &CameraView::default(), n.front_x, 10.0) >= n.avoid_min_free {
        limit = a;
        a += 0.0025;
    }
    let circle = n.wheelbase / limit.tan();
    let lock_circle = n.wheelbase / n.max_steering.tan();
    let (v_limit, _) = turn(limit.to_degrees());
    let limit = limit.to_degrees();
    println!("{v5:.2} m/s at 5°, {v10:.2} m/s at 10°; none seen from {none_seen:.1}°, stands from {stands:.1}°; navigator {limit:.2}° ({circle:.2} m circle, {v_limit:.2} m/s), lock {lock_circle:.2} m, a detour earlier by {:.2} m", circle - lock_circle);

    let check = |doc: &str, found: Vec<f64>, count: usize, want: f64, within: f64, what: &str| {
        assert_eq!(found.len(), count, "{doc}: \"{what}\" should be there {count} times");
        for x in found {
            assert!((x - want).abs() <= within, "{doc}: {x} for {what}: the code gives {want:.2}");
        }
    };
    let r = words(&prose(README));
    let r = r.as_str();
    check("README", before(r, " m/s at 5°"), 2, v5, 0.1, "m/s at 5°");
    check("README", before(r, " m/s at 10°"), 2, v10, 0.1, "m/s at 10°");
    check("README", before(r, "° of steering, none of it"), 1, none_seen, 0.6, "none of it seen from");
    check("README", before(r, "° of steering none of the car's own path"), 1, none_seen, 0.6, "none of it seen from");
    check("README", after(r, "stopped from about "), 1, stands, 0.6, "stopped from");
    check("README", after(r, "stands the car from about "), 1, stands, 0.6, "stands from");
    check("README", after(r, "of its circle in view (about "), 1, limit, 0.06, "the navigator's limit");
    check("README", before(r, " m circle): it"), 1, circle, 0.05, "the navigator's circle");
    check("README", after(r, "Routes take corners on a "), 1, circle, 0.05, "the navigator's circle");
    check("README", before(r, " m the servo allows"), 1, lock_circle, 0.05, "the lock's circle");
    check("README", after(r, "starts a detour "), 1, circle - lock_circle, 0.05, "a detour earlier");
    check("README", after(r, "`avoid_distance` (2 m; "), 1, circle - lock_circle, 0.05, "a detour earlier");

    let t = words(&SHIPPED.replace("\n#", "\n"));
    let t = t.as_str();
    check("config/robocar.toml", before(t, " m/s at 5 degrees"), 1, v5, 0.1, "m/s at 5 degrees");
    check("config/robocar.toml", before(t, " m/s at 10,"), 1, v10, 0.1, "m/s at 10");
    check("config/robocar.toml", after(t, "stopped from about "), 1, stands, 0.6, "stopped from");
    check("config/robocar.toml", before(t, " degrees of steering none of it"), 1, none_seen, 0.6, "none of it seen from");
    check("config/robocar.toml", after(t, "1.0 allows about "), 1, limit, 0.06, "the navigator's limit");
    check("config/robocar.toml", before(t, " m circle, at about"), 1, circle, 0.05, "the navigator's circle");
    check("config/robocar.toml", after(t, " m circle, at about "), 1, v_limit, 0.05, "the speed on the navigator's circle");
    check("config/robocar.toml", after(t, "avoid_distance (m; about "), 1, circle - lock_circle, 0.05, "a detour earlier");
    // The parsing itself.
    assert_eq!(after("from about 13.5°, and from about 2", "from about "), vec![13.5, 2.0]);
    assert_eq!(before("1.8 m/s at 5° and 0.7 m/s at 5°", " m/s at 5°"), vec![1.8, 0.7]);
}

/// The README's crate table lists every crate of the workspace, and each path it names
/// exists; the Development section's default members are Cargo.toml's.
#[test]
fn the_crate_table_and_the_default_members() {
    let section = &README[README.find("## What's here").unwrap()..];
    let section = &section[..section.find("\n## ").unwrap()];
    let paths: Vec<&str> = section.lines().filter_map(|l| l.strip_prefix("| `")).map(|l| &l[..l.find('`').unwrap()]).collect();
    for p in &paths {
        assert!(root().join(p).exists(), "README, What's here: {p} does not exist");
    }
    let members: Vec<String> = {
        let ws: toml::Table = WORKSPACE.parse().unwrap();
        let list = |k: &str| ws["workspace"][k].as_array().unwrap().iter().map(|v| v.as_str().unwrap().to_string()).collect::<Vec<_>>();
        let (all, default) = (list("members"), list("default-members"));
        for m in &all {
            assert!(paths.contains(&m.as_str()), "README, What's here: {m} is not listed");
        }
        // Development: "runs the workspace's default members (...: `robocar_hw`, ...)".
        let dev = &README[README.find("Android-only parts:").unwrap()..];
        let dev = &dev[..dev.find(") on any").unwrap()];
        for m in &all {
            let name = m.rsplit('/').next().unwrap();
            assert_eq!(dev.contains(&format!("`{m}`")) || dev.contains(&format!("`{name}`")), default.contains(m), "README, Development: {m}");
        }
        default
    };
    assert!(!members.is_empty());
}

/// The build script's options and environment variables in the README are the script's.
#[test]
fn the_build_options_and_variables_are_the_scripts() {
    let section = &README[README.find("## Building the APK").unwrap()..];
    let section = &section[..section.find("### CI").unwrap()];
    let mut n = 0;
    for line in section.lines().filter(|l| l.starts_with("| `")) {
        for code in line.split('`').skip(1).step_by(2) {
            let word = code.split_whitespace().next().unwrap();
            if word.starts_with("--") || word.starts_with("ROBOCAR_") {
                assert!(BUILD_APK.contains(word), "README: {word} is not in scripts/build-apk.sh");
                n += 1;
            }
        }
    }
    assert!(n >= 12, "{n}");
    for env in ["ANDROID_NDK_HOME", "ANDROID_NDK_ROOT", "ANDROID_NDK_LATEST_HOME", "ANDROID_PLATFORM_JAR"] {
        assert!(section.contains(env) && BUILD_APK.contains(env), "{env}");
    }
    let min_sdk = BUILD_APK.split("MIN_SDK=${ROBOCAR_MIN_SDK:-").nth(1).unwrap();
    let min_sdk = &min_sdk[..min_sdk.find('}').unwrap()];
    assert!(section.contains(&format!("default {min_sdk}, Android 9")), "README: ROBOCAR_MIN_SDK's default is {min_sdk}");
    assert!(HARDWARE.contains(&format!("(API {min_sdk})")), "HARDWARE.md: the minimum API level is {min_sdk}");
    let manifest = std::fs::read_to_string(root().join("crates/robocar_android/AndroidManifest.xml")).unwrap();
    let target = manifest.split("targetSdkVersion=\"").nth(1).unwrap();
    let target = &target[..target.find('"').unwrap()];
    assert!(HARDWARE.contains(&format!("targets API {target}")), "HARDWARE.md: the app targets API {target}");
}

/// The test commands of the README name tests, examples and packages that exist.
#[test]
fn the_readme_commands_name_what_exists() {
    let ws = root();
    let has = |path: &str, what: &str| {
        let text = std::fs::read_to_string(ws.join(path)).unwrap_or_default();
        assert!(text.contains(what), "{path} has no {what}");
    };
    assert!(README.contains("cargo test -p robocar_core --test drive"));
    assert!(ws.join("crates/robocar_core/tests/drive/main.rs").exists());
    assert!(README.contains("cargo test --release -p robocar_tflite real_model"));
    let tflite_tests = std::fs::read_dir(ws.join("crates/robocar_tflite/src")).unwrap().map(|e| std::fs::read_to_string(e.unwrap().path()).unwrap_or_default()).collect::<String>();
    assert!(tflite_tests.contains("fn real_model"), "robocar_tflite has no test real_model*");
    assert!(README.contains("cargo test --release -p robocar_vision the_engines_find"));
    let vision_tests = std::fs::read_dir(ws.join("crates/robocar_vision/src")).unwrap().map(|e| std::fs::read_to_string(e.unwrap().path()).unwrap_or_default()).collect::<String>();
    assert!(vision_tests.contains("fn the_engines_find"), "robocar_vision has no test the_engines_find*");
    assert!(README.contains("--example detect_pictures"));
    has("crates/robocar_vision/examples/detect_pictures.rs", "--pitch");
    for var in ["ROBOCAR_TFLITE_LIB", "ROBOCAR_TEST_ONNX", "ROBOCAR_TEST_PHOTO", "ROBOCAR_TEST_SIZE"] {
        assert!(README.contains(var));
        assert!(tflite_tests.contains(var) || vision_tests.contains(var), "{var} is read by no test");
    }
    has("scripts/build-tflite.sh", "linux-x86_64");
    has("scripts/build-tflite.sh", "android-arm64");
    has("tools/apkpack/src/main.rs", "keygen");
}

/// "What the camera cannot see": "with the lens 0.20 m high, an object 4 m ahead is about
/// 3° below the horizon, so 1° of tilt error puts it at about 3 m or about 6 m". (It said
/// 2°: atan(0.2 / 4) is 2.9°.)
#[test]
fn the_tilt_error_example_is_right() {
    let r = words(&prose(README));
    let h = after(&r, "with the lens ")[0];
    let d = after(&r, " m high, an object ")[0];
    let below = after(&r, " m ahead is about ")[0];
    let near = after(&r, "of tilt error puts it at about ")[0];
    let far = after(&r, " m or about ")[0];
    let angle = (h / d).atan().to_degrees();
    assert!((angle - below).abs() < 0.5, "README: {below}° below the horizon; atan({h} / {d}) is {angle:.2}°");
    let at = |deg: f64| h / deg.to_radians().tan();
    assert!((at(angle + 1.0) - near).abs() < 0.5, "README: about {near} m; it is {:.2} m", at(angle + 1.0));
    assert!((at(angle - 1.0) - far).abs() < 0.5, "README: about {far} m; it is {:.2} m", at(angle - 1.0));
}

/// The First drive steps are numbered 1, 2, 3, ... across its stages (the second stage
/// started again at 8, so there were two steps 8 and every later reference was off by
/// one), and "(step N)" points at the step it means.
#[test]
fn the_first_drive_steps_are_numbered_in_order() {
    let section = &README[README.find("## First drive").unwrap()..];
    let section = &section[..section[3..].find("\n## ").unwrap() + 3];
    let steps: Vec<(usize, &str)> = section
        .lines()
        .filter_map(|l| {
            let (n, rest) = l.split_once(". **")?;
            Some((n.parse().ok()?, rest))
        })
        .collect();
    assert!(steps.len() >= 20, "{}", steps.len());
    for (i, (n, title)) in steps.iter().enumerate() {
        assert_eq!(*n, i + 1, "First drive: step \"{title}\" is numbered {n}");
    }
    let flat = words(section);
    // "... that is right until it is calibrated on the car (step N)": the compass step.
    let n = after(&flat, "calibrated on the car (step ")[0] as usize;
    assert!(steps[n - 1].1.contains("compass"), "step {n} is \"{}\"", steps[n - 1].1);
}

/// The names the README gives the buttons, the screen's texts and what the car says are
/// the ones the website, the screen and the car use (the README called the website's
/// EMERGENCY STOP button "E-STOP" and its release button "Release"; *Start* was *Start
/// route*). Each phrase is in the README and in the code that shows or says it.
#[test]
fn the_readme_quotes_the_apps_own_words() {
    let website = [include_str!("../../robocar_audio/src/web.rs"), include_str!("../../robocar_audio/src/web/page.rs"), include_str!("../../robocar_audio/src/index.html")].concat();
    let screen = [
        include_str!("../../robocar_android/src/app/screen.rs"),
        include_str!("../../robocar_android/src/app/render.rs"),
        include_str!("../../robocar_android/src/jni/gnss.rs"),
        include_str!("../../robocar_android/src/app/workers.rs"),
        include_str!("../../robocar_android/src/media/camera.rs"),
    ]
    .concat();
    let car = [
        include_str!("../src/car.rs"),
        include_str!("../src/control.rs"),
        include_str!("../src/headlight.rs"),
        include_str!("../src/safety.rs"),
        include_str!("../src/navigator.rs"),
        include_str!("../../robocar_autonomy/src/codes.rs"),
        include_str!("../../robocar_autonomy/src/watch.rs"),
        include_str!("../../robocar_autonomy/src/compass.rs"),
        include_str!("../../robocar_autonomy/src/grade.rs"),
        include_str!("../../robocar_autonomy/src/steering.rs"),
        include_str!("../../robocar_vision/src/lib.rs"),
    ]
    .concat();
    let voice = include_str!("../../robocar_autonomy/src/audio_policy.rs");
    let readme = words(README);
    let mut checked = 0;
    for (code, phrases) in [
        (&website, &["EMERGENCY STOP", "Release emergency stop", "Start route", ">Pause<", ">Resume<", ">Stop<", "Drive the route back to its start", "Drive straight there", "Recalibrate camera", "Calibrate compass", "Reset steering trim", "Headlight", "/api/headlight", "Turn the simulator on", "Person ahead", "Cone ahead", "Parked car ahead", "SIMULATION"][..]),
        (&screen, &["EMERGENCY STOP", "STOPPED - tap to RELEASE", "SIMULATOR ON (no car)", "SIMULATION", "The app was in the background: emergency stop engaged", "Permission missing", "Website: ", "VESC: simulated", "USB open, no answer from the VESC yet", "GPS: off"][..]),
        (&car, &["turning blind: straighten the wheels", "camera: not running (no driving)", "SIMULATION: no car", "waiting: the camera is not looking for people", "blocked: no way around near the route, waiting", "waiting for GPS to settle", "compass: not calibrated, turn a full circle", "compass: waiting for a GPS fix", "compass: disturbed (", "slope: not known (no barometer)", "steering trim ", "the gyroscope turns against the steering", "Start = headlight", "Headlight on.", "Headlight off.", "Headlight automatic.", "this phone has no flashlight", "the camera is not open, so it is out", "Android put it out (the phone may be too hot)", "controller connected", "slowing for an obstacle", "stopped: obstacle", "stopped: person in path", "no camera frames", "ready: ", "; trying again in ", "Turning blind: straighten the wheels"][..]),
        (&voice.to_string(), &["Starting the route ", "Person ahead. Stopping.", "Thank you. The path is clear. Resuming.", "Obstacle ahead. Going around it.", "Stop sign ahead.", "Waiting for the camera.", "We have arrived at the destination.", "Emergency stop."][..]),
    ] {
        for p in phrases {
            let bare = p.trim_matches(|c| c == '<' || c == '>');
            assert!(readme.contains(bare), "README does not say \"{bare}\"");
            let in_code = code.contains(p) || (p.starts_with('>') && code.contains(&format!("{bare}</button>")));
            assert!(in_code, "the app does not say \"{p}\"");
            checked += 1;
        }
    }
    assert!(checked > 40);
}

/// Every key of the shipped file is documented: each run of keys has a comment above it
/// (the README: "every key is documented there"): no key stands after a blank line or a
/// table's header without a comment. (A guard against drift; whether a comment covers every
/// key of its run is read, not tested.)
#[test]
fn every_key_of_the_shipped_file_has_a_comment() {
    let mut table = String::new();
    let mut previous = "";
    for line in SHIPPED.lines() {
        let l = line.trim();
        if l.starts_with('[') {
            table = l.to_string();
        } else if !l.is_empty() && !l.starts_with('#') && l.contains(" = ") && !table.is_empty() {
            let prev = previous.trim();
            let after_key = !prev.starts_with('#') && prev.contains(" = ") || prev.ends_with(',');
            assert!(prev.starts_with('#') || after_key, "config/robocar.toml {table} {l}: no comment says what it is");
        }
        previous = line;
    }
}

/// The `[simulator]` comment says what the simulated car does: `max_accel` is its strongest
/// acceleration only; it brakes at the model's `brake_max` (it said "acceleration and
/// braking").
#[test]
fn the_simulator_comment_says_what_the_simulated_car_does() {
    let car = robocar_sim::models::CarModel::default();
    let section = words(&SHIPPED[SHIPPED.find("\n[simulator]").unwrap()..].replace("\n#", "\n"));
    assert!(section.contains(&format!("it brakes at up to {} m/s²", car.brake_max)), "{section}");
    assert!(!section.contains("acceleration and braking"));
    let sim = robocar_sim::SimConfig::default();
    assert_eq!((sim.max_accel, sim.speed_lag, sim.wheelbase), (car.accel_max, car.speed_tau, car.wheelbase));
}

/// `[safety] people` and `cones`: the shipped file's comment above each lists exactly its
/// choices in quotes (the Settings page makes a list of them from it), each of which the
/// car reads, and says the risk in capitals; the README says what each choice means for
/// safety, and quotes what the app shows and says when a protection is off.
#[test]
fn the_people_and_cones_choices_are_documented() {
    use robocar_core::config::{ConeMode, PeopleMode};
    // The comment lines right above `key = `.
    let comment_above = |key: &str| -> String {
        let lines: Vec<&str> = SHIPPED.lines().collect();
        let at = lines.iter().position(|l| l.starts_with(&format!("{key} = "))).unwrap_or_else(|| panic!("no {key} in the shipped file"));
        let mut i = at;
        while i > 0 && lines[i - 1].starts_with('#') {
            i -= 1;
        }
        lines[i..at].iter().map(|l| l.trim_start_matches('#').trim()).collect::<Vec<_>>().join(" ")
    };
    let quoted = |text: &str| -> Vec<String> {
        let mut out: Vec<String> = Vec::new();
        for (i, part) in text.split('"').enumerate() {
            if i % 2 == 1 && !out.iter().any(|o| o == part) {
                out.push(part.to_string());
            }
        }
        out
    };
    let readme = words(&prose(README));
    let section = &readme[readme.find("#### People and traffic cones").expect("README: People and traffic cones")..];
    let section = &section[..section[4..].find("### ").map_or(section.len(), |e| e + 4)];
    let people = [PeopleMode::Stop, PeopleMode::Around, PeopleMode::Obstacle, PeopleMode::Ignore];
    let cones = [ConeMode::Around, ConeMode::Obstacle, ConeMode::Ignore];
    let words_of = |key: &str| -> Vec<&'static str> {
        if key == "people" {
            people.iter().map(|m| m.name()).collect()
        } else {
            cones.iter().map(|m| m.name()).collect()
        }
    };
    for (key, shipped) in [("people", "stop"), ("cones", "around")] {
        let comment = comment_above(key);
        let choices = words_of(key);
        assert_eq!(quoted(&comment), choices, "config/robocar.toml: the comment above {key} quotes these and nothing else: {comment}");
        assert!(comment.contains("THE CAR WILL DRIVE INTO"), "config/robocar.toml {key}: the risk in capitals: {comment}");
        assert!(SHIPPED.contains(&format!("\n{key} = \"{shipped}\"\n")));
        for c in &choices {
            let cfg = Config::from_toml(&format!("[safety]\n{key} = \"{c}\"\n")).unwrap_or_else(|e| panic!("{key} = {c}: {e}"));
            let read = if key == "people" { cfg.safety.people.name() } else { cfg.safety.cones.name() };
            assert_eq!(read, *c);
            // Each choice is explained, with what it means for safety.
            let item = format!("- `\"{c}\"`");
            let at = section.find(&item).unwrap_or_else(|| panic!("README: no item {item} for {key}"));
            let rest = &section[at + item.len()..];
            let end = rest.find("- `\"").unwrap_or(rest.len()).min(rest.find("`cones`:").filter(|_| key == "people").unwrap_or(rest.len()));
            assert!(rest[..end].contains("**Safety"), "README: {key} = \"{c}\" says nothing of safety: {}", &rest[..end]);
        }
    }
    // What the app shows and says, as the README quotes it.
    let mut shown: Vec<String> = Vec::new();
    for &p in &people {
        for &c in &cones {
            let s = SafetyConfig { people: p, cones: c, ..SafetyConfig::default() };
            shown.extend(s.protections_off().into_iter().map(str::to_string));
            for &old_p in &people {
                for &old_c in &cones {
                    shown.extend(robocar_core::control::protection_alerts(Some((old_p, old_c)), p, c).into_iter().map(str::to_string));
                }
            }
        }
    }
    shown.extend([robocar_core::navigator::PERSON_WAIT_ALERT, robocar_core::navigator::PERSON_WAIT_MESSAGE, robocar_core::navigator::WAIT_BEHIND_MESSAGE].map(str::to_string));
    shown.sort();
    shown.dedup();
    for s in &shown {
        assert!(readme.contains(s.as_str()), "README does not quote \"{s}\"");
    }
    assert!(shown.len() >= 12, "{shown:?}");
}
