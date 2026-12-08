//! Changing values in the user's `robocar.toml` in place: only the values that changed are
//! rewritten, everything else (comments, blank lines, the order, how numbers are written)
//! stays as it was. A key only shown in a comment (`# start_lat = 32.8812`) is set where
//! that comment is, and an optional key cleared goes back to being a comment.

use toml_edit::{DocumentMut, Item, Key, Table, Value};

/// One change: `Some` sets `[table] key`, `None` removes it.
#[derive(Clone, Debug, PartialEq)]
pub struct Change {
    pub table: String,
    pub key: String,
    pub value: Option<toml::Value>,
}

/// The text without a byte-order mark (Windows Notepad writes one).
pub fn without_bom(text: &str) -> &str {
    text.strip_prefix('\u{feff}').unwrap_or(text)
}

/// The file's values, or its syntax error.
pub fn plain(text: &str) -> Result<toml::Table, String> {
    without_bom(text).parse::<toml::Table>().map_err(|e| format!("robocar.toml: {}", e.message()))
}

/// `[table] key` of `doc`, if set.
pub fn get<'a>(doc: &'a toml::Table, table: &str, key: &str) -> Option<&'a toml::Value> {
    doc.get(table)?.as_table()?.get(key)
}

/// Whether two values are the same setting. Numbers compare as numbers (`2` and `2.0`),
/// and floats equal at `f32` precision are equal (the code's `f32` defaults, 0.35 read
/// back as 0.3499999940395355).
pub fn same_value(a: &toml::Value, b: &toml::Value) -> bool {
    use toml::Value::*;
    let num = |v: &toml::Value| match v {
        Float(f) => Some(*f),
        Integer(i) => Some(*i as f64),
        _ => None,
    };
    match (a, b) {
        (Array(x), Array(y)) => x.len() == y.len() && x.iter().zip(y).all(|(a, b)| same_value(a, b)),
        (Table(x), Table(y)) => x.len() == y.len() && x.iter().all(|(k, v)| y.get(k).is_some_and(|w| same_value(v, w))),
        _ => match (num(a), num(b)) {
            (Some(x), Some(y)) => x == y || (x.is_nan() && y.is_nan()) || (x.is_finite() && y.is_finite() && x as f32 == y as f32 && (x as f32).is_finite()),
            _ => a == b,
        },
    }
}

/// A float as a person writes it: the shortest form, `f32` values without their binary
/// tail (0.35, not 0.3499999940395355), whole numbers with ".0".
pub fn float_text(f: f64) -> String {
    if !f.is_finite() {
        return if f.is_nan() { "nan".into() } else if f > 0.0 { "inf".into() } else { "-inf".into() };
    }
    let short = if f != 0.0 && !(1e-4..1e16).contains(&f.abs()) {
        format!("{f:e}")
    } else if (f as f32) as f64 == f {
        format!("{}", f as f32)
    } else {
        format!("{f}")
    };
    if short.contains(['.', 'e', 'E']) {
        short
    } else {
        format!("{short}.0")
    }
}

/// A value as TOML writes it (`"auto"`, `1.5`, `["a", "b"]`).
pub fn value_text(v: &toml::Value) -> String {
    match v {
        toml::Value::Float(f) => float_text(*f),
        toml::Value::Array(a) => format!("[{}]", a.iter().map(value_text).collect::<Vec<_>>().join(", ")),
        other => other.to_string(),
    }
}

fn edit_value(v: &toml::Value) -> Result<Value, String> {
    value_text(v).parse::<Value>().map_err(|e| format!("{}: {e}", value_text(v)))
}

/// The line `# key = ...` in `prefix`, as (byte range of the line).
fn commented_line(prefix: &str, key: &str) -> Option<std::ops::Range<usize>> {
    let mut start = 0;
    for line in prefix.split_inclusive('\n') {
        let t = line.trim().trim_start_matches('#').trim_start();
        if line.trim_start().starts_with('#') && t.strip_prefix(key).is_some_and(|r| r.trim_start().starts_with('=')) {
            return Some(start..start + line.len());
        }
        start += line.len();
    }
    None
}

fn prefix_of(t: &Table, key: &str) -> String {
    t.key(key).and_then(|k| k.leaf_decor().prefix()).and_then(|p| p.as_str()).unwrap_or("").to_string()
}

/// `t` with `key` (`value`, `prefix` above it) put before `before`, the order otherwise kept.
fn insert_before(t: &mut Table, before: &str, key: &str, value: Item, prefix: String) {
    let entries: Vec<(Key, Item)> = t.iter().map(|(k, v)| (t.key(k).expect("its own key").clone(), v.clone())).collect();
    t.clear();
    for (k, v) in entries {
        if k.get() == before {
            let mut new = Key::new(key);
            new.leaf_decor_mut().set_prefix(prefix.clone());
            t.insert_formatted(&new, value.clone());
        }
        t.insert_formatted(&k, v);
    }
}

fn set(t: &mut Table, key: &str, value: Value) {
    match t.get_mut(key) {
        Some(Item::Value(old)) => {
            let decor = old.decor().clone();
            *old = value;
            *old.decor_mut() = decor;
        }
        Some(other) => *other = Item::Value(value),
        None => {
            // Where the file shows it in a comment, in place of that comment line.
            let keys: Vec<String> = t.iter().map(|(k, _)| k.to_string()).collect();
            for k in keys {
                let prefix = prefix_of(t, &k);
                if let Some(range) = commented_line(&prefix, key) {
                    let (above, below) = (prefix[..range.start].to_string(), prefix[range.end..].to_string());
                    if let Some(mut km) = t.key_mut(&k) {
                        km.leaf_decor_mut().set_prefix(below);
                    }
                    let mut v = value;
                    v.decor_mut().set_prefix(" ");
                    insert_before(t, &k, key, Item::Value(v), above);
                    return;
                }
            }
            t.insert(key, Item::Value(value));
        }
    }
}

/// Remove `key`; its comment, and the key itself as a comment line (`# start_lat = 32.9`),
/// go to the key after it.
fn remove(t: &mut Table, key: &str) {
    let Some(item) = t.get(key) else { return };
    let line = format!("# {key} = {}\n", item.as_value().map(|v| v.to_string().trim().to_string()).unwrap_or_default());
    let prefix = prefix_of(t, key) + &line;
    let keys: Vec<String> = t.iter().map(|(k, _)| k.to_string()).collect();
    let next = keys.iter().skip_while(|k| *k != key).nth(1).cloned();
    t.remove(key);
    if let Some(next) = next {
        let rest = prefix_of(t, &next);
        if let Some(mut km) = t.key_mut(&next) {
            km.leaf_decor_mut().set_prefix(prefix + &rest);
        }
    }
}

/// `text` with `changes` made. Err when the file is not TOML, or a table is not one.
pub fn apply_changes(text: &str, changes: &[Change]) -> Result<String, String> {
    let mut doc: DocumentMut = without_bom(text).parse().map_err(|e: toml_edit::TomlError| format!("robocar.toml: {}", e.message()))?;
    for c in changes {
        if doc.get(&c.table).is_none() {
            if c.value.is_none() {
                continue;
            }
            doc.insert(&c.table, Item::Table(Table::new()));
        }
        let t = doc.get_mut(&c.table).and_then(Item::as_table_mut).ok_or_else(|| format!("robocar.toml: `{}` is not a table ([{}])", c.table, c.table))?;
        match &c.value {
            Some(v) => set(t, &c.key, edit_value(v)?),
            None => remove(t, &c.key),
        }
    }
    Ok(doc.to_string())
}

/// `text` without the keys `keys` (table, key), each with the comment above it, which
/// describes it (no comment line is left for it, as `remove` leaves one for an optional
/// key). Err when the file is not TOML.
pub fn drop_keys(text: &str, keys: &[(String, String)]) -> Result<String, String> {
    if keys.is_empty() {
        return Ok(text.to_string());
    }
    let mut doc: DocumentMut = without_bom(text).parse().map_err(|e: toml_edit::TomlError| format!("robocar.toml: {}", e.message()))?;
    for (table, key) in keys {
        if let Some(t) = doc.get_mut(table).and_then(Item::as_table_mut) {
            t.remove(key);
        }
    }
    Ok(doc.to_string())
}

/// `text` with `[table]` as the shipped file has it (its comments and values). Err when
/// the user's file is not TOML (restore the whole file then).
pub fn restore_table(text: &str, shipped: &str, table: &str) -> Result<String, String> {
    let mut doc: DocumentMut = without_bom(text).parse().map_err(|e: toml_edit::TomlError| format!("robocar.toml: {} (restore the whole file instead)", e.message()))?;
    let shipped: DocumentMut = shipped.parse().map_err(|e: toml_edit::TomlError| format!("the shipped robocar.toml: {}", e.message()))?;
    let mut new = shipped.get(table).and_then(Item::as_table).cloned().ok_or_else(|| format!("the shipped robocar.toml has no [{table}]"))?;
    match doc.get(table).and_then(Item::as_table) {
        Some(old) => {
            new.set_position(old.position());
            *doc.get_mut(table).expect("there") = Item::Table(new);
        }
        None => {
            new.set_position(None);
            doc.insert(table, Item::Table(new));
        }
    }
    Ok(doc.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    const FILE: &str = "# top\n\n[a]\n# Speed (m/s).\nx = 1.0  # trailing\ny = 2\n# Where, both or neither:\n# lat = 32.5\n# lon = -117.0\n# Next.\nz = \"auto\"\nlist = [\"a\",\n        \"b\"]\n\n[b]\non = true\n";

    fn ch(t: &str, k: &str, v: Option<toml::Value>) -> Change {
        Change { table: t.into(), key: k.into(), value: v }
    }

    #[test]
    fn only_the_changed_value_changes() {
        assert_eq!(apply_changes(FILE, &[]).unwrap(), FILE);
        let out = apply_changes(FILE, &[ch("a", "x", Some(toml::Value::Float(1.5)))]).unwrap();
        assert_eq!(out, FILE.replace("x = 1.0  # trailing", "x = 1.5  # trailing"));
        let out = apply_changes(FILE, &[ch("a", "list", Some(toml::Value::Array(vec!["c".into()])))]).unwrap();
        assert!(out.contains("list = [\"c\"]\n"), "{out}");
        assert!(out.starts_with("# top\n\n[a]\n# Speed (m/s).\nx = 1.0  # trailing\n"), "{out}");
    }

    #[test]
    fn a_commented_key_is_set_in_its_place_and_cleared_back() {
        let out = apply_changes(FILE, &[ch("a", "lat", Some(toml::Value::Float(33.0)))]).unwrap();
        assert!(out.contains("# Where, both or neither:\nlat = 33.0\n# lon = -117.0\n# Next.\nz = \"auto\""), "{out}");
        let back = apply_changes(&out, &[ch("a", "lat", None)]).unwrap();
        assert!(back.contains("# Where, both or neither:\n# lat = 33.0\n# lon = -117.0\n# Next.\nz = \"auto\""), "{back}");
        let t = plain(&back).unwrap();
        assert!(get(&t, "a", "lat").is_none());
    }

    #[test]
    fn new_keys_and_tables() {
        let out = apply_changes(FILE, &[ch("b", "off", Some(toml::Value::Boolean(false))), ch("c", "n", Some(toml::Value::Integer(3)))]).unwrap();
        let t = plain(&out).unwrap();
        assert_eq!(get(&t, "b", "off"), Some(&toml::Value::Boolean(false)));
        assert_eq!(get(&t, "c", "n"), Some(&toml::Value::Integer(3)));
        assert!(apply_changes("a = 1\n", &[ch("a", "x", Some(1.into()))]).is_err());
        assert!(apply_changes("[a\n", &[]).is_err());
        // NaN is written as TOML's nan, for the loaders to refuse.
        let out = apply_changes(FILE, &[ch("a", "x", Some(toml::Value::Float(f64::NAN)))]).unwrap();
        assert!(out.contains("x = nan  # trailing"), "{out}");
    }

    #[test]
    fn dropping_a_key_takes_its_comment() {
        assert_eq!(drop_keys(FILE, &[]).unwrap(), FILE);
        let out = drop_keys(FILE, &[("a".into(), "x".into()), ("b".into(), "nothing".into()), ("c".into(), "x".into())]).unwrap();
        assert_eq!(out, FILE.replace("# Speed (m/s).\nx = 1.0  # trailing\n", ""));
        assert!(drop_keys("[a\n", &[("a".into(), "x".into())]).is_err());
    }

    #[test]
    fn restoring_a_table() {
        let mine = "[a]\nx = 9.0\n\n[b]\non = false\n";
        let out = restore_table(mine, FILE, "a").unwrap();
        assert!(out.contains("# Speed (m/s).\nx = 1.0  # trailing"), "{out}");
        assert!(out.contains("on = false"));
        assert!(out.find("[a]").unwrap() < out.find("[b]").unwrap(), "{out}");
        assert!(restore_table("[b]\n", FILE, "a").unwrap().contains("x = 1.0"));
        assert!(restore_table("[a\n", FILE, "a").is_err());
    }

    #[test]
    fn values_as_written() {
        assert_eq!(float_text(0.35f32 as f64), "0.35");
        assert_eq!(float_text(2.0), "2.0");
        assert_eq!(float_text(4614.0), "4614.0");
        assert_eq!(float_text(-1.2135), "-1.2135");
        assert_eq!(float_text(1e300), "1e300");
        assert!(same_value(&toml::Value::Float(0.35), &toml::Value::Float(0.35f32 as f64)));
        assert!(same_value(&toml::Value::Integer(2), &toml::Value::Float(2.0)));
        assert!(!same_value(&toml::Value::Float(0.35), &toml::Value::Float(0.36)));
        assert!(!same_value(&toml::Value::Float(1.0), &toml::Value::String("1.0".into())));
        assert_eq!(value_text(&toml::Value::Array(vec!["a".into(), "b c".into()])), "[\"a\", \"b c\"]");
    }
}
