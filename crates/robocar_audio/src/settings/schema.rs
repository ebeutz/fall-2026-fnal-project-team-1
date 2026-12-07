//! What the Settings page shows of each key, read from the shipped `robocar.toml`: its
//! tables and keys in the file's order, the comment above each group of keys as the help
//! text (so the documentation lives in one place), the keys only shown in a comment
//! (`# start_lat = 32.8812`: optional, without a default), the choices a text key's help
//! lists in quotes (`"auto"`, `"npu"`, `"gpu"`, `"cpu"`) and the unit of a number.
//!
//! Nothing here knows a particular key: a key added to the shipped file (with its comment)
//! is on the page.

use toml_edit::DocumentMut;

/// The shipped file's tables, in its order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Schema {
    pub tables: Vec<TableDoc>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct TableDoc {
    pub name: String,
    /// Keys under one comment, with that comment.
    pub groups: Vec<Group>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Group {
    /// The comment above the keys, in paragraphs (a `#` line alone separates them).
    pub help: Vec<String>,
    pub keys: Vec<KeyDoc>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct KeyDoc {
    pub key: String,
    /// The value in the shipped file; for a key only shown in a comment, the example there.
    pub shipped: Option<toml::Value>,
    /// Only shown in a comment: optional, absent unless set.
    pub commented: bool,
    /// The values a text key may take, as its help lists them in quotes (two or more).
    pub choices: Vec<String>,
    /// The unit of a number ("m/s", "s", "°"), when the help or the name says it.
    pub unit: Option<String>,
}

impl Schema {
    pub fn table(&self, name: &str) -> Option<&TableDoc> {
        self.tables.iter().find(|t| t.name == name)
    }

    /// Every (table, key) of the file, in order.
    pub fn keys(&self) -> impl Iterator<Item = (&TableDoc, &Group, &KeyDoc)> {
        self.tables.iter().flat_map(|t| t.groups.iter().flat_map(move |g| g.keys.iter().map(move |k| (t, g, k))))
    }

    pub fn key(&self, table: &str, key: &str) -> Option<&KeyDoc> {
        self.table(table)?.groups.iter().flat_map(|g| &g.keys).find(|k| k.key == key)
    }
}

impl TableDoc {
    pub fn keys(&self) -> impl Iterator<Item = &KeyDoc> {
        self.groups.iter().flat_map(|g| &g.keys)
    }
}

/// A comment line that is a key with a value (`start_lat = 32.8812`), as TOML reads it.
fn commented_key(text: &str) -> Option<(String, toml::Value)> {
    let (k, _) = text.split_once('=')?;
    let k = k.trim();
    if k.is_empty() || !k.bytes().all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_') {
        return None;
    }
    let t: toml::Table = text.parse().ok()?;
    let (key, value) = t.into_iter().next()?;
    Some((key, value))
}

/// Builds the groups of one table from the comments before each key.
#[derive(Default)]
struct Grouper {
    groups: Vec<Group>,
    /// Comment lines since the last key (real or commented).
    pending: Vec<String>,
}

impl Grouper {
    fn comment(&mut self, line: &str) {
        let line = line.trim();
        if let Some(text) = line.strip_prefix('#') {
            let text = text.strip_prefix(' ').unwrap_or(text).trim_end();
            if let Some((key, value)) = commented_key(text) {
                self.key(KeyDoc { key, shipped: Some(value), commented: true, choices: Vec::new(), unit: None });
            } else {
                self.pending.push(text.to_string());
            }
        } else if line.is_empty() && !self.pending.is_empty() {
            // A blank line: a paragraph break, as an empty comment line.
            self.pending.push(String::new());
        }
    }

    /// A key: under the comment just above it, or in the group before it if there is none.
    fn key(&mut self, k: KeyDoc) {
        let help = paragraphs(&std::mem::take(&mut self.pending));
        if !help.is_empty() || self.groups.is_empty() {
            self.groups.push(Group { help, keys: Vec::new() });
        }
        self.groups.last_mut().expect("a group").keys.push(k);
    }
}

/// Comment lines as paragraphs: lines joined with spaces, empty lines between paragraphs.
fn paragraphs(lines: &[String]) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    for l in lines {
        if l.trim().is_empty() {
            if !cur.is_empty() {
                out.push(std::mem::take(&mut cur));
            }
        } else {
            if !cur.is_empty() {
                cur.push(' ');
            }
            cur.push_str(l.trim());
        }
    }
    if !cur.is_empty() {
        out.push(cur);
    }
    out
}

/// The strings a help text puts in double quotes, in order, without repeats.
fn quoted(help: &str) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    for (i, part) in help.split('"').enumerate() {
        if i % 2 == 1 && !part.is_empty() && part.len() <= 32 && !out.iter().any(|o| o == part) {
            out.push(part.to_string());
        }
    }
    out
}

/// Units the help puts in parentheses: "(m/s)", "(s; twice as long uphill)", "(m, from the
/// rear axle)", "(m/s^2, over 30 ms)".
const UNITS: [&str; 20] = ["m", "s", "m/s", "m/s^2", "m/s²", "rad", "rad/s", "1/s", "Hz", "ERPM", "deg", "degrees", "lux", "px", "ms", "µT", "%", "0..1", "W", "A"];

fn unit_name(u: &str) -> String {
    match u {
        "m/s^2" => "m/s²".into(),
        "deg" | "degrees" => "°".into(),
        u => u.into(),
    }
}

/// The units named in parentheses in `help`, in order.
fn units_in(help: &str) -> Vec<(usize, String)> {
    let mut out = Vec::new();
    let mut rest = help;
    let mut offset = 0;
    while let Some(open) = rest.find('(') {
        let after = &rest[open + 1..];
        let Some(close) = after.find(')') else { break };
        let inner = &after[..close];
        let first = inner.split([',', ';']).next().unwrap_or("").trim();
        if UNITS.contains(&first) {
            out.push((offset + open, unit_name(first)));
        }
        offset += open + 1 + close + 1;
        rest = &after[close + 1..];
    }
    out
}

/// The unit of the numeric `key` among `numeric` keys of a group with `help`: by its name
/// (`_deg`, `_lux`, `_px`), as the help names it ("gyro_steering_gain (1/s)",
/// "max_trim, rad"), the one unit the help names, or the units the help lists one per key
/// in order ("the speed (m/s), the speed with RB held (m/s), the steering (rad)").
fn unit_for(key: &str, numeric: &[&str], help: &str) -> Option<String> {
    for (suffix, unit) in [("_deg", "°"), ("_lux", "lux"), ("_px", "px"), ("_hz", "Hz"), ("_ms", "ms")] {
        if key.ends_with(suffix) {
            return Some(unit.into());
        }
    }
    // "key (unit" or "key, unit" in the help.
    for (i, _) in help.match_indices(key) {
        let before_ok = help[..i].chars().next_back().is_none_or(|c| !(c.is_alphanumeric() || c == '_'));
        let after = &help[i + key.len()..];
        if !before_ok || after.chars().next().is_some_and(|c| c.is_alphanumeric() || c == '_') {
            continue;
        }
        let after = after.trim_start();
        let inner = if let Some(r) = after.strip_prefix('(') {
            r.split([')', ',', ';']).next()
        } else if let Some(r) = after.strip_prefix(',') {
            r.split([')', ',', ';', '.']).next()
        } else {
            None
        };
        if let Some(u) = inner.map(str::trim).filter(|u| UNITS.contains(u)) {
            return Some(unit_name(u));
        }
    }
    let units = units_in(help);
    let mut distinct: Vec<&String> = units.iter().map(|(_, u)| u).collect();
    distinct.dedup();
    if distinct.len() == 1 {
        return Some(distinct[0].clone());
    }
    if units.len() == numeric.len() {
        let i = numeric.iter().position(|k| *k == key)?;
        return Some(units[i].1.clone());
    }
    None
}

/// Read the shipped file.
pub fn parse(shipped: &str) -> Result<Schema, String> {
    let doc: DocumentMut = shipped.parse().map_err(|e: toml_edit::TomlError| format!("the shipped robocar.toml: {e}"))?;
    let plain: toml::Table = shipped.parse().map_err(|e| format!("the shipped robocar.toml: {e}"))?;
    let mut tables = Vec::new();
    for (name, item) in doc.as_table().iter() {
        let Some(t) = item.as_table() else { continue };
        let mut g = Grouper::default();
        for (key, value) in t.iter() {
            let prefix = t.key(key).and_then(|k| k.leaf_decor().prefix()).and_then(|p| p.as_str()).unwrap_or("");
            for line in prefix.lines() {
                g.comment(line);
            }
            let shipped = if value.is_value() { plain.get(name).and_then(|t| t.get(key)).cloned() } else { None };
            g.key(KeyDoc { key: key.to_string(), shipped, commented: false, choices: Vec::new(), unit: None });
        }
        // Comments after the table's last key are before the next table's header.
        if let Some((_, next)) = doc.as_table().iter().skip_while(|(n, _)| *n != name).nth(1) {
            if let Some(prefix) = next.as_table().and_then(|t| t.decor().prefix()).and_then(|p| p.as_str()) {
                for line in prefix.lines() {
                    if commented_key(line.trim().trim_start_matches('#').trim()).is_some() {
                        g.comment(line);
                    }
                }
            }
        }
        let mut groups = g.groups;
        for group in &mut groups {
            let help = group.help.join(" ");
            let numeric: Vec<String> = group.keys.iter().filter(|k| matches!(k.shipped, Some(toml::Value::Float(_) | toml::Value::Integer(_)))).map(|k| k.key.clone()).collect();
            let numeric: Vec<&str> = numeric.iter().map(String::as_str).collect();
            for k in &mut group.keys {
                match &k.shipped {
                    Some(toml::Value::String(s)) => {
                        let q = quoted(&help);
                        if q.len() >= 2 && q.contains(s) {
                            k.choices = q;
                        }
                    }
                    Some(toml::Value::Float(_) | toml::Value::Integer(_)) => k.unit = unit_for(&k.key, &numeric, &help),
                    _ => {}
                }
            }
        }
        tables.push(TableDoc { name: name.to_string(), groups });
    }
    Ok(Schema { tables })
}

#[cfg(test)]
mod tests {
    use super::*;

    const FILE: &str = r#"# The file's own comment.

[a]
# Speeds (m/s).
#
# A second paragraph.
x = 1.0
y = 2
# Where: "auto", "on" or "off".
mode = "auto"
name = "free"
# Optional, both or neither:
# lat = 32.5
# lon = -117.0
# Next: the speed (m/s), the steering (rad).
speed = 1.0
steer = 0.4
# gain_k (1/s) and max_k, rad.
gain_k = 3.0
max_k = 0.1
list = ["a",
        "b"]
[b]
on = true
"#;

    #[test]
    fn groups_help_and_commented_keys() {
        let s = parse(FILE).unwrap();
        assert_eq!(s.tables.iter().map(|t| t.name.as_str()).collect::<Vec<_>>(), ["a", "b"]);
        let a = &s.tables[0];
        assert_eq!(a.groups[0].help, vec!["Speeds (m/s).".to_string(), "A second paragraph.".to_string()]);
        assert_eq!(a.groups[0].keys.iter().map(|k| k.key.as_str()).collect::<Vec<_>>(), ["x", "y"]);
        let keys: Vec<&str> = a.keys().map(|k| k.key.as_str()).collect();
        assert_eq!(keys, ["x", "y", "mode", "name", "lat", "lon", "speed", "steer", "gain_k", "max_k", "list"]);
        let lat = s.key("a", "lat").unwrap();
        assert!(lat.commented);
        assert_eq!(lat.shipped, Some(toml::Value::Float(32.5)));
        assert_eq!(s.key("a", "mode").unwrap().choices, ["auto", "on", "off"]);
        assert!(s.key("a", "name").unwrap().choices.is_empty());
        assert_eq!(s.key("a", "x").unwrap().unit.as_deref(), Some("m/s"));
        assert_eq!(s.key("a", "speed").unwrap().unit.as_deref(), Some("m/s"));
        assert_eq!(s.key("a", "steer").unwrap().unit.as_deref(), Some("rad"));
        assert_eq!(s.key("a", "gain_k").unwrap().unit.as_deref(), Some("1/s"));
        assert_eq!(s.key("a", "max_k").unwrap().unit.as_deref(), Some("rad"));
        assert!(matches!(s.key("a", "list").unwrap().shipped, Some(toml::Value::Array(_))));
        assert_eq!(s.key("b", "on").unwrap().shipped, Some(toml::Value::Boolean(true)));
    }
}
