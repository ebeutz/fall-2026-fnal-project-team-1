//! The configuration (`robocar.toml`) edited from the website, so nothing needs a USB cable,
//! a text editor or *Force stop*: the Settings page (`web::settings_pages`) shows every key
//! of every table with its value, its default and its help, saves what was changed, and
//! applies it to the running car.
//!
//! This module knows no key and no table: the keys, their help and their units come from
//! the shipped file's comments ([`schema`]), their types and defaults from the code's
//! defaults, and whether a value can be used from the same loaders the app uses at its
//! start ([`ConfigApp::check`]). What the loaders are and how settings are put in force is
//! the app's ([`ConfigApp`]; `robocar_config` for the phone and the PC harness).
//!
//! The file is written only when the whole of it loads without an error, atomically, the
//! previous one kept as `robocar.toml.bak` ([`store`]); values are changed in place, its
//! comments and layout kept ([`edit`]).

pub mod edit;
pub mod music;
pub mod schema;
pub mod store;

use edit::{get, plain, same_value, Change};
use schema::{KeyDoc, Schema};
use std::collections::HashMap;
use std::net::IpAddr;
use std::path::PathBuf;
use std::sync::Mutex;
use std::time::{Duration, Instant};

/// What the app gives the Settings page.
pub trait ConfigApp: Send + Sync {
    /// Every problem the app would report for this text at its start (a syntax error, an
    /// unknown table or key, a wrong type, a value out of range, `nan`), each naming its
    /// table and key where it has one ("robocar.toml [teleop] max_sped: ..."). Empty: the
    /// file can be used as it is.
    fn check(&self, text: &str) -> Vec<String>;
    /// The code's defaults, table by table (a key without a default is absent).
    fn defaults(&self) -> toml::Table;
    /// Whether a change of `[table] key` takes effect with [`ConfigApp::apply`]; else it
    /// does at the app's next start.
    fn live(&self, table: &str, key: &str) -> bool;
    /// Put `text` (checked) in force; `running` is what has been in force until now. The
    /// caller has engaged the emergency stop; this refuses (Err) while the car moves. Ok:
    /// what was done, for the page.
    fn apply(&self, running: &str, text: &str) -> Result<String, String>;
    /// How to restart the app, for settings that need it.
    fn restart_how(&self) -> String;
    /// Whether `[table] key` is a setting an older version of the app had and this one
    /// ignores (still in files copied from an older APK): not on the page, not a problem,
    /// and dropped from the file when the page saves it.
    fn retired(&self, _table: &str, _key: &str) -> bool {
        false
    }
}

/// How a key is edited on the page, from its default's type (or the shipped value's).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Kind {
    Bool,
    Int,
    Float,
    Text,
    /// A text with the values its help lists.
    Choice(Vec<String>),
    /// A list of texts (one a line).
    List,
    /// Anything else, written as TOML.
    Raw,
}

/// A problem, with the key it is about if it names one.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Problem {
    pub table: Option<String>,
    pub key: Option<String>,
    pub text: String,
}

/// What was sent, kept when it is refused, to show it again with its problems.
#[derive(Clone, Debug, PartialEq)]
pub enum Draft {
    /// The form's fields ("table.key" → text).
    Form(HashMap<String, String>),
    /// The whole file as text (the text editor, an upload).
    Text(String),
}

/// The result of a client's last action, for the page it is redirected to.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Shown {
    pub ok: bool,
    pub message: String,
    pub problems: Vec<Problem>,
    pub draft: Option<Draft>,
}

/// Settings not yet in force.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Pending {
    /// Saved, applied with "Apply".
    pub live: Vec<(String, String)>,
    /// Saved, in force after the app restarts.
    pub restart: Vec<(String, String)>,
}

/// How long a refused form stays to be shown again.
const SHOWN_KEPT: Duration = Duration::from_secs(10 * 60);
const SHOWN_CLIENTS: usize = 64;
/// The largest robocar.toml accepted (the shipped one is about 20 kB).
pub const MAX_FILE_BYTES: u64 = 256 * 1024;

pub struct Settings {
    /// The user's robocar.toml.
    pub file: PathBuf,
    /// The shipped one (comments, layout, "Restore shipped defaults").
    pub shipped: String,
    pub schema: Schema,
    pub defaults: toml::Table,
    app: Box<dyn ConfigApp>,
    /// The text the app started with, and the text in force now.
    started: String,
    running: Mutex<String>,
    shown: Mutex<HashMap<IpAddr, (Instant, Shown)>>,
}

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|p| p.into_inner())
}

/// Whether `word` is in `text` as a whole word (not part of a longer key name).
fn has_word(text: &str, word: &str) -> bool {
    let ident = |c: char| c.is_alphanumeric() || c == '_';
    text.match_indices(word).any(|(i, _)| !text[..i].chars().next_back().is_some_and(ident) && !text[i + word.len()..].chars().next().is_some_and(ident))
}

impl Settings {
    /// `file`: the user's robocar.toml; `shipped`: the APK's; `started`: the text the app
    /// read at its start (in force now).
    pub fn new(file: PathBuf, shipped: String, started: String, app: Box<dyn ConfigApp>) -> Settings {
        let schema = schema::parse(&shipped).unwrap_or_else(|e| {
            log::error!("{e}");
            Schema::default()
        });
        let defaults = app.defaults();
        Settings { file, shipped, schema, defaults, app, running: Mutex::new(started.clone()), started, shown: Mutex::new(HashMap::new()) }
    }

    pub fn app(&self) -> &dyn ConfigApp {
        &*self.app
    }

    /// The user's file now.
    pub fn read(&self) -> Result<String, String> {
        match std::fs::read(&self.file) {
            Ok(b) => String::from_utf8(b).map(|t| edit::without_bom(&t).to_string()).map_err(|_| format!("{}: not UTF-8 text", self.file.display())),
            Err(e) => Err(format!("{}: {e}", self.file.display())),
        }
    }

    /// The text in force, and the text the app started with.
    pub fn running(&self) -> String {
        lock(&self.running).clone()
    }

    pub fn started(&self) -> &str {
        &self.started
    }

    /// The code's default of `[table] key`.
    pub fn default_of(&self, table: &str, key: &str) -> Option<&toml::Value> {
        get(&self.defaults, table, key)
    }

    pub fn kind(&self, table: &str, doc: &KeyDoc) -> Kind {
        let v = self.default_of(table, &doc.key).or(doc.shipped.as_ref());
        match v {
            Some(toml::Value::Boolean(_)) => Kind::Bool,
            Some(toml::Value::Integer(_)) => Kind::Int,
            Some(toml::Value::Float(_)) => Kind::Float,
            Some(toml::Value::String(_)) if !doc.choices.is_empty() => Kind::Choice(doc.choices.clone()),
            Some(toml::Value::String(_)) => Kind::Text,
            Some(toml::Value::Array(a)) if a.iter().all(toml::Value::is_str) => Kind::List,
            _ => Kind::Raw,
        }
    }

    /// Whether `[table] key` may be absent (no default: shown in a comment only).
    pub fn optional(&self, table: &str, doc: &KeyDoc) -> bool {
        doc.commented && self.default_of(table, &doc.key).is_none()
    }

    /// The value in force for a file: the file's, else the default.
    pub fn effective<'a>(&'a self, file: &'a toml::Table, table: &str, key: &str) -> Option<&'a toml::Value> {
        get(file, table, key).or_else(|| self.default_of(table, key))
    }

    /// The keys whose values differ between two texts (each key's file value, else its
    /// default). Text that is not TOML differs nowhere.
    pub fn differences(&self, a: &str, b: &str) -> Vec<(String, String)> {
        let (Ok(a), Ok(b)) = (plain(a), plain(b)) else { return Vec::new() };
        let mut out = Vec::new();
        let mut names: Vec<String> = a.keys().chain(b.keys()).chain(self.defaults.keys()).cloned().collect();
        names.sort();
        names.dedup();
        for t in names {
            let keys = |d: &toml::Table| d.get(&t).and_then(|v| v.as_table()).map(|t| t.keys().cloned().collect::<Vec<_>>()).unwrap_or_default();
            let mut ks: Vec<String> = keys(&a).into_iter().chain(keys(&b)).collect();
            ks.sort();
            ks.dedup();
            for k in ks.into_iter().filter(|k| !self.app.retired(&t, k)) {
                let same = match (self.effective(&a, &t, &k), self.effective(&b, &t, &k)) {
                    (Some(x), Some(y)) => same_value(x, y),
                    (None, None) => true,
                    _ => false,
                };
                if !same {
                    out.push((t.clone(), k));
                }
            }
        }
        out
    }

    /// What the file holds that is not in force yet.
    pub fn pending(&self) -> Pending {
        let Ok(file) = self.read() else { return Pending::default() };
        let live = self.differences(&self.running(), &file).into_iter().filter(|(t, k)| self.app.live(t, k)).collect();
        let restart = self.differences(&self.started, &file).into_iter().filter(|(t, k)| !self.app.live(t, k)).collect();
        Pending { live, restart }
    }

    /// The problems of `errors`, each with the table and key it names.
    pub fn locate(&self, errors: &[String], text: &str) -> Vec<Problem> {
        let file = plain(text).unwrap_or_default();
        errors
            .iter()
            .map(|e| {
                let mut p = Problem { text: e.clone(), ..Problem::default() };
                for t in &self.schema.tables {
                    let Some(i) = e.find(&format!("[{}]", t.name)) else { continue };
                    p.table = Some(t.name.clone());
                    let after = &e[i..];
                    let mut keys: Vec<String> = t.keys().map(|k| k.key.clone()).collect();
                    if let Some(ft) = file.get(&t.name).and_then(|v| v.as_table()) {
                        keys.extend(ft.keys().cloned());
                    }
                    keys.sort_by_key(|k| std::cmp::Reverse(k.len()));
                    p.key = keys.into_iter().find(|k| has_word(after, k));
                    break;
                }
                p
            })
            .collect()
    }

    /// Read a form value of `[table] key` as the key's kind. Ok(None): absent (an optional
    /// key left empty).
    pub fn parse_input(&self, table: &str, doc: &KeyDoc, text: &str) -> Result<Option<toml::Value>, String> {
        let t = text.trim();
        if t.is_empty() && self.optional(table, doc) {
            return Ok(None);
        }
        let name = format!("[{table}] {}", doc.key);
        Ok(Some(match self.kind(table, doc) {
            Kind::Bool => toml::Value::Boolean(matches!(t, "true" | "on" | "1")),
            Kind::Int => toml::Value::Integer(t.parse().map_err(|_| format!("{name}: \"{t}\" is not a whole number"))?),
            // Not inf or nan: a form has no use for them, whatever a loader lets through.
            Kind::Float => toml::Value::Float(t.parse().ok().filter(|f: &f64| f.is_finite()).ok_or_else(|| format!("{name}: \"{t}\" is not a number"))?),
            Kind::Text | Kind::Choice(_) => toml::Value::String(text.trim_matches(['\r', '\n']).to_string()),
            Kind::List => toml::Value::Array(t.split(['\n', ',']).map(str::trim).filter(|s| !s.is_empty()).map(|s| toml::Value::String(s.to_string())).collect()),
            Kind::Raw if t.is_empty() => return Err(format!("{name}: a value is needed")),
            Kind::Raw => format!("x = {t}").parse::<toml::Table>().ok().and_then(|mut v| v.remove("x")).ok_or_else(|| format!("{name}: \"{t}\" is not a TOML value"))?,
        }))
    }

    /// The changes a form asks for to `text` (only values that differ from what is in
    /// force for it), or the problems of its fields. Fields not in the form are left alone.
    pub fn form_changes(&self, text: &str, form: &HashMap<String, String>) -> Result<Vec<Change>, Vec<Problem>> {
        let file = plain(text).map_err(|e| vec![Problem { text: e, ..Problem::default() }])?;
        let mut changes = Vec::new();
        let mut problems = Vec::new();
        for (t, _, doc) in self.schema.keys() {
            let Some(posted) = form.get(&format!("{}.{}", t.name, doc.key)) else { continue };
            match self.parse_input(&t.name, doc, posted) {
                Err(e) => problems.push(Problem { table: Some(t.name.clone()), key: Some(doc.key.clone()), text: e }),
                Ok(new) => {
                    let current = get(&file, &t.name, &doc.key);
                    let effective = self.effective(&file, &t.name, &doc.key);
                    let change = match (&new, current, effective) {
                        (None, Some(_), _) => true,
                        (None, None, _) => false,
                        (Some(v), _, Some(e)) => !same_value(v, e),
                        (Some(_), _, None) => true,
                    };
                    if change {
                        changes.push(Change { table: t.name.clone(), key: doc.key.clone(), value: new });
                    }
                }
            }
        }
        if problems.is_empty() {
            Ok(changes)
        } else {
            Err(problems)
        }
    }

    /// Write `text` as the file if the app can use all of it; else its problems.
    pub fn save_text(&self, text: &str) -> Result<(), Vec<Problem>> {
        let text = edit::without_bom(text);
        if text.len() as u64 > MAX_FILE_BYTES {
            return Err(vec![Problem { text: format!("robocar.toml: larger than {} kB", MAX_FILE_BYTES / 1024), ..Problem::default() }]);
        }
        let errors = self.app.check(text);
        if !errors.is_empty() {
            return Err(self.locate(&errors, text));
        }
        store::replace_keeping_backup(&self.file, text).map_err(|e| vec![Problem { text: format!("{}: {e}", self.file.display()), ..Problem::default() }])
    }

    /// Save a form: the keys changed, or the problems (nothing written).
    pub fn save_form(&self, form: &HashMap<String, String>) -> Result<Vec<(String, String)>, Vec<Problem>> {
        let text = self.read().map_err(|e| vec![Problem { text: e, ..Problem::default() }])?;
        let changes = self.form_changes(&text, form)?;
        if changes.is_empty() {
            return Ok(Vec::new());
        }
        let new = edit::apply_changes(&text, &changes).map_err(|e| vec![Problem { text: e, ..Problem::default() }])?;
        // Retired keys go with the save (said nowhere: they did nothing).
        let new = edit::drop_keys(&new, &self.retired_keys(&new)).map_err(|e| vec![Problem { text: e, ..Problem::default() }])?;
        self.save_text(&new)?;
        Ok(changes.into_iter().map(|c| (c.table, c.key)).collect())
    }

    /// The retired keys ([`ConfigApp::retired`]) that `text` has, as (table, key).
    pub fn retired_keys(&self, text: &str) -> Vec<(String, String)> {
        let file = plain(text).unwrap_or_default();
        file.iter()
            .filter_map(|(t, v)| Some((t, v.as_table()?)))
            .flat_map(|(t, keys)| keys.keys().filter(|k| self.app.retired(t, k)).map(move |k| (t.clone(), k.clone())))
            .collect()
    }

    /// The file with `[table]` (or everything, `None`) as shipped.
    pub fn restored(&self, table: Option<&str>) -> Result<String, String> {
        match table {
            None => Ok(self.shipped.clone()),
            Some(t) => edit::restore_table(&self.read()?, &self.shipped, t),
        }
    }

    /// Put the file in force (the caller has engaged the emergency stop). Ok: what was done.
    pub fn apply(&self) -> Result<String, String> {
        let text = self.read()?;
        let errors = self.app.check(&text);
        if let Some(e) = errors.first() {
            return Err(format!("the file has errors, nothing applied: {e}"));
        }
        let mut running = lock(&self.running);
        let done = self.app.apply(&running, &text)?;
        *running = text;
        Ok(done)
    }

    /// Keep what came of `client`'s action, to show after the redirect.
    pub fn remember(&self, client: Option<IpAddr>, shown: Shown) {
        let Some(client) = client else { return };
        let now = Instant::now();
        let mut all = lock(&self.shown);
        all.retain(|_, (t, _)| now.saturating_duration_since(*t) < SHOWN_KEPT);
        if !all.contains_key(&client) && all.len() >= SHOWN_CLIENTS {
            if let Some(oldest) = all.iter().min_by_key(|(_, (t, _))| *t).map(|(c, _)| *c) {
                all.remove(&oldest);
            }
        }
        all.insert(client, (now, shown));
    }

    /// What came of `client`'s last action, if recent.
    pub fn recall(&self, client: Option<IpAddr>) -> Option<Shown> {
        let all = lock(&self.shown);
        let (t, s) = all.get(&client?)?;
        (t.elapsed() < SHOWN_KEPT).then(|| s.clone())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn whole_words() {
        assert!(has_word("[teleop] max_speed: 3", "max_speed"));
        assert!(!has_word("[teleop] max_speed_x: 3", "max_speed"));
        assert!(!has_word("[safety] turbo_max_speed", "max_speed"));
        assert!(has_word("`max_speed`", "max_speed"));
    }
}
