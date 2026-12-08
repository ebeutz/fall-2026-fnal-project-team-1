//! The Settings page (`/settings`): every key of `robocar.toml` with its value, its default
//! and its help, saved with the same loaders the app starts with and applied to the running
//! car; the file itself (download, upload, edit as text, restore the shipped one); the
//! music folders; the compass's and the steering's learning. Script-free like the rest of
//! the site: every action is a form post answered by a redirect back to the page. Posts
//! pass the site's own checks first (`App::route`: the phone's address, the page's own
//! origin), and here only the page's own origin will do (not `X-Car-Request`). No code
//! or password: whoever reaches the website can change the settings.
//!
//! The logic is in [`crate::settings`]; this is its HTML.

use super::*;
use crate::settings::music::{self, MAX_MUSIC_BYTES};
use crate::settings::{edit, Draft, Kind, Problem, Settings, Shown, MAX_FILE_BYTES};

const PATHS: [&str; 9] = ["/settings", "/settings/apply", "/settings/restore", "/settings/robocar.toml", "/settings/upload", "/settings/text", "/settings/learned", "/settings/music", "/settings/music/delete"];

/// Whether `path` is one of the Settings page's.
pub(super) fn handles(path: &str) -> bool {
    PATHS.contains(&path)
}

const EXTRA_CSS: &str = "<style>.group{border-top:1px solid #344356;padding-top:8px;margin-top:10px}.field{margin:10px 0}.field label{display:block}.field.changed code.k{color:#8ce99a}.hint{font-size:14px;color:#8fa3bb}.err{color:#ff8787;font-weight:bold}.badge{display:inline-block;font-size:13px;border-radius:6px;padding:1px 6px;margin:2px 4px 2px 0;background:#3b2f5c;color:#d0bfff}.badge.pend{background:#5c4a1f;color:#ffd43b}.inline{display:flex;gap:8px;align-items:center}.inline input[type=checkbox]{width:28px;height:28px;margin:0}.unit{color:#aabbd0;white-space:nowrap}table.files{width:100%;border-collapse:collapse}table.files td{padding:4px 0;border-bottom:1px solid #344356;overflow-wrap:anywhere}table.files button{padding:6px 10px}a.button{display:inline-block;border:1px solid #52647c;border-radius:9px;padding:10px;margin:4px 0;text-decoration:none;color:#eef3fa;background:#26364a}textarea.file{font:13px ui-monospace,monospace}</style>";

/// The page's head: the main page's (its style), titled for this one.
fn head(title: &str) -> String {
    let end = PAGE_TEMPLATE.find("</style>").map_or(0, |i| i + "</style>".len());
    PAGE_TEMPLATE[..end].replacen("<title>Robocar</title>", &format!("<title>{}</title>", escape_html(title)), 1) + EXTRA_CSS
}

fn html_reply(body: String) -> Reply {
    Response::from_string(body)
        .with_header(header("Content-Type", "text/html; charset=utf-8"))
        .with_header(header("Cache-Control", "no-store"))
        .with_header(header("Content-Security-Policy", PAGE_CSP))
        .with_header(header("X-Frame-Options", "DENY"))
        .with_header(header("X-Content-Type-Options", "nosniff"))
}

fn back(anchor: &str) -> Reply {
    Response::from_string("").with_status_code(303).with_header(header("Location", &format!("/settings?r=1#{anchor}")))
}

/// A form body's fields, the last of each name.
fn fields(body: &[u8]) -> HashMap<String, String> {
    form_urlencoded::parse(body).map(|(k, v)| (k.into_owned(), v.into_owned())).collect()
}

fn boundary(request: &Request) -> Option<String> {
    let ctype = request_header(request, "Content-Type")?;
    ctype.split(';').find_map(|p| p.trim().strip_prefix("boundary=")).map(|b| b.trim_matches('"').to_string())
}

fn key_list(keys: &[(String, String)]) -> String {
    keys.iter().map(|(t, k)| format!("[{t}] {k}")).collect::<Vec<_>>().join(", ")
}

fn value_shown(v: &toml::Value) -> String {
    match v {
        toml::Value::String(s) => format!("\"{s}\""),
        other => edit::value_text(other),
    }
}

fn mib(bytes: u64) -> String {
    if bytes >= 1024 * 1024 {
        format!("{:.1} MB", bytes as f64 / (1024.0 * 1024.0))
    } else {
        format!("{} kB", bytes.div_ceil(1024))
    }
}

impl App {
    /// A request to one of the Settings page's paths.
    pub(super) fn settings_route(&self, request: &mut Request, path: &str, query: &str, client: Option<IpAddr>) -> Reply {
        let Some(s) = self.settings.clone() else {
            return text(404, "There is no configuration file to edit here");
        };
        let method = request.method().clone();
        let is_get = matches!(method, Method::Get | Method::Head);
        // Only this page's own forms: `X-Car-Request` (enough for the main page's API) is
        // not, since nothing but a form changes settings.
        if method == Method::Post && !same_origin(request) {
            return text(403, "Forbidden");
        }
        macro_rules! body {
            ($limit:expr) => {
                match read_bytes(request, $limit) {
                    Ok(b) => b,
                    Err(e) => return e.reply(),
                }
            };
        }
        match (path, is_get, method == Method::Post) {
            ("/settings", true, _) => {
                let shown = (form_field(query, "r").is_some()).then(|| s.recall(client)).flatten();
                html_reply(self.settings_page(&s, shown.as_ref()))
            }
            ("/settings/restore", true, _) => html_reply(self.restore_page(&s, &form_field(query, "table").unwrap_or_default())),
            ("/settings/robocar.toml", true, _) => match s.read() {
                Ok(t) => Response::from_string(t)
                    .with_header(header("Content-Type", "text/plain; charset=utf-8"))
                    .with_header(header("Content-Disposition", "attachment; filename=\"robocar.toml\""))
                    .with_header(header("Cache-Control", "no-store"))
                    .with_header(header("X-Content-Type-Options", "nosniff")),
                Err(e) => text(404, &e),
            },
            ("/settings", _, true) => {
                let f = fields(&body!(MAX_FILE_BYTES));
                let apply = f.get("action").is_some_and(|a| a == "apply");
                let draft = Some(Draft::Form(f.clone()));
                let shown = match s.save_form(&f) {
                    Err(problems) => Shown { ok: false, message: "Not saved: the settings below have problems (nothing was written).".into(), problems, draft },
                    Ok(changed) if apply => self.apply_now(&s, if changed.is_empty() { "Nothing changed. ".into() } else { format!("Saved: {}. ", key_list(&changed)) }),
                    Ok(changed) if changed.is_empty() => Shown { ok: true, message: "Nothing changed.".into(), ..Shown::default() },
                    Ok(changed) => Shown { ok: true, message: format!("Saved: {}. Apply to put it in force.", key_list(&changed)), ..Shown::default() },
                };
                s.remember(client, shown);
                back("top")
            }
            ("/settings/apply", _, true) => {
                let _ = body!(MAX_BODY_BYTES);
                let shown = self.apply_now(&s, String::new());
                s.remember(client, shown);
                back("top")
            }
            ("/settings/restore", _, true) => {
                let f = fields(&body!(MAX_BODY_BYTES));
                let table = f.get("table").cloned().unwrap_or_default();
                let which = (table != "all").then_some(table.as_str());
                let shown = match (f.get("confirm").map(String::as_str), s.restored(which)) {
                    (Some("yes"), Ok(text)) => match s.save_text(&text) {
                        Ok(()) => Shown { ok: true, message: format!("Restored the shipped {}. Apply to put it in force.", if table == "all" { "file".to_string() } else { format!("[{table}]") }), ..Shown::default() },
                        Err(problems) => Shown { ok: false, message: "Not restored:".into(), problems, draft: None },
                    },
                    (Some("yes"), Err(e)) => Shown { ok: false, message: format!("Not restored: {e}"), ..Shown::default() },
                    _ => Shown { ok: false, message: "Not restored (not confirmed).".into(), ..Shown::default() },
                };
                s.remember(client, shown);
                back("top")
            }
            ("/settings/upload" | "/settings/text", _, true) => {
                let body = body!(MAX_FILE_BYTES + 64 * 1024);
                let text = if path == "/settings/upload" {
                    boundary(request).and_then(|b| parse_multipart(&body, &b).into_iter().find(|p| p.name == "file")).map(|p| p.data)
                } else {
                    fields(&body).remove("text").map(String::into_bytes)
                };
                let shown = match text.map(String::from_utf8) {
                    None => Shown { ok: false, message: "Not saved: no file was sent.".into(), ..Shown::default() },
                    Some(Err(_)) => Shown { ok: false, message: "Not saved: the file is not UTF-8 text.".into(), ..Shown::default() },
                    Some(Ok(t)) if t.trim().is_empty() => Shown { ok: false, message: "Not saved: the file is empty (Restore the shipped file instead).".into(), ..Shown::default() },
                    Some(Ok(t)) => match s.save_text(&t) {
                        Ok(()) => Shown { ok: true, message: "Saved the whole file. Apply to put it in force.".into(), ..Shown::default() },
                        Err(problems) => Shown { ok: false, message: "Not saved: the file has problems (nothing was written). It is in the text box below to fix.".into(), problems, draft: Some(Draft::Text(t)) },
                    },
                };
                s.remember(client, shown);
                back(if path == "/settings/text" { "advanced" } else { "top" })
            }
            ("/settings/learned", _, true) => {
                let f = fields(&body!(MAX_BODY_BYTES));
                let action = f.get("action").cloned().unwrap_or_default();
                let outcome = match action.as_str() {
                    "calibrate_compass" | "reset_steering" | "recalibrate_camera" => self.drive_action(&action, None, None, None),
                    _ => DriveOutcome::BadRequest,
                };
                s.remember(client, Shown { ok: outcome.http_status() == 200, message: outcome.message().to_string(), ..Shown::default() });
                back("learned")
            }
            ("/settings/music", _, true) => {
                let body = body!(MAX_MUSIC_BYTES + 64 * 1024);
                let parts = boundary(request).map(|b| parse_multipart(&body, &b)).unwrap_or_default();
                let folder = parts.iter().find(|p| p.name == "folder").map(|p| String::from_utf8_lossy(&p.data).into_owned()).unwrap_or_default();
                let mut saved = Vec::new();
                let mut problems = Vec::new();
                for p in parts.iter().filter(|p| p.name == "file" && p.filename.as_deref().is_some_and(|f| !f.is_empty())) {
                    match music::store(self.audio.music_dir(), &folder, p.filename.as_deref().unwrap_or_default(), &p.data) {
                        Ok(name) => saved.push(name),
                        Err(e) => problems.push(Problem { text: e, ..Problem::default() }),
                    }
                }
                let shown = match (saved.is_empty(), problems.is_empty()) {
                    (true, true) => Shown { ok: false, message: "Not saved: choose a music file.".into(), ..Shown::default() },
                    (_, true) => Shown { ok: true, message: format!("Music saved: {}.", saved.join(", ")), ..Shown::default() },
                    _ => Shown { ok: false, message: if saved.is_empty() { "Music not saved:".into() } else { format!("Music saved: {}. Not saved:", saved.join(", ")) }, problems, draft: None },
                };
                s.remember(client, shown);
                back("music")
            }
            ("/settings/music/delete", _, true) => {
                let f = fields(&body!(MAX_BODY_BYTES));
                let (folder, name) = (f.get("folder").cloned().unwrap_or_default(), f.get("name").cloned().unwrap_or_default());
                let shown = match music::delete(self.audio.music_dir(), &folder, &name) {
                    Ok(()) => Shown { ok: true, message: format!("Deleted {name}."), ..Shown::default() },
                    Err(e) => Shown { ok: false, message: format!("Not deleted: {e}"), ..Shown::default() },
                };
                s.remember(client, shown);
                back("music")
            }
            _ => text(405, "Method not allowed"),
        }
    }

    /// Engage the emergency stop and put the file in force; `before`: what was done first.
    fn apply_now(&self, s: &Settings, before: String) -> Shown {
        if let Err(e) = self.estop_taps.engage_with(Instant::now(), || self.drive.set_estop(true)) {
            return Shown { ok: false, message: format!("{before}Not applied: the emergency stop could not be engaged ({e})."), ..Shown::default() };
        }
        let restart = s.pending().restart;
        let later = if restart.is_empty() { String::new() } else { format!(" After the app restarts: {}.", key_list(&restart)) };
        match s.apply() {
            Ok(done) => Shown { ok: true, message: format!("{before}Applied ({done}). The emergency stop is engaged: release it on the car's page.{later}"), ..Shown::default() },
            Err(e) => Shown { ok: false, message: format!("{before}Not applied: {e}. The emergency stop is engaged."), ..Shown::default() },
        }
    }

    fn settings_page(&self, s: &Settings, shown: Option<&Shown>) -> String {
        let mut out = head("Robocar settings");
        let file_text = s.read();
        let file = file_text.as_deref().ok().and_then(|t| edit::plain(t).ok()).unwrap_or_default();
        let pending = s.pending();
        let d = self.drive.snapshot();
        let problems: &[Problem] = shown.map_or(&[], |sh| &sh.problems);
        let draft = shown.and_then(|sh| sh.draft.as_ref());
        let form_draft = match draft {
            Some(Draft::Form(f)) => Some(f),
            _ => None,
        };

        out += "<h1 id=\"top\">Settings</h1><p><a href=\"/\">Back to the car</a> · <a href=\"/settings\">Refresh</a></p>";
        match shown {
            Some(sh) => {
                let _ = write!(out, "<p id=\"status\" role=\"status\" class=\"notice\">{}</p>", escape_html(&sh.message));
                let general: Vec<&Problem> = problems.iter().filter(|p| p.key.is_none()).collect();
                if !general.is_empty() {
                    out += "<ul class=\"err\">";
                    for p in general {
                        let _ = write!(out, "<li>{}</li>", escape_html(&p.text));
                    }
                    out += "</ul>";
                }
            }
            None => out += "<p id=\"status\" role=\"status\"></p>",
        }
        if let Err(e) = &file_text {
            let _ = write!(out, "<p class=\"err\">{}: the app uses the shipped settings. Save, upload or restore a file to make one.</p>", escape_html(e));
        } else if let Some(Err(e)) = file_text.as_deref().ok().map(edit::plain) {
            let _ = write!(out, "<p class=\"err\">{}: fix it under <a href=\"#advanced\">Edit the whole file</a>, or restore the shipped file.</p>", escape_html(&e));
        }

        // What is not in force yet, and applying it.
        out += "<section id=\"apply\"><h2>Apply</h2>";
        out += if d.estop { "<p class=\"estop-on\">EMERGENCY STOP ENGAGED</p>" } else { "<p>The emergency stop is released.</p>" };
        if pending.live.is_empty() {
            out += "<p>Everything saved is in force.</p>";
        } else {
            let _ = write!(out, "<p class=\"msg\">Saved, not applied yet: {}.</p>", escape_html(&key_list(&pending.live)));
        }
        out += "<form method=\"post\" action=\"/settings/apply\"><button class=\"primary\">Apply saved settings now</button></form>";
        out += "<p>Applying engages the emergency stop and waits for the car to stand (it refuses while the car still moves), then puts the settings in force without restarting the app: the car, the sound, the detector and the headlight take them; the website, the camera and the VESC's USB link keep running. A loaded route is loaded again; a route being driven has to be started again; a recording must be saved first. Release the emergency stop on the car's page afterwards (3 seconds after the last tap, as always).</p>";
        let restart_how = escape_html(&s.app().restart_how());
        if !pending.restart.is_empty() {
            let _ = write!(out, "<p class=\"msg\">Saved, in force after the app restarts: {}. {restart_how}</p>", escape_html(&key_list(&pending.restart)));
        }
        let _ = write!(out, "<p>Settings marked <span class=\"badge\">applies after the app restarts</span> are read only at the app's start. {restart_how}</p></section>");

        // The menu.
        out += "<nav>";
        for t in &s.schema.tables {
            let _ = write!(out, "<a href=\"#t-{0}\">[{0}]</a>", escape_html(&t.name));
        }
        out += "<a href=\"#learned\">Learnt values</a><a href=\"#music\">Music files</a><a href=\"#file\">The file</a><a href=\"#advanced\">Edit as text</a></nav>";

        // The settings, one section per table, in one form.
        out += "<form method=\"post\" action=\"/settings\">";
        for t in &s.schema.tables {
            let name = escape_html(&t.name);
            let _ = write!(out, "<section id=\"t-{name}\"><h2>[{name}]</h2>");
            for p in problems.iter().filter(|p| p.key.is_none() && p.table.as_deref() == Some(&t.name)) {
                let _ = write!(out, "<p class=\"err\">{}</p>", escape_html(&p.text));
            }
            for g in &t.groups {
                out += "<div class=\"group\">";
                for para in &g.help {
                    let _ = write!(out, "<p class=\"hint\">{}</p>", escape_html(para));
                }
                for k in &g.keys {
                    out += &self.field_html(s, &t.name, k, &file, form_draft, problems, &pending);
                }
                out += "</div>";
            }
            // Keys of the file the app does not know (a retired one it ignores: not shown).
            if let Some(ft) = file.get(&t.name).and_then(|v| v.as_table()) {
                for (k, v) in ft.iter().filter(|(k, _)| s.schema.key(&t.name, k).is_none() && !s.app().retired(&t.name, k)) {
                    let _ = write!(out, "<p class=\"err\">Your file has <code>{}</code> = <code>{}</code>, which the app does not know (an error): remove it under <a href=\"#advanced\">Edit the whole file</a>.</p>", escape_html(k), escape_html(&value_shown(v)));
                }
            }
            let _ = write!(out, "<div class=\"row\"><button class=\"primary\" name=\"action\" value=\"save\">Save</button><button name=\"action\" value=\"apply\">Save and apply</button></div><p><a href=\"/settings/restore?table={name}\">Restore the shipped [{name}]…</a></p></section>");
        }
        out += "</form>";

        // Learnt values: not settings, kept in their own files.
        out += "<section id=\"learned\"><h2>Learnt values</h2><p>What the car learns is not in robocar.toml and is kept when settings change: the compass's calibration and the steering's trim and gain.</p>";
        let _ = write!(out, "<p>{}</p><p>{}</p>", escape_html(&d.compass), escape_html(&d.steering));
        out += "<form method=\"post\" action=\"/settings/learned\"><button name=\"action\" value=\"calibrate_compass\">Calibrate compass</button> <button name=\"action\" value=\"reset_steering\">Reset steering trim</button> <button name=\"action\" value=\"recalibrate_camera\">Recalibrate camera</button></form><p>Calibrate the compass, then drive (or carry) the car round one full circle. Reset the steering trim after work on the servo or its linkage.</p></section>";

        out += &self.music_html();

        // The file.
        out += "<section id=\"file\"><h2>The file</h2><p>The settings are kept in <code>";
        out += &escape_html(&usb_path(&s.file));
        out += "</code>; the one before the last save is <code>robocar.toml.bak</code> next to it.</p><p><a class=\"button\" href=\"/settings/robocar.toml\" download>Download robocar.toml</a></p>";
        out += "<form method=\"post\" action=\"/settings/upload\" enctype=\"multipart/form-data\"><input name=\"file\" type=\"file\" accept=\".toml,text/plain\" aria-label=\"robocar.toml to upload\"><button>Upload robocar.toml</button></form><p>An uploaded file is checked as the app reads it and saved only if it has no errors.</p>";
        out += "<p><a href=\"/settings/restore?table=all\">Restore the whole shipped file…</a></p></section>";

        // The whole file as text.
        let text = match draft {
            Some(Draft::Text(t)) => t.clone(),
            _ => file_text.clone().unwrap_or_default(),
        };
        let _ = write!(
            out,
            "<section id=\"advanced\"><h2>Advanced: edit the whole file as text</h2><form method=\"post\" action=\"/settings/text\"><textarea class=\"file\" name=\"text\" rows=\"24\" spellcheck=\"false\" aria-label=\"robocar.toml as text\">{}</textarea><button class=\"primary\">Save the file</button></form><p>Checked as the app reads it: a file with any error is not saved.</p></section>",
            escape_html(&text)
        );
        out += "</html>";
        out
    }

    /// One key: its name, input, unit, default and marks.
    #[allow(clippy::too_many_arguments)]
    fn field_html(&self, s: &Settings, table: &str, k: &crate::settings::schema::KeyDoc, file: &toml::Table, draft: Option<&HashMap<String, String>>, problems: &[Problem], pending: &crate::settings::Pending) -> String {
        let name = format!("{table}.{}", k.key);
        let id = format!("f-{table}-{}", k.key);
        let kind = s.kind(table, k);
        let default = s.default_of(table, &k.key);
        let in_file = edit::get(file, table, &k.key);
        let effective = s.effective(file, table, &k.key);
        let posted = draft.and_then(|f| f.get(&name));
        let shown_text = |v: Option<&toml::Value>| match (v, &kind) {
            (None, _) => String::new(),
            (Some(toml::Value::String(x)), _) => x.clone(),
            (Some(toml::Value::Array(a)), Kind::List) => a.iter().map(|x| x.as_str().map(str::to_string).unwrap_or_else(|| x.to_string())).collect::<Vec<_>>().join("\n"),
            (Some(toml::Value::Float(f)), _) => edit::float_text(*f),
            (Some(other), _) => edit::value_text(other),
        };
        let value = posted.cloned().unwrap_or_else(|| shown_text(effective));
        let differs = match (effective, default) {
            (Some(a), Some(b)) => !edit::same_value(a, b),
            (Some(_), None) => true,
            _ => false,
        };
        let label = format!("[{table}] {}", k.key);
        let aria = escape_html(&label);
        let ev = escape_html(&value);
        let (en, eid) = (escape_html(&name), escape_html(&id));
        let input = match &kind {
            Kind::Bool => {
                let on = if posted.is_some() { matches!(value.as_str(), "true" | "on" | "1") } else { matches!(effective, Some(toml::Value::Boolean(true))) };
                format!("<span class=\"inline\"><input type=\"hidden\" name=\"{en}\" value=\"false\"><input type=\"checkbox\" id=\"{eid}\" name=\"{en}\" value=\"true\"{} aria-label=\"{aria}\"></span>", if on { " checked" } else { "" })
            }
            Kind::Int => format!("<input type=\"number\" step=\"1\" id=\"{eid}\" name=\"{en}\" value=\"{ev}\" aria-label=\"{aria}\">"),
            Kind::Float if value.trim().parse::<f64>().is_ok_and(f64::is_finite) || value.trim().is_empty() => format!("<input type=\"number\" step=\"any\" id=\"{eid}\" name=\"{en}\" value=\"{ev}\" aria-label=\"{aria}\">"),
            Kind::Choice(choices) => {
                let mut opts: Vec<String> = choices.clone();
                if !opts.contains(&value) {
                    opts.insert(0, value.clone());
                }
                let options: String = opts.iter().map(|o| format!("<option value=\"{0}\"{1}>{0}</option>", escape_html(o), if *o == value { " selected" } else { "" })).collect();
                format!("<select id=\"{eid}\" name=\"{en}\" aria-label=\"{aria}\">{options}</select>")
            }
            Kind::List => format!("<textarea id=\"{eid}\" name=\"{en}\" rows=\"{}\" aria-label=\"{aria}\">{ev}</textarea>", value.lines().count().clamp(2, 12)),
            _ => format!("<input type=\"text\" id=\"{eid}\" name=\"{en}\" value=\"{ev}\" aria-label=\"{aria}\">"),
        };
        let unit = k.unit.as_deref().map(|u| format!(" <span class=\"unit\">{}</span>", escape_html(u))).unwrap_or_default();
        let mut hints = Vec::new();
        match default {
            Some(dv) => hints.push(format!("default {}{}", escape_html(&value_shown(dv)), if differs { " (changed)" } else { "" })),
            None => hints.push("optional: empty means not set".into()),
        }
        if in_file.is_none() && default.is_some() {
            hints.push("not in your file: the default is used".into());
        }
        if matches!(kind, Kind::List) {
            hints.push("one a line".into());
        }
        let mut badges = String::new();
        let key = (table.to_string(), k.key.clone());
        if !s.app().live(table, &k.key) {
            badges += "<span class=\"badge\">applies after the app restarts</span>";
        }
        if pending.live.contains(&key) {
            badges += "<span class=\"badge pend\">saved, not applied yet</span>";
        }
        if pending.restart.contains(&key) {
            badges += "<span class=\"badge pend\">saved: in force after a restart</span>";
        }
        let errs: String = problems
            .iter()
            .filter(|p| p.table.as_deref() == Some(table) && p.key.as_deref() == Some(k.key.as_str()))
            .map(|p| format!("<p class=\"err\" role=\"alert\">{}</p>", escape_html(&p.text)))
            .collect();
        let class = if differs { "field changed" } else { "field" };
        let body = if matches!(kind, Kind::Bool) {
            format!("<label class=\"inline\" for=\"{eid}\">{input}<code class=\"k\">{}</code></label>", escape_html(&k.key))
        } else {
            format!("<label for=\"{eid}\"><code class=\"k\">{}</code>{unit}</label>{input}", escape_html(&k.key))
        };
        format!("<div class=\"{class}\" id=\"k-{eid}\">{body}<div class=\"hint\">{}{badges}</div>{errs}</div>", hints.join(" · "))
    }

    fn music_html(&self) -> String {
        let dir = self.audio.music_dir();
        let mut out = format!(
            "<section id=\"music\"><h2>Music files</h2><p>The situation music: one folder per driving situation; files in <code>music/</code> itself play when a situation's folder is empty. mp3, ogg, wav or flac, at most {} each. Also on the phone in <code>{}/</code> (USB file transfer).</p>",
            mib(MAX_MUSIC_BYTES),
            escape_html(&usb_path(dir))
        );
        let folders = music::list(dir);
        for (folder, files) in &folders {
            let title = if folder.is_empty() { "music/ (any situation)".to_string() } else { format!("{folder}/") };
            let _ = write!(out, "<h3>{}</h3>", escape_html(&title));
            if files.is_empty() {
                out += "<p>No music here.</p>";
                continue;
            }
            out += "<table class=\"files\">";
            for (name, size) in files {
                let _ = write!(
                    out,
                    "<tr><td>{0}</td><td class=\"unit\">{1}</td><td><form method=\"post\" action=\"/settings/music/delete\"><input type=\"hidden\" name=\"folder\" value=\"{2}\"><input type=\"hidden\" name=\"name\" value=\"{0}\"><button aria-label=\"Delete {0}\">Delete</button></form></td></tr>",
                    escape_html(name),
                    mib(*size),
                    escape_html(folder)
                );
            }
            out += "</table>";
        }
        let options: String = folders.iter().map(|(f, _)| format!("<option value=\"{0}\">{1}</option>", escape_html(f), if f.is_empty() { "music/ (any situation)".to_string() } else { format!("{f}/") })).collect();
        let _ = write!(out, "<form method=\"post\" action=\"/settings/music\" enctype=\"multipart/form-data\"><select name=\"folder\" aria-label=\"Music folder\">{options}</select><input name=\"file\" type=\"file\" multiple accept=\".mp3,.ogg,.wav,.flac,audio/*\" aria-label=\"Music files to upload\"><button class=\"primary\">Upload music</button></form></section>");
        out
    }

    /// "Restore the shipped [table]": what would change, and the button that does it.
    fn restore_page(&self, s: &Settings, table: &str) -> String {
        let mut out = head("Restore settings");
        let which = (table != "all").then_some(table);
        let what = if table == "all" { "the whole shipped file".to_string() } else { format!("the shipped [{table}]") };
        let _ = write!(out, "<h1 id=\"top\">Restore {}?</h1><p><a href=\"/settings\">Back to the settings</a></p><section>", escape_html(&what));
        if which.is_some_and(|t| s.schema.table(t).is_none()) {
            let _ = write!(out, "<p class=\"err\">There is no table [{}].</p></section></html>", escape_html(table));
            return out;
        }
        match s.restored(which) {
            Err(e) => {
                let _ = write!(out, "<p class=\"err\">{}</p>", escape_html(&e));
            }
            Ok(new) => {
                let current = s.read().unwrap_or_default();
                let changes = s.differences(&current, &new);
                if changes.is_empty() {
                    out += "<p>The values are the shipped ones already; restoring brings back the shipped comments.</p>";
                } else {
                    out += "<p>These settings go back to their shipped values:</p><ul>";
                    let (cur, shipped) = (edit::plain(&current).unwrap_or_default(), edit::plain(&new).unwrap_or_default());
                    for (t, k) in &changes {
                        let v = |d: &toml::Table| s.effective(d, t, k).map(value_shown).unwrap_or_else(|| "(not set)".into());
                        let _ = write!(out, "<li><code>[{}] {}</code>: {} → {}</li>", escape_html(t), escape_html(k), escape_html(&v(&cur)), escape_html(&v(&shipped)));
                    }
                    out += "</ul>";
                }
                if table == "all" {
                    out += "<p>Your comments and any keys the shipped file does not have are lost (the file before is kept as robocar.toml.bak).</p>";
                }
                let _ = write!(
                    out,
                    "<form method=\"post\" action=\"/settings/restore\"><input type=\"hidden\" name=\"table\" value=\"{}\"><button class=\"primary\" name=\"confirm\" value=\"yes\">Yes, restore {}</button></form><p>It is saved, not applied: apply it on the settings page.</p>",
                    escape_html(table),
                    escape_html(&what)
                );
            }
        }
        out += "<p><a href=\"/settings\">Cancel</a></p></section></html>";
        out
    }
}
