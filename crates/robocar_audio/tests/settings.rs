//! The website's Settings page (`/settings`, `settings_pages.rs`) over HTTP, against the
//! real car, the app's simulator and the loaders the app uses at its start
//! (`robocar_config`), on a copy of the shipped `robocar.toml`: every key of every table is
//! on the page (found generically: a key added to the file is checked without changing
//! this test), a save keeps the file's comments, what the app would refuse is not written,
//! the file is downloaded, uploaded, edited as text and restored, every write keeps the
//! previous file as `robocar.toml.bak`, "Apply" engages the emergency stop and the car then
//! drives at the new limit, only the car's own page can change anything (no pairing code),
//! and music is uploaded, listed and deleted without leaving its folder.

mod common;

use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use common::*;
use robocar_audio::audio::{Audio, Voice};
use robocar_audio::settings::music::MAX_MUSIC_BYTES;
use robocar_audio::settings::{Kind, Settings};
use robocar_audio::web::{self, App, EstopTaps};
use robocar_core::car::{Car, Dirs};
use robocar_core::drive::Drive;
use robocar_core::msgs::Detections;
use robocar_core::platform::Silent;
use robocar_sim::{Hooks, SimConfig, Simulator, WithSimulator};

struct Rig {
    port: u16,
    car: Arc<Car>,
    sim: Arc<Simulator>,
    settings: Arc<Settings>,
    file: PathBuf,
    music: PathBuf,
    stop: Arc<AtomicBool>,
    _dir: TempDir,
}

impl Drop for Rig {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        self.sim.turn_off();
        self.car.shutdown();
    }
}

/// The website on the real car and the simulator (off until turned on), with the Settings
/// page on a copy of the shipped file, as `examples/web_sim.rs` runs it.
fn rig(tag: &str) -> Rig {
    let dir = TempDir::new(tag);
    let file = dir.path().join("robocar.toml");
    std::fs::write(&file, robocar_config::SHIPPED).unwrap();
    let loaded = robocar_config::load(robocar_config::SHIPPED);
    assert!(loaded.errors.is_empty(), "{:?}", loaded.errors);
    let dirs = Dirs { routes: dir.path().join("routes"), data: dir.path().join("data") };
    std::fs::create_dir_all(&dirs.routes).unwrap();
    std::fs::create_dir_all(&dirs.data).unwrap();
    let car = Car::start(loaded.core.clone(), dirs.clone(), Arc::new(Silent));
    let hooks = {
        let car = car.clone();
        Hooks { engage_estop: Box::new(move || car.set_estop(true)), field_at: Box::new(|_, _| None) }
    };
    let sim_cfg = SimConfig { start_lat: Some(32.8801), start_lon: Some(-117.2340), start_heading: Some(90.0), gps_noise: 0.5, ..SimConfig::default() };
    let sim = Simulator::new(car.clone(), sim_cfg, loaded.core.vesc.clone(), dirs.routes.clone(), hooks);
    sim.spawn();
    sim.set_real_vesc(false);
    let stop = Arc::new(AtomicBool::new(false));
    {
        let (car, sim, stop) = (car.clone(), sim.clone(), stop.clone());
        thread::spawn(move || {
            while !stop.load(Ordering::SeqCst) {
                let frame = Detections { stamp: Instant::now(), width: 640, height: 480, inference_ms: 40.0, objects: Vec::new() };
                if let Some(d) = sim.for_car(&frame) {
                    car.on_detections(&d);
                }
                thread::sleep(Duration::from_millis(100));
            }
        });
    }
    let music = dir.path().join("music");
    let audio = Arc::new(Audio::new(None, music.clone(), Voice::default(), 0.5, true, true, Box::new(SharedSynth(FakeSynth::new(SynthMode::Ok))), dir.path().join("cache")));
    let live = robocar_config::Live { car: car.clone(), audio: audio.clone(), detector: None, restart_how: "Force stop the app, then open it.".into() };
    let settings = Arc::new(Settings::new(file.clone(), robocar_config::SHIPPED.to_string(), robocar_config::SHIPPED.to_string(), Box::new(live)));
    let drive = Arc::new(WithSimulator { drive: car.clone(), sim: sim.clone() });
    let app = App { audio, drive, routes_dir: dirs.routes, estop_taps: Arc::new(EstopTaps::default()), results: Default::default(), camera: Default::default(), settings: Some(settings.clone()) };
    let port = std::net::TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
    thread::spawn(move || web::serve(app, &format!("127.0.0.1:{port}"), 2));
    for _ in 0..250 {
        if std::net::TcpStream::connect(("127.0.0.1", port)).is_ok() {
            return Rig { port, car, sim, settings, file, music, stop, _dir: dir };
        }
        thread::sleep(Duration::from_millis(20));
    }
    panic!("the test server did not start");
}

const ORIGIN: (&str, &str) = ("Origin", "http://127.0.0.1:8000");
const FORM: (&str, &str) = ("Content-Type", "application/x-www-form-urlencoded");

impl Rig {
    fn get(&self, path: &str) -> Reply {
        dechunked(raw(self.port, &request("GET", path, &[], b"")))
    }

    /// A form posted from the Settings page itself (same origin, no code of any kind).
    fn post(&self, path: &str, body: &str) -> Reply {
        raw(self.port, &request("POST", path, &[ORIGIN, FORM], body.as_bytes()))
    }

    /// Post, follow the redirect back to the page, and return the page.
    fn submit(&self, path: &str, body: &str) -> String {
        let r = self.post(path, body);
        assert_eq!(r.status, 303, "{path}: {}", r.text());
        let to = r.header("Location").unwrap().to_string();
        assert!(to.starts_with("/settings?r=1#"), "{to}");
        let page = self.get(to.split('#').next().unwrap());
        assert_eq!(page.status, 200);
        page.text()
    }

    fn multipart(&self, path: &str, parts: &[(&str, Option<&str>, &[u8])]) -> Reply {
        let boundary = "----robocar-test-boundary-7d3";
        let mut body = Vec::new();
        for (name, filename, data) in parts {
            body.extend(format!("--{boundary}\r\nContent-Disposition: form-data; name=\"{name}\"").as_bytes());
            if let Some(f) = filename {
                body.extend(format!("; filename=\"{f}\"\r\nContent-Type: application/octet-stream").as_bytes());
            }
            body.extend(b"\r\n\r\n");
            body.extend(*data);
            body.extend(b"\r\n");
        }
        body.extend(format!("--{boundary}--\r\n").as_bytes());
        let ctype = format!("multipart/form-data; boundary={boundary}");
        raw(self.port, &request("POST", path, &[ORIGIN, ("Content-Type", &ctype)], &body))
    }

    fn file_text(&self) -> String {
        std::fs::read_to_string(&self.file).unwrap()
    }

    fn backup(&self) -> PathBuf {
        self.file.with_file_name("robocar.toml.bak")
    }
}

fn unescape(s: &str) -> String {
    s.replace("&quot;", "\"").replace("&#39;", "'").replace("&lt;", "<").replace("&gt;", ">").replace("&amp;", "&")
}

fn attr(tag: &str, name: &str) -> Option<String> {
    let at = tag.find(&format!(" {name}=\""))? + name.len() + 3;
    Some(unescape(&tag[at..at + tag[at..].find('"')?]))
}

/// The fields the page's `/settings` forms would send as they are (a browser's submit with
/// nothing changed): name → (value, the element: "checkbox", "number", "text", "select",
/// "textarea"). A checkbox sends its hidden "false", then "true" if checked.
fn form_fields(page: &str) -> HashMap<String, (String, String)> {
    let mut out = HashMap::new();
    let mut rest = page;
    while let Some(i) = rest.find("<form method=\"post\" action=\"/settings\">") {
        let form = &rest[i..];
        let end = form.find("</form>").unwrap();
        let form = &form[..end];
        let mut pos = 0;
        while let Some(j) = form[pos..].find('<') {
            let start = pos + j;
            let tag_end = start + form[start..].find('>').unwrap() + 1;
            let tag = &form[start..tag_end];
            pos = tag_end;
            let Some(name) = attr(tag, "name") else { continue };
            if tag.starts_with("<input") {
                let ty = attr(tag, "type").unwrap_or_default();
                match ty.as_str() {
                    "hidden" => {
                        out.insert(name, (attr(tag, "value").unwrap_or_default(), "checkbox".into()));
                    }
                    "checkbox" if tag.contains(" checked") => {
                        out.insert(name, (attr(tag, "value").unwrap_or_default(), "checkbox".into()));
                    }
                    "checkbox" => {}
                    _ => {
                        out.insert(name, (attr(tag, "value").unwrap_or_default(), ty));
                    }
                }
            } else if tag.starts_with("<select") {
                let close = pos + form[pos..].find("</select>").unwrap();
                let options = &form[pos..close];
                let selected = options.split("<option").find(|o| o.contains(" selected>")).and_then(|o| attr(o, "value")).unwrap_or_default();
                out.insert(name, (selected, "select".into()));
            } else if tag.starts_with("<textarea") {
                let close = pos + form[pos..].find("</textarea>").unwrap();
                out.insert(name, (unescape(&form[pos..close]), "textarea".into()));
            }
        }
        rest = &rest[i + end..];
    }
    out
}

fn encode(fields: &[(String, String)]) -> String {
    fields.iter().map(|(k, v)| format!("{}={}", enc(k), enc(v))).collect::<Vec<_>>().join("&")
}

/// The whole of the page's forms as a browser would send them, with `changes`.
fn page_form(page: &str, changes: &[(&str, &str)]) -> String {
    let mut f: Vec<(String, String)> = form_fields(page).into_iter().map(|(k, (v, _))| (k, v)).collect();
    for (k, v) in changes {
        f.retain(|(name, _)| name != k);
        f.push((k.to_string(), v.to_string()));
    }
    encode(&f)
}

/// The html of one key's field.
fn field<'a>(page: &'a str, table: &str, key: &str) -> &'a str {
    let id = format!("id=\"k-f-{table}-{key}\"");
    let at = page.find(&id).unwrap_or_else(|| panic!("no field for [{table}] {key}"));
    let start = page[..at].rfind("<div").unwrap();
    let rest = &page[at..];
    let end = at + rest.find("</div></div>").map(|e| e + 12).into_iter().chain(rest.find("<div class=\"field")).min().unwrap_or(rest.len());
    &page[start..end]
}

fn shown_message(page: &str) -> String {
    let at = page.find("id=\"status\"").expect("a status line");
    let s = &page[at..];
    s[s.find('>').unwrap() + 1..s.find("</").unwrap()].to_string()
}

/// Every key of every table (the shipped file's, those only in its comments and every
/// default of the code) has an input of its type, its unit and help, its default; the
/// optional ones without a value are empty. Found from the file and the defaults alone.
#[test]
fn every_key_of_every_table_is_on_the_page() {
    let r = rig("set-keys");
    let page = r.get("/settings");
    assert_eq!(page.status, 200);
    assert!(page.header("Content-Type").unwrap().starts_with("text/html"));
    let page = page.text();
    let fields = form_fields(&page);
    let shipped: toml::Table = robocar_config::SHIPPED.parse().unwrap();
    let defaults = robocar_config::defaults();
    let mut expected: Vec<(String, String)> = Vec::new();
    for (t, keys) in shipped.iter().chain(defaults.iter()) {
        for k in keys.as_table().unwrap().keys() {
            expected.push((t.clone(), k.clone()));
        }
    }
    for (t, _, k) in r.settings.schema.keys() {
        expected.push((t.name.clone(), k.key.clone()));
    }
    expected.sort();
    expected.dedup();
    assert!(expected.len() > 100, "{}", expected.len());
    for table in shipped.keys().chain(defaults.keys()) {
        assert!(page.contains(&format!("<section id=\"t-{table}\">")), "a section for [{table}]");
        assert!(page.contains(&format!("href=\"#t-{table}\"")), "[{table}] in the page's contents");
    }
    for (t, k) in &expected {
        let name = format!("{t}.{k}");
        let (value, element) = fields.get(&name).unwrap_or_else(|| panic!("no input for [{t}] {k}"));
        let doc = r.settings.schema.key(t, k).unwrap_or_else(|| panic!("[{t}] {k} has no documentation in the shipped file"));
        let html = field(&page, t, k);
        let want = match r.settings.kind(t, doc) {
            Kind::Bool => "checkbox",
            Kind::Int | Kind::Float => "number",
            Kind::Choice(_) => "select",
            Kind::List => "textarea",
            Kind::Text | Kind::Raw => "text",
        };
        assert_eq!(element, want, "[{t}] {k}: {html}");
        if let Some(u) = &doc.unit {
            assert!(html.contains(&format!("<span class=\"unit\">{}</span>", u.replace('&', "&amp;"))), "[{t}] {k}: unit {u}: {html}");
        }
        match defaults.get(t).and_then(|d| d.get(k)) {
            Some(_) => assert!(html.contains("default "), "[{t}] {k}: {html}"),
            None => {
                assert!(html.contains("optional"), "[{t}] {k}: {html}");
                assert!(shipped.get(t).and_then(|v| v.get(k)).is_some() || value.is_empty(), "[{t}] {k} is absent: shown empty, not {value:?}");
            }
        }
        // The value shown is the one in force.
        let effective = shipped.get(t).and_then(|v| v.get(k)).or(defaults.get(t).and_then(|v| v.get(k)));
        match (effective, element.as_str()) {
            (Some(toml::Value::Boolean(b)), _) => assert_eq!(value, &b.to_string(), "[{t}] {k}"),
            (Some(toml::Value::Float(f)), _) => assert_eq!(value.parse::<f64>().unwrap() as f32, *f as f32, "[{t}] {k}"),
            (Some(toml::Value::Integer(i)), _) => assert_eq!(value.parse::<i64>().unwrap(), *i, "[{t}] {k}"),
            (Some(toml::Value::String(s)), _) => assert_eq!(value, s, "[{t}] {k}"),
            _ => {}
        }
        // Where it applies.
        let restart = html.contains("applies after the app restarts");
        assert_eq!(restart, !robocar_config::live(t, k), "[{t}] {k}");
    }
    // Every group's help, from the file's comments.
    for (t, g, _) in r.settings.schema.keys() {
        for p in &g.help {
            let first: String = p.chars().take(40).collect();
            let escaped = first.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;").replace('"', "&quot;").replace('\'', "&#39;");
            assert!(page.contains(&escaped), "[{}] help {first:?}", t.name);
        }
    }
    // An optional key without a default and absent from the file.
    let start_lat = field(&page, "simulator", "start_lat");
    assert!(start_lat.contains("value=\"\"") && start_lat.contains("optional"), "{start_lat}");
    // No script on any settings page; the main page links here.
    for path in ["/settings", "/settings?r=1", "/settings/restore?table=teleop", "/settings/restore?table=all"] {
        let p = r.get(path);
        assert_eq!(p.status, 200, "{path}");
        assert!(!p.text().contains("<script"), "{path}");
        assert!(!p.header("Content-Security-Policy").unwrap().contains("script-src"), "{path}");
    }
    assert!(r.get("/").text().contains("href=\"/settings\""));
}

/// The page's forms sent back unchanged change nothing; a change is saved in place (the
/// comments and the layout kept, the rest byte for byte), shown as changed, marked as
/// saved and not applied, and the previous file is kept as robocar.toml.bak.
#[test]
fn a_save_changes_only_what_was_changed_and_keeps_the_comments() {
    let r = rig("set-round");
    let page = r.get("/settings").text();
    let after = r.submit("/settings", &page_form(&page, &[("action", "save")]));
    assert_eq!(shown_message(&after), "Nothing changed.");
    assert_eq!(r.file_text(), robocar_config::SHIPPED, "nothing written");
    assert!(!r.backup().exists());

    let changes = [("teleop.max_speed", "0.7"), ("teleop.web_turbo", "true"), ("detector.accelerator", "cpu"), ("audio.volume", "0.35")];
    let after = r.submit("/settings", &page_form(&page, &changes));
    assert!(shown_message(&after).starts_with("Saved: "), "{}", shown_message(&after));
    let text = r.file_text();
    let file: toml::Table = text.parse().unwrap();
    assert_eq!(file["teleop"]["max_speed"].as_float(), Some(0.7));
    assert_eq!(file["teleop"]["web_turbo"].as_bool(), Some(true));
    assert_eq!(file["detector"]["accelerator"].as_str(), Some("cpu"));
    assert_eq!(file["audio"]["volume"].as_float(), Some(0.35));
    assert!(robocar_config::check(&text).is_empty());
    // Every line of the shipped file but the four is still there, in order.
    let old: Vec<&str> = robocar_config::SHIPPED.lines().collect();
    let new: Vec<&str> = text.lines().collect();
    assert_eq!(old.len(), new.len());
    let differing: Vec<(&&str, &&str)> = old.iter().zip(&new).filter(|(a, b)| a != b).collect();
    assert_eq!(differing.len(), 4, "{differing:?}");
    assert!(differing.iter().all(|(a, _)| !a.trim_start().starts_with('#')), "no comment touched: {differing:?}");
    assert_eq!(std::fs::read_to_string(r.backup()).unwrap(), robocar_config::SHIPPED, "the previous file is the .bak");
    assert!(std::fs::read_dir(r.file.parent().unwrap()).unwrap().all(|e| !e.unwrap().file_name().to_string_lossy().ends_with(".part")));

    let page = r.get("/settings").text();
    let f = field(&page, "teleop", "max_speed");
    assert!(f.contains("value=\"0.7\"") && f.contains("default 1.0 (changed)") && f.contains("saved, not applied yet"), "{f}");
    let f = field(&page, "detector", "accelerator");
    assert!(f.contains("<option value=\"cpu\" selected>") && f.contains("applies after the app restarts") && f.contains("saved: in force after a restart"), "{f}");
    assert!(page.contains("class=\"field changed\" id=\"k-f-audio-volume\""));
    // The page again, unchanged: still nothing to save (no float turned into another).
    let after = r.submit("/settings", &page_form(&page, &[]));
    assert_eq!(shown_message(&after), "Nothing changed.");
    // A second save: the .bak is the first save's file.
    r.submit("/settings", &page_form(&page, &[("teleop.max_speed", "0.8")]));
    assert_eq!(std::fs::read_to_string(r.backup()).unwrap(), text);
    // An optional key set, then emptied: absent again (a comment as shipped).
    r.submit("/settings", &page_form(&page, &[("simulator.start_lat", "32.88"), ("simulator.start_lon", "-117.23")]));
    assert_eq!(r.file_text().parse::<toml::Table>().unwrap()["simulator"]["start_lat"].as_float(), Some(32.88));
    r.submit("/settings", &page_form(&r.get("/settings").text(), &[("simulator.start_lat", ""), ("simulator.start_lon", "")]));
    assert!(r.file_text().parse::<toml::Table>().unwrap()["simulator"].get("start_lat").is_none());
}

/// What the app's loaders would refuse is not written: the page shows the problem next to
/// its key with what was typed.
#[test]
fn values_the_app_would_refuse_are_not_saved() {
    let r = rig("set-invalid");
    let page = r.get("/settings").text();
    for (key, typed) in [
        ("teleop.max_speed", "nan"),
        ("teleop.max_speed", "fast"),
        ("teleop.max_speed", "inf"),
        ("vesc.cmd_timeout", "5.0"),
        ("safety.person_radius", "-1"),
        ("detector.camera_height", "-0.2"),
        ("audio.volume", "2"),
        ("simulator.gps_noise", "500"),
        ("vesc.poll_rate", "1e999"),
    ] {
        let after = r.submit("/settings", &page_form(&page, &[(key, typed), ("teleop.max_steering", "0.3")]));
        assert!(shown_message(&after).starts_with("Not saved"), "{key} = {typed}: {}", shown_message(&after));
        let (t, k) = key.split_once('.').unwrap();
        let f = field(&after, t, k);
        assert!(f.contains("class=\"err\""), "{key} = {typed}: the problem next to the key: {f}");
        assert!(f.contains(&format!("value=\"{typed}\"")), "{key}: what was typed is kept: {f}");
        assert!(field(&after, "teleop", "max_steering").contains("value=\"0.3\""), "the other fields typed are kept");
        assert_eq!(r.file_text(), robocar_config::SHIPPED, "{key} = {typed}: nothing written");
        assert!(!r.backup().exists());
    }
    // The text editor: an unknown key, a wrong type, not TOML.
    let shipped = robocar_config::SHIPPED;
    for (text, says) in [
        (shipped.replacen("\n[teleop]\n", "\n[teleop]\nmax_sped = 1.0\n", 1), "max_sped"),
        (shipped.replacen("max_speed = 1.0", "max_speed = \"fast\"", 1), "max_speed"),
        (shipped.replacen("\n[teleop]\n", "\n[teleop\n", 1), "robocar.toml"),
        (format!("{shipped}\n[nodes]\nx = 1\n"), "nodes"),
    ] {
        let after = r.submit("/settings/text", &format!("text={}", enc(&text)));
        assert!(shown_message(&after).starts_with("Not saved"), "{says}: {}", shown_message(&after));
        assert!(after.contains("class=\"err\"") && after.contains(says), "{says}");
        // The text is back in the editor to fix.
        let editor = &after[after.find("name=\"text\"").unwrap()..];
        assert!(editor.contains(&text[..200].replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;").replace('"', "&quot;").replace('\'', "&#39;")));
        assert_eq!(r.file_text(), shipped, "{says}: nothing written");
    }
    let ok = shipped.replacen("max_speed = 1.0", "max_speed = 0.9", 1);
    let after = r.submit("/settings/text", &format!("text={}", enc(&ok)));
    assert!(shown_message(&after).starts_with("Saved the whole file"), "{}", shown_message(&after));
    assert_eq!(r.file_text(), ok);
}

/// The file is downloaded as it is, and an upload is saved only if the app can use it.
#[test]
fn the_file_is_downloaded_and_uploaded() {
    let r = rig("set-file");
    let d = r.get("/settings/robocar.toml");
    assert_eq!(d.status, 200);
    assert!(d.header("Content-Disposition").unwrap().contains("attachment"));
    assert!(d.header("Content-Type").unwrap().starts_with("text/plain"));
    assert_eq!(d.text(), robocar_config::SHIPPED);

    let mine = robocar_config::SHIPPED.replacen("max_speed = 1.0", "max_speed = 0.6", 1);
    for (data, ok) in [
        (mine.replacen("max_speed = 0.6", "max_speed = nan", 1).into_bytes(), false),
        (b"\xff\xfe not utf-8".to_vec(), false),
        (b"   \n".to_vec(), false),
        (format!("\u{feff}{mine}").into_bytes(), true),
    ] {
        let reply = r.multipart("/settings/upload", &[("file", Some("robocar.toml"), &data)]);
        assert_eq!(reply.status, 303);
        let msg = shown_message(&r.get("/settings?r=1").text());
        assert_eq!(msg.starts_with("Saved"), ok, "{msg}");
        assert_eq!(r.file_text() == mine, ok, "{msg}");
    }
    assert_eq!(r.get("/settings/robocar.toml").text(), mine);
    assert_eq!(std::fs::read_to_string(r.backup()).unwrap(), robocar_config::SHIPPED);
    // A file larger than any robocar.toml.
    let big = vec![b'#'; 600 * 1024];
    assert_eq!(r.multipart("/settings/upload", &[("file", Some("robocar.toml"), &big)]).status, 413);
    assert_eq!(r.file_text(), mine);
}

/// A phone's own robocar.toml, copied from an older APK, still has `[safety]
/// impact_accel`, a setting the car no longer has (the file is never overwritten). The app
/// loads it without a complaint and keeps the rest of `[safety]`; the page neither shows it
/// nor calls it an error; saving the form drops it (with its comment) and changes nothing
/// else; the text editor and an upload accept a file that still has it.
#[test]
fn an_old_file_with_a_retired_key_is_accepted_and_dropped_at_the_next_save() {
    let r = rig("set-retired");
    let retired = "# The phone's accelerometer: a deceleration this hard (m/s^2, over 30 ms) that the wheels\n# confirm (they lose half their speed within 0.3 s) is a collision with something the\n# camera did not see: emergency stop, said on the screen, the website and by voice.\n# Braking (at most 4 m/s^2) and bumps stay below it. 0: off.\nimpact_accel = 8.0\n";
    let stall = "# Told to drive at min_speed or more";
    assert_eq!(robocar_config::SHIPPED.matches(stall).count(), 1);
    let mine = robocar_config::SHIPPED.replacen("\ndecel = 1.0\n", "\ndecel = 1.2\n", 1).replacen("\ncone_radius = 0.2\n", "\ncone_radius = 0.25\n", 1);
    let old = mine.replacen(stall, &format!("{retired}{stall}"), 1);
    assert!(old.contains("\nimpact_accel = 8.0\n"));
    assert_eq!(robocar_config::check(&old), Vec::<String>::new());
    let loaded = robocar_config::load(&old);
    assert_eq!((loaded.core.safety.decel, loaded.core.safety.cone_radius), (1.2, 0.25), "the rest of [safety] is kept");
    std::fs::write(&r.file, &old).unwrap();

    let page = r.get("/settings").text();
    let settings = &page[..page.find("id=\"advanced\"").unwrap()];
    assert!(!settings.contains("impact_accel") && !settings.contains("which the app does not know"), "not shown, no error");
    assert!(field(&page, "safety", "decel").contains("value=\"1.2\""));

    // A save of the form: the change, and the retired key gone with its comment.
    let after = r.submit("/settings", &page_form(&page, &[("teleop.max_speed", "0.7")]));
    assert_eq!(shown_message(&after), "Saved: [teleop] max_speed. Apply to put it in force.");
    assert_eq!(r.file_text(), mine.replacen("max_speed = 1.0", "max_speed = 0.7", 1));
    assert_eq!(std::fs::read_to_string(r.backup()).unwrap(), old);
    assert!(!after[..after.find("id=\"advanced\"").unwrap()].contains("impact_accel"));

    // The whole file as text, and as an upload: saved as it is.
    let after = r.submit("/settings/text", &format!("text={}", enc(&old)));
    assert!(shown_message(&after).starts_with("Saved the whole file"), "{}", shown_message(&after));
    assert_eq!(r.file_text(), old);
    std::fs::write(&r.file, robocar_config::SHIPPED).unwrap();
    let reply = r.multipart("/settings/upload", &[("file", Some("robocar.toml"), old.as_bytes())]);
    assert_eq!(reply.status, 303);
    assert!(shown_message(&r.get("/settings?r=1").text()).starts_with("Saved"));
    assert_eq!(r.file_text(), old);
}

/// Restoring the shipped values asks first; one table, or the whole file.
#[test]
fn shipped_values_are_restored_after_a_confirmation() {
    let r = rig("set-restore");
    let page = r.get("/settings").text();
    r.submit("/settings", &page_form(&page, &[("teleop.max_speed", "0.6"), ("vesc.max_erpm", "9000"), ("safety.max_speed", "1.5")]));
    let confirm = r.get("/settings/restore?table=teleop");
    assert_eq!(confirm.status, 200);
    let c = confirm.text();
    assert!(c.contains("max_speed") && c.contains("name=\"confirm\" value=\"yes\"") && !c.contains("max_erpm"), "{c}");
    let msg = shown_message(&r.submit("/settings/restore", "table=teleop"));
    assert!(msg.contains("not confirmed"), "{msg}");
    assert_eq!(r.file_text().parse::<toml::Table>().unwrap()["teleop"]["max_speed"].as_float(), Some(0.6));
    let msg = shown_message(&r.submit("/settings/restore", "table=teleop&confirm=yes"));
    assert!(msg.starts_with("Restored the shipped [teleop]"), "{msg}");
    let file: toml::Table = r.file_text().parse().unwrap();
    assert_eq!(file["teleop"]["max_speed"].as_float(), Some(1.0));
    assert_eq!(file["vesc"]["max_erpm"].as_float().or(file["vesc"]["max_erpm"].as_integer().map(|i| i as f64)), Some(9000.0), "the other tables kept");
    assert!(r.get("/settings/restore?table=all").text().contains("vesc"));
    let msg = shown_message(&r.submit("/settings/restore", "table=all&confirm=yes"));
    assert!(msg.starts_with("Restored the shipped file"), "{msg}");
    assert_eq!(r.file_text(), robocar_config::SHIPPED);
    let msg = shown_message(&r.submit("/settings/restore", "table=nonsense&confirm=yes"));
    assert!(msg.starts_with("Not restored"), "{msg}");
}

/// Only the car's own page changes anything: another site's form (its Origin, a
/// cross-site fetch, none of the headers) and the phone by a public name (DNS rebinding)
/// are refused and nothing is written; the page itself needs no code.
#[test]
fn only_the_cars_own_page_changes_settings() {
    let r = rig("set-origin");
    let body = "teleop.max_speed=0.3";
    let paths = ["/settings", "/settings/apply", "/settings/text", "/settings/restore", "/settings/upload", "/settings/learned", "/settings/music", "/settings/music/delete"];
    for path in paths {
        for (headers, why) in [
            (vec![("Origin", "http://evil.example"), FORM], "another origin"),
            (vec![("Origin", "http://evil.example"), ("X-Car-Request", "1"), FORM], "another origin with the API header"),
            (vec![("Origin", "null"), FORM], "an opaque origin"),
            (vec![("Sec-Fetch-Site", "cross-site"), FORM], "a cross-site form"),
            (vec![("Referer", "http://evil.example/127.0.0.1:8000/"), FORM], "another site's page"),
            (vec![FORM], "no origin at all"),
            (vec![("Host", "car.evil.example:8000"), ("Origin", "http://car.evil.example:8000"), FORM], "a public name"),
        ] {
            let reply = raw(r.port, &request("POST", path, &headers, body.as_bytes()));
            assert_eq!(reply.status, 403, "{path}, {why}: {}", reply.text());
        }
    }
    for path in ["/settings", "/settings/robocar.toml", "/settings/restore?table=all"] {
        assert_eq!(raw(r.port, &request("GET", path, &[("Host", "car.evil.example:8000")], b"")).status, 403, "{path} by a public name");
    }
    assert_eq!(r.file_text(), robocar_config::SHIPPED, "nothing written");
    assert!(!r.car.snapshot().estop, "nothing applied");
    // The page: by its Origin, or Sec-Fetch-Site alone; no code, no cookie.
    assert_eq!(r.post("/settings", body).status, 303);
    assert_eq!(r.file_text().parse::<toml::Table>().unwrap()["teleop"]["max_speed"].as_float(), Some(0.3));
    let reply = raw(r.port, &request("POST", "/settings", &[("Sec-Fetch-Site", "same-origin"), FORM], b"teleop.max_speed=0.4"));
    assert_eq!(reply.status, 303);
    assert_eq!(r.file_text().parse::<toml::Table>().unwrap()["teleop"]["max_speed"].as_float(), Some(0.4));
    assert_eq!(raw(r.port, &request("PUT", "/settings", &[ORIGIN], b"")).status, 405);
}

/// Turn the simulator on and release the stop it engages; wait for its VESC.
fn simulate(r: &Rig) {
    r.sim.action("on", None).unwrap();
    assert!(wait(3.0, || r.car.vesc_connected()), "the simulated VESC is driven");
    r.car.set_estop(false);
}

fn wait(secs: f64, mut f: impl FnMut() -> bool) -> bool {
    let until = Instant::now() + Duration::from_secs_f64(secs);
    while Instant::now() < until {
        if f() {
            return true;
        }
        thread::sleep(Duration::from_millis(20));
    }
    f()
}

/// The drive page's session cookie.
fn drive_cookie(r: &Rig) -> String {
    let reply = r.get("/drive");
    assert_eq!(reply.status, 200);
    reply.header("Set-Cookie").unwrap().split(';').next().unwrap().to_string()
}

/// Full throttle from the drive page for `secs`; the simulated car's highest speed.
fn full_throttle(r: &Rig, cookie: &str, secs: f64) -> f64 {
    let until = Instant::now() + Duration::from_secs_f64(secs);
    let mut fastest = 0.0f64;
    while Instant::now() < until {
        let reply = raw(r.port, &request("POST", "/drive/command", &[ORIGIN, ("Cookie", cookie), ("Content-Type", "application/json")], br#"{"throttle":1,"steer":0}"#));
        assert_eq!(reply.status, 200, "{}", reply.text());
        fastest = fastest.max(r.sim.snapshot().speed);
        thread::sleep(Duration::from_millis(100));
    }
    assert_eq!(raw(r.port, &request("POST", "/drive/command", &[ORIGIN, ("Cookie", cookie), ("Content-Type", "application/json")], br#"{"release":true}"#)).status, 200);
    fastest
}

/// Change `[teleop] max_speed` and apply while the car drives: the emergency stop is
/// engaged first, the car stops, the new settings are in force without a restart, the stop
/// is released only after the 3 s, and the car then drives at the new limit. A key that
/// needs a restart says so.
#[test]
fn applied_settings_take_effect_in_the_simulated_car() {
    let r = rig("set-apply");
    simulate(&r);
    let cookie = drive_cookie(&r);
    let before = full_throttle(&r, &cookie, 4.0);
    assert!(before > 0.75, "at the shipped limit (1 m/s): {before}");

    let page = r.get("/settings").text();
    r.submit("/settings", &page_form(&page, &[("teleop.max_speed", "0.5"), ("camera.fps", "20")]));
    let page = r.get("/settings").text();
    assert!(page.contains("[teleop] max_speed") && page.contains("[camera] fps"), "pending, on the page");
    assert!(field(&page, "camera", "fps").contains("saved: in force after a restart"));

    // Apply while driving at full throttle.
    let (port, c2) = (r.port, cookie.clone());
    let driving = thread::spawn(move || {
        for _ in 0..20 {
            raw(port, &request("POST", "/drive/command", &[ORIGIN, ("Cookie", &c2), ("Content-Type", "application/json")], br#"{"throttle":1}"#));
            thread::sleep(Duration::from_millis(100));
        }
    });
    thread::sleep(Duration::from_millis(1000));
    assert!(r.sim.snapshot().speed > 0.5, "moving when applied: {}", r.sim.snapshot().speed);
    let after = r.submit("/settings/apply", "");
    driving.join().unwrap();
    let msg = shown_message(&after);
    assert!(msg.starts_with("Applied (in force now: the car"), "{msg}");
    assert!(msg.contains("emergency stop is engaged") && msg.contains("After the app restarts: [camera] fps"), "{msg}");
    assert!(r.car.snapshot().estop, "the emergency stop is engaged");
    assert!(r.sim.snapshot().speed.abs() < 0.06, "the car stood when the settings changed: {}", r.sim.snapshot().speed);
    let page = r.get("/settings").text();
    assert!(!field(&page, "teleop", "max_speed").contains("not applied"), "in force");
    assert!(field(&page, "camera", "fps").contains("saved: in force after a restart"), "still waiting for a restart");
    assert!(page.contains("Force stop the app, then open it."), "how to restart");

    // The stop: not released within 3 s of the tap (the page's own rule), then released.
    let release = || raw(r.port, &request("POST", "/drive", &[ORIGIN, FORM], b"action=release"));
    release();
    assert!(r.car.snapshot().estop, "not released within 3 s");
    thread::sleep(Duration::from_millis(3200));
    assert_eq!(release().status, 303);
    assert!(!r.car.snapshot().estop, "released after 3 s");
    let after = full_throttle(&r, &cookie, 4.0);
    assert!(after > 0.3 && after <= 0.56, "at the new limit (0.5 m/s): {after}");
}

/// Applying with nothing changed, and while the stop cannot be engaged: said, nothing done.
#[test]
fn apply_says_what_it_did() {
    let r = rig("set-apply-nothing");
    let msg = shown_message(&r.submit("/settings/apply", ""));
    assert!(msg.contains("nothing to change while running"), "{msg}");
    assert!(r.car.snapshot().estop, "the stop is engaged all the same");
    // Saved and applied in one go.
    let page = r.get("/settings").text();
    let msg = shown_message(&r.submit("/settings", &page_form(&page, &[("audio.volume", "0.2"), ("action", "apply")])));
    assert!(msg.starts_with("Saved: [audio] volume. Applied (in force now: the volume)"), "{msg}");
}

/// Music: uploaded into a situation's folder under a clean name, listed, deleted; nothing
/// leaves the music folder, other files are refused, and too large a file is not kept.
#[test]
fn music_is_uploaded_listed_and_deleted_within_its_folders() {
    let r = rig("set-music");
    let wav = wav_bytes(0.1);
    let reply = r.multipart("/settings/music", &[("folder", None, b"cruise"), ("file", Some("Ünïcode Sóng?.WAV"), &wav), ("file", Some("../../escape.mp3"), b"ID3 not really")]);
    assert_eq!(reply.status, 303);
    let page = r.get("/settings?r=1").text();
    let msg = shown_message(&page);
    assert!(msg.starts_with("Music saved: "), "{msg}");
    let cruise: Vec<String> = std::fs::read_dir(r.music.join("cruise")).unwrap().map(|e| e.unwrap().file_name().to_string_lossy().into_owned()).collect();
    assert_eq!(cruise.len(), 2, "{cruise:?}");
    assert!(cruise.contains(&"escape.mp3".to_string()), "the name without its path: {cruise:?}");
    assert!(cruise.iter().all(|n| !n.contains('/') && !n.contains("..") && !n.contains('?')), "{cruise:?}");
    assert!(cruise.iter().any(|n| n.to_lowercase().ends_with(".wav")));
    assert!(!r.music.parent().unwrap().join("escape.mp3").exists() && !r.music.join("escape.mp3").exists());
    for n in &cruise {
        assert!(page.contains(n.as_str()), "{n} listed");
    }

    // Refused: another kind of file, a folder that is not a situation's, an empty file.
    for (folder, name, data) in [("cruise", "setup.exe", &wav[..]), ("cruise", "song", &wav[..]), ("../routes", "a.wav", &wav[..]), ("/tmp", "a.wav", &wav[..]), ("cruise", "empty.mp3", &b""[..])] {
        r.multipart("/settings/music", &[("folder", None, folder.as_bytes()), ("file", Some(name), data)]);
        let msg = shown_message(&r.get("/settings?r=1").text());
        assert!(msg.contains("not saved") || msg.contains("Not saved"), "{folder}/{name}: {msg}");
    }
    assert_eq!(std::fs::read_dir(r.music.join("cruise")).unwrap().count(), 2);
    assert!(!r.music.parent().unwrap().join("routes").join("a.wav").exists());

    // Too large: a byte over the limit is not stored; far over it, not even read.
    let big = vec![0u8; MAX_MUSIC_BYTES as usize + 1];
    let reply = r.multipart("/settings/music", &[("folder", None, b"idle"), ("file", Some("big.mp3"), &big)]);
    assert_eq!(reply.status, 303);
    let msg = shown_message(&r.get("/settings?r=1").text());
    assert!(msg.starts_with("Music not saved") && r.get("/settings?r=1").text().contains("is larger than 30 MB"), "{msg}");
    let bigger = vec![0u8; MAX_MUSIC_BYTES as usize + 200 * 1024];
    let reply = r.multipart("/settings/music", &[("folder", None, b"idle"), ("file", Some("big.mp3"), &bigger)]);
    assert_eq!(reply.status, 413);
    assert!(!r.music.join("idle").join("big.mp3").exists());
    assert!(std::fs::read_dir(r.music.join("idle")).map_or(true, |d| d.count() == 0), "no part file left");

    // Delete: only a listed file, in its folder.
    std::fs::write(r.dir_file("keep.txt"), b"x").unwrap();
    for (folder, name) in [("cruise", "../../keep.txt"), ("..", "keep.txt"), ("cruise", "nope.mp3"), ("cruise", "")] {
        let msg = shown_message(&r.submit("/settings/music/delete", &format!("folder={}&name={}", enc(folder), enc(name))));
        assert!(msg.starts_with("Not deleted"), "{folder}/{name}: {msg}");
    }
    assert!(r.dir_file("keep.txt").exists());
    let victim = cruise[0].clone();
    let msg = shown_message(&r.submit("/settings/music/delete", &format!("folder=cruise&name={}", enc(&victim))));
    assert_eq!(msg, format!("Deleted {victim}."));
    assert!(!r.music.join("cruise").join(&victim).exists());
    // The top folder (any situation).
    r.multipart("/settings/music", &[("folder", None, b""), ("file", Some("any.ogg"), b"OggS....")]);
    assert!(r.music.join("any.ogg").exists());
}

impl Rig {
    /// A file next to the music folder.
    fn dir_file(&self, name: &str) -> PathBuf {
        self.music.parent().unwrap().join(name)
    }
}

/// A reply sent in chunks (a large page), put back together.
fn dechunked(mut r: Reply) -> Reply {
    if !r.header("Transfer-Encoding").is_some_and(|t| t.eq_ignore_ascii_case("chunked")) {
        return r;
    }
    let mut out = Vec::new();
    let mut rest = &r.body[..];
    loop {
        let line_end = rest.windows(2).position(|w| w == b"\r\n").expect("a chunk size");
        let size = usize::from_str_radix(String::from_utf8_lossy(&rest[..line_end]).split(';').next().unwrap().trim(), 16).expect("a hex chunk size");
        rest = &rest[line_end + 2..];
        if size == 0 {
            break;
        }
        out.extend_from_slice(&rest[..size]);
        rest = &rest[size + 2..];
    }
    r.body = out;
    r
}

/// The headlight's keys apply while running (the rest of `[camera]` waits for a restart):
/// a new `torch` switches it now, new thresholds alone keep the switch as it was turned.
#[test]
fn the_headlight_keys_apply_while_running() {
    use robocar_core::headlight::TorchMode;
    let r = rig("set-headlight");
    let page = r.get("/settings").text();
    for key in ["torch", "torch_on_lux", "torch_off_lux"] {
        assert!(!field(&page, "camera", key).contains("applies after the app restarts"), "[camera] {key}: {}", field(&page, "camera", key));
    }
    assert!(field(&page, "camera", "fps").contains("applies after the app restarts"));
    assert_eq!(r.car.headlight().mode(), TorchMode::Auto, "the shipped start mode");

    let msg = shown_message(&r.submit("/settings", &page_form(&page, &[("camera.torch", "on"), ("action", "apply")])));
    assert!(msg.starts_with("Saved: [camera] torch. Applied (in force now: the headlight)"), "{msg}");
    assert_eq!(r.car.headlight().mode(), TorchMode::On);
    assert!(r.file_text().contains("torch = \"on\""));

    // Switched while running (the website, the controller), then only a threshold changes:
    // the switch stays where it was turned.
    assert!(r.car.set_headlight(TorchMode::Off).mode == TorchMode::Off);
    let page = r.get("/settings").text();
    let msg = shown_message(&r.submit("/settings", &page_form(&page, &[("camera.torch_on_lux", "8"), ("action", "apply")])));
    assert!(msg.contains("the headlight"), "{msg}");
    assert_eq!(r.car.headlight().mode(), TorchMode::Off);
    assert_eq!(r.car.headlight().settings().0.on_lux, 8.0);
    // A restart-only key alone does not touch it.
    let page = r.get("/settings").text();
    let msg = shown_message(&r.submit("/settings", &page_form(&page, &[("camera.fps", "20"), ("action", "apply")])));
    assert!(!msg.contains("the headlight") && msg.contains("After the app restarts: [camera] fps"), "{msg}");
    assert_eq!(r.car.headlight().mode(), TorchMode::Off);
}

/// `[safety] people` and `cones`: each a select of its choices (read from the shipped
/// file's comment above it), in force at "Apply" without a restart (the screen, the main
/// page and `/api/status` then say what is off, and the car says it), and a word that is
/// not one of them is refused, naming the key.
#[test]
fn the_people_and_cones_choices_apply_live() {
    let r = rig("set-people");
    let page = r.get("/settings").text();
    let fields = form_fields(&page);
    for (key, choices, shipped) in [("people", &["stop", "around", "obstacle", "ignore"][..], "stop"), ("cones", &["around", "obstacle", "ignore"][..], "around")] {
        let f = field(&page, "safety", key);
        assert_eq!(fields[&format!("safety.{key}")], (shipped.to_string(), "select".to_string()), "[safety] {key}: {f}");
        let options = f.matches("<option").count();
        assert_eq!(options, choices.len(), "[safety] {key}: {f}");
        for c in choices {
            assert!(f.contains(&format!("value=\"{c}\"")), "[safety] {key}: no {c}: {f}");
        }
        assert!(!f.contains("applies after the app restarts"), "[safety] {key} applies live: {f}");
        assert!(robocar_config::live("safety", key));
    }
    assert!(r.car.snapshot().protections_off.is_empty());

    // A word that is not one of the choices: from the form and from the text editor.
    let after = r.submit("/settings", &page_form(&page, &[("safety.people", "walk")]));
    assert!(shown_message(&after).starts_with("Not saved"), "{}", shown_message(&after));
    assert!(field(&after, "safety", "people").contains("class=\"err\""));
    let text = robocar_config::SHIPPED.replacen("cones = \"around\"", "cones = \"maybe\"", 1);
    let after = r.submit("/settings/text", &format!("text={}", enc(&text)));
    assert!(shown_message(&after).starts_with("Not saved") && after.contains("[safety] cones"), "{}", shown_message(&after));
    assert_eq!(r.file_text(), robocar_config::SHIPPED, "nothing written");
    assert!(robocar_config::check(&text).iter().any(|e| e.contains("[safety] cones") && e.contains("maybe")), "{:?}", robocar_config::check(&text));

    // Saved and applied in one go: in force now, and shown everywhere.
    let msg = shown_message(&r.submit("/settings", &page_form(&page, &[("safety.people", "obstacle"), ("safety.cones", "ignore"), ("action", "apply")])));
    assert!(msg.contains("[safety] people") && msg.contains("[safety] cones") && msg.contains("Applied (in force now: the car"), "{msg}");
    assert!(r.file_text().contains("people = \"obstacle\"") && r.file_text().contains("cones = \"ignore\""));
    let off = ["NOT stopping for people: only braking before contact", "IGNORING traffic cones: the car drives into them"];
    assert_eq!(r.car.snapshot().protections_off, off);
    let screen = r.car.screen_lines();
    for l in off {
        assert!(screen.contains(&format!("!{l}")), "the screen: {screen:?}");
    }
    let status: serde_json::Value = serde_json::from_str(&r.get("/api/status").text()).unwrap();
    assert_eq!(status["drive"]["protections_off"], serde_json::json!(off));
    let main = r.get("/").text();
    assert!(off.iter().all(|l| main.contains(l)), "the main page says it");
    assert!(wait(2.0, || r.car.snapshot().alert == "Warning: ignoring traffic cones. The car will drive into them."), "said: {}", r.car.snapshot().alert);

    // And back: nothing is off.
    let page = r.get("/settings").text();
    let msg = shown_message(&r.submit("/settings", &page_form(&page, &[("safety.people", "stop"), ("safety.cones", "around"), ("action", "apply")])));
    assert!(msg.contains("Applied"), "{msg}");
    assert!(r.car.snapshot().protections_off.is_empty() && !r.car.screen_lines().iter().any(|l| l.contains("stopping for people")));
    assert!(!r.get("/").text().contains("NOT stopping"));
}
