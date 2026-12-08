//! Phone website: a script-free HTML page plus a JSON API. It asks for no password:
//! anyone who can reach port 8000 can use it, the emergency stop and the route controls
//! included. Only the car's own page (or a client that sends `X-Car-Request: 1`) can
//! post to it, so a web page from elsewhere open on the phone cannot; the one exception
//! is engaging the emergency stop, which anyone may do.
//!
//! Ported from github.com/ebeutz/Autonomous-Robocar-Sound (src/web.rs) and extended with
//! driving: the emergency stop, starting / pausing / stopping a route, uploading routes
//! drawn in Google Maps (KML, GPX, GeoJSON, a directions link or coordinates), recording
//! a route while driving, a live route map, what the camera sees, and the situation
//! music and announcement switches.
//!
//! Every page action is a plain form post that redirects back to the page (no
//! JavaScript), so it works on any phone browser.

use std::collections::HashMap;
use std::error::Error;
use std::fmt::Write as _;
use std::io::Read;
use std::net::IpAddr;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use robocar_autonomy::codes::{nav as nav_mode, safety as safety_state};
use robocar_autonomy::geo::{LatLon, LocalFrame};
use robocar_autonomy::route::{self, Route, REVERSED_SUFFIX};
use serde_json::{json, Value};
use tiny_http::{Header, Method, Request, Response, Server};
/// Limits on what one client can hold of the server (time, connections); see [`serve_with_limits`].
pub use tiny_http::Limits as ServerLimits;

use crate::audio::{Audio, Outcome, Status};
use crate::camera::{self, CameraFeed, Overlay};
use robocar_core::drive::{Drive, DriveSnapshot, SimSnapshot};
use robocar_core::headlight::{HeadlightView, Lamp, TorchMode};
use robocar_core::lidar::LidarView;

/// The Settings page (`/settings`): robocar.toml, the music files, the learnt values.
mod settings_pages;

const MAX_BODY_BYTES: u64 = 16 * 1024;
const MAX_UPLOAD_BYTES: u64 = 4 * 1024 * 1024;
/// Requests announcing a larger body than this are refused unread (see `App::handle`).
/// Well above the largest upload accepted, far below the memory of any phone.
const MAX_ANNOUNCED_BODY: usize = 64 * 1024 * 1024;
const PAGE_TEMPLATE: &str = include_str!("index.html");
const PAGE_CSP: &str = "default-src 'none'; style-src 'unsafe-inline'; img-src 'self' data:; form-action 'self'; frame-ancestors 'none'; base-uri 'none'";
const ROUTE_EXTENSIONS: [&str; 7] = ["gpx", "kml", "geojson", "json", "csv", "txt", "url"];
/// Words the navigator reads as a command after "record" (`robocar_autonomy::commands`).
const RESERVED_RECORD_NAMES: [&str; 4] = ["stop", "save", "cancel", "mark"];
/// How long a switch of the headlight waits for the camera to apply it (it looks four
/// times a second) before the page is shown anyway.
const HEADLIGHT_WAIT: Duration = Duration::from_millis(1200);

/// Results of driving actions, shown on the page after the redirect.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DriveOutcome {
    Sent,
    EStopOn,
    EStopOff,
    RouteSaved,
    RouteDeleted,
    RouteInvalid,
    BadName,
    UnknownRoute,
    BadRequest,
    Failed,
    Recalibrating,
    ReleaseTooSoon,
    /// The simulator is on (the emergency stop engaged by it).
    SimOn,
    /// The simulator is off (the emergency stop engaged by it).
    SimOff,
    /// Asked to turn it on or off, it already was.
    SimUnchanged,
    /// The simulator did something else it was asked: the virtual obstacles (what, in its
    /// note).
    Simulated,
    /// It did not (why, in its note).
    SimRefused,
    /// The headlight's switch was turned (what it is now, in its note).
    Headlight,
}

impl DriveOutcome {
    const ALL: [DriveOutcome; 18] = [
        DriveOutcome::Sent,
        DriveOutcome::EStopOn,
        DriveOutcome::EStopOff,
        DriveOutcome::RouteSaved,
        DriveOutcome::RouteDeleted,
        DriveOutcome::RouteInvalid,
        DriveOutcome::BadName,
        DriveOutcome::UnknownRoute,
        DriveOutcome::BadRequest,
        DriveOutcome::Failed,
        DriveOutcome::Recalibrating,
        DriveOutcome::ReleaseTooSoon,
        DriveOutcome::SimOn,
        DriveOutcome::SimOff,
        DriveOutcome::SimUnchanged,
        DriveOutcome::Simulated,
        DriveOutcome::SimRefused,
        DriveOutcome::Headlight,
    ];

    pub fn code(self) -> &'static str {
        match self {
            DriveOutcome::Sent => "sent",
            DriveOutcome::EStopOn => "estop",
            DriveOutcome::EStopOff => "released",
            DriveOutcome::RouteSaved => "saved",
            DriveOutcome::RouteDeleted => "deleted",
            DriveOutcome::RouteInvalid => "bad-route",
            DriveOutcome::BadName => "bad-name",
            DriveOutcome::UnknownRoute => "no-route",
            DriveOutcome::BadRequest => "bad-request",
            DriveOutcome::Failed => "failed",
            DriveOutcome::Recalibrating => "recalibrating",
            DriveOutcome::ReleaseTooSoon => "wait",
            DriveOutcome::SimOn => "sim-on",
            DriveOutcome::SimOff => "sim-off",
            DriveOutcome::SimUnchanged => "sim-unchanged",
            DriveOutcome::Simulated => "sim",
            DriveOutcome::SimRefused => "sim-refused",
            DriveOutcome::Headlight => "headlight",
        }
    }

    pub fn from_code(code: &str) -> Option<DriveOutcome> {
        DriveOutcome::ALL.into_iter().find(|o| o.code() == code)
    }

    pub fn message(self) -> &'static str {
        match self {
            DriveOutcome::Sent => "Command sent to the car (its answer is under Driving)",
            DriveOutcome::EStopOn => "EMERGENCY STOP engaged",
            DriveOutcome::EStopOff => "Emergency stop released",
            DriveOutcome::RouteSaved => "Route saved",
            DriveOutcome::RouteDeleted => "Route deleted",
            DriveOutcome::RouteInvalid => "Could not read a route from that file or text",
            DriveOutcome::BadName => "Give the route a name (letters, digits, - and _)",
            DriveOutcome::UnknownRoute => "No such route",
            DriveOutcome::BadRequest => "Invalid request",
            DriveOutcome::Failed => "The car did not take the command",
            DriveOutcome::Recalibrating => "Camera calibration restarted",
            DriveOutcome::ReleaseTooSoon => "EMERGENCY STOP still engaged: wait 3 seconds after the last tap, then release it",
            DriveOutcome::SimOn => "Simulator on: emergency stop engaged (release it to drive the simulated car)",
            DriveOutcome::SimOff => "Simulator off: emergency stop engaged",
            DriveOutcome::SimUnchanged => "Simulator: nothing changed (it already was on, or off, as asked)",
            DriveOutcome::Simulated => "Simulator: virtual obstacles changed (see the map in the Simulator section)",
            DriveOutcome::SimRefused => "The simulator did not do that: see why in the Simulator section",
            DriveOutcome::Headlight => "Headlight",
        }
    }

    fn http_status(self) -> u16 {
        match self {
            DriveOutcome::Sent | DriveOutcome::EStopOn | DriveOutcome::EStopOff | DriveOutcome::RouteSaved | DriveOutcome::RouteDeleted | DriveOutcome::Recalibrating | DriveOutcome::SimOn | DriveOutcome::SimOff | DriveOutcome::SimUnchanged | DriveOutcome::Simulated | DriveOutcome::Headlight => 200,
            DriveOutcome::UnknownRoute => 404,
            DriveOutcome::ReleaseTooSoon | DriveOutcome::SimRefused => 409,
            DriveOutcome::Failed => 500,
            _ => 400,
        }
    }
}

/// A release of the emergency stop is refused this long after the last tap on either
/// emergency stop button.
pub const ESTOP_RELEASE_HOLD: Duration = Duration::from_secs(3);

/// Keeps a hurried second tap from undoing the emergency stop. Once the stop is engaged
/// the page comes back with "Release emergency stop" where the stop button was, so
/// someone tapping the stop twice (or hammering it) would release it again. A release
/// only goes through after `ESTOP_RELEASE_HOLD` without a tap on either button; a
/// refused release counts as a tap.
#[derive(Debug, Default)]
pub struct EstopTaps(Mutex<Option<Instant>>);

impl EstopTaps {
    pub fn engaged(&self, now: Instant) {
        *self.0.lock().unwrap_or_else(|p| p.into_inner()) = Some(now);
    }

    pub fn may_release(&self, now: Instant) -> bool {
        let mut last = self.0.lock().unwrap_or_else(|p| p.into_inner());
        if last.is_some_and(|t| now.saturating_duration_since(t) < ESTOP_RELEASE_HOLD) {
            *last = Some(now);
            return false;
        }
        true
    }

    /// A tap that engages: noted, and `engage` run while no release is between its check
    /// and its effect (see `release_with`).
    pub fn engage_with<T>(&self, now: Instant, engage: impl FnOnce() -> T) -> T {
        let mut last = self.0.lock().unwrap_or_else(|p| p.into_inner());
        *last = Some(now);
        engage()
    }

    /// A tap that releases: `release` runs only if allowed, and under the same lock as the
    /// check. With the check and the release apart, an emergency stop tapped (by someone
    /// else, on another phone) between them was undone by the release that followed it,
    /// while that person's page said "EMERGENCY STOP engaged". None: refused (a tap).
    pub fn release_with<T>(&self, now: Instant, release: impl FnOnce() -> T) -> Option<T> {
        let mut last = self.0.lock().unwrap_or_else(|p| p.into_inner());
        if last.is_some_and(|t| now.saturating_duration_since(t) < ESTOP_RELEASE_HOLD) {
            *last = Some(now);
            return None;
        }
        Some(release())
    }
}

/// How long the page shows what came of a client's last form (and keeps the route text
/// it could not read).
const RESULT_KEPT: Duration = Duration::from_secs(10 * 60);
/// Clients whose last result is kept at once; past that the oldest is forgotten.
const RESULT_CLIENTS: usize = 64;
/// Pasted route text longer than this is not kept for the form.
const DRAFT_MAX_BYTES: usize = 64 * 1024;

/// The result of a form, as its redirect names it ("?d=saved").
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Code {
    Audio(Outcome),
    Drive(DriveOutcome),
}

impl Code {
    /// The result named by a redirect's Location ("/?d=saved#routes").
    fn of_location(location: &str) -> Option<Code> {
        let query = location.strip_prefix("/?")?.split('#').next()?;
        let drive = form_field(query, "d").and_then(|c| DriveOutcome::from_code(&c)).map(Code::Drive);
        drive.or_else(|| form_field(query, "r").and_then(|c| Outcome::from_code(&c)).map(Code::Audio))
    }
}

/// More of a result than its code: why a route was refused, and the name and the pasted
/// text that were sent, to fill the form in again.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Note {
    pub why: String,
    pub name: String,
    pub text: String,
}

impl Note {
    /// A route refused for `why`: the name and the pasted text go back into the form.
    fn refused(why: String, name: Option<&str>, pasted: Option<&str>) -> Note {
        let mut note = Note { why, name: name.unwrap_or_default().chars().take(256).collect(), text: String::new() };
        match pasted {
            Some(t) if t.len() > DRAFT_MAX_BYTES => note.why.push_str(" (the text was too long to keep here: fix it where it came from)"),
            Some(t) => note.text = t.to_owned(),
            None => {}
        }
        note
    }
}

/// What came of each client's last form, by the client's address. The page shows a result
/// only when it is this record's: a link with "?d=released" in it, sent by anyone, used to
/// say "Emergency stop released" whatever the stop was doing. And the text of a route that
/// could not be read is kept here, for the form, instead of in the redirect (it may be
/// long) or nowhere (it used to be lost with the error).
#[derive(Debug, Default)]
pub struct Results(Mutex<HashMap<IpAddr, (Instant, Code, Note)>>);

impl Results {
    fn record(&self, client: IpAddr, now: Instant, code: Code, note: Note) {
        let mut all = self.0.lock().unwrap_or_else(|p| p.into_inner());
        all.retain(|_, (t, ..)| now.saturating_duration_since(*t) < RESULT_KEPT);
        if !all.contains_key(&client) && all.len() >= RESULT_CLIENTS {
            if let Some(oldest) = all.iter().min_by_key(|(_, (t, ..))| *t).map(|(c, _)| *c) {
                all.remove(&oldest);
            }
        }
        all.insert(client, (now, code, note));
    }

    /// The client's last result, if it is one of `asked` and recent.
    fn shown(&self, client: IpAddr, now: Instant, asked: &[Code]) -> Option<(Code, Note)> {
        let all = self.0.lock().unwrap_or_else(|p| p.into_inner());
        let (t, code, note) = all.get(&client)?;
        (now.saturating_duration_since(*t) < RESULT_KEPT && asked.contains(code)).then(|| (*code, note.clone()))
    }
}

pub struct App {
    pub audio: Arc<Audio>,
    pub drive: Arc<dyn Drive>,
    pub routes_dir: PathBuf,
    /// Shared with the phone's own screen, so a tap on either holds back a release on both.
    pub estop_taps: Arc<EstopTaps>,
    /// What came of each client's last form (`Default::default()` to start with none).
    pub results: Results,
    /// The live camera view (`camera.rs`); `Default::default()`: on, with no camera.
    pub camera: Arc<CameraFeed>,
    /// The Settings page's file and the app's loaders (`crate::settings`);
    /// `Default::default()`: none (the page says so).
    pub settings: Option<Arc<crate::settings::Settings>>,
}

/// Serve requests on `addr`, taking them off the listener with `workers` threads. Blocks
/// forever.
///
/// Every request is answered on a thread of its own. Reading a request body can block
/// for as long as the client likes (a route upload over bad Wi-Fi, or anyone on the
/// network announcing a body and never sending it), and with a fixed
/// set of threads a handful of those held up every other request, the emergency stop
/// included.
pub fn serve(app: App, addr: &str, workers: usize) -> Result<(), Box<dyn Error + Send + Sync>> {
    serve_with_limits(app, addr, workers, ServerLimits::default())
}

/// [`serve`] with other limits than the default ones on what one client can hold of the
/// server: a client that sends or reads nothing for 20 s, or takes more than 15 s over a
/// request's head, is disconnected, and one address may hold 64 connections at once.
/// Without them a client on the network could hold a thread and a socket for good with
/// each connection it opened (and kept idle, or fed a byte at a time), until the app ran
/// out of either and the website, the emergency stop included, stopped answering.
pub fn serve_with_limits(app: App, addr: &str, workers: usize, limits: ServerLimits) -> Result<(), Box<dyn Error + Send + Sync>> {
    let server = Arc::new(Server::http_limited(addr, limits)?);
    let app = Arc::new(app);
    let handles: Vec<_> = (0..workers.max(1))
        .map(|_| {
            let server = Arc::clone(&server);
            let app = Arc::clone(&app);
            thread::spawn(move || {
                for request in server.incoming_requests() {
                    let app = Arc::clone(&app);
                    // If no thread can be started the request is dropped, which answers 500.
                    if let Err(e) = thread::Builder::new().name("web-request".into()).spawn(move || app.handle(request)) {
                        log::error!("website: cannot start a thread for a request: {e}");
                    }
                }
            })
        })
        .collect();
    for handle in handles {
        let _ = handle.join();
    }
    Ok(())
}

type Reply = Response<std::io::Cursor<Vec<u8>>>;

fn header(name: &str, value: &str) -> Header {
    Header::from_bytes(name, value).expect("static header is valid")
}

fn text(status: u16, body: &str) -> Reply {
    Response::from_string(body)
        .with_status_code(status)
        .with_header(header("Content-Type", "text/plain; charset=utf-8"))
        .with_header(header("X-Content-Type-Options", "nosniff"))
}

fn json_reply(status: u16, body: &Value) -> Reply {
    Response::from_string(body.to_string())
        .with_status_code(status)
        .with_header(header("Content-Type", "application/json"))
        .with_header(header("Cache-Control", "no-store"))
        .with_header(header("X-Content-Type-Options", "nosniff"))
}

fn outcome_json(outcome: Outcome) -> Reply {
    match outcome {
        Outcome::Accepted => json_reply(200, &json!({ "ok": true })),
        other => json_reply(other.http_status(), &json!({ "error": other.message() })),
    }
}

fn drive_json(outcome: DriveOutcome) -> Reply {
    let status = outcome.http_status();
    if status == 200 {
        json_reply(200, &json!({ "ok": true, "result": outcome.message() }))
    } else {
        json_reply(status, &json!({ "error": outcome.message() }))
    }
}

fn redirect(query: &str, anchor: &str) -> Reply {
    Response::from_string("").with_status_code(303).with_header(header("Location", &format!("/?{query}#{anchor}")))
}

fn redirect_audio(outcome: Outcome, anchor: &str) -> Reply {
    redirect(&format!("r={}", outcome.code()), anchor)
}

fn redirect_drive(outcome: DriveOutcome, anchor: &str) -> Reply {
    redirect(&format!("d={}", outcome.code()), anchor)
}

fn request_header<'a>(request: &'a Request, name: &'static str) -> Option<&'a str> {
    request.headers().iter().find(|h| h.field.equiv(name)).map(|h| h.value.as_str())
}

/// True if the request is a form submission from this server's own page.
fn same_origin(request: &Request) -> bool {
    let Some(host) = request_header(request, "Host") else {
        return false;
    };
    let from_this_host = |url: &str| {
        let rest = url.strip_prefix("http://").or_else(|| url.strip_prefix("https://"));
        rest.is_some_and(|rest| rest == host || rest.strip_prefix(host).is_some_and(|p| p.starts_with('/')))
    };
    if let Some(origin) = request_header(request, "Origin") {
        return from_this_host(origin);
    }
    if let Some(site) = request_header(request, "Sec-Fetch-Site") {
        return site == "same-origin";
    }
    request_header(request, "Referer").is_some_and(from_this_host)
}

/// Whether a Host header names the phone in a way no web site elsewhere can: an IP address,
/// `localhost`, a name without a dot or a name under a suffix only the local network
/// resolves. A site whose public DNS name an attacker points at the phone's address (DNS
/// rebinding) is the same origin as the phone to the browser: it could read the status
/// (where the car is) and post with a matching Origin. Its requests name its own domain.
pub(crate) fn local_host(host: &str) -> bool {
    if host.starts_with('[') {
        return true; // An IPv6 literal.
    }
    let name = host.rsplit_once(':').map_or(host, |(name, port)| if port.bytes().all(|b| b.is_ascii_digit()) { name } else { host });
    let name = name.trim_end_matches('.').to_ascii_lowercase();
    const LOCAL_SUFFIXES: [&str; 7] = [".local", ".lan", ".home", ".internal", ".localdomain", ".home.arpa", ".localhost"];
    name.parse::<std::net::Ipv4Addr>().is_ok() || !name.contains('.') || LOCAL_SUFFIXES.iter().any(|s| name.ends_with(s))
}

/// A body that cannot be used whole.
enum BodyError {
    /// Longer than the limit. It used to be cut at the limit and the rest used: a route
    /// or a coordinate cut in the middle read as a shorter one.
    TooLarge,
    /// Shorter than announced (the client hung up): half a route is not the route.
    Incomplete,
}

impl BodyError {
    fn reply(self) -> Reply {
        match self {
            BodyError::TooLarge => text(413, "Request body too large"),
            BodyError::Incomplete => text(400, "Incomplete request body"),
        }
    }
}

fn read_bytes(request: &mut Request, limit: u64) -> Result<Vec<u8>, BodyError> {
    let announced = request.body_length().map(|n| n as u64);
    if announced.is_some_and(|n| n > limit) {
        return Err(BodyError::TooLarge);
    }
    let mut body = Vec::new();
    let read = request.as_reader().take(limit + 1).read_to_end(&mut body);
    if body.len() as u64 > limit {
        return Err(BodyError::TooLarge);
    }
    if read.is_err() || announced.is_some_and(|n| (body.len() as u64) < n) {
        return Err(BodyError::Incomplete);
    }
    Ok(body)
}

/// A form or JSON body as text; not UTF-8 reads as empty (and so as invalid).
fn read_body(request: &mut Request) -> Result<String, BodyError> {
    Ok(String::from_utf8(read_bytes(request, MAX_BODY_BYTES)?).unwrap_or_default())
}

fn form_field(body: &str, name: &str) -> Option<String> {
    form_urlencoded::parse(body.as_bytes()).find(|(key, _)| key == name).map(|(_, value)| value.into_owned())
}

/// One part of a multipart/form-data body.
#[derive(Debug, PartialEq)]
pub struct Part {
    pub name: String,
    pub filename: Option<String>,
    pub data: Vec<u8>,
}

fn find(hay: &[u8], needle: &[u8], from: usize) -> Option<usize> {
    if needle.is_empty() || hay.len() < needle.len() {
        return None;
    }
    (from..=hay.len() - needle.len()).find(|&i| &hay[i..i + needle.len()] == needle)
}

/// Split a multipart/form-data body (RFC 7578) into its parts.
pub fn parse_multipart(body: &[u8], boundary: &str) -> Vec<Part> {
    let delim = format!("--{boundary}").into_bytes();
    let mut parts = Vec::new();
    let Some(mut pos) = find(body, &delim, 0) else {
        return parts;
    };
    loop {
        pos += delim.len();
        if body[pos..].starts_with(b"--") {
            break;
        }
        // Skip the CRLF after the delimiter.
        if body[pos..].starts_with(b"\r\n") {
            pos += 2;
        }
        let Some(head_end) = find(body, b"\r\n\r\n", pos) else { break };
        let head = String::from_utf8_lossy(&body[pos..head_end]).into_owned();
        let data_start = head_end + 4;
        let mut next_delim = b"\r\n".to_vec();
        next_delim.extend_from_slice(&delim);
        let Some(data_end) = find(body, &next_delim, data_start) else { break };
        let mut name = String::new();
        let mut filename = None;
        for line in head.split("\r\n") {
            if !line.to_ascii_lowercase().starts_with("content-disposition:") {
                continue;
            }
            for param in line.split(';').skip(1) {
                if let Some((k, v)) = param.trim().split_once('=') {
                    let v = v.trim().trim_matches('"').to_string();
                    match k.trim() {
                        "name" => name = v,
                        "filename" => filename = Some(v),
                        _ => {}
                    }
                }
            }
        }
        parts.push(Part { name, filename, data: body[data_start..data_end].to_vec() });
        pos = data_end + 2;
    }
    parts
}

pub(crate) fn escape_html(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    for c in text.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&#39;"),
            c => out.push(c),
        }
    }
    out
}

/// Replace `{{key}}` placeholders in one pass, so substituted text is never re-expanded.
pub(crate) fn fill_template(template: &str, values: &[(&str, &str)]) -> String {
    let mut out = String::with_capacity(template.len() * 2);
    let mut rest = template;
    while let Some(start) = rest.find("{{") {
        out.push_str(&rest[..start]);
        let after = &rest[start + 2..];
        match after.find("}}") {
            Some(end) => {
                let key = &after[..end];
                match values.iter().find(|(k, _)| *k == key) {
                    Some((_, value)) => out.push_str(value),
                    None => out.push_str(&rest[start..start + 2 + end + 2]),
                }
                rest = &after[end + 2..];
            }
            None => {
                out.push_str(&rest[start..]);
                rest = "";
            }
        }
    }
    out.push_str(rest);
    out
}

/// Route names (file stems) in the routes directory, sorted, without duplicates: "Loop"
/// and "loop" are one route (they are one file on the phone's shared storage), and so are
/// a name in composed and in decomposed Unicode (a file named on a Mac).
pub fn list_routes(dir: &Path) -> Vec<String> {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return Vec::new();
    };
    let mut names: Vec<String> = entries
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.is_file())
        .filter(|p| p.extension().and_then(|e| e.to_str()).is_some_and(|e| ROUTE_EXTENSIONS.contains(&e.to_ascii_lowercase().as_str())))
        .filter_map(|p| p.file_stem().and_then(|s| s.to_str()).map(str::to_string))
        .filter_map(|s| route::sanitize_name(&s).filter(|n| route::same_name(n, &s)))
        .collect();
    names.sort();
    let mut unique: Vec<String> = Vec::with_capacity(names.len());
    for n in names {
        if !unique.iter().any(|u| route::same_name(u, &n)) {
            unique.push(n);
        }
    }
    unique
}

/// The files of the route `name` (so also "Campus.KML", copied to the phone by hand), in
/// the order the navigator looks for a route file. The first one is the route the
/// navigator drives.
///
/// The navigator (`robocar_core::navigator::route_file`) takes any file with that stem,
/// whatever its extension, so this does too: with only route extensions, a "loop.bak" (or
/// "loop" without one) left in the folder was driven as "loop" after the page had
/// replaced or deleted the route of that name, while the page showed the upload.
fn route_files(dir: &Path, name: &str) -> Vec<PathBuf> {
    let (Some(stem), Ok(entries)) = (route::sanitize_name(name), std::fs::read_dir(dir)) else {
        return Vec::new();
    };
    // Whatever the letter case and Unicode form, as the navigator (`route::same_name`).
    let mut found: Vec<PathBuf> = entries.flatten().map(|e| e.path()).filter(|p| p.is_file() && p.file_stem().and_then(|s| s.to_str()).is_some_and(|s| route::same_name(s, &stem))).collect();
    found.sort();
    found
}

fn route_path(dir: &Path, name: &str) -> Option<PathBuf> {
    route_files(dir, name).into_iter().next()
}

pub fn load_route(dir: &Path, name: &str) -> Option<Route> {
    let path = route_path(dir, name)?;
    let text = std::fs::read_to_string(path).ok()?;
    route::parse(&text, name).ok()
}

/// The route the navigator reports by `name`: a stored one, or a stored one driven
/// backwards ("loop (reversed)" after "Drive the route back to its start").
fn load_named_route(dir: &Path, name: &str) -> Option<Route> {
    match name.strip_suffix(REVERSED_SUFFIX) {
        Some(forward) => load_named_route(dir, forward).map(|r| r.reversed()),
        None => load_route(dir, name),
    }
}

/// Parse `text` as a route and store it as `<dir>/<name>.gpx`, replacing any route of
/// that name. The name comes from `name`, else the file name, else the route itself.
pub fn save_route(dir: &Path, name: Option<&str>, filename: Option<&str>, text: &str) -> Result<Route, DriveOutcome> {
    store_route(dir, name, filename, text).map_err(|(outcome, _)| outcome)
}

/// [`save_route`], with why it failed (the line or point that is wrong, for one).
fn store_route(dir: &Path, name: Option<&str>, filename: Option<&str>, text: &str) -> Result<Route, (DriveOutcome, String)> {
    // Some browsers send the whole path of the file, a Windows one with backslashes.
    let base = filename.map(|f| f.rsplit(['/', '\\']).next().unwrap_or(f));
    let fallback = base.and_then(|f| Path::new(f).file_stem()).and_then(|s| s.to_str()).unwrap_or("route");
    let mut r = route::parse(text, fallback).map_err(|e| {
        log::warn!("route upload rejected: {e}");
        let why = match base {
            Some(file) => format!("{file}: {e}"),
            None => e,
        };
        (DriveOutcome::RouteInvalid, why)
    })?;
    let wanted = name.filter(|n| !n.trim().is_empty()).map(str::to_string).or_else(|| filename.map(|_| fallback.to_string())).unwrap_or_else(|| r.name.clone());
    let stem = route::sanitize_name(&wanted).ok_or_else(|| (DriveOutcome::BadName, "that name has no letter or digit to name a file by".to_owned()))?;
    let failed = |e: std::io::Error| (DriveOutcome::Failed, format!("could not write to the routes folder: {e}"));
    std::fs::create_dir_all(dir).map_err(failed)?;
    for old in route_files(dir, &stem) {
        let _ = std::fs::remove_file(old);
    }
    r.name = stem.clone();
    std::fs::write(dir.join(format!("{stem}.gpx")), r.to_gpx()).map_err(failed)?;
    log::info!("route '{stem}' saved: {} waypoints, {:.0} m", r.waypoints.len(), r.length_m());
    Ok(r)
}

fn delete_route(dir: &Path, name: &str) -> DriveOutcome {
    if route::sanitize_name(name).is_none() {
        return DriveOutcome::BadName;
    }
    let mut any = false;
    for file in route_files(dir, name) {
        any |= std::fs::remove_file(file).is_ok();
    }
    if any { DriveOutcome::RouteDeleted } else { DriveOutcome::UnknownRoute }
}

/// The route and the car drawn as inline SVG, north up.
pub fn route_svg(r: &Route, car: Option<LatLon>, heading_deg: f64) -> String {
    let frame = LocalFrame::new(r.waypoints[0]);
    let mut pts: Vec<(f64, f64)> = r.waypoints.iter().map(|p| frame.to_local(*p)).collect();
    let car_xy = car.filter(LatLon::is_valid).map(|p| frame.to_local(p));
    let (mut x0, mut x1, mut y0, mut y1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
    for &(x, y) in pts.iter().chain(car_xy.iter()) {
        x0 = x0.min(x);
        x1 = x1.max(x);
        y0 = y0.min(y);
        y1 = y1.max(y);
    }
    let span = (x1 - x0).max(y1 - y0).max(10.0);
    let (w, h, pad) = (320.0, 240.0, 16.0);
    let scale = ((w - 2.0 * pad) / span).min((h - 2.0 * pad) / span);
    let (cx, cy) = ((x0 + x1) / 2.0, (y0 + y1) / 2.0);
    let map = |(x, y): (f64, f64)| (w / 2.0 + (x - cx) * scale, h / 2.0 - (y - cy) * scale);
    for p in &mut pts {
        *p = map(*p);
    }
    let mut s = format!("<svg viewBox=\"0 0 {w} {h}\" width=\"100%\" role=\"img\" aria-label=\"Route map\" style=\"background:#0b1220;border-radius:10px\">");
    let line: Vec<String> = pts.iter().map(|(x, y)| format!("{x:.1},{y:.1}")).collect();
    let _ = write!(s, "<polyline points=\"{}\" fill=\"none\" stroke=\"#6ea8fe\" stroke-width=\"3\" stroke-linejoin=\"round\"/>", line.join(" "));
    let (sx, sy) = pts[0];
    let (ex, ey) = *pts.last().unwrap();
    let _ = write!(s, "<circle cx=\"{sx:.1}\" cy=\"{sy:.1}\" r=\"6\" fill=\"#3ecf6e\"/><circle cx=\"{ex:.1}\" cy=\"{ey:.1}\" r=\"6\" fill=\"#ff5c5c\"/>");
    if let Some(c) = car_xy {
        let (px, py) = map(c);
        if heading_deg.is_finite() {
            // An arrow pointing along the heading (SVG rotation is clockwise from up).
            let _ = write!(
                s,
                "<g transform=\"translate({px:.1},{py:.1}) rotate({heading_deg:.0})\"><polygon points=\"0,-11 7,8 0,4 -7,8\" fill=\"#ffd43b\" stroke=\"#000\"/></g>"
            );
        } else {
            let _ = write!(s, "<circle cx=\"{px:.1}\" cy=\"{py:.1}\" r=\"7\" fill=\"#ffd43b\" stroke=\"#000\"/>");
        }
    }
    let _ = write!(s, "<text x=\"8\" y=\"{:.0}\" fill=\"#8899aa\" font-size=\"11\">{:.0} m across</text></svg>", h - 8.0, span);
    s
}

/// A Google Maps link showing the route (start, up to 8 stops, end).
pub fn maps_link(r: &Route) -> String {
    let n = r.waypoints.len();
    let picks: Vec<LatLon> = if n <= 10 {
        r.waypoints.clone()
    } else {
        (0..10).map(|i| r.waypoints[i * (n - 1) / 9]).collect()
    };
    let stops: Vec<String> = picks.iter().map(|p| format!("{:.6},{:.6}", p.lat, p.lon)).collect();
    format!("https://www.google.com/maps/dir/{}", stops.join("/"))
}

/// Finite points only.
fn finite(points: &[(f64, f64)]) -> impl Iterator<Item = (f64, f64)> + '_ {
    points.iter().copied().filter(|(x, y)| x.is_finite() && y.is_finite())
}

/// The simulator's map as inline SVG, north up: the route (blue), where the car has been
/// (green), the GPS fixes it was given (orange dots), the virtual obstacles and the car
/// (an arrow along its heading).
pub fn sim_svg(s: &SimSnapshot) -> String {
    let car = s.car.filter(|c| c.0.is_finite() && c.1.is_finite());
    let obstacles: Vec<_> = s.obstacles.iter().filter(|o| o.x.is_finite() && o.y.is_finite()).collect();
    let all = finite(&s.route).chain(finite(&s.trail)).chain(finite(&s.fixes)).chain(car.map(|c| (c.0, c.1))).chain(obstacles.iter().map(|o| (o.x, o.y)));
    let (mut x0, mut x1, mut y0, mut y1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
    for (x, y) in all {
        x0 = x0.min(x);
        x1 = x1.max(x);
        y0 = y0.min(y);
        y1 = y1.max(y);
    }
    if x0 > x1 {
        (x0, x1, y0, y1) = (0.0, 0.0, 0.0, 0.0);
    }
    let span = (x1 - x0).max(y1 - y0).clamp(10.0, 1e7);
    let (w, h, pad) = (320.0, 240.0, 16.0);
    let scale = ((w - 2.0 * pad) / span).min((h - 2.0 * pad) / span);
    let (cx, cy) = ((x0 + x1) / 2.0, (y0 + y1) / 2.0);
    let map = |(x, y): (f64, f64)| (w / 2.0 + (x - cx) * scale, h / 2.0 - (y - cy) * scale);
    let line = |pts: &[(f64, f64)]| finite(pts).map(&map).map(|(x, y)| format!("{x:.1},{y:.1}")).collect::<Vec<_>>().join(" ");
    let mut out = format!("<svg viewBox=\"0 0 {w} {h}\" width=\"100%\" role=\"img\" aria-label=\"Simulator map\" style=\"background:#0b1220;border-radius:10px\">");
    let _ = write!(out, "<polyline points=\"{}\" fill=\"none\" stroke=\"#6ea8fe\" stroke-width=\"3\" stroke-linejoin=\"round\"/>", line(&s.route));
    let _ = write!(out, "<polyline points=\"{}\" fill=\"none\" stroke=\"#3ecf6e\" stroke-width=\"2\"/>", line(&s.trail));
    for p in finite(&s.fixes) {
        let (x, y) = map(p);
        let _ = write!(out, "<circle cx=\"{x:.1}\" cy=\"{y:.1}\" r=\"2\" fill=\"#ffa94d\"/>");
    }
    for o in &obstacles {
        let (x, y) = map((o.x, o.y));
        let r = if o.r.is_finite() { (o.r * scale).clamp(3.0, 40.0) } else { 3.0 };
        let color = match o.class.as_str() {
            "person" => "#ff5c5c",
            "traffic cone" => "#ff922b",
            _ => "#adb5bd",
        };
        let _ = write!(out, "<circle cx=\"{x:.1}\" cy=\"{y:.1}\" r=\"{r:.1}\" fill=\"{color}\"><title>{}</title></circle>", escape_html(&o.class));
    }
    if let Some((x, y, yaw)) = car {
        let (px, py) = map((x, y));
        // SVG rotation is clockwise from up; the yaw counter-clockwise from east.
        let rot = if yaw.is_finite() { 90.0 - yaw.to_degrees() } else { 0.0 };
        let _ = write!(out, "<g transform=\"translate({px:.1},{py:.1}) rotate({rot:.0})\"><polygon points=\"0,-11 7,8 0,4 -7,8\" fill=\"#ffd43b\" stroke=\"#000\"/></g>");
    }
    let _ = write!(out, "<text x=\"8\" y=\"{:.0}\" fill=\"#8899aa\" font-size=\"11\">{:.0} m across</text></svg>", h - 8.0, span);
    out
}

/// The optional lidar's line, for the Driving section: a warning when it starts with "!"
/// (lost, unplugged); nothing without a lidar.
fn lidar_line_html(d: &DriveSnapshot) -> String {
    let Some(l) = &d.lidar else { return String::new() };
    match l.line.strip_prefix('!') {
        Some(warn) => format!("<p class=\"warn\">{}</p>", escape_html(warn)),
        None => format!("<p>{}</p>", escape_html(&l.line)),
    }
}

/// The lidar's last scan seen from above as inline SVG, the car's front up: each point
/// where something was (m, in the car's frame), the car an arrow at its rear axle, a ring
/// a metre apart.
pub fn lidar_svg(v: &LidarView) -> String {
    let pts: Vec<(f32, f32)> = v.scan.iter().copied().filter(|(x, y)| x.is_finite() && y.is_finite()).collect();
    let far = pts.iter().map(|(x, y)| x.abs().max(y.abs())).fold(0.0f32, f32::max);
    let span = (far.ceil() as f64).clamp(2.0, 12.0);
    let (w, h) = (240.0, 240.0);
    let scale = (w / 2.0 - 8.0) / span;
    // x forward is up, y left is left.
    let map = |(x, y): (f32, f32)| (w / 2.0 - y as f64 * scale, h / 2.0 - x as f64 * scale);
    let mut out = format!("<svg viewBox=\"0 0 {w} {h}\" width=\"100%\" style=\"max-width:320px;background:#0b1220;border-radius:10px\" role=\"img\" aria-label=\"Lidar scan seen from above, the car's front up\">");
    for r in 1..=(span as usize) {
        let _ = write!(out, "<circle cx=\"{:.0}\" cy=\"{:.0}\" r=\"{:.1}\" fill=\"none\" stroke=\"#1f2a3a\"/>", w / 2.0, h / 2.0, r as f64 * scale);
    }
    for p in &pts {
        let (x, y) = map(*p);
        if (0.0..=w).contains(&x) && (0.0..=h).contains(&y) {
            let _ = write!(out, "<circle cx=\"{x:.1}\" cy=\"{y:.1}\" r=\"1.6\" fill=\"#3ecf6e\"/>");
        }
    }
    let _ = write!(out, "<polygon points=\"{0:.0},{1:.0} {2:.0},{3:.0} {4:.0},{3:.0}\" fill=\"#ffd43b\" stroke=\"#000\"/>", w / 2.0, h / 2.0 - 10.0, w / 2.0 + 6.0, h / 2.0 + 6.0, w / 2.0 - 6.0);
    let _ = write!(out, "<text x=\"8\" y=\"{:.0}\" fill=\"#8899aa\" font-size=\"11\">rings 1 m apart</text></svg>", h - 8.0);
    out
}

/// The Camera section's lidar part: its line and its last scan; nothing without a lidar.
fn lidar_html(d: &DriveSnapshot) -> String {
    let Some(l) = &d.lidar else { return String::new() };
    let mut out = String::from("<h2>Lidar sees</h2>");
    out += &lidar_line_html(d);
    if l.state == "live" {
        out += &lidar_svg(l);
        out += "<p>What is in the lidar's plane, around the car: walls, posts, kerbs as high as it, people's legs. The camera's obstacles and these both slow and stop the car.</p>";
    }
    out
}

/// The lidar for /api/status (null without one).
fn lidar_json(l: Option<&LidarView>) -> Value {
    let Some(l) = l else { return Value::Null };
    let num = |v: f64| if v.is_finite() { json!((v * 100.0).round() / 100.0) } else { Value::Null };
    json!({
        "state": l.state,
        "line": l.line.trim_start_matches('!'),
        "hz": num(l.hz),
        "points": l.points,
        "nearest_m": num(l.nearest),
        "nearest_direction": l.nearest_dir,
        "scan": l.scan.iter().map(|(x, y)| json!([num(*x as f64), num(*y as f64)])).collect::<Vec<_>>(),
    })
}

/// The simulator's section of the page.
fn simulator_html(s: &SimSnapshot, routes: &[String]) -> String {
    let mut out = String::from("<section id=\"simulator\"><h2>Simulator</h2><p>Try the app with the phone alone: the car's own code drives a simulated car, with a simulated VESC, GPS and motion sensors. The camera stays real: someone in front of the phone stops the simulated car. Turning it on or off engages the emergency stop.</p>");
    if !s.note.is_empty() {
        let _ = write!(out, "<p class=\"msg\">{}</p>", escape_html(&s.note));
    }
    if s.active {
        let speed = if s.speed.is_finite() { s.speed } else { 0.0 };
        let _ = write!(out, "<p><b>SIMULATING</b> · simulated speed {speed:.1} m/s · {} the real camera</p>", if s.real_camera { "with" } else { "without" });
        out += &sim_svg(s);
        out += "<form method=\"post\" action=\"/simulator\"><input name=\"value\" type=\"number\" min=\"0\" max=\"50\" step=\"0.5\" value=\"5\" aria-label=\"Metres ahead of the simulated car\"><div class=\"row\"><button name=\"action\" value=\"person\">Person ahead</button><button name=\"action\" value=\"cone\">Cone ahead</button><button name=\"action\" value=\"car\">Parked car ahead</button><button name=\"action\" value=\"wall\">Wall ahead (lidar only)</button></div><button name=\"action\" value=\"clear\">Remove the obstacles</button></form>";
        let lidar = s.lidar.unwrap_or(false);
        let _ = write!(
            out,
            "<form method=\"post\" action=\"/simulator\"><p>Simulated lidar: <b>{}</b></p><button name=\"action\" value=\"lidar\">{}</button><input type=\"hidden\" name=\"value\" value=\"{}\"></form>",
            if lidar { "on" } else { "off" },
            if lidar { "Unplug the simulated lidar" } else { "Put a simulated lidar on the car" },
            if lidar { "off" } else { "on" }
        );
        out += "<form method=\"post\" action=\"/simulator\"><button class=\"primary\" name=\"action\" value=\"off\">Turn the simulator off</button></form>";
    } else if s.available {
        let options: String = std::iter::once("<option value=\"\">where the phone is (or [simulator] start)</option>".to_string())
            .chain(routes.iter().map(|r| {
                let r = escape_html(r);
                format!("<option value=\"{r}\">the start of route {r}</option>")
            }))
            .collect();
        let _ = write!(out, "<form method=\"post\" action=\"/simulator\"><select name=\"route\" aria-label=\"Where the simulated car starts\">{options}</select><button class=\"primary\" name=\"action\" value=\"on\">Turn the simulator on</button></form>");
    } else {
        out += "<p>Only without a VESC connected.</p>";
    }
    out += "</section>";
    out
}

/// The simulator's state for /api/status: the map in metres east and north of where the
/// simulated car started.
fn sim_json(s: &SimSnapshot) -> Value {
    let num = |v: f64| if v.is_finite() { json!((v * 100.0).round() / 100.0) } else { Value::Null };
    let pts = |p: &[(f64, f64)]| finite(p).map(|(x, y)| json!([num(x), num(y)])).collect::<Vec<_>>();
    json!({
        "active": s.active,
        "available": s.available,
        "note": s.note,
        "real_camera": s.real_camera,
        "speed": num(s.speed),
        "car": s.car.map_or(Value::Null, |(x, y, yaw)| json!({"x": num(x), "y": num(y), "heading_deg": num(robocar_autonomy::geo::yaw_to_course(yaw))})),
        "route": pts(&s.route),
        "trail": pts(&s.trail),
        "fixes": pts(&s.fixes),
        "obstacles": s.obstacles.iter().map(|o| json!({"class": o.class, "x": num(o.x), "y": num(o.y), "r": num(o.r)})).collect::<Vec<_>>(),
        "lidar": s.lidar,
    })
}

/// "a waypoint is stored every 2 m", as the navigator records (`[navigator] record_spacing`).
fn record_spacing_text(spacing: f64) -> String {
    if (0.01..1000.0).contains(&spacing) {
        // 2 → "2", 0.5 → "0.5", 2.25 → "2.25".
        let n = format!("{spacing:.2}");
        let n = n.trim_end_matches('0').trim_end_matches('.');
        format!("a waypoint is stored every {n} m")
    } else {
        "waypoints are stored as it moves".to_owned()
    }
}

fn fmt_m(m: f64) -> String {
    if !m.is_finite() {
        "–".into()
    } else if m >= 1000.0 {
        format!("{:.2} km", m / 1000.0)
    } else {
        format!("{m:.0} m")
    }
}

/// The Driving section; `simulating`: the simulator is on (its GPS, not the phone's).
fn drive_status_html(d: &DriveSnapshot, simulating: bool) -> String {
    let mut s = String::new();
    // A protection switched off in the settings (`[safety] people`, `cones`): first.
    for line in &d.protections_off {
        let _ = write!(s, "<p class=\"warn\"><b>{}</b> (<a href=\"/settings#t-safety\">Settings</a>)</p>", escape_html(line));
    }
    if !d.nav_online {
        s += "<p class=\"warn\">Navigator not running.</p>";
    }
    let mode = nav_mode::name(d.mode);
    let route = if d.route.is_empty() { "no route loaded".to_string() } else { format!("route <b>{}</b>", escape_html(&d.route)) };
    let _ = write!(s, "<p><b>{}</b> · {route}", escape_html(mode));
    if d.waypoint_count > 0 {
        let _ = write!(s, " · waypoint {}/{} · {} to go of {}", d.waypoint_index.saturating_add(1).min(d.waypoint_count), d.waypoint_count, fmt_m(d.distance_remaining), fmt_m(d.route_length));
        if d.cross_track.is_finite() && d.mode != nav_mode::IDLE {
            let _ = write!(s, " · {:.1} m off the route", d.cross_track.abs());
        }
    }
    s += "</p>";
    if !d.message.is_empty() {
        let _ = write!(s, "<p class=\"msg\">{}</p>", escape_html(&d.message));
    }
    let gps = if d.fix && d.latitude.is_finite() && d.longitude.is_finite() {
        let heading = if d.heading.is_finite() { format!(", heading {:.0}°", d.heading) } else { ", heading unknown".to_string() };
        format!("GPS {:.6}, {:.6}{heading}", d.latitude, d.longitude)
    } else if simulating {
        // Just turned on (the simulated GPS gives a fix a second), or its fixes dropped out:
        // the phone's sky has nothing to do with it.
        "GPS (simulated): no fix yet, one comes every second".to_string()
    } else {
        "GPS: no fix (the phone needs open sky)".to_string()
    };
    let safety = if d.safety_online {
        let mut t = format!("Safety: {}", safety_state::name(d.safety_state));
        if !d.safety_reason.is_empty() {
            let _ = write!(t, " ({})", d.safety_reason);
        }
        t
    } else {
        "Safety governor not running".to_string()
    };
    let who = match d.source.as_str() {
        "teleop" => " · driven by the controller",
        "web" => " · driven from the website",
        "nav" => " · driven by the navigator",
        _ => "",
    };
    let speed = if d.speed.is_finite() { format!("{:.1} m/s", d.speed) } else { "unknown".to_string() };
    let _ = write!(s, "<p>{} · speed {speed}{who}</p><p>{}</p>", escape_html(&gps), escape_html(&safety));
    s += &lidar_line_html(d);
    if !d.alert.is_empty() {
        let _ = write!(s, "<p class=\"warn\">{}</p>", escape_html(&d.alert));
    }
    s
}

/// What the phone's own sensors make of things: how well the position is known, the
/// compass, the light and the gyroscope's steering correction. (The Pi had the GNSS fix
/// alone; the phone's estimator, compass, light classes and steering loop are new.)
fn sensors_html(d: &DriveSnapshot) -> String {
    let position = if d.position_error.is_finite() { format!("position known to ±{:.1} m", d.position_error) } else { "position not known yet".to_string() };
    let or = |t: &str, none: &str| if t.is_empty() { none.to_string() } else { t.to_string() };
    let light = if d.lighting.is_empty() { "light: not known".to_string() } else { format!("light: {}", d.lighting) };
    let items = [position, or(&d.compass, "compass: not reported"), light, or(&d.steering, "steering: not reported")];
    let items: String = items.iter().map(|t| format!("<li>{}</li>", escape_html(t))).collect();
    format!("<ul>{items}</ul>")
}

fn seen_html(d: &DriveSnapshot) -> String {
    if !d.camera_online {
        return "<p class=\"warn\">Camera not running: the camera is how the car sees obstacles.</p>".into();
    }
    if d.seen.is_empty() {
        return "<p>Nothing detected.</p>".into();
    }
    let items: String = d
        .seen
        .iter()
        .map(|o| {
            let dist = escape_html(&o.distance_text());
            let path = if o.in_path { " <b class=\"warn\">in path</b>" } else { "" };
            // Seen, and nothing done about it (`[safety] people` or `cones` = "ignore").
            let ignored = if o.ignored { " <span class=\"warn\">(ignored)</span>" } else { "" };
            format!("<li>{}{dist}{path}{ignored}</li>", escape_html(&o.class))
        })
        .collect();
    format!("<ul>{items}</ul>")
}

/// A word for the lamp's state, for the JSON.
fn lamp_code(lamp: Lamp) -> &'static str {
    match lamp {
        Lamp::CameraClosed => "camera-closed",
        Lamp::NoFlash => "no-flash",
        Lamp::Switching => "switching",
        Lamp::Lit => "lit",
        Lamp::Out => "out",
        Lamp::PutOut => "put-out",
    }
}

/// The drive page's headlight button: "Headlight: Auto · out (light enough)".
pub(crate) fn headlight_label(h: &HeadlightView) -> String {
    format!("Headlight: {} · {}", h.mode.label(), h.state_text())
}

/// The headlight in the status JSON (`/api/status`, `/drive/status`): its switch, whether it
/// is lit (as the camera reports it), why not, and the same as a text; null where there is
/// none.
pub(crate) fn headlight_json(h: Option<&HeadlightView>) -> Value {
    match h {
        None => Value::Null,
        Some(h) => json!({ "mode": h.mode.name(), "lit": h.lit(), "state": lamp_code(h.lamp), "text": h.text(), "label": headlight_label(h) }),
    }
}

/// The Headlight section: the switch as three plain forms' buttons (the one in force
/// pressed), and what is really lit.
fn headlight_html(d: &DriveSnapshot) -> String {
    let Some(h) = &d.headlight else {
        return "<p>This car has no headlight to switch here.</p>".into();
    };
    let warn = matches!(h.lamp, Lamp::CameraClosed | Lamp::NoFlash | Lamp::PutOut);
    let mut s = format!(
        "<p{}>Headlight: <b>{}</b> · {}</p><form method=\"post\" action=\"/headlight\"><div class=\"row\" role=\"group\" aria-label=\"Headlight\">",
        if warn { " class=\"warn\"" } else { "" },
        h.mode.label(),
        escape_html(h.state_text())
    );
    for m in TorchMode::ALL {
        let on = m == h.mode;
        let _ = write!(s, "<button name=\"mode\" value=\"{}\"{} aria-pressed=\"{on}\">{}</button>", m.name(), if on { " class=\"on\"" } else { "" }, m.label());
    }
    s += "</div></form>";
    s
}

fn calibration_html(d: &DriveSnapshot) -> String {
    let text = if d.camera_calibration.is_empty() { "not reported yet".to_string() } else { d.camera_calibration.clone() };
    format!("<p><b>Calibration</b>: {}</p>", escape_html(&text))
}

/// Where a folder of the app is found from a computer the phone is plugged into over USB:
/// its path from "Android/data/" on (the phone's shared storage shows as the top of the
/// phone). Elsewhere (the desktop stub) the whole path.
fn usb_path(dir: &Path) -> String {
    let path = dir.to_string_lossy();
    match path.find("/Android/data/") {
        Some(i) => path[i + 1..].to_string(),
        None => path.into_owned(),
    }
}

/// Parse a JSON volume the way the original API did: a number or numeric string.
fn json_volume(value: Option<&Value>) -> Option<f64> {
    match value? {
        Value::Number(n) => n.as_f64(),
        Value::String(s) => s.trim().parse().ok(),
        _ => None,
    }
}

impl App {
    /// `GET /camera.mjpg` by the phone's address while the view is on: streamed here, on
    /// this request's thread, for as long as it is watched. Any other request comes back.
    fn camera_stream(&self, request: Request) -> Option<Request> {
        let stream = request.url().split('?').next() == Some(camera::STREAM_PATH)
            && *request.method() == Method::Get
            && request_header(&request, "Host").is_none_or(local_host)
            && self.camera.enabled();
        if !stream {
            return Some(request);
        }
        self.camera.stream(request, &|| self.camera_overlay());
        None
    }

    fn camera_overlay(&self) -> Overlay {
        Overlay::of(self.drive.simulator().as_ref())
    }

    fn handle(&self, request: Request) {
        if request.body_length().is_some_and(|n| n > MAX_ANNOUNCED_BODY) {
            // Refused unread. (tiny_http, as patched in third_party, reads what is left of a
            // body in small pieces and gives up on one this large; it used to read it into
            // one buffer of the announced size, and "Content-Length: 1000000000000" aborted
            // the process. This used to "forget" the request instead, which leaked its
            // connection, a thread and a socket, for good.)
            log::warn!("website: refused a request announcing a {} byte body from {:?}", request.body_length().unwrap_or(0), request.remote_addr());
            let _ = request.respond(text(413, "Request body too large"));
            return;
        }
        let Some(mut request) = self.camera_stream(request) else { return };
        let client = request.remote_addr().map(|a| a.ip());
        let mut note = Note::default();
        let response = self.route(&mut request, client, &mut note);
        // A form's result, for the page it redirects to (see `Results`).
        let location = response.headers().iter().find(|h| h.field.equiv("Location")).map(|h| h.value.as_str());
        if let (Some(client), Some(code)) = (client, location.and_then(Code::of_location)) {
            self.results.record(client, Instant::now(), code, note);
        }
        let _ = request.respond(response);
    }

    /// The reply to `request` from `client`; `note`: more about a form's result.
    fn route(&self, request: &mut Request, client: Option<IpAddr>, note: &mut Note) -> Reply {
        let url = request.url().to_owned();
        let (path, query) = url.split_once('?').unwrap_or((&url, ""));
        let method = request.method().clone();
        let host_ok = request_header(request, "Host").is_none_or(local_host);
        let is_post = method == Method::Post;
        // From the car's own page (or a script with the header), by the phone's address.
        let trusted = host_ok && (!is_post || request_header(request, "X-Car-Request") == Some("1") || same_origin(request));
        let forbidden = || {
            if host_ok {
                text(403, "Forbidden")
            } else {
                text(403, "Forbidden: open the car's page by the phone's address")
            }
        };
        // Engaging the emergency stop is never refused, whoever asks and however: a
        // browser that sends no Origin, Referer or Sec-Fetch-Site (an old one, or one
        // with them turned off) used to get 403 on the page's own E-STOP button. The
        // worst a forged stop can do is stop the car. Releasing it, and everything else,
        // stays with the car's own page. So a post to the two drive endpoints is let
        // through here, and refused below unless it is trusted or the action is "estop".
        if !trusted && !(is_post && matches!(path, "/drive" | "/api/drive")) {
            return forbidden();
        }
        // The body of a post, or the reply that refuses it.
        macro_rules! body {
            () => {
                match read_body(request) {
                    Ok(body) => body,
                    Err(e) => return e.reply(),
                }
            };
        }
        match (path, method) {
            ("/", Method::Get | Method::Head) => self.page(query, client),
            ("/api/status", Method::Get | Method::Head) => self.status_json(),
            // The Settings page and its forms (`settings_pages.rs`).
            (p, _) if settings_pages::handles(p) => self.settings_route(request, p, query, client),
            // The drive page and its endpoints (`remote.rs`).
            (p, m) if crate::remote::handles(p, &m) => crate::remote::reply(&*self.drive, request, client),
            (camera::STILL_PATH | camera::STREAM_PATH, _) if !self.camera.enabled() => text(404, "The camera view is turned off (camera_feed = false under [audio] in robocar.toml)"),
            (camera::STILL_PATH, m @ (Method::Get | Method::Head)) => self.camera.still_reply(m == Method::Head, &|| self.camera_overlay()),
            // GET is streamed before this (`camera_stream`).
            (camera::STREAM_PATH, Method::Head) => self.camera.stream_head_reply(),
            (camera::STILL_PATH | camera::STREAM_PATH, _) => text(405, "Method not allowed"),
            ("/speak", Method::Post) => {
                let body = body!();
                let text = form_field(&body, "preset").or_else(|| form_field(&body, "text")).unwrap_or_default();
                redirect_audio(self.audio.speak(&text), "speech")
            }
            ("/music", Method::Post) => {
                let body = body!();
                let action = form_field(&body, "action").unwrap_or_default();
                let track = form_field(&body, "track");
                let volume = form_field(&body, "value").and_then(|v| v.trim().parse::<f64>().ok()).map(|v| v / 100.0);
                redirect_audio(self.music(&action, track.as_deref(), volume), "music")
            }
            ("/auto", Method::Post) => {
                let body = body!();
                let mut outcome = Outcome::UnknownAction;
                if let Some(v) = form_field(&body, "music") {
                    outcome = self.audio.set_auto_music(v == "on");
                }
                let announce = form_field(&body, "announce");
                if let Some(v) = &announce {
                    outcome = self.audio.set_announcements(v == "on");
                }
                // Back to the switch that was pressed: the announcements' is under Speech.
                redirect_audio(outcome, if announce.is_some() { "speech" } else { "music" })
            }
            ("/drive", Method::Post) => {
                let body = body!();
                let get = |k| form_field(&body, k);
                let action = get("action").unwrap_or_default();
                if !trusted && action != "estop" {
                    return forbidden();
                }
                let outcome = self.drive_action(&action, get("route").as_deref(), get("speed").as_deref(), get("target").as_deref());
                // Back to the button that was pressed, whatever came of it: a release that
                // failed (the app in the background) used to land under Driving, away from
                // the emergency stop, and the compass's and the steering's buttons (under
                // Phone sensors) and the route list's Delete (under Routes) there too.
                let anchor = match action.as_str() {
                    "estop" | "release" => "top",
                    "recalibrate_camera" => "camera",
                    "calibrate_compass" | "reset_steering" => "sensors",
                    "delete" => "routes",
                    _ => "drive",
                };
                redirect_drive(outcome, anchor)
            }
            ("/record", Method::Post) => {
                let body = body!();
                let action = form_field(&body, "action").unwrap_or_default();
                let name = form_field(&body, "name").unwrap_or_default();
                redirect_drive(self.record_action(&action, &name), "routes")
            }
            ("/route", Method::Post) => {
                let ctype = request_header(request, "Content-Type").unwrap_or_default().to_string();
                match read_bytes(request, MAX_UPLOAD_BYTES) {
                    Ok(body) => redirect_drive(self.route_upload(&ctype, &body, note), "routes"),
                    Err(e) => e.reply(),
                }
            }
            ("/api/speak", Method::Post) => {
                let data: Value = serde_json::from_str(&body!()).unwrap_or(Value::Null);
                let text = data.get("text").and_then(Value::as_str);
                outcome_json(text.map_or(Outcome::SpeechRejected, |t| self.audio.speak(t)))
            }
            ("/api/music", Method::Post) => {
                let data: Value = serde_json::from_str(&body!()).unwrap_or(Value::Null);
                let action = data.get("action").and_then(Value::as_str).unwrap_or_default();
                let track = data.get("track").and_then(Value::as_str);
                let volume = json_volume(data.get("value"));
                outcome_json(self.music(action, track, volume))
            }
            ("/api/drive", Method::Post) => {
                let data: Value = serde_json::from_str(&body!()).unwrap_or(Value::Null);
                // A value as text; null is no value (as a missing key), not the text "null".
                let s = |k: &str| data.get(k).filter(|v| !v.is_null()).map(|v| v.as_str().map(str::to_string).unwrap_or_else(|| v.to_string()));
                let action = s("action").unwrap_or_default();
                if !trusted && action != "estop" {
                    return forbidden();
                }
                drive_json(self.drive_action(&action, s("route").as_deref(), s("speed").as_deref(), s("target").as_deref()))
            }
            ("/simulator", Method::Post) => {
                let body = body!();
                let value = form_field(&body, "value").or_else(|| form_field(&body, "route"));
                let action = form_field(&body, "action").unwrap_or_default();
                let active = || self.drive.simulator().is_some_and(|s| s.active);
                let was = active();
                let outcome = match self.drive.simulator_action(&action, value.as_deref()) {
                    // Say what happened, not "done": on or off (each engages the stop).
                    Ok(_) if matches!(action.as_str(), "on" | "off" | "toggle") => match (was, active()) {
                        (false, true) => DriveOutcome::SimOn,
                        (true, false) => DriveOutcome::SimOff,
                        _ => DriveOutcome::SimUnchanged,
                    },
                    Ok(_) => DriveOutcome::Simulated,
                    Err(e) => {
                        log::info!("simulator: {e}");
                        DriveOutcome::SimRefused
                    }
                };
                // Turning it on or off engages the emergency stop: back to the top.
                let anchor = if matches!(outcome, DriveOutcome::SimOn | DriveOutcome::SimOff) { "top" } else { "simulator" };
                redirect_drive(outcome, anchor)
            }
            ("/api/simulator", Method::Post) => {
                let data: Value = serde_json::from_str(&body!()).unwrap_or(Value::Null);
                let s = |k: &str| data.get(k).filter(|v| !v.is_null()).map(|v| v.as_str().map(str::to_string).unwrap_or_else(|| v.to_string()));
                if self.drive.simulator().is_none() {
                    return json_reply(404, &json!({ "error": "there is no simulator here" }));
                }
                match self.drive.simulator_action(&s("action").unwrap_or_default(), s("value").as_deref()) {
                    Ok(m) => json_reply(200, &json!({ "ok": true, "result": m })),
                    Err(e) => json_reply(409, &json!({ "error": e })),
                }
            }
            ("/api/route", Method::Post) => {
                let name = form_field(query, "name");
                let body = match read_bytes(request, MAX_UPLOAD_BYTES) {
                    Ok(body) => body,
                    Err(e) => return e.reply(),
                };
                let text = String::from_utf8_lossy(&body);
                match store_route(&self.routes_dir, name.as_deref(), None, &text) {
                    Ok(_) => drive_json(DriveOutcome::RouteSaved),
                    Err((e, why)) => json_reply(e.http_status(), &json!({ "error": format!("{}: {why}", e.message()) })),
                }
            }
            // The headlight's switch: never moves the car, works during the emergency stop.
            ("/headlight", Method::Post) => {
                let body = body!();
                match self.headlight(form_field(&body, "mode").as_deref().unwrap_or_default()) {
                    Ok(view) => {
                        note.why = view.text();
                        redirect_drive(DriveOutcome::Headlight, "headlight")
                    }
                    Err(e) => redirect_drive(e, "headlight"),
                }
            }
            ("/api/headlight", Method::Post) => {
                let data: Value = serde_json::from_str(&body!()).unwrap_or(Value::Null);
                match self.headlight(data.get("mode").and_then(Value::as_str).unwrap_or_default()) {
                    Ok(view) => json_reply(200, &json!({ "ok": true, "result": format!("Headlight: {}", view.text()), "headlight": headlight_json(Some(&view)) })),
                    Err(e) => json_reply(e.http_status(), &json!({ "error": e.message() })),
                }
            }
            ("/" | "/api/status" | "/speak" | "/music" | "/auto" | "/drive" | "/record" | "/route" | "/simulator" | "/headlight" | "/api/speak" | "/api/music" | "/api/drive" | "/api/route" | "/api/simulator" | "/api/headlight", _) => {
                text(405, "Method not allowed")
            }
            _ => text(404, "Not found"),
        }
    }

    fn music(&self, action: &str, track: Option<&str>, volume: Option<f64>) -> Outcome {
        match action {
            "volume" => volume.map_or(Outcome::InvalidVolume, |v| self.audio.set_volume(v)),
            "play" => self.audio.play(track),
            "pause" => self.audio.pause(),
            "resume" => self.audio.resume(),
            "stop" => self.audio.stop(),
            "auto" => self.audio.set_auto_music(true),
            _ => Outcome::UnknownAction,
        }
    }

    fn send(&self, cmd: &str) -> DriveOutcome {
        match self.drive.command(cmd) {
            Ok(()) => DriveOutcome::Sent,
            Err(e) => {
                log::warn!("navigator command '{cmd}': {e}");
                DriveOutcome::Failed
            }
        }
    }

    /// Turn the headlight's switch to `mode` ("auto", "on", "off", or "next": the one after
    /// the current, as the drive page's button steps through them), then wait up to
    /// [`HEADLIGHT_WAIT`] for the camera to apply it, so the page shows what is lit, not
    /// "switching".
    fn headlight(&self, mode: &str) -> Result<HeadlightView, DriveOutcome> {
        let current = self.drive.snapshot().headlight;
        let mode = match (mode.trim(), current) {
            ("next", Some(h)) => h.mode.next(),
            (m, _) => TorchMode::parse(m).ok_or(DriveOutcome::BadRequest)?,
        };
        if let Err(e) = self.drive.set_headlight(mode) {
            log::warn!("headlight: {e}");
            return Err(DriveOutcome::Failed);
        }
        let deadline = Instant::now() + HEADLIGHT_WAIT;
        loop {
            let Some(view) = self.drive.snapshot().headlight else { return Err(DriveOutcome::Failed) };
            if view.lamp != Lamp::Switching || Instant::now() >= deadline {
                return Ok(view);
            }
            thread::sleep(Duration::from_millis(50));
        }
    }

    fn drive_action(&self, action: &str, route_name: Option<&str>, speed: Option<&str>, target: Option<&str>) -> DriveOutcome {
        self.drive_action_at(Instant::now(), action, route_name, speed, target)
    }

    fn drive_action_at(&self, now: Instant, action: &str, route_name: Option<&str>, speed: Option<&str>, target: Option<&str>) -> DriveOutcome {
        match action {
            "estop" => match self.estop_taps.engage_with(now, || self.drive.set_estop(true)) {
                Ok(()) => DriveOutcome::EStopOn,
                Err(_) => DriveOutcome::Failed,
            },
            "release" => match self.estop_taps.release_with(now, || self.drive.set_estop(false)) {
                None => DriveOutcome::ReleaseTooSoon,
                Some(Ok(())) => DriveOutcome::EStopOff,
                Some(Err(_)) => DriveOutcome::Failed,
            },
            "start" | "load" => {
                let name = route_name.unwrap_or_default();
                if name.is_empty() {
                    return if action == "start" { self.send("start") } else { DriveOutcome::BadName };
                }
                let Some(stem) = route::sanitize_name(name).filter(|s| route_path(&self.routes_dir, s).is_some()) else {
                    return DriveOutcome::UnknownRoute;
                };
                self.send(&format!("{action} {stem}"))
            }
            "pause" | "resume" | "stop" => self.send(action),
            // "Drive the route back to its start". The navigator's `reverse` only turns
            // the loaded route around; it drives it only if the car was already driving.
            // After arriving, the usual moment for this button, the car is not.
            "reverse" => match self.send("reverse") {
                DriveOutcome::Sent => self.send("start"),
                failed => failed,
            },
            "speed" => match speed.and_then(|s| s.trim().parse::<f64>().ok()).filter(|v| (0.1..=10.0).contains(v)) {
                Some(v) => self.send(&format!("speed {v}")),
                None => DriveOutcome::BadRequest,
            },
            "goto" => match target.map(str::trim).filter(|t| !t.is_empty()) {
                Some(t) => {
                    // A Google Maps link or "lat,lon": the last position in it (of a
                    // directions link, the destination).
                    // One place is enough (`route::parse` wants two).
                    match route::parse_destination(t) {
                        Ok(p) => self.send(&format!("goto {:.7},{:.7}", p.lat, p.lon)),
                        Err(e) => {
                            log::info!("goto refused: {e}");
                            DriveOutcome::RouteInvalid
                        }
                    }
                }
                None => DriveOutcome::BadRequest,
            },
            "delete" => delete_route(&self.routes_dir, route_name.unwrap_or_default()),
            "calibrate_compass" => self.send("calibrate compass"),
            "reset_steering" => self.send("reset steering"),
            "recalibrate_camera" => match self.drive.recalibrate_camera() {
                Ok(()) => DriveOutcome::Recalibrating,
                Err(_) => DriveOutcome::Failed,
            },
            _ => DriveOutcome::BadRequest,
        }
    }

    fn record_action(&self, action: &str, name: &str) -> DriveOutcome {
        match action {
            // "record stop", "record save", "record cancel" and "record mark" are commands
            // of their own to the navigator, so a route cannot have one of those names.
            "start" => match route::sanitize_name(name).filter(|stem| !RESERVED_RECORD_NAMES.contains(&stem.as_str())) {
                Some(stem) => self.send(&format!("record {stem}")),
                None => DriveOutcome::BadName,
            },
            "stop" => self.send("record stop"),
            "cancel" => self.send("record cancel"),
            "mark" => self.send("mark"),
            _ => DriveOutcome::BadRequest,
        }
    }

    /// A route from the page's form: saved, or refused with why in `note` (and what was
    /// sent, to fill the form in again).
    fn route_upload(&self, ctype: &str, body: &[u8], note: &mut Note) -> DriveOutcome {
        if let Some(boundary) = ctype.split(';').find_map(|p| p.trim().strip_prefix("boundary=")).map(|b| b.trim_matches('"').to_string()) {
            let parts = parse_multipart(body, &boundary);
            let field = |n: &str| parts.iter().find(|p| p.name == n);
            let name = field("name").map(|p| String::from_utf8_lossy(&p.data).trim().to_string());
            if field("action").is_some_and(|p| p.data == b"delete") {
                return delete_route(&self.routes_dir, name.as_deref().unwrap_or_default());
            }
            let file = field("file").filter(|p| !p.data.is_empty());
            let pasted = field("text").filter(|p| !String::from_utf8_lossy(&p.data).trim().is_empty());
            let (text, filename) = match (file, pasted) {
                (Some(f), _) => (String::from_utf8_lossy(&f.data).into_owned(), f.filename.clone()),
                (None, Some(t)) => (String::from_utf8_lossy(&t.data).into_owned(), None),
                (None, None) => {
                    *note = Note::refused("choose a file, or paste the route into the box".into(), name.as_deref(), None);
                    return DriveOutcome::RouteInvalid;
                }
            };
            return match store_route(&self.routes_dir, name.as_deref(), filename.as_deref(), &text) {
                Ok(_) => DriveOutcome::RouteSaved,
                Err((e, why)) => {
                    // A file cannot be put back into its input; pasted text can.
                    *note = Note::refused(why, name.as_deref(), filename.is_none().then_some(text.as_str()));
                    e
                }
            };
        }
        let body = String::from_utf8_lossy(body).into_owned();
        let name = form_field(&body, "name");
        if form_field(&body, "action").as_deref() == Some("delete") {
            return delete_route(&self.routes_dir, &name.unwrap_or_default());
        }
        let text = form_field(&body, "text").unwrap_or_default();
        match store_route(&self.routes_dir, name.as_deref(), None, &text) {
            Ok(_) => DriveOutcome::RouteSaved,
            Err((e, why)) => {
                *note = Note::refused(why, name.as_deref(), Some(&text));
                e
            }
        }
    }

    /// The page, with the result the query names if it is what `client`'s last form came
    /// to (see `Results`): a result named by anyone else's link shows nothing.
    fn page(&self, query: &str, client: Option<IpAddr>) -> Reply {
        let audio = form_field(query, "r").and_then(|code| Outcome::from_code(&code)).map(Code::Audio);
        let drive = form_field(query, "d").and_then(|code| DriveOutcome::from_code(&code)).map(Code::Drive);
        let asked: Vec<Code> = drive.into_iter().chain(audio).collect();
        let shown = client.and_then(|c| self.results.shown(c, Instant::now(), &asked));
        let (outcome, drive_outcome, note) = match shown {
            Some((Code::Audio(o), note)) => (Some(o), None, note),
            Some((Code::Drive(d), note)) => (None, Some(d), note),
            None => (None, None, Note::default()),
        };
        let sim = self.drive.simulator();
        let camera = self.camera.page_html(Overlay::of(sim.as_ref()));
        let html = render_page_full(&self.audio.status(), &self.drive.snapshot(), sim.as_ref(), &self.routes_dir, outcome, drive_outcome, &note, &camera);
        Response::from_string(html)
            .with_header(header("Content-Type", "text/html; charset=utf-8"))
            .with_header(header("Cache-Control", "no-store"))
            .with_header(header("Content-Security-Policy", PAGE_CSP))
            .with_header(header("X-Frame-Options", "DENY"))
            .with_header(header("X-Content-Type-Options", "nosniff"))
    }

    fn status_json(&self) -> Reply {
        let s = self.audio.status();
        let d = self.drive.snapshot();
        let num = |v: f64| if v.is_finite() { json!(v) } else { Value::Null };
        let mut status = json!({
                "tracks": s.tracks,
                "track": s.track,
                "speaking": s.speaking,
                "volume": s.volume,
                "playing": s.playing,
                "paused": s.paused,
                "auto_music": s.auto_music,
                "announcements": s.announcements,
                "mood": s.mood.map(|m| m.folder()),
                "audio_device": s.device,
                "drive": {
                    "navigator_online": d.nav_online,
                    "mode": nav_mode::name(d.mode),
                    "route": d.route,
                    "recording": d.recording,
                    "recorded_points": d.recorded_points,
                    "waypoint_index": d.waypoint_index,
                    "waypoint_count": d.waypoint_count,
                    "route_length_m": num(d.route_length),
                    "remaining_m": num(d.distance_remaining),
                    "latitude": num(d.latitude),
                    "longitude": num(d.longitude),
                    "heading_deg": num(d.heading),
                    "speed": d.speed,
                    "fix": d.fix,
                    "message": d.message,
                    "safety_online": d.safety_online,
                    "safety": safety_state::name(d.safety_state),
                    "safety_reason": d.safety_reason,
                    "driver": d.source,
                    "estop": d.estop,
                    "camera_online": d.camera_online,
                    "seen": d.seen.iter().map(|o| json!({"class": o.class, "distance_m": num(o.distance as f64), "in_path": o.in_path, "sigma_m": num(if o.sigma > 0.0 { o.sigma as f64 } else { f64::NAN }), "method": o.method.label(), "ground_m": num(o.ground as f64), "ignored": o.ignored})).collect::<Vec<_>>(),
                    "camera_calibration": d.camera_calibration,
                    "position_error_m": num(d.position_error),
                    "compass": d.compass,
                    "lighting": d.lighting,
                    "steering": d.steering,
                    "alert": d.alert,
                    "headlight": headlight_json(d.headlight.as_ref()),
                    "protections_off": d.protections_off,
                },
                "routes": list_routes(&self.routes_dir),
                "simulator": self.drive.simulator().map_or(Value::Null, |s| sim_json(&s)),
        });
        // Apart: one more key is past json!'s recursion limit.
        status["drive"]["lidar"] = lidar_json(d.lidar.as_ref());
        json_reply(200, &status)
    }
}

#[cfg(test)]
fn render_page(status: &Status, d: &DriveSnapshot, routes_dir: &Path, outcome: Option<Outcome>, drive_outcome: Option<DriveOutcome>) -> String {
    render_page_with(status, d, None, routes_dir, outcome, drive_outcome)
}

#[cfg(test)]
fn render_page_with(status: &Status, d: &DriveSnapshot, sim: Option<&SimSnapshot>, routes_dir: &Path, outcome: Option<Outcome>, drive_outcome: Option<DriveOutcome>) -> String {
    render_page_full(status, d, sim, routes_dir, outcome, drive_outcome, &Note::default(), &CameraFeed::default().page_html(Overlay::of(sim)))
}

/// The page; `note`: more about the result shown (why, and the route form's draft);
/// `camera`: the live camera view's part (`CameraFeed::page_html`).
#[allow(clippy::too_many_arguments)]
fn render_page_full(status: &Status, d: &DriveSnapshot, sim: Option<&SimSnapshot>, routes_dir: &Path, outcome: Option<Outcome>, drive_outcome: Option<DriveOutcome>, note: &Note, camera: &str) -> String {
    let track_options = if status.tracks.is_empty() {
        "<option value=\"\">No music on the phone yet (see above)</option>".to_owned()
    } else {
        status
            .tracks
            .iter()
            .map(|t| {
                let selected = if status.track.as_deref() == Some(t.as_str()) { " selected" } else { "" };
                let t = escape_html(t);
                format!("<option value=\"{t}\"{selected}>{t}</option>")
            })
            .collect()
    };
    let now_playing = match (&status.track, status.playing) {
        (Some(track), true) if status.paused => format!("Paused: {}", escape_html(track)),
        (Some(track), true) => format!("Now playing: {}", escape_html(track)),
        _ => "Nothing playing".to_owned(),
    };
    let message = match (drive_outcome, outcome) {
        (Some(d), _) => d.message(),
        (None, Some(o)) => o.message(),
        (None, None) if status.speaking => "Speaking…",
        (None, None) => "Connected",
    };
    let message = if note.why.is_empty() { escape_html(message) } else { format!("{}: {}", escape_html(message), escape_html(&note.why)) };
    let volume = ((status.volume * 100.0).round() as u32).to_string();

    let estop_block = if d.estop {
        "<form method=\"post\" action=\"/drive\"><p class=\"estop-on\">EMERGENCY STOP ENGAGED</p><button class=\"release\" name=\"action\" value=\"release\">Release emergency stop</button><p>Releasing works 3 seconds after the last tap.</p></form>"
    } else {
        "<form method=\"post\" action=\"/drive\"><button class=\"estop\" name=\"action\" value=\"estop\">EMERGENCY STOP</button></form>"
    };

    let routes = list_routes(routes_dir);
    let route_options = if routes.is_empty() {
        "<option value=\"\">No routes yet: add one below</option>".to_owned()
    } else {
        routes
            .iter()
            .map(|r| {
                let sel = if route::same_name(r, d.route.trim_end_matches(REVERSED_SUFFIX)) { " selected" } else { "" };
                let r = escape_html(r);
                format!("<option value=\"{r}\"{sel}>{r}</option>")
            })
            .collect()
    };
    let shown = if d.route.is_empty() { routes.first().cloned() } else { Some(d.route.clone()) };
    let shown_route = shown.as_deref().and_then(|n| load_named_route(routes_dir, n));
    let car = (d.fix && d.latitude.is_finite() && d.longitude.is_finite()).then(|| LatLon::new(d.latitude, d.longitude));
    let (route_map, maps) = match &shown_route {
        Some(r) => (
            route_svg(r, car, d.heading),
            format!(
                "<p><a href=\"{}\" rel=\"noreferrer\" target=\"_blank\">Open '{}' in Google Maps</a> · {} waypoints, {}</p>",
                escape_html(&maps_link(r)),
                escape_html(&r.name),
                r.waypoints.len(),
                fmt_m(r.length_m())
            ),
        ),
        None => (String::new(), String::new()),
    };
    let record_block = if d.recording {
        format!(
            "<p class=\"msg\">Recording: {} waypoints so far. Drive the route with the controller.</p><form method=\"post\" action=\"/record\"><button name=\"action\" value=\"mark\">Mark waypoint here</button> <button class=\"primary\" name=\"action\" value=\"stop\">Stop and save</button> <button name=\"action\" value=\"cancel\">Cancel</button></form>",
            d.recorded_points
        )
    } else {
        "<form method=\"post\" action=\"/record\"><input name=\"name\" placeholder=\"Name of the new route\" maxlength=\"64\" required aria-label=\"Name of the new route\"><button name=\"action\" value=\"start\">Start recording</button></form>".to_owned()
    };
    let delete_block = if routes.is_empty() {
        String::new()
    } else {
        format!(
            "<form method=\"post\" action=\"/drive\"><select name=\"route\" aria-label=\"Route to delete\">{route_options}</select><button name=\"action\" value=\"delete\">Delete route</button></form>"
        )
    };
    let music_toggle = if status.auto_music {
        "<button name=\"music\" value=\"off\">Situation music: ON (turn off)</button>"
    } else {
        "<button name=\"music\" value=\"on\">Situation music: OFF (turn on)</button>"
    };
    let announce_toggle = if status.announcements {
        "<button name=\"announce\" value=\"off\">Announcements: ON (turn off)</button>"
    } else {
        "<button name=\"announce\" value=\"on\">Announcements: OFF (turn on)</button>"
    };
    let mood = match status.mood {
        Some(m) => format!("Driving situation: <b>{}</b> (music folder <code>{}/</code>)", m.folder(), m.folder()),
        None => "Driving situation: unknown".into(),
    };
    let audio_warning = if status.device { "" } else { "<p class=\"warn\">No sound output: the phone's speaker could not be opened. Restart the app.</p>" };
    let drive_disabled = if d.nav_online { "" } else { " disabled" };

    let status_class = if outcome.is_some() || drive_outcome.is_some() { " class=\"notice\"" } else { "" };
    let sim_nav = if sim.is_some() { "<a href=\"#simulator\">Simulator</a>" } else { "" };
    let sim_banner = match sim {
        Some(s) if s.active => "<p class=\"sim\">SIMULATION: no car is driven. The VESC, the GPS and the motion sensors are simulated (see <a href=\"#simulator\">Simulator</a>).</p>",
        _ => "",
    };
    let simulator = sim.map(|s| simulator_html(s, &routes)).unwrap_or_default();

    fill_template(
        PAGE_TEMPLATE,
        &[
            ("sim_banner", sim_banner),
            ("simulator", &simulator),
            ("estop_block", estop_block),
            ("drive_status", &drive_status_html(d, sim.is_some_and(|s| s.active))),
            ("route_options", &route_options),
            ("drive_disabled", drive_disabled),
            ("route_map", &route_map),
            ("maps_link", &maps),
            ("record_block", &record_block),
            ("record_spacing", &record_spacing_text(d.record_spacing)),
            ("delete_block", &delete_block),
            ("seen", &seen_html(d)),
            ("lidar", &lidar_html(d)),
            ("camera_feed", camera),
            ("camera_calibration", &calibration_html(d)),
            ("headlight", &headlight_html(d)),
            ("sensors", &sensors_html(d)),
            ("track_options", &track_options),
            ("now_playing", &now_playing),
            ("music_toggle", music_toggle),
            ("announce_toggle", announce_toggle),
            ("mood", &mood),
            ("audio_warning", audio_warning),
            ("volume", &volume),
            ("music_folder", &escape_html(&usb_path(&status.music_dir))),
            ("routes_folder", &escape_html(&usb_path(routes_dir))),
            ("status", &message),
            ("route_name", &escape_html(&note.name)),
            ("route_text", &escape_html(&note.text)),
            ("status_class", status_class),
            ("sim_nav", sim_nav),
        ],
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::audio::Espeak;
    use std::io::Write as _;
    use std::net::TcpStream;

    #[test]
    fn template_values_are_not_re_expanded() {
        let out = fill_template("a{{x}}b{{y}}c{{z}}", &[("x", "{{y}}"), ("y", "Y")]);
        assert_eq!(out, "a{{y}}bYc{{z}}");
    }

    /// The detections list says how sure each distance is and where it came from.
    #[test]
    fn the_seen_list_shows_each_distance_with_its_error() {
        use robocar_core::drive::SeenObject;
        use robocar_core::msgs::RangeMethod;
        let seen = vec![
            SeenObject { class: "person".into(), distance: 12.2, in_path: false, sigma: 3.1, method: RangeMethod::GroundRejected, ground: 4.1, ignored: false },
            SeenObject { class: "person".into(), distance: 2.1, in_path: true, sigma: 0.3, method: RangeMethod::Both, ground: f32::NAN, ignored: false },
        ];
        let d = DriveSnapshot { camera_online: true, seen, ..DriveSnapshot::default() };
        assert_eq!(
            seen_html(&d),
            "<ul><li>person 12 m ±3 (size, ground rejected: 4.1 m)</li><li>person 2.1 m ±0.3 (ground+size) <b class=\"warn\">in path</b></li></ul>"
        );
    }

    /// `[safety] people` and `cones` switched off: the Driving section says so first, and
    /// the camera's list marks what the car does nothing about.
    #[test]
    fn what_is_off_for_people_and_cones_is_on_the_main_page() {
        use robocar_core::drive::SeenObject;
        let off = vec!["NOT stopping for people: only braking before contact".to_string(), "IGNORING traffic cones: the car drives into them".to_string()];
        let seen = vec![SeenObject { class: "traffic cone".into(), distance: 3.0, ignored: true, ..Default::default() }, SeenObject { class: "person".into(), distance: 4.0, in_path: true, ..Default::default() }];
        let d = DriveSnapshot { camera_online: true, seen, protections_off: off.clone(), ..DriveSnapshot::default() };
        let html = drive_status_html(&d, false);
        assert!(html.starts_with(&format!("<p class=\"warn\"><b>{}</b>", off[0])), "{html}");
        assert!(html.contains(&off[1]) && html.contains("href=\"/settings#t-safety\""), "{html}");
        assert_eq!(seen_html(&d), "<ul><li>traffic cone 3.0 m <span class=\"warn\">(ignored)</span></li><li>person 4.0 m <b class=\"warn\">in path</b></li></ul>");
        // As shipped: neither.
        let d = DriveSnapshot { camera_online: true, seen: vec![SeenObject { class: "traffic cone".into(), distance: 3.0, ..Default::default() }], ..DriveSnapshot::default() };
        assert!(!drive_status_html(&d, false).contains("people") && !seen_html(&d).contains("ignored"));
    }

    #[test]
    fn escapes_markup() {
        assert_eq!(escape_html("<a href=\"x\">&'"), "&lt;a href=&quot;x&quot;&gt;&amp;&#39;");
    }

    #[test]
    fn the_page_says_where_to_copy_music_and_routes_over_usb() {
        let phone = Path::new("/storage/emulated/0/Android/data/org.example.robocar/files/music");
        assert_eq!(usb_path(phone), "Android/data/org.example.robocar/files/music");
        assert_eq!(usb_path(Path::new("/tmp/stub/music")), "/tmp/stub/music");
        let (app, _drive, dir) = test_app("usb");
        let status = Status { music_dir: phone.to_path_buf(), ..app.audio.status() };
        let html = render_page(&status, &DriveSnapshot::default(), &dir, None, None);
        assert!(html.contains("<code>Android/data/org.example.robocar/files/music/</code> folder"));
        assert!(html.contains(&format!("<code>{}/</code> on the phone", dir.display())));
        assert!(!html.contains("{{"));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn json_volume_accepts_numbers_and_numeric_strings() {
        assert_eq!(json_volume(Some(&json!(0.25))), Some(0.25));
        assert_eq!(json_volume(Some(&json!("1"))), Some(1.0));
        assert_eq!(json_volume(Some(&json!(true))), None);
        assert_eq!(json_volume(None), None);
    }

    #[test]
    fn multipart_parts() {
        let body = b"--XyZ\r\nContent-Disposition: form-data; name=\"name\"\r\n\r\ncampus\r\n--XyZ\r\nContent-Disposition: form-data; name=\"file\"; filename=\"Campus run.kml\"\r\nContent-Type: application/vnd.google-earth.kml+xml\r\n\r\n<kml>\r\n</kml>\r\n--XyZ--\r\n";
        let parts = parse_multipart(body, "XyZ");
        assert_eq!(parts.len(), 2);
        assert_eq!(parts[0], Part { name: "name".into(), filename: None, data: b"campus".to_vec() });
        assert_eq!(parts[1].filename.as_deref(), Some("Campus run.kml"));
        assert_eq!(parts[1].data, b"<kml>\r\n</kml>");
        assert!(parse_multipart(b"garbage", "XyZ").is_empty());
    }

    #[test]
    fn routes_are_saved_listed_and_drawn() {
        let dir = std::env::temp_dir().join(format!("robocar-web-test-{}", std::process::id()));
        let kml = "<kml><LineString><coordinates>-117.2340,32.8801 -117.2345,32.8805 -117.2350,32.8810</coordinates></LineString></kml>";
        let r = save_route(&dir, None, Some("Campus Run.kml"), kml).unwrap();
        assert_eq!(r.name, "Campus_Run");
        assert_eq!(save_route(&dir, Some("x"), None, "nonsense"), Err(DriveOutcome::RouteInvalid));
        save_route(&dir, Some("lab"), None, "32.88,-117.23\n32.881,-117.231").unwrap();
        assert_eq!(list_routes(&dir), vec!["Campus_Run".to_string(), "lab".to_string()]);
        let loaded = load_route(&dir, "Campus_Run").unwrap();
        assert_eq!(loaded.waypoints.len(), 3);
        let svg = route_svg(&loaded, Some(LatLon::new(32.8803, -117.2342)), 45.0);
        assert!(svg.starts_with("<svg") && svg.contains("polyline") && svg.contains("rotate(45)"));
        assert!(maps_link(&loaded).starts_with("https://www.google.com/maps/dir/32.880100,-117.234000/"));
        assert_eq!(delete_route(&dir, "lab"), DriveOutcome::RouteDeleted);
        assert_eq!(delete_route(&dir, "lab"), DriveOutcome::UnknownRoute);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// The simulator's map with nothing, one point, nonsense and a lot.
    #[test]
    fn the_simulator_map_with_odd_data() {
        use robocar_core::drive::SimObject;
        let empty = SimSnapshot::default();
        let svg = sim_svg(&empty);
        assert!(svg.starts_with("<svg") && svg.ends_with("</svg>") && svg.contains("10 m across"));
        assert!(!svg.contains("NaN") && !svg.contains("inf"));
        let odd = SimSnapshot {
            active: true,
            car: Some((f64::NAN, 1.0, f64::INFINITY)),
            route: vec![(f64::NAN, 0.0), (1e300, -1e300), (0.0, 0.0), (0.0, 0.0)],
            trail: vec![(f64::INFINITY, 0.0)],
            fixes: vec![(5.0, 5.0)],
            obstacles: vec![SimObject { class: "<b>".into(), x: f64::NAN, y: 0.0, r: 0.2 }, SimObject { class: "person".into(), x: 3.0, y: 0.0, r: f64::INFINITY }],
            ..SimSnapshot::default()
        };
        let svg = sim_svg(&odd);
        assert!(!svg.contains("NaN") && !svg.contains("inf") && !svg.contains("<b>"), "{svg}");
        let many = SimSnapshot { car: Some((0.0, 0.0, 1.0)), trail: (0..5000).map(|i| (i as f64, (i as f64).sin())).collect(), ..SimSnapshot::default() };
        assert!(sim_svg(&many).contains("rotate(33)"));
        let page = simulator_html(&odd, &["<x>".to_string()]);
        assert!(page.contains("SIMULATING") && !page.contains("<x>"));
        let off = simulator_html(&SimSnapshot { available: true, ..SimSnapshot::default() }, &["loop".to_string()]);
        assert!(off.contains("value=\"on\"") && off.contains("the start of route loop"));
        let refused = simulator_html(&SimSnapshot::default(), &[]);
        assert!(!refused.contains("value=\"on\"") && refused.contains("Only without a VESC"));
        assert_eq!(sim_json(&odd)["car"]["x"], Value::Null);
        assert_eq!(sim_json(&odd)["route"].as_array().unwrap().len(), 3);
    }

    struct FakeDrive(Mutex<Vec<String>>);

    impl Drive for FakeDrive {
        fn snapshot(&self) -> DriveSnapshot {
            DriveSnapshot { nav_online: true, ..Default::default() }
        }
        fn command(&self, cmd: &str) -> Result<(), String> {
            self.0.lock().unwrap().push(cmd.to_string());
            Ok(())
        }
        fn set_estop(&self, on: bool) -> Result<(), String> {
            self.0.lock().unwrap().push(format!("estop {on}"));
            Ok(())
        }
        fn recalibrate_camera(&self) -> Result<(), String> {
            self.0.lock().unwrap().push("recalibrate camera".into());
            Ok(())
        }
    }

    #[test]
    fn drive_actions_become_commands() {
        let dir = std::env::temp_dir().join(format!("robocar-web-drive-{}", std::process::id()));
        save_route(&dir, Some("loop"), None, "32.88,-117.23\n32.881,-117.231").unwrap();
        let drive = Arc::new(FakeDrive(Mutex::new(Vec::new())));
        let audio = Arc::new(Audio::new(None, dir.clone(), Default::default(), 0.5, true, true, Box::new(Espeak), dir.join("tmp")));
        let app = App { audio, drive: drive.clone(), routes_dir: dir.clone(), estop_taps: Default::default(), results: Default::default(), camera: Default::default(), settings: Default::default() };
        assert_eq!(app.drive_action("start", Some("loop"), None, None), DriveOutcome::Sent);
        assert_eq!(app.drive_action("start", Some("nope"), None, None), DriveOutcome::UnknownRoute);
        assert_eq!(app.drive_action("estop", None, None, None), DriveOutcome::EStopOn);
        assert_eq!(app.drive_action("speed", None, Some("1.5"), None), DriveOutcome::Sent);
        assert_eq!(app.drive_action("speed", None, Some("99"), None), DriveOutcome::BadRequest);
        assert_eq!(app.drive_action("goto", None, None, Some("https://www.google.com/maps/@32.8801,-117.2340,18z")), DriveOutcome::Sent);
        assert_eq!(app.record_action("start", "my walk"), DriveOutcome::Sent);
        assert_eq!(app.drive_action("launch", None, None, None), DriveOutcome::BadRequest);
        assert_eq!(app.drive_action("recalibrate_camera", None, None, None), DriveOutcome::Recalibrating);
        assert_eq!(app.drive_action("calibrate_compass", None, None, None), DriveOutcome::Sent);
        assert_eq!(app.drive_action("reset_steering", None, None, None), DriveOutcome::Sent);
        assert_eq!(
            *drive.0.lock().unwrap(),
            vec![
                "start loop",
                "estop true",
                "speed 1.5",
                "goto 32.8801000,-117.2340000",
                "record my_walk",
                "recalibrate camera",
                "calibrate compass",
                "reset steering"
            ]
        );
        let html = render_page(&app.audio.status(), &app.drive.snapshot(), &dir, None, Some(DriveOutcome::Sent));
        assert!(html.contains("EMERGENCY STOP") && html.contains("<option value=\"loop\">loop</option>") && !html.contains("{{"));
        assert!(html.contains("recalibrate_camera") && html.contains("<b>Calibration</b>"));
        assert!(html.contains("calibrate_compass") && html.contains("reset_steering") && html.contains("Phone sensors"));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// An App on a fake car, with its own empty routes folder.
    fn test_app(tag: &str) -> (App, Arc<FakeDrive>, PathBuf) {
        let dir = std::env::temp_dir().join(format!("robocar-web-{tag}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let drive = Arc::new(FakeDrive(Mutex::new(Vec::new())));
        let audio = Arc::new(Audio::new(None, dir.clone(), Default::default(), 0.5, true, true, Box::new(Espeak), dir.join("tmp")));
        let app = App { audio, drive: drive.clone(), routes_dir: dir.clone(), estop_taps: Default::default(), results: Default::default(), camera: Default::default(), settings: Default::default() };
        (app, drive, dir)
    }

    #[test]
    fn a_second_tap_does_not_release_the_emergency_stop() {
        let (app, drive, dir) = test_app("estop-taps");
        let t0 = Instant::now();
        let at = |ms: u64| t0 + Duration::from_millis(ms);
        let tap = |ms: u64, action: &str| app.drive_action_at(at(ms), action, None, None, None);
        // The page reloads with the release button under the same finger.
        assert_eq!(tap(0, "estop"), DriveOutcome::EStopOn);
        assert_eq!(tap(400, "release"), DriveOutcome::ReleaseTooSoon);
        // Hammering the button keeps the stop engaged, however long it goes on.
        for ms in [1_000, 2_500, 4_000, 5_500, 7_000] {
            assert_eq!(tap(ms, "release"), DriveOutcome::ReleaseTooSoon, "tap at {ms} ms");
        }
        assert_eq!(*drive.0.lock().unwrap(), vec!["estop true"]);
        // A deliberate release, after a pause, goes through.
        assert_eq!(tap(10_100, "release"), DriveOutcome::EStopOff);
        assert_eq!(*drive.0.lock().unwrap(), vec!["estop true", "estop false"]);
        // Stopping again re-arms the hold, also from a second phone's stale page.
        assert_eq!(tap(20_000, "estop"), DriveOutcome::EStopOn);
        assert_eq!(tap(21_000, "estop"), DriveOutcome::EStopOn);
        assert_eq!(tap(23_500, "release"), DriveOutcome::ReleaseTooSoon);
        assert_eq!(tap(26_600, "release"), DriveOutcome::EStopOff);
        // The engaged page says how to release, and the refusal is shown at the top.
        let engaged = DriveSnapshot { estop: true, ..Default::default() };
        let html = render_page(&app.audio.status(), &engaged, &dir, None, Some(DriveOutcome::ReleaseTooSoon));
        assert!(html.contains("EMERGENCY STOP ENGAGED") && html.contains("value=\"release\"") && html.contains("still engaged: wait 3 seconds"));
        assert_eq!(DriveOutcome::from_code("wait"), Some(DriveOutcome::ReleaseTooSoon));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// A car whose release takes a while between being asked for and taking effect.
    struct SlowRelease {
        estop: std::sync::atomic::AtomicBool,
        releasing: Mutex<Option<std::sync::mpsc::Sender<()>>>,
    }

    impl Drive for SlowRelease {
        fn snapshot(&self) -> DriveSnapshot {
            DriveSnapshot::default()
        }
        fn command(&self, _: &str) -> Result<(), String> {
            Ok(())
        }
        fn set_estop(&self, on: bool) -> Result<(), String> {
            if !on {
                if let Some(tx) = self.releasing.lock().unwrap().take() {
                    tx.send(()).unwrap();
                    thread::sleep(Duration::from_millis(300));
                }
            }
            self.estop.store(on, std::sync::atomic::Ordering::SeqCst);
            Ok(())
        }
        fn recalibrate_camera(&self) -> Result<(), String> {
            Ok(())
        }
    }

    /// Someone releases (3 s after the last tap, allowed) and at that moment someone else,
    /// on another phone, taps the emergency stop. The stop must hold: it used to be undone
    /// by the release whose check had passed just before it.
    #[test]
    fn an_emergency_stop_tapped_during_a_release_is_not_undone_by_it() {
        let (tx, rx) = std::sync::mpsc::channel();
        let car = Arc::new(SlowRelease { estop: true.into(), releasing: Mutex::new(Some(tx)) });
        let (plain, _, dir) = test_app("estop-race");
        let app = Arc::new(App { audio: plain.audio.clone(), drive: car.clone(), routes_dir: dir.clone(), estop_taps: Default::default(), results: Default::default(), camera: Default::default(), settings: Default::default() });
        let releasing = {
            let app = app.clone();
            thread::spawn(move || app.drive_action("release", None, None, None))
        };
        rx.recv().unwrap();
        assert_eq!(app.drive_action("estop", None, None, None), DriveOutcome::EStopOn);
        assert_eq!(releasing.join().unwrap(), DriveOutcome::EStopOff);
        assert!(car.estop.load(std::sync::atomic::Ordering::SeqCst), "the emergency stop was undone by a release that started before it");
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn host_names_a_rebinding_site_could_use_are_not_local() {
        for local in ["192.168.1.23:8000", "192.168.1.23", "[::1]:8000", "localhost", "LOCALHOST:8000", "car", "car:8000", "phone.local:8000", "pixel.lan", "x.home.arpa", "car.:8000"] {
            assert!(local_host(local), "{local}");
        }
        for public in ["evil.example", "evil.example:8000", "evil.example.:8000", "1.2.3.4.nip.io", "192.168.1.23.evil.com:8000", "local.evil.com", "evil.com:local"] {
            assert!(!local_host(public), "{public}");
        }
    }

    #[test]
    fn drive_the_route_back_turns_the_route_around_and_drives_it() {
        let (app, drive, dir) = test_app("reverse");
        save_route(&dir, Some("alpha"), None, "32.87,-117.22\n32.871,-117.221").unwrap();
        save_route(&dir, Some("loop"), None, "32.8801,-117.2340\n32.8805,-117.2345\n32.8810,-117.2350").unwrap();
        // The navigator's `reverse` alone leaves a car that has arrived standing.
        assert_eq!(app.drive_action("reverse", None, None, None), DriveOutcome::Sent);
        assert_eq!(*drive.0.lock().unwrap(), vec!["reverse", "start"]);
        for cmd in drive.0.lock().unwrap().iter() {
            robocar_autonomy::commands::parse(cmd).unwrap();
        }

        // The navigator then reports the route as "loop (reversed)": the page still draws
        // it, from its far end, and keeps "loop" chosen in the list (not "alpha").
        let d = DriveSnapshot { nav_online: true, route: "loop (reversed)".into(), ..Default::default() };
        let html = render_page(&app.audio.status(), &d, &dir, None, None);
        assert!(html.contains("<svg"), "no map for a reversed route");
        assert!(html.contains("https://www.google.com/maps/dir/32.881000,-117.235000/"), "the Maps link does not start at the far end");
        assert!(html.contains("Open 'loop (reversed)' in Google Maps"));
        assert!(html.contains("<option value=\"loop\" selected>") && !html.contains("<option value=\"alpha\" selected>"));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_route_file_copied_to_the_car_by_hand_can_be_started_and_deleted() {
        let (app, drive, dir) = test_app("by-hand");
        let kml = "<kml><LineString><coordinates>-117.2340,32.8801 -117.2345,32.8805</coordinates></LineString></kml>";
        std::fs::write(dir.join("Campus.KML"), kml).unwrap();
        assert_eq!(list_routes(&dir), vec!["Campus".to_string()]);
        // Listed, so it must start (robocar-navigator loads the file whatever its
        // extension looks like) and show on the map...
        assert_eq!(app.drive_action("start", Some("Campus"), None, None), DriveOutcome::Sent);
        assert_eq!(*drive.0.lock().unwrap(), vec!["start Campus"]);
        assert_eq!(load_route(&dir, "Campus").unwrap().waypoints.len(), 2);
        // ...be replaced by an upload of the same name, not kept next to it...
        save_route(&dir, Some("Campus"), None, "32.88,-117.23\n32.881,-117.231\n32.882,-117.232").unwrap();
        assert!(!dir.join("Campus.KML").exists());
        assert_eq!(load_route(&dir, "Campus").unwrap().waypoints.len(), 3);
        // ...and go away when deleted.
        std::fs::write(dir.join("Campus.KML"), kml).unwrap();
        assert_eq!(app.drive_action("delete", Some("Campus"), None, None), DriveOutcome::RouteDeleted);
        assert!(list_routes(&dir).is_empty());
        // With two files of one name the page shows the one the navigator drives: the
        // first by file name.
        std::fs::write(dir.join("two.csv"), "32.88,-117.23\n32.881,-117.231").unwrap();
        std::fs::write(dir.join("two.gpx"), Route::new("two", vec![LatLon::new(32.0, -117.0), LatLon::new(32.001, -117.0), LatLon::new(32.002, -117.0)]).to_gpx()).unwrap();
        assert_eq!(load_route(&dir, "two").unwrap().waypoints.len(), 2);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_recording_cannot_be_named_like_a_recording_command() {
        let (app, drive, dir) = test_app("record-names");
        // "record stop" would stop a recording instead of starting one called "stop".
        for name in ["stop", "save", "cancel", "mark", " stop ", "stop.gpx"] {
            assert_eq!(app.record_action("start", name), DriveOutcome::BadName, "{name:?}");
        }
        assert!(drive.0.lock().unwrap().is_empty());
        for name in ["stopover", "Stop sign loop", "marks"] {
            assert_eq!(app.record_action("start", name), DriveOutcome::Sent, "{name:?}");
        }
        for cmd in drive.0.lock().unwrap().iter() {
            let parsed = robocar_autonomy::commands::parse(cmd).unwrap();
            assert!(matches!(parsed, robocar_autonomy::commands::NavCommand::Record(_)), "{cmd:?} became {parsed:?}");
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn stopping_and_speaking_are_never_greyed_out() {
        let (app, _drive, dir) = test_app("disabled");
        // The page does not update itself: what is greyed out when it loads stays so
        // until it is loaded again.
        let speaking = Status { speaking: true, ..app.audio.status() };
        let offline = DriveSnapshot::default();
        let html = render_page(&speaking, &offline, &dir, None, None);
        for usable in ["value=\"pause\">Pause", "value=\"stop\">Stop", ">Speak through car<", "value=\"Excuse me, please.\">"] {
            assert!(html.contains(usable), "{usable} is missing or disabled");
        }
        // Without a navigator, only what needs one is greyed out.
        assert_eq!(html.matches(" disabled>").count(), 5);
        for greyed in ["value=\"start\" disabled>", "value=\"resume\" disabled>", "value=\"reverse\" disabled>", "value=\"speed\" disabled>", "value=\"goto\" disabled>"] {
            assert!(html.contains(greyed), "{greyed}");
        }
        let online = DriveSnapshot { nav_online: true, ..Default::default() };
        assert_eq!(render_page(&speaking, &online, &dir, None, None).matches(" disabled").count(), 0);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// Start the real server on a free local port.
    fn serve_test_app(app: App) -> u16 {
        let port = std::net::TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
        thread::spawn(move || serve(app, &format!("127.0.0.1:{port}"), 2));
        for _ in 0..100 {
            if TcpStream::connect(("127.0.0.1", port)).is_ok() {
                return port;
            }
            thread::sleep(Duration::from_millis(20));
        }
        panic!("the test server did not start");
    }

    /// Send raw bytes; the status line of the reply, or an error after `wait`.
    fn raw_request(port: u16, request: &str, wait: Duration) -> std::io::Result<String> {
        let mut s = TcpStream::connect(("127.0.0.1", port))?;
        s.set_read_timeout(Some(wait))?;
        s.write_all(request.as_bytes())?;
        let mut reply = [0u8; 256];
        let n = s.read(&mut reply)?;
        Ok(String::from_utf8_lossy(&reply[..n]).lines().next().unwrap_or_default().to_string())
    }

    /// There is no password: the page and the status answer anyone, and what keeps a web
    /// page from another site (open on the same phone) from driving the car is that only
    /// the car's own page may post.
    #[test]
    fn anyone_may_look_and_only_the_page_itself_may_command() {
        let (app, drive, dir) = test_app("origin");
        let port = serve_test_app(app);
        let wait = Duration::from_secs(5);
        assert_eq!(raw_request(port, "GET / HTTP/1.1\r\nHost: car:8000\r\nConnection: close\r\n\r\n", wait).unwrap(), "HTTP/1.1 200 OK");
        assert_eq!(raw_request(port, "GET /api/status HTTP/1.1\r\nHost: car:8000\r\nConnection: close\r\n\r\n", wait).unwrap(), "HTTP/1.1 200 OK");
        let post = |headers: &str, action: &str| {
            let r = format!("POST /drive HTTP/1.1\r\nHost: car:8000\r\n{headers}Content-Type: application/x-www-form-urlencoded\r\nContent-Length: {}\r\nConnection: close\r\n\r\naction={action}", 7 + action.len());
            raw_request(port, &r, wait).unwrap()
        };
        let foreign = ["Origin: http://elsewhere.example\r\n", "Origin: http://car:8000.elsewhere.example\r\n", "Referer: http://elsewhere.example/car:8000/\r\n", "Sec-Fetch-Site: cross-site\r\n", ""];
        for f in foreign {
            assert_eq!(post(f, "release"), "HTTP/1.1 403 Forbidden", "{f:?}");
        }
        assert!(drive.0.lock().unwrap().is_empty());
        // Except the emergency stop: stopping the car is never refused.
        for f in foreign {
            assert_eq!(post(f, "estop"), "HTTP/1.1 303 See Other", "{f:?}");
        }
        drive.0.lock().unwrap().clear();
        assert_eq!(post("Origin: http://car:8000\r\n", "estop"), "HTTP/1.1 303 See Other");
        assert_eq!(post("Referer: http://car:8000/?drive=sent\r\n", "estop"), "HTTP/1.1 303 See Other");
        assert_eq!(*drive.0.lock().unwrap(), vec!["estop true", "estop true"]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn stalled_and_oversized_requests_do_not_hold_up_the_emergency_stop() {
        let (app, drive, dir) = test_app("serve");
        let port = serve_test_app(app);
        let estop = "POST /api/drive HTTP/1.1\r\nHost: car\r\nX-Car-Request: 1\r\nContent-Length: 18\r\nConnection: close\r\n\r\n{\"action\":\"estop\"}";
        // Eight clients announce a body and never send it. Each
        // used to occupy one of the server's request threads until it hung up.
        let stalled: Vec<TcpStream> = (0..8)
            .map(|_| {
                let mut s = TcpStream::connect(("127.0.0.1", port)).unwrap();
                s.write_all(b"POST / HTTP/1.1\r\nHost: car\r\nContent-Length: 5000\r\n\r\n").unwrap();
                s
            })
            .collect();
        thread::sleep(Duration::from_millis(300));
        let asked = Instant::now();
        assert_eq!(raw_request(port, estop, Duration::from_secs(5)).unwrap(), "HTTP/1.1 200 OK");
        assert!(asked.elapsed() < Duration::from_secs(1), "the emergency stop took {:?}", asked.elapsed());
        assert_eq!(*drive.0.lock().unwrap(), vec!["estop true"]);

        // A body nobody could send: refused unread. It used to abort the process when
        // the request was dropped ("memory allocation of 1000000000000 bytes failed").
        let huge = "POST / HTTP/1.1\r\nHost: car\r\nContent-Length: 1000000000000\r\n\r\n";
        assert!(raw_request(port, huge, Duration::from_secs(5)).unwrap().starts_with("HTTP/1.1 413"));
        assert_eq!(raw_request(port, estop, Duration::from_secs(5)).unwrap(), "HTTP/1.1 200 OK");
        assert_eq!(drive.0.lock().unwrap().len(), 2);
        drop(stalled);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A car whose snapshot the test sets.
    use robocar_core::drive::SeenObject;

    struct SetDrive(Mutex<DriveSnapshot>, Mutex<Option<SimSnapshot>>);

    impl Drive for SetDrive {
        fn snapshot(&self) -> DriveSnapshot {
            self.0.lock().unwrap().clone()
        }
        fn command(&self, _: &str) -> Result<(), String> {
            Ok(())
        }
        fn set_estop(&self, _: bool) -> Result<(), String> {
            Ok(())
        }
        fn recalibrate_camera(&self) -> Result<(), String> {
            Ok(())
        }
        fn simulator(&self) -> Option<SimSnapshot> {
            self.1.lock().unwrap().clone()
        }
    }

    /// Text shows a number that is not one ("NaN", "inf").
    fn shows_a_non_number(text: &str) -> bool {
        text.contains("NaN") || text.match_indices("inf").any(|(i, _)| !text[i + 3..].starts_with(|c: char| c.is_ascii_alphabetic()) && !text[..i].ends_with(|c: char| c.is_ascii_alphabetic()))
    }

    fn body_of(reply: Reply) -> Vec<u8> {
        let mut out = Vec::new();
        reply.into_reader().read_to_end(&mut out).unwrap();
        out
    }

    /// The page and the status for random states: every number odd (NaN, infinite, huge,
    /// tiny, negative), every text odd (markup, quotes, the template's own braces, control
    /// characters, emoji, long). The page renders, shows no "NaN" or "inf", escapes every
    /// text, and the status is JSON a strict parser takes, with the texts unchanged.
    #[test]
    fn page_and_status_for_random_states() {
        let (plain, _, dir) = test_app("fuzz");
        save_route(&dir, Some("loop"), None, "32.88,-117.23\n32.881,-117.231").unwrap();
        let car = Arc::new(SetDrive(Mutex::new(DriveSnapshot::default()), Mutex::new(None)));
        let app = App { audio: plain.audio.clone(), drive: car.clone(), routes_dir: dir.clone(), estop_taps: Default::default(), results: Default::default(), camera: Default::default(), settings: Default::default() };
        let numbers = [0.0, -0.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 1e300, -1e300, 1e-300, 32.88, -117.23, 4.5, f64::MAX, f64::MIN_POSITIVE];
        let texts = ["", "ünïcødé 🚗 \u{2028}\u{2029}", "<script>alert(1)</script>", "\"'&<>{{status}}{{", "\u{0}\u{1}\u{1f}\u{7f}", "loop", "loop (reversed)", "x\ny\r\nz\t"];
        let long = "é".repeat(5000);
        let mut seed = 0x2545_f491_4f6c_dd1du64;
        let mut next = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed
        };
        for round in 0..400 {
            let mut num = || numbers[(next() % numbers.len() as u64) as usize];
            let n: Vec<f64> = (0..16).map(|_| num()).collect();
            let mut text = || if next() % 13 == 0 { long.as_str() } else { texts[(next() % texts.len() as u64) as usize] };
            let t: Vec<&str> = (0..12).map(|_| text()).collect();
            let r = next();
            let d = DriveSnapshot {
                nav_online: r & 1 != 0,
                mode: (r >> 1) as u8,
                route: t[0].into(),
                recording: r & 4 != 0,
                recorded_points: (r >> 8) as u32,
                record_spacing: n[15],
                waypoint_index: if r & 8 != 0 { u32::MAX } else { (r >> 16) as u32 % 5 },
                waypoint_count: (r >> 24) as u32 % 7,
                route_length: n[0],
                distance_remaining: n[1],
                cross_track: n[2],
                latitude: n[3],
                longitude: n[4],
                heading: n[5],
                speed: n[6],
                fix: r & 16 != 0,
                message: t[1].into(),
                safety_online: r & 32 != 0,
                safety_state: (r >> 32) as u8,
                safety_reason: t[2].into(),
                source: t[3].into(),
                estop: r & 64 != 0,
                camera_online: r & 128 != 0,
                seen: vec![SeenObject { class: t[4].into(), distance: n[7] as f32, in_path: r & 256 != 0, ..Default::default() }],
                camera_calibration: t[5].into(),
                position_error: n[8],
                compass: t[6].into(),
                lighting: t[7].into(),
                steering: t[8].into(),
                alert: t[9].into(),
                headlight: (r & 8192 != 0).then(|| HeadlightView {
                    mode: TorchMode::ALL[(r >> 44) as usize % 3],
                    lamp: [Lamp::CameraClosed, Lamp::NoFlash, Lamp::Switching, Lamp::Lit, Lamp::Out, Lamp::PutOut][(r >> 46) as usize % 6],
                }),
                protections_off: if r & 16384 != 0 { vec![t[10].into()] } else { Vec::new() },
                lidar: (r & 32768 != 0).then(|| LidarView {
                    state: ["live", "lost", "absent"][(r >> 50) as usize % 3],
                    line: t[11].into(),
                    hz: n[7],
                    points: (r >> 52) as usize % 600,
                    nearest: n[8],
                    nearest_dir: "ahead",
                    scan: vec![(n[0] as f32, n[1] as f32), (n[2] as f32, 0.0)],
                }),
            };
            let sim = (r & 512 != 0).then(|| SimSnapshot {
                active: r & 1024 != 0,
                available: r & 2048 != 0,
                note: t[10].into(),
                real_camera: r & 4096 != 0,
                car: Some((n[9], n[10], n[11])),
                speed: n[12],
                route: vec![(n[13], n[14]), (0.0, 0.0), (n[15], 1.0)],
                trail: vec![(n[0], n[1])],
                fixes: vec![(n[2], n[3])],
                obstacles: vec![robocar_core::drive::SimObject { class: t[11].into(), x: n[4], y: n[5], r: n[6] }],
                lidar: (r & 65536 != 0).then_some(r & 131072 != 0),
            });
            *car.0.lock().unwrap() = d.clone();
            *car.1.lock().unwrap() = sim.clone();
            let outcome = DriveOutcome::ALL.get((r >> 40) as usize % 20).copied();
            let html = render_page_with(&app.audio.status(), &d, sim.as_ref(), &dir, None, outcome);
            assert!(!html.contains("<script>"), "round {round}: unescaped text");
            assert!(!shows_a_non_number(&html), "round {round}: a non-number on the page: {d:?} {sim:?}");
            let json: Value = serde_json::from_slice(&body_of(app.status_json())).unwrap_or_else(|e| panic!("round {round}: not JSON: {e}"));
            assert_eq!(json["drive"]["message"], json!(d.message));
            assert_eq!(json["drive"]["route"], json!(d.route));
            assert_eq!(json["drive"]["seen"][0]["class"], json!(d.seen[0].class));
            assert_eq!(json["drive"]["protections_off"], json!(d.protections_off));
            match &d.headlight {
                Some(h) => {
                    assert_eq!(json["drive"]["headlight"]["mode"], json!(h.mode.name()));
                    assert_eq!(json["drive"]["headlight"]["lit"], json!(h.lamp == Lamp::Lit));
                    let pressed = format!("value=\"{}\" class=\"on\" aria-pressed=\"true\"", h.mode.name());
                    assert!(html.contains(&pressed) && html.matches("aria-pressed=\"true\"").count() == 1, "round {round}");
                }
                None => assert!(json["drive"]["headlight"].is_null() && !html.contains("action=\"/headlight\"")),
            }
            if let Some(s) = &sim {
                assert_eq!(json["simulator"]["note"], json!(s.note));
                let api: Value = serde_json::from_str(&sim_json(s).to_string()).unwrap();
                assert_eq!(api["obstacles"][0]["class"], json!(s.obstacles[0].class));
            }
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// Every link of the page's menu leads to a section that is on the page (the
    /// simulator's only where there is one), and every field has a name a screen reader
    /// can say, not only a placeholder that goes when something is typed.
    #[test]
    fn the_menu_leads_somewhere_and_every_field_is_labelled() {
        let (app, _, dir) = test_app("menu");
        save_route(&dir, Some("loop"), None, "32.88,-117.23\n32.881,-117.231").unwrap();
        let on = SimSnapshot { available: true, ..SimSnapshot::default() };
        for sim in [None, Some(&on)] {
            for d in [DriveSnapshot::default(), DriveSnapshot { recording: true, estop: true, nav_online: true, ..Default::default() }] {
                let html = render_page_with(&app.audio.status(), &d, sim, &dir, None, None);
                let ids: Vec<&str> = html.split(" id=\"").skip(1).map(|r| &r[..r.find('"').unwrap()]).collect();
                for target in html.split("href=\"#").skip(1).map(|r| &r[..r.find('"').unwrap()]) {
                    assert!(ids.contains(&target), "a link to #{target}, which is not on the page (sim: {})", sim.is_some());
                }
                for section in ["drive", "routes", "camera", "sensors", "speech", "music"] {
                    assert!(html.contains(&format!("href=\"#{section}\"")), "no link to #{section}");
                }
                assert_eq!(html.contains("href=\"#simulator\""), sim.is_some());
                for tag in ["<input ", "<select ", "<textarea "] {
                    for field in html.split(tag).skip(1).map(|r| &r[..r.find('>').unwrap()]) {
                        assert!(field.contains("aria-label=\""), "{tag}{field}> has no label");
                    }
                }
            }
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// The page says what the navigator does when recording (`[navigator] record_spacing`),
    /// not a fixed "every 2 m"; and its file picker offers every kind of route file the
    /// routes folder holds (".url", a saved Google Maps link, was not offered).
    #[test]
    fn the_page_follows_the_settings_and_offers_every_route_file() {
        let (app, _, dir) = test_app("spacing");
        let page = |spacing: f64| render_page_with(&app.audio.status(), &DriveSnapshot { record_spacing: spacing, ..Default::default() }, None, &dir, None, None);
        assert!(page(2.0).contains("a waypoint is stored every 2 m."));
        for (spacing, says) in [(5.0, "every 5 m."), (0.5, "every 0.5 m."), (2.25, "every 2.25 m.")] {
            let html = page(spacing);
            assert!(html.contains(says) && !html.contains("every 2 m"), "{spacing}: {}", &html[html.find("Record a route").unwrap()..][..200]);
        }
        for spacing in [f64::NAN, 0.0, -1.0, f64::INFINITY] {
            assert!(page(spacing).contains("waypoints are stored as it moves."), "{spacing}");
        }
        let html = page(2.0);
        let accept = html.split("accept=\"").nth(1).map(|r| &r[..r.find('"').unwrap()]).unwrap();
        let offered: Vec<&str> = accept.split(',').collect();
        for ext in ROUTE_EXTENSIONS {
            assert!(offered.contains(&format!(".{ext}").as_str()), ".{ext} is not offered: {accept}");
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// The result of an action is at the top of the page, which the page then scrolls away
    /// from (to the section the button was in): on a phone nobody saw "Route saved" or
    /// "Could not read a route". With a result the line stays in view (sticky); without
    /// one it is the plain "Connected" line.
    #[test]
    fn the_result_of_an_action_stays_in_view() {
        let (app, _, dir) = test_app("notice");
        let plain = render_page(&app.audio.status(), &DriveSnapshot::default(), &dir, None, None);
        assert!(plain.contains("<p id=\"status\" role=\"status\">Connected</p>"), "{plain}");
        let saved = render_page(&app.audio.status(), &DriveSnapshot::default(), &dir, None, Some(DriveOutcome::RouteInvalid));
        assert!(saved.contains("<p id=\"status\" role=\"status\" class=\"notice\">Could not read a route"));
        assert!(PAGE_TEMPLATE.contains("#status.notice{position:sticky;top:0"));
        let spoken = render_page(&app.audio.status(), &DriveSnapshot::default(), &dir, Some(Outcome::SpeechRejected), None);
        assert!(spoken.contains("class=\"notice\">Busy or invalid message"));
        // And where there is no music, the page says where to read how to add some: above.
        assert!(plain.contains("No music on the phone yet (see above)") && plain.find("To add music").unwrap() < plain.find("No music on the phone yet").unwrap());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// A result is shown to the client whose form it was, and only while it is that
    /// client's last one: a link naming a result (sent by anyone) shows nothing of it.
    #[test]
    fn results_are_each_clients_own_and_recent() {
        let results = Results::default();
        let (me, other): (IpAddr, IpAddr) = ("192.168.43.2".parse().unwrap(), "192.168.43.3".parse().unwrap());
        let t0 = Instant::now();
        let released = Code::Drive(DriveOutcome::EStopOff);
        assert_eq!(Code::of_location("/?d=released#top"), Some(released));
        assert_eq!(Code::of_location("/?r=no-speech#speech"), Some(Code::Audio(Outcome::SpeechUnavailable)));
        assert_eq!(Code::of_location("/?d=nonsense#top"), None);
        assert_eq!(results.shown(me, t0, &[released]), None, "nothing done, nothing shown");
        let note = Note { why: "line 1: 'NaN,NaN'".into(), name: "loop".into(), text: "NaN,NaN".into() };
        results.record(me, t0, Code::Drive(DriveOutcome::RouteInvalid), note.clone());
        results.record(other, t0, released, Note::default());
        // Mine: the refused route, with its text. Not the other phone's release.
        assert_eq!(results.shown(me, t0, &[Code::Drive(DriveOutcome::RouteInvalid)]), Some((Code::Drive(DriveOutcome::RouteInvalid), note)));
        assert_eq!(results.shown(me, t0, &[released]), None);
        assert_eq!(results.shown(other, t0, &[released]), Some((released, Note::default())));
        // The next form replaces it; and it does not last.
        results.record(me, t0, Code::Audio(Outcome::Accepted), Note::default());
        assert_eq!(results.shown(me, t0, &[Code::Drive(DriveOutcome::RouteInvalid)]), None);
        assert!(results.shown(me, t0 + RESULT_KEPT, &[Code::Audio(Outcome::Accepted)]).is_none());
        // A crowd of clients does not grow it without end.
        for i in 0..RESULT_CLIENTS as u32 * 2 {
            results.record(IpAddr::from(std::net::Ipv4Addr::from(0x0a00_0000 + i)), t0 + Duration::from_millis(i.into()), Code::Audio(Outcome::Accepted), Note::default());
        }
        assert_eq!(results.0.lock().unwrap().len(), RESULT_CLIENTS);
        // A long pasted text is not kept, and the page says so.
        let long = "1,2\n".repeat(DRAFT_MAX_BYTES);
        let kept = Note::refused("line 1: why".into(), Some("n"), Some(&long));
        assert!(kept.text.is_empty() && kept.why.contains("too long to keep"));
    }

    /// Route names in any language, letter case or Unicode form: one name, one route, as
    /// on the phone's storage (where "Loop.gpx" and "loop.gpx" are one file) and for the
    /// navigator (`route::same_name`).
    #[test]
    fn route_names_are_one_route_whatever_the_case_or_unicode_form() {
        let (app, drive, dir) = test_app("names");
        let two = "32.88,-117.23\n32.881,-117.231";
        // A file copied from a Mac: its name decomposed ("U" + a combining diaeresis).
        std::fs::write(dir.join("U\u{308}ber_Loop.csv"), two).unwrap();
        std::fs::write(dir.join("\u{6563}\u{6b69}.csv"), two).unwrap();
        // Both listed (it used to show neither: only ASCII names were), the first composed.
        assert_eq!(list_routes(&dir), vec!["\u{dc}ber_Loop".to_string(), "\u{6563}\u{6b69}".to_string()]);
        assert_eq!(load_route(&dir, "\u{fc}ber_loop").map(|r| r.waypoints.len()), Some(2));
        assert_eq!(app.drive_action("start", Some("\u{6563}\u{6b69}"), None, None), DriveOutcome::Sent);
        // Saving "LOOP" after "loop" replaces it (two files of one name on a phone's
        // storage are one file); listed once.
        save_route(&dir, Some("loop"), None, two).unwrap();
        save_route(&dir, Some("LOOP"), None, "32.88,-117.23\n32.881,-117.231\n32.882,-117.232").unwrap();
        let loops: Vec<_> = list_routes(&dir).into_iter().filter(|n| same_ascii(n, "loop")).collect();
        assert_eq!(loops, vec!["LOOP".to_string()]);
        assert_eq!(load_route(&dir, "loop").unwrap().waypoints.len(), 3);
        assert_eq!(delete_route(&dir, "Loop"), DriveOutcome::RouteDeleted);
        assert!(load_route(&dir, "LOOP").is_none());
        assert_eq!(drive.0.lock().unwrap().last().map(String::as_str), Some("start \u{6563}\u{6b69}"));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    fn same_ascii(a: &str, b: &str) -> bool {
        a.eq_ignore_ascii_case(b)
    }

    #[test]
    fn a_refused_route_is_explained_and_its_form_filled_in_again() {
        let (app, _, dir) = test_app("draft");
        let note = Note { why: "line 1: 'NaN,NaN': latitude and longitude must be numbers".into(), name: "\"><b>loop".into(), text: "NaN,NaN\n1,2</textarea><b>".into() };
        let html = render_page_full(&app.audio.status(), &DriveSnapshot::default(), None, &dir, None, Some(DriveOutcome::RouteInvalid), &note, "");
        assert!(html.contains("class=\"notice\">Could not read a route from that file or text: line 1: &#39;NaN,NaN&#39;: latitude and longitude must be numbers</p>"), "{html}");
        assert!(html.contains("aria-label=\"Route name\" value=\"&quot;&gt;&lt;b&gt;loop\">"), "{html}");
        assert!(html.contains("aria-label=\"Route as text\">NaN,NaN\n1,2&lt;/textarea&gt;&lt;b&gt;</textarea>"), "{html}");
        // Without a note the form is empty.
        let plain = render_page(&app.audio.status(), &DriveSnapshot::default(), &dir, None, None);
        assert!(plain.contains("aria-label=\"Route name\" value=\"\">") && plain.contains("aria-label=\"Route as text\"></textarea>"));
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
