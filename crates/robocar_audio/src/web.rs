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
use crate::recent::Recent;
use robocar_core::drive::{Drive, DriveSnapshot, SimSnapshot};
use robocar_core::headlight::{HeadlightView, Lamp, TorchMode};
use robocar_core::lidar::LidarView;

mod http;
mod page;
mod routes;
/// The Settings page (`/settings`): robocar.toml, the music files, the learnt values.
mod settings_pages;

pub(crate) use http::{header, json_reply, local_host, request_header, Reply};
use http::*;
pub(crate) use page::{escape_html, fill_template, headlight_json, headlight_label};
use page::*;
pub use routes::load_route;
use routes::*;

const MAX_BODY_BYTES: u64 = 16 * 1024;
const MAX_UPLOAD_BYTES: u64 = 4 * 1024 * 1024;
/// Requests announcing a larger body than this are refused unread (see `App::handle`).
/// Well above the largest upload accepted, far below the memory of any phone.
const MAX_ANNOUNCED_BODY: usize = 64 * 1024 * 1024;
const PAGE_TEMPLATE: &str = include_str!("index.html");
const PAGE_CSP: &str = "default-src 'none'; style-src 'unsafe-inline'; img-src 'self' data:; form-action 'self'; frame-ancestors 'none'; base-uri 'none'";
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

/// What came of each client's last form, by the client's address, for 10 minutes. The page
/// shows a result only when it is this record's, so a link with "?d=released" in it, sent
/// by anyone, does not say "Emergency stop released" whatever the stop is doing. The text
/// of a route that could not be read is kept here too, for the form (it may be too long for
/// the redirect).
#[derive(Debug, Default)]
pub struct Results(Recent<(Code, Note)>);

impl Results {
    fn record(&self, client: IpAddr, now: Instant, code: Code, note: Note) {
        self.0.put(client, now, (code, note));
    }

    /// The client's last result, if it is one of `asked` and recent.
    fn shown(&self, client: IpAddr, now: Instant, asked: &[Code]) -> Option<(Code, Note)> {
        self.0.get(client, now).filter(|(code, _)| asked.contains(code))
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

/// A JSON body's value as text; null is no value (as a missing key), not the text "null".
fn json_text(data: &Value, key: &str) -> Option<String> {
    data.get(key).filter(|v| !v.is_null()).map(|v| v.as_str().map(str::to_string).unwrap_or_else(|| v.to_string()))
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
            // Refused unread, and answered: a request dropped unanswered would hold its
            // connection, a thread and a socket for good. (tiny_http, as patched in
            // third_party, reads what is left of a body in small pieces and gives up on one
            // this large.)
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
        // Engaging the emergency stop is never refused, whoever asks and however, so that
        // a browser that sends no Origin, Referer or Sec-Fetch-Site (an old one, or one
        // with them turned off) can use the page's own E-STOP button. The worst a forged
        // stop can do is stop the car. Releasing it, and everything else,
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
                // failed (the app in the background) lands by the emergency stop, the
                // compass's and the steering's buttons under Phone sensors, the route list's
                // Delete under Routes.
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
                let s = |k: &str| json_text(&data, k);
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
                let s = |k: &str| json_text(&data, k);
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
        if let Some(boundary) = multipart_boundary(ctype) {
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
        html_reply(render_page_full(&self.audio.status(), &self.drive.snapshot(), sim.as_ref(), &self.routes_dir, outcome, drive_outcome, &note, &camera))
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
mod tests;
