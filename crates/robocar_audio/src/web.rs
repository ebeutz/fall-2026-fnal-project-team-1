//! Phone website: a script-free HTML page plus a JSON API. It asks for no password:
//! anyone who can reach port 8000 can use it, the emergency stop and the driving controls
//! included. Only the car's own page (or a client that sends `X-Car-Request: 1`) can
//! post to it, so a web page from elsewhere open on the phone cannot.
//!
//! Ported from github.com/ebeutz/Autonomous-Robocar-Sound (src/web.rs) and extended with
//! driving: the emergency stop, following the track's yellow centre line (start, pause,
//! resume, stop, speed), where the camera sees the line, the self-calibrations (the
//! line's colour, the steering trim, the camera) with a button each to learn them again,
//! what the camera sees, and the situation music and announcement switches.
//!
//! Every page action is a plain form post that redirects back to the page (no
//! JavaScript), so it works on any phone browser. While a recalibration goes on the page
//! reloads itself every second (a `refresh` meta tag) to show how it goes.

use std::error::Error;
use std::fmt::Write as _;
use std::io::Read;
use std::net::{Ipv4Addr, SocketAddr};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use robocar_autonomy::codes::{nav as nav_mode, safety as safety_state};
use serde_json::{json, Value};
use tiny_http::{Header, Method, Request, Response, Server};

use crate::audio::{Audio, Outcome, Speaker, SpeakerKind, Status};
use crate::drive::{colour_state, steering_state, Drive, DriveSnapshot, RecalPhase, RecalView, RECAL_SHOW_TIME};

const MAX_BODY_BYTES: u64 = 16 * 1024;
/// Requests announcing a larger body than this are refused unread (see `App::handle`).
/// Far above anything the page sends, far below the memory of any Pi.
const MAX_ANNOUNCED_BODY: usize = 64 * 1024 * 1024;
const PAGE_TEMPLATE: &str = include_str!("index.html");
const PAGE_CSP: &str = "default-src 'none'; style-src 'unsafe-inline'; img-src 'self' data:; form-action 'self'; frame-ancestors 'none'; base-uri 'none'";

/// Results of driving actions, shown on the page after the redirect.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DriveOutcome {
    Sent,
    EStopOn,
    EStopOff,
    BadRequest,
    Failed,
    Recalibrating,
    RecalibratingLine,
    SteeringReset,
    ReleaseTooSoon,
}

impl DriveOutcome {
    const ALL: [DriveOutcome; 9] = [
        DriveOutcome::Sent,
        DriveOutcome::EStopOn,
        DriveOutcome::EStopOff,
        DriveOutcome::BadRequest,
        DriveOutcome::Failed,
        DriveOutcome::Recalibrating,
        DriveOutcome::RecalibratingLine,
        DriveOutcome::SteeringReset,
        DriveOutcome::ReleaseTooSoon,
    ];

    pub fn code(self) -> &'static str {
        match self {
            DriveOutcome::Sent => "sent",
            DriveOutcome::EStopOn => "estop",
            DriveOutcome::EStopOff => "released",
            DriveOutcome::BadRequest => "bad-request",
            DriveOutcome::Failed => "failed",
            DriveOutcome::Recalibrating => "recalibrating",
            DriveOutcome::RecalibratingLine => "recalibrating-line",
            DriveOutcome::SteeringReset => "steering-reset",
            DriveOutcome::ReleaseTooSoon => "wait",
        }
    }

    pub fn from_code(code: &str) -> Option<DriveOutcome> {
        DriveOutcome::ALL.into_iter().find(|o| o.code() == code)
    }

    pub fn message(self) -> &'static str {
        match self {
            DriveOutcome::Sent => "Command sent to the car (its answer is under Track)",
            DriveOutcome::EStopOn => "EMERGENCY STOP engaged",
            DriveOutcome::EStopOff => "Emergency stop released",
            DriveOutcome::BadRequest => "Invalid request",
            DriveOutcome::Failed => "The car's ROS 2 link failed",
            DriveOutcome::Recalibrating => "Camera calibration restarted: keep the car on the floor with the floor in view; it measures the camera's height and tilt again within seconds",
            DriveOutcome::RecalibratingLine => "Line colour recalibration started: keep the car standing on the track with the line ahead of it",
            DriveOutcome::SteeringReset => "Steering trim forgotten: it is learnt again on the next straight stretches of line",
            DriveOutcome::ReleaseTooSoon => "EMERGENCY STOP still engaged: wait 3 seconds after the last tap, then release it",
        }
    }

    fn http_status(self) -> u16 {
        match self {
            DriveOutcome::Sent
            | DriveOutcome::EStopOn
            | DriveOutcome::EStopOff
            | DriveOutcome::Recalibrating
            | DriveOutcome::RecalibratingLine
            | DriveOutcome::SteeringReset => 200,
            DriveOutcome::ReleaseTooSoon => 409,
            DriveOutcome::Failed => 500,
            DriveOutcome::BadRequest => 400,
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
    fn engaged(&self, now: Instant) {
        *self.0.lock().unwrap_or_else(|p| p.into_inner()) = Some(now);
    }

    fn may_release(&self, now: Instant) -> bool {
        let mut last = self.0.lock().unwrap_or_else(|p| p.into_inner());
        if last.is_some_and(|t| now.saturating_duration_since(t) < ESTOP_RELEASE_HOLD) {
            *last = Some(now);
            return false;
        }
        true
    }
}

pub struct App {
    pub audio: Arc<Audio>,
    pub drive: Arc<dyn Drive>,
    pub estop_taps: EstopTaps,
}

/// Serve requests on `addr`, taking them off the listener with `workers` threads. Blocks
/// forever.
///
/// Every request is answered on a thread of its own. Reading a request body can block
/// for as long as the client likes (bad Wi-Fi, or anyone on the network announcing a
/// body and never sending it), and with a fixed set of threads a handful of those held
/// up every other request, the emergency stop included.
pub fn serve(app: App, addr: &str, workers: usize) -> Result<(), Box<dyn Error + Send + Sync>> {
    let app = Arc::new(app);
    let handles: Vec<_> = bind(addr)?
        .into_iter()
        .flat_map(|server| {
            log::info!("website: listening on {}", server.server_addr());
            let server = Arc::new(server);
            let app = Arc::clone(&app);
            (0..workers.max(1)).map(move |_| {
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
        })
        .collect();
    for handle in handles {
        let _ = handle.join();
    }
    Ok(())
}

/// The listening sockets for `addr`.
///
/// `[::]:<port>` is meant as "every address, IPv6 and IPv4". On Linux one socket bound
/// to `[::]` takes IPv4 connections as well, and binding `0.0.0.0` on the same port
/// then fails: one socket. Where `net.ipv6.bindv6only` is 1 it takes IPv6 only, and
/// `0.0.0.0` binds as a second socket. On a machine without IPv6 (switched off on the
/// kernel command line, or a container without it) `[::]` cannot be bound at all:
/// then `0.0.0.0` alone, rather than no website and no E-STOP button.
///
/// Any other address is bound as it is.
fn bind(addr: &str) -> Result<Vec<Server>, Box<dyn Error + Send + Sync>> {
    let any_v6 = match addr.parse::<SocketAddr>() {
        Ok(SocketAddr::V6(a)) if a.ip().is_unspecified() => Some(a.port()),
        _ => None,
    };
    let Some(port) = any_v6 else {
        return Ok(vec![Server::http(addr)?]);
    };
    let v4 = SocketAddr::from((Ipv4Addr::UNSPECIFIED, port));
    match Server::http(addr) {
        Ok(v6) => {
            // The port the IPv6 socket got (port 0 asks for any free one).
            let port = v6.server_addr().to_ip().map_or(port, |a| a.port());
            match Server::http(SocketAddr::from((Ipv4Addr::UNSPECIFIED, port))) {
                Ok(v4) => Ok(vec![v6, v4]),
                Err(_) => Ok(vec![v6]),
            }
        }
        Err(e) => {
            log::warn!("website: cannot listen on {addr} ({e}): no IPv6 on this machine, IPv4 only");
            Ok(vec![Server::http(v4)?])
        }
    }
}

type Reply = Response<std::io::Cursor<Vec<u8>>>;

fn header(name: &str, value: &str) -> Header {
    Header::from_bytes(name, value).expect("static header is valid")
}

fn text(status: u16, body: &str) -> Reply {
    Response::from_string(body).with_status_code(status).with_header(header("Content-Type", "text/plain; charset=utf-8"))
}

fn json_reply(status: u16, body: &Value) -> Reply {
    Response::from_string(body.to_string())
        .with_status_code(status)
        .with_header(header("Content-Type", "application/json"))
        .with_header(header("Cache-Control", "no-store"))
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

fn read_body(request: &mut Request) -> String {
    let mut body = Vec::new();
    let _ = request.as_reader().take(MAX_BODY_BYTES).read_to_end(&mut body);
    String::from_utf8(body).unwrap_or_default()
}

fn form_field(body: &str, name: &str) -> Option<String> {
    form_urlencoded::parse(body.as_bytes()).find(|(key, _)| key == name).map(|(_, value)| value.into_owned())
}

fn escape_html(text: &str) -> String {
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
fn fill_template(template: &str, values: &[(&str, &str)]) -> String {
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

/// "0.12 m to the left" for a lateral distance (+ = left).
fn side(m: f64) -> String {
    if m.abs() < 0.005 {
        "straight ahead".into()
    } else {
        format!("{:.2} m to the {}", m.abs(), if m > 0.0 { "left" } else { "right" })
    }
}

/// The line as the camera sees it, from above, as inline SVG: the car at the bottom,
/// facing up, 5 m ahead and 2.5 m to each side.
pub fn line_svg(points: &[(f32, f32)], found: bool, rgb: [u8; 3]) -> String {
    let (w, h, scale) = (200.0, 220.0, 40.0);
    let map = |x: f64, y: f64| (w / 2.0 - y * scale, h - 12.0 - x * scale);
    let mut s = format!("<svg viewBox=\"0 0 {w} {h}\" width=\"200\" height=\"220\" role=\"img\" aria-label=\"The line as the camera sees it, from above\" style=\"background:#0b1220;border-radius:10px\">");
    for m in 1..=5 {
        let (_, y) = map(m as f64, 0.0);
        let _ = write!(s, "<line x1=\"0\" y1=\"{y:.0}\" x2=\"{w}\" y2=\"{y:.0}\" stroke=\"#1f2b3b\"/><text x=\"3\" y=\"{:.0}\" fill=\"#55667a\" font-size=\"9\">{m} m</text>", y - 2.0);
    }
    if points.len() >= 2 {
        let pts: Vec<String> = points
            .iter()
            .map(|&(x, y)| map(x as f64, y as f64))
            .map(|(px, py)| format!("{:.1},{:.1}", px.clamp(-50.0, w + 50.0), py.clamp(-50.0, h + 50.0)))
            .collect();
        let colour = if found { format!("rgb({},{},{})", rgb[0], rgb[1], rgb[2]) } else { "#667788".into() };
        let dash = if found { "" } else { " stroke-dasharray=\"4 4\"" };
        let _ = write!(s, "<polyline points=\"{}\" fill=\"none\" stroke=\"{colour}\" stroke-width=\"4\" stroke-linejoin=\"round\"{dash}/>", pts.join(" "));
    }
    // The car: rear axle at x = 0, 0.45 m long, 0.3 m wide.
    let (cx0, cy0) = map(0.45, 0.15);
    let _ = write!(s, "<rect x=\"{cx0:.1}\" y=\"{cy0:.1}\" width=\"{:.1}\" height=\"{:.1}\" rx=\"3\" fill=\"#6ea8fe\"/></svg>", 0.3 * scale, 0.55 * scale);
    s
}

fn recal_html(v: Option<&RecalView>, what: &str) -> String {
    let Some(v) = v else { return String::new() };
    let (class, msg) = match v.phase {
        RecalPhase::Sent => ("msg", format!("Recalibrating the {what}: asked the camera ({:.0} s)…", v.seconds)),
        RecalPhase::Learning => ("msg", format!("Recalibrating the {what}: learning ({:.0} s)…", v.seconds)),
        RecalPhase::NoLine => ("warn", "No yellow line in view: stand the car on the track with the line ahead of it. It keeps looking.".to_string()),
        RecalPhase::Done => ("ok", format!("Recalibrated the {what} in {:.1} s.", v.seconds)),
        RecalPhase::Unanswered => ("warn", "No answer from the camera: is robocar-detector running?".to_string()),
    };
    format!("<p class=\"{class}\" role=\"status\"><b>{}</b></p>", escape_html(&msg))
}

fn track_status_html(d: &DriveSnapshot) -> String {
    let mut s = String::new();
    if !d.nav_online {
        s += "<p class=\"warn\">Navigator not running (no nav/status).</p>";
    }
    let _ = write!(s, "<p><b>{}</b>", escape_html(nav_mode::name(d.mode)));
    if d.distance > 0.0 {
        let _ = write!(s, " · {:.0} m driven", d.distance);
    }
    let _ = write!(s, " · speed {:.1} m/s", d.speed);
    if d.cruise_speed.is_finite() {
        let _ = write!(s, " (cruise {:.1})", d.cruise_speed);
    }
    s += "</p>";
    if !d.message.is_empty() {
        let _ = write!(s, "<p class=\"msg\">{}</p>", escape_html(&d.message));
    }
    let l = &d.line;
    let line = if !d.line_online {
        "<p class=\"warn\">Line: no reports (is robocar-detector running?)</p>".to_string()
    } else if !l.camera_ready {
        "<p class=\"warn\">Line: the camera has not found the floor yet, so it cannot place the line (it needs the floor in view).</p>".to_string()
    } else if l.found {
        format!(
            "<p>Line <b>seen</b>: it passes the car {}, {:.1} m of it in view ({} {}), confidence {:.0}%</p>",
            side(l.offset as f64),
            l.range,
            l.segments,
            if l.segments == 1 { "mark" } else { "marks" },
            l.confidence * 100.0
        )
    } else {
        "<p class=\"warn\">Line <b>not seen</b>.</p>".to_string()
    };
    s += &line;
    if d.line_online {
        s += &line_svg(&l.points, l.found, l.colour_rgb);
    }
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
        "nav" => " · driven by the navigator",
        _ => "",
    };
    let _ = write!(s, "<p>{}{who}</p>", escape_html(&safety));
    s
}

fn progress_bar(fraction: f64) -> String {
    format!("<progress max=\"100\" value=\"{:.0}\"></progress>", (fraction.clamp(0.0, 1.0) * 100.0))
}

fn line_colour_html(d: &DriveSnapshot) -> String {
    let mut s = String::new();
    if !d.line_online {
        s += "<p class=\"warn\">Not reported (is robocar-detector running?)</p>";
    } else {
        let l = &d.line;
        let [r, g, b] = l.colour_rgb;
        let _ = write!(
            s,
            "<p><span class=\"swatch\" style=\"background:rgb({r},{g},{b})\"></span> <b>{}</b> {}</p><p>{}</p>",
            colour_state::name(l.colour_state),
            if l.colour_state == colour_state::LEARNING { progress_bar(l.colour_progress as f64) } else { String::new() },
            escape_html(&l.calibration)
        );
    }
    s += &recal_html(d.line_recal.as_ref(), "line colour");
    s
}

fn steering_html(d: &DriveSnapshot) -> String {
    if !d.nav_online {
        return "<p class=\"warn\">Not reported (the navigator is not running).</p>".into();
    }
    let trim = d.steering_trim.to_degrees();
    let dir = if trim.abs() < 0.05 { String::new() } else { format!(" {}", if trim > 0.0 { "left" } else { "right" }) };
    let state = if d.steering_state == steering_state::LEARNT {
        "<b>learnt</b>".to_string()
    } else {
        format!("<b>learning</b> {}", progress_bar(d.steering_progress))
    };
    format!("<p>Trim {:.1}°{dir} · {state}</p><p>{}</p>", trim.abs(), escape_html(&d.steering_calibration))
}

fn seen_html(d: &DriveSnapshot) -> String {
    if !d.camera_online {
        return "<p class=\"warn\">Camera detector not running.</p>".into();
    }
    if d.seen.is_empty() {
        return "<p>Nothing detected.</p>".into();
    }
    let items: String = d
        .seen
        .iter()
        .map(|o| {
            let dist = if o.distance.is_finite() { format!(" {:.1} m", o.distance) } else { String::new() };
            let path = if o.in_path { " <b class=\"warn\">in path</b>" } else { "" };
            format!("<li>{}{dist}{path}</li>", escape_html(&o.class))
        })
        .collect();
    format!("<ul>{items}</ul>")
}

fn calibration_html(d: &DriveSnapshot) -> String {
    let text = if d.camera_calibration.is_empty() { "not reported yet (the detector reports it every 2 s)".to_string() } else { d.camera_calibration.clone() };
    format!("<p><b>Calibration</b>: {}</p>{}", escape_html(&text), recal_html(d.camera_recal.as_ref(), "camera"))
}

/// Parse a JSON volume the way the original API did: a number or numeric string.
fn json_volume(value: Option<&Value>) -> Option<f64> {
    match value? {
        Value::Number(n) => n.as_f64(),
        Value::String(s) => s.trim().parse().ok(),
        _ => None,
    }
}

fn recal_json(v: Option<&RecalView>) -> Value {
    match v {
        Some(v) => json!({ "phase": v.phase.code(), "seconds": v.seconds }),
        None => Value::Null,
    }
}

/// A recalibration still going on: the page reloads itself.
fn recalibrating(d: &DriveSnapshot) -> bool {
    [d.line_recal, d.camera_recal].iter().flatten().any(|v| v.phase.in_progress() && v.seconds < RECAL_SHOW_TIME.as_secs_f64())
}

impl App {
    fn handle(&self, mut request: Request) {
        if request.body_length().is_some_and(|n| n > MAX_ANNOUNCED_BODY) {
            // tiny_http reads what is left of a body when the request is dropped, into one
            // buffer as large as the client announced. With "Content-Length:
            // 1000000000000" that allocation fails and aborts the whole process, before
            // the request is even looked at. Answer, then never drop the request: this
            // leaks the connection (a thread and a socket until the node restarts), which
            // is the lesser evil.
            log::warn!("website: refused a request announcing a {} byte body from {:?}", request.body_length().unwrap_or(0), request.remote_addr());
            std::mem::forget(request.upgrade("none", text(413, "Request body too large")));
            return;
        }
        let response = self.route(&mut request);
        let _ = request.respond(response);
    }

    fn route(&self, request: &mut Request) -> Reply {
        let is_post = *request.method() == Method::Post;
        if is_post && request_header(request, "X-Car-Request") != Some("1") && !same_origin(request) {
            return text(403, "Forbidden");
        }
        let url = request.url().to_owned();
        let (path, query) = url.split_once('?').unwrap_or((&url, ""));
        let method = request.method().clone();
        match (path, method) {
            ("/", Method::Get | Method::Head) => self.page(query),
            ("/api/status", Method::Get | Method::Head) => self.status_json(),
            ("/speak", Method::Post) => {
                let body = read_body(request);
                let text = form_field(&body, "preset").or_else(|| form_field(&body, "text")).unwrap_or_default();
                redirect_audio(self.audio.speak(&text), "speech")
            }
            ("/music", Method::Post) => {
                let body = read_body(request);
                let action = form_field(&body, "action").unwrap_or_default();
                let track = form_field(&body, "track");
                let volume = form_field(&body, "value").and_then(|v| v.trim().parse::<f64>().ok()).map(|v| v / 100.0);
                redirect_audio(self.music(&action, track.as_deref(), volume), "music")
            }
            ("/auto", Method::Post) => {
                let body = read_body(request);
                let mut outcome = Outcome::UnknownAction;
                if let Some(v) = form_field(&body, "music") {
                    outcome = self.audio.set_auto_music(v == "on");
                }
                if let Some(v) = form_field(&body, "announce") {
                    outcome = self.audio.set_announcements(v == "on");
                }
                redirect_audio(outcome, "music")
            }
            ("/drive", Method::Post) => {
                let body = read_body(request);
                let get = |k| form_field(&body, k);
                let outcome = self.drive_action(&get("action").unwrap_or_default(), get("speed").as_deref());
                let anchor = match outcome {
                    DriveOutcome::EStopOn | DriveOutcome::EStopOff | DriveOutcome::ReleaseTooSoon => "top",
                    DriveOutcome::Recalibrating => "camera",
                    DriveOutcome::RecalibratingLine | DriveOutcome::SteeringReset => "calibration",
                    _ => "track",
                };
                redirect_drive(outcome, anchor)
            }
            ("/api/speak", Method::Post) => {
                let data: Value = serde_json::from_str(&read_body(request)).unwrap_or(Value::Null);
                let text = data.get("text").and_then(Value::as_str);
                outcome_json(text.map_or(Outcome::SpeechRejected, |t| self.audio.speak(t)))
            }
            ("/api/music", Method::Post) => {
                let data: Value = serde_json::from_str(&read_body(request)).unwrap_or(Value::Null);
                let action = data.get("action").and_then(Value::as_str).unwrap_or_default();
                let track = data.get("track").and_then(Value::as_str);
                let volume = json_volume(data.get("value"));
                outcome_json(self.music(action, track, volume))
            }
            ("/api/drive", Method::Post) => {
                let data: Value = serde_json::from_str(&read_body(request)).unwrap_or(Value::Null);
                let s = |k: &str| data.get(k).map(|v| v.as_str().map(str::to_string).unwrap_or_else(|| v.to_string()));
                drive_json(self.drive_action(&s("action").unwrap_or_default(), s("speed").as_deref()))
            }
            ("/" | "/api/status" | "/speak" | "/music" | "/auto" | "/drive" | "/api/speak" | "/api/music" | "/api/drive", _) => text(405, "Method not allowed"),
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
                log::warn!("nav/command '{cmd}': {e}");
                DriveOutcome::Failed
            }
        }
    }

    fn drive_action(&self, action: &str, speed: Option<&str>) -> DriveOutcome {
        self.drive_action_at(Instant::now(), action, speed)
    }

    fn drive_action_at(&self, now: Instant, action: &str, speed: Option<&str>) -> DriveOutcome {
        match action {
            "estop" => {
                self.estop_taps.engaged(now);
                match self.drive.set_estop(true) {
                    Ok(()) => DriveOutcome::EStopOn,
                    Err(_) => DriveOutcome::Failed,
                }
            }
            "release" if !self.estop_taps.may_release(now) => DriveOutcome::ReleaseTooSoon,
            "release" => match self.drive.set_estop(false) {
                Ok(()) => DriveOutcome::EStopOff,
                Err(_) => DriveOutcome::Failed,
            },
            "start" | "pause" | "resume" | "stop" => self.send(action),
            "speed" => match speed.and_then(|s| s.trim().parse::<f64>().ok()).filter(|v| (0.1..=10.0).contains(v)) {
                Some(v) => self.send(&format!("speed {v}")),
                None => DriveOutcome::BadRequest,
            },
            "recalibrate_camera" => match self.drive.recalibrate_camera() {
                Ok(()) => DriveOutcome::Recalibrating,
                Err(_) => DriveOutcome::Failed,
            },
            "recalibrate_line" => match self.drive.recalibrate_line() {
                Ok(()) => DriveOutcome::RecalibratingLine,
                Err(_) => DriveOutcome::Failed,
            },
            "reset_steering" => match self.send("steering reset") {
                DriveOutcome::Sent => DriveOutcome::SteeringReset,
                other => other,
            },
            _ => DriveOutcome::BadRequest,
        }
    }

    fn page(&self, query: &str) -> Reply {
        let outcome = form_field(query, "r").and_then(|code| Outcome::from_code(&code));
        let drive_outcome = form_field(query, "d").and_then(|code| DriveOutcome::from_code(&code));
        let html = render_page(&self.audio.status(), &self.drive.snapshot(), outcome, drive_outcome);
        Response::from_string(html)
            .with_header(header("Content-Type", "text/html; charset=utf-8"))
            .with_header(header("Cache-Control", "no-store"))
            .with_header(header("Content-Security-Policy", PAGE_CSP))
            .with_header(header("X-Frame-Options", "DENY"))
    }

    fn status_json(&self) -> Reply {
        let s = self.audio.status();
        let d = self.drive.snapshot();
        let num = |v: f64| if v.is_finite() { json!(v) } else { Value::Null };
        let l = &d.line;
        json_reply(
            200,
            &json!({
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
                "speaker": { "kind": s.speaker.kind.as_str(), "name": s.speaker.name, "note": s.speaker.note },
                "drive": {
                    "navigator_online": d.nav_online,
                    "mode": nav_mode::name(d.mode),
                    "mode_code": d.mode,
                    "message": d.message,
                    "line_seen": d.line_seen,
                    "line_offset_m": num(d.line_offset),
                    "distance_m": d.distance,
                    "speed": d.speed,
                    "cruise_speed": num(d.cruise_speed),
                    "steering_rad": d.steering,
                    "safety_online": d.safety_online,
                    "safety": safety_state::name(d.safety_state),
                    "safety_reason": d.safety_reason,
                    "driver": d.source,
                    "estop": d.estop,
                    "camera_online": d.camera_online,
                    "seen": d.seen.iter().map(|o| json!({"class": o.class, "distance_m": num(o.distance as f64), "in_path": o.in_path})).collect::<Vec<_>>(),
                    "camera_calibration": d.camera_calibration,
                    "camera_recalibration": recal_json(d.camera_recal.as_ref()),
                },
                "line": {
                    "online": d.line_online,
                    "found": l.found,
                    "confidence": l.confidence,
                    "offset_m": l.offset,
                    "heading_rad": l.heading,
                    "curvature": l.curvature,
                    "range_m": l.range,
                    "segments": l.segments,
                    "camera_ready": l.camera_ready,
                    "points": l.points.iter().map(|(x, y)| json!([x, y])).collect::<Vec<_>>(),
                    "colour_state": colour_state::name(l.colour_state),
                    "colour_progress": l.colour_progress,
                    "colour_rgb": l.colour_rgb,
                    "frame_ms": l.frame_ms,
                    "calibration": l.calibration,
                    "recalibration": recal_json(d.line_recal.as_ref()),
                },
                "steering": {
                    "trim_rad": d.steering_trim,
                    "state": if d.steering_state == steering_state::LEARNT { "learnt" } else { "learning" },
                    "progress": d.steering_progress,
                    "calibration": d.steering_calibration,
                },
            }),
        )
    }
}

/// "Speaker: JBL Flip 5 (Bluetooth)", and why it is not the Bluetooth speaker.
fn speaker_html(s: &Speaker) -> String {
    let what = match s.kind {
        SpeakerKind::None => "<b>none</b>".to_string(),
        SpeakerKind::Bluetooth => format!("<b>{}</b> (Bluetooth)", escape_html(&s.name)),
        SpeakerKind::Wired => format!("<b>{}</b> (wired)", escape_html(&s.name)),
        SpeakerKind::Other => format!("<b>{}</b>", escape_html(&s.name)),
    };
    let note = if s.note.is_empty() { String::new() } else { format!(" · {}", escape_html(&s.note)) };
    format!("<p id=\"speaker\">Speaker: {what}{note}</p>")
}

fn render_page(status: &Status, d: &DriveSnapshot, outcome: Option<Outcome>, drive_outcome: Option<DriveOutcome>) -> String {
    let track_options = if status.tracks.is_empty() {
        "<option value=\"\">No music found in the music folder</option>".to_owned()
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
    let volume = ((status.volume * 100.0).round() as u32).to_string();

    let estop_block = if d.estop {
        "<form method=\"post\" action=\"/drive\"><p class=\"estop-on\">EMERGENCY STOP ENGAGED</p><button class=\"release\" name=\"action\" value=\"release\">Release emergency stop</button><p>Releasing works 3 seconds after the last tap.</p></form>"
    } else {
        "<form method=\"post\" action=\"/drive\"><button class=\"estop\" name=\"action\" value=\"estop\">EMERGENCY STOP</button></form>"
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
    let audio_warning = if status.device { "" } else { "<p class=\"warn\">No sound output: the website and driving work, sound does not.</p>" };
    let speaker = speaker_html(&status.speaker);
    let drive_disabled = if d.nav_online { "" } else { " disabled" };
    // Reload every second while a recalibration goes on, to show how it goes; to the
    // calibration, without the action's message (it would repeat).
    let refresh = if recalibrating(d) { "<meta http-equiv=\"refresh\" content=\"1;url=/#calibration\">" } else { "" };

    fill_template(
        PAGE_TEMPLATE,
        &[
            ("refresh", refresh),
            ("estop_block", estop_block),
            ("track_status", &track_status_html(d)),
            ("drive_disabled", drive_disabled),
            ("line_colour", &line_colour_html(d)),
            ("steering", &steering_html(d)),
            ("seen", &seen_html(d)),
            ("camera_calibration", &calibration_html(d)),
            ("track_options", &track_options),
            ("now_playing", &now_playing),
            ("music_toggle", music_toggle),
            ("announce_toggle", announce_toggle),
            ("mood", &mood),
            ("audio_warning", audio_warning),
            ("speaker", &speaker),
            ("volume", &volume),
            ("status", message),
        ],
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::LineView;
    use std::io::Write as _;
    use std::net::TcpStream;

    #[test]
    fn template_values_are_not_re_expanded() {
        let out = fill_template("a{{x}}b{{y}}c{{z}}", &[("x", "{{y}}"), ("y", "Y")]);
        assert_eq!(out, "a{{y}}bYc{{z}}");
    }

    #[test]
    fn escapes_markup() {
        assert_eq!(escape_html("<a href=\"x\">&'"), "&lt;a href=&quot;x&quot;&gt;&amp;&#39;");
    }

    #[test]
    fn json_volume_accepts_numbers_and_numeric_strings() {
        assert_eq!(json_volume(Some(&json!(0.25))), Some(0.25));
        assert_eq!(json_volume(Some(&json!("1"))), Some(1.0));
        assert_eq!(json_volume(Some(&json!(true))), None);
        assert_eq!(json_volume(None), None);
    }

    struct FakeDrive(Mutex<Vec<String>>, Mutex<DriveSnapshot>);

    impl Drive for FakeDrive {
        fn snapshot(&self) -> DriveSnapshot {
            self.1.lock().unwrap().clone()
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
        fn recalibrate_line(&self) -> Result<(), String> {
            self.0.lock().unwrap().push("recalibrate line".into());
            Ok(())
        }
    }

    /// An App on a fake car.
    fn test_app(tag: &str) -> (App, Arc<FakeDrive>, std::path::PathBuf) {
        let dir = std::env::temp_dir().join(format!("robocar-web-{tag}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let drive = Arc::new(FakeDrive(Mutex::new(Vec::new()), Mutex::new(DriveSnapshot { nav_online: true, ..Default::default() })));
        let audio = Arc::new(Audio::new(None, dir.clone(), Default::default(), 0.5, true, true));
        let app = App { audio, drive: drive.clone(), estop_taps: Default::default() };
        (app, drive, dir)
    }

    #[test]
    fn drive_actions_become_commands() {
        let (app, drive, dir) = test_app("drive");
        assert_eq!(app.drive_action("start", None), DriveOutcome::Sent);
        assert_eq!(app.drive_action("estop", None), DriveOutcome::EStopOn);
        assert_eq!(app.drive_action("speed", Some("1.5")), DriveOutcome::Sent);
        assert_eq!(app.drive_action("speed", Some("99")), DriveOutcome::BadRequest);
        assert_eq!(app.drive_action("pause", None), DriveOutcome::Sent);
        assert_eq!(app.drive_action("launch", None), DriveOutcome::BadRequest);
        assert_eq!(app.drive_action("recalibrate_camera", None), DriveOutcome::Recalibrating);
        assert_eq!(app.drive_action("recalibrate_line", None), DriveOutcome::RecalibratingLine);
        assert_eq!(app.drive_action("reset_steering", None), DriveOutcome::SteeringReset);
        assert_eq!(
            *drive.0.lock().unwrap(),
            vec!["start", "estop true", "speed 1.5", "pause", "recalibrate camera", "recalibrate line", "steering reset"]
        );
        // What goes to the navigator is what it understands.
        for cmd in drive.0.lock().unwrap().iter().filter(|c| !c.starts_with("estop") && !c.starts_with("recalibrate")) {
            robocar_autonomy::commands::parse(cmd).unwrap();
        }
        let html = render_page(&app.audio.status(), &app.drive.snapshot(), None, Some(DriveOutcome::Sent));
        assert!(html.contains("EMERGENCY STOP") && !html.contains("{{"));
        for button in ["value=\"start\"", "value=\"recalibrate_camera\"", "value=\"recalibrate_line\"", "value=\"reset_steering\"", "<b>Calibration</b>"] {
            assert!(html.contains(button), "{button}");
        }
        assert!(!html.contains("http-equiv=\"refresh\""), "nothing to follow: no reloading");
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn the_page_shows_the_line_and_where_it_is() {
        let (app, drive, dir) = test_app("line");
        let mut d = DriveSnapshot { nav_online: true, line_online: true, ..Default::default() };
        d.line = LineView {
            found: true,
            confidence: 0.8,
            points: (0..30).map(|i| (0.5 + i as f32 * 0.1, 0.12)).collect(),
            offset: 0.12,
            range: 2.9,
            segments: 3,
            camera_ready: true,
            colour_state: colour_state::LEARNT,
            colour_rgb: [230, 190, 40],
            calibration: "Line colour learnt from the line in view".into(),
            ..Default::default()
        };
        *drive.1.lock().unwrap() = d.clone();
        let html = render_page(&app.audio.status(), &app.drive.snapshot(), None, None);
        assert!(html.contains("Line <b>seen</b>: it passes the car 0.12 m to the left, 2.9 m of it in view (3 marks)"), "{html}");
        assert!(html.contains("<polyline") && html.contains("rgb(230,190,40)"));
        assert!(html.contains("<b>learnt</b>") && html.contains("Line colour learnt from the line in view"));
        // Not seen; the camera not ready; no detector.
        d.line.found = false;
        *drive.1.lock().unwrap() = d.clone();
        assert!(render_page(&app.audio.status(), &app.drive.snapshot(), None, None).contains("Line <b>not seen</b>"));
        d.line.camera_ready = false;
        *drive.1.lock().unwrap() = d.clone();
        assert!(render_page(&app.audio.status(), &app.drive.snapshot(), None, None).contains("has not found the floor yet"));
        d.line_online = false;
        *drive.1.lock().unwrap() = d;
        assert!(render_page(&app.audio.status(), &app.drive.snapshot(), None, None).contains("is robocar-detector running?"));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_recalibration_shows_its_progress_and_result() {
        let (app, drive, dir) = test_app("recal");
        let page = |d: &DriveSnapshot| {
            *drive.1.lock().unwrap() = d.clone();
            render_page(&app.audio.status(), &app.drive.snapshot(), None, Some(DriveOutcome::RecalibratingLine))
        };
        let mut d = DriveSnapshot { nav_online: true, line_online: true, ..Default::default() };
        d.line.camera_ready = true;
        d.line.colour_state = colour_state::LEARNING;
        d.line.colour_progress = 0.5;
        d.line_recal = Some(RecalView { phase: RecalPhase::Learning, seconds: 0.4 });
        let html = page(&d);
        assert!(html.contains("http-equiv=\"refresh\""), "the page follows the recalibration");
        assert!(html.contains("<progress max=\"100\" value=\"50\">") && html.contains("Recalibrating the line colour: learning"));
        // No line in view: said plainly, and the page keeps following.
        d.line_recal = Some(RecalView { phase: RecalPhase::NoLine, seconds: 3.5 });
        let html = page(&d);
        assert!(html.contains("No yellow line in view") && html.contains("http-equiv=\"refresh\""));
        // Done: the result, and no more reloading.
        d.line.colour_state = colour_state::LEARNT;
        d.line_recal = Some(RecalView { phase: RecalPhase::Done, seconds: 0.93 });
        let html = page(&d);
        assert!(html.contains("Recalibrated the line colour in 0.9 s.") && !html.contains("http-equiv=\"refresh\""));
        // The camera's, the same way; and a detector that does not answer.
        d.camera_recal = Some(RecalView { phase: RecalPhase::Learning, seconds: 1.0 });
        assert!(page(&d).contains("Recalibrating the camera: learning"));
        d.camera_recal = Some(RecalView { phase: RecalPhase::Unanswered, seconds: 4.0 });
        let html = page(&d);
        assert!(html.contains("No answer from the camera") && !html.contains("http-equiv=\"refresh\""));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_second_tap_does_not_release_the_emergency_stop() {
        let (app, drive, dir) = test_app("estop-taps");
        let t0 = Instant::now();
        let at = |ms: u64| t0 + Duration::from_millis(ms);
        let tap = |ms: u64, action: &str| app.drive_action_at(at(ms), action, None);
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
        let html = render_page(&app.audio.status(), &engaged, None, Some(DriveOutcome::ReleaseTooSoon));
        assert!(html.contains("EMERGENCY STOP ENGAGED") && html.contains("value=\"release\"") && html.contains("still engaged: wait 3 seconds"));
        assert_eq!(DriveOutcome::from_code("wait"), Some(DriveOutcome::ReleaseTooSoon));
        for o in DriveOutcome::ALL {
            assert_eq!(DriveOutcome::from_code(o.code()), Some(o));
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
        let html = render_page(&speaking, &offline, None, None);
        for usable in ["value=\"pause\">Pause", "value=\"stop\">Stop", ">Speak through car<", "value=\"Excuse me, please.\">", "value=\"recalibrate_line\">", "value=\"recalibrate_camera\">"] {
            assert!(html.contains(usable), "{usable} is missing or disabled");
        }
        // Without a navigator, only what needs one is greyed out.
        for greyed in ["value=\"start\" disabled>", "value=\"resume\" disabled>", "value=\"speed\" disabled>", "value=\"reset_steering\" disabled>"] {
            assert!(html.contains(greyed), "{greyed}");
        }
        assert_eq!(html.matches(" disabled>").count(), 4);
        let online = DriveSnapshot { nav_online: true, ..Default::default() };
        assert_eq!(render_page(&speaking, &online, None, None).matches(" disabled").count(), 0);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn the_page_says_which_speaker_plays() {
        let (app, _drive, dir) = test_app("speaker");
        let d = DriveSnapshot::default();
        let html = render_page(&app.audio.status(), &d, None, None);
        assert!(html.contains("<p id=\"speaker\">Speaker: <b>none</b></p>"), "{html}");
        assert!(html.contains("No sound output"));

        app.audio.set_speaker(Speaker { kind: SpeakerKind::Bluetooth, name: "JBL <Flip> 5".into(), note: String::new() });
        let html = render_page(&app.audio.status(), &d, None, None);
        assert!(html.contains("Speaker: <b>JBL &lt;Flip&gt; 5</b> (Bluetooth)</p>"), "{html}");

        let wired = Speaker { kind: SpeakerKind::Wired, name: "USB Audio Device".into(), note: "the Bluetooth speaker is away; connecting when it is back".into() };
        assert_eq!(
            speaker_html(&wired),
            "<p id=\"speaker\">Speaker: <b>USB Audio Device</b> (wired) · the Bluetooth speaker is away; connecting when it is back</p>"
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn the_status_api_reports_the_line_and_the_calibrations() {
        let (app, drive, dir) = test_app("api");
        let mut d = DriveSnapshot { nav_online: true, line_online: true, ..Default::default() };
        d.line.found = true;
        d.line.points = vec![(1.0, 0.1), (1.1, 0.1)];
        d.line.colour_state = colour_state::LEARNT;
        d.line_recal = Some(RecalView { phase: RecalPhase::Done, seconds: 0.8 });
        d.steering_state = steering_state::LEARNT;
        d.steering_trim = 0.02;
        *drive.1.lock().unwrap() = d;
        let port = serve_test_app(app);
        let mut s = TcpStream::connect(("127.0.0.1", port)).unwrap();
        s.write_all(b"GET /api/status HTTP/1.1\r\nHost: car\r\nConnection: close\r\n\r\n").unwrap();
        let mut reply = String::new();
        s.read_to_string(&mut reply).unwrap();
        let body: Value = serde_json::from_str(reply.split("\r\n\r\n").nth(1).unwrap()).unwrap();
        assert_eq!(body["line"]["found"], json!(true));
        assert_eq!(body["line"]["colour_state"], json!("learnt"));
        assert_eq!(body["line"]["recalibration"]["phase"], json!("done"));
        assert_eq!(body["line"]["points"][1], json!([1.1f32, 0.1f32]));
        assert_eq!(body["steering"]["state"], json!("learnt"));
        assert_eq!(body["drive"]["camera_recalibration"], Value::Null);
        let _ = std::fs::remove_dir_all(&dir);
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
        let post = |headers: &str| {
            let r = format!("POST /drive HTTP/1.1\r\nHost: car:8000\r\n{headers}Content-Type: application/x-www-form-urlencoded\r\nContent-Length: 12\r\nConnection: close\r\n\r\naction=estop");
            raw_request(port, &r, wait).unwrap()
        };
        for foreign in ["Origin: http://elsewhere.example\r\n", "Origin: http://car:8000.elsewhere.example\r\n", "Referer: http://elsewhere.example/car:8000/\r\n", "Sec-Fetch-Site: cross-site\r\n", ""] {
            assert_eq!(post(foreign), "HTTP/1.1 403 Forbidden", "{foreign:?}");
        }
        assert!(drive.0.lock().unwrap().is_empty());
        assert_eq!(post("Origin: http://car:8000\r\n"), "HTTP/1.1 303 See Other");
        assert_eq!(post("Referer: http://car:8000/?drive=sent\r\n"), "HTTP/1.1 303 See Other");
        assert_eq!(*drive.0.lock().unwrap(), vec!["estop true", "estop true"]);
        // The recalibrate button through the API, as the simulator presses it.
        let api = "POST /api/drive HTTP/1.1\r\nHost: car\r\nX-Car-Request: 1\r\nContent-Length: 31\r\nConnection: close\r\n\r\n{\"action\":\"recalibrate_line\"}  ";
        assert_eq!(raw_request(port, api, wait).unwrap(), "HTTP/1.1 200 OK");
        assert_eq!(drive.0.lock().unwrap().last().map(String::as_str), Some("recalibrate line"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// `[::]` means IPv6 and IPv4. Without IPv6 (this test's machine may have none) the
    /// website still answers on IPv4.
    #[test]
    fn listening_on_every_address_reaches_ipv4_with_or_without_ipv6() {
        let servers = bind("[::]:0").unwrap();
        let addrs: Vec<SocketAddr> = servers.iter().map(|s| s.server_addr().to_ip().unwrap()).collect();
        let port = addrs[0].port();
        assert!(port != 0 && addrs.iter().all(|a| a.port() == port && a.ip().is_unspecified()), "{addrs:?}");
        let ipv6 = std::net::TcpListener::bind("[::1]:0").is_ok();
        assert_eq!(addrs.iter().any(SocketAddr::is_ipv6), ipv6, "{addrs:?}");
        let answer = |client: SocketAddr| {
            let mut c = TcpStream::connect(client).unwrap();
            c.write_all(b"GET / HTTP/1.1\r\nHost: car\r\nConnection: close\r\n\r\n").unwrap();
            let request = servers.iter().find_map(|s| s.recv_timeout(Duration::from_millis(200)).ok().flatten()).expect("a listener got it");
            request.respond(text(200, "ok")).unwrap();
            let mut reply = String::new();
            c.read_to_string(&mut reply).unwrap();
            reply.lines().next().unwrap_or_default().to_string()
        };
        assert_eq!(answer(SocketAddr::from((Ipv4Addr::LOCALHOST, port))), "HTTP/1.1 200 OK");
        if ipv6 {
            assert_eq!(answer(SocketAddr::from((std::net::Ipv6Addr::LOCALHOST, port))), "HTTP/1.1 200 OK");
        }
        // Any other address as it is.
        let one = bind("127.0.0.1:0").unwrap();
        assert_eq!(one.len(), 1);
        assert_eq!(one[0].server_addr().to_ip().unwrap().ip(), std::net::IpAddr::V4(Ipv4Addr::LOCALHOST));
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
}
