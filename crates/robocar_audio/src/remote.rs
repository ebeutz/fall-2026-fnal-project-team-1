//! The website's drive page: driving the car from a browser, beside the game controller.
//!
//! This is the one page of the website with JavaScript ([`SCRIPT_PATH`], a static file
//! served from here; the page's CSP allows that script and no other, and no inline
//! script). Every other page stays script-free.
//!
//! - `GET /drive`: the page. It gives the browser a random session cookie (`car_session`,
//!   HttpOnly, SameSite=Strict) if it has none: no code or password, so anyone who can
//!   reach the website can drive, as anyone could already start a route.
//! - `GET /drive/status`: the car's speed, the governor's reason, the emergency stop, who
//!   drives, and the driver slot as this browser sees it (JSON).
//! - `POST /drive/command`: `{"throttle": -1..1, "steer": -1..1 (+ = right), "turbo":
//!   bool}` while held, `{"release": true}` when let go. Only from the car's own page: the
//!   Host must name the phone and the Origin (or, without one, `Sec-Fetch-Site`) must be
//!   this site ([`may_change`]), and the session cookie must be there.
//!
//! What a command does is `robocar_core::remote`: the car drives only while commands come
//! (hold to drive, `[teleop] web_timeout` = 0.4 s), within the controller's limits, one
//! browser at a time, after the controller and before the navigator. The emergency stop
//! stays the website's own (`POST /drive` with `action=estop`, a plain form that works
//! without JavaScript), open to everyone.

use std::io::{Cursor, Read};
use std::net::IpAddr;

use robocar_autonomy::codes::safety as safety_state;
use robocar_core::drive::{Drive, DriveSnapshot, RemoteInput, RemoteView};
use serde_json::{json, Value};
use tiny_http::{Header, Method, Request, Response};

use crate::web::{escape_html, fill_template, headlight_json, headlight_label, local_host};

pub const PAGE_PATH: &str = "/drive";
pub const SCRIPT_PATH: &str = "/drive.js";
pub const STATUS_PATH: &str = "/drive/status";
pub const COMMAND_PATH: &str = "/drive/command";
/// The session cookie's name.
pub const COOKIE: &str = "car_session";
/// The drive page's Content-Security-Policy: the main page's, plus its own script and
/// requests back to the car.
pub const DRIVE_CSP: &str = "default-src 'none'; script-src 'self'; connect-src 'self'; style-src 'unsafe-inline'; img-src 'self' data:; form-action 'self'; frame-ancestors 'none'; base-uri 'none'";

const PAGE: &str = include_str!("drive.html");
const SCRIPT: &str = include_str!("drive.js");
/// A command is a few dozen bytes.
const MAX_COMMAND_BYTES: u64 = 1024;

type Reply = Response<Cursor<Vec<u8>>>;

fn header(name: &str, value: &str) -> Header {
    Header::from_bytes(name, value).expect("header is valid")
}

fn request_header<'a>(request: &'a Request, name: &'static str) -> Option<&'a str> {
    request.headers().iter().find(|h| h.field.equiv(name)).map(|h| h.value.as_str())
}

fn json_reply(status: u16, body: &Value) -> Reply {
    Response::from_string(body.to_string())
        .with_status_code(status)
        .with_header(header("Content-Type", "application/json"))
        .with_header(header("Cache-Control", "no-store"))
        .with_header(header("X-Content-Type-Options", "nosniff"))
}

/// Whether this module answers `path` asked with `method` (`POST /drive` is the main
/// page's forms, not this).
pub fn handles(path: &str, method: &Method) -> bool {
    matches!((path, method), (PAGE_PATH, Method::Get | Method::Head)) || matches!(path, SCRIPT_PATH | STATUS_PATH | COMMAND_PATH)
}

/// Whether a request that changes something comes from the car's own page, by the
/// phone's address: the Host names the phone (no DNS rebinding), and the Origin is this
/// site's (`http://<Host>`), or, from a browser that sends none, `Sec-Fetch-Site:
/// same-origin`. Stricter than the main page's forms: `X-Car-Request` alone does not do,
/// and a request with neither header is refused. For any page's state-changing requests.
pub fn may_change(request: &Request) -> bool {
    let Some(host) = request_header(request, "Host") else { return false };
    if !local_host(host) {
        return false;
    }
    match request_header(request, "Origin") {
        Some(origin) => origin.strip_prefix("http://").or_else(|| origin.strip_prefix("https://")) == Some(host),
        None => request_header(request, "Sec-Fetch-Site") == Some("same-origin"),
    }
}

/// The browser's session: the `car_session` cookie, if it is one this site could have
/// given (32 hex digits).
pub fn session_id(request: &Request) -> Option<String> {
    request
        .headers()
        .iter()
        .filter(|h| h.field.equiv("Cookie"))
        .flat_map(|h| h.value.as_str().split(';'))
        .filter_map(|c| c.trim().split_once('='))
        .find(|(k, _)| *k == COOKIE)
        .map(|(_, v)| v.trim().to_string())
        .filter(|v| v.len() == 32 && v.bytes().all(|b| b.is_ascii_hexdigit()))
}

/// A new random session id: 128 bits from the system's random source.
fn new_session_id() -> String {
    let mut bytes = [0u8; 16];
    let from_os = std::fs::File::open("/dev/urandom").and_then(|mut f| f.read_exact(&mut bytes)).is_ok();
    if !from_os {
        // No /dev/urandom (not Linux or Android): std's per-process random hash keys.
        use std::hash::{BuildHasher, Hasher};
        for chunk in bytes.chunks_mut(8) {
            let mut h = std::collections::hash_map::RandomState::new().build_hasher();
            h.write_u128(std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_nanos()));
            chunk.copy_from_slice(&h.finish().to_le_bytes()[..chunk.len()]);
        }
    }
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

/// The `Set-Cookie` value for a session: for this site only, not readable by scripts, not
/// sent with requests from other sites; it ends when the browser closes (and is worth
/// nothing after the app restarts).
fn session_cookie(id: &str) -> String {
    format!("{COOKIE}={id}; Path=/; HttpOnly; SameSite=Strict")
}

/// The reply to a request [`handles`] says is this module's. `client`: its address.
pub fn reply(drive: &dyn Drive, request: &mut Request, client: Option<IpAddr>) -> Reply {
    let url = request.url().to_owned();
    let path = url.split('?').next().unwrap_or_default();
    let method = request.method().clone();
    let id = session_id(request);
    // Off here (or a car without it): the page and its endpoints are not there.
    let view = drive.remote_view(id.as_deref().unwrap_or_default());
    if !view.enabled {
        return off_reply(path);
    }
    match (path, method) {
        (PAGE_PATH, Method::Get | Method::Head) => {
            let mut r = Response::from_string(render_page(&drive.snapshot(), &view))
                .with_header(header("Content-Type", "text/html; charset=utf-8"))
                .with_header(header("Cache-Control", "no-store"))
                .with_header(header("Content-Security-Policy", DRIVE_CSP))
                .with_header(header("X-Frame-Options", "DENY"))
                .with_header(header("X-Content-Type-Options", "nosniff"))
                .with_header(header("Referrer-Policy", "same-origin"));
            if id.is_none() {
                r = r.with_header(header("Set-Cookie", &session_cookie(&new_session_id())));
            }
            r
        }
        (SCRIPT_PATH, Method::Get | Method::Head) => Response::from_string(SCRIPT)
            .with_header(header("Content-Type", "text/javascript; charset=utf-8"))
            .with_header(header("Cache-Control", "no-cache"))
            .with_header(header("X-Content-Type-Options", "nosniff")),
        (STATUS_PATH, Method::Get | Method::Head) => json_reply(200, &status_json(&drive.snapshot(), &view)),
        (COMMAND_PATH, Method::Post) => command(drive, request, client, id.as_deref()),
        _ => json_reply(405, &json!({ "error": "Method not allowed" })),
    }
}

fn off_reply(path: &str) -> Reply {
    const WHY: &str = "Website driving is turned off on this car (web_driving = false under [teleop] in robocar.toml). The emergency stop is on the main page.";
    if path == PAGE_PATH {
        let html = format!("<!doctype html><html lang=\"en\"><meta charset=\"utf-8\"><title>Drive</title><p>{}</p><p><a href=\"/\">Back to the car's page</a></p></html>", escape_html(WHY));
        Response::from_string(html)
            .with_status_code(404)
            .with_header(header("Content-Type", "text/html; charset=utf-8"))
            .with_header(header("Content-Security-Policy", "default-src 'none'; frame-ancestors 'none'"))
            .with_header(header("X-Content-Type-Options", "nosniff"))
    } else {
        json_reply(404, &json!({ "error": WHY }))
    }
}

fn command(drive: &dyn Drive, request: &mut Request, client: Option<IpAddr>, id: Option<&str>) -> Reply {
    if !may_change(request) {
        return json_reply(403, &json!({ "error": "Forbidden: only the car's own drive page, opened by the phone's address, may drive" }));
    }
    let Some(id) = id else {
        return json_reply(403, &json!({ "error": "No session: reload the drive page (the browser must keep its cookie)" }));
    };
    if request.body_length().is_some_and(|n| n as u64 > MAX_COMMAND_BYTES) {
        return json_reply(413, &json!({ "error": "Request body too large" }));
    }
    let mut body = Vec::new();
    if request.as_reader().take(MAX_COMMAND_BYTES + 1).read_to_end(&mut body).is_err() || body.len() as u64 > MAX_COMMAND_BYTES {
        return json_reply(400, &json!({ "error": "Bad request body" }));
    }
    let Ok(data) = serde_json::from_slice::<Value>(&body) else {
        return json_reply(400, &json!({ "error": "Expected JSON: {\"throttle\": -1..1, \"steer\": -1..1, \"turbo\": false} or {\"release\": true}" }));
    };
    let input = parse_input(&data);
    let label = client.map_or_else(|| "a browser".to_string(), |c| c.to_canonical().to_string());
    let result = drive.remote_drive(id, &label, input);
    let snapshot = drive.snapshot();
    match result {
        Ok(view) => json_reply(200, &status_json(&snapshot, &view)),
        Err(e) => {
            let mut status = status_json(&snapshot, &drive.remote_view(id));
            status["error"] = json!(e);
            json_reply(409, &status)
        }
    }
}

/// A command's body: None to let go. A number that is missing or not one is 0 (the car
/// also clamps what is out of range).
pub fn parse_input(data: &Value) -> Option<RemoteInput> {
    if data.get("release").and_then(Value::as_bool) == Some(true) {
        return None;
    }
    let num = |k: &str| data.get(k).and_then(Value::as_f64).unwrap_or(0.0);
    Some(RemoteInput { throttle: num("throttle"), steer: num("steer"), turbo: data.get("turbo").and_then(Value::as_bool).unwrap_or(false) })
}

/// Who drives, in a few words, for the browser that asks.
fn who_text(d: &DriveSnapshot, v: &RemoteView) -> String {
    match d.source.as_str() {
        "teleop" => "The controller drives (LB held): this page waits.".into(),
        "web" if v.you => "You are driving.".into(),
        "web" => format!("{} is driving from the website.", v.holder.as_deref().unwrap_or("Another browser")),
        "nav" => "The route drives. Holding the joystick pauses it while you drive.".into(),
        _ => "Nobody drives. Hold the joystick (or a key) to drive.".into(),
    }
}

fn slot_text(v: &RemoteView) -> String {
    match &v.holder {
        Some(h) if !v.you => format!("Someone else ({h}) is driving from the website: you can still press EMERGENCY STOP."),
        _ => String::new(),
    }
}

fn speed_text(d: &DriveSnapshot) -> String {
    let speed = if d.speed.is_finite() { format!("{:.1} m/s", d.speed) } else { "unknown".into() };
    let safety = if d.safety_online { safety_state::name(d.safety_state).to_string() } else { "governor not running".into() };
    let reason = if d.safety_reason.is_empty() { String::new() } else { format!(" ({})", d.safety_reason) };
    // A protection switched off in the settings (`[safety] people`, `cones`) is on the
    // drive page too: the driver is the one it matters to.
    let off: String = d.protections_off.iter().map(|l| format!(" · {l}")).collect();
    format!("Speed {speed} · safety: {safety}{reason}{off}")
}

/// The JSON of `GET /drive/status` (and of a command's answer).
pub fn status_json(d: &DriveSnapshot, v: &RemoteView) -> Value {
    json!({
        "enabled": v.enabled,
        "timeout_s": v.timeout,
        "turbo_allowed": v.turbo,
        "you": v.you,
        "holder": v.holder,
        "website_driving": v.driving,
        "controller": v.controller,
        "driver": d.source,
        "speed": if d.speed.is_finite() { json!(d.speed) } else { Value::Null },
        "safety": safety_state::name(d.safety_state),
        "safety_reason": d.safety_reason,
        "estop": d.estop,
        "camera_online": d.camera_online,
        "who": who_text(d, v),
        "slot": slot_text(v),
        "line": speed_text(d),
        "headlight": headlight_json(d.headlight.as_ref()),
        "protections_off": d.protections_off,
    })
}

fn render_page(d: &DriveSnapshot, v: &RemoteView) -> String {
    let (estop_class, estop_text) = if d.estop { (" class=\"estop-on\"", "EMERGENCY STOP ENGAGED: release it on the car's page") } else { ("", "") };
    let timeout = format!("{:.1}", v.timeout);
    fill_template(
        PAGE,
        &[
            ("estop_class", estop_class),
            ("estop_text", &escape_html(estop_text)),
            ("line", &escape_html(&speed_text(d))),
            ("who", &escape_html(&who_text(d, v))),
            ("slot", &escape_html(&slot_text(v))),
            ("timeout", &timeout),
            ("turbo_hidden", if v.turbo { "" } else { " hidden" }),
            ("headlight", &escape_html(&d.headlight.as_ref().map(headlight_label).unwrap_or_default())),
            ("headlight_hidden", if d.headlight.is_some() { "" } else { " hidden" }),
            ("headlight_class", if d.headlight.is_some_and(|h| h.lit()) { " class=\"lit\"" } else { "" }),
        ],
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn commands_are_read_and_nonsense_is_zero() {
        assert_eq!(parse_input(&json!({"release": true})), None);
        assert_eq!(parse_input(&json!({"throttle": 0.5, "steer": -1, "turbo": true})), Some(RemoteInput { throttle: 0.5, steer: -1.0, turbo: true }));
        assert_eq!(parse_input(&json!({"throttle": "fast", "steer": null})), Some(RemoteInput::default()));
        assert_eq!(parse_input(&json!({"release": false, "throttle": 2})), Some(RemoteInput { throttle: 2.0, ..Default::default() }));
    }

    #[test]
    fn session_ids_are_random_hex() {
        let (a, b) = (new_session_id(), new_session_id());
        assert!(a.len() == 32 && a.bytes().all(|c| c.is_ascii_hexdigit()) && a != b);
        assert!(session_cookie(&a).contains("HttpOnly") && session_cookie(&a).contains("SameSite=Strict"));
    }

    #[test]
    fn the_page_has_its_script_and_no_inline_one() {
        let html = render_page(&DriveSnapshot::default(), &RemoteView { enabled: true, timeout: 0.4, ..Default::default() });
        assert!(html.contains("<script src=\"/drive.js\" defer></script>"));
        assert_eq!(html.matches("<script").count(), 1, "one script, from its file");
        assert!(html.contains("<img") && html.contains("src=\"/camera.mjpg\"") && html.contains("alt=\"camera feed unavailable\""));
        assert!(html.contains("<form id=\"estop\" method=\"post\" action=\"/drive\">") && html.contains("value=\"estop\""));
        for handler in [" onclick=", " onload=", " onsubmit=", " onerror=", "javascript:"] {
            assert!(!html.contains(handler), "inline script: {handler}");
        }
        assert!(!html.contains("{{"), "{html}");
    }
}
