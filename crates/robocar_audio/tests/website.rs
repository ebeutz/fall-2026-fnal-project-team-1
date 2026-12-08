//! The phone website, black box: the real server (`web::serve`) on a local port, a fake car
//! behind it, raw HTTP in front. Every endpoint and action with valid, missing, malformed,
//! oversized and hostile input, the rule that only the page itself may post, the emergency
//! stop's 3-second release rule, and requests that arrive together, slowly or broken.

mod common;

use std::io::{Read, Write};
use std::net::{Shutdown, TcpStream};
use std::sync::atomic::Ordering;
use std::thread;
use std::time::{Duration, Instant};

use common::*;
use robocar_audio::web::ESTOP_RELEASE_HOLD;
use robocar_core::drive::{DriveSnapshot, SeenObject};
use robocar_core::headlight::{HeadlightView, Lamp, TorchMode};
use robocar_core::lidar::LidarView;
use serde_json::{json, Value};

const ROUTE_CSV: &str = "32.8801,-117.2340\n32.8805,-117.2345\n32.8810,-117.2350";
const ROUTE_GPX: &str = r#"<?xml version="1.0"?><gpx><trk><name>Campus Loop</name><trkseg><trkpt lat="32.8801" lon="-117.2340"/><trkpt lat="32.8805" lon="-117.2345"/></trkseg></trk></gpx>"#;
const ROUTE_KML: &str = "<kml><Placemark><LineString><coordinates>-117.2340,32.8801 -117.2345,32.8805</coordinates></LineString></Placemark></kml>";
const ROUTE_GEOJSON: &str = r#"{"type":"LineString","coordinates":[[-117.2340,32.8801],[-117.2345,32.8805]]}"#;

/// Every command the website gave the car must be one the navigator takes.
fn assert_navigator_takes(cmds: &[String]) {
    for c in cmds {
        // The car itself takes these (robocar_core::car), not the navigator.
        if c.starts_with("estop ") || c.starts_with("headlight ") || ["recalibrate camera", "calibrate compass", "reset steering"].contains(&c.as_str()) {
            continue;
        }
        robocar_autonomy::commands::parse(c).unwrap_or_else(|e| panic!("the navigator refuses {c:?}: {e}"));
    }
}

// ---------------------------------------------------------------------------------------
// Endpoints and methods

const POST_ONLY: [&str; 14] = ["/speak", "/music", "/auto", "/drive", "/record", "/route", "/simulator", "/headlight", "/api/speak", "/api/music", "/api/drive", "/api/route", "/api/simulator", "/api/headlight"];

#[test]
fn every_endpoint_answers_its_methods_and_nothing_else() {
    let s = site("methods");
    // The page and the status, with their headers.
    let page = s.get("/");
    assert_eq!(page.status, 200);
    assert_eq!(page.header("Content-Type"), Some("text/html; charset=utf-8"));
    assert_eq!(page.header("X-Frame-Options"), Some("DENY"));
    assert_eq!(page.header("Cache-Control"), Some("no-store"));
    let csp = page.header("Content-Security-Policy").expect("CSP");
    assert!(csp.contains("default-src 'none'") && csp.contains("form-action 'self'") && csp.contains("frame-ancestors 'none'"), "{csp}");
    assert!(!page.text().contains("<script"), "the page is meant to work without JavaScript");
    let status = s.get("/api/status");
    assert_eq!(status.status, 200);
    assert_eq!(status.header("Content-Type"), Some("application/json"));
    assert_eq!(status.header("Cache-Control"), Some("no-store"));
    assert_eq!(s.get("/api/status?anything=1").status, 200);
    assert_eq!(s.get("/?r=ok&d=sent").status, 200);
    for path in ["/", "/api/status"] {
        let head = raw(s.port, &request("HEAD", path, &[], b""));
        assert_eq!(head.status, 200, "HEAD {path}");
        assert!(head.body.is_empty(), "HEAD {path} sent a body");
    }

    // Posting endpoints refuse other methods, even from a trusted client.
    for path in POST_ONLY {
        // GET /drive is the drive page (website_driving.rs); this car has no website
        // driving, so it is not there.
        let get = if path == "/drive" { 404 } else { 405 };
        assert_eq!(s.get(path).status, get, "GET {path}");
        for method in ["PUT", "DELETE", "PATCH", "OPTIONS"] {
            let r = raw(s.port, &request(method, path, &[("X-Car-Request", "1")], b""));
            assert_eq!(r.status, 405, "{method} {path}");
            assert!(r.header("Access-Control-Allow-Origin").is_none(), "{method} {path} allows another origin");
        }
    }
    for path in ["/", "/api/status"] {
        let r = raw(s.port, &request("POST", path, &[("X-Car-Request", "1")], b""));
        assert_eq!(r.status, 405, "POST {path}");
    }
    // A CORS preflight gets nothing that would let another site send X-Car-Request.
    let pre = raw(
        s.port,
        &request("OPTIONS", "/api/drive", &[("Origin", "http://evil.example"), ("Access-Control-Request-Method", "POST"), ("Access-Control-Request-Headers", "x-car-request")], b""),
    );
    assert!(pre.status >= 400 && pre.header("Access-Control-Allow-Origin").is_none() && pre.header("Access-Control-Allow-Headers").is_none());

    // Unknown paths, look-alikes and traversal attempts.
    for path in ["/api", "/api/", "/api/status/", "/index.html", "/../etc/passwd", "/%2e%2e/%2e%2e/etc/passwd", "//api/status", "/API/STATUS", "/routes/loop.gpx", "/music/a.mp3", "/favicon.ico"] {
        assert_eq!(s.get(path).status, 404, "GET {path}");
    }
    assert!(s.car.log().is_empty());
}

// ---------------------------------------------------------------------------------------
// Who may post

#[test]
fn only_the_page_itself_or_a_script_with_the_header_may_post() {
    let s = site("origin");
    let post = |headers: &[(&str, &str)], body: &[u8]| {
        let mut h = vec![("Host", "192.168.1.23:8000"), ("Content-Type", "application/x-www-form-urlencoded")];
        h.extend_from_slice(headers);
        raw(s.port, &request("POST", "/drive", &h, body)).status
    };
    let estop = |headers: &[(&str, &str)]| post(headers, b"action=estop");
    let allowed: &[&[(&str, &str)]] = &[
        &[("X-Car-Request", "1")],
        &[("x-car-request", "1")],
        &[("Origin", "http://192.168.1.23:8000")],
        &[("Referer", "http://192.168.1.23:8000/")],
        &[("Referer", "http://192.168.1.23:8000/?d=sent#drive")],
        &[("Sec-Fetch-Site", "same-origin")],
        // A script on another site cannot send the header without a preflight, which fails.
        &[("X-Car-Request", "1"), ("Origin", "http://evil.example")],
    ];
    for h in allowed {
        assert_eq!(estop(h), 303, "{h:?}");
    }
    assert_eq!(s.car.take_log().len(), allowed.len());
    let refused: &[&[(&str, &str)]] = &[
        &[],
        &[("X-Car-Request", "0")],
        &[("X-Car-Request", "true")],
        &[("X-Car-Request", "")],
        &[("X-Car-Request", "11")],
        &[("Origin", "null")],
        &[("Origin", "http://evil.example")],
        &[("Origin", "http://192.168.1.23:8001")],
        &[("Origin", "http://192.168.1.23")],
        &[("Origin", "http://192.168.1.23:8000.evil.example")],
        &[("Origin", "http://192.168.1.23:8000@evil.example")],
        &[("Origin", "192.168.1.23:8000")],
        &[("Referer", "http://evil.example/192.168.1.23:8000/")],
        &[("Referer", "http://192.168.1.23:80001/")],
        &[("Referer", "http://192.168.1.23:8000.evil.example/")],
        &[("Sec-Fetch-Site", "cross-site")],
        &[("Sec-Fetch-Site", "same-site")],
        &[("Sec-Fetch-Site", "none")],
        // The Origin header decides when there is one.
        &[("Origin", "http://evil.example"), ("Sec-Fetch-Site", "same-origin")],
        &[("Origin", "http://evil.example"), ("Referer", "http://192.168.1.23:8000/")],
    ];
    for h in refused {
        for body in [&b"action=release"[..], b"action=pause", b"action=start&route=loop", b"action=goto&target=1,2", b"action=delete&route=loop", b""] {
            assert_eq!(post(h, body), 403, "{h:?} {}", String::from_utf8_lossy(body));
        }
    }
    assert!(s.car.log().is_empty(), "a refused post reached the car: {:?}", s.car.log());
    // Without a Host header nothing is "this host": only the header lets a post through.
    let no_host = b"POST /drive HTTP/1.0\r\nOrigin: http://192.168.1.23:8000\r\nContent-Length: 14\r\n\r\naction=release";
    assert_eq!(raw(s.port, no_host).status, 403);
    assert!(s.car.log().is_empty());

    // Engaging the emergency stop is the exception: whoever asks, it stops the car. A
    // browser that sends none of the headers used to get 403 on the page's own E-STOP.
    for h in refused {
        assert_eq!(estop(h), 303, "{h:?}");
    }
    assert_eq!(s.car.take_log(), vec!["estop true"; refused.len()]);
    let no_host = b"POST /drive HTTP/1.0\r\nContent-Length: 12\r\n\r\naction=estop";
    assert_eq!(raw(s.port, no_host).status, 303);
    let api = |headers: &[(&str, &str)], body: &str| raw(s.port, &request("POST", "/api/drive", &[&[("Host", "192.168.1.23:8000")], headers].concat(), body.as_bytes())).status;
    assert_eq!(api(&[], r#"{"action":"estop"}"#), 200);
    assert_eq!(api(&[("Origin", "http://evil.example")], r#"{"action":"estop","route":"loop"}"#), 200);
    assert_eq!(s.car.take_log(), vec!["estop true"; 3]);
    // Only the stop itself: not a release, another action, or the stop's look-alikes.
    for body in [r#"{"action":"release"}"#, r#"{"action":"ESTOP"}"#, r#"{"action":"estop "}"#, r#"{"action":["estop"]}"#, r#"{"estop":true}"#, "action=estop", "", "{"] {
        assert_eq!(api(&[("Origin", "http://evil.example")], body), 403, "{body}");
    }
    for body in ["action=estop ", "action=ESTOP", "actions=estop", "action=release&action=estop"] {
        assert_eq!(post(&[], body.as_bytes()), 403, "{body}");
    }
    // Other endpoints do not stop the car, so they stay closed.
    for path in ["/record", "/route", "/music", "/speak", "/auto", "/api/route", "/api/music", "/api/speak"] {
        assert_eq!(raw(s.port, &request("POST", path, &[("Host", "192.168.1.23:8000")], b"action=estop")).status, 403, "{path}");
    }
    assert!(s.car.log().is_empty(), "{:?}", s.car.log());
    // A forged stop counts as a tap: the release waits 3 s after it, as after any tap.
    assert_eq!(s.api("/api/drive", r#"{"action":"release"}"#).status, 409);
}

/// DNS rebinding: a web site whose name an attacker points at the phone's address shares
/// an origin with the phone as far as the browser knows, so it could read the status (the
/// car's position) and post with a matching Origin. Its requests carry its own name in the
/// Host header; the phone is reached by its address (or a name only the local network
/// resolves), so a Host with a public DNS name is refused.
#[test]
fn a_public_dns_name_pointed_at_the_phone_is_refused() {
    let s = site("rebinding");
    let public = ["evil.example:8000", "evil.example", "car.attacker.com:8000", "192.168.1.23.nip.io:8000", "EVIL.EXAMPLE.:8000"];
    for host in public {
        let origin = format!("http://{host}");
        for body in [&br#"{"action":"release"}"#[..], br#"{"action":"pause"}"#, br#"{"action":"start","route":"loop"}"#] {
            let post = raw(s.port, &request("POST", "/api/drive", &[("Host", host), ("Origin", &origin), ("X-Car-Request", "1")], body));
            assert_eq!(post.status, 403, "POST with Host {host}");
        }
        let form = raw(s.port, &request("POST", "/drive", &[("Host", host), ("Origin", &origin)], b"action=release"));
        assert_eq!(form.status, 403, "form post with Host {host}");
        let get = raw(s.port, &request("GET", "/api/status", &[("Host", host)], b""));
        assert_eq!(get.status, 403, "GET /api/status with Host {host}: the car's position would leak");
        assert_eq!(raw(s.port, &request("GET", "/", &[("Host", host)], b"")).status, 403, "GET / with Host {host}");
    }
    assert!(s.car.log().is_empty());
    // Addresses and local names keep working.
    for host in ["192.168.1.23:8000", "10.0.0.5", "[fe80::1]:8000", "[fd00::2]", "localhost:8000", "car:8000", "robocar.local:8000", "pixel.lan:8000", "127.0.0.1:8000"] {
        let get = raw(s.port, &request("GET", "/api/status", &[("Host", host)], b""));
        assert_eq!(get.status, 200, "GET with Host {host}");
        let origin = format!("http://{host}");
        let post = raw(s.port, &request("POST", "/drive", &[("Host", host), ("Origin", &origin), ("Content-Type", "application/x-www-form-urlencoded")], b"action=pause"));
        assert_eq!(post.status, 303, "page post with Host {host}");
    }
    // A client that sends no Host (HTTP/1.0, a script) may still read the status.
    assert_eq!(raw(s.port, b"GET /api/status HTTP/1.0\r\n\r\n").status, 200);
    // Engaging the emergency stop works by any name: a forged stop only stops the car.
    s.car.take_log();
    for host in public {
        let origin = format!("http://{host}");
        assert_eq!(raw(s.port, &request("POST", "/api/drive", &[("Host", host), ("Origin", &origin)], br#"{"action":"estop"}"#)).status, 200, "{host}");
        assert_eq!(raw(s.port, &request("POST", "/drive", &[("Host", host)], b"action=estop")).status, 303, "{host}");
    }
    assert_eq!(s.car.log(), vec!["estop true"; 2 * public.len()]);
}

// ---------------------------------------------------------------------------------------
// Driving

#[test]
fn json_drive_api_takes_every_action_and_refuses_the_rest() {
    let s = site("api-drive");
    std::fs::write(s.routes.join("loop.csv"), ROUTE_CSV).unwrap();
    let cases: &[(&str, u16, &[&str])] = &[
        (r#"{"action":"estop"}"#, 200, &["estop true"]),
        (r#"{"action":"pause"}"#, 200, &["pause"]),
        (r#"{"action":"resume"}"#, 200, &["resume"]),
        (r#"{"action":"stop"}"#, 200, &["stop"]),
        (r#"{"action":"start"}"#, 200, &["start"]),
        (r#"{"action":"start","route":""}"#, 200, &["start"]),
        // null is no route, as a missing key is (it used to look for a route called "null").
        (r#"{"action":"start","route":null}"#, 200, &["start"]),
        (r#"{"action":"start","route":"loop"}"#, 200, &["start loop"]),
        (r#"{"action":"start","route":" loop "}"#, 200, &["start loop"]),
        (r#"{"action":"start","route":"../loop"}"#, 200, &["start loop"]),
        (r#"{"action":"start","route":"loop.gpx"}"#, 200, &["start loop"]),
        (r#"{"action":"start","route":"nope"}"#, 404, &[]),
        (r#"{"action":"start","route":"../../etc/passwd"}"#, 404, &[]),
        (r#"{"action":"start","route":"...."}"#, 404, &[]),
        (r#"{"action":"start","route":5}"#, 404, &[]),
        (r#"{"action":"load","route":"loop"}"#, 200, &["load loop"]),
        (r#"{"action":"load"}"#, 400, &[]),
        (r#"{"action":"reverse"}"#, 200, &["reverse", "start"]),
        (r#"{"action":"speed","speed":1.5}"#, 200, &["speed 1.5"]),
        (r#"{"action":"speed","speed":"2"}"#, 200, &["speed 2"]),
        (r#"{"action":"speed","speed":0.1}"#, 200, &["speed 0.1"]),
        (r#"{"action":"speed","speed":10}"#, 200, &["speed 10"]),
        (r#"{"action":"speed","speed":0.09}"#, 400, &[]),
        (r#"{"action":"speed","speed":10.01}"#, 400, &[]),
        (r#"{"action":"speed","speed":-1}"#, 400, &[]),
        (r#"{"action":"speed","speed":"NaN"}"#, 400, &[]),
        (r#"{"action":"speed","speed":"inf"}"#, 400, &[]),
        (r#"{"action":"speed","speed":1e999}"#, 400, &[]),
        (r#"{"action":"speed","speed":true}"#, 400, &[]),
        (r#"{"action":"speed","speed":null}"#, 400, &[]),
        (r#"{"action":"speed"}"#, 400, &[]),
        (r#"{"action":"goto","target":"32.88,-117.23"}"#, 200, &["goto 32.8800000,-117.2300000"]),
        (r#"{"action":"goto","target":"https://www.google.com/maps/dir/32.8801,-117.2340/32.8811,-117.2350"}"#, 200, &["goto 32.8811000,-117.2350000"]),
        (r#"{"action":"goto","target":"  "}"#, 400, &[]),
        (r#"{"action":"goto","target":"somewhere nice"}"#, 400, &[]),
        // ("91,0" is read as lon,lat; this is neither way round.)
        (r#"{"action":"goto","target":"100,200"}"#, 400, &[]),
        (r#"{"action":"goto"}"#, 400, &[]),
        (r#"{"action":"calibrate_compass"}"#, 200, &["calibrate compass"]),
        (r#"{"action":"reset_steering"}"#, 200, &["reset steering"]),
        (r#"{"action":"recalibrate_camera"}"#, 200, &["recalibrate camera"]),
        (r#"{"action":"launch"}"#, 400, &[]),
        (r#"{"action":"ESTOP"}"#, 400, &[]),
        (r#"{"action":"start loop"}"#, 400, &[]),
        (r#"{"action":"estop\nstart"}"#, 400, &[]),
        (r#"{"action":7}"#, 400, &[]),
        (r#"{"action":null}"#, 400, &[]),
        (r#"{}"#, 400, &[]),
        (r#"[]"#, 400, &[]),
        (r#""estop""#, 400, &[]),
        (r#"{"action":"estop""#, 400, &[]),
        ("action=estop", 400, &[]),
        ("", 400, &[]),
    ];
    for (body, status, cmds) in cases {
        let r = s.api("/api/drive", body);
        assert_eq!(r.status, *status, "{body}: {}", r.text());
        let v = r.json();
        if *status == 200 {
            assert_eq!(v["ok"], json!(true), "{body}");
            assert!(v["result"].is_string(), "{body}");
        } else {
            assert!(v["error"].is_string() && v.get("ok").is_none(), "{body}: {v}");
        }
        let log = s.car.take_log();
        assert_eq!(log, cmds.iter().map(|c| c.to_string()).collect::<Vec<_>>(), "{body}");
        assert_navigator_takes(&log);
    }
    // Non-UTF-8 JSON is refused, not guessed at.
    let r = raw(s.port, &request("POST", "/api/drive", &[("X-Car-Request", "1")], b"{\"action\":\"\xff\xfe\"}"));
    assert_eq!(r.status, 400);
    // Deleting through the API.
    assert_eq!(s.api("/api/drive", r#"{"action":"delete","route":"loop"}"#).status, 200);
    assert_eq!(s.api("/api/drive", r#"{"action":"delete","route":"loop"}"#).status, 404);
    assert_eq!(s.api("/api/drive", r#"{"action":"delete","route":"../.."}"#).status, 400);
    assert_eq!(s.api("/api/drive", r#"{"action":"delete"}"#).status, 400);
    // The car refusing a command is an error, not "sent".
    s.car.broken.store(true, Ordering::SeqCst);
    for action in ["estop", "pause"] {
        let r = s.api("/api/drive", &format!(r#"{{"action":"{action}"}}"#));
        assert_eq!(r.status, 500, "{action}");
    }
    let r = s.api("/api/drive", r#"{"action":"reverse"}"#);
    assert_eq!(r.status, 500);
    assert!(s.car.log().is_empty());
}

#[test]
fn page_forms_redirect_back_with_the_result_where_it_belongs() {
    let s = site("forms");
    std::fs::write(s.routes.join("loop.gpx"), robocar_autonomy::route::parse(ROUTE_CSV, "loop").unwrap().to_gpx()).unwrap();
    let cases: &[(&str, &str, &str)] = &[
        ("/drive", "action=estop", "/?d=estop#top"),
        ("/drive", "action=pause", "/?d=sent#drive"),
        ("/drive", "route=loop&action=start", "/?d=sent#drive"),
        ("/drive", "route=nope&action=start", "/?d=no-route#drive"),
        ("/drive", "speed=1.5&action=speed", "/?d=sent#drive"),
        ("/drive", "speed=&action=speed", "/?d=bad-request#drive"),
        ("/drive", "target=32.88%2C-117.23&action=goto", "/?d=sent#drive"),
        ("/drive", "action=recalibrate_camera", "/?d=recalibrating#camera"),
        ("/drive", "action=calibrate_compass", "/?d=sent#sensors"),
        ("/drive", "action=reset_steering", "/?d=sent#sensors"),
        ("/drive", "action=nonsense", "/?d=bad-request#drive"),
        ("/drive", "", "/?d=bad-request#drive"),
        ("/drive", "%%%%=&&&", "/?d=bad-request#drive"),
        ("/record", "name=walk&action=start", "/?d=sent#routes"),
        ("/record", "name=stop&action=start", "/?d=bad-name#routes"),
        ("/record", "name=%3C%2F%3E&action=start", "/?d=bad-name#routes"),
        ("/record", "name=&action=start", "/?d=bad-name#routes"),
        ("/record", "action=mark", "/?d=sent#routes"),
        ("/record", "action=stop", "/?d=sent#routes"),
        ("/record", "action=cancel", "/?d=sent#routes"),
        ("/record", "action=nope", "/?d=bad-request#routes"),
        ("/auto", "music=off", "/?r=ok#music"),
        ("/auto", "announce=off", "/?r=ok#speech"),
        ("/auto", "", "/?r=bad-action#music"),
        ("/music", "action=volume&value=50", "/?r=ok#music"),
        ("/music", "action=volume&value=150", "/?r=bad-volume#music"),
        ("/music", "action=volume&value=-1", "/?r=bad-volume#music"),
        ("/music", "action=volume&value=abc", "/?r=bad-volume#music"),
        ("/music", "action=volume&value=NaN", "/?r=bad-volume#music"),
        ("/music", "action=volume", "/?r=bad-volume#music"),
        ("/music", "action=play&track=nothing.mp3", "/?r=bad-track#music"),
        ("/music", "action=play", "/?r=bad-track#music"),
        // Nothing is playing here: pause says so (it used to say "Command accepted" and
        // set "paused", which held back the situation music).
        ("/music", "action=pause", "/?r=nothing-playing#music"),
        ("/music", "action=resume", "/?r=ok#music"),
        ("/music", "action=stop", "/?r=ok#music"),
        ("/music", "action=dance", "/?r=bad-action#music"),
        ("/speak", "text=Hello", "/?r=no-audio#speech"),
        ("/speak", "text=", "/?r=speech-rejected#speech"),
    ];
    for (path, body, location) in cases {
        let r = s.form(path, body);
        assert_eq!(r.status, 303, "{path} {body}");
        assert_eq!(r.header("Location"), Some(*location), "{path} {body}");
        // The page it leads to shows the message for that code.
        let shown = s.get(location.split('#').next().unwrap());
        assert_eq!(shown.status, 200);
    }
    assert_navigator_takes(&s.car.log());
    // The volume set on the page shows on it, and in the status.
    assert_eq!(s.status()["volume"], json!(0.5));
    assert!(s.page().contains("Current: 50%"));
    // Unknown or forged result codes show nothing of themselves.
    let page = s.get("/?d=%3Cscript%3E&r=%3Cb%3E").text();
    assert!(!page.contains("<script>") && !page.contains("%3C") && page.contains("Connected"));
}

// ---------------------------------------------------------------------------------------
// Routes

fn multipart(boundary: &str, parts: &[(&str, Option<&str>, &[u8])]) -> Vec<u8> {
    let mut b = Vec::new();
    for (name, filename, data) in parts {
        b.extend(format!("--{boundary}\r\n").bytes());
        match filename {
            Some(f) => b.extend(format!("Content-Disposition: form-data; name=\"{name}\"; filename=\"{f}\"\r\nContent-Type: application/octet-stream\r\n\r\n").bytes()),
            None => b.extend(format!("Content-Disposition: form-data; name=\"{name}\"\r\n\r\n").bytes()),
        }
        b.extend_from_slice(data);
        b.extend(b"\r\n");
    }
    b.extend(format!("--{boundary}--\r\n").bytes());
    b
}

fn upload(s: &Site, content_type: &str, body: &[u8]) -> Reply {
    raw(s.port, &request("POST", "/route", &[("Origin", "http://127.0.0.1:8000"), ("Content-Type", content_type)], body))
}

fn files_in(dir: &std::path::Path) -> Vec<String> {
    let mut v: Vec<String> = std::fs::read_dir(dir).unwrap().flatten().map(|e| e.file_name().to_string_lossy().into_owned()).collect();
    v.sort();
    v
}

#[test]
fn routes_upload_in_every_format_and_never_outside_the_routes_folder() {
    let s = site("routes");
    // The API: every format the README names.
    for (name, text, waypoints) in [("csv", ROUTE_CSV, 3), ("gpx", ROUTE_GPX, 2), ("kml", ROUTE_KML, 2), ("geojson", ROUTE_GEOJSON, 2), ("link", "https://www.google.com/maps/dir/32.8801,-117.2340/32.8811,-117.2350", 2)] {
        let r = s.api(&format!("/api/route?name={name}"), text);
        assert_eq!(r.status, 200, "{name}: {}", r.text());
        assert_eq!(robocar_audio::web::load_route(&s.routes, name).unwrap().waypoints.len(), waypoints, "{name}");
    }
    // A byte-order mark in front (Windows editors) is fine.
    assert_eq!(s.api("/api/route?name=bom", &format!("\u{feff}{ROUTE_GPX}")).status, 200);
    // No name: the route's own, sanitized; else "route".
    assert_eq!(s.api("/api/route", ROUTE_GPX).status, 200);
    assert!(s.routes.join("Campus_Loop.gpx").exists());
    assert_eq!(s.api("/api/route", ROUTE_CSV).status, 200);
    assert!(s.routes.join("route.gpx").exists());
    // Names that try to leave the folder, or carry markup, end up as plain file names inside it.
    for (asked, stored) in [("../../etc/evil", "etcevil"), ("..%2F..%2Fescape", "..escape"), ("%3Cscript%3Ealert(1)%3C%2Fscript%3E", "scriptalert1script"), ("a%00b", "ab"), ("C%3A%5Cwin", "Cwin"), (".hidden", "hidden"), ("%E2%80%AEevil", "evil")] {
        let r = s.api(&format!("/api/route?name={asked}"), ROUTE_CSV);
        assert_eq!(r.status, 200, "{asked}");
        let expected = robocar_autonomy::route::sanitize_name(stored).unwrap();
        assert!(s.routes.join(format!("{expected}.gpx")).exists(), "{asked} -> {:?}", files_in(&s.routes));
    }
    assert!(!s.dir.path().join("etc").exists() && !s.dir.path().join("escape.gpx").exists());
    for f in files_in(&s.routes) {
        assert!(f.ends_with(".gpx") && !f.starts_with('.') && f.chars().all(|c| c.is_ascii_alphanumeric() || "-_.".contains(c)), "{f}");
    }
    // A name with nothing usable in it.
    assert_eq!(s.api("/api/route?name=....", ROUTE_CSV).status, 400);
    assert_eq!(s.api("/api/route?name=%2F%2F%2F", ROUTE_CSV).status, 400);
    // Not a route.
    for bad in ["", "   ", "hello world", "<gpx></gpx>", "{\"type\":\"Point\"}", "999,999\n1000,1000"] {
        let r = s.api("/api/route?name=bad", bad);
        assert_eq!(r.status, 400, "{bad:?}");
    }
    let r = raw(s.port, &request("POST", "/api/route?name=bin", &[("X-Car-Request", "1")], b"\xff\xfe\x00<\x00g\x00p\x00x"));
    assert_eq!(r.status, 400);
    assert!(!s.routes.join("bad.gpx").exists() && !s.routes.join("bin.gpx").exists());
    // A long name is cut (at MAX_NAME_BYTES bytes, with a hash of the whole name, so two
    // long names that start alike stay two routes; it used to be cut at 64 characters).
    let long = "x".repeat(200);
    assert_eq!(s.api(&format!("/api/route?name={long}"), ROUTE_CSV).status, 200);
    let stored = robocar_autonomy::route::sanitize_name(&long).unwrap();
    assert!(stored.starts_with(&"x".repeat(64)) && stored.len() <= robocar_autonomy::route::MAX_NAME_BYTES, "{stored}");
    assert!(s.routes.join(format!("{stored}.gpx")).exists(), "{:?}", files_in(&s.routes));
    // Everything stored is listed, and listed names start.
    let listed: Vec<String> = serde_json::from_value(s.status()["routes"].clone()).unwrap();
    assert!(listed.contains(&"csv".to_string()) && listed.contains(&"Campus_Loop".to_string()));
    for name in &listed {
        assert_eq!(s.api("/api/drive", &json!({"action":"start","route":name}).to_string()).status, 200, "{name}");
    }
    assert_navigator_takes(&s.car.log());
}

#[test]
fn the_page_upload_form_takes_files_pasted_text_and_deletions() {
    let s = site("multipart");
    let ct = "multipart/form-data; boundary=XyZ";
    // A file without a name: named after the file, whatever path the browser sent.
    let r = upload(&s, ct, &multipart("XyZ", &[("name", None, b""), ("file", Some("C:\\Users\\me\\..\\Campus run.kml"), ROUTE_KML.as_bytes()), ("text", None, b"")]));
    assert_eq!(r.header("Location"), Some("/?d=saved#routes"));
    // (Windows browsers send the whole path, with backslashes.)
    assert_eq!(files_in(&s.routes), vec!["Campus_run.gpx"]);
    let r = upload(&s, ct, &multipart("XyZ", &[("file", Some("../../../evil.kml"), ROUTE_KML.as_bytes())]));
    assert_eq!(r.header("Location"), Some("/?d=saved#routes"));
    assert!(s.routes.join("evil.gpx").exists() && !s.dir.path().join("evil.gpx").exists());
    // Pasted text with a name; a file and text: the file wins.
    let r = upload(&s, ct, &multipart("XyZ", &[("name", None, b"pasted"), ("file", Some(""), b""), ("text", None, ROUTE_CSV.as_bytes())]));
    assert_eq!(r.header("Location"), Some("/?d=saved#routes"));
    assert_eq!(robocar_audio::web::load_route(&s.routes, "pasted").unwrap().waypoints.len(), 3);
    let r = upload(&s, ct, &multipart("XyZ", &[("name", None, b"both"), ("file", Some("x.kml"), ROUTE_KML.as_bytes()), ("text", None, ROUTE_CSV.as_bytes())]));
    assert_eq!(r.header("Location"), Some("/?d=saved#routes"));
    assert_eq!(robocar_audio::web::load_route(&s.routes, "both").unwrap().waypoints.len(), 2);
    // Quoted boundary (as some browsers send it).
    let r = upload(&s, "multipart/form-data; boundary=\"q q\"", &multipart("q q", &[("name", None, b"quoted"), ("text", None, ROUTE_CSV.as_bytes())]));
    assert_eq!(r.header("Location"), Some("/?d=saved#routes"));
    // Nothing to save; a broken body; the wrong boundary.
    for body in [
        multipart("XyZ", &[("name", None, b"empty"), ("file", Some(""), b""), ("text", None, b"  ")]),
        b"--XyZ\r\nContent-Disposition: form-data; name=\"text\"\r\n\r\n32.88,-117.23".to_vec(),
        multipart("Other", &[("text", None, ROUTE_CSV.as_bytes())]),
        b"garbage".to_vec(),
        Vec::new(),
    ] {
        let r = upload(&s, ct, &body);
        assert_eq!(r.header("Location"), Some("/?d=bad-route#routes"), "{:?}", String::from_utf8_lossy(&body));
    }
    assert!(!s.routes.join("empty.gpx").exists());
    // A form without enctype (url-encoded).
    let r = s.form("/route", &format!("name=plain&text={}", enc(ROUTE_CSV)));
    assert_eq!(r.header("Location"), Some("/?d=saved#routes"));
    // Deleting, both ways.
    let r = upload(&s, ct, &multipart("XyZ", &[("name", None, b"pasted"), ("action", None, b"delete")]));
    assert_eq!(r.header("Location"), Some("/?d=deleted#routes"));
    assert_eq!(s.form("/route", "name=plain&action=delete").header("Location"), Some("/?d=deleted#routes"));
    assert_eq!(s.form("/route", "name=plain&action=delete").header("Location"), Some("/?d=no-route#routes"));
    assert_eq!(s.form("/route", "name=..&action=delete").header("Location"), Some("/?d=bad-name#routes"));
    assert_eq!(s.form("/drive", "route=both&action=delete").header("Location"), Some("/?d=deleted#routes"));
    assert!(!s.routes.join("both.gpx").exists());
}

/// What the website saves under a name must be what the navigator then drives under it.
/// The navigator (`robocar_core::navigator::load_route`) takes the first file with that
/// stem whatever its extension; the website only replaced or deleted files with a route
/// extension, so a "loop.bak" (or "loop" without one) left on the phone was driven
/// instead of the route just uploaded, while the page showed the upload.
#[test]
fn the_route_saved_or_deleted_is_the_route_the_navigator_drives() {
    let s = site("nav-agree");
    let old = "32.70,-117.10\n32.701,-117.101";
    for stray in ["loop.bak", "loop", "loop.GPX", "loop.Kml"] {
        std::fs::write(s.routes.join(stray), old).unwrap();
        assert_eq!(s.api("/api/route?name=loop", ROUTE_CSV).status, 200, "{stray}");
        let driven = robocar_core::navigator::load_route(&s.routes, "loop").unwrap_or_else(|e| panic!("{stray}: {e}"));
        let shown = robocar_audio::web::load_route(&s.routes, "loop").unwrap();
        assert_eq!(driven.waypoints.len(), 3, "with {stray} on the phone the navigator drives {:?}", files_in(&s.routes));
        assert_eq!(driven.waypoints, shown.waypoints, "{stray}");
        // Deleted on the page: the navigator has nothing left to drive by that name.
        std::fs::write(s.routes.join(stray), old).unwrap();
        assert_eq!(s.api("/api/drive", r#"{"action":"delete","route":"loop"}"#).status, 200);
        assert!(robocar_core::navigator::load_route(&s.routes, "loop").is_err(), "{stray} survived the deletion: {:?}", files_in(&s.routes));
    }
    // Files of other names are left alone.
    std::fs::write(s.routes.join("loopy.gpx"), old).unwrap();
    std::fs::write(s.routes.join("notes.txt"), "hello").unwrap();
    assert_eq!(s.api("/api/route?name=loop", ROUTE_CSV).status, 200);
    assert_eq!(s.api("/api/drive", r#"{"action":"delete","route":"loop"}"#).status, 200);
    assert!(s.routes.join("loopy.gpx").exists() && s.routes.join("notes.txt").exists());
}

/// A route body larger than the limit used to be cut at 4 MiB and the rest read as the
/// route: a coordinate list cut in the middle of a number became a route ending somewhere
/// else. The same for a body cut short by the client.
#[test]
fn oversized_or_incomplete_bodies_are_refused_not_truncated() {
    let s = site("oversize");
    // 4 MiB of coordinates whose last line is cut by the limit.
    let line = "32.880000,-117.230000\n";
    let mut big = line.repeat((4 << 20) / line.len());
    big.push_str("32.990000,-117.999999\n");
    assert!(big.len() > 4 << 20);
    let r = s.api("/api/route?name=big", &big);
    assert_eq!(r.status, 413, "{}", r.text());
    assert!(!s.routes.join("big.gpx").exists(), "a truncated route was saved");
    // The page's upload, too.
    let body = multipart("XyZ", &[("name", None, b"bigpage"), ("text", None, big.as_bytes())]);
    let r = upload(&s, "multipart/form-data; boundary=XyZ", &body);
    assert_eq!(r.status, 413);
    assert!(!s.routes.join("bigpage.gpx").exists());
    // Form and JSON posts are small; a larger one is refused whole (not cut to something
    // that still parses, like a coordinate cut short).
    let padded = format!("pad={}&target=32.88%2C-117.23&action=goto", "x".repeat(20_000));
    assert_eq!(s.form("/drive", &padded).status, 413);
    let padded = format!(r#"{{"pad":"{}","action":"goto","target":"32.88,-117.23"}}"#, "x".repeat(20_000));
    assert_eq!(s.api("/api/drive", &padded).status, 413);
    assert!(s.car.log().is_empty());
    // Chunked bodies are held to the same limit.
    let mut chunked = b"POST /api/drive HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Car-Request: 1\r\nTransfer-Encoding: chunked\r\nConnection: close\r\n\r\n".to_vec();
    for _ in 0..40 {
        chunked.extend(format!("{:x}\r\n{}\r\n", 1000, "x".repeat(1000)).bytes());
    }
    chunked.extend(b"0\r\n\r\n");
    assert_eq!(raw(s.port, &chunked).status, 413);
    let small = br#"{"action":"pause"}"#;
    let mut chunked = b"POST /api/drive HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Car-Request: 1\r\nTransfer-Encoding: chunked\r\nConnection: close\r\n\r\n".to_vec();
    chunked.extend(format!("{:x}\r\n", small.len()).bytes());
    chunked.extend(small);
    chunked.extend(b"\r\n0\r\n\r\n");
    assert_eq!(raw(s.port, &chunked).status, 200);
    assert_eq!(s.car.take_log(), vec!["pause"]);
    // A client that announces a body, sends half of it and hangs up.
    let half = &ROUTE_CSV.as_bytes()[..ROUTE_CSV.len() - 8];
    let mut req = format!("POST /api/route?name=half HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Car-Request: 1\r\nContent-Length: {}\r\n\r\n", ROUTE_CSV.len()).into_bytes();
    req.extend_from_slice(half);
    let mut c = TcpStream::connect(("127.0.0.1", s.port)).unwrap();
    c.write_all(&req).unwrap();
    c.shutdown(Shutdown::Write).unwrap();
    c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
    let mut out = Vec::new();
    let _ = c.read_to_end(&mut out);
    thread::sleep(Duration::from_millis(200));
    assert!(!s.routes.join("half.gpx").exists(), "half a route was saved: {}", String::from_utf8_lossy(&out));
    // A body announced far beyond anything accepted is refused unread.
    let r = raw(s.port, b"POST /api/route HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Car-Request: 1\r\nContent-Length: 999999999999\r\n\r\n");
    assert_eq!(r.status, 413);
    // And the server still works.
    assert_eq!(s.api("/api/drive", r#"{"action":"estop"}"#).status, 200);
}

// ---------------------------------------------------------------------------------------
// Speech and music

#[test]
fn speech_and_music_without_a_sound_output() {
    let s = site("nosound");
    let r = s.api("/api/speak", r#"{"text":"Hello"}"#);
    assert_eq!(r.status, 500);
    assert_eq!(r.json()["error"], json!("No sound output on the phone"));
    // Invalid text is refused before the missing device is mentioned.
    assert_eq!(s.api("/api/speak", r#"{"text":""}"#).status, 409);
    std::fs::write(s.music.join("a.wav"), wav_bytes(0.1)).unwrap();
    assert_eq!(s.api("/api/music", r#"{"action":"play","track":"a.wav"}"#).status, 500);
    assert_eq!(s.api("/api/music", r#"{"action":"volume","value":0.3}"#).status, 200);
    assert_eq!(s.status()["audio_device"], json!(false));
    assert!(s.page().contains("No sound output"));
}

#[test]
fn speech_api_takes_one_to_300_characters() {
    let s = site_with("speech", SiteOptions { sound: true, ..Default::default() });
    let ok = |body: &str| s.api("/api/speak", body);
    assert_eq!(ok(r#"{"text":"Hello"}"#).json(), json!({"ok": true}));
    let e300 = "é".repeat(300);
    assert_eq!(ok(&json!({ "text": e300 }).to_string()).status, 200, "300 characters (600 bytes)");
    let emoji300 = "\u{1F697}".repeat(300);
    assert_eq!(ok(&json!({ "text": emoji300 }).to_string()).status, 200);
    for bad in [
        json!({"text": "é".repeat(301)}).to_string(),
        json!({"text": ""}).to_string(),
        json!({"text": " \n\t "}).to_string(),
        json!({"text": 5}).to_string(),
        json!({"text": null}).to_string(),
        json!({"message": "hi"}).to_string(),
        "[\"hi\"]".into(),
        "text=hi".into(),
        String::new(),
    ] {
        let r = ok(&bad);
        assert_eq!(r.status, 409, "{bad}");
        assert!(r.json()["error"].is_string());
    }
    // Markup, quotes and control characters are just text to the voice.
    assert_eq!(ok(&json!({"text": "<speak>hi</speak> \"x\" \u{0} done"}).to_string()).status, 200);
    // The page's form: a preset wins over typed text.
    let r = s.form("/speak", "text=typed&preset=Thank+you%21");
    assert_eq!(r.header("Location"), Some("/?r=ok#speech"));
    let limit = Instant::now() + Duration::from_secs(10);
    while s.audio.status().speaking {
        assert!(Instant::now() < limit, "still speaking");
        thread::sleep(Duration::from_millis(10));
    }
    let said = s.synth.said.lock().unwrap().clone();
    assert!(said.contains(&"Thank you!".to_string()) && !said.contains(&"typed".to_string()), "{said:?}");
}

#[test]
fn music_api_actions_and_volume_edges() {
    let s = site_with("music", SiteOptions { sound: true, ..Default::default() });
    std::fs::create_dir_all(s.music.join("cruise")).unwrap();
    std::fs::write(s.music.join("cruise/song.wav"), wav_bytes(5.0)).unwrap();
    std::fs::write(s.music.join("broken.mp3"), b"not music").unwrap();
    let call = |body: &str| s.api("/api/music", body);
    for (body, status) in [
        (r#"{"action":"volume","value":0}"#, 200),
        (r#"{"action":"volume","value":1}"#, 200),
        (r#"{"action":"volume","value":"0.25"}"#, 200),
        (r#"{"action":"volume","value":" 0.75 "}"#, 200),
        (r#"{"action":"volume","value":-0.01}"#, 400),
        (r#"{"action":"volume","value":1.01}"#, 400),
        (r#"{"action":"volume","value":50}"#, 400),
        (r#"{"action":"volume","value":"NaN"}"#, 400),
        (r#"{"action":"volume","value":"inf"}"#, 400),
        (r#"{"action":"volume","value":null}"#, 400),
        (r#"{"action":"volume","value":[0.5]}"#, 400),
        (r#"{"action":"volume"}"#, 400),
        (r#"{"action":"play","track":"cruise/song.wav"}"#, 200),
        (r#"{"action":"play","track":"song.wav"}"#, 400),
        (r#"{"action":"play","track":"../music/cruise/song.wav"}"#, 400),
        (r#"{"action":"play","track":"cruise/../cruise/song.wav"}"#, 400),
        (r#"{"action":"play","track":"/etc/passwd"}"#, 400),
        (r#"{"action":"play","track":"broken.mp3"}"#, 500),
        (r#"{"action":"play"}"#, 400),
        (r#"{"action":"pause"}"#, 200),
        (r#"{"action":"resume"}"#, 200),
        (r#"{"action":"stop"}"#, 200),
        (r#"{"action":"auto"}"#, 200),
        (r#"{"action":"PLAY","track":"cruise/song.wav"}"#, 400),
        (r#"{"action":"dance"}"#, 400),
        (r#"{}"#, 400),
        ("not json", 400),
    ] {
        assert_eq!(call(body).status, status, "{body}");
    }
    assert_eq!(s.status()["volume"], json!(0.75));
    // Playing a track picked by hand turns situation music off; "auto" turns it on.
    assert_eq!(call(r#"{"action":"play","track":"cruise/song.wav"}"#).status, 200);
    let st = s.status();
    assert_eq!((st["track"].clone(), st["auto_music"].clone(), st["playing"].clone()), (json!("cruise/song.wav"), json!(false), json!(true)));
    assert_eq!(call(r#"{"action":"pause"}"#).status, 200);
    assert_eq!(s.status()["paused"], json!(true));
    assert_eq!(call(r#"{"action":"stop"}"#).status, 200);
    assert_eq!(s.status()["playing"], json!(false));
    assert_eq!(s.status()["track"], Value::Null);
    // The switches.
    assert_eq!(s.form("/auto", "music=on").status, 303);
    assert_eq!(s.status()["auto_music"], json!(true));
    assert_eq!(s.form("/auto", "announce=off").status, 303);
    assert_eq!(s.status()["announcements"], json!(false));
    assert!(s.page().contains("Announcements: OFF (turn on)"));
    assert_eq!(s.form("/auto", "announce=on&music=off").status, 303);
    let st = s.status();
    assert_eq!((st["announcements"].clone(), st["auto_music"].clone()), (json!(true), json!(false)));
}

// ---------------------------------------------------------------------------------------
// What the page and the status echo

const HOSTILE: [&str; 6] = [
    "<script>alert(1)</script>",
    "\"><img src=x onerror=alert(2)>",
    "'onmouseover='alert(3)",
    "</textarea><svg onload=alert(4)>",
    "{{estop_block}}{{status}}",
    "<a href=\"javascript:alert(5)\">x</a>",
];

fn hostile_snapshot(p: &str) -> DriveSnapshot {
    DriveSnapshot {
        nav_online: true,
        mode: 2,
        route: p.into(),
        recording: true,
        recorded_points: 3,
        record_spacing: 2.0,
        waypoint_index: 1,
        waypoint_count: 4,
        route_length: 120.0,
        distance_remaining: 80.0,
        cross_track: 0.5,
        latitude: 32.88,
        longitude: -117.23,
        heading: 45.0,
        speed: 1.2,
        fix: true,
        message: p.into(),
        safety_online: true,
        safety_state: 1,
        safety_reason: p.into(),
        source: p.into(),
        estop: false,
        camera_online: true,
        seen: vec![SeenObject { class: p.into(), distance: 3.5, in_path: true, ..Default::default() }, SeenObject { class: p.into(), distance: f32::NAN, in_path: false, ..Default::default() }],
        camera_calibration: p.into(),
        position_error: 2.5,
        compass: p.into(),
        lighting: p.into(),
        steering: p.into(),
        alert: p.into(),
        headlight: Some(HeadlightView { mode: TorchMode::On, lamp: Lamp::PutOut }),
        protections_off: vec![p.into()],
        // (Lost: no scan drawn, so the page's own <svg> count stays.)
        lidar: Some(LidarView { state: "lost", line: p.into(), ..LidarView::default() }),
    }
}

#[test]
fn every_echoed_string_is_escaped_on_the_page_and_exact_in_the_status() {
    let s = site("injection");
    // A music file whose name is markup (copied over USB).
    std::fs::write(s.music.join("<b onmouseover=alert(6)>x'\".mp3"), b"").unwrap();
    let base_page = s.page();
    let base_forms = base_page.matches("<form").count();
    for p in HOSTILE {
        *s.car.snapshot.lock().unwrap() = hostile_snapshot(p);
        let page = s.page();
        // ("{{...}}" has nothing to escape: it must show as itself, checked below.)
        assert!(!p.contains(['<', '"', '\'']) || !page.contains(p), "{p:?} is on the page as markup");
        // (The page's own tags only: the camera view is an <img>.)
        for tag in ["<script", "<img", "<svg", "<b onmouseover", "<a href=\"javascript", "'onmouseover='"] {
            assert!(page.matches(tag).count() <= base_page.matches(tag).count(), "{tag} from {p:?} reached the page");
        }
        assert!(page.contains("&lt;") || page.contains("&#39;") || p.starts_with("{{"), "{p:?}: nothing escaped?");
        // The template is filled in once: text that looks like a placeholder stays text.
        assert_eq!(page.matches("value=\"estop\"").count(), 1, "{p:?}");
        assert!(page.matches("<form").count() <= base_forms + 1, "{p:?} added forms");
        // The status gives the same text back exactly; JSON escaping keeps it data.
        let st = s.status();
        let d = &st["drive"];
        for key in ["route", "message", "safety_reason", "driver", "camera_calibration", "compass", "lighting", "steering", "alert"] {
            assert_eq!(d[key], json!(p), "{key}");
        }
        assert_eq!(d["seen"][0]["class"], json!(p));
        assert_eq!(d["protections_off"], json!([p]));
        assert_eq!(d["lidar"]["line"], json!(p));
    }
    let tracks: Vec<String> = serde_json::from_value(s.status()["tracks"].clone()).unwrap();
    assert_eq!(tracks, vec!["<b onmouseover=alert(6)>x'\".mp3".to_string()]);
    // A route file copied by hand with markup in its name is not listed (it could not be
    // started or deleted by that name anyway).
    std::fs::write(s.routes.join("<i>x<i>.gpx"), ROUTE_GPX).unwrap();
    std::fs::write(s.routes.join("ok.gpx"), ROUTE_GPX).unwrap();
    assert_eq!(s.status()["routes"], json!(["ok"]));
    assert!(!s.page().contains("<i>x"));
}

/// The JSON status: its keys and their types, which scripts rely on.
#[test]
fn status_json_schema() {
    let s = site("schema");
    std::fs::write(s.routes.join("loop.csv"), ROUTE_CSV).unwrap();
    std::fs::create_dir_all(s.music.join("idle")).unwrap();
    std::fs::write(s.music.join("idle/a.ogg"), b"").unwrap();
    let check = |st: &Value| {
        let top: Vec<&str> = st.as_object().unwrap().keys().map(String::as_str).collect();
        let mut want = vec!["tracks", "track", "speaking", "volume", "playing", "paused", "auto_music", "announcements", "mood", "audio_device", "drive", "routes", "simulator"];
        want.sort();
        let mut got = top.clone();
        got.sort();
        assert_eq!(got, want);
        assert!(st["tracks"].is_array() && st["routes"].is_array());
        assert!(st["track"].is_null() || st["track"].is_string());
        assert!(st["mood"].is_null() || st["mood"].is_string());
        for b in ["speaking", "playing", "paused", "auto_music", "announcements", "audio_device"] {
            assert!(st[b].is_boolean(), "{b}");
        }
        assert!(st["volume"].is_number());
        let d = st["drive"].as_object().unwrap();
        let mut keys: Vec<&str> = d.keys().map(String::as_str).collect();
        keys.sort();
        let mut want = vec![
            "navigator_online", "mode", "route", "recording", "recorded_points", "waypoint_index", "waypoint_count", "route_length_m", "remaining_m", "latitude", "longitude", "heading_deg", "speed", "fix", "message",
            "safety_online", "safety", "safety_reason", "driver", "estop", "camera_online", "seen", "camera_calibration", "position_error_m", "compass", "lighting", "steering", "alert", "headlight", "protections_off", "lidar",
        ];
        want.sort();
        assert_eq!(keys, want);
        for b in ["navigator_online", "recording", "fix", "safety_online", "estop", "camera_online"] {
            assert!(d[b].is_boolean(), "{b}");
        }
        for n in ["recorded_points", "waypoint_index", "waypoint_count"] {
            assert!(d[n].is_u64(), "{n}");
        }
        for t in ["mode", "route", "message", "safety", "safety_reason", "driver", "camera_calibration", "compass", "lighting", "steering", "alert"] {
            assert!(d[t].is_string(), "{t}");
        }
        // Numbers that may be unknown are numbers or null, never NaN (which is not JSON).
        for n in ["route_length_m", "remaining_m", "latitude", "longitude", "heading_deg", "position_error_m", "speed"] {
            assert!(d[n].is_number() || d[n].is_null(), "{n}: {}", d[n]);
        }
        for o in d["seen"].as_array().unwrap() {
            assert!(o["class"].is_string() && o["in_path"].is_boolean() && (o["distance_m"].is_number() || o["distance_m"].is_null()));
            // The distance's σ and where it came from ("ground+size", "size, ground
            // rejected", ...; "" unknown), and the ground's own when it was rejected.
            assert!(o["method"].is_string() && (o["sigma_m"].is_number() || o["sigma_m"].is_null()) && (o["ground_m"].is_number() || o["ground_m"].is_null()));
            assert!(o["ignored"].is_boolean());
        }
        // The protections switched off in `[safety]`: a list of lines, empty as shipped.
        assert!(d["protections_off"].as_array().unwrap().iter().all(Value::is_string));
        // The headlight: null where there is none, else its switch, whether it is lit and why.
        if let Some(h) = d["headlight"].as_object() {
            let mut keys: Vec<&str> = h.keys().map(String::as_str).collect();
            keys.sort();
            assert_eq!(keys, ["label", "lit", "mode", "state", "text"]);
            assert!(h["lit"].is_boolean() && ["auto", "on", "off"].contains(&h["mode"].as_str().unwrap()));
            assert!(["camera-closed", "no-flash", "switching", "lit", "out", "put-out"].contains(&h["state"].as_str().unwrap()));
        } else {
            assert!(d["headlight"].is_null());
        }
        // The optional lidar: null without one, else its state, its line and its last scan.
        if let Some(l) = d["lidar"].as_object() {
            let mut keys: Vec<&str> = l.keys().map(String::as_str).collect();
            keys.sort();
            assert_eq!(keys, ["hz", "line", "nearest_direction", "nearest_m", "points", "scan", "state"]);
            assert!(["live", "lost", "absent"].contains(&l["state"].as_str().unwrap()) && l["line"].is_string() && l["points"].is_u64());
            assert!((l["hz"].is_number() || l["hz"].is_null()) && (l["nearest_m"].is_number() || l["nearest_m"].is_null()));
            assert!(l["scan"].as_array().unwrap().iter().all(|p| p.as_array().is_some_and(|p| p.len() == 2)));
        } else {
            assert!(d["lidar"].is_null());
        }
    };
    // Nothing known (the defaults are NaN).
    let st = s.status();
    check(&st);
    for n in ["remaining_m", "latitude", "longitude", "heading_deg", "position_error_m"] {
        assert_eq!(st["drive"][n], Value::Null, "{n}");
    }
    assert_eq!(st["routes"], json!(["loop"]));
    assert_eq!(st["tracks"], json!(["idle/a.ogg"]));
    // Everything known, and every non-finite number the car might report.
    let mut snap = hostile_snapshot("x");
    snap.speed = f64::NAN;
    snap.route_length = f64::INFINITY;
    snap.seen[0].distance = f32::INFINITY;
    *s.car.snapshot.lock().unwrap() = snap;
    let st = s.status();
    check(&st);
    assert_eq!(st["drive"]["latitude"], json!(32.88));
    assert_eq!(st["drive"]["speed"], Value::Null);
    assert_eq!(st["drive"]["route_length_m"], Value::Null);
    assert_eq!(st["drive"]["seen"][0]["distance_m"], Value::Null);
    assert_eq!(st["drive"]["seen"][1]["distance_m"], Value::Null);
    // The page renders the same snapshot.
    let page = s.page();
    assert!(page.contains("waypoint 2/4") && page.contains("in path"));
}

/// The optional lidar on the page and in the status: nothing without one; live, its line
/// in the Driving section and its scan drawn from above; lost, a warning, no scan.
#[test]
fn the_lidar_on_the_page_and_in_the_status() {
    let s = site("lidar");
    let base = s.page();
    assert!(!base.contains("Lidar sees") && !base.contains("lidar:"));
    assert_eq!(s.status()["drive"]["lidar"], Value::Null);
    let live = LidarView {
        state: "live",
        line: "lidar: 10 Hz, 450 pts, nearest 1.2 m ahead".into(),
        hz: 10.0,
        points: 450,
        nearest: 1.2,
        nearest_dir: "ahead",
        scan: vec![(1.65, 0.0), (0.0, 2.0), (-1.0, -0.5), (f32::NAN, 1.0)],
    };
    s.car.snapshot.lock().unwrap().lidar = Some(live);
    let page = s.page();
    assert!(page.contains("<p>lidar: 10 Hz, 450 pts, nearest 1.2 m ahead</p>"), "the line under Driving");
    assert!(page.contains("Lidar sees") && page.contains("aria-label=\"Lidar scan seen from above, the car's front up\""));
    // Three points drawn (the NaN one left out), the car's front up: 1.65 m ahead is above
    // the middle, 2 m left is left of it.
    let svg = &page[page.find("aria-label=\"Lidar scan").unwrap()..];
    let svg = &svg[..svg.find("</svg>").unwrap()];
    assert_eq!(svg.matches("r=\"1.6\"").count(), 3);
    assert!(!svg.contains("NaN") && !svg.contains("inf"));
    let st = s.status();
    let l = &st["drive"]["lidar"];
    assert_eq!((l["state"].as_str(), l["points"].as_u64(), l["nearest_m"].as_f64(), l["nearest_direction"].as_str()), (Some("live"), Some(450), Some(1.2), Some("ahead")));
    assert_eq!(l["scan"][3], json!([null, 1.0]));
    // Lost: a warning (without its "!"), and no scan.
    s.car.snapshot.lock().unwrap().lidar = Some(LidarView { state: "lost", line: "!lidar unplugged: no scan for 3 s; lidar lost: not driving".into(), nearest: f64::NAN, ..LidarView::default() });
    let page = s.page();
    assert!(page.contains("<p class=\"warn\">lidar unplugged: no scan for 3 s; lidar lost: not driving</p>"));
    assert!(!page.contains("Lidar scan seen from above"));
    let st = s.status();
    assert_eq!(st["drive"]["lidar"]["line"], json!("lidar unplugged: no scan for 3 s; lidar lost: not driving"));
    assert_eq!(st["drive"]["lidar"]["nearest_m"], Value::Null);
}

// ---------------------------------------------------------------------------------------
// The emergency stop

#[test]
fn emergency_stop_release_waits_3_s_after_the_last_tap_on_either_button() {
    let s = site("estop");
    // Engaged by the controller's B (no tap): released at once.
    s.car.estop.store(true, Ordering::SeqCst);
    assert_eq!(s.api("/api/drive", r#"{"action":"release"}"#).status, 200);
    assert!(!s.car.estop.load(Ordering::SeqCst));
    // A tap on the website, then a release at once: refused and still engaged.
    assert_eq!(s.api("/api/drive", r#"{"action":"estop"}"#).status, 200);
    assert!(s.page().contains("EMERGENCY STOP ENGAGED"));
    let r = s.api("/api/drive", r#"{"action":"release"}"#);
    assert_eq!(r.status, 409);
    assert!(r.json()["error"].as_str().unwrap().contains("wait 3 seconds"));
    let r = s.form("/drive", "action=release");
    assert_eq!(r.header("Location"), Some("/?d=wait#top"));
    assert!(s.get("/?d=wait").text().contains("still engaged: wait 3 seconds"));
    assert!(s.car.estop.load(Ordering::SeqCst));
    // A tap on the phone's screen holds back the website's release too.
    thread::sleep(ESTOP_RELEASE_HOLD + Duration::from_millis(200));
    s.taps.engaged(Instant::now());
    assert_eq!(s.api("/api/drive", r#"{"action":"release"}"#).status, 409);
    // After 3 s of quiet: released.
    thread::sleep(ESTOP_RELEASE_HOLD + Duration::from_millis(200));
    let r = s.api("/api/drive", r#"{"action":"release"}"#);
    assert_eq!(r.status, 200, "{}", r.text());
    assert!(!s.car.estop.load(Ordering::SeqCst));
    assert!(s.page().contains("value=\"estop\""));
    assert_eq!(s.car.log(), vec!["estop false", "estop true", "estop false"]);
}

// ---------------------------------------------------------------------------------------
// Many, slow and broken clients

#[test]
fn concurrent_requests_are_all_answered_correctly() {
    let s = site("concurrent");
    std::fs::write(s.routes.join("loop.csv"), ROUTE_CSV).unwrap();
    let port = s.port;
    let threads: Vec<_> = (0..32)
        .map(|i| {
            thread::spawn(move || {
                for j in 0..5 {
                    match (i + j) % 4 {
                        0 => assert_eq!(raw(port, &request("GET", "/api/status", &[], b"")).status, 200),
                        1 => assert_eq!(raw(port, &request("GET", "/", &[], b"")).status, 200),
                        2 => {
                            let r = raw(port, &request("POST", "/api/drive", &[("X-Car-Request", "1")], br#"{"action":"pause"}"#));
                            assert_eq!(r.status, 200);
                        }
                        _ => {
                            let name = format!("r{i}x{j}");
                            let r = raw(port, &request("POST", &format!("/api/route?name={name}"), &[("X-Car-Request", "1")], ROUTE_CSV.as_bytes()));
                            assert_eq!(r.status, 200);
                        }
                    }
                }
            })
        })
        .collect();
    for t in threads {
        t.join().unwrap();
    }
    assert_eq!(s.car.log().iter().filter(|c| *c == "pause").count(), (0..32).flat_map(|i| (0..5).map(move |j| (i + j) % 4)).filter(|k| *k == 2).count());
    // Two pages uploading the same name at once leave one valid route.
    let both: Vec<_> = (0..8).map(|_| thread::spawn(move || raw(port, &request("POST", "/api/route?name=same", &[("X-Car-Request", "1")], ROUTE_CSV.as_bytes())).status)).collect();
    for t in both {
        assert_eq!(t.join().unwrap(), 200);
    }
    assert_eq!(robocar_audio::web::load_route(&s.routes, "same").unwrap().waypoints.len(), 3);
}

#[test]
fn slow_clients_and_kept_alive_connections_do_not_hold_up_the_emergency_stop() {
    let s = site("slow");
    // Clients that send half a request line or half the headers, and stop.
    let stalled: Vec<TcpStream> = (0..24)
        .map(|i| {
            let mut c = TcpStream::connect(("127.0.0.1", s.port)).unwrap();
            let part: &[u8] = if i % 2 == 0 { b"GET /api/sta" } else { b"POST /api/drive HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Car-" };
            c.write_all(part).unwrap();
            c
        })
        .collect();
    thread::sleep(Duration::from_millis(300));
    let asked = Instant::now();
    assert_eq!(s.api("/api/drive", r#"{"action":"estop"}"#).status, 200);
    assert!(asked.elapsed() < Duration::from_secs(1), "the emergency stop took {:?}", asked.elapsed());
    // Kept-alive connection: several requests, one after the other, and pipelined.
    let mut c = TcpStream::connect(("127.0.0.1", s.port)).unwrap();
    c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
    let one = b"GET /api/status HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n";
    let mut buf = Vec::new();
    for _ in 0..3 {
        c.write_all(one).unwrap();
        let reply = read_one(&mut c, &mut buf);
        assert_eq!(reply.status, 200);
    }
    let estop = b"POST /api/drive HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Car-Request: 1\r\nContent-Length: 18\r\n\r\n{\"action\":\"estop\"}";
    let mut both = one.to_vec();
    both.extend_from_slice(estop);
    c.write_all(&both).unwrap();
    assert_eq!(read_one(&mut c, &mut buf).status, 200);
    assert_eq!(read_one(&mut c, &mut buf).status, 200);
    assert_eq!(s.car.log(), vec!["estop true", "estop true"]);
    drop(stalled);
}

/// Read one reply off a kept-alive connection (`buf` keeps what came after it).
fn read_one(c: &mut TcpStream, buf: &mut Vec<u8>) -> Reply {
    loop {
        if let Some((reply, rest)) = parse_reply(buf, false) {
            if reply.header("Content-Length").and_then(|n| n.parse::<usize>().ok()).is_some_and(|n| reply.body.len() == n) {
                let rest = rest.to_vec();
                *buf = rest;
                return reply;
            }
        }
        let mut chunk = [0u8; 4096];
        let n = c.read(&mut chunk).expect("reply");
        assert!(n > 0, "connection closed");
        buf.extend_from_slice(&chunk[..n]);
    }
}

#[test]
fn malformed_requests_do_not_bring_the_server_down() {
    let s = site("malformed");
    let junk: [&[u8]; 12] = [
        b"\x00\x01\x02\x03\r\n\r\n",
        b"GET /\xff\xfe HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n",
        b"GET / HTTP/1.1\r\nHost: \xff\xfe\r\n\r\n",
        b"GET / HTTP/9.9\r\nHost: 127.0.0.1\r\n\r\n",
        b"GET\r\n\r\n",
        b"\r\n\r\n\r\n",
        b"GET / HTTP/1.1\r\nNo colon here\r\n\r\n",
        b"POST /api/drive HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Car-Request: 1\r\nContent-Length: -5\r\n\r\n",
        b"POST /api/drive HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Car-Request: 1\r\nContent-Length: abc\r\n\r\n{\"action\":\"estop\"}",
        b"POST /api/drive HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Car-Request: 1\r\nTransfer-Encoding: chunked\r\n\r\nzz\r\n",
        b"POST /api/drive HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Car-Request: 1\r\nExpect: 100-continue\r\nContent-Length: 18\r\n\r\n{\"action\":\"pause\"}",
        b"GET /?r=\xc3\x28&d=%ff HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n",
    ];
    for j in junk {
        // Any answer, or none; what matters is that the next request is served.
        let _ = try_raw(s.port, j, Duration::from_secs(3));
        assert_eq!(s.get("/api/status").status, 200, "after {:?}", String::from_utf8_lossy(j));
    }
    assert_eq!(s.api("/api/drive", r#"{"action":"estop"}"#).status, 200);
    assert!(s.car.log().contains(&"estop true".to_string()));
}

/// Send `head` from another thread (the server may stop reading it) and return the status
/// of the reply, read while it is still being sent.
fn status_while_sending(port: u16, head: Vec<u8>) -> Result<u16, String> {
    let mut c = TcpStream::connect(("127.0.0.1", port)).unwrap();
    c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
    let mut w = c.try_clone().unwrap();
    let sender = std::thread::spawn(move || {
        let _ = w.write_all(&head); // Fails once the server has closed: expected.
    });
    let mut buf = Vec::new();
    let mut chunk = [0u8; 4096];
    let status = loop {
        match c.read(&mut chunk) {
            Ok(0) => break None,
            Ok(n) => buf.extend_from_slice(&chunk[..n]),
            Err(e) => return Err(format!("{e} after {:?}", String::from_utf8_lossy(&buf))),
        }
        if let Some(line) = buf.split(|&b| b == b'\n').next().filter(|_| buf.contains(&b'\n')) {
            break String::from_utf8_lossy(line).split(' ').nth(1).and_then(|c| c.parse().ok());
        }
    };
    drop(c);
    sender.join().unwrap();
    status.ok_or_else(|| format!("no status line in {:?}", String::from_utf8_lossy(&buf)))
}

/// tiny_http used to read a header line of any length, and any number of them, into
/// memory: one client sending a header without end grew the app until Android killed it
/// (third_party/tiny_http/ROBOCAR.md). Heads over the limits are now answered and the
/// connection closed; the server stays up.
#[test]
fn oversized_request_heads_are_refused_and_the_server_stays_up() {
    let s = site("head-limits");
    let mib = "a".repeat(1 << 20);
    let cases: Vec<(&str, String, u16)> = vec![
        ("a 1 MiB header line", format!("GET / HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Long: {mib}\r\n\r\n"), 431),
        ("10,000 headers", format!("GET / HTTP/1.1\r\nHost: 127.0.0.1\r\n{}\r\n", "X-A: b\r\n".repeat(10_000)), 431),
        ("101 headers", format!("GET / HTTP/1.1\r\n{}\r\n", "X-A: b\r\n".repeat(101)), 431),
        ("80 headers of 1 KiB (80 KiB in all)", format!("GET / HTTP/1.1\r\n{}\r\n", format!("X-A: {}\r\n", "b".repeat(1024)).repeat(80)), 431),
        ("a 1 MiB path", format!("GET /{mib} HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n"), 414),
        ("a 1 MiB line with no end", format!("GET / HTTP/1.1\r\nX-Long: {mib}{mib}"), 431),
        ("a 1 MiB request line with no end", format!("GET /{mib}"), 414),
    ];
    for (what, head, status) in cases {
        let asked = Instant::now();
        assert_eq!(status_while_sending(s.port, head.into_bytes()), Ok(status), "{what}");
        assert!(asked.elapsed() < Duration::from_secs(2), "{what}: answered after {:?}", asked.elapsed());
        assert_eq!(s.api("/api/drive", r#"{"action":"estop"}"#).status, 200, "E-STOP after {what}");
    }
    assert_eq!(s.car.take_log(), vec!["estop true"; 7]);
    // At the limits is served: 100 headers, an 8 KiB line, a long path.
    let line = format!("X-Long: {}", "b".repeat(8 * 1024 - 8));
    let ok = format!("GET /api/status HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n{line}\r\n{}\r\n", "X-A: b\r\n".repeat(97));
    assert_eq!(raw(s.port, ok.as_bytes()).status, 200);
    let path = format!("GET /api/status?{} HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n", "x".repeat(8000));
    assert_eq!(raw(s.port, path.as_bytes()).status, 200);
    // One byte more on that line is refused.
    let over = format!("GET /api/status HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Long: {}\r\n\r\n", "b".repeat(8 * 1024 - 7));
    assert_eq!(status_while_sending(s.port, over.into_bytes()), Ok(431));
}

/// The simulator on the page and in the API: absent without one; its banner, map and
/// buttons with one; on refused while a VESC is connected; posts from elsewhere refused.
#[test]
fn the_simulator_section_buttons_and_api() {
    use robocar_core::drive::{SimObject, SimSnapshot};
    let s = site("simulator");
    std::fs::write(s.routes.join("loop.csv"), ROUTE_CSV).unwrap();
    // No simulator: nothing on the page, null in the status, 404 from the API.
    let page = s.get("/").text();
    assert!(!page.contains("id=\"simulator\"") && !page.contains("SIMULATION"));
    assert_eq!(s.status()["simulator"], Value::Null);
    assert_eq!(s.api("/api/simulator", r#"{"action":"on"}"#).status, 404);
    assert_eq!(s.form("/simulator", "action=on").header("Location"), Some("/?d=sim-refused#simulator"));
    s.car.take_log();

    // A VESC connected: the section says so, and on is refused.
    *s.car.sim.lock().unwrap() = Some(SimSnapshot { real_camera: true, note: "a VESC is connected: no simulator".into(), ..SimSnapshot::default() });
    let page = s.get("/").text();
    assert!(page.contains("id=\"simulator\"") && page.contains("Only without a VESC") && !page.contains("value=\"on\""));
    assert!(!page.contains("<p class=\"sim\">"));
    assert_eq!(s.api("/api/simulator", r#"{"action":"on"}"#).status, 409);
    assert_eq!(s.form("/simulator", "action=on&route=loop").header("Location"), Some("/?d=sim-refused#simulator"));
    assert_eq!(s.car.take_log(), vec!["sim on -", "sim on loop"]);

    // No VESC: the on button, with the routes to start at.
    s.car.sim.lock().unwrap().as_mut().unwrap().available = true;
    let page = s.get("/").text();
    assert!(page.contains("value=\"on\"") && page.contains("<option value=\"loop\">the start of route loop</option>"), "{page}");
    // The banner says what happened (it said "Simulator: done"); on again changes nothing.
    assert_eq!(s.form("/simulator", "action=on&route=loop").header("Location"), Some("/?d=sim-on#top"));
    assert!(s.get("/?d=sim-on").text().contains("Simulator on: emergency stop engaged (release it to drive the simulated car)"));
    assert_eq!(s.form("/simulator", "action=on").header("Location"), Some("/?d=sim-unchanged#simulator"));
    assert_eq!(s.car.take_log(), vec!["sim on loop", "sim on -"]);
    // No simulated fix yet (the first comes within a second): not the phone's sky to blame.
    let page = s.get("/").text();
    assert!(page.contains("GPS (simulated): no fix yet") && !page.contains("open sky"), "{page}");

    // Simulating: the banner on top, the map and the obstacle buttons; the status's map.
    *s.car.sim.lock().unwrap() = Some(SimSnapshot {
        active: true,
        available: true,
        real_camera: true,
        car: Some((1.234, -2.0, std::f64::consts::FRAC_PI_2)),
        speed: 0.75,
        route: vec![(0.0, 0.0), (0.0, 10.0)],
        trail: vec![(0.0, 0.0), (1.0, -1.0)],
        fixes: vec![(0.5, 0.5)],
        obstacles: vec![SimObject { class: "person".into(), x: 0.0, y: 5.0, r: 0.25 }],
        ..SimSnapshot::default()
    });
    let page = s.get("/").text();
    let banner = page.find("<p class=\"sim\">SIMULATION").expect("banner");
    assert!(banner < page.find("id=\"simulator\"").unwrap());
    assert!(page.contains("<svg") && page.contains("value=\"person\"") && page.contains("value=\"off\""));
    let st = s.status()["simulator"].clone();
    for key in ["active", "available", "note", "real_camera", "speed", "car", "route", "trail", "fixes", "obstacles"] {
        assert!(st.get(key).is_some(), "{key} missing: {st}");
    }
    assert_eq!(st["car"]["x"], 1.23);
    assert_eq!(st["car"]["heading_deg"], 0.0);
    assert_eq!(st["route"][1], json!([0.0, 10.0]));
    assert_eq!(st["obstacles"][0]["class"], "person");
    assert_eq!(st["speed"], 0.75);
    // The simulated lidar: off, its button puts it on; a wall only it sees.
    assert_eq!(st["lidar"], Value::Null);
    assert!(page.contains("Simulated lidar: <b>off</b>") && page.contains("Put a simulated lidar on the car") && page.contains("value=\"wall\""));
    assert_eq!(s.form("/simulator", "action=lidar&value=on").header("Location"), Some("/?d=sim#simulator"));
    assert_eq!(s.api("/api/simulator", r#"{"action":"wall","value":4}"#).status, 200);
    assert_eq!(s.car.take_log(), vec!["sim lidar on", "sim wall 4"]);
    s.car.sim.lock().unwrap().as_mut().unwrap().lidar = Some(true);
    assert!(s.get("/").text().contains("Unplug the simulated lidar"));
    assert_eq!(s.status()["simulator"]["lidar"], true);
    // Obstacles from the form (the distance in "value") and the API; off from both.
    assert_eq!(s.form("/simulator", "action=person&value=7.5").header("Location"), Some("/?d=sim#simulator"));
    assert!(s.get("/?d=sim").text().contains("Simulator: virtual obstacles changed"));
    assert_eq!(s.api("/api/simulator", r#"{"action":"cone","value":3}"#).json()["ok"], true);
    assert_eq!(s.api("/api/simulator", r#"{"action":"clear"}"#).status, 200);
    assert_eq!(s.api("/api/simulator", r#"{"action":"fly"}"#).status, 409);
    assert_eq!(s.form("/simulator", "action=off").header("Location"), Some("/?d=sim-off#top"));
    assert_eq!(s.car.take_log(), vec!["sim person 7.5", "sim cone 3", "sim clear -", "sim fly -", "sim off -"]);
    let page = s.get("/?d=sim-off").text();
    assert!(page.contains("Simulator off: emergency stop engaged") && !page.contains("Simulator: done"));
    // The real car without a fix: the phone's GPS, which needs the sky.
    assert!(page.contains("GPS: no fix (the phone needs open sky)"), "{page}");

    // Only the page itself or a script with the header may post, as everywhere else.
    for (path, body) in [("/simulator", "action=off"), ("/api/simulator", r#"{"action":"off"}"#)] {
        let r = raw(s.port, &request("POST", path, &[("Origin", "http://evil.example")], body.as_bytes()));
        assert_eq!(r.status, 403, "{path}");
    }
    assert!(s.car.log().is_empty());
}

// ---------------------------------------------------------------------------------------
// What the page says after a form

/// The line at the top of the page that says what came of the last form.
fn status_line(page: &str) -> String {
    let start = page.find("role=\"status\"").expect("a status line");
    let start = start + page[start..].find('>').unwrap() + 1;
    page[start..start + page[start..].find("</p>").unwrap()].to_string()
}

#[test]
fn a_route_that_cannot_be_read_comes_back_with_why_and_the_text_kept() {
    let s = site("draft");
    let ct = "multipart/form-data; boundary=XyZ";
    let pasted = "NaN,NaN\n32.8801,-117.2340\n32.8811,-117.2350";
    let r = upload(&s, ct, &multipart("XyZ", &[("name", None, "Ünï <loop>".as_bytes()), ("file", Some(""), b""), ("text", None, pasted.as_bytes())]));
    assert_eq!(r.header("Location"), Some("/?d=bad-route#routes"));
    // Not saved as the two good lines.
    assert!(files_in(&s.routes).is_empty(), "{:?}", files_in(&s.routes));
    // The redirect's page says which line is wrong, and the form holds what was sent: it
    // used to be lost with the redirect, the text to paste again from wherever it was.
    let page = s.get("/?d=bad-route").text();
    assert_eq!(status_line(&page), "Could not read a route from that file or text: line 1: &#39;NaN,NaN&#39;: latitude and longitude must be numbers");
    assert!(page.contains(&format!("aria-label=\"Route as text\">{pasted}</textarea>")), "{page}");
    assert!(page.contains("value=\"Ünï &lt;loop&gt;\""), "{page}");
    // Reloading the page shows it again (and posts nothing: it is a GET).
    assert!(s.get("/?d=bad-route").text().contains(pasted));
    // The same, fixed: saved, and the form is empty again.
    let fixed = pasted.replace("NaN,NaN\n", "");
    let r = upload(&s, ct, &multipart("XyZ", &[("name", None, "Ünï <loop>".as_bytes()), ("text", None, fixed.as_bytes())]));
    assert_eq!(r.header("Location"), Some("/?d=saved#routes"));
    let page = s.get("/?d=saved").text();
    assert_eq!(status_line(&page), "Route saved");
    assert!(page.contains("aria-label=\"Route as text\"></textarea>") && !page.contains("NaN"));
    assert!(files_in(&s.routes).contains(&"Ünï_loop.gpx".to_string()), "{:?}", files_in(&s.routes));
    // The error's link is the past now: it shows nothing.
    assert_eq!(status_line(&s.get("/?d=bad-route").text()), "Connected");
    // The url-encoded form, a file with one point, and nothing at all.
    assert_eq!(s.form("/route", "name=x&text=1%2C2%0A1000%2C2").header("Location"), Some("/?d=bad-route#routes"));
    let page = s.get("/?d=bad-route").text();
    assert!(status_line(&page).ends_with("line 2: &#39;1000,2&#39;: latitude must be within ±90 and longitude within ±180"), "{}", status_line(&page));
    assert!(page.contains("aria-label=\"Route as text\">1,2\n1000,2</textarea>"));
    let r = upload(&s, ct, &multipart("XyZ", &[("name", None, b"walk"), ("file", Some("walk.csv"), b"32.88,-117.23\n")]));
    assert_eq!(r.header("Location"), Some("/?d=bad-route#routes"));
    let page = s.get("/?d=bad-route").text();
    assert!(status_line(&page).contains("walk.csv: a route needs at least 2 different points"), "{}", status_line(&page));
    assert!(page.contains("value=\"walk\""));
    let r = upload(&s, ct, &multipart("XyZ", &[("name", None, b"none"), ("file", Some(""), b""), ("text", None, b" ")]));
    assert_eq!(r.header("Location"), Some("/?d=bad-route#routes"));
    assert!(status_line(&s.get("/?d=bad-route").text()).ends_with("choose a file, or paste the route into the box"));
    // The API says why too.
    let r = s.api("/api/route?name=bad", "NaN,NaN\n1,2");
    assert_eq!(r.status, 400);
    assert_eq!(r.json()["error"], json!("Could not read a route from that file or text: line 1: 'NaN,NaN': latitude and longitude must be numbers"));
}

#[test]
fn a_result_in_a_link_shows_only_if_it_is_what_this_client_did() {
    let s = site("forged");
    // Nobody released the stop: a link saying so (from anywhere) said "Emergency stop
    // released" all the same. Now it says nothing of it.
    assert_eq!(status_line(&s.get("/?d=released").text()), "Connected");
    assert_eq!(status_line(&s.get("/?r=ok").text()), "Connected");
    assert_eq!(s.form("/drive", "action=estop").header("Location"), Some("/?d=estop#top"));
    assert_eq!(status_line(&s.get("/?d=estop").text()), "EMERGENCY STOP engaged");
    assert_eq!(status_line(&s.get("/?d=released").text()), "Connected");
    // Of a link naming two results, the one this client's last form came to.
    assert_eq!(s.form("/auto", "music=off").header("Location"), Some("/?r=ok#music"));
    assert_eq!(status_line(&s.get("/?d=released&r=ok").text()), "Command accepted");
    assert_eq!(status_line(&s.get("/?d=estop").text()), "Connected");
}

// ---------------------------------------------------------------------------------------
// The headlight

/// The Headlight section: three plain form buttons (the switch in force pressed), the
/// state as the camera reports it; a post turns the switch and comes back to the section
/// with what it is now; the same Host and Origin rules as every other post; the status JSON
/// has it; the page still has no script; nothing of it moves the car or touches the stop.
#[test]
fn the_headlight_switch_on_the_page_and_in_the_api() {
    let s = site("headlight");
    // A car without a headlight: the section says so, and a post is refused.
    assert!(s.page().contains("This car has no headlight to switch here."));
    assert!(s.status()["drive"]["headlight"].is_null());
    assert_eq!(s.form("/headlight", "mode=on").header("Location"), Some("/?d=failed#headlight"));
    assert_eq!(s.api("/api/headlight", r#"{"mode":"on"}"#).status, 500);
    s.car.snapshot.lock().unwrap().headlight = Some(HeadlightView { mode: TorchMode::Auto, lamp: Lamp::Out });
    s.car.estop.store(true, Ordering::SeqCst);

    let page = s.page();
    assert!(!page.contains("<script"), "the page stays script-free");
    assert!(page.contains("<a href=\"#headlight\">Headlight</a>") && page.contains("<section id=\"headlight\"><h2>Headlight</h2>"));
    assert!(page.contains("<p>Headlight: <b>Auto</b> · out (light enough)</p>"), "{page}");
    assert!(page.contains("<form method=\"post\" action=\"/headlight\">"));
    assert!(page.contains("<button name=\"mode\" value=\"auto\" class=\"on\" aria-pressed=\"true\">Auto</button>"));
    assert!(page.contains("<button name=\"mode\" value=\"on\" aria-pressed=\"false\">On</button>"));
    assert!(page.contains("<button name=\"mode\" value=\"off\" aria-pressed=\"false\">Off</button>"));
    let st = s.status()["drive"]["headlight"].clone();
    assert_eq!(st, json!({ "mode": "auto", "lit": false, "state": "out", "text": "Auto: out (light enough)", "label": "Headlight: Auto · out (light enough)" }));

    // On: POST, 303 to the section, GET shows it pressed and what came of it.
    let r = s.form("/headlight", "mode=on");
    assert_eq!((r.status, r.header("Location")), (303, Some("/?d=headlight#headlight")));
    let page = s.get("/?d=headlight").text();
    assert_eq!(status_line(&page), "Headlight: On: out");
    assert!(page.contains("value=\"on\" class=\"on\" aria-pressed=\"true\">On</button>") && page.matches("aria-pressed=\"true\"").count() == 1);
    assert_eq!(s.status()["drive"]["headlight"]["mode"], json!("on"));
    // Lit as the camera reports it; a phone without a flash, a closed camera, a hot
    // phone: the page says so instead of "lit".
    for (lamp, said, warn) in [
        (Lamp::Lit, "· lit</p>", false),
        (Lamp::NoFlash, "· this phone has no flashlight</p>", true),
        (Lamp::CameraClosed, "· the camera is not open, so it is out</p>", true),
        (Lamp::PutOut, "· out: Android put it out (the phone may be too hot)</p>", true),
    ] {
        s.car.snapshot.lock().unwrap().headlight = Some(HeadlightView { mode: TorchMode::On, lamp });
        let page = s.page();
        assert!(page.contains(said), "{lamp:?}");
        assert_eq!(page.contains("<p class=\"warn\">Headlight: <b>On</b>"), warn, "{lamp:?}");
        assert_eq!(s.status()["drive"]["headlight"]["lit"], json!(lamp == Lamp::Lit));
    }
    // Off and back to Auto; "next" steps (the drive page's button); case and spaces.
    assert_eq!(s.form("/headlight", "mode=off").header("Location"), Some("/?d=headlight#headlight"));
    assert_eq!(s.form("/headlight", "mode=+AUTO+").header("Location"), Some("/?d=headlight#headlight"));
    assert_eq!(s.form("/headlight", "mode=next").header("Location"), Some("/?d=headlight#headlight"));
    assert_eq!(s.car.take_log(), ["headlight on", "headlight off", "headlight auto", "headlight on"]);
    // Nonsense: refused, nothing turned.
    for body in ["mode=bright", "mode=", "", "mode=on%00", "modes=on", "mode=auto;off"] {
        assert_eq!(s.form("/headlight", body).header("Location"), Some("/?d=bad-request#headlight"), "{body}");
    }
    // The JSON API, as a script (or the drive page) would use it.
    let r = s.api("/api/headlight", r#"{"mode":"off"}"#);
    assert_eq!(r.status, 200);
    assert_eq!(r.json()["headlight"]["mode"], json!("off"));
    for body in [r#"{"mode":"dim"}"#, r#"{"mode":1}"#, r#"{}"#, "mode=on", "{"] {
        assert_eq!(s.api("/api/headlight", body).status, 400, "{body}");
    }
    assert_eq!(s.car.take_log(), ["headlight off"]);

    // Only the car's own page, by the phone's address: no Origin, another site's, a public
    // DNS name (rebinding).
    let post = |path: &str, headers: &[(&str, &str)], body: &str| raw(s.port, &request("POST", path, headers, body.as_bytes())).status;
    for h in [
        &[("Host", "192.168.1.23:8000")][..],
        &[("Host", "192.168.1.23:8000"), ("Origin", "http://evil.example")],
        &[("Host", "192.168.1.23:8000"), ("Sec-Fetch-Site", "cross-site")],
        &[("Host", "192.168.1.23:8000"), ("Referer", "http://evil.example/")],
        &[("Host", "evil.example:8000"), ("Origin", "http://evil.example:8000")],
        &[("Host", "evil.example:8000"), ("X-Car-Request", "1")],
    ] {
        assert_eq!(post("/headlight", h, "mode=on"), 403, "{h:?}");
        assert_eq!(post("/api/headlight", h, r#"{"mode":"on"}"#), 403, "{h:?}");
    }
    assert!(s.car.log().is_empty(), "{:?}", s.car.log());
    for h in [&[("Host", "192.168.1.23:8000"), ("Origin", "http://192.168.1.23:8000")][..], &[("Host", "192.168.1.23:8000"), ("Sec-Fetch-Site", "same-origin")]] {
        assert_eq!(post("/headlight", h, "mode=on"), 303, "{h:?}");
    }
    // None of it moved the car or released the stop.
    assert!(s.car.take_log().iter().all(|c| c.starts_with("headlight ")));
    assert!(s.car.estop.load(Ordering::SeqCst));
}
