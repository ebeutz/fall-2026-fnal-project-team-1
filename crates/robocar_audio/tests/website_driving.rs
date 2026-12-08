//! Driving from the website's drive page (`/drive`, `remote.rs`) against the real car
//! (`robocar_core::car::Car`) and the app's simulator, over HTTP as a browser does it:
//! the page and its script, the session cookie, one driver at a time, the checks on where
//! a command comes from, the emergency stop open to everyone, the switch that turns it
//! off, and end to end: commands at 10 Hz move the simulated car, silence stops it within
//! the timeout and a control cycle, and a virtual person ahead stops it at full throttle.

mod common;

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use common::*;
use robocar_audio::audio::{Audio, Voice};
use robocar_audio::web::{self, App, EstopTaps};
use robocar_autonomy::audio_policy::Mood;
use robocar_core::car::{Car, Dirs};
use robocar_core::drive::Drive;
use robocar_core::msgs::Detections;
use robocar_core::platform::AudioSink;
use robocar_core::Config;
use robocar_sim::{Hooks, SimConfig, Simulator, TorchStandIn, WithSimulator};

/// What the car says.
#[derive(Default)]
struct Said(Mutex<Vec<String>>);

impl AudioSink for Said {
    fn announce(&self, text: &str) {
        self.0.lock().unwrap().push(text.to_string());
    }
    fn set_mood(&self, _: Mood) {}
    fn tick(&self) {}
}

impl Said {
    fn has(&self, text: &str) -> bool {
        self.0.lock().unwrap().iter().any(|s| s == text)
    }
}

struct Rig {
    port: u16,
    car: Arc<Car>,
    sim: Arc<Simulator>,
    said: Arc<Said>,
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

/// The website on the real car with the simulator (off until turned on), an empty camera
/// frame every 100 ms (with the simulator's virtual obstacles added while it runs).
fn rig(tag: &str, cfg: Config) -> Rig {
    let dir = TempDir::new(tag);
    let dirs = Dirs { routes: dir.path().join("routes"), data: dir.path().join("data") };
    std::fs::create_dir_all(&dirs.routes).unwrap();
    std::fs::create_dir_all(&dirs.data).unwrap();
    let said = Arc::new(Said::default());
    let car = Car::start(cfg.clone(), dirs.clone(), said.clone());
    let hooks = {
        let car = car.clone();
        Hooks { engage_estop: Box::new(move || car.set_estop(true)), field_at: Box::new(|_, _| None) }
    };
    let sim_cfg = SimConfig { start_lat: Some(32.8801), start_lon: Some(-117.2340), start_heading: Some(90.0), gps_noise: 0.5, ..SimConfig::default() };
    let sim = Simulator::new(car.clone(), sim_cfg, cfg.vesc.clone(), dirs.routes.clone(), hooks);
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
    let audio = Arc::new(Audio::new(None, dir.path().join("music"), Voice::default(), 0.5, true, true, Box::new(SharedSynth(FakeSynth::new(SynthMode::Ok))), dir.path().join("cache")));
    let drive = Arc::new(WithSimulator { drive: car.clone(), sim: sim.clone() });
    let app = App { audio, drive, routes_dir: dirs.routes, estop_taps: Arc::new(EstopTaps::default()), results: Default::default(), camera: Default::default(), settings: Default::default() };
    let port = std::net::TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
    thread::spawn(move || web::serve(app, &format!("127.0.0.1:{port}"), 2));
    for _ in 0..250 {
        if std::net::TcpStream::connect(("127.0.0.1", port)).is_ok() {
            return Rig { port, car, sim, said, stop, _dir: dir };
        }
        thread::sleep(Duration::from_millis(20));
    }
    panic!("the test server did not start");
}

const ORIGIN: (&str, &str) = ("Origin", "http://127.0.0.1:8000");

/// A browser: its session cookie, from the drive page.
fn open_page(port: u16) -> String {
    let r = raw(port, &request("GET", "/drive", &[], b""));
    assert_eq!(r.status, 200, "{}", r.text());
    let cookie = r.header("Set-Cookie").expect("a session cookie").to_string();
    assert!(cookie.contains("HttpOnly") && cookie.contains("SameSite=Strict") && cookie.contains("Path=/"), "{cookie}");
    cookie.split(';').next().unwrap().to_string()
}

fn command_with(port: u16, headers: &[(&str, &str)], body: &str) -> Reply {
    let mut h = vec![("Content-Type", "application/json")];
    h.extend_from_slice(headers);
    raw(port, &request("POST", "/drive/command", &h, body.as_bytes()))
}

/// A command from the page, as the browser sends it.
fn command(port: u16, cookie: &str, body: &str) -> Reply {
    command_with(port, &[ORIGIN, ("Cookie", cookie)], body)
}

fn status(port: u16, cookie: &str) -> serde_json::Value {
    let r = raw(port, &request("GET", "/drive/status", &[("Cookie", cookie)], b""));
    assert_eq!(r.status, 200);
    r.json()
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

/// The drive page has its own script and nothing else; every other page stays
/// script-free, and the main page links to it.
#[test]
fn the_drive_page_runs_only_its_own_script() {
    let r = rig("drive-csp", Config::default());
    let page = raw(r.port, &request("GET", "/drive", &[], b""));
    let csp = page.header("Content-Security-Policy").unwrap();
    assert!(csp.contains("script-src 'self'") && csp.contains("connect-src 'self'"), "{csp}");
    let script_src = csp.split(';').find(|d| d.trim().starts_with("script-src")).unwrap();
    assert_eq!(script_src.trim(), "script-src 'self'", "no inline script, no other origin");
    assert!(csp.contains("default-src 'none'") && csp.contains("frame-ancestors 'none'"));
    let html = page.text();
    assert_eq!(html.matches("<script").count(), 1);
    assert!(html.contains("<script src=\"/drive.js\" defer></script>"));
    assert!(html.contains("src=\"/camera.mjpg\"") && html.contains("alt=\"camera feed unavailable\""));
    let js = raw(r.port, &request("GET", "/drive.js", &[], b""));
    assert_eq!(js.status, 200);
    assert!(js.header("Content-Type").unwrap().starts_with("text/javascript") && js.header("X-Content-Type-Options") == Some("nosniff"));
    assert!(js.text().contains("/drive/command"));

    let main = raw(r.port, &request("GET", "/", &[], b""));
    assert!(!main.text().contains("<script"), "the main page stays script-free");
    assert!(!main.header("Content-Security-Policy").unwrap().contains("script-src"));
    assert!(main.text().contains("href=\"/drive\""), "the main page links to the drive page");
    // A browser with its cookie gets no new one.
    let cookie = open_page(r.port);
    let again = raw(r.port, &request("GET", "/drive", &[("Cookie", &cookie)], b""));
    assert!(again.header("Set-Cookie").is_none());
    // By a public name (DNS rebinding): refused, the page and the commands.
    let evil = [("Host", "car.evil.example:8000"), ("Origin", "http://car.evil.example:8000"), ("Cookie", cookie.as_str())];
    assert_eq!(raw(r.port, &request("GET", "/drive", &evil[..1], b"")).status, 403);
    assert_eq!(command_with(r.port, &evil, r#"{"throttle":1}"#).status, 403);
    assert_eq!(raw(r.port, &request("GET", "/drive/status", &evil[..1], b"")).status, 403);
}

/// Commands come only from the car's own page with its session: no cookie, another
/// Origin (even with `X-Car-Request`), no Origin nor `Sec-Fetch-Site`, a cross-site fetch,
/// a cookie this site never gives: refused. `Sec-Fetch-Site: same-origin` without an
/// Origin is the page.
#[test]
fn commands_need_the_session_and_the_cars_own_page() {
    let r = rig("drive-origin", Config::default());
    let cookie = open_page(r.port);
    let held = r#"{"throttle":0.5,"steer":0}"#;
    for (headers, why) in [
        (vec![ORIGIN], "no cookie"),
        (vec![("Origin", "http://evil.example"), ("Cookie", cookie.as_str())], "another origin"),
        (vec![("Origin", "http://evil.example"), ("X-Car-Request", "1"), ("Cookie", cookie.as_str())], "another origin with the header"),
        (vec![("Origin", "null"), ("Cookie", cookie.as_str())], "an opaque origin"),
        (vec![("Cookie", cookie.as_str())], "no origin at all"),
        (vec![("X-Car-Request", "1"), ("Cookie", cookie.as_str())], "the API header alone"),
        (vec![("Sec-Fetch-Site", "cross-site"), ("Cookie", cookie.as_str())], "a cross-site fetch"),
        (vec![ORIGIN, ("Cookie", "car_session=not-ours")], "a cookie this site never gave"),
    ] {
        let reply = command_with(r.port, &headers, held);
        assert_eq!(reply.status, 403, "{why}: {}", reply.text());
    }
    assert!(r.car.snapshot().source.is_empty() && Drive::remote_view(&*r.car, "").holder.is_none(), "nothing reached the car");
    let ok = command_with(r.port, &[("Sec-Fetch-Site", "same-origin"), ("Cookie", &cookie)], held);
    assert_eq!(ok.status, 200, "{}", ok.text());
    assert_eq!(ok.json()["you"], true);
    // GET is not a command.
    assert_eq!(raw(r.port, &request("GET", "/drive/command", &[("Cookie", &cookie)], b"")).status, 405);
    // Nonsense bodies.
    assert_eq!(command(r.port, &cookie, "not json").status, 400);
    assert_eq!(command(r.port, &cookie, &format!("{{\"throttle\":1,\"pad\":\"{}\"}}", "x".repeat(2000))).status, 413);
}

/// One browser drives at a time: the second sees who and is refused until the first has
/// been quiet for a few seconds; anyone can still engage the emergency stop, unpaired,
/// without the drive page.
#[test]
fn one_driver_at_a_time_and_the_stop_for_everyone() {
    let r = rig("drive-slot", Config::default());
    let (a, b) = (open_page(r.port), open_page(r.port));
    assert_ne!(a, b);
    assert_eq!(command(r.port, &a, r#"{"throttle":0.3}"#).status, 200);
    let refused = command(r.port, &b, r#"{"throttle":0.3}"#);
    assert_eq!(refused.status, 409);
    let j = refused.json();
    assert!(j["error"].as_str().unwrap().contains("127.0.0.1 is driving"), "{j}");
    assert!(j["slot"].as_str().unwrap().contains("Someone else (127.0.0.1) is driving"), "{j}");
    assert_eq!(status(r.port, &b)["you"], false);
    assert_eq!(status(r.port, &a)["you"], true);
    // The emergency stop: from the second browser, and from anyone with no cookie or
    // Origin at all (the main page's rule).
    let stop = raw(r.port, &request("POST", "/drive", &[("Content-Type", "application/x-www-form-urlencoded")], b"action=estop"));
    assert_eq!(stop.status, 303);
    assert!(r.car.snapshot().estop);
    // The first lets go; the slot stays its own for a few seconds, then the second takes it.
    assert_eq!(command(r.port, &a, r#"{"release":true}"#).status, 200);
    thread::sleep(Duration::from_millis(2000));
    assert_eq!(command(r.port, &b, r#"{"throttle":0.3}"#).status, 409);
    assert!(wait(6.0, || command(r.port, &b, r#"{"release":true}"#).status == 200), "the slot came free");
    assert_eq!(status(r.port, &b)["you"], true);
    assert_eq!(command(r.port, &a, r#"{"throttle":0.3}"#).status, 409);
}

/// `web_driving = false`: the page and its endpoints are not there (404, saying why), and
/// the emergency stop still is.
#[test]
fn website_driving_can_be_turned_off() {
    let mut cfg = Config::default();
    cfg.teleop.web_driving = false;
    let r = rig("drive-off", cfg);
    let page = raw(r.port, &request("GET", "/drive", &[], b""));
    assert_eq!(page.status, 404);
    assert!(page.text().contains("web_driving = false") && !page.text().contains("<script"));
    assert!(page.header("Set-Cookie").is_none());
    assert_eq!(raw(r.port, &request("GET", "/drive.js", &[], b"")).status, 404);
    assert_eq!(command(r.port, "car_session=0123456789abcdef0123456789abcdef", r#"{"throttle":1}"#).status, 404);
    assert_eq!(raw(r.port, &request("POST", "/drive", &[], b"action=estop")).status, 303);
    assert!(r.car.snapshot().estop);
}

/// Turn the simulator on and release the stop it engages; wait for its VESC.
fn simulate(r: &Rig) {
    r.sim.action("on", None).unwrap();
    assert!(wait(3.0, || r.car.vesc_connected()), "the simulated VESC is driven");
    r.car.set_estop(false);
    assert!(!r.car.snapshot().estop);
}

/// Send `body` 10 times a second for `secs`, as the page does while held; the car's
/// highest speed meanwhile.
fn hold(r: &Rig, cookie: &str, body: &str, secs: f64) -> f64 {
    let until = Instant::now() + Duration::from_secs_f64(secs);
    let mut fastest = 0.0f64;
    while Instant::now() < until {
        let reply = command(r.port, cookie, body);
        assert_eq!(reply.status, 200, "{}", reply.text());
        fastest = fastest.max(r.sim.snapshot().speed);
        thread::sleep(Duration::from_millis(100));
    }
    fastest
}

/// End to end: commands at 10 Hz drive the simulated car (and the website, the screen and
/// the voice say so); when they stop coming the car is stopped within the timeout and a
/// control cycle, and says the driver is gone; a let go stops it too.
#[test]
fn the_simulated_car_drives_from_the_website_and_stops_when_the_page_goes_quiet() {
    let r = rig("drive-e2e", Config::default());
    simulate(&r);
    let cookie = open_page(r.port);
    let fastest = hold(&r, &cookie, r#"{"throttle":0.6,"steer":0}"#, 3.0);
    assert!(fastest > 0.3, "the simulated car moved: {fastest} m/s");
    assert!(fastest <= Config::default().teleop.max_speed + 0.05, "{fastest}");
    let s = status(r.port, &cookie);
    assert_eq!((s["driver"].as_str(), s["website_driving"].as_bool(), s["you"].as_bool()), (Some("web"), Some(true), Some(true)), "{s}");
    assert!(s["who"].as_str().unwrap().contains("You are driving"), "{s}");
    assert!(r.car.screen_lines().iter().any(|l| l == "website driving: 127.0.0.1"), "{:?}", r.car.screen_lines());
    let main = raw(r.port, &request("GET", "/", &[], b"")).text();
    assert!(main.contains("driven from the website"));
    assert!(wait(1.0, || r.said.has("Website driving.")));

    // The page goes quiet (closed, hidden, the Wi-Fi gone): the car stops asking within
    // the timeout and a cycle, and says so.
    let quiet = Instant::now();
    let timeout = Config::default().teleop.web_timeout;
    assert!(wait(2.0, || r.car.snapshot().source != "web" || r.car.snapshot().speed == 0.0));
    let asked_zero_after = quiet.elapsed().as_secs_f64();
    assert!(asked_zero_after <= timeout + 0.05 + 0.15, "the governor stopped asking after {asked_zero_after:.2} s");
    assert!(wait(1.0, || r.said.has("Website driver gone. Stopping.")));
    assert!(wait(5.0, || r.sim.snapshot().speed.abs() < 0.05), "the simulated car stopped: {}", r.sim.snapshot().speed);
    assert!(!r.car.screen_lines().iter().any(|l| l.starts_with("website driving")));

    // Again, and let go: stopped at once, and no "gone".
    let before = r.said.0.lock().unwrap().iter().filter(|s| s.contains("gone")).count();
    assert!(hold(&r, &cookie, r#"{"throttle":0.6}"#, 2.0) > 0.3);
    assert_eq!(command(r.port, &cookie, r#"{"release":true}"#).status, 200);
    assert!(wait(5.0, || r.sim.snapshot().speed.abs() < 0.05));
    assert_eq!(r.said.0.lock().unwrap().iter().filter(|s| s.contains("gone")).count(), before);
}

/// A virtual person ahead: the governor stops the car whatever the website asks, at full
/// throttle; the emergency stop holds against the website too.
#[test]
fn the_governor_and_the_stop_hold_against_the_website() {
    let r = rig("drive-person", Config::default());
    simulate(&r);
    let cookie = open_page(r.port);
    r.sim.action("person", Some("4")).unwrap();
    let until = Instant::now() + Duration::from_secs(4);
    let mut last_reason = String::new();
    while Instant::now() < until {
        assert_eq!(command(r.port, &cookie, r#"{"throttle":1,"turbo":true}"#).status, 200);
        let d = r.car.snapshot();
        if d.source == "web" {
            last_reason = d.safety_reason.clone();
        }
        thread::sleep(Duration::from_millis(100));
    }
    let car = r.sim.snapshot().car.unwrap();
    let person = r.sim.snapshot().obstacles.iter().find(|o| o.class == "person").map(|o| (o.x, o.y)).unwrap();
    let gap = ((person.0 - car.0).powi(2) + (person.1 - car.1).powi(2)).sqrt();
    assert!(r.sim.snapshot().speed.abs() < 0.05, "stopped for the person: {} m/s", r.sim.snapshot().speed);
    assert!(gap > 1.0, "stopped short of the person: {gap:.2} m");
    assert!(last_reason.contains("person"), "{last_reason}");
    let _ = command(r.port, &cookie, r#"{"release":true}"#);

    r.sim.action("clear", None).unwrap();
    let stop = raw(r.port, &request("POST", "/api/drive", &[("Content-Type", "application/json")], br#"{"action":"estop"}"#));
    assert_eq!(stop.status, 200, "{}", stop.text());
    let fastest = hold(&r, &cookie, r#"{"throttle":1}"#, 2.0);
    assert!(fastest < 0.05, "moved under the emergency stop: {fastest}");
    assert_eq!(status(r.port, &cookie)["estop"], true);
}

/// The headlight from the drive page, against the real car with the torch stand-in (as in
/// `web_sim`): the button is in the page (and its one script), one press steps it through
/// Auto, On and Off within the camera's look (about a second), as the torch really does,
/// the car says it once, the status and the screen show it, and none of it moves the car
/// or releases the emergency stop. A closed camera puts it out; open again, it is back.
#[test]
fn the_headlight_from_the_drive_page() {
    let r = rig("drive-headlight", Config::default());
    simulate(&r);
    let torch = TorchStandIn::new(r.car.headlight());
    torch.spawn();
    r.car.set_estop(true);
    let cookie = open_page(r.port);
    assert!(wait(2.0, || status(r.port, &cookie)["headlight"]["state"] == "out"));

    let page = raw(r.port, &request("GET", "/drive", &[("Cookie", &cookie)], b"")).text();
    assert_eq!(page.matches("<script").count(), 1);
    assert!(page.contains("<form id=\"headlight\" method=\"post\" action=\"/headlight\">"), "{page}");
    assert!(page.contains("<button id=\"headlight-button\" name=\"mode\" value=\"next\">Headlight: Auto · out (light enough)</button>"), "{page}");
    let js = raw(r.port, &request("GET", "/drive.js", &[], b"")).text();
    assert!(js.contains("/api/headlight") && js.contains("KeyL") && js.contains("buttons[9]"));

    let press = || {
        let reply = raw(r.port, &request("POST", "/api/headlight", &[ORIGIN, ("Cookie", &cookie), ("Content-Type", "application/json")], br#"{"mode":"next"}"#));
        assert_eq!(reply.status, 200, "{}", reply.text());
        reply.json()["headlight"].clone()
    };
    let asked = Instant::now();
    let h = press();
    assert!(asked.elapsed() < Duration::from_millis(1300), "{:?}", asked.elapsed());
    assert_eq!((h["mode"].as_str(), h["lit"].as_bool(), h["label"].as_str()), (Some("on"), Some(true), Some("Headlight: On · lit")), "{h}");
    assert!(r.car.headlight().lit());
    assert!(wait(1.0, || r.said.has("Headlight on.")));
    let s = status(r.port, &cookie);
    assert_eq!((s["headlight"]["mode"].as_str(), s["headlight"]["lit"].as_bool(), s["estop"].as_bool()), (Some("on"), Some(true), Some(true)), "{s}");
    assert!(wait(2.0, || r.car.screen_lines().iter().any(|l| l.starts_with("light: ") && l.ends_with("; headlight on: lit"))), "{:?}", r.car.screen_lines());
    let main = raw(r.port, &request("GET", "/", &[], b"")).text();
    assert!(main.contains("<p>Headlight: <b>On</b> · lit</p>"));

    // Without the script: the plain form, back to the car's page.
    let form = raw(r.port, &request("POST", "/headlight", &[ORIGIN, ("Content-Type", "application/x-www-form-urlencoded")], b"mode=next"));
    assert_eq!((form.status, form.header("Location")), (303, Some("/?d=headlight#headlight")));
    assert_eq!(r.car.headlight().view().mode.name(), "off");
    assert!(!r.car.headlight().lit());
    assert!(wait(1.0, || r.said.has("Headlight off.")));
    let h = press();
    assert_eq!((h["mode"].as_str(), h["state"].as_str()), (Some("auto"), Some("out")), "{h}");
    assert!(wait(1.0, || r.said.has("Headlight automatic.")));

    // Another site cannot switch it.
    let evil = raw(r.port, &request("POST", "/api/headlight", &[("Origin", "http://evil.example"), ("Cookie", &cookie), ("Content-Type", "application/json")], br#"{"mode":"on"}"#));
    assert_eq!(evil.status, 403);
    assert_eq!(r.car.headlight().view().mode.name(), "auto");

    // The camera closes (the app off the screen): out, and the page says why; it follows
    // the switch again once open.
    assert_eq!(press()["mode"], "on");
    torch.set_open(false);
    assert!(wait(1.0, || status(r.port, &cookie)["headlight"]["state"] == "camera-closed"));
    assert!(!r.car.headlight().lit());
    assert!(raw(r.port, &request("GET", "/", &[], b"")).text().contains("Headlight: <b>On</b> · the camera is not open, so it is out"));
    torch.set_open(true);
    assert!(wait(1.0, || r.car.headlight().lit()));

    // None of it moved the car or released the stop; the stop did not hold it back.
    assert!(r.car.snapshot().estop);
    assert!(r.sim.snapshot().speed.abs() < 0.05);
    assert_eq!(r.said.0.lock().unwrap().iter().filter(|s| s.starts_with("Headlight")).count(), 4, "{:?}", r.said.0.lock().unwrap());
}
