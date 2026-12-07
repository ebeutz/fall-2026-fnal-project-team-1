//! The website in front of the real car (`robocar_core::car::Car`, with the app's
//! simulator where it is needed), as the app wires them: what the page shows right after
//! a command must be what the car does.

mod common;

use std::sync::Arc;
use std::thread;
use std::time::Duration;

use common::*;
use robocar_audio::audio::{Audio, Voice};
use robocar_audio::web::{self, App, EstopTaps};
use robocar_core::car::{Car, Dirs};
use robocar_core::platform::Silent;
use robocar_core::Config;

struct RealSite {
    port: u16,
    car: Arc<Car>,
    _dir: TempDir,
}

impl Drop for RealSite {
    fn drop(&mut self) {
        self.car.shutdown();
    }
}

fn real_site(tag: &str) -> RealSite {
    let dir = TempDir::new(tag);
    let dirs = Dirs { routes: dir.path().join("routes"), data: dir.path().join("data") };
    std::fs::create_dir_all(&dirs.routes).unwrap();
    std::fs::create_dir_all(&dirs.data).unwrap();
    let car = Car::start(Config::default(), dirs.clone(), Arc::new(Silent));
    let synth = FakeSynth::new(SynthMode::Ok);
    let audio = Arc::new(Audio::new(None, dir.path().join("music"), Voice::default(), 0.5, true, true, Box::new(SharedSynth(synth)), dir.path().join("cache")));
    let app = App { audio, drive: car.clone(), routes_dir: dirs.routes, estop_taps: Arc::new(EstopTaps::default()), results: Default::default(), camera: Default::default(), settings: Default::default() };
    let port = std::net::TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
    thread::spawn(move || web::serve(app, &format!("127.0.0.1:{port}"), 2));
    for _ in 0..250 {
        if std::net::TcpStream::connect(("127.0.0.1", port)).is_ok() {
            return RealSite { port, car, _dir: dir };
        }
        thread::sleep(Duration::from_millis(20));
    }
    panic!("the test server did not start");
}

fn form(port: u16, path: &str, body: &str) -> Reply {
    raw(port, &request("POST", path, &[("Origin", "http://127.0.0.1:8000"), ("Content-Type", "application/x-www-form-urlencoded")], body.as_bytes()))
}

/// Released on the page: the page it comes back to says so, and shows the stop button, not
/// "EMERGENCY STOP ENGAGED" with a Release button under "Emergency stop released". The car's
/// last reported status (up to a control cycle old) said engaged and was shown as it was.
#[test]
fn the_page_after_a_release_shows_the_car_released() {
    let s = real_site("release-shown");
    for round in 0..10 {
        // Engaged on the phone's screen (not a tap on the website: no 3 s hold here).
        s.car.set_estop(true);
        thread::sleep(Duration::from_millis(150));
        let page = raw(s.port, &request("GET", "/", &[], b"")).text();
        assert!(page.contains("EMERGENCY STOP ENGAGED"), "round {round}: engaged, the page does not say so");
        let r = form(s.port, "/drive", "action=release");
        assert_eq!(r.header("Location"), Some("/?d=released#top"), "round {round}");
        let page = raw(s.port, &request("GET", "/?d=released", &[], b"")).text();
        assert!(page.contains("Emergency stop released"));
        assert!(!page.contains("EMERGENCY STOP ENGAGED") && page.contains("value=\"estop\""), "round {round}: released, the page still shows the stop engaged");
        let status = raw(s.port, &request("GET", "/api/status", &[], b"")).json();
        assert_eq!(status["drive"]["estop"], false, "round {round}");
    }
}
