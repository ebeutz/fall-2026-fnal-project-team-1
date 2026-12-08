//! The phone website and the sound engine without the phone and without the car, for
//! testing from a laptop with curl or a browser:
//!
//! ```text
//! cargo run -p robocar_audio --example web_stub
//! ```
//!
//! The real `web::serve` and `Audio` run against a stand-in for the car
//! (`robocar_core::car::Car` on the phone). Every command the website gives the car is
//! printed, one line each, with the time since start:
//!
//! ```text
//! 12.345 estop true
//! 12.901 command "start loop" -> accepted: Start(Some("loop")); route file: loop.gpx
//! ```
//!
//! Navigator commands are parsed with the navigator's own parser
//! (`robocar_autonomy::commands`) and route names are looked up the way the navigator
//! does, so "accepted" means the navigator would take that exact text.
//!
//! Speech uses espeak-ng (`Espeak`), where the phone uses Android's TextToSpeech.
//!
//! Environment:
//! - `LISTEN`: address, default `127.0.0.1:8000`
//! - `ROUTES_DIR`, `MUSIC_DIR`: default to folders under the system temp directory
//! - `SOUND`: `none` (default: no sound output, as in CI), `default` (the machine's
//!   speaker, opened with `Speaker` as on the phone), `virtual` (an output that plays to
//!   nowhere in real time and prints when it goes quiet or loud) or `stalled` (an output
//!   that never takes a sample, like a sound device that hung)
//! - `SCENE`: what the stand-in car reports: `parked` (default), `driving`, `person`,
//!   `offline` (no navigator, safety or camera) or `hostile` (markup in every text the
//!   page shows, to check it is escaped)

use robocar_audio::audio::{Audio, AudioHandle, Espeak, Voice};
use robocar_audio::{web, Speaker};
use robocar_autonomy::audio_policy::Mood;
use robocar_autonomy::codes::{nav, safety};
use robocar_autonomy::commands::{self, NavCommand};
use robocar_autonomy::route;
use robocar_core::drive::{Drive, DriveSnapshot, SeenObject};
use robocar_core::platform::AudioSink;
use std::num::NonZero;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

fn since_start() -> f64 {
    static START: OnceLock<Instant> = OnceLock::new();
    START.get_or_init(Instant::now).elapsed().as_secs_f64()
}

fn say(line: &str) {
    println!("{:.3} {line}", since_start());
}

/// Prints the library's own log lines (what the app writes to logcat).
struct PrintLog;

impl log::Log for PrintLog {
    fn enabled(&self, m: &log::Metadata) -> bool {
        m.level() <= log::Level::Info
    }
    fn log(&self, r: &log::Record) {
        if self.enabled(r.metadata()) {
            say(&format!("log {}: {}", r.level(), r.args()));
        }
    }
    fn flush(&self) {}
}

/// The route file the navigator would load for `name` (its `route_file`).
fn navigator_route_file(dir: &Path, name: &str) -> Option<PathBuf> {
    let stem = route::sanitize_name(name)?;
    let mut found: Vec<PathBuf> = std::fs::read_dir(dir)
        .ok()?
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.is_file() && p.file_stem().and_then(|s| s.to_str()) == Some(stem.as_str()))
        .collect();
    found.sort();
    found.into_iter().next()
}

struct StubDrive {
    state: Mutex<DriveSnapshot>,
    routes_dir: PathBuf,
}

impl Drive for StubDrive {
    fn snapshot(&self) -> DriveSnapshot {
        self.state.lock().unwrap().clone()
    }

    fn command(&self, cmd: &str) -> Result<(), String> {
        let mut s = self.state.lock().unwrap();
        match commands::parse(cmd) {
            Err(e) => {
                say(&format!("command {cmd:?} -> REJECTED by the navigator's parser: {e}"));
                s.message = e;
            }
            Ok(c) => {
                let mut note = String::new();
                match &c {
                    NavCommand::Start(Some(name)) | NavCommand::Load(name) => match navigator_route_file(&self.routes_dir, name) {
                        Some(p) => {
                            note = format!("; route file: {}", p.file_name().unwrap_or_default().to_string_lossy());
                            s.route = name.clone();
                            if matches!(c, NavCommand::Start(_)) {
                                s.mode = nav::FOLLOWING;
                            }
                        }
                        None => note = "; REJECTED: the navigator finds no such route file".into(),
                    },
                    NavCommand::Start(None) => {
                        if s.route.is_empty() {
                            note = "; REJECTED: no route loaded".into();
                        } else {
                            s.mode = nav::FOLLOWING;
                        }
                    }
                    NavCommand::Goto(_) => {
                        s.route = "goto".into();
                        s.mode = nav::FOLLOWING;
                    }
                    NavCommand::Pause => s.mode = nav::PAUSED,
                    NavCommand::Resume => s.mode = nav::FOLLOWING,
                    NavCommand::Stop => s.mode = nav::IDLE,
                    NavCommand::Record(_) => {
                        s.recording = true;
                        s.recorded_points = 0;
                    }
                    NavCommand::Mark => s.recorded_points += 1,
                    NavCommand::RecordStop | NavCommand::RecordCancel => s.recording = false,
                    NavCommand::Reverse => {
                        if s.route.is_empty() {
                            note = "; REJECTED: no route loaded".into();
                        } else {
                            // The name `Route::reversed` gives it.
                            s.route = format!("{} (reversed)", s.route);
                        }
                    }
                    NavCommand::Speed(_) => {}
                }
                say(&format!("command {cmd:?} -> accepted: {c:?}{note}"));
                s.message = format!("{c:?}");
            }
        }
        Ok(())
    }

    fn set_estop(&self, on: bool) -> Result<(), String> {
        let mut s = self.state.lock().unwrap();
        s.estop = on;
        s.safety_state = if on { safety::ESTOP } else { safety::IDLE };
        // As the navigator: the emergency stop pauses a running route, and it stays
        // paused when the stop is released ('resume' goes on).
        if on && matches!(s.mode, nav::FOLLOWING | nav::WAITING | nav::AVOIDING | nav::NO_FIX) {
            s.mode = nav::PAUSED;
        }
        say(&format!("estop {on}"));
        Ok(())
    }

    fn recalibrate_camera(&self) -> Result<(), String> {
        say("recalibrate camera");
        Ok(())
    }
}

fn scene(name: &str) -> DriveSnapshot {
    let online = DriveSnapshot {
        nav_online: true,
        safety_online: true,
        camera_online: true,
        fix: true,
        latitude: 32.8803,
        longitude: -117.2342,
        heading: 45.0,
        camera_calibration: "field of view 66.0° (camera), 0.20 m high, tilted 7.5° down (gravity)".into(),
        ..Default::default()
    };
    let seen = |class: &str, distance: f32, in_path: bool| SeenObject { class: class.into(), distance, in_path, ..Default::default() };
    match name {
        "offline" => DriveSnapshot::default(),
        "driving" => DriveSnapshot {
            mode: nav::FOLLOWING,
            route: "loop".into(),
            waypoint_index: 1,
            waypoint_count: 3,
            route_length: 120.0,
            distance_remaining: 80.0,
            cross_track: 0.4,
            speed: 1.2,
            safety_state: safety::CLEAR,
            source: "nav".into(),
            seen: vec![seen("traffic cone", 4.2, false), seen("person", f32::NAN, false)],
            ..online
        },
        "person" => DriveSnapshot {
            mode: nav::WAITING,
            route: "loop".into(),
            waypoint_count: 3,
            route_length: 120.0,
            distance_remaining: 80.0,
            safety_state: safety::STOP_PERSON,
            safety_reason: "person 2.1 m ahead in the path".into(),
            source: "nav".into(),
            message: "waiting: person in the path".into(),
            seen: vec![seen("person", 2.1, true)],
            ..online
        },
        "hostile" => {
            let x = "<script>alert(1)</script><img src=x onerror=alert(2)>\"'&{{status}}";
            DriveSnapshot {
                route: x.into(),
                message: x.into(),
                safety_reason: x.into(),
                source: x.into(),
                camera_calibration: x.into(),
                seen: vec![seen(x, 1.0, true)],
                ..online
            }
        }
        _ => online,
    }
}

/// A sound output that goes nowhere: takes samples in real time and reports when the
/// output turns quiet or loud.
fn virtual_device() -> rodio::mixer::Mixer {
    let rate = 44_100u32;
    let (mixer, mut out) = rodio::mixer::mixer(NonZero::new(2).unwrap(), NonZero::new(rate).unwrap());
    std::thread::spawn(move || {
        let start = Instant::now();
        let (mut taken, mut loud) = (0u64, false);
        loop {
            let due = (start.elapsed().as_secs_f64() * (rate * 2) as f64) as u64;
            let mut peak = 0.0f32;
            while taken < due {
                peak = peak.max(out.next().unwrap_or(0.0).abs());
                taken += 1;
            }
            if (peak > 0.001) != loud {
                loud = !loud;
                say(if loud { "sound: playing" } else { "sound: silent" });
            }
            std::thread::sleep(Duration::from_millis(50));
        }
    });
    mixer
}

fn main() {
    since_start();
    let _ = log::set_logger(&PrintLog);
    log::set_max_level(log::LevelFilter::Info);
    let env = |k: &str| std::env::var(k).ok().filter(|v| !v.is_empty());
    let listen = env("LISTEN").unwrap_or_else(|| "127.0.0.1:8000".into());
    let tmp = std::env::temp_dir().join("robocar-web-stub");
    let routes_dir = env("ROUTES_DIR").map(PathBuf::from).unwrap_or_else(|| tmp.join("routes"));
    let music_dir = env("MUSIC_DIR").map(PathBuf::from).unwrap_or_else(|| tmp.join("music"));
    std::fs::create_dir_all(&routes_dir).expect("routes dir");
    for m in Mood::ALL {
        std::fs::create_dir_all(music_dir.join(m.folder())).expect("music dir");
    }

    // Kept alive until the process ends, like the app does.
    let mut speaker = None;
    let (mixer, _stalled) = match env("SOUND").as_deref() {
        Some("default") => match Speaker::open() {
            Ok(s) => {
                let m = s.mixer();
                speaker = Some(s);
                (Some(m), None)
            }
            Err(e) => {
                say(&format!("no sound output: {e}"));
                (None, None)
            }
        },
        Some("virtual") => (Some(virtual_device()), None),
        Some("stalled") => {
            let (m, never_read) = rodio::mixer::mixer(NonZero::new(2).unwrap(), NonZero::new(44_100).unwrap());
            (Some(m), Some(never_read))
        }
        _ => (None, None),
    };
    let audio = Arc::new(Audio::new(mixer, music_dir, Voice::default(), 0.6, true, true, Box::new(Espeak), tmp.join("cache")));
    let scene_name = env("SCENE").unwrap_or_else(|| "parked".into());
    let drive = Arc::new(StubDrive { state: Mutex::new(scene(&scene_name)), routes_dir: routes_dir.clone() });

    // What the car's control loop does for the music (through the same `AudioSink`).
    {
        let (sink, drive) = (AudioHandle(audio.clone()), drive.clone());
        std::thread::spawn(move || {
            let mut moods = robocar_autonomy::audio_policy::MoodTracker::default();
            loop {
                let d = drive.snapshot();
                let state = robocar_autonomy::audio_policy::DriveState { nav_mode: d.mode, safety_state: d.safety_state, manual: d.source == "teleop" };
                if let Some(m) = moods.update(Instant::now(), robocar_autonomy::audio_policy::mood(&state)) {
                    sink.set_mood(m);
                }
                sink.tick();
                std::thread::sleep(Duration::from_millis(200));
            }
        });
    }

    say(&format!("website on http://{listen}, scene '{scene_name}', routes in {}", routes_dir.display()));
    let app = web::App { audio, drive, routes_dir, estop_taps: Default::default(), results: Default::default(), camera: Default::default(), settings: Default::default() };
    if let Err(e) = web::serve(app, &listen, 4) {
        eprintln!("website: {e}");
        std::process::exit(1);
    }
    drop(speaker);
}
