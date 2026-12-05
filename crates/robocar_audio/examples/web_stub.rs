//! The phone website and the sound engine without ROS and without the car, for testing
//! from a laptop with curl or a browser:
//!
//! ```text
//! cargo run -p robocar_audio --no-default-features --example web_stub
//! ```
//!
//! The real `web::serve` and `Audio` run against a stand-in for the ROS side. Every
//! message the node would publish is printed, one line each, with the time since start:
//!
//! ```text
//! 12.345 safety/estop true
//! 12.901 nav/command "start" -> accepted: Start
//! ```
//!
//! `nav/command` texts are parsed with robocar-navigator's own parser
//! (`robocar_autonomy::commands`), so "accepted" means the navigator would take that
//! exact text. "Recalibrate line colour" plays out as the detector does it: learning for
//! about a second, or, in the `noline` scene, "no yellow line in view".
//!
//! Environment:
//! - `LISTEN`: address, default `127.0.0.1:8000`
//! - `MUSIC_DIR`: defaults to a folder under the system temp directory
//! - `SOUND`: `none` (default: no sound device, as in CI), `default` (the machine's
//!   speaker), `virtual` (a device that plays to nowhere in real time and prints when
//!   it goes quiet or loud) or `stalled` (a device that never takes a sample, like a
//!   USB speaker that hung)
//! - `SCENE`: what the stand-in car reports: `parked` (default), `driving`, `person`,
//!   `noline` (standing off the track), `offline` (no navigator, safety or camera) or
//!   `hostile` (markup in every text the page shows, to check it is escaped)

use robocar_audio::audio::{Audio, Voice};
use robocar_audio::drive::{colour_state, steering_state, Drive, DriveSnapshot, LineView, Recalibration, SeenObject};
use robocar_audio::web;
use robocar_autonomy::audio_policy::Mood;
use robocar_autonomy::codes::{nav, safety};
use robocar_autonomy::commands::{self, NavCommand};
use robocar_autonomy::line_colour::{says_no_line, NO_LINE_TEXT};
use std::num::NonZero;
use std::path::PathBuf;
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

fn since_start() -> f64 {
    static START: OnceLock<Instant> = OnceLock::new();
    START.get_or_init(Instant::now).elapsed().as_secs_f64()
}

fn say(line: &str) {
    println!("{:.3} {line}", since_start());
}

/// Prints the library's own log lines (what the node writes to the journal).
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

/// A stand-in detector: the colour of the line, relearnt on a press.
struct StubLine {
    /// The line is in view (not in the `noline` scene).
    in_view: bool,
    pressed: Option<Instant>,
    recal: Option<Recalibration>,
    camera_pressed: Option<Instant>,
    camera_recal: Option<Recalibration>,
}

/// How long the stand-in takes to learn the colour: about `LEARN_FRAMES` frames.
const LEARN_TIME: Duration = Duration::from_millis(800);
/// And to measure the floor again after "Recalibrate camera".
const FLOOR_TIME: Duration = Duration::from_millis(1500);

impl StubLine {
    /// The detector's report now, as `track/line` would carry it.
    fn report(&mut self, now: Instant, line: &mut LineView) {
        let since = self.pressed.map(|t| now.saturating_duration_since(t));
        let learning = match since {
            // The reset arrives with the next frame.
            Some(s) if s >= Duration::from_millis(70) => !self.in_view || s < LEARN_TIME,
            _ => !self.in_view,
        };
        line.colour_state = if learning { colour_state::LEARNING } else { colour_state::LEARNT };
        line.colour_progress = match since {
            Some(s) if learning && self.in_view => (s.as_secs_f32() / LEARN_TIME.as_secs_f32()).min(1.0),
            _ => 0.0,
        };
        line.calibration = if !learning {
            "Line colour recalibrated (hue 84°, saturation 0.41, 1.9 x as bright as the floor).".into()
        } else if !self.in_view && since.is_none_or(|s| s >= Duration::from_secs(3)) {
            format!("{NO_LINE_TEXT}: stand the car on the track with the line ahead of it.")
        } else {
            "Learning the line colour.".into()
        };
        line.found = self.in_view && !learning;
        line.camera_ready = self.camera_pressed.is_none_or(|t| now.saturating_duration_since(t) >= FLOOR_TIME);
        if let Some(r) = &mut self.recal {
            r.report(now, learning, says_no_line(&line.calibration));
        }
        if let Some(r) = &mut self.camera_recal {
            r.report(now, !line.camera_ready, false);
        }
    }
}

struct StubDrive {
    state: Mutex<DriveSnapshot>,
    line: Mutex<StubLine>,
}

impl Drive for StubDrive {
    fn snapshot(&self) -> DriveSnapshot {
        let mut d = self.state.lock().unwrap().clone();
        let now = Instant::now();
        let mut l = self.line.lock().unwrap();
        if d.line_online {
            l.report(now, &mut d.line);
        }
        d.line_recal = l.recal.map(|r| r.view(now));
        d.camera_recal = l.camera_recal.map(|r| r.view(now));
        d
    }

    fn command(&self, cmd: &str) -> Result<(), String> {
        let mut s = self.state.lock().unwrap();
        match commands::parse(cmd) {
            Err(e) => {
                say(&format!("nav/command {cmd:?} -> REJECTED by the navigator's parser: {e}"));
                s.message = e;
            }
            Ok(c) => {
                match &c {
                    NavCommand::Start | NavCommand::Resume => s.mode = nav::FOLLOWING,
                    NavCommand::Pause => s.mode = nav::PAUSED,
                    NavCommand::Stop => s.mode = nav::IDLE,
                    NavCommand::Speed(v) => s.cruise_speed = *v,
                    NavCommand::SteeringReset => {
                        s.steering_trim = 0.0;
                        s.steering_state = steering_state::LEARNING;
                        s.steering_progress = 0.0;
                        s.steering_calibration = "Steering trim forgotten: learning it on straight line.".into();
                    }
                }
                say(&format!("nav/command {cmd:?} -> accepted: {c:?}"));
                s.message = format!("{c:?}");
            }
        }
        Ok(())
    }

    fn set_estop(&self, on: bool) -> Result<(), String> {
        let mut s = self.state.lock().unwrap();
        s.estop = on;
        s.safety_state = if on { safety::ESTOP } else { safety::IDLE };
        // As robocar-navigator: the emergency stop pauses it, and it stays paused when
        // the stop is released ('resume' goes on).
        if on && nav::active(s.mode) {
            s.mode = nav::PAUSED;
        }
        say(&format!("safety/estop {on}"));
        Ok(())
    }

    fn recalibrate_camera(&self) -> Result<(), String> {
        say("camera/calibration/reset \"reset\"");
        let now = Instant::now();
        let mut l = self.line.lock().unwrap();
        l.camera_pressed = Some(now);
        l.camera_recal = Some(Recalibration::pressed(now));
        Ok(())
    }

    fn recalibrate_line(&self) -> Result<(), String> {
        say("track/line/reset \"reset\"");
        let now = Instant::now();
        let mut l = self.line.lock().unwrap();
        l.pressed = Some(now);
        l.recal = Some(Recalibration::pressed(now));
        Ok(())
    }
}

fn scene(name: &str) -> DriveSnapshot {
    let line = LineView {
        found: true,
        confidence: 0.85,
        points: (0..32).map(|i| i as f32 * 0.1).map(|s| (0.6 + s, 0.05 + 0.04 * s * s)).collect(),
        offset: 0.05,
        heading: 0.0,
        curvature: 0.08,
        range: 3.1,
        segments: 3,
        camera_ready: true,
        colour_state: colour_state::LEARNT,
        colour_rgb: [228, 186, 46],
        frame_ms: 21.0,
        calibration: String::new(),
        ..Default::default()
    };
    let online = DriveSnapshot {
        nav_online: true,
        safety_online: true,
        camera_online: true,
        line_online: true,
        line,
        cruise_speed: 1.0,
        steering_state: steering_state::LEARNT,
        steering_trim: 0.021,
        steering_calibration: "Steering trim 1.2° left, learnt on 9 s of straight line.".into(),
        camera_calibration: "field of view 68.2°, aimed 1.4° left, 0.41 m ahead of the rear axle; 0.21 m high, tilted 7.5° down (from the floor)".into(),
        ..Default::default()
    };
    let seen = |class: &str, distance: f32, in_path: bool| SeenObject { class: class.into(), distance, in_path };
    match name {
        "offline" => DriveSnapshot::default(),
        "driving" => DriveSnapshot {
            mode: nav::FOLLOWING,
            line_seen: true,
            line_offset: 0.05,
            distance: 42.0,
            speed: 0.9,
            safety_state: safety::CLEAR,
            source: "nav".into(),
            seen: vec![seen("traffic cone", 4.2, false), seen("person", f32::NAN, false)],
            ..online
        },
        "person" => DriveSnapshot {
            mode: nav::WAITING,
            line_seen: true,
            safety_state: safety::STOP_PERSON,
            safety_reason: "person 2.1 m ahead in the path".into(),
            source: "nav".into(),
            message: "waiting: person in the path".into(),
            seen: vec![seen("person", 2.1, true)],
            ..online
        },
        "noline" => {
            let mut d = DriveSnapshot { mode: nav::IDLE, ..online };
            d.line = LineView { camera_ready: true, colour_rgb: [200, 170, 60], ..Default::default() };
            d
        }
        "hostile" => {
            let x = "<script>alert(1)</script><img src=x onerror=alert(2)>\"'&{{status}}";
            let mut d = DriveSnapshot {
                message: x.into(),
                safety_reason: x.into(),
                source: x.into(),
                camera_calibration: x.into(),
                steering_calibration: x.into(),
                seen: vec![seen(x, 1.0, true)],
                ..online
            };
            d.line.calibration = x.into();
            d
        }
        _ => online,
    }
}

/// A sound device that goes nowhere: takes samples in real time and reports when the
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
    let music_dir = env("MUSIC_DIR").map(PathBuf::from).unwrap_or_else(|| tmp.join("music"));
    for m in Mood::ALL {
        std::fs::create_dir_all(music_dir.join(m.folder())).expect("music dir");
    }

    // Kept alive until the process ends, like the node does.
    let mut output = None;
    let (mixer, _stalled) = match env("SOUND").as_deref() {
        Some("default") => match rodio::DeviceSinkBuilder::open_default_sink() {
            Ok(o) => {
                let m = o.mixer().clone();
                output = Some(o);
                (Some(m), None)
            }
            Err(e) => {
                say(&format!("no sound device: {e}"));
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
    let audio = Arc::new(Audio::new(mixer, music_dir, Voice::default(), 0.6, true, true));
    let scene_name = env("SCENE").unwrap_or_else(|| "parked".into());
    let line = StubLine { in_view: scene_name != "noline", pressed: None, recal: None, camera_pressed: None, camera_recal: None };
    let drive = Arc::new(StubDrive { state: Mutex::new(scene(&scene_name)), line: Mutex::new(line) });

    // What the node's 5 Hz timer does for the music.
    {
        let (audio, drive) = (audio.clone(), drive.clone());
        std::thread::spawn(move || {
            let mut moods = robocar_autonomy::audio_policy::MoodTracker::default();
            loop {
                let d = drive.snapshot();
                let state = robocar_autonomy::audio_policy::DriveState { nav_mode: d.mode, safety_state: d.safety_state, manual: d.source == "teleop" };
                if let Some(m) = moods.update(Instant::now(), robocar_autonomy::audio_policy::mood(&state)) {
                    audio.set_mood(m);
                }
                audio.tick();
                std::thread::sleep(Duration::from_millis(200));
            }
        });
    }

    say(&format!("website on http://{listen}, scene '{scene_name}'"));
    let app = web::App { audio, drive, estop_taps: Default::default() };
    if let Err(e) = web::serve(app, &listen, 4) {
        eprintln!("website: {e}");
        std::process::exit(1);
    }
    drop(output);
}
