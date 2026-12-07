//! The phone website against the real car (`robocar_core::car::Car`) driving the app's
//! simulator (`robocar_sim::Simulator`), wired as `robocar_android`'s `app::start` wires
//! them, without the phone: for driving the website from a browser (by hand, or with a
//! browser automation script) and watching the simulated car react.
//!
//! ```text
//! cargo run -p robocar_audio --example web_sim
//! ```
//!
//! What differs from the phone: no camera (an empty frame ten times a second, to which the
//! simulator adds its virtual obstacles, as it does to the real camera's; the website's
//! camera view shows a test pattern instead, with a person walking across, a cone and a
//! car boxed as the detector would box them, though the car is told of none), no controller,
//! no phone sensors (the simulator's replace them anyway), speech written by a stand-in
//! that prints what it is asked to say, and a sound output that plays to nowhere.
//!
//! Every line the car says and every change of the emergency stop is printed. Lines typed
//! on standard input:
//! - `background` / `foreground`: the app leaves the screen or comes back (as on the
//!   phone, a release is refused while in the background);
//! - `estop`: a tap on the screen's emergency stop button (shares the 3 s rule);
//! - `quit`.
//!
//! Environment: `LISTEN` (default `127.0.0.1:8000`), `DATA_DIR` (default: a folder under
//! the system temp directory; routes in `routes/`, music in `music/`).

use image::{Rgb, RgbImage};
use robocar_audio::audio::{Audio, AudioHandle, Synthesizer, Voice};
use robocar_audio::camera::{self, CameraFeed, FeedConfig, LatestFrame};
use robocar_audio::web::{self, EstopTaps};
use robocar_autonomy::audio_policy::Mood;
use robocar_core::car::{Car, Dirs};
use robocar_core::config::Config;
use robocar_core::drive::{Drive, DriveSnapshot, RemoteInput, RemoteView};
use robocar_core::msgs::{Detection, Detections};
use robocar_sim::{Hooks, SimConfig, Simulator, WithSimulator};
use std::error::Error;
use std::io::BufRead;
use std::num::NonZero;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, OnceLock};
use std::time::{Duration, Instant};

fn since_start() -> f64 {
    static START: OnceLock<Instant> = OnceLock::new();
    START.get_or_init(Instant::now).elapsed().as_secs_f64()
}

fn say(line: &str) {
    println!("{:.3} {line}", since_start());
}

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

/// A silent mono 8 kHz WAV of the given length.
fn wav_bytes(seconds: f64) -> Vec<u8> {
    let rate = 8000u32;
    let bytes = (seconds * rate as f64) as u32 * 2;
    let mut b = Vec::new();
    b.extend(b"RIFF");
    b.extend((36 + bytes).to_le_bytes());
    b.extend(b"WAVEfmt ");
    b.extend(16u32.to_le_bytes());
    b.extend(1u16.to_le_bytes());
    b.extend(1u16.to_le_bytes());
    b.extend(rate.to_le_bytes());
    b.extend((rate * 2).to_le_bytes());
    b.extend(2u16.to_le_bytes());
    b.extend(16u16.to_le_bytes());
    b.extend(b"data");
    b.extend(bytes.to_le_bytes());
    b.resize(b.len() + bytes as usize, 0);
    b
}

/// Prints what it is asked to say and writes half a second of silence for it.
struct PrintSynth;

impl Synthesizer for PrintSynth {
    fn synthesize(&self, text: &str, wav: &Path, _: &Voice) -> Result<(), Box<dyn Error>> {
        say(&format!("SAY {text:?}"));
        std::fs::write(wav, wav_bytes(0.5))?;
        Ok(())
    }
}

/// A sound output that takes samples in real time and plays them to nowhere.
fn virtual_device() -> rodio::mixer::Mixer {
    let rate = 8000u32;
    let (mixer, mut out) = rodio::mixer::mixer(NonZero::new(1).unwrap(), NonZero::new(rate).unwrap());
    std::thread::spawn(move || {
        let start = Instant::now();
        let mut taken = 0u64;
        loop {
            let due = (start.elapsed().as_secs_f64() * rate as f64) as u64;
            while taken < due {
                let _ = out.next();
                taken += 1;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
    });
    mixer
}

/// The app's `PausedDrive`: while the app is off the screen, a release is refused.
struct Paused {
    car: Arc<Car>,
    background: Arc<AtomicBool>,
}

impl Drive for Paused {
    fn snapshot(&self) -> DriveSnapshot {
        let mut s = self.car.snapshot();
        if self.background.load(Ordering::SeqCst) {
            let note = "The car's app is not on the phone's screen: emergency stop engaged. Open the app on the phone to drive again.";
            s.message = if s.message.is_empty() { note.to_string() } else { format!("{note} {}", s.message) };
        }
        s
    }
    fn command(&self, cmd: &str) -> Result<(), String> {
        say(&format!("command {cmd:?}"));
        Drive::command(&*self.car, cmd)
    }
    fn set_estop(&self, on: bool) -> Result<(), String> {
        if !on && self.background.load(Ordering::SeqCst) {
            return Err("the car's app is not on the phone's screen (no camera, no controller): open it first".into());
        }
        say(&format!("estop {on}"));
        Drive::set_estop(&*self.car, on)
    }
    fn recalibrate_camera(&self) -> Result<(), String> {
        say("recalibrate camera");
        Drive::recalibrate_camera(&*self.car)
    }
    fn remote_drive(&self, id: &str, client: &str, input: Option<RemoteInput>) -> Result<RemoteView, String> {
        if input.is_some() && self.background.load(Ordering::SeqCst) {
            return Err("the car's app is not on the phone's screen: open it first".into());
        }
        Drive::remote_drive(&*self.car, id, client, input)
    }
    fn remote_view(&self, id: &str) -> RemoteView {
        Drive::remote_view(&*self.car, id)
    }
}

/// A 640x480 test picture at `t` seconds: sky and ground, a clock, a person walking to and
/// fro, a traffic cone and a parked car, and the boxes the detector would give them.
fn test_pattern(t: f64) -> (RgbImage, Vec<Detection>) {
    let (w, h) = (640u32, 480u32);
    let mut img = RgbImage::from_fn(w, h, |_, y| if y < 220 { Rgb([96, 140, 200 - (y / 4) as u8]) } else { Rgb([70 + (y / 8) as u8, 74, 70]) });
    let mut put = |x1: f32, y1: f32, x2: f32, y2: f32, c: [u8; 3]| {
        for y in (y1.max(0.0) as u32)..(y2.min(h as f32) as u32) {
            for x in (x1.max(0.0) as u32)..(x2.min(w as f32) as u32) {
                img.put_pixel(x, y, Rgb(c));
            }
        }
    };
    let walk = 120.0 + 200.0 * (1.0 - (t * 0.25 % 2.0 - 1.0).abs()) as f32;
    put(walk + 20.0, 180.0, walk + 60.0, 220.0, [240, 200, 170]);
    put(walk + 5.0, 220.0, walk + 75.0, 320.0, [200, 40, 40]);
    put(walk + 10.0, 320.0, walk + 70.0, 400.0, [40, 40, 90]);
    put(520.0, 330.0, 560.0, 420.0, [255, 120, 0]);
    put(30.0, 250.0, 210.0, 340.0, [60, 70, 80]);
    camera::draw_text(&mut img, 8, 8, &format!("TEST PATTERN  t = {t:.1} s"), Rgb([255, 255, 255]), 2);
    let d = |class: &str, x1: f32, y1: f32, x2: f32, y2: f32, distance: f32, in_path: bool| Detection {
        class_name: class.into(),
        score: 0.8,
        x1,
        y1,
        x2,
        y2,
        distance,
        bearing: 0.0,
        x: f32::NAN,
        y: f32::NAN,
        in_path,
    };
    let objects = vec![
        d("person", walk, 175.0, walk + 80.0, 402.0, 4.0, (200.0..360.0).contains(&walk)),
        d("traffic cone", 515.0, 325.0, 565.0, 422.0, 2.6, false),
        d("car", 25.0, 245.0, 215.0, 345.0, 7.5, false),
    ];
    (img, objects)
}

fn main() {
    since_start();
    let _ = log::set_logger(&PrintLog);
    log::set_max_level(log::LevelFilter::Info);
    let env = |k: &str| std::env::var(k).ok().filter(|v| !v.is_empty());
    let listen = env("LISTEN").unwrap_or_else(|| "127.0.0.1:8000".into());
    let data = env("DATA_DIR").map(PathBuf::from).unwrap_or_else(|| std::env::temp_dir().join("robocar-web-sim"));
    let (routes, music, learnt, cache) = (data.join("routes"), data.join("music"), data.join("data"), data.join("cache"));
    for d in [&routes, &learnt, &cache] {
        std::fs::create_dir_all(d).expect("folder");
    }
    for m in Mood::ALL {
        std::fs::create_dir_all(music.join(m.folder())).expect("music folder");
    }

    let audio = Arc::new(Audio::new(Some(virtual_device()), music, Voice::default(), 0.6, true, true, Box::new(PrintSynth), cache));
    let car = Car::start(Config::default(), Dirs { routes: routes.clone(), data: learnt }, Arc::new(AudioHandle(audio.clone())));
    let taps = Arc::new(EstopTaps::default());
    let hooks = {
        let (car, taps) = (car.clone(), taps.clone());
        Hooks {
            engage_estop: Box::new(move || {
                taps.engage_with(Instant::now(), || car.set_estop(true));
                say("estop true (simulator)");
            }),
            field_at: Box::new(|_, _| None),
        }
    };
    let sim_cfg = SimConfig { start_lat: Some(32.8801), start_lon: Some(-117.2340), start_heading: Some(90.0), ..SimConfig::default() };
    let sim = Simulator::new(car.clone(), sim_cfg, Config::default().vesc.clone(), routes.clone(), hooks);
    sim.spawn();
    // The app has looked for a VESC and found none.
    sim.set_real_vesc(false);

    // The camera: an empty frame ten times a second, with the virtual obstacles added; the
    // website's camera view gets a test pattern with boxes of its own.
    let frames = Arc::new(LatestFrame::default());
    {
        let (car, sim, frames) = (car.clone(), sim.clone(), frames.clone());
        std::thread::spawn(move || loop {
            let stamp = Instant::now();
            let frame = Detections { stamp, width: 640, height: 480, inference_ms: 40.0, objects: Vec::new() };
            if let Some(d) = sim.for_car(&frame) {
                car.on_detections(&d);
            }
            let (picture, objects) = test_pattern(since_start());
            frames.set(Arc::new(picture), stamp, Some(Detections { objects, ..frame }));
            std::thread::sleep(Duration::from_millis(100));
        });
    }

    let background = Arc::new(AtomicBool::new(false));
    {
        let (car, taps, background) = (car.clone(), taps.clone(), background.clone());
        std::thread::spawn(move || {
            for line in std::io::stdin().lock().lines().map_while(Result::ok) {
                match line.trim() {
                    "background" => {
                        // The app engages the stop when it leaves the screen.
                        background.store(true, Ordering::SeqCst);
                        taps.engage_with(Instant::now(), || car.set_estop(true));
                        say("app in the background: estop true");
                    }
                    "foreground" => {
                        background.store(false, Ordering::SeqCst);
                        say("app on the screen");
                    }
                    "estop" => {
                        taps.engage_with(Instant::now(), || car.set_estop(true));
                        say("estop true (screen)");
                    }
                    "quit" => std::process::exit(0),
                    other => say(&format!("unknown input {other:?}")),
                }
            }
        });
    }

    let in_background = background.clone();
    let drive = Arc::new(WithSimulator { drive: Arc::new(Paused { car, background }), sim });
    say(&format!("website on http://{listen}, data in {}", data.display()));
    say(&format!("drive page (hold to drive, no code needed) on http://{listen}/drive"));
    let camera = Arc::new(CameraFeed::new(FeedConfig::default(), frames).with_paused(move || in_background.load(Ordering::SeqCst)));
    let app = web::App { audio, drive, routes_dir: routes, estop_taps: taps, results: Default::default(), camera };
    if let Err(e) = web::serve(app, &listen, 4) {
        eprintln!("website: {e}");
        std::process::exit(1);
    }
}
