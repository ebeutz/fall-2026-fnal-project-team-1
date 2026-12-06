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
//! simulator adds its virtual obstacles, as it does to the real camera's), no controller,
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

use robocar_audio::audio::{Audio, AudioHandle, Synthesizer, Voice};
use robocar_audio::web::{self, EstopTaps};
use robocar_autonomy::audio_policy::Mood;
use robocar_core::car::{Car, Dirs};
use robocar_core::config::Config;
use robocar_core::drive::{Drive, DriveSnapshot};
use robocar_core::msgs::Detections;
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

    // The camera: an empty frame ten times a second, with the virtual obstacles added.
    {
        let (car, sim) = (car.clone(), sim.clone());
        std::thread::spawn(move || loop {
            let frame = Detections { stamp: Instant::now(), width: 640, height: 480, inference_ms: 40.0, objects: Vec::new() };
            if let Some(d) = sim.for_car(&frame) {
                car.on_detections(&d);
            }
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

    let drive = Arc::new(WithSimulator { drive: Arc::new(Paused { car, background }), sim });
    say(&format!("website on http://{listen}, data in {}", data.display()));
    let app = web::App { audio, drive, routes_dir: routes, estop_taps: taps, results: Default::default() };
    if let Err(e) = web::serve(app, &listen, 4) {
        eprintln!("website: {e}");
        std::process::exit(1);
    }
}
