//! Starting the car once per process: folders, configuration, sound, the car itself and
//! its threads.

use super::assets;
use super::config;
use super::estop::TapMemory;
use super::lifecycle::{ActivityEvent, ActivityState, CarStop, Lifecycle, PausedDrive, Reaction};
use super::workers;
use crate::jni::{self as aj, dirs::AppDirs};
use crate::media::camera::CameraConfig;
use crate::media::light::LightSensor;
use crate::media::sensors::Sensors;
use android_activity::AndroidApp;
use image::RgbImage;
use robocar_audio::camera::{CameraFeed, LatestFrame};
use robocar_audio::settings::Settings;
use robocar_audio::web::EstopTaps;
use robocar_audio::{Audio, AudioHandle, Speaker, Synthesizer, Voice};
use robocar_autonomy::audio_policy::Mood;
use robocar_core::car::{Car, Dirs};
use robocar_core::drive::Drive;
use robocar_core::msgs::Detections;
use robocar_sim::{Hooks, Simulator, WithSimulator};
use robocar_vision::DetectorConfig;
use std::ffi::CStr;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, MutexGuard, Once, OnceLock};
use std::time::Instant;

/// The model in the APK's assets, and the config file's name.
pub const MODEL_ASSET: &CStr = c"LibreYOLO9t.tflite";
pub const CONFIG_ASSET: &CStr = c"robocar.toml";

/// Short status texts for the screen, written by the threads.
#[derive(Default)]
pub struct Status {
    pub model: String,
    pub calibration: String,
    pub camera: String,
    pub sensors: String,
    pub vesc: String,
    pub gps: String,
    pub web: String,
    /// Permissions still missing ("camera", "location").
    pub missing: Vec<&'static str>,
    pub urls: Vec<String>,
    /// Problems with robocar.toml (the parts concerned run on their defaults).
    pub config_errors: Vec<String>,
}

/// What the screen shows of the camera.
#[derive(Default)]
pub struct View {
    pub frame: Option<Arc<RgbImage>>,
    pub detections: Option<Detections>,
}

/// Everything the threads share once the car has started.
pub struct Shared {
    pub car: Arc<Car>,
    pub sensors: Sensors,
    /// The ambient light sensor, for `Camera::lighting` (night driving).
    pub light: LightSensor,
    pub status: Mutex<Status>,
    pub view: Mutex<View>,
    /// The camera's newest frame and what the detector saw in it, for the website's camera
    /// view (which scales and encodes it on its own threads, only while watched).
    pub frames: Arc<LatestFrame>,
    pub camera_cfg: CameraConfig,
    pub listen: String,
    /// The simulated car, VESC and sensors (`[simulator]`), for trying the app without the
    /// car: on only when turned on, and only while no real VESC is connected.
    pub sim: Arc<Simulator>,
    /// `[detector]` settings applied on the website's Settings page, for the detector
    /// thread to take before its next frame.
    pub new_detector_cfg: Arc<Mutex<Option<DetectorConfig>>>,
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|p| p.into_inner())
}

impl Shared {
    pub fn status(&self) -> MutexGuard<'_, Status> {
        lock(&self.status)
    }

    pub fn view(&self) -> MutexGuard<'_, View> {
        lock(&self.view)
    }
}

/// What lives for the whole process, from the first `android_main` on. Starting the car
/// (configuration, sound, text-to-speech, the car's threads) takes a moment and runs on a
/// thread of its own, so that `android_main` answers Android's lifecycle calls at once
/// (a blocked one for 5 s is "Application Not Responding"); until it is done the screen
/// says "starting" and the controller's input is dropped.
pub struct Process {
    /// The car as far as it has started, and the emergency stop across pauses.
    life: Lifecycle<Arc<Shared>>,
    /// What the start is busy with, for the screen.
    pub starting: Mutex<String>,
    /// The last tap on an emergency stop button, the screen's or the website's.
    pub taps: Arc<EstopTaps>,
}

impl CarStop for Arc<Shared> {
    fn set_estop(&self, on: bool) {
        self.car.set_estop(on);
    }

    fn estop(&self) -> bool {
        Drive::snapshot(&*self.car).estop
    }
}

impl TapMemory for EstopTaps {
    fn engage_with(&self, now: Instant, engage: &mut dyn FnMut()) {
        EstopTaps::engage_with(self, now, engage)
    }

    fn release_with(&self, now: Instant, release: &mut dyn FnMut()) -> bool {
        EstopTaps::release_with(self, now, release).is_some()
    }
}

static PROCESS: OnceLock<Process> = OnceLock::new();
static STARTED: Once = Once::new();

/// The process's state; the first call starts the car in the background.
pub fn process(app: &AndroidApp) -> &'static Process {
    let p = PROCESS.get_or_init(|| Process { life: Lifecycle::default(), starting: Mutex::new("starting".into()), taps: Arc::new(EstopTaps::default()) });
    STARTED.call_once(|| {
        let app = app.clone();
        let spawned = std::thread::Builder::new().name("startup".into()).spawn(move || {
            let shared = start(&app, p);
            p.started(shared);
        });
        if let Err(e) = spawned {
            log::error!("cannot start the car's startup thread: {e}");
            *lock(&p.starting) = format!("cannot start: {e}");
        }
    });
    p
}

impl Process {
    /// The car and its threads, once started.
    pub fn shared(&self) -> Option<Arc<Shared>> {
        self.life.shared()
    }

    fn started(&self, shared: Arc<Shared>) {
        self.life.started(shared);
        log::info!("the car has started");
    }

    /// Engage the emergency stop now, or as soon as the car exists.
    pub fn engage_estop(&self) {
        self.life.engage_estop();
    }

    /// Whether the stop is engaged (or latched, before the car exists).
    pub fn estop(&self) -> bool {
        self.life.estop()
    }

    pub fn paused(&self) -> bool {
        self.life.paused()
    }

    /// One lifecycle event of an activity: going to the background engages the stop (see
    /// [`ActivityState::on_event`]).
    pub fn on_event(&self, activity: &mut ActivityState, event: ActivityEvent) -> Reaction {
        activity.on_event(event, &self.life)
    }

    /// Whether the GNSS receiver's updates are wanted (an activity exists).
    pub fn location_wanted(&self) -> bool {
        self.life.location_wanted()
    }

    /// Whether the controller's state goes to the car now.
    pub fn controller_live(&self, activity: &ActivityState) -> bool {
        activity.controller_live(&self.life)
    }

    /// Whether the stop (engaged now: `estop`) was engaged by going to the background.
    pub fn stopped_by_pause(&self, estop: bool) -> bool {
        self.life.stopped_by_pause(estop)
    }
}

/// A synthesizer for when TextToSpeech could not be created: every message fails (and is
/// logged by robocar_audio), music still plays.
struct NoVoice(String);

impl Synthesizer for NoVoice {
    fn synthesize(&self, _: &str, _: &Path, _: &Voice) -> Result<(), Box<dyn std::error::Error>> {
        Err(self.0.clone().into())
    }

    /// The website says so instead of "Command accepted" for a message never heard.
    fn unavailable(&self) -> Option<String> {
        Some(self.0.clone())
    }
}

/// Copy an asset to `dest` unless the same bytes are there already (see
/// [`assets::install`]).
pub fn copy_asset(app: &AndroidApp, name: &CStr, dest: &Path) -> Result<bool, String> {
    let assets = app.asset_manager();
    let open = || assets.open(name).map(|a| {
        let len = a.length() as u64;
        (a, len)
    });
    assets::install(open, &name.to_string_lossy(), dest)
}

fn read_asset(app: &AndroidApp, name: &CStr) -> Option<String> {
    let mut asset = app.asset_manager().open(name)?;
    let mut text = String::new();
    asset.read_to_string(&mut text).ok()?;
    Some(text)
}

/// robocar.toml: the user's copy in the shared folder (put there from the APK at the
/// first start, so it can be edited on the website's Settings page or over USB), else the APK's.
fn load_config_text(app: &AndroidApp, dirs: &AppDirs, errors: &mut Vec<String>) -> String {
    let path = dirs.user().join("robocar.toml");
    match copy_default_config(app, &path) {
        Ok(true) => log::info!("{}: default configuration written", path.display()),
        Ok(false) => {}
        Err(e) => errors.push(e),
    }
    let user = std::fs::read_to_string(&path);
    if user.is_ok() {
        log::info!("configuration: {}", path.display());
    }
    let asset = if user.is_err() { read_asset(app, CONFIG_ASSET) } else { None };
    config::choose_text(user, &path, asset, errors)
}

/// Only when the file is missing: the user's edits stay.
fn copy_default_config(app: &AndroidApp, path: &Path) -> Result<bool, String> {
    if path.exists() {
        return Ok(false);
    }
    copy_asset(app, CONFIG_ASSET, path)
}

fn start(app: &AndroidApp, process: &'static Process) -> Arc<Shared> {
    let step = |what: &str| {
        log::info!("starting: {what}");
        *lock(&process.starting) = format!("starting: {what}");
    };
    step("folders and robocar.toml");
    let dirs = aj::dirs::app_dirs(app.internal_data_path());
    log::info!("folders: {dirs:?}");
    let user = dirs.user().clone();
    let routes = user.join("routes");
    let music = user.join("music");
    for d in std::iter::once(routes.clone()).chain(Mood::ALL.iter().map(|m| music.join(m.folder()))) {
        if let Err(e) = std::fs::create_dir_all(&d) {
            log::warn!("{}: {e}", d.display());
        }
    }
    let temp = dirs.cache.join("tmp");
    let _ = std::fs::create_dir_all(&temp);

    // Configuration: each part parses its own tables; a part with an error runs on its
    // defaults and the error is shown on the screen.
    let mut errors = Vec::new();
    // (`robocar_config::load`: the same loaders the website's Settings page checks with.)
    let text = load_config_text(app, &dirs, &mut errors);
    let loaded = robocar_config::load(&text);
    errors.extend(loaded.errors.iter().cloned());
    let robocar_config::Loaded { core: core_cfg, audio: audio_cfg, detector: detector_cfg, camera: camera_cfg, sim: sim_cfg, .. } = loaded;
    for e in &errors {
        log::error!("{e}");
    }

    // Sound: the speaker (kept for the life of the process) and the voice.
    step("sound output");
    static SPEAKER: OnceLock<Option<Speaker>> = OnceLock::new();
    let speaker = SPEAKER.get_or_init(|| match Speaker::open() {
        Ok(s) => Some(s),
        Err(e) => {
            log::error!("no sound output ({e}): the website and driving work, sound does not");
            None
        }
    });
    step("text-to-speech");
    let synth: Box<dyn Synthesizer> = match aj::tts::AndroidTts::new() {
        Ok(t) => Box::new(t),
        Err(e) => {
            log::error!("text-to-speech: {e}");
            Box::new(NoVoice(format!("no text-to-speech: {e}")))
        }
    };
    let audio = Arc::new(Audio::new(
        speaker.as_ref().map(Speaker::mixer),
        music,
        audio_cfg.voice(),
        audio_cfg.volume,
        audio_cfg.auto_music,
        audio_cfg.announcements,
        synth,
        temp,
    ));

    step("the car");
    // What the car learns (the compass's calibration) goes to the app's private files: it
    // survives updates, and nobody deletes it by tidying the shared folder.
    let car_dirs = Dirs { routes: routes.clone(), data: dirs.files.clone() };
    let vesc_cfg = core_cfg.vesc.clone();
    let car = Car::start(core_cfg, car_dirs, Arc::new(AudioHandle(audio.clone())));
    car.set_announce_detections(audio_cfg.announce_detections);
    // The headlight's switch starts as `[camera] torch` at every start (a switch turned
    // while running is not kept); the camera reads it from the car.
    car.configure_headlight(camera_cfg.headlight(), false);
    // The simulator engages the emergency stop as a tap on its button does (the release
    // waits 3 s), and takes the earth's field at its start from Android.
    let hooks = Hooks {
        engage_estop: Box::new(move || process.taps.engage_with(Instant::now(), || process.engage_estop())),
        field_at: Box::new(|lat, lon| {
            let unix_ms = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_millis() as i64);
            aj::gnss::geomagnetic_field(lat, lon, unix_ms).ok().flatten()
        }),
    };
    let sim = Simulator::new(car.clone(), sim_cfg, vesc_cfg, routes.clone(), hooks);
    sim.spawn();

    // The website's Settings page: the file in the shared folder, put in force here (the
    // car rebuilt, the sound and the detector told) without restarting the app.
    let new_detector_cfg: Arc<Mutex<Option<DetectorConfig>>> = Arc::default();
    let to_detector = new_detector_cfg.clone();
    let live = robocar_config::Live {
        car: car.clone(),
        audio: audio.clone(),
        detector: Some(Box::new(move |cfg| *lock(&to_detector) = Some(cfg))),
        restart_how: "Android cannot restart the app cleanly from here: Settings → Apps → Robocar → Force stop, then open the app again.".into(),
    };
    let settings = Arc::new(Settings::new(user.join("robocar.toml"), robocar_config::SHIPPED.to_string(), text, Box::new(live)));

    let shared = Arc::new(Shared {
        car,
        sensors: Sensors::start(),
        light: LightSensor::start(),
        status: Mutex::new(Status { config_errors: errors, ..Status::default() }),
        view: Mutex::new(View::default()),
        frames: Arc::default(),
        camera_cfg,
        listen: audio_cfg.listen.clone(),
        sim,
        new_detector_cfg,
    });

    let model = dirs.files.join("models").join(MODEL_ASSET.to_string_lossy().as_ref());
    workers::spawn_all(&shared, app.clone(), detector_cfg, model, move || process.location_wanted());
    let paused = Arc::new(PausedDrive { car: shared.car.clone(), paused: move || process.paused() });
    let drive = Arc::new(WithSimulator { drive: paused, sim: shared.sim.clone() });
    // The website's camera view ends its streams while the app is in the background.
    let camera = Arc::new(CameraFeed::new(audio_cfg.feed(), shared.frames.clone()).with_paused(move || process.paused()));
    workers::spawn_web(&shared, drive, audio, routes, process.taps.clone(), camera, settings);
    shared
}

/// Copy the model out of the APK (the detector reads a file) unless it is there already.
pub fn prepare_model(app: &AndroidApp, dest: &Path) -> Result<PathBuf, String> {
    match copy_asset(app, MODEL_ASSET, dest)? {
        true => log::info!("model copied to {}", dest.display()),
        false => log::info!("model: {}", dest.display()),
    }
    Ok(dest.to_path_buf())
}
