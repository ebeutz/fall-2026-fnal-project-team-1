//! Starting the car once per process: folders, configuration, sound, the car itself and
//! its threads.

use super::config;
use super::workers;
use crate::jni::{self as aj, dirs::AppDirs};
use crate::media::camera::CameraConfig;
use crate::media::sensors::Sensors;
use android_activity::AndroidApp;
use image::RgbImage;
use robocar_audio::{Audio, AudioConfig, AudioHandle, Speaker, Synthesizer, Voice};
use robocar_autonomy::audio_policy::Mood;
use robocar_core::car::{Car, Dirs};
use robocar_core::config::Config;
use robocar_core::drive::{Drive, DriveSnapshot};
use robocar_core::msgs::Detections;
use robocar_vision::DetectorConfig;
use std::ffi::CStr;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, OnceLock};

/// The model in the APK's assets, and the config file's name.
pub const MODEL_ASSET: &CStr = c"yolo26n_384x640.tflite";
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

/// Everything the threads share.
pub struct Shared {
    pub car: Arc<Car>,
    pub sensors: Sensors,
    /// The activity is paused or stopped (no screen, no controller, maybe no camera).
    pub paused: AtomicBool,
    /// The emergency stop was engaged by going to the background (cleared once released).
    pub stopped_by_pause: AtomicBool,
    pub status: Mutex<Status>,
    pub view: Mutex<View>,
    pub camera_cfg: CameraConfig,
    pub listen: String,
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

    pub fn paused(&self) -> bool {
        self.paused.load(Ordering::Relaxed)
    }

    /// The activity went to the background or came back. Going there engages the
    /// emergency stop: the phone's camera (and with it the people check) and the
    /// controller's input go away with the screen. Coming back leaves it engaged until
    /// someone releases it (screen or website).
    pub fn set_paused(&self, paused: bool) {
        let was = self.paused.swap(paused, Ordering::Relaxed);
        if paused && !was {
            log::warn!("app in the background: emergency stop engaged");
            self.car.set_estop(true);
            self.stopped_by_pause.store(true, Ordering::Relaxed);
        } else if !paused && was {
            log::info!("app in the foreground again (emergency stop stays engaged until released)");
        }
    }
}

static SHARED: OnceLock<Arc<Shared>> = OnceLock::new();

/// The process's car and threads, started at the first call.
pub fn shared(app: &AndroidApp) -> Arc<Shared> {
    SHARED.get_or_init(|| start(app)).clone()
}

/// The website's view of the car: as the car's own, except that while the app is in the
/// background it says so and refuses to release the emergency stop.
struct AppDrive(Arc<Shared>);

impl Drive for AppDrive {
    fn snapshot(&self) -> DriveSnapshot {
        let mut s = Drive::snapshot(&*self.0.car);
        if self.0.paused() {
            let note = "The car's app is not on the phone's screen: emergency stop engaged. Open the app on the phone to drive again.";
            s.message = if s.message.is_empty() { note.to_string() } else { format!("{note} {}", s.message) };
        }
        s
    }

    fn command(&self, cmd: &str) -> Result<(), String> {
        Drive::command(&*self.0.car, cmd)
    }

    fn set_estop(&self, on: bool) -> Result<(), String> {
        if !on && self.0.paused() {
            return Err("the car's app is not on the phone's screen (no camera, no controller): open it first".into());
        }
        Drive::set_estop(&*self.0.car, on)
    }

    fn recalibrate_camera(&self) -> Result<(), String> {
        Drive::recalibrate_camera(&*self.0.car)
    }
}

/// A synthesizer for when TextToSpeech could not be created: every message fails (and is
/// logged by robocar_audio), music still plays.
struct NoVoice(String);

impl Synthesizer for NoVoice {
    fn synthesize(&self, _: &str, _: &Path, _: &Voice) -> Result<(), Box<dyn std::error::Error>> {
        Err(self.0.clone().into())
    }
}

/// Copy an asset to `dest` unless a file of the same size is there already (written to a
/// temporary name first, so a half-copied file never looks complete).
pub fn copy_asset(app: &AndroidApp, name: &CStr, dest: &Path) -> Result<bool, String> {
    let assets = app.asset_manager();
    let mut asset = assets.open(name).ok_or_else(|| format!("{} is not in the APK", name.to_string_lossy()))?;
    let len = asset.length() as u64;
    if std::fs::metadata(dest).is_ok_and(|m| m.len() == len) {
        return Ok(false);
    }
    if let Some(dir) = dest.parent() {
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    let tmp = dest.with_extension("part");
    let mut out = std::fs::File::create(&tmp).map_err(|e| format!("{}: {e}", tmp.display()))?;
    let copied = std::io::copy(&mut asset, &mut out).map_err(|e| format!("copying {}: {e}", name.to_string_lossy()))?;
    drop(out);
    if copied != len {
        let _ = std::fs::remove_file(&tmp);
        return Err(format!("{}: copied {copied} of {len} bytes", name.to_string_lossy()));
    }
    std::fs::rename(&tmp, dest).map_err(|e| format!("{}: {e}", dest.display()))?;
    Ok(true)
}

fn read_asset(app: &AndroidApp, name: &CStr) -> Option<String> {
    let mut asset = app.asset_manager().open(name)?;
    let mut text = String::new();
    asset.read_to_string(&mut text).ok()?;
    Some(text)
}

/// robocar.toml: the user's copy in the shared folder (put there from the APK at the
/// first start, so it can be edited over USB), else the APK's.
fn load_config_text(app: &AndroidApp, dirs: &AppDirs, errors: &mut Vec<String>) -> String {
    let path = dirs.user().join("robocar.toml");
    match copy_default_config(app, &path) {
        Ok(true) => log::info!("{}: default configuration written", path.display()),
        Ok(false) => {}
        Err(e) => errors.push(e),
    }
    match std::fs::read_to_string(&path) {
        Ok(t) => {
            log::info!("configuration: {}", path.display());
            t
        }
        Err(e) => {
            log::warn!("{}: {e}; using the APK's robocar.toml", path.display());
            read_asset(app, CONFIG_ASSET).unwrap_or_default()
        }
    }
}

/// Only when the file is missing: the user's edits stay.
fn copy_default_config(app: &AndroidApp, path: &Path) -> Result<bool, String> {
    if path.exists() {
        return Ok(false);
    }
    copy_asset(app, CONFIG_ASSET, path)
}

fn start(app: &AndroidApp) -> Arc<Shared> {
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
    let text = load_config_text(app, &dirs, &mut errors);
    let split = config::split(&text);
    errors.extend(split.errors.iter().cloned());
    let core_cfg = Config::from_toml(&text).unwrap_or_else(|e| {
        errors.push(e);
        Config::default()
    });
    let audio_cfg = AudioConfig::from_toml(&text).unwrap_or_else(|e| {
        errors.push(e);
        AudioConfig::default()
    });
    let detector_cfg: DetectorConfig = toml::Value::Table(split.detector.clone()).try_into().unwrap_or_else(|e| {
        errors.push(format!("robocar.toml [detector]: {e}"));
        DetectorConfig::default()
    });
    let camera_cfg: CameraConfig = toml::Value::Table(split.camera.clone()).try_into().unwrap_or_else(|e| {
        errors.push(format!("robocar.toml [camera]: {e}"));
        CameraConfig::default()
    });
    for e in &errors {
        log::error!("{e}");
    }

    // Sound: the speaker (kept for the life of the process) and the voice.
    static SPEAKER: OnceLock<Option<Speaker>> = OnceLock::new();
    let speaker = SPEAKER.get_or_init(|| match Speaker::open() {
        Ok(s) => Some(s),
        Err(e) => {
            log::error!("no sound output ({e}): the website and driving work, sound does not");
            None
        }
    });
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

    let car = Car::start(core_cfg, Dirs { routes: routes.clone() }, Arc::new(AudioHandle(audio.clone())));
    car.set_announce_detections(audio_cfg.announce_detections);

    let shared = Arc::new(Shared {
        car,
        sensors: Sensors::start(),
        // The first activity is being created and comes to the front; Pause sets it.
        paused: AtomicBool::new(false),
        stopped_by_pause: AtomicBool::new(false),
        status: Mutex::new(Status { config_errors: errors, ..Status::default() }),
        view: Mutex::new(View::default()),
        camera_cfg,
        listen: audio_cfg.listen.clone(),
    });

    let model = dirs.files.join("models").join(MODEL_ASSET.to_string_lossy().as_ref());
    workers::spawn_all(&shared, app.clone(), detector_cfg, model);
    workers::spawn_web(&shared, Arc::new(AppDrive(shared.clone())), audio, routes);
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
