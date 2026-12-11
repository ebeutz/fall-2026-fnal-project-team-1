//! The car: [`Control`] behind a mutex, the 20 Hz control thread, the VESC link, the car's
//! voice and music, and what the website and the phone's screen show.
//!
//! The app feeds it: GPS fixes, the phone's motion sensors (accelerometer, gyroscope,
//! magnetometer, barometer), the light, the controller, the camera's detections, and a
//! byte link to the VESC ([`Car::run_vesc`], on a thread of the app's, reconnecting
//! when it returns). The website talks to it through [`Drive`].
//!
//! The website's commands go straight to the navigator and its emergency stop straight to
//! the governor; the announcements and the music follow the statuses in the same process.
//! Every status is always fresh while the control thread runs: `nav_online` and
//! `safety_online` mean that.

use crate::config::{Config, VescConfig};
use crate::control::Control;
use crate::drive::{Drive, DriveSnapshot, RemoteInput, RemoteView, SeenObject};
use crate::headlight::{Headlight, HeadlightSettings, HeadlightView, TorchMode};
use crate::msgs::{CameraGround, Cmd, Detections, Fix, Gamepad, Imu, Lighting, Magnetic, MagneticReference};
use crate::navigator::NavStatus;
use crate::platform::{AudioSink, Clock, VescTransport, WallClock};
use crate::safety::SafetyStatus;
use crate::vesc::{self, Reply};
use robocar_autonomy::audio_policy::{self, Announcer, DriveState, MoodTracker, Seen};
use robocar_autonomy::codes::{nav as nav_mode, safety as safety_state};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

/// Where the car keeps its files.
#[derive(Clone, Debug)]
pub struct Dirs {
    /// Route files, and recordings (GPX).
    pub routes: PathBuf,
    /// What the car learns and keeps across restarts (the compass's calibration, the
    /// steering's trim).
    pub data: PathBuf,
}

/// The compass calibration's file in `Dirs::data`: the hard-iron field, three numbers (µT).
const COMPASS_FILE: &str = "compass.txt";

fn load_compass(dir: &std::path::Path) -> Option<[f64; 3]> {
    let text = std::fs::read_to_string(dir.join(COMPASS_FILE)).ok()?;
    let v: Vec<f64> = text.split_whitespace().filter_map(|w| w.parse().ok()).collect();
    (v.len() == 3 && v.iter().all(|x| x.is_finite())).then(|| [v[0], v[1], v[2]])
}

/// The steering's learnt trim (rad) and gain in `Dirs::data`, two numbers.
const STEERING_FILE: &str = "steering.txt";

fn load_steering(dir: &std::path::Path) -> Option<(f64, f64)> {
    let text = std::fs::read_to_string(dir.join(STEERING_FILE)).ok()?;
    let v: Vec<f64> = text.split_whitespace().filter_map(|w| w.parse().ok()).collect();
    (v.len() == 2 && v.iter().all(|x| x.is_finite()) && v[1] > 0.0).then(|| (v[0], v[1]))
}

/// Write a learnt value to its file in `dir`, saying so in the log if it cannot.
fn save(dir: &std::path::Path, file: &str, text: String) {
    let _ = std::fs::create_dir_all(dir);
    if let Err(e) = std::fs::write(dir.join(file), text) {
        log::warn!("cannot save {file}: {e}");
    }
}

/// Whether `text` tells that the emergency stop is engaged ("Simulation on. Emergency stop
/// engaged; ..."): said by the car, the announcer's own "Emergency stop." for the same stop
/// would only repeat it.
fn tells_of_estop(text: &str) -> bool {
    let t = text.to_lowercase();
    t.contains("emergency stop") && !t.contains("emergency stop released")
}

/// The website's command that forgets the steering's trim and gain.
fn is_reset_steering(cmd: &str) -> bool {
    let c = cmd.trim().to_ascii_lowercase();
    c == "reset steering" || c == "reset steering trim"
}

/// Settings changed while running (`Car::reconfigure`).
mod reconfigure;
/// The optional lidar (`Car::on_lidar`).
mod lidar;

const CYCLE: Duration = Duration::from_millis(50);

/// What the website and the screen show, as last reported.
#[derive(Default)]
struct Reported {
    safety: Option<(SafetyStatus, Instant)>,
    nav: Option<(NavStatus, Instant)>,
    seen: Option<(Vec<SeenObject>, Instant)>,
    /// The camera's frame rate (smoothed) and whether its model saw the last frame.
    camera_fps: f64,
    model_ran: bool,
    calibration: String,
    fix: Option<(Fix, Instant)>,
    pad: Option<(Gamepad, Instant)>,
    vesc_volts: Option<(f64, Instant)>,
    firmware: Option<String>,
    /// The last thing the car said about itself (a stall, the light), and when.
    alert: Option<(String, Instant)>,
    /// The phone's sensors (position, compass, slope, light), for the screen.
    sensors: Vec<String>,
    compass: String,
    lighting: String,
    steering: String,
    /// Who drives from the website now (their address).
    web_driver: Option<String>,
    /// What the app says of the lidar's USB link while it sends no scans ("lidar: allow USB
    /// access in the dialog"); None: nothing plugged in.
    lidar_link: Option<String>,
}

/// The car's voice and music: what it says and which music fits.
#[derive(Default)]
struct Policy {
    announcer: Announcer,
    moods: MoodTracker,
}

pub struct Car {
    /// The real time in the app; a simulated one in tests (see [`Car::start_on`]).
    clock: Arc<dyn Clock>,
    epoch: Instant,
    control: Mutex<Control>,
    reported: Mutex<Reported>,
    policy: Mutex<Policy>,
    audio: Arc<dyn AudioSink>,
    /// The `[vesc]` settings `run_vesc` drives with (new ones from `Car::reconfigure`).
    vesc_cfg: Mutex<VescConfig>,
    /// Ends the running `vesc::run`: at shutdown, and for new `[vesc]` settings (it then
    /// starts again on the same link).
    vesc_end: AtomicBool,
    /// The newest command for the VESC not yet sent.
    vesc_cmd: Mutex<Option<Cmd>>,
    vesc_running: AtomicBool,
    shutdown: AtomicBool,
    recalibrate: AtomicBool,
    announce_detections: AtomicBool,
    /// The simulator drives (see [`Car::set_simulation`]); changed under the control lock.
    simulating: AtomicBool,
    data: PathBuf,
    /// The phone's flashlight as a headlight: the switch, and what the camera reports.
    headlight: Arc<Headlight>,
    /// The controller's Start was down at the last state (it steps the headlight on a press).
    start_was_down: AtomicBool,
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    // A panic elsewhere must not take the brakes with it: the data is still usable.
    m.lock().unwrap_or_else(|e| e.into_inner())
}

fn fresh(t: Instant, now: Instant, secs: f64) -> bool {
    now.saturating_duration_since(t).as_secs_f64() <= secs
}

impl Car {
    /// Set the car up and start its control thread.
    pub fn start(cfg: Config, dirs: Dirs, audio: Arc<dyn AudioSink>) -> Arc<Car> {
        Car::start_on(cfg, dirs, audio, Arc::new(WallClock))
    }

    /// As [`Car::start`], on `clock`: every time the car reads, every wait and its control
    /// thread are the clock's (the app's is [`WallClock`]; tests run the whole car on a
    /// simulated one).
    pub fn start_on(cfg: Config, dirs: Dirs, audio: Arc<dyn AudioSink>, clock: Arc<dyn Clock>) -> Arc<Car> {
        let epoch = clock.now();
        let mut control = Control::new(cfg.clone(), dirs.routes, epoch);
        if let Some(o) = load_compass(&dirs.data) {
            log::info!("compass: calibration loaded ({:.1}, {:.1}, {:.1} µT)", o[0], o[1], o[2]);
            control.compass.set_offset(o);
        }
        // A trim is the servo's, kept while learning it is on.
        if let Some((trim, gain)) = load_steering(&dirs.data).filter(|_| cfg.vesc.learn_trim) {
            log::info!("steering: trim {:+.1}°, gain {:.2} loaded", trim.to_degrees(), gain);
            control.steering.set_learned(trim, gain);
        }
        let car = Arc::new(Car {
            clock: clock.clone(),
            epoch,
            vesc_cfg: Mutex::new(cfg.vesc.checked()),
            vesc_end: AtomicBool::new(false),
            control: Mutex::new(control),
            reported: Mutex::new(Reported::default()),
            policy: Mutex::new(Policy::default()),
            audio,
            vesc_cmd: Mutex::new(None),
            vesc_running: AtomicBool::new(false),
            shutdown: AtomicBool::new(false),
            recalibrate: AtomicBool::new(false),
            announce_detections: AtomicBool::new(true),
            simulating: AtomicBool::new(false),
            data: dirs.data,
            headlight: Arc::default(),
            start_was_down: AtomicBool::new(false),
        });
        let c = car.clone();
        clock.spawn("robocar-control", Box::new(move || c.control_loop())).expect("cannot start the control thread");
        car
    }

    fn control_loop(&self) {
        let mut next = self.clock.now();
        let (mut last_status, mut last_nav, mut last_policy) = (None::<Instant>, None::<Instant>, None::<Instant>);
        let due = |last: &mut Option<Instant>, now: Instant, ms: u64| {
            let d = last.is_none_or(|t| now.duration_since(t) >= Duration::from_millis(ms));
            if d {
                *last = Some(now);
            }
            d
        };
        while !self.shutdown.load(Ordering::SeqCst) {
            let now = self.clock.now();
            let (cmd, safety, nav, alerts, learned, sensors, estop, web_driver) = {
                let mut c = lock(&self.control);
                let cmd = c.tick(now);
                let web_driver = c.remote.driver().map(str::to_string);
                let safety = due(&mut last_status, now, 100).then(|| c.safety_status().clone());
                let nav = due(&mut last_nav, now, 200).then(|| c.nav_status(now));
                let sensors = nav.is_some().then(|| (self.sensor_lines(&c, now), c.compass_line(), c.light_line(now), c.steering_line()));
                let t = c.secs(now);
                let mut learned = (c.compass.take_learned(), c.steering.take_learned(t));
                // What is learnt from a simulated car is not this car's: not kept.
                if self.simulating.load(Ordering::SeqCst) {
                    learned = (None, None);
                }
                (cmd, safety, nav, c.take_alerts(), learned, sensors, c.governor.estop(), web_driver)
            };
            if let Some(o) = learned.0 {
                log::info!("compass: calibrated ({:.1}, {:.1}, {:.1} µT)", o[0], o[1], o[2]);
                save(&self.data, COMPASS_FILE, format!("{} {} {}\n", o[0], o[1], o[2]));
            }
            if let Some((trim, gain)) = learned.1 {
                log::info!("steering: trim {:+.1}°, gain {:.2} learnt", trim.to_degrees(), gain);
                save(&self.data, STEERING_FILE, format!("{trim} {gain}\n"));
            }
            for a in &alerts {
                self.say(a, estop, now);
            }
            if let Some(cmd) = cmd {
                *lock(&self.vesc_cmd) = Some(cmd);
            }
            {
                let mut r = lock(&self.reported);
                r.web_driver = web_driver;
                if let Some(s) = safety {
                    r.safety = Some((s, now));
                }
                if let Some(n) = nav {
                    r.nav = Some((n, now));
                }
                if let Some(a) = alerts.last() {
                    r.alert = Some((a.clone(), now));
                }
                if let Some((lines, compass, light, steering)) = sensors {
                    r.sensors = lines;
                    r.compass = compass;
                    r.lighting = light;
                    r.steering = steering;
                }
            }
            if due(&mut last_policy, now, 200) {
                self.audio_policy(now);
            }
            next += CYCLE;
            let now = self.clock.now();
            if next < now {
                next = now;
            }
            self.clock.sleep(next - now);
        }
    }

    /// Say one of the car's own sentences. One that tells of the emergency stop, engaged
    /// (`estop`), stands for the announcer's "Emergency stop." for that stop: turning the
    /// simulator on said "Simulation on. Emergency stop engaged; ..." and then
    /// "Emergency stop.".
    fn say(&self, text: &str, estop: bool, now: Instant) {
        if estop && tells_of_estop(text) {
            lock(&self.policy).announcer.estop_told(now);
        }
        self.audio.announce(text);
    }

    /// Announcements for changes of state, and the music for the situation.
    fn audio_policy(&self, now: Instant) {
        let (state, nav_mode, safety, commanded, route, unwatched, fix) = {
            let r = lock(&self.reported);
            let nav = r.nav.as_ref().map(|(n, _)| n);
            let safety = r.safety.as_ref().map(|(s, _)| s);
            (
                DriveState { nav_mode: nav.map_or(0, |n| n.mode), safety_state: safety.map_or(0, |s| s.state), manual: safety.is_some_and(|s| matches!(s.source, "teleop" | "web")) },
                nav.map(|n| n.mode),
                safety.map(|s| s.state),
                safety.is_some_and(|s| s.requested_speed != 0.0),
                nav.map(|n| n.route.clone()).unwrap_or_default(),
                nav.is_some_and(|n| robocar_autonomy::watch::nobody_looking(&n.message)),
                nav.map(|n| n.fix),
            )
        };
        let (lines, mood) = {
            let mut p = lock(&self.policy);
            p.announcer.unwatched = unwatched;
            if let Some(fix) = fix {
                p.announcer.fix = fix;
            }
            let lines = p.announcer.on_status(now, nav_mode, safety, commanded, &route);
            (lines, p.moods.update(now, audio_policy::mood(&state)))
        };
        for line in lines {
            self.audio.announce(&line);
        }
        if let Some(m) = mood {
            self.audio.set_mood(m);
        }
        self.audio.tick();
    }

    /// A position from the phone's GNSS.
    pub fn on_fix(&self, fix: Fix) {
        let now = self.clock.now();
        lock(&self.control).on_fix(&fix, now);
        // Not one the navigator ignores either: the screen showed "GPS NaN, NaN".
        if robocar_autonomy::geo::LatLon::new(fix.lat, fix.lon).is_valid() {
            lock(&self.reported).fix = Some((fix, now));
        }
    }

    /// The phone's gyroscope about the vertical, rad/s counter-clockwise, measured at
    /// `stamp`.
    pub fn on_yaw_rate(&self, rad_per_s: f64, stamp: Instant) {
        lock(&self.control).on_yaw_rate(rad_per_s, stamp);
    }

    /// Samples of the accelerometer and gyroscope in the car's level frame, oldest first,
    /// as they come (about 100 Hz; a batch every 10-20 ms is fine).
    pub fn on_imu(&self, samples: &[Imu]) {
        let mut c = lock(&self.control);
        for s in samples {
            c.on_imu(s);
        }
    }

    /// Samples of the magnetometer in the car's level frame (uncalibrated), oldest first.
    pub fn on_magnetic(&self, samples: &[Magnetic]) {
        let mut c = lock(&self.control);
        for s in samples {
            c.on_magnetic(s);
        }
    }

    /// The earth's field where the car is: once a GPS fix is known (and again when the car
    /// has moved some kilometres).
    pub fn set_magnetic_reference(&self, r: MagneticReference) {
        lock(&self.control).set_magnetic_reference(r);
    }

    /// The barometer (hPa) at `stamp`, a few times a second.
    pub fn on_pressure(&self, hpa: f64, stamp: Instant) {
        lock(&self.control).on_pressure(hpa, stamp);
    }

    /// How light it is: with each camera frame, or at least twice a second. Without news
    /// for 5 s the light counts as not known (no limits from it).
    pub fn on_lighting(&self, l: &Lighting) {
        lock(&self.control).on_lighting(l);
    }

    /// Forget the steering's learnt trim and gain and learn them again (after a crash, or
    /// work on the servo or the linkage).
    pub fn reset_steering(&self) {
        lock(&self.control).steering.reset();
    }

    /// Forget the compass's calibration and learn it again: drive (or carry the car round)
    /// a full circle.
    pub fn calibrate_compass(&self) {
        lock(&self.control).compass.restart_calibration();
    }

    /// The game controller's state. Android reports changes only: call this with the
    /// current state at least every 100 ms while a controller is connected, and with
    /// `connected: false` when it goes. The
    /// controller counts as gone `joy_timeout` after the last call.
    ///
    /// A press of Start (≡, Menu) steps the headlight's switch: Auto, On, Off, Auto. Start is
    /// small, between the sticks, away from B (the emergency stop) and from the fingers
    /// that drive (LB, RB, both sticks), so it is not pressed by accident; and it never moves
    /// the car.
    pub fn on_gamepad(&self, pad: Gamepad) {
        let now = self.clock.now();
        lock(&self.control).on_gamepad(pad, now);
        lock(&self.reported).pad = Some((pad, now));
        let start = pad.connected && pad.start;
        if start && !self.start_was_down.swap(start, Ordering::SeqCst) {
            self.cycle_headlight();
        } else if !start {
            self.start_was_down.store(false, Ordering::SeqCst);
        }
    }

    /// The headlight: the switch, and what the camera reports (the app's camera reads the
    /// switch from it and reports to it).
    pub fn headlight(&self) -> Arc<Headlight> {
        self.headlight.clone()
    }

    /// The headlight's settings from robocar.toml (`[camera] torch`, `torch_on_lux`,
    /// `torch_off_lux`): at the start (`announce` false: the switch starts as the file
    /// says, silently), and from the Settings page's Apply (a change of the switch is said,
    /// as any other turn of it).
    pub fn configure_headlight(&self, settings: HeadlightSettings, announce: bool) {
        if self.headlight.configure(settings) && announce {
            self.announce(self.headlight.view().sentence());
        }
    }

    /// Turn the headlight's switch: it takes effect within about a second (the camera
    /// applies it through its open session). A change is said once ("Headlight on.", or
    /// why it cannot be lit); the same mode again changes and says nothing. Never moves the
    /// car, and works during the emergency stop.
    pub fn set_headlight(&self, mode: TorchMode) -> HeadlightView {
        if self.headlight.set_mode(mode) {
            let view = self.headlight.view();
            log::info!("headlight: {}", view.text());
            self.announce(view.sentence());
        }
        self.headlight.view()
    }

    /// Step the headlight's switch: Auto, On, Off, Auto (the controller's Start, the
    /// screen's button).
    pub fn cycle_headlight(&self) -> HeadlightView {
        self.set_headlight(self.headlight.mode().next())
    }

    /// The control's status lines about the phone's sensors, the light's with the
    /// headlight: "light: night; headlight auto: lit".
    fn sensor_lines(&self, c: &Control, now: Instant) -> Vec<String> {
        let mut lines = c.sensor_lines(now);
        if let Some(light) = lines.iter_mut().find(|l| l.starts_with("light:")) {
            light.push_str(&format!("; {}", self.headlight.view().line()));
        }
        lines
    }

    /// A camera frame's detections.
    pub fn on_detections(&self, d: &Detections) {
        let now = self.clock.now();
        let safety = {
            let mut c = lock(&self.control);
            c.on_detections(d, now);
            c.cfg.safety.clone()
        };
        let seen: Vec<SeenObject> = d.objects.iter().map(|o| SeenObject {
                class: o.class_name.clone(),
                distance: o.distance,
                in_path: o.in_path,
                sigma: o.distance_sigma,
                method: o.range_method,
                ground: if o.range_method == crate::msgs::RangeMethod::GroundRejected { o.ground_distance } else { f32::NAN },
                ignored: safety.ignores(&o.class_name),
            }).collect();
        {
            let mut r = lock(&self.reported);
            if let Some((_, last)) = &r.seen {
                let dt = now.saturating_duration_since(*last).as_secs_f64();
                if dt > 0.0 {
                    let fps = 1.0 / dt;
                    r.camera_fps = if r.camera_fps > 0.0 && dt < 2.0 { 0.9 * r.camera_fps + 0.1 * fps } else { fps };
                }
            }
            r.model_ran = d.people_checked();
            r.seen = Some((seen, now));
        }
        if self.announce_detections.load(Ordering::Relaxed) {
            let objs: Vec<Seen> = d
                .objects
                .iter()
                .filter(|o| o.score >= 0.5)
                .map(|o| Seen { class: o.class_name.clone(), distance: o.distance.is_finite().then_some(o.distance as f64), in_path: o.in_path })
                .collect();
            let lines = lock(&self.policy).announcer.on_seen(now, &objs);
            for line in lines {
                self.audio.announce(&line);
            }
        }
    }

    /// Whether the car says what the camera sees (stop signs, cones, people; default on).
    pub fn set_announce_detections(&self, on: bool) {
        self.announce_detections.store(on, Ordering::Relaxed);
    }

    /// What the camera sees (see [`Control::set_camera_view`]): its horizontal field of
    /// view (degrees), where it sits ahead of the rear axle (m) and where it looks (degrees,
    /// + = left). Until this is called: 65°, 0.40 m, straight ahead.
    pub fn set_camera_view(&self, hfov_deg: f64, x: f64, yaw_deg: f64) {
        lock(&self.control).set_camera_view(hfov_deg, x, yaw_deg);
    }

    /// The camera's calibration, for the website.
    pub fn set_camera_calibration(&self, summary: String) {
        lock(&self.reported).calibration = summary;
    }

    /// How long the car has stood still and the slope it is on, for the camera's tilt
    /// (`robocar_vision::CameraPose`).
    pub fn camera_ground(&self) -> CameraGround {
        lock(&self.control).camera_ground(self.clock.now())
    }

    /// True once after the website asked for the camera to be calibrated again.
    pub fn take_recalibrate_request(&self) -> bool {
        self.recalibrate.swap(false, Ordering::SeqCst)
    }

    /// Say `text` (the voice, and the alert line on the screen and the website). A text
    /// that tells of the emergency stop just engaged ("Simulation on. Emergency stop
    /// engaged; ...") is all that is said of it: not "Emergency stop." after it too.
    /// The caller is about to engage the emergency stop and say why itself, within 3 s, in
    /// a sentence that tells of the stop ("Simulation on. Emergency stop engaged; ..."): the
    /// car does not also say "Emergency stop." when it sees the stop engage. Call it before
    /// engaging: the car's own thread may see the stop before the caller's sentence.
    pub fn will_tell_of_estop(&self) {
        lock(&self.policy).announcer.estop_told(self.clock.now());
    }

    pub fn announce(&self, text: &str) {
        log::warn!("{text}");
        let now = self.clock.now();
        let estop = lock(&self.control).governor.estop();
        self.say(text, estop, now);
        lock(&self.reported).alert = Some((text.to_string(), now));
    }

    /// The simulator (`robocar_sim`) drives in place of the car (`true`), or no longer.
    /// While it does, the screen says so and what the compass and the steering learn is
    /// not saved; when it ends, both are back to what their files say (as at the start).
    /// Either way the navigator forgets where the car is and which way it faces.
    pub fn set_simulation(&self, on: bool) {
        let mut c = lock(&self.control);
        if self.simulating.swap(on, Ordering::SeqCst) == on {
            return;
        }
        // Another car in another place: the navigator's position and heading are not its.
        c.navigator.relocated();
        c.governor.lidar.forget();
        if on {
            return;
        }
        match load_compass(&self.data) {
            Some(o) => c.compass.set_offset(o),
            None => c.compass.restart_calibration(),
        }
        let _ = c.compass.take_learned();
        // The simulated car's correction (up to 5° of servo) and its half-learnt trim are
        // not this car's either: set_learned keeps them, and they steered the real car.
        c.steering = robocar_autonomy::steering::SteeringLoop::new(c.steering.params.clone());
        match load_steering(&self.data).filter(|_| c.cfg.vesc.learn_trim) {
            Some((trim, gain)) => c.steering.set_learned(trim, gain),
            None => {
                c.steering.reset();
                let t = c.secs(self.clock.now());
                let _ = c.steering.take_learned(t);
            }
        }
    }

    /// The car's clock (the simulator runs on it too).
    pub fn clock(&self) -> Arc<dyn Clock> {
        self.clock.clone()
    }

    /// Whether the simulator drives.
    pub fn simulating(&self) -> bool {
        self.simulating.load(Ordering::SeqCst)
    }

    /// The compass's hard-iron offset (µT), if calibrated: the simulator's magnetometer
    /// adds it, so the calibration the car has fits.
    pub fn compass_offset(&self) -> Option<[f64; 3]> {
        lock(&self.control).compass.offset()
    }

    /// Engage (true) or release (false) the emergency stop.
    pub fn set_estop(&self, on: bool) {
        lock(&self.control).set_estop(on, self.clock.now());
    }

    /// Drive the VESC over `link` until it fails (Err: reconnect and call again) or
    /// [`Car::shutdown`] (Ok, after the stop has been sent). Commands that queued up while
    /// there was no link are old by now, however long that was: they are dropped rather
    /// than replayed. Whoever still drives sends the next within 50 ms.
    pub fn run_vesc(&self, link: &mut dyn VescTransport) -> std::io::Result<()> {
        if self.vesc_running.swap(true, Ordering::SeqCst) {
            return Err(std::io::Error::other("the VESC is already being driven"));
        }
        *lock(&self.vesc_cmd) = None;
        log::info!("VESC connected");
        let result = loop {
            // New `[vesc]` settings (`Car::reconfigure`) end `vesc::run`, the stop sent: it
            // starts again on the same link, with them.
            self.vesc_end.store(self.shutdown.load(Ordering::SeqCst), Ordering::SeqCst);
            let cfg = lock(&self.vesc_cfg).clone();
            let result = vesc::run(
                link,
                &cfg,
                || self.clock.now().saturating_duration_since(self.epoch).as_secs_f64(),
                &self.vesc_end,
                || lock(&self.vesc_cmd).take(),
                |reply| match reply {
                    Reply::Telemetry(t) => {
                        let now = self.clock.now();
                        {
                            let mut c = lock(&self.control);
                            c.on_motor_current(t.values.current_motor);
                            c.on_odometry(t.speed, t.steer, now);
                        }
                        lock(&self.reported).vesc_volts = Some((t.values.voltage_input, now));
                    }
                    Reply::Firmware(fw) => lock(&self.reported).firmware = Some(format!("{}.{:02} {}", fw.major, fw.minor, fw.hw_name)),
                },
            );
            if result.is_ok() && !self.shutdown.load(Ordering::SeqCst) {
                log::info!("VESC: new settings");
                continue;
            }
            break result;
        };
        match &result {
            Ok(()) => log::info!("VESC: motor stopped"),
            Err(e) => log::warn!("VESC connection lost ({e})"),
        }
        self.vesc_running.store(false, Ordering::SeqCst);
        result
    }

    /// A `run_vesc` is driving the VESC (the link is open; it may still not answer).
    pub fn vesc_connected(&self) -> bool {
        self.vesc_running.load(Ordering::SeqCst)
    }

    /// Stop the motor (brake) and end `run_vesc` and the control thread. Waits up to
    /// 300 ms for the stop to go out.
    pub fn shutdown(&self) {
        self.shutdown.store(true, Ordering::SeqCst);
        self.vesc_end.store(true, Ordering::SeqCst);
        let until = self.clock.now() + Duration::from_millis(300);
        while self.vesc_running.load(Ordering::SeqCst) && self.clock.now() < until {
            self.clock.sleep(Duration::from_millis(5));
        }
    }

    /// A few short lines for the phone's own screen.
    pub fn screen_lines(&self) -> Vec<String> {
        let now = self.clock.now();
        let off = lock(&self.control).cfg.safety.protections_off();
        let lidar_now = lock(&self.control).lidar_view(now);
        let r = lock(&self.reported);
        let mut lines = Vec::new();
        let simulating = self.simulating();
        if simulating {
            lines.push("!SIMULATION: no car; the VESC, the GPS and the motion sensors are simulated".to_string());
        }
        // A protection switched off (`[safety] people`, `cones`): among the alerts, which
        // the screen shows first and never drops for lack of room.
        lines.extend(off.iter().map(|l| format!("!{l}")));
        match &r.nav {
            Some((n, _)) if n.message.is_empty() => lines.push(nav_mode::name(n.mode).to_string()),
            Some((n, _)) => lines.push(format!("{}: {}", nav_mode::name(n.mode), n.message)),
            None => lines.push("starting".into()),
        }
        if let Some((s, _)) = &r.safety {
            let who = if s.source.is_empty() { String::new() } else { format!(" ({} {:.1} m/s)", s.source, s.speed) };
            let why = if s.reason.is_empty() { String::new() } else { format!(": {}", s.reason) };
            lines.push(format!("safety {}{who}{why}", safety_state::name(s.state)));
        }
        lines.push(match &r.fix {
            Some((f, t)) if fresh(*t, now, 3.0) => {
                let acc = if f.accuracy.is_finite() { format!(" ±{:.0} m", f.accuracy) } else { String::new() };
                format!("GPS {:.6}, {:.6}{acc}", f.lat, f.lon)
            }
            _ => "GPS: no fix".into(),
        });
        lines.push(match (&r.seen, r.model_ran) {
            (Some((_, t)), true) if fresh(*t, now, 1.0) => format!("camera {:.0} fps", r.camera_fps),
            (Some((_, t)), false) if fresh(*t, now, 1.0) => format!("camera {:.0} fps, model not running: people are not seen", r.camera_fps),
            _ => "camera: not running (no driving)".into(),
        });
        lines.extend(lidar::lidar_view(lidar_now, r.lidar_link.clone()).map(|v| v.line));
        let vesc = if !self.vesc_connected() {
            "VESC: not connected".to_string()
        } else if simulating {
            "VESC: simulated".to_string()
        } else {
            match &r.vesc_volts {
                Some((v, t)) if fresh(*t, now, 1.0) => format!("VESC {v:.1} V{}", r.firmware.as_ref().map(|f| format!(", firmware {f}")).unwrap_or_default()),
                _ => "VESC: connected, not answering (battery?)".into(),
            }
        };
        lines.push(vesc);
        lines.push(match &r.pad {
            Some((p, t)) if p.connected && fresh(*t, now, 1.0) => "controller connected: hold LB to drive, B = emergency stop, Start = headlight".into(),
            _ => "controller: not connected".into(),
        });
        if let Some(who) = &r.web_driver {
            lines.push(format!("website driving: {who}"));
        }
        lines.extend(r.sensors.iter().cloned());
        if let Some((a, t)) = &r.alert {
            if fresh(*t, now, 30.0) {
                lines.push(format!("!{a}"));
            }
        }
        lines
    }
}

impl Drive for Car {
    fn snapshot(&self) -> DriveSnapshot {
        let now = self.clock.now();
        let r = lock(&self.reported);
        let mut d = DriveSnapshot::default();
        if let Some((n, t)) = &r.nav {
            d.nav_online = fresh(*t, now, 2.0);
            d.mode = n.mode;
            d.route = n.route.clone();
            d.recording = n.recording;
            d.recorded_points = n.recorded_points;
            d.waypoint_index = n.waypoint_index;
            d.waypoint_count = n.waypoint_count;
            d.route_length = n.route_length;
            d.distance_remaining = n.distance_remaining;
            d.cross_track = n.cross_track;
            d.latitude = n.latitude;
            d.longitude = n.longitude;
            d.heading = n.heading;
            d.position_error = n.position_error;
            d.speed = n.speed;
            d.fix = n.fix && d.nav_online;
            d.message = n.message.clone();
        }
        if let Some((s, t)) = &r.safety {
            d.safety_online = fresh(*t, now, 2.0);
            d.safety_state = s.state;
            d.safety_reason = s.reason.clone();
            d.estop = s.estop;
            if d.safety_online {
                d.source = s.source.to_string();
                d.speed = s.speed;
            }
        }
        if !d.nav_online && !d.safety_online {
            // Nobody reports a speed: do not show the last one heard as the current one.
            d.speed = 0.0;
        }
        d.camera_calibration = r.calibration.clone();
        d.compass = r.compass.clone();
        d.lighting = r.lighting.clone();
        d.steering = r.steering.clone();
        d.alert = r.alert.as_ref().filter(|(_, t)| fresh(*t, now, 30.0)).map(|(a, _)| a.clone()).unwrap_or_default();
        d.headlight = Some(self.headlight.view());
        if let Some((seen, t)) = &r.seen {
            d.camera_online = fresh(*t, now, 2.0);
            if d.camera_online {
                d.seen = seen.clone();
            }
        }
        let lidar_link = r.lidar_link.clone();
        drop(r);
        // The governor's own state, not the last reported status (up to a cycle old):
        // engaged or released a moment ago shows at once. (A page reloaded right after
        // "Release" used to show "EMERGENCY STOP ENGAGED" under "Emergency stop released".)
        let c = lock(&self.control);
        d.estop = c.governor.estop();
        d.record_spacing = c.cfg.navigator.record_spacing;
        d.protections_off = c.cfg.safety.protections_off().into_iter().map(str::to_string).collect();
        d.lidar = lidar::lidar_view(c.lidar_view(now), lidar_link);
        d
    }

    /// The navigator's answer (or what is wrong with the command) becomes its status
    /// message; the command itself always arrives.
    fn command(&self, cmd: &str) -> Result<(), String> {
        let now = self.clock.now();
        let mut c = lock(&self.control);
        // Not the navigator's: the compass's calibration.
        if cmd.trim().eq_ignore_ascii_case("calibrate compass") {
            c.compass.restart_calibration();
            drop(c);
            lock(&self.reported).alert = Some(("compass: calibrating, drive a full circle".into(), now));
            return Ok(());
        }
        // Nor this: the steering's trim, learnt again from straight driving.
        if is_reset_steering(cmd) {
            c.steering.reset();
            drop(c);
            lock(&self.reported).alert = Some(("steering: trim forgotten, learning it again (drive straight)".into(), now));
            return Ok(());
        }
        let _ = c.command(cmd);
        let status = c.nav_status(now);
        drop(c);
        lock(&self.reported).nav = Some((status, now));
        Ok(())
    }

    fn set_estop(&self, on: bool) -> Result<(), String> {
        Car::set_estop(self, on);
        Ok(())
    }

    fn recalibrate_camera(&self) -> Result<(), String> {
        self.recalibrate.store(true, Ordering::SeqCst);
        Ok(())
    }

    fn set_headlight(&self, mode: TorchMode) -> Result<(), String> {
        Car::set_headlight(self, mode);
        Ok(())
    }

    fn remote_drive(&self, id: &str, client: &str, input: Option<RemoteInput>) -> Result<RemoteView, String> {
        let now = self.clock.now();
        lock(&self.control).on_remote(id, client, input, now)
    }

    fn remote_view(&self, id: &str) -> RemoteView {
        let now = self.clock.now();
        lock(&self.control).remote_view(id, now)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::platform::Silent;
    use robocar_hw::vesc::{self as proto, Command, Decoder, Values};
    use std::io;

    /// A VESC that answers every telemetry request, records what it was told, and is
    /// unplugged when asked.
    struct Emulated {
        dec: Decoder,
        inbox: Vec<u8>,
        told: Arc<Mutex<Vec<Command>>>,
        unplug: Arc<AtomicBool>,
        /// USB connected, the battery not: told everything, answers nothing.
        silent: bool,
    }

    impl VescTransport for Emulated {
        fn write_all(&mut self, data: &[u8]) -> io::Result<()> {
            for p in self.dec.push(data) {
                if let Some(c) = Command::parse(&p) {
                    if c == Command::GetValues && !self.silent {
                        self.inbox.extend(proto::encode(&Values { erpm: 0.0, voltage_input: 12.4, ..Default::default() }.payload()));
                    }
                    self.told.lock().unwrap().push(c);
                }
            }
            Ok(())
        }
        fn read(&mut self, buf: &mut [u8], timeout: Duration) -> io::Result<usize> {
            if self.unplug.load(Ordering::SeqCst) {
                return Err(io::Error::other("unplugged"));
            }
            if self.inbox.is_empty() {
                std::thread::sleep(timeout);
                return Ok(0);
            }
            let n = buf.len().min(self.inbox.len());
            buf[..n].copy_from_slice(&self.inbox[..n]);
            self.inbox.drain(..n);
            Ok(n)
        }
    }

    #[test]
    fn the_car_drives_the_vesc_and_stops_it_at_shutdown() {
        let dir = tempfile::tempdir().unwrap();
        let car = Car::start(Config::default(), Dirs { routes: dir.path().to_path_buf(), data: dir.path().join("data") }, Arc::new(Silent));
        let told = Arc::new(Mutex::new(Vec::new()));
        let unplug = Arc::new(AtomicBool::new(false));
        let runner = {
            let (car, told, unplug) = (car.clone(), told.clone(), unplug.clone());
            std::thread::spawn(move || car.run_vesc(&mut Emulated { dec: Decoder::default(), inbox: Vec::new(), told, unplug, silent: false }))
        };
        // The controller with frames from the camera.
        for _ in 0..12 {
            car.on_detections(&Detections { stamp: Instant::now(), width: 640, height: 480, inference_ms: 50.0, objects: Vec::new() });
            car.on_gamepad(Gamepad { connected: true, lb: true, left_y: 0.5, ..Default::default() });
            std::thread::sleep(Duration::from_millis(50));
        }
        assert!(car.vesc_connected());
        assert!(told.lock().unwrap().contains(&Command::SetRpm(2307.0)), "{:?}", told.lock().unwrap());
        let s = car.snapshot();
        assert!(s.safety_online && s.nav_online && s.camera_online);
        assert_eq!(s.source, "teleop");
        assert!(car.screen_lines().iter().any(|l| l.contains("12.4 V")), "{:?}", car.screen_lines());
        car.command("start nowhere").unwrap();
        assert!(car.snapshot().message.contains("no route 'nowhere'"));
        car.recalibrate_camera().unwrap();
        assert!(car.take_recalibrate_request() && !car.take_recalibrate_request());
        car.shutdown();
        runner.join().unwrap().unwrap();
        assert_eq!(told.lock().unwrap().last(), Some(&proto::STOP));
        assert!(!car.vesc_connected());
    }

    /// What the car says, in order.
    #[derive(Default)]
    struct Said(Mutex<Vec<String>>);

    impl AudioSink for Said {
        fn announce(&self, text: &str) {
            self.0.lock().unwrap().push(text.to_string());
        }
        fn set_mood(&self, _: robocar_autonomy::audio_policy::Mood) {}
        fn tick(&self) {}
    }

    impl Said {
        fn take(&self) -> Vec<String> {
            std::mem::take(&mut *self.0.lock().unwrap())
        }

        /// Waits at least `min`, then until nothing new has been said for 300 ms (at most
        /// 5 s more: a busy test machine runs the car's loop late), and takes it all.
        fn settled(&self, min: Duration) -> Vec<String> {
            std::thread::sleep(min);
            let until = std::time::Instant::now() + Duration::from_secs(5);
            loop {
                let n = self.0.lock().unwrap().len();
                std::thread::sleep(Duration::from_millis(300));
                if self.0.lock().unwrap().len() == n || std::time::Instant::now() > until {
                    return self.take();
                }
            }
        }
    }

    /// Turning the simulator on engages the emergency stop and says so ("Simulation on.
    /// Emergency stop engaged; ..."): that is all that is said of it. It used to be
    /// followed by "Emergency stop." from the change of the governor's state. A stop from
    /// the website's button is still said, as is one engaged again later.
    /// The car's own thread sees the stop engage well before the sentence that tells of it
    /// (the simulator starting its engine in between): still said once, by that sentence.
    #[test]
    fn a_stop_told_of_late_is_still_said_once() {
        let dir = tempfile::tempdir().unwrap();
        let said = Arc::new(Said::default());
        let car = Car::start(Config::default(), Dirs { routes: dir.path().to_path_buf(), data: dir.path().join("data") }, said.clone());
        said.settled(Duration::from_millis(400));
        car.will_tell_of_estop();
        car.set_estop(true);
        std::thread::sleep(Duration::from_millis(600));
        let on = "Simulation on. Emergency stop engaged; release it to drive the simulated car.";
        car.announce(on);
        assert_eq!(said.settled(Duration::from_millis(500)), vec![on]);
        // Released and engaged again: said, as any stop.
        car.set_estop(false);
        assert_eq!(said.settled(Duration::from_millis(500)), vec!["Emergency stop released."]);
        car.set_estop(true);
        assert_eq!(said.settled(Duration::from_millis(500)), vec!["Emergency stop."]);
        car.shutdown();
    }

    #[test]
    fn a_stop_the_car_tells_of_is_said_once() {
        let dir = tempfile::tempdir().unwrap();
        let said = Arc::new(Said::default());
        let car = Car::start(Config::default(), Dirs { routes: dir.path().to_path_buf(), data: dir.path().join("data") }, said.clone());
        said.settled(Duration::from_millis(400));
        // What robocar_sim does to turn on: the stop, the simulation, the sentence.
        let on = "Simulation on. Emergency stop engaged; release it to drive the simulated car.";
        car.will_tell_of_estop();
        car.set_estop(true);
        car.set_simulation(true);
        car.announce(on);
        assert_eq!(said.settled(Duration::from_millis(700)), vec![on]);
        car.set_estop(false);
        assert_eq!(said.settled(Duration::from_millis(500)), vec!["Emergency stop released."]);
        // The website's button: said.
        Drive::set_estop(&*car, true).unwrap();
        assert_eq!(said.settled(Duration::from_millis(500)), vec!["Emergency stop."]);
        // Turned off (the stop already engaged): one sentence, and the next stop is said.
        car.set_simulation(false);
        car.announce("Simulation off. Emergency stop engaged.");
        car.set_estop(false);
        std::thread::sleep(Duration::from_millis(500));
        car.set_estop(true);
        assert_eq!(said.settled(Duration::from_millis(500)), vec!["Simulation off. Emergency stop engaged.", "Emergency stop released.", "Emergency stop."]);
        car.shutdown();
    }

    /// The headlight's switch through the website's `Drive`: it records the mode, says each
    /// change once (never that it is lit when the camera cannot light it), shows in the
    /// snapshot and on the screen's light line, works during the emergency stop and never
    /// moves the car.
    #[test]
    fn the_headlight_switch_is_said_once_and_shown() {
        use crate::headlight::{CameraReport, Lamp};
        let dir = tempfile::tempdir().unwrap();
        let said = Arc::new(Said::default());
        let car = Car::start(Config::default(), Dirs { routes: dir.path().to_path_buf(), data: dir.path().join("data") }, said.clone());
        // `[camera] torch = "off"` at the start: silent.
        car.configure_headlight(HeadlightSettings { mode: TorchMode::Off, ..HeadlightSettings::default() }, false);
        car.set_estop(true);
        std::thread::sleep(Duration::from_millis(400));
        said.take();
        let snap = car.snapshot();
        assert_eq!(snap.headlight, Some(HeadlightView { mode: TorchMode::Off, lamp: Lamp::CameraClosed }));
        // No camera yet: the mode is recorded, and the car says why it is not lit.
        Drive::set_headlight(&*car, TorchMode::On).unwrap();
        assert_eq!(car.snapshot().headlight.unwrap().mode, TorchMode::On);
        // The camera opens, on a phone without a flash.
        let h = car.headlight();
        h.report(Some(CameraReport { flash: false, generation: h.settings().1, asked: false, lit: false, settled: true }));
        Drive::set_headlight(&*car, TorchMode::Auto).unwrap();
        // The same mode twice: said once.
        Drive::set_headlight(&*car, TorchMode::Auto).unwrap();
        // With a flash, lit.
        h.report(Some(CameraReport { flash: true, generation: h.settings().1, asked: false, lit: false, settled: true }));
        car.set_headlight(TorchMode::On);
        h.report(Some(CameraReport { flash: true, generation: h.settings().1, asked: true, lit: true, settled: true }));
        assert_eq!(car.snapshot().headlight, Some(HeadlightView { mode: TorchMode::On, lamp: Lamp::Lit }));
        Drive::set_headlight(&*car, TorchMode::Off).unwrap();
        assert_eq!(
            said.take(),
            vec!["Headlight on, but the camera is not open.", "Headlight automatic, but this phone has no flashlight.", "Headlight on.", "Headlight off."]
        );
        // The alert line shows the last, and the light line the state.
        assert_eq!(car.snapshot().alert, "Headlight off.");
        car.on_lighting(&Lighting { stamp: car.clock.now(), ambient_lux: None, image_brightness: Some(0.4), exposure_ms: Some(5.0), iso: Some(100), torch: false });
        std::thread::sleep(Duration::from_millis(400));
        assert!(car.screen_lines().iter().any(|l| l.starts_with("light: ") && l.ends_with("; headlight off: switching")), "{:?}", car.screen_lines());
        h.report(Some(CameraReport { flash: true, generation: h.settings().1, asked: false, lit: false, settled: true }));
        std::thread::sleep(Duration::from_millis(400));
        assert!(car.screen_lines().iter().any(|l| l.ends_with("; headlight off: out")), "{:?}", car.screen_lines());
        // All of it during the emergency stop, which stays engaged, the car standing.
        let snap = car.snapshot();
        assert!(snap.estop && snap.speed == 0.0);
        assert!(lock(&car.vesc_cmd).is_none_or(|c| c.speed == 0.0));
        car.shutdown();
    }

    /// The controller's Start steps the switch, once a press (the state repeats at 20 Hz);
    /// nothing else on the controller touches it, and a disconnect is no press.
    #[test]
    fn the_controllers_start_steps_the_headlight() {
        let dir = tempfile::tempdir().unwrap();
        let said = Arc::new(Said::default());
        let car = Car::start(Config::default(), Dirs { routes: dir.path().to_path_buf(), data: dir.path().join("data") }, said.clone());
        let pad = Gamepad { connected: true, ..Gamepad::default() };
        let mode = || car.headlight().mode();
        assert_eq!(mode(), TorchMode::Auto);
        // Held for a second (20 repeats): one step.
        for _ in 0..20 {
            car.on_gamepad(Gamepad { start: true, ..pad });
        }
        assert_eq!(mode(), TorchMode::On);
        car.on_gamepad(pad);
        car.on_gamepad(Gamepad { start: true, ..pad });
        assert_eq!(mode(), TorchMode::Off);
        car.on_gamepad(pad);
        car.on_gamepad(Gamepad { start: true, ..pad });
        assert_eq!(mode(), TorchMode::Auto);
        // Driving, the emergency stop and the other buttons do not.
        car.on_gamepad(pad);
        for b in [Gamepad { lb: true, rb: true, left_y: 1.0, right_x: -1.0, ..pad }, Gamepad { a: true, ..pad }, Gamepad { b: true, ..pad }, Gamepad { x: true, y: true, select: true, ..pad }] {
            car.on_gamepad(b);
            car.on_gamepad(pad);
        }
        assert_eq!(mode(), TorchMode::Auto);
        // Start held while the controller goes: no press; held when it comes back: one.
        car.on_gamepad(Gamepad { start: true, connected: false, ..pad });
        assert_eq!(mode(), TorchMode::Auto);
        car.on_gamepad(Gamepad { start: true, ..pad });
        assert_eq!(mode(), TorchMode::On);
        std::thread::sleep(Duration::from_millis(300));
        let said = said.take();
        assert_eq!(said.iter().filter(|s| s.starts_with("Headlight")).count(), 4, "{said:?}");
        assert!(car.screen_lines().iter().any(|l| l.contains("Start = headlight")));
        car.shutdown();
    }

    /// "Waiting for a GPS fix." only while a route waits without one: not at the start of
    /// every route (the GPS settles for 3 fixes then, with a fix), as it was.
    #[test]
    fn waiting_for_a_fix_is_said_only_without_one() {
        let dir = tempfile::tempdir().unwrap();
        std::fs::write(dir.path().join("loop.csv"), "41.84,-88.25\n41.8405,-88.25\n").unwrap();
        let said = Arc::new(Said::default());
        let mut cfg = Config::default();
        cfg.navigator.fix_timeout = 0.5;
        let car = Car::start(cfg, Dirs { routes: dir.path().to_path_buf(), data: dir.path().join("data") }, said.clone());
        let fixes = Arc::new(AtomicBool::new(true));
        let stop = Arc::new(AtomicBool::new(false));
        let feeder = {
            let (car, fixes, stop) = (car.clone(), fixes.clone(), stop.clone());
            std::thread::spawn(move || {
                while !stop.load(Ordering::SeqCst) {
                    if fixes.load(Ordering::SeqCst) {
                        car.on_fix(Fix { accuracy: 3.0, ..Fix::new(Instant::now(), 41.84, -88.25) });
                    }
                    car.on_detections(&Detections { stamp: Instant::now(), width: 640, height: 480, inference_ms: 50.0, objects: Vec::new() });
                    std::thread::sleep(Duration::from_millis(100));
                }
            })
        };
        std::thread::sleep(Duration::from_millis(600));
        car.command("start loop").unwrap();
        std::thread::sleep(Duration::from_millis(1500));
        let started = said.take();
        assert!(started.contains(&"Starting the route loop.".to_string()), "{started:?}");
        assert!(!started.iter().any(|s| s.contains("GPS")), "{started:?}");
        // The fix goes: now the route waits for one.
        fixes.store(false, Ordering::SeqCst);
        std::thread::sleep(Duration::from_millis(1500));
        assert_eq!(said.take(), vec!["Waiting for a GPS fix."]);
        stop.store(true, Ordering::SeqCst);
        feeder.join().unwrap();
        car.shutdown();
    }

    /// `[safety] people` and `cones` switched off: the screen says so first (as an alert,
    /// which it never drops), the website's snapshot lists it, the car says it at the start,
    /// and what is ignored is still listed as seen, marked.
    #[test]
    fn what_is_off_for_people_and_cones_is_shown_and_said() {
        use crate::config::{ConeMode, PeopleMode};
        use crate::msgs::Detection;
        let dir = tempfile::tempdir().unwrap();
        let said = Arc::new(Said::default());
        let mut cfg = Config::default();
        cfg.safety.people = PeopleMode::Around;
        cfg.safety.cones = ConeMode::Ignore;
        let car = Car::start(cfg, Dirs { routes: dir.path().join("routes"), data: dir.path().join("data") }, said.clone());
        let off = ["NOT stopping for people: going around them on routes, only braking before contact", "IGNORING traffic cones: the car drives into them"];
        let lines = car.screen_lines();
        assert_eq!(lines[..2], off.map(|l| format!("!{l}")), "{lines:?}");
        assert_eq!(car.snapshot().protections_off, off);
        let det = |class: &str| Detection { class_name: class.into(), score: 0.9, x1: 0.0, y1: 0.0, x2: 1.0, y2: 1.0, distance: 4.0, bearing: 0.0, x: 4.0, y: 0.0, in_path: true, distance_sigma: f32::NAN, range_method: Default::default(), ground_distance: f32::NAN };
        car.on_detections(&Detections { stamp: Instant::now(), width: 640, height: 480, inference_ms: 50.0, objects: vec![det("person"), det("traffic cone"), det("car")] });
        let seen: Vec<(String, bool)> = car.snapshot().seen.iter().map(|o| (o.class.clone(), o.ignored)).collect();
        assert_eq!(seen, [("person".to_string(), false), ("traffic cone".to_string(), true), ("car".to_string(), false)]);
        std::thread::sleep(Duration::from_millis(300));
        let told = said.take();
        car.shutdown();
        assert!(told.contains(&"Warning: not stopping for people. Going around them on routes.".to_string()), "{told:?}");
        assert!(told.contains(&"Warning: ignoring traffic cones. The car will drive into them.".to_string()), "{told:?}");
        // As shipped: nothing.
        let car = Car::start(Config::default(), Dirs { routes: dir.path().join("routes"), data: dir.path().join("data") }, Arc::new(Silent));
        assert!(car.snapshot().protections_off.is_empty() && !car.screen_lines().iter().any(|l| l.contains("people") || l.contains("cones")));
        car.shutdown();
    }

    /// Every sentence the car says of itself (besides the announcer's, tested in
    /// robocar_autonomy) reads as one.
    #[test]
    fn the_cars_own_sentences_read_as_sentences() {
        use robocar_autonomy::audio_policy::sentence_problem;
        let all = crate::control::every_alert();
        // 17, the person who keeps stepping into the way, and what is said of `[safety]
        // people` (4) and `cones` (2).
        assert_eq!(all.len(), 24, "{all:#?}");
        for text in all {
            assert_eq!(sentence_problem(&text), None);
        }
        // What robocar_sim says when it turns on and off (it says it through Car::announce).
        for text in ["Simulation on. Emergency stop engaged; release it to drive the simulated car.", "Simulation off. Emergency stop engaged.", "A real VESC was connected: simulation stopped. Emergency stop engaged; release it to drive the real car."] {
            assert_eq!(sentence_problem(text), None);
            assert!(tells_of_estop(text), "{text}");
        }
        assert!(!tells_of_estop("Emergency stop released.") && !tells_of_estop("Person ahead. Stopping."));
    }

    /// What a simulated car learns is not kept (no compass.txt, steering.txt unchanged), and
    /// once the simulation ends nothing of it steers the real car: its gyro correction
    /// (5° of servo here) stayed after `set_learned`, and turned the wheels while standing.
    #[test]
    fn a_simulation_leaves_nothing_behind() {
        use robocar_autonomy::compass::{field_for, Reference};
        use robocar_autonomy::steering::SteerInput;
        let dir = tempfile::tempdir().unwrap();
        let data = dir.path().join("data");
        std::fs::create_dir_all(&data).unwrap();
        std::fs::write(data.join(STEERING_FILE), "0.0314 0.9\n").unwrap();
        let car = Car::start(Config::default(), Dirs { routes: dir.path().to_path_buf(), data: data.clone() }, Arc::new(Silent));
        car.set_simulation(true);
        {
            let mut c = lock(&car.control);
            // The simulated car: a compass circle, a trim forgotten, a car that pulls left.
            let r = Reference { declination: 0.2, inclination: 1.0, strength: 45.0 };
            c.compass.set_reference(r);
            for k in 0..800 {
                let t = 100.0 + k as f64 * 0.02;
                c.compass.on_gyro(t, 0.5);
                let f = field_for(&r, 0.5 * (t - 100.0));
                c.compass.on_field(t, [f[0] + 10.0, f[1], f[2]], 0.0, 0.0);
            }
            c.steering.reset();
            for k in 0..60 {
                let i = SteerInput { t: 100.0 + k as f64 * 0.05, asked: 0.0, speed: 1.5, yaw_rate: Some(0.3), slipping: false, side_slope: None, feedback: true, learn_trim: false, learn_gain: false };
                c.steering.update(&i);
            }
            assert!(c.steering.correction().abs() > 0.05, "{}", c.steering.correction());
        }
        std::thread::sleep(Duration::from_millis(300));
        assert!(!data.join(COMPASS_FILE).exists(), "the simulated compass was kept");
        assert_eq!(std::fs::read_to_string(data.join(STEERING_FILE)).unwrap(), "0.0314 0.9\n");
        car.set_simulation(false);
        {
            let c = lock(&car.control);
            assert_eq!(c.compass.offset(), None);
            assert_eq!((c.steering.trim(), c.steering.gain(), c.steering.correction()), (0.0314, 0.9, 0.0));
        }
        car.shutdown();
    }

    /// The steering's trim is read from its file at the start, shown, and written back as
    /// "0 1" when the website resets it.
    #[test]
    fn the_steering_trim_is_kept_and_reset() {
        let dir = tempfile::tempdir().unwrap();
        let data = dir.path().join("data");
        std::fs::create_dir_all(&data).unwrap();
        std::fs::write(data.join(STEERING_FILE), "0.0314 0.9\n").unwrap();
        let car = Car::start(Config::default(), Dirs { routes: dir.path().to_path_buf(), data: data.clone() }, Arc::new(Silent));
        std::thread::sleep(Duration::from_millis(300));
        let s = car.snapshot().steering;
        assert!(s.starts_with("steering trim +1.8°, learnt, gain 0.90"), "{s}");
        assert!(car.screen_lines().iter().any(|l| l.starts_with("steering trim +1.8°")), "{:?}", car.screen_lines());
        car.command("Reset steering").unwrap();
        std::thread::sleep(Duration::from_millis(300));
        assert_eq!(std::fs::read_to_string(data.join(STEERING_FILE)).unwrap().trim(), "0 1");
        assert!(car.snapshot().steering.starts_with("steering trim +0.0°, learning (0%)"));
        car.shutdown();
        // A file that is not two numbers, or a gain that is not one, is not used.
        std::fs::write(data.join(STEERING_FILE), "0.03\n").unwrap();
        assert_eq!(load_steering(&data), None);
        std::fs::write(data.join(STEERING_FILE), "0.03 -1\n").unwrap();
        assert_eq!(load_steering(&data), None);
    }

    #[test]
    fn a_lost_link_ends_run_vesc_and_old_commands_are_dropped() {
        let dir = tempfile::tempdir().unwrap();
        let car = Car::start(Config::default(), Dirs { routes: dir.path().to_path_buf(), data: dir.path().join("data") }, Arc::new(Silent));
        *lock(&car.vesc_cmd) = Some(Cmd { speed: 2.0, steer: 0.0 });
        let told = Arc::new(Mutex::new(Vec::new()));
        let unplug = Arc::new(AtomicBool::new(false));
        let runner = {
            let (car, told, unplug) = (car.clone(), told.clone(), unplug.clone());
            std::thread::spawn(move || car.run_vesc(&mut Emulated { dec: Decoder::default(), inbox: Vec::new(), told, unplug, silent: false }))
        };
        std::thread::sleep(Duration::from_millis(100));
        unplug.store(true, Ordering::SeqCst);
        assert!(runner.join().unwrap().is_err());
        assert!(!told.lock().unwrap().contains(&Command::SetRpm(2.0 * 4614.0)), "a command from before the link was replayed");
        car.shutdown();
    }

    /// The emergency stop from the website or the app (the `Drive` trait) while the car is
    /// driven by controller: from the next cycle on the VESC is told to brake, the snapshot
    /// shows it at once, and it stays until released. The link is unplugged and plugged in
    /// again (the app reconnects): driving goes on through the new link; a second link at
    /// the same time is refused. A VESC that does not answer (no battery) shows on the
    /// screen. Shut down mid-drive, the last word to the VESC is the stop, and a link opened
    /// after that only sends the stop.
    #[test]
    fn the_stop_reconnects_and_shutdown_through_the_car() {
        let dir = tempfile::tempdir().unwrap();
        let car = Car::start(Config::default(), Dirs { routes: dir.path().to_path_buf(), data: dir.path().join("data") }, Arc::new(Silent));
        let plug = |silent: bool| {
            let told = Arc::new(Mutex::new(Vec::new()));
            let unplug = Arc::new(AtomicBool::new(false));
            let runner = {
                let (car, told, unplug) = (car.clone(), told.clone(), unplug.clone());
                std::thread::spawn(move || car.run_vesc(&mut Emulated { dec: Decoder::default(), inbox: Vec::new(), told, unplug, silent }))
            };
            (told, unplug, runner)
        };
        let drive = |ms: u64| {
            for _ in 0..ms / 50 {
                car.on_detections(&Detections { stamp: Instant::now(), width: 640, height: 480, inference_ms: 50.0, objects: Vec::new() });
                car.on_gamepad(Gamepad { connected: true, lb: true, left_y: 0.5, ..Default::default() });
                std::thread::sleep(Duration::from_millis(50));
            }
        };
        let (told, unplug, runner) = plug(false);
        drive(600);
        assert!(told.lock().unwrap().contains(&Command::SetRpm(2307.0)));
        // A second link while the first drives: refused.
        assert!(car.run_vesc(&mut Emulated { dec: Decoder::default(), inbox: Vec::new(), told: Default::default(), unplug: Default::default(), silent: false }).is_err());

        Drive::set_estop(&*car, true).unwrap();
        assert!(car.snapshot().estop, "shown before the next status");
        told.lock().unwrap().clear();
        drive(1000);
        // The one command already waiting for the VESC (from the cycle before the stop,
        // at most 50 ms old) may still go out; nothing after it.
        let after: Vec<Command> = told.lock().unwrap().iter().filter(|c| matches!(c, Command::SetRpm(_))).skip(1).copied().collect();
        assert!(after.len() > 10 && after.iter().all(|c| *c == proto::STOP), "{after:?}");
        assert!(car.screen_lines().iter().any(|l| l.contains("emergency stop") || l.contains("ESTOP") || l.contains("estop")), "{:?}", car.screen_lines());
        Drive::set_estop(&*car, false).unwrap();
        told.lock().unwrap().clear();
        drive(600);
        assert!(told.lock().unwrap().contains(&Command::SetRpm(2307.0)), "released: drives again");

        // Unplugged and plugged in again.
        unplug.store(true, Ordering::SeqCst);
        assert!(runner.join().unwrap().is_err());
        assert!(!car.vesc_connected());
        assert!(car.screen_lines().iter().any(|l| l == "VESC: not connected"));
        let (told, _unplug, runner) = plug(false);
        drive(600);
        assert!(told.lock().unwrap().contains(&Command::SetRpm(2307.0)), "{:?}", told.lock().unwrap());
        assert_eq!(told.lock().unwrap().first(), Some(&Command::FwVersion));

        // Shut down mid-drive.
        car.shutdown();
        runner.join().unwrap().unwrap();
        assert_eq!(told.lock().unwrap().last(), Some(&proto::STOP));
        let (told, _unplug, runner) = plug(false);
        runner.join().unwrap().unwrap();
        assert_eq!(*told.lock().unwrap(), vec![proto::STOP]);

        // A VESC that does not answer, on a new car.
        let car2 = Car::start(Config::default(), Dirs { routes: dir.path().to_path_buf(), data: dir.path().join("data") }, Arc::new(Silent));
        let (told, unplug) = (Arc::new(Mutex::new(Vec::new())), Arc::new(AtomicBool::new(false)));
        let runner = {
            let (car2, told, unplug) = (car2.clone(), told.clone(), unplug.clone());
            std::thread::spawn(move || car2.run_vesc(&mut Emulated { dec: Decoder::default(), inbox: Vec::new(), told, unplug, silent: true }))
        };
        std::thread::sleep(Duration::from_millis(500));
        assert!(car2.screen_lines().iter().any(|l| l.contains("not answering")), "{:?}", car2.screen_lines());
        car2.shutdown();
        runner.join().unwrap().unwrap();
        assert_eq!(told.lock().unwrap().last(), Some(&proto::STOP));
    }
}
