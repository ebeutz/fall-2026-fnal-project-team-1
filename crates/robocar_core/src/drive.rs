//! What the website needs from the rest of the car: the latest navigator / safety / camera
//! state, and a way to send commands. `car::Car` implements it in the app; tests use a fake.

use crate::headlight::{HeadlightView, TorchMode};
pub use crate::remote::{RemoteInput, RemoteView};

/// One object the camera sees.
#[derive(Clone, Debug, Default)]
pub struct SeenObject {
    pub class: String,
    /// m; NaN if unknown.
    pub distance: f32,
    pub in_path: bool,
}

/// The car's state as last reported on its topics.
#[derive(Clone, Debug)]
pub struct DriveSnapshot {
    /// nav/status arrived recently (the navigator is running).
    pub nav_online: bool,
    pub mode: u8,
    pub route: String,
    pub recording: bool,
    pub recorded_points: u32,
    /// A recorded route keeps a point every this many metres (`[navigator] record_spacing`).
    pub record_spacing: f64,
    pub waypoint_index: u32,
    pub waypoint_count: u32,
    pub route_length: f64,
    pub distance_remaining: f64,
    pub cross_track: f64,
    pub latitude: f64,
    pub longitude: f64,
    pub heading: f64,
    pub speed: f64,
    pub fix: bool,
    pub message: String,
    /// safety/status arrived recently.
    pub safety_online: bool,
    pub safety_state: u8,
    pub safety_reason: String,
    /// Who is driving: "teleop" (the controller), "web" (the website's drive page), "nav"
    /// or "".
    pub source: String,
    pub estop: bool,
    /// detections arrived recently.
    pub camera_online: bool,
    pub seen: Vec<SeenObject>,
    /// The camera's self-calibration, as robocar-detector reports it ("" = not heard).
    pub camera_calibration: String,
    /// How well the position is known (68 %, m; NaN: not known).
    pub position_error: f64,
    /// The compass's state ("compass: good, ±4°", "compass: not calibrated, ...").
    pub compass: String,
    /// The light: "day", "dusk", "night", "too dark" or "not known".
    pub lighting: String,
    /// The steering by the gyroscope: "steering trim +1.8°, learnt; gyro correction
    /// +0.2°" ("" = not heard).
    pub steering: String,
    /// The last thing the car said about itself within 30 s (an impact, a stall, the
    /// light changing); "" if none.
    pub alert: String,
    /// The headlight (the phone's flashlight): its switch and whether it is lit; None where
    /// there is none (a car without the app's camera, the tests' fakes).
    pub headlight: Option<HeadlightView>,
}

impl Default for DriveSnapshot {
    fn default() -> Self {
        DriveSnapshot {
            nav_online: false,
            mode: 0,
            route: String::new(),
            recording: false,
            recorded_points: 0,
            record_spacing: crate::config::NavConfig::default().record_spacing,
            waypoint_index: 0,
            waypoint_count: 0,
            route_length: 0.0,
            distance_remaining: f64::NAN,
            cross_track: f64::NAN,
            latitude: f64::NAN,
            longitude: f64::NAN,
            heading: f64::NAN,
            speed: 0.0,
            fix: false,
            message: String::new(),
            safety_online: false,
            safety_state: 0,
            safety_reason: String::new(),
            source: String::new(),
            estop: false,
            camera_online: false,
            seen: Vec::new(),
            camera_calibration: String::new(),
            position_error: f64::NAN,
            compass: String::new(),
            lighting: String::new(),
            steering: String::new(),
            alert: String::new(),
            headlight: None,
        }
    }
}

/// Something on the simulator's map.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SimObject {
    /// As the camera names it: "person", "traffic cone", "car".
    pub class: String,
    /// Where, m east and north of the map's origin, and how big (radius, m).
    pub x: f64,
    pub y: f64,
    pub r: f64,
}

/// The simulator (`robocar_sim`): the car driven in the phone with no VESC, for the website
/// and the screen. The map is in metres, x east and y north of where the simulated car
/// started.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SimSnapshot {
    /// Simulating now: the VESC, the GPS and the motion sensors are made up.
    pub active: bool,
    /// It can be turned on now (no real VESC connected).
    pub available: bool,
    /// One line on what it does or why it cannot ("" if nothing to say).
    pub note: String,
    /// The real camera's detections go to the car (else only the virtual obstacles').
    pub real_camera: bool,
    /// The simulated car: x, y (m) and heading (rad, counter-clockwise from east).
    pub car: Option<(f64, f64, f64)>,
    pub speed: f64,
    /// The route the navigator has, where the car has been, the GPS fixes it was given.
    pub route: Vec<(f64, f64)>,
    pub trail: Vec<(f64, f64)>,
    pub fixes: Vec<(f64, f64)>,
    /// The virtual obstacles.
    pub obstacles: Vec<SimObject>,
}

pub trait Drive: Send + Sync {
    fn snapshot(&self) -> DriveSnapshot;
    /// Send a robocar-navigator command (`start campus`, `stop`, ...).
    fn command(&self, cmd: &str) -> Result<(), String>;
    /// Engage (true) or release (false) the emergency stop.
    fn set_estop(&self, on: bool) -> Result<(), String>;
    /// Make the camera forget its calibration and learn it again.
    fn recalibrate_camera(&self) -> Result<(), String>;
    /// Website driving ([`crate::remote`]): a command from the browser whose session is
    /// `id`, at the address `client`; `None`: let go. Ok: the driving as that browser sees
    /// it; Err: why not (off here, another browser drives).
    fn remote_drive(&self, _id: &str, _client: &str, _input: Option<RemoteInput>) -> Result<RemoteView, String> {
        Err("website driving is not available here".into())
    }
    /// The website's driving as the browser `id` sees it (`enabled: false` where there is none).
    fn remote_view(&self, _id: &str) -> RemoteView {
        RemoteView::default()
    }
    /// The simulator's state; None where there is none (the default).
    fn simulator(&self) -> Option<SimSnapshot> {
        None
    }
    /// A simulator action: "on" (`value`: a route to start at), "off", "cone", "person" or
    /// "car" (`value`: metres ahead of the simulated car) and "clear". Ok: what happened.
    fn simulator_action(&self, _action: &str, _value: Option<&str>) -> Result<String, String> {
        Err("there is no simulator here".into())
    }
    /// Turn the headlight's switch (`Auto`, `On`, `Off`). Never moves the car, and works
    /// during the emergency stop. Err: there is no headlight here.
    fn set_headlight(&self, _mode: TorchMode) -> Result<(), String> {
        Err("there is no headlight here".into())
    }
}
