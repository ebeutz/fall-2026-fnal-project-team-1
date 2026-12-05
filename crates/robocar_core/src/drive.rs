//! What the website needs from the rest of the car: the latest navigator / safety / camera
//! state, and a way to send commands. `car::Car` implements it in the app; tests use a fake.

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
    /// Who is driving: "teleop", "nav" or "".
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
}

impl Default for DriveSnapshot {
    fn default() -> Self {
        DriveSnapshot {
            nav_online: false,
            mode: 0,
            route: String::new(),
            recording: false,
            recorded_points: 0,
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
        }
    }
}

pub trait Drive: Send + Sync {
    fn snapshot(&self) -> DriveSnapshot;
    /// Send a robocar-navigator command (`start campus`, `stop`, ...).
    fn command(&self, cmd: &str) -> Result<(), String>;
    /// Engage (true) or release (false) the emergency stop.
    fn set_estop(&self, on: bool) -> Result<(), String>;
    /// Make the camera forget its calibration and learn it again.
    fn recalibrate_camera(&self) -> Result<(), String>;
}
