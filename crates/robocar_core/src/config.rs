//! The car's settings: the `[vesc]`, `[teleop]`, `[safety]`, `[navigator]` and `[lidar]` tables
//! of `robocar.toml` (`[lidar]` is `crate::lidar::LidarConfig`).
//!
//! On the Raspberry Pi these were the ROS parameters of each node
//! (`[nodes.<node>.params]`); the defaults are the values that file shipped with. Keys that
//! only made sense there are gone: device ports, ROS frame names, the joystick's axis and
//! button numbers (Android reports a standard gamepad), the lidar's ROS node (`[lidar]` is new), `use_depth`
//! (there is no stereo depth), `routes_dir` (the app gives it), `publish_odom`/`publish_tf`.
//!
//! The same file holds other parts' tables (`[detector]`, `[audio]`, `[camera]`):
//! [`Config::from_toml`] reads only its own and leaves the rest alone. A key it does not
//! know inside one of its own tables is an error that names the key, so that a typo does
//! not silently leave a safety setting at its default. The exceptions are the keys of
//! [`RETIRED`]: settings the car no longer has, still in the copies of the file on phones
//! (it is copied at the first start and never overwritten), read and ignored.

use serde::{Deserialize, Serialize};

#[derive(Deserialize, Serialize, Clone, Debug, Default)]
#[serde(default, deny_unknown_fields)]
pub struct Config {
    pub vesc: VescConfig,
    pub teleop: TeleopConfig,
    pub safety: SafetyConfig,
    pub navigator: NavConfig,
    /// The optional LD06 lidar (`crate::lidar`).
    pub lidar: crate::lidar::LidarConfig,
}

/// The tables `Config` reads; every other top-level table belongs to somebody else.
const TABLES: [&str; 5] = ["vesc", "teleop", "safety", "navigator", "lidar"];

/// Keys (table, key) that older shipped files have and the car no longer uses. A user's
/// `robocar.toml` is copied from the APK once and kept, so they stay in it: whatever their
/// value, they are ignored (no error, which would put the whole table on its defaults).
/// The Settings page does not show them and drops them from the file when it saves.
pub const RETIRED: [(&str, &str); 1] = [("safety", "impact_accel")];

/// Whether `[table] key` is a retired key ([`RETIRED`]).
pub fn retired(table: &str, key: &str) -> bool {
    RETIRED.contains(&(table, key))
}

impl Config {
    /// Read the car's tables from the text of `robocar.toml`. Missing tables and keys take
    /// their defaults. Any error (in any of the car's tables) is an error: see
    /// [`Config::from_toml_tables`] for the tables that are right despite it.
    pub fn from_toml(text: &str) -> Result<Config, String> {
        let (cfg, errors) = Config::from_toml_tables(text);
        if errors.is_empty() {
            Ok(cfg)
        } else {
            Err(errors.join("; "))
        }
    }

    /// Read each of the car's tables on its own: a table with an error is on its defaults
    /// and its error is in the list; the other tables are as the file says (the README: "A
    /// table with an error runs on its defaults"). Before, one mistake in `[teleop]` also
    /// threw away the `[safety]` settings measured for the car. A file that is not TOML at
    /// all is the defaults and one error.
    pub fn from_toml_tables(text: &str) -> (Config, Vec<String>) {
        let mut cfg = Config::default();
        let doc: toml::Table = match text.parse() {
            Ok(doc) => doc,
            Err(e) => return (cfg, vec![format!("robocar.toml: {}", e.message())]),
        };
        let mut errors = Vec::new();
        for name in TABLES {
            let Some(value) = doc.get(name) else { continue };
            let Some(table) = value.as_table() else {
                errors.push(format!("robocar.toml: [{name}] is not a table"));
                continue;
            };
            let table = &table.iter().filter(|(k, _)| !retired(name, k)).map(|(k, v)| (k.clone(), v.clone())).collect::<toml::Table>();
            let read = match name {
                "vesc" => parse(name, table).map(|t| cfg.vesc = t),
                "teleop" => parse::<TeleopConfig>(name, table).and_then(TeleopConfig::validated).map(|t| cfg.teleop = t),
                "safety" => parse(name, table).map(|t| cfg.safety = t),
                "lidar" => parse::<crate::lidar::LidarConfig>(name, table).and_then(crate::lidar::LidarConfig::validated).map(|t| cfg.lidar = t),
                _ => parse(name, table).map(|t| cfg.navigator = t),
            };
            if let Err(e) = read {
                errors.push(e);
            }
        }
        (cfg, errors)
    }
}

/// One table, with an error that names the key. `nan` is refused: no setting means "not a
/// number", and NaN slips through every comparison (`x.min(NaN)` is `x`), so a NaN limit
/// was no limit. (`inf` is kept: it is as much a number as `1e300`, and the parts using
/// a setting cope with both.) serde's "invalid type: string, expected f64" did not say
/// which of the table's keys it was; the key is found by reading each one alone (every
/// key has a default, so only the wrong one fails).
fn parse<T: serde::de::DeserializeOwned>(name: &str, table: &toml::Table) -> Result<T, String> {
    if let Some((key, _)) = table.iter().find(|(_, v)| has_nan(v)) {
        return Err(format!("robocar.toml [{name}] {key}: nan is not a number"));
    }
    table.clone().try_into().map_err(|e: toml::de::Error| {
        let alone = |k: &String, v: &toml::Value| toml::Table::from_iter([(k.clone(), v.clone())]).try_into::<T>().is_err();
        match table.iter().find(|(k, v)| alone(k, v)) {
            Some((key, _)) if !e.message().contains(key.as_str()) => format!("robocar.toml [{name}] {key}: {}", e.message()),
            _ => format!("robocar.toml [{name}]: {}", e.message()),
        }
    })
}

fn has_nan(v: &toml::Value) -> bool {
    match v {
        toml::Value::Float(f) => f.is_nan(),
        toml::Value::Array(a) => a.iter().any(has_nan),
        toml::Value::Table(t) => t.values().any(has_nan),
        _ => false,
    }
}

/// `[vesc]`: the motor controller and the steering servo.
#[derive(Deserialize, Serialize, Clone, Debug)]
#[serde(default, deny_unknown_fields)]
pub struct VescConfig {
    /// ERPM per m/s. Calibrate for the car.
    pub speed_to_erpm_gain: f64,
    /// ERPM at 0 m/s.
    pub speed_to_erpm_offset: f64,
    /// Servo units per rad of steering (negative: the servo turns the other way).
    pub steering_angle_to_servo_gain: f64,
    /// Servo position for straight ahead.
    pub steering_angle_to_servo_offset: f64,
    pub servo_min: f64,
    pub servo_max: f64,
    /// Speed limit, ERPM.
    pub max_erpm: f64,
    /// Stop the motor (brake) if no command arrives for this long, s. The servo keeps its
    /// position.
    pub cmd_timeout: f64,
    /// Telemetry rate, Hz.
    pub poll_rate: f64,
    /// Front-to-rear axle distance, m: the yaw rate from the steering angle when the phone's
    /// gyroscope is not reporting, and the circle a steering angle asks for.
    pub wheelbase: f64,
    /// Steering by the gyroscope on a route: the servo command is corrected until the car
    /// turns at the yaw rate the asked angle means (`robocar_autonomy::steering`). The
    /// controller's is `[teleop] gyro_steering`.
    pub gyro_steering: bool,
    /// No correction below this speed, m/s (the yaw rate is too small to tell there).
    pub gyro_steering_min_speed: f64,
    /// The correction's integral gain, 1/s (how fast it takes out a steady error).
    pub gyro_steering_gain: f64,
    /// The correction is at most this fraction of half the servo's steering range.
    pub gyro_steering_max: f64,
    /// The correction changes by at most this much, rad/s.
    pub gyro_steering_rate: f64,
    /// Learn the servo's trim from straight driving and keep it across restarts; the
    /// website's "reset steering" forgets it.
    pub learn_trim: bool,
    /// The learnt trim is at most this, rad.
    pub max_trim: f64,
    /// Learn the steering's effective gain (servo, linkage, understeer) from steady turns.
    pub learn_steering_gain: bool,
}

impl Default for VescConfig {
    fn default() -> Self {
        VescConfig {
            speed_to_erpm_gain: 4614.0,
            speed_to_erpm_offset: 0.0,
            steering_angle_to_servo_gain: -1.2135,
            steering_angle_to_servo_offset: 0.5304,
            servo_min: 0.15,
            servo_max: 0.85,
            max_erpm: 20000.0,
            cmd_timeout: 0.5,
            poll_rate: 20.0,
            wheelbase: 0.33,
            gyro_steering: true,
            gyro_steering_min_speed: 0.5,
            gyro_steering_gain: 3.0,
            gyro_steering_max: 0.3,
            gyro_steering_rate: 0.5,
            learn_trim: true,
            max_trim: 0.1,
            learn_steering_gain: true,
        }
    }
}

/// `[teleop]`: driving with the game controller (hold LB; RB for turbo).
#[derive(Deserialize, Serialize, Clone, Debug)]
#[serde(default, deny_unknown_fields)]
pub struct TeleopConfig {
    /// Speed at full stick, m/s.
    pub max_speed: f64,
    /// Speed at full stick with RB held, m/s.
    pub turbo_speed: f64,
    /// Steering angle at full stick, rad.
    pub max_steering: f64,
    pub invert_throttle: bool,
    pub invert_steering: bool,
    /// The controller counts as gone after this long without its state, s.
    pub joy_timeout: f64,
    /// The steering stick within this of the centre (0..1) is centred: straight ahead
    /// (a stick at rest does not sit at exactly 0).
    pub deadzone: f64,
    /// Steering by the gyroscope while driving by controller: the stick asks for a circle
    /// and the car holds it, whatever the servo's trim.
    pub gyro_steering: bool,
    /// With the stick centred and the car driving straight, keep its heading (a side slope,
    /// a crosswind, a bump do not turn it) until the stick moves.
    pub heading_hold: bool,
    /// Driving from the website's drive page (`/drive`, see [`crate::remote`]): hold to
    /// drive, within `max_speed`, `max_steering` and `deadzone`, as with LB held.
    pub web_driving: bool,
    /// The website's driver counts as gone after this long without a command, s (the page
    /// sends 10 a second while held): from `WEB_TIMEOUT_RANGE`, 0.2 to 1.0.
    pub web_timeout: f64,
    /// Turbo (`turbo_speed`) from the website too; else at most `max_speed`.
    pub web_turbo: bool,
}

impl Default for TeleopConfig {
    fn default() -> Self {
        TeleopConfig {
            max_speed: 1.0,
            turbo_speed: 2.0,
            max_steering: 0.4,
            invert_throttle: false,
            invert_steering: false,
            joy_timeout: 0.5,
            deadzone: 0.08,
            gyro_steering: true,
            heading_hold: true,
            web_driving: true,
            web_timeout: 0.4,
            web_turbo: false,
        }
    }
}

/// The bounds of `[teleop] web_timeout`, s: shorter and a Wi-Fi hiccup stops the car;
/// longer and a lost phone keeps it going too long.
pub const WEB_TIMEOUT_RANGE: std::ops::RangeInclusive<f64> = 0.2..=1.0;

impl TeleopConfig {
    /// The table as read, or why it cannot be used (then it runs on its defaults, as any
    /// table with an error).
    pub fn validated(self) -> Result<TeleopConfig, String> {
        if !WEB_TIMEOUT_RANGE.contains(&self.web_timeout) {
            return Err(format!("robocar.toml [teleop] web_timeout: must be from {} to {} s, not {}", WEB_TIMEOUT_RANGE.start(), WEB_TIMEOUT_RANGE.end(), self.web_timeout));
        }
        Ok(self)
    }
}

/// `[safety]`: the governor between every driver and the VESC.
#[derive(Deserialize, Serialize, Clone, Debug)]
#[serde(default, deny_unknown_fields)]
pub struct SafetyConfig {
    /// Car outline relative to the rear axle, m.
    pub half_width: f64,
    /// Clearance kept either side of the car, m.
    pub margin: f64,
    pub front_x: f64,
    pub rear_x: f64,
    pub wheelbase: f64,
    /// The steering angle the servo reaches at full lock, rad (0 = not known).
    pub max_steering: f64,
    /// Distance always kept to obstacles, m.
    pub stop_distance: f64,
    /// Braking deceleration assumed, m/s^2.
    pub decel: f64,
    /// Delay before braking, on top of the age of the camera frame, s.
    pub reaction_time: f64,
    pub max_speed: f64,
    pub max_reverse: f64,
    /// Speed limit while the camera delivers no frames, m/s (0 = do not move).
    pub blind_speed: f64,
    /// Lowest speed the motor controller regulates, m/s: a limit at or below it is a stop.
    pub min_speed: f64,
    /// Stop for a person in the path this close, m.
    pub person_stop_distance: f64,
    /// Stay stopped this long after the person leaves the path, s.
    pub person_hold: f64,
    pub estop_at_start: bool,
    /// The camera counts as not running after this long without a frame, s: `blind_speed`
    /// then applies. (On the Pi: a lidar scan older than this.)
    pub scan_timeout: f64,
    /// A speed command older than this counts as none, s.
    pub cmd_timeout: f64,
    /// Free distance beyond this is reported as this, m.
    pub max_range: f64,
    /// How fast the free distance ahead (and behind) may grow, m/s. The camera misses an
    /// object in a frame now and then (a lidar did not): one frame without it must not
    /// read as an open road and let the car lunge forward. 0 or less: no limit.
    pub free_growth_rate: f64,
    /// Radius given to an object the camera reports, by class, m. The camera reports the
    /// point where the object meets the ground nearest the car; the obstacle is a circle
    /// of this radius around it. Used by the governor and the navigator alike.
    pub person_radius: f64,
    /// Cars, trucks, buses, motorcycles, bicycles.
    pub vehicle_radius: f64,
    /// Traffic cones. (On the Pi: `cone_radius` of the navigator.)
    pub cone_radius: f64,
    /// Everything else the camera names (dogs, stop signs, ...).
    pub other_radius: f64,
    /// Told to drive at `min_speed` or more for this long without the wheels turning: the
    /// car is blocked (a kerb, a wall, too steep) and stops trying, s (twice as long
    /// uphill). 0: off.
    pub stall_time: f64,
    /// In the dark the camera exposes longer and a moving picture smears: the speed is
    /// limited so that something `blur_distance` m away smears by at most `blur_px`
    /// pixels over one exposure, with a camera of `focal_px` pixels per radian (500: 640
    /// pixels over 65°). In daylight (exposures of a few ms) the limit is far above
    /// `max_speed`.
    pub blur_px: f64,
    pub blur_distance: f64,
    pub focal_px: f64,
    /// Added to `reaction_time` at night and when too dark, s: the detector finds people
    /// later in a dark, noisy picture.
    pub night_reaction_time: f64,
    /// The hardest the car can brake on level ground, m/s² (`decel` is the part of it
    /// the governor plans with). Downhill gravity takes g·sin(slope) of it, and the
    /// governor plans with the same share of what is left: on a 10 % slope with 3 m/s²
    /// it plans with two thirds of `decel`, and drives at most `max_speed` times the
    /// square root of that share (the same stopping distance as on the level).
    pub brake_capacity: f64,
    /// Count the part of a turn the camera does not see as free, as before (true), or
    /// not (false, shipped): turning, the speed is limited to what stops within the part
    /// of the circle in the camera's view (about 1.8 m/s at 5° of steering, 0.7 m/s at
    /// 10°, none from 13-15°). The navigator then steers no tighter than leaves
    /// `avoid_min_free` of its circle in view.
    pub blind_turns: bool,
    /// What a person the camera sees is to the car ([`PeopleMode`]): `stop` (shipped).
    pub people: PeopleMode,
    /// What a traffic cone the camera sees is to the car ([`ConeMode`]): `around` (shipped).
    pub cones: ConeMode,
}

/// `[safety] people`: what the car does about a person the camera sees.
#[derive(Deserialize, Serialize, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum PeopleMode {
    /// As always: stop for a person in the path within `person_stop_distance`, and stay
    /// stopped for `person_hold` after they leave (and while the camera cannot confirm
    /// it). A person is also an obstacle like any other.
    #[default]
    Stop,
    /// No stop at `person_stop_distance`: on a route the navigator goes around a person
    /// (with `[navigator] avoid_person_margin` more room than for anything else), and
    /// waits instead once a person has stepped into its way too often. By hand, as
    /// `Obstacle`. The governor still brakes before contact, at `stop_distance`.
    Around,
    /// No stop at `person_stop_distance`: a person is only an obstacle, a disc of
    /// `person_radius` the governor stops `stop_distance` short of. Routes wait behind a
    /// person (no detour).
    Obstacle,
    /// People are dropped: no stop, no braking, no detour. The car drives into them.
    Ignore,
}

/// `[safety] cones`: what the car does about a traffic cone the camera sees (the model's
/// class and the colour detector's alike).
#[derive(Deserialize, Serialize, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum ConeMode {
    /// As always: an obstacle the governor brakes for, and on a route the navigator goes
    /// around it.
    #[default]
    Around,
    /// An obstacle the governor brakes for; a route waits behind it (no detour).
    Obstacle,
    /// Cones are dropped: no braking, no detour. The car drives into them.
    Ignore,
}

impl PeopleMode {
    /// The word in `robocar.toml`.
    pub fn name(self) -> &'static str {
        match self {
            PeopleMode::Stop => "stop",
            PeopleMode::Around => "around",
            PeopleMode::Obstacle => "obstacle",
            PeopleMode::Ignore => "ignore",
        }
    }
}

impl ConeMode {
    /// The word in `robocar.toml`.
    pub fn name(self) -> &'static str {
        match self {
            ConeMode::Around => "around",
            ConeMode::Obstacle => "obstacle",
            ConeMode::Ignore => "ignore",
        }
    }
}

impl SafetyConfig {
    /// The protections these settings switch off, one line each, for the screen, the
    /// website and `/api/status` (empty with the shipped settings). A traffic cone that is
    /// braked for but not driven around (`cones = "obstacle"`) takes nothing away.
    pub fn protections_off(&self) -> Vec<&'static str> {
        let mut out = Vec::new();
        match self.people {
            PeopleMode::Stop => {}
            PeopleMode::Around => out.push("NOT stopping for people: going around them on routes, only braking before contact"),
            PeopleMode::Obstacle => out.push("NOT stopping for people: only braking before contact"),
            PeopleMode::Ignore => out.push("IGNORING people: the car drives into them"),
        }
        if self.cones == ConeMode::Ignore {
            out.push("IGNORING traffic cones: the car drives into them");
        }
        out
    }

    /// Whether objects of `class` are dropped from the safety governor and the navigator.
    pub fn ignores(&self, class: &str) -> bool {
        match crate::obstacles::Class::of(class) {
            crate::obstacles::Class::Person => self.people == PeopleMode::Ignore,
            crate::obstacles::Class::Cone => self.cones == ConeMode::Ignore,
            _ => false,
        }
    }
}

impl Default for SafetyConfig {
    fn default() -> Self {
        SafetyConfig {
            half_width: 0.15,
            margin: 0.10,
            front_x: 0.45,
            rear_x: 0.10,
            wheelbase: 0.33,
            max_steering: 0.26,
            stop_distance: 0.35,
            decel: 1.0,
            reaction_time: 0.5,
            max_speed: 2.0,
            max_reverse: 1.0,
            blind_speed: 0.0,
            min_speed: 0.2,
            person_stop_distance: 3.0,
            person_hold: 1.0,
            estop_at_start: false,
            scan_timeout: 0.5,
            cmd_timeout: 0.5,
            max_range: 10.0,
            free_growth_rate: 2.0,
            person_radius: 0.3,
            vehicle_radius: 1.0,
            cone_radius: 0.2,
            other_radius: 0.3,
            stall_time: 2.0,
            blur_px: 4.0,
            blur_distance: 4.0,
            focal_px: 500.0,
            night_reaction_time: 0.3,
            brake_capacity: 3.0,
            blind_turns: false,
            people: PeopleMode::Stop,
            cones: ConeMode::Around,
        }
    }
}

/// `[navigator]`: driving GPS routes.
#[derive(Deserialize, Serialize, Clone, Debug)]
#[serde(default, deny_unknown_fields)]
pub struct NavConfig {
    /// Route to load at start (not started until 'start'); "" = none.
    pub route: String,
    pub cruise_speed: f64,
    pub min_speed: f64,
    pub wheelbase: f64,
    /// Steering limit, rad: what the servo reaches at full lock.
    pub max_steering: f64,
    pub lookahead_min: f64,
    pub lookahead_gain: f64,
    pub lookahead_max: f64,
    /// Arrived within this distance of the end, m.
    pub goal_tolerance: f64,
    /// Deceleration when arriving, m/s^2.
    pub decel: f64,
    /// Speed limit in turns, m/s^2.
    pub max_lateral_accel: f64,
    /// A fix older than this counts as lost, s.
    pub fix_timeout: f64,
    /// Speed while driving straight to find the heading, m/s.
    pub acquire_speed: f64,
    /// The GPS course is used above this speed, m/s.
    pub heading_min_speed: f64,
    /// The phone's GPS error that wanders slowly: its size (1 sigma per axis, m) and how
    /// long it takes to change, s. The estimator follows the GPS no faster than this.
    pub gps_bias: f64,
    pub gps_bias_time: f64,
    /// A route waits ("waiting for GPS: ±N m") while the position is worse than this
    /// (68 %, m, like the phone's own accuracy) and goes on by itself when it is better.
    pub max_position_error: f64,
    /// 'start' and 'goto' wait for this many good fixes in a row.
    pub settle_fixes: u32,
    /// Seconds of fixes that agree with each other and not with the estimate before the
    /// estimate is moved to them (shorter runs are multipath and not used).
    pub reacquire_time: f64,
    /// Use the compass for the heading.
    pub compass: bool,
    /// A heading this good (1 sigma, degrees) at 'start' needs no straight drive to find
    /// it: from the compass, or from driving before.
    pub start_heading_error: f64,
    /// Refuse routes and points further away than this, m.
    pub max_route_distance: f64,
    /// Pause when this much further from the route than the nearest since the start, m (0: never).
    pub off_route_distance: f64,
    /// Hold a route while the camera's model is not looking for people.
    pub require_people_check: bool,
    /// Start going around obstacles this close on the path, m.
    pub avoid_distance: f64,
    pub avoid_speed: f64,
    /// A detour goes no further from the route than this, m (by GPS).
    pub avoid_max_offset: f64,
    pub avoid_horizon: f64,
    pub avoid_min_free: f64,
    /// Spacing of recorded waypoints, m.
    pub record_spacing: f64,
    pub half_width: f64,
    /// Something within this of the car's side counts as in the way of the route, m.
    pub margin: f64,
    /// Clearance kept either side on the way around an obstacle, m.
    pub avoid_margin: f64,
    /// Kept from a person on the way around them (`[safety] people = "around"`) on top of
    /// `avoid_margin`, m.
    pub avoid_person_margin: f64,
    pub front_x: f64,
    pub rear_x: f64,
}

impl Default for NavConfig {
    fn default() -> Self {
        NavConfig {
            route: String::new(),
            cruise_speed: 1.2,
            min_speed: 0.4,
            wheelbase: 0.33,
            max_steering: 0.26,
            lookahead_min: 2.0,
            lookahead_gain: 1.0,
            lookahead_max: 6.0,
            goal_tolerance: 2.0,
            decel: 0.8,
            max_lateral_accel: 1.5,
            fix_timeout: 3.0,
            acquire_speed: 0.7,
            heading_min_speed: 0.5,
            gps_bias: 2.0,
            gps_bias_time: 45.0,
            max_position_error: 6.0,
            settle_fixes: 3,
            reacquire_time: 8.0,
            compass: true,
            start_heading_error: 15.0,
            max_route_distance: 500.0,
            off_route_distance: 10.0,
            require_people_check: true,
            avoid_distance: 2.0,
            avoid_speed: 0.6,
            avoid_max_offset: 2.5,
            avoid_horizon: 4.0,
            avoid_min_free: 1.0,
            record_spacing: 2.0,
            half_width: 0.15,
            margin: 0.15,
            avoid_margin: 0.30,
            avoid_person_margin: 0.30,
            front_x: 0.45,
            rear_x: 0.10,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_its_own_tables_and_leaves_the_others() {
        let text = r#"
            [vesc]
            speed_to_erpm_gain = 5000.0
            [safety]
            decel = 1.5
            cone_radius = 0.25
            [navigator]
            route = "campus"
            require_people_check = false
            [detector]
            conf = 0.4
            whatever = "the detector's business"
            [audio]
            volume = 0.3
            [camera]
            width = 640
        "#;
        let c = Config::from_toml(text).unwrap();
        assert_eq!(c.vesc.speed_to_erpm_gain, 5000.0);
        assert_eq!(c.vesc.max_erpm, 20000.0);
        assert_eq!((c.safety.decel, c.safety.cone_radius, c.safety.stop_distance), (1.5, 0.25, 0.35));
        assert_eq!(c.navigator.route, "campus");
        assert!(!c.navigator.require_people_check);
        assert_eq!(c.teleop.turbo_speed, 2.0);
        let empty = Config::from_toml("").unwrap();
        assert_eq!(empty.safety.blind_speed, 0.0);
    }

    #[test]
    fn an_unknown_key_in_its_own_tables_is_named() {
        let e = Config::from_toml("[safety]\nstop_distanse = 0.5\n").unwrap_err();
        assert!(e.contains("[safety]") && e.contains("stop_distanse"), "{e}");
        let e = Config::from_toml("[teleop]\naxis_throttle = 1\n").unwrap_err();
        assert!(e.contains("axis_throttle"), "{e}");
        let e = Config::from_toml("[vesc]\ncmd_timeout = \"soon\"\n").unwrap_err();
        assert!(e.contains("[vesc]"), "{e}");
        assert!(Config::from_toml("vesc = 3").unwrap_err().contains("not a table"));
        assert!(Config::from_toml("[vesc").is_err());
        // A wrong type names its key, among the right ones.
        let e = Config::from_toml("[navigator]\ncruise_speed = 1.0\nfix_timeout = \"soon\"\ngoal_tolerance = 2.0\n").unwrap_err();
        assert!(e.contains("[navigator] fix_timeout"), "{e}");
        let e = Config::from_toml("[navigator]\nfix_timeout = nan\n").unwrap_err();
        assert!(e.contains("fix_timeout") && e.contains("nan"), "{e}");
        assert!(Config::from_toml("[navigator]\nmax_route_distance = inf\n").is_ok());
    }

    #[test]
    fn a_table_with_an_error_alone_is_on_its_defaults() {
        let (c, errors) = Config::from_toml_tables("[safety]\ndecel = 1.5\n[teleop]\nmax_sped = 2.0\n[navigator]\ncruise_speed = nan\n[vesc]\nmax_erpm = 1000.0\n");
        assert_eq!(errors.len(), 2, "{errors:?}");
        assert!(errors[0].contains("[teleop]") && errors[0].contains("max_sped"), "{errors:?}");
        assert!(errors[1].contains("[navigator] cruise_speed"), "{errors:?}");
        assert_eq!((c.safety.decel, c.vesc.max_erpm), (1.5, 1000.0));
        assert_eq!((c.teleop.max_speed, c.navigator.cruise_speed), (TeleopConfig::default().max_speed, NavConfig::default().cruise_speed));
        let (c, errors) = Config::from_toml_tables("[vesc\n");
        assert_eq!(errors.len(), 1);
        assert_eq!(c.safety.decel, SafetyConfig::default().decel);
        // from_toml still refuses the file, with every table's error.
        let e = Config::from_toml("[teleop]\nmax_sped = 2.0\n[navigator]\ncruise_speed = nan\n").unwrap_err();
        assert!(e.contains("max_sped") && e.contains("cruise_speed"), "{e}");
    }

    /// `[safety] people` and `cones`: their words, the shipped ones when absent, and any
    /// other word (or type) refused with an error that names the key.
    #[test]
    fn people_and_cones_take_their_words_only() {
        let d = SafetyConfig::default();
        assert_eq!((d.people, d.cones), (PeopleMode::Stop, ConeMode::Around));
        assert!(d.protections_off().is_empty());
        for (word, mode) in [("stop", PeopleMode::Stop), ("around", PeopleMode::Around), ("obstacle", PeopleMode::Obstacle), ("ignore", PeopleMode::Ignore)] {
            let c = Config::from_toml(&format!("[safety]\npeople = \"{word}\"\n")).unwrap();
            assert_eq!((c.safety.people, c.safety.people.name()), (mode, word));
        }
        for (word, mode) in [("around", ConeMode::Around), ("obstacle", ConeMode::Obstacle), ("ignore", ConeMode::Ignore)] {
            let c = Config::from_toml(&format!("[safety]\ncones = \"{word}\"\n")).unwrap();
            assert_eq!((c.safety.cones, c.safety.cones.name()), (mode, word));
        }
        for (key, value) in [("people", "\"walk\""), ("people", "\"Stop\""), ("people", "\"\""), ("people", "true"), ("cones", "\"stop\""), ("cones", "\"avoid\""), ("cones", "0")] {
            let e = Config::from_toml(&format!("[safety]\ndecel = 1.5\n{key} = {value}\n")).unwrap_err();
            assert!(e.contains(&format!("[safety] {key}")), "{key} = {value}: {e}");
            // The rest of the table runs on its defaults, as for any error (see above).
            let (c, _) = Config::from_toml_tables(&format!("[safety]\ndecel = 1.5\n{key} = {value}\n"));
            assert_eq!((c.safety.people, c.safety.cones, c.safety.decel), (PeopleMode::Stop, ConeMode::Around, d.decel));
        }
        // What is off, said on the screen and the website.
        let off = |people, cones| SafetyConfig { people, cones, ..SafetyConfig::default() }.protections_off();
        assert_eq!(off(PeopleMode::Stop, ConeMode::Obstacle), Vec::<&str>::new(), "a cone waited behind is still braked for");
        assert_eq!(off(PeopleMode::Obstacle, ConeMode::Around), ["NOT stopping for people: only braking before contact"]);
        assert_eq!(off(PeopleMode::Around, ConeMode::Ignore).len(), 2);
        assert!(off(PeopleMode::Ignore, ConeMode::Ignore).iter().all(|l| l.starts_with("IGNORING")));
        let ignoring = SafetyConfig { people: PeopleMode::Ignore, cones: ConeMode::Ignore, ..SafetyConfig::default() };
        assert!(ignoring.ignores("person") && ignoring.ignores("traffic cone") && ignoring.ignores("cone") && !ignoring.ignores("car") && !ignoring.ignores("dog"));
        assert!(!SafetyConfig { people: PeopleMode::Obstacle, ..SafetyConfig::default() }.ignores("person"));
    }

    /// A phone's own robocar.toml, copied from an older APK, still has `[safety]
    /// impact_accel`: it loads without an error whatever its value, and the other
    /// `[safety]` values in it are kept (an error would have put the table on its defaults).
    #[test]
    fn an_old_file_with_a_retired_key_loads_and_keeps_its_table() {
        for value in ["8.0", "0", "12", "nan", "\"off\""] {
            let text = format!("[safety]\ndecel = 1.5\nmax_speed = 1.2\nimpact_accel = {value}\nstall_time = 3.0\n");
            let (c, errors) = Config::from_toml_tables(&text);
            assert_eq!(errors, Vec::<String>::new(), "impact_accel = {value}");
            assert_eq!((c.safety.decel, c.safety.max_speed, c.safety.stall_time), (1.5, 1.2, 3.0), "impact_accel = {value}");
            assert!(Config::from_toml(&text).is_ok());
        }
        assert!(retired("safety", "impact_accel") && !retired("teleop", "impact_accel") && !retired("safety", "stall_time"));
        // Only where it was: elsewhere it is an unknown key like any other.
        assert!(Config::from_toml("[navigator]\nimpact_accel = 8.0\n").unwrap_err().contains("impact_accel"));
        // Nothing writes it back.
        assert!(!toml::to_string(&Config::default()).unwrap().contains("impact_accel"));
    }
}
