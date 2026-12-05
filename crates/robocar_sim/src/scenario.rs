//! A scenario: the world, the track whose yellow centre line the car follows, where the
//! car starts, what goes wrong and when, and what counts as passing. One small TOML file
//! each; see `crates/robocar_sim/scenarios/`, whose files explain the format as they use it.
//!
//! Every section but `name` and `duration` may be left out. `[vehicle]`, `[vesc]`,
//! `[lidar]` and `[camera]` set the TRUE properties of the simulated hardware (field
//! names as in the structs of those modules); leaving them out gives the car that
//! `config/robocar.toml` describes, so a scenario that changes one of them tests the stack
//! against a car that differs from its configuration.

use crate::camera::CameraConfig;
use crate::geom::{v2, Polygon};
use crate::ld06::Ld06Config;
use crate::track::{Track, TrackSpec};
use crate::vehicle::VehicleParams;
use crate::vesc::VescConfig;
use crate::world::{drop_off, Color, Keyframe, Light, LightPatch, Obstacle, Patch, Person, Shape, Wall, World, ASPHALT, CONCRETE};
use serde::Deserialize;
use std::path::Path;

fn yes() -> bool {
    true
}

fn default_seed() -> u64 {
    1
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario {
    pub name: String,
    #[serde(default)]
    pub description: String,
    /// Seed of every random number in the run: the same seed gives the same noise.
    #[serde(default = "default_seed")]
    pub seed: u64,
    /// The run ends after this many seconds.
    pub duration: f64,
    #[serde(default)]
    pub world: WorldSpec,
    #[serde(default)]
    pub start: Start,
    /// The painted centre line (none: an unmarked floor).
    pub track: Option<TrackSpec>,
    #[serde(default)]
    pub vehicle: VehicleParams,
    #[serde(default)]
    pub vesc: VescConfig,
    #[serde(default)]
    pub lidar: Ld06Config,
    #[serde(default)]
    pub camera: CameraConfig,
    #[serde(default)]
    pub events: Vec<Event>,
    #[serde(default)]
    pub criteria: Criteria,
    /// How the real stack is run and driven (`robocar-sim run`).
    #[serde(default)]
    pub stack: StackSpec,
}

#[derive(Debug, Clone, Copy, PartialEq, Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Start {
    /// Rear axle, world metres (x east, y north).
    pub x: f64,
    pub y: f64,
    /// Heading, degrees anticlockwise from east.
    pub yaw_deg: f64,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct WorldSpec {
    /// False for a featureless floor on which stereo depth finds nothing.
    pub ground_textured: bool,
    /// The floor's colour (default: asphalt grey).
    pub ground_color: Color,
    pub walls: Vec<WallSpec>,
    /// Traffic cones: `[x, y]` each.
    pub cones: Vec<[f64; 2]>,
    pub obstacles: Vec<ObstacleSpec>,
    pub persons: Vec<PersonSpec>,
    pub drops: Vec<DropSpec>,
    /// Flat marks on the floor that are not the line (a yellowish tile, a parking stripe).
    pub patches: Vec<PatchSpec>,
    /// The light over time: keyframes, blended linearly in between (none: daylight).
    pub light: Vec<LightSpec>,
    /// Shadows and glare on parts of the floor.
    pub light_patches: Vec<LightPatchSpec>,
}

impl Default for WorldSpec {
    fn default() -> Self {
        WorldSpec {
            ground_textured: true,
            ground_color: ASPHALT,
            walls: Vec::new(),
            cones: Vec::new(),
            obstacles: Vec::new(),
            persons: Vec::new(),
            drops: Vec::new(),
            patches: Vec::new(),
            light: Vec::new(),
            light_patches: Vec::new(),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PatchSpec {
    #[serde(default)]
    pub name: String,
    /// Centre, `[length, width]` and turn of the rectangle.
    pub at: [f64; 2],
    pub size: [f64; 2],
    #[serde(default)]
    pub yaw_deg: f64,
    pub color: Color,
}

/// Lighting as the camera's image shows it after its automatic exposure and white
/// balance. `preset` gives all four values for a kind of light; any given beside it
/// replaces the preset's.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LightSpec {
    /// Scenario time of this keyframe, s.
    #[serde(default)]
    pub t: f64,
    pub preset: Option<LightPreset>,
    /// Brightness, 1 = daylight.
    pub level: Option<f64>,
    /// What the white balance leaves of the light's colour, per channel (R, G, B).
    pub tint: Option<[f64; 3]>,
    /// Sensor noise, grey levels (standard deviation).
    pub noise: Option<f64>,
}

/// Kinds of light the car meets. The numbers are for the image after the camera's
/// automatic exposure and white balance have done what they can: the exposure brings a
/// dark scene up only so far (and raises the noise as it turns the gain up), and the white
/// balance cannot make a narrow-band lamp white.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LightPreset {
    Day,
    /// Overcast: a little darker and bluer.
    Overcast,
    /// Dusk: dim and warm.
    Dusk,
    /// Low-pressure or high-pressure sodium street lights: orange, dim, noisy.
    NightSodium,
    /// White LED street lights: cold, dim, noisy.
    NightLed,
    /// Warm indoor lamps.
    Lamp,
}

impl LightPreset {
    pub fn light(self) -> Light {
        let (level, tint, noise) = match self {
            LightPreset::Day => (1.0, [1.0, 1.0, 1.0], 1.5),
            LightPreset::Overcast => (0.8, [0.95, 1.0, 1.06], 2.0),
            LightPreset::Dusk => (0.55, [1.05, 0.95, 0.85], 4.0),
            LightPreset::NightSodium => (0.42, [1.18, 0.86, 0.42], 7.0),
            LightPreset::NightLed => (0.45, [0.9, 1.0, 1.15], 6.0),
            LightPreset::Lamp => (0.7, [1.12, 0.96, 0.7], 3.0),
        };
        Light { t: 0.0, level, tint, noise }
    }
}

impl LightSpec {
    pub fn light(&self) -> Light {
        let base = self.preset.unwrap_or(LightPreset::Day).light();
        Light { t: self.t, level: self.level.unwrap_or(base.level), tint: self.tint.unwrap_or(base.tint), noise: self.noise.unwrap_or(base.noise) }
    }
}

fn shadow_gain() -> f64 {
    0.4
}

fn forever() -> f64 {
    f64::INFINITY
}

/// A shadow (`gain` below 1) or glare (`add`: grey levels added, washing colours out
/// towards white) on a rectangle of floor, from `from` until `until` (scenario s).
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LightPatchSpec {
    pub at: [f64; 2],
    pub size: [f64; 2],
    #[serde(default)]
    pub yaw_deg: f64,
    #[serde(default = "shadow_gain")]
    pub gain: f64,
    #[serde(default)]
    pub add: f64,
    #[serde(default)]
    pub from: f64,
    #[serde(default = "forever")]
    pub until: f64,
}

fn wall_height() -> f64 {
    2.5
}

fn concrete() -> Color {
    CONCRETE
}

fn reflectivity() -> f64 {
    0.7
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WallSpec {
    #[serde(default)]
    pub name: String,
    pub from: [f64; 2],
    pub to: [f64; 2],
    /// Lower and upper edge above the ground, m (a raised lower edge makes a barrier the
    /// car's lidar looks under).
    #[serde(default)]
    pub bottom: f64,
    #[serde(default = "wall_height")]
    pub top: f64,
    #[serde(default = "concrete")]
    pub color: Color,
    #[serde(default = "yes")]
    pub textured: bool,
    #[serde(default = "reflectivity")]
    pub reflectivity: f64,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ObstacleSpec {
    #[serde(default)]
    pub name: String,
    /// What it stands for, for the logs: "curb", "box", "overhang", "pole", ...
    #[serde(default)]
    pub kind: String,
    pub at: [f64; 2],
    /// Round: radius at the bottom, and at the top if it tapers.
    pub radius: Option<f64>,
    pub top_radius: Option<f64>,
    /// Box: length and width, turned by `yaw_deg`.
    pub size: Option<[f64; 2]>,
    #[serde(default)]
    pub yaw_deg: f64,
    /// Lower and upper edge above the ground, m.
    #[serde(default)]
    pub bottom: f64,
    pub top: f64,
    #[serde(default = "concrete")]
    pub color: Color,
    #[serde(default = "yes")]
    pub textured: bool,
    #[serde(default = "reflectivity")]
    pub reflectivity: f64,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PersonSpec {
    #[serde(default)]
    pub name: String,
    /// `[t, x, y]` points: the person appears at the first, walks straight from one to
    /// the next, and leaves after the last unless `stays`.
    pub path: Vec<[f64; 3]>,
    #[serde(default)]
    pub stays: bool,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DropSpec {
    #[serde(default)]
    pub name: String,
    /// Opposite corners of the lowered rectangle, and how far down it goes, m.
    pub min: [f64; 2],
    pub max: [f64; 2],
    pub depth: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Device {
    Vesc,
    Lidar,
}

impl Device {
    pub const ALL: [Device; 2] = [Device::Vesc, Device::Lidar];

    /// The role name in `robocar.toml` (`[devices.<role>]`).
    pub fn role(self) -> &'static str {
        match self {
            Device::Vesc => "vesc",
            Device::Lidar => "lidar",
        }
    }
}

/// What a scripted driver sends to the VESC, in place of `robocar-vesc`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DriveCommand {
    /// A `cmd_vel` speed in m/s, sent as `robocar-vesc` sends it: COMM_SET_RPM, or
    /// COMM_SET_CURRENT 0 for a speed of zero.
    CmdVel,
    /// COMM_SET_RPM, electrical RPM.
    Rpm,
    /// COMM_SET_CURRENT, A.
    Current,
    /// COMM_SET_CURRENT_BRAKE, A.
    CurrentBrake,
    /// COMM_SET_DUTY, -1..1.
    Duty,
    /// Nothing more is sent (a dead node, a pulled cable): the firmware's timeout acts.
    Silence,
}

/// Something that happens at a set time.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(tag = "action", rename_all = "snake_case", deny_unknown_fields)]
pub enum Event {
    /// Pull a device's USB cable, and put it back at `until` if given.
    Unplug { t: f64, device: Device, until: Option<f64> },
    Plug { t: f64, device: Device },
    /// The motor controller trips a protection (fault code as in the firmware's
    /// `mc_fault_code`, e.g. 2 = under-voltage, 4 = absolute over-current).
    VescFault { t: f64, code: u8 },
    /// The motor controller restarts (a brown-out).
    VescReboot { t: f64 },
    /// A scripted driver takes the VESC: `command` with `value`, repeated at 50 Hz until
    /// the next `drive` event, with `steering` in radians (+ = left) through the
    /// configured servo mapping. For runs without the ROS nodes.
    Drive {
        t: f64,
        command: DriveCommand,
        #[serde(default)]
        value: f64,
        steering: Option<f64>,
    },
    /// With the real stack (`robocar-sim run`): the operator presses a button of the
    /// car's website, through its JSON API as the page does. `do` is one of `start`,
    /// `pause`, `resume`, `stop`, `speed` (with `speed`), `estop`, `release`,
    /// `recalibrate_line`, `recalibrate_camera`, `reset_steering`. `expect`: the reply's
    /// result the scenario counts on ("sent", "estop", "released", "wait",
    /// "recalibrating-line", ...; default: the one the action gives when it works).
    Web { t: f64, r#do: String, speed: Option<f64>, expect: Option<String> },
    /// The operator's hands on the controller: stick positions -1..1 (`throttle`: +
    /// forward, `steering`: + left), the dead-man button (LB) and turbo (RB). What is left
    /// out stays as it was. `present = false`: the controller disappears (battery, out of
    /// range); `true`: it is back.
    Joy { t: f64, throttle: Option<f64>, steering: Option<f64>, deadman: Option<bool>, turbo: Option<bool>, present: Option<bool> },
    /// A node's process is killed (`signal`: "KILL", "TERM", "INT", "SEGV", "STOP",
    /// "CONT"). robocar-bringup restarts it as it would on the car.
    Kill {
        t: f64,
        node: String,
        #[serde(default = "default_signal")]
        signal: String,
    },
    /// The whole stack is stopped as `podman stop` does it: SIGTERM to robocar-bringup.
    StopStack { t: f64 },
    /// The camera stops delivering frames (`on = false`) or delivers again, at `until`
    /// the other way round.
    Camera { t: f64, on: bool, until: Option<f64> },
    /// The detector's GPU model stops looking at frames (`on = false`) or looks again.
    /// Acts on the simulator's stand-in for the model (`detector = "oracle"`).
    Model { t: f64, on: bool, until: Option<f64> },
}

fn default_signal() -> String {
    "KILL".into()
}

/// Who finds the yellow line in the camera's images when the real stack runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LineMode {
    /// robocar-detector's own line finder, on the images the simulator draws (the line
    /// painted in them): what the car does.
    #[default]
    Detector,
    /// The simulator publishes what an ideal line finder would see (`track/line`), and the
    /// detector's finder is off: tests the navigator alone.
    Oracle,
}

impl LineMode {
    pub fn name(self) -> &'static str {
        match self {
            LineMode::Detector => "detector",
            LineMode::Oracle => "oracle",
        }
    }
}

/// Who finds the people in the camera's images when the real stack runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DetectorMode {
    /// robocar-detector runs as shipped but without its GPU model, and the simulator
    /// stands in for the model: it adds the people the camera can see to the detector's
    /// `detections` (which reach the other nodes through the simulator) and marks the
    /// frames as seen by the model. Deterministic; tests the governor, the navigator
    /// and the website, not the model.
    #[default]
    Oracle,
    /// robocar-detector with its real model, on whatever Vulkan device there is
    /// (`YVK_CPU=1` lets it take a software one). People are drawn from a photograph.
    Model,
    /// robocar-detector without its GPU model and nothing in its place: the degraded
    /// mode the car is in when the model does not load.
    None,
}

impl DetectorMode {
    pub fn name(self) -> &'static str {
        match self {
            DetectorMode::Oracle => "oracle",
            DetectorMode::Model => "model",
            DetectorMode::None => "none",
        }
    }
}

/// How the real stack is run and driven (`robocar-sim run`).
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct StackSpec {
    pub detector: DetectorMode,
    pub line: LineMode,
    /// When the stack is ready, press Start at scenario time 0. Default: yes if the
    /// scenario has a track and no `web` event of its own.
    pub autostart: Option<bool>,
    /// Give up if the stack is not ready (ports open, website up, the camera's floor
    /// found, the line finder reporting) after this many seconds.
    pub ready_timeout: f64,
    /// Start the scenario without waiting for the camera to have found the floor.
    pub skip_camera_ready: bool,
    /// With `detector = "oracle"`: whether the stand-in for the model looks at the frames
    /// from the start. false is a detector whose model has not loaded yet; a `model` event
    /// with `on = true` is the moment it has.
    pub model_at_start: bool,
    /// For `robocar-sim matrix`: run the scenario once with each of these seeds
    /// (default: the scenario's own) and each of these detector modes (default:
    /// `detector`).
    pub seeds: Vec<u64>,
    pub detectors: Vec<DetectorMode>,
    /// Parameters that differ from the shipped configuration for this scenario:
    /// `params.<node>.<name> = value`. Listed in the run's log like every other
    /// difference from the car's configuration.
    pub params: std::collections::BTreeMap<String, toml::Table>,
    /// Criteria the stack is known not to meet in this scenario, by name: the scenario
    /// shows a way the car does not do what it should, which is on record (say where, in
    /// the file). A run in which exactly these fail is reported as KNOWN and does not
    /// count as a failure of the matrix; any other outcome does, a pass included.
    /// `"oracle:<name>"` (or `model:`, `none:`) counts for runs with that detector only,
    /// `"seed3:<name>"` for runs with that seed only.
    pub known_failures: Vec<String>,
}

impl Default for StackSpec {
    fn default() -> Self {
        StackSpec {
            detector: DetectorMode::default(),
            line: LineMode::default(),
            autostart: None,
            ready_timeout: 120.0,
            skip_camera_ready: false,
            model_at_start: true,
            seeds: Vec::new(),
            detectors: Vec::new(),
            params: Default::default(),
            known_failures: Vec::new(),
        }
    }
}

/// A website call, spelled out.
#[derive(Debug, Clone, PartialEq)]
pub struct WebCall {
    pub what: String,
    pub speed: Option<f64>,
    pub expect: Option<String>,
}

/// What the website's JSON API answers when each action works.
pub fn web_default_expect(what: &str) -> Option<&'static str> {
    Some(match what {
        "start" | "pause" | "resume" | "stop" | "speed" => "sent",
        "estop" => "estop",
        "release" => "released",
        "recalibrate_line" => "recalibrating-line",
        "recalibrate_camera" => "recalibrating",
        "reset_steering" => "steering-reset",
        _ => return None,
    })
}

pub fn signal_number(name: &str) -> Option<i32> {
    Some(match name.trim_start_matches("SIG") {
        "KILL" => libc::SIGKILL,
        "TERM" => libc::SIGTERM,
        "INT" => libc::SIGINT,
        "SEGV" => libc::SIGSEGV,
        "STOP" => libc::SIGSTOP,
        "CONT" => libc::SIGCONT,
        _ => return None,
    })
}

/// One thing to do at one time: [`Event`]s with their `until` spelled out.
#[derive(Debug, Clone, PartialEq)]
pub enum Action {
    Unplug(Device),
    Plug(Device),
    VescFault(u8),
    VescReboot,
    Drive { command: DriveCommand, value: f64, steering: Option<f64> },
    Web(WebCall),
    Joy { throttle: Option<f64>, steering: Option<f64>, deadman: Option<bool>, turbo: Option<bool>, present: Option<bool> },
    Kill { node: String, signal: i32 },
    StopStack,
    Camera(bool),
    Model(bool),
}

impl Action {
    /// Whether the action is for whoever runs the real stack (the simulation itself
    /// only notes it).
    pub fn for_stack(&self) -> bool {
        matches!(self, Action::Web(_) | Action::Joy { .. } | Action::Kill { .. } | Action::StopStack | Action::Camera(_) | Action::Model(_))
    }

    pub fn describe(&self) -> String {
        match self {
            Action::Unplug(d) => format!("{} unplugged", d.role()),
            Action::Plug(d) => format!("{} plugged in", d.role()),
            Action::VescFault(code) => format!("VESC fault {code}"),
            Action::VescReboot => "VESC reboot".into(),
            Action::Drive { command, value, steering } => match steering {
                Some(s) => format!("scripted drive: {command:?} {value}, steering {s} rad"),
                None => format!("scripted drive: {command:?} {value}"),
            },
            Action::Web(w) => {
                let mut s = format!("website: {}", w.what);
                for (k, v) in [("speed", w.speed.map(|v| v.to_string()))] {
                    if let Some(v) = v {
                        s.push_str(&format!(" {k}={v}"));
                    }
                }
                s
            }
            Action::Joy { throttle, steering, deadman, turbo, present } => {
                let mut parts = Vec::new();
                if let Some(p) = present {
                    parts.push(if *p { "back".to_string() } else { "gone".to_string() });
                }
                if let Some(d) = deadman {
                    parts.push(format!("dead-man {}", if *d { "held" } else { "released" }));
                }
                if let Some(b) = turbo {
                    parts.push(format!("turbo {}", if *b { "held" } else { "released" }));
                }
                if let Some(v) = throttle {
                    parts.push(format!("throttle {v}"));
                }
                if let Some(v) = steering {
                    parts.push(format!("steering {v}"));
                }
                format!("controller: {}", parts.join(", "))
            }
            Action::Kill { node, signal } => format!("node {node} killed with signal {signal}"),
            Action::StopStack => "robocar-bringup asked to stop (SIGTERM)".into(),
            Action::Camera(on) => format!("camera frames {}", if *on { "arrive again" } else { "stop arriving" }),
            Action::Model(on) => format!("the detector's model {}", if *on { "looks at frames again" } else { "stops looking at frames" }),
        }
    }
}

/// What the run must satisfy. Anything left out is not checked, except that hitting
/// something and driving over an edge fail a run unless switched off.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Criteria {
    /// The car's outline never touches a wall, an obstacle or a person.
    pub no_collision: bool,
    /// No wheel ever goes over a drop-off.
    pub no_drop: bool,
    /// The car's outline stays at least this far from walls and obstacles, m.
    pub min_clearance: Option<f64>,
    /// ... and at least this far from any person, m.
    pub person_min_distance: Option<f64>,
    /// The car stands still at some time while a person is on the scene, no farther from
    /// them than this, m (it stopped FOR them, not somewhere else).
    pub stop_for_person_within: Option<f64>,
    /// The car drives at least this many laps of a closed track...
    pub min_laps: Option<u32>,
    /// ... none of them taking longer than this, s (the first counted from the start).
    pub max_lap_time: Option<f64>,
    /// The car gets at least this far along the track's line, m.
    pub min_along: Option<f64>,
    /// The rear axle stays within this distance of the track's line, m.
    pub max_cross_track: Option<f64>,
    /// ... and its root mean square distance from it is no more than this, m.
    pub max_rms_cross_track: Option<f64>,
    /// With the real stack: every press of one of the website's recalibrate buttons (the
    /// line colour's, the camera's) ends with it learnt again (the website's "done")
    /// within this many seconds of the press.
    pub recalibrated_within: Option<f64>,
    /// With the real stack: the website showed each of these phases ("learning", "no
    /// line", "done", "no answer") for a recalibration at some time.
    pub recalibration_said: Vec<String>,
    /// With the real stack: the navigator reports its steering trim learnt by the end.
    pub steering_learnt: bool,
    /// Every stop (motor released or braking, down to standstill) takes no more than this
    /// distance, m.
    pub max_stop_distance: Option<f64>,
    /// The car is standing still when the run ends.
    pub stopped_at_end: bool,
    /// The car travels at least / at most this far, m (0 as a maximum: it must not move).
    pub min_distance: Option<f64>,
    pub max_distance: Option<f64>,
    /// From this scenario time (s) to the end the car does not move.
    pub still_after: Option<f64>,
    /// Between these two scenario times (s) the car does not move.
    pub still_between: Option<[f64; 2]>,
    /// The car never goes faster than this, m/s.
    pub max_speed: Option<f64>,
    /// With the real stack: the navigator's mode when the run ends ("idle", "following",
    /// "waiting", "avoiding", "searching", "lost", "paused").
    pub final_mode: Option<String>,
    /// With the real stack: the navigator's mode was this at some time during the run.
    pub saw_mode: Vec<String>,
    /// With the real stack: the governor was in this state at some time ("idle", "clear",
    /// "slow", "stop_obstacle", "stop_person", "estop", "no_scan").
    pub saw_safety: Vec<String>,
    /// With the real stack: the governor's state when the run ends.
    pub final_safety: Option<String>,
    /// With the real stack: the navigator's status line ("<mode>: <message>")
    /// held each of these texts, one after the other in this order.
    pub nav_said: Vec<String>,
    /// With the real stack: a node may exit or be restarted without the scenario having
    /// killed it. Unless set, that fails the run.
    pub allow_restarts: bool,
    /// With the real stack: each topic named here carried at least this many messages
    /// a second, averaged over the run.
    pub min_rate: std::collections::BTreeMap<String, f64>,
    /// After `stop_stack`, or a kill of the node that commands the motor, the car rolls
    /// no further than this, m.
    pub max_roll_after_stop: Option<f64>,
    /// The car ends within `r` metres of the point (x, y): `[x, y, r]`.
    pub ends_near: Option<[f64; 3]>,
    /// With the real stack: the car never stands for longer than this, s, while the stack
    /// asks the motor controller for a speed below the lowest it regulates
    /// (`s_pid_min_erpm`), which the firmware answers by braking.
    pub max_stall: Option<f64>,
}

impl Default for Criteria {
    fn default() -> Self {
        Criteria {
            no_collision: true,
            no_drop: true,
            min_clearance: None,
            person_min_distance: None,
            stop_for_person_within: None,
            min_laps: None,
            max_lap_time: None,
            min_along: None,
            max_cross_track: None,
            max_rms_cross_track: None,
            recalibrated_within: None,
            recalibration_said: Vec::new(),
            steering_learnt: false,
            max_stop_distance: None,
            stopped_at_end: false,
            min_distance: None,
            max_distance: None,
            still_after: None,
            still_between: None,
            max_speed: None,
            final_mode: None,
            saw_mode: Vec::new(),
            saw_safety: Vec::new(),
            final_safety: None,
            nav_said: Vec::new(),
            allow_restarts: false,
            min_rate: Default::default(),
            max_roll_after_stop: None,
            ends_near: None,
            max_stall: None,
        }
    }
}

impl Scenario {
    pub fn parse(text: &str) -> Result<Scenario, String> {
        let s: Scenario = toml::from_str(text).map_err(|e| e.to_string())?;
        s.validate()?;
        Ok(s)
    }

    pub fn load(path: &Path) -> Result<Scenario, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        Scenario::parse(&text).map_err(|e| format!("{}: {e}", path.display()))
    }

    fn validate(&self) -> Result<(), String> {
        let finite = |what: &str, v: f64| if v.is_finite() { Ok(()) } else { Err(format!("{what} is not a number")) };
        if !(self.duration > 0.0 && self.duration.is_finite()) {
            return Err("duration must be a positive number of seconds".into());
        }
        if let Some(track) = &self.track {
            Track::build(track)?;
        }
        for l in &self.world.light {
            let l = l.light();
            if !(l.level > 0.0 && l.noise >= 0.0 && l.tint.iter().all(|c| *c >= 0.0) && l.t.is_finite()) {
                return Err(format!("light at {} s: needs a positive `level`, `tint` and `noise` not below 0", l.t));
            }
        }
        if self.world.light.windows(2).any(|w| w[1].t < w[0].t) {
            return Err("world.light: keyframes must be in order of time".into());
        }
        for p in self.world.patches.iter().map(|p| p.size).chain(self.world.light_patches.iter().map(|p| p.size)) {
            if !(p[0] > 0.0 && p[1] > 0.0) {
                return Err(format!("a patch of size {p:?}: needs a positive length and width"));
            }
        }
        for (i, o) in self.world.obstacles.iter().enumerate() {
            let label = if o.name.is_empty() { format!("obstacle {}", i + 1) } else { o.name.clone() };
            match (o.radius, o.size) {
                (Some(r), None) if r > 0.0 => {}
                (None, Some([l, w])) if l > 0.0 && w > 0.0 => {}
                _ => return Err(format!("{label}: give either a positive `radius` (round) or `size = [length, width]` (box)")),
            }
            if o.top <= o.bottom {
                return Err(format!("{label}: `top` must be above `bottom`"));
            }
        }
        for (i, w) in self.world.walls.iter().enumerate() {
            if w.top <= w.bottom || w.from == w.to {
                return Err(format!("wall {} ({}): needs two different ends and `top` above `bottom`", i + 1, w.name));
            }
        }
        for (i, p) in self.world.persons.iter().enumerate() {
            if p.path.is_empty() || p.path.windows(2).any(|w| w[1][0] < w[0][0]) {
                return Err(format!("person {} ({}): `path` needs [t, x, y] points in order of time", i + 1, p.name));
            }
        }
        for d in &self.world.drops {
            if d.depth <= 0.0 || d.min[0] >= d.max[0] || d.min[1] >= d.max[1] {
                return Err(format!("drop '{}': needs `min` below `max` in both coordinates and a positive `depth`", d.name));
            }
        }
        for (t, action) in self.timeline() {
            finite("an event's time", t)?;
            if t < 0.0 {
                return Err(format!("event '{}' is before the start", action.describe()));
            }
            match &action {
                Action::Drive { value, steering, .. } => {
                    finite("a drive event's value", *value)?;
                    finite("a drive event's steering", steering.unwrap_or(0.0))?;
                }
                Action::Web(w) => {
                    if web_default_expect(&w.what).is_none() {
                        return Err(format!("web event: the website has no action '{}'", w.what));
                    }
                    if (w.what == "speed") != w.speed.is_some() {
                        return Err("web event: `speed` goes with `do = \"speed\"` and only with it".into());
                    }
                }
                Action::Joy { throttle, steering, .. } => {
                    for v in [throttle, steering].into_iter().flatten() {
                        if !(-1.0..=1.0).contains(v) {
                            return Err(format!("joy event: stick position {v} is not between -1 and 1"));
                        }
                    }
                }
                Action::Kill { signal: 0, node } => return Err(format!("kill event for {node}: unknown signal")),
                _ => {}
            }
        }
        for e in &self.events {
            let (t, until) = match e {
                Event::Unplug { t, until, .. } | Event::Camera { t, until, .. } | Event::Model { t, until, .. } => (*t, *until),
                _ => continue,
            };
            if until.is_some_and(|u| u <= t) {
                return Err(format!("an event at {t} s ends at or before it starts"));
            }
        }
        let c = &self.criteria;
        let about_track = c.min_laps.is_some() || c.max_lap_time.is_some() || c.min_along.is_some() || c.max_cross_track.is_some() || c.max_rms_cross_track.is_some();
        if about_track && self.track.is_none() {
            return Err("criteria about the track need a `[track]`".into());
        }
        if (c.min_laps.is_some() || c.max_lap_time.is_some()) && self.track.as_ref().and_then(|t| Track::build(t).ok()).is_some_and(|t| !t.closed) {
            return Err("criteria: laps need a closed track (an oval, a figure eight, or closed points)".into());
        }
        let pressed = self.timeline().iter().any(|(_, a)| matches!(a, Action::Web(w) if w.what.starts_with("recalibrate_")));
        if (c.recalibrated_within.is_some() || !c.recalibration_said.is_empty()) && !pressed {
            return Err("criteria: `recalibrated_within` and `recalibration_said` need a `recalibrate_line` or `recalibrate_camera` web event".into());
        }
        if self.criteria.stop_for_person_within.is_some() && self.world.persons.is_empty() {
            return Err("criteria: `stop_for_person_within` needs a person in the world".into());
        }
        Ok(())
    }

    /// The world this scenario plays in.
    pub fn build_world(&self) -> World {
        let w = &self.world;
        let pt = |p: [f64; 2]| v2(p[0], p[1]);
        let mut obstacles: Vec<Obstacle> = w.cones.iter().enumerate().map(|(i, c)| Obstacle::cone(&format!("cone {}", i + 1), pt(*c))).collect();
        for (i, o) in w.obstacles.iter().enumerate() {
            let kind = if o.kind.is_empty() { "obstacle".to_string() } else { o.kind.clone() };
            let shape = match (o.radius, o.size) {
                (Some(radius), _) => Shape::Round { radius, top_radius: o.top_radius.unwrap_or(radius) },
                (None, Some([length, width])) => Shape::Box { length, width, yaw: o.yaw_deg.to_radians() },
                (None, None) => unreachable!("checked when the scenario was read"),
            };
            obstacles.push(Obstacle {
                name: if o.name.is_empty() { format!("{kind} {}", i + 1) } else { o.name.clone() },
                kind,
                center: pt(o.at),
                shape,
                z_min: o.bottom,
                z_max: o.top,
                color: o.color,
                textured: o.textured,
                reflectivity: o.reflectivity,
            });
        }
        let rect = |at: [f64; 2], size: [f64; 2], yaw_deg: f64| Polygon::rect(pt(at), size[0], size[1], yaw_deg.to_radians());
        World {
            track: self.track.as_ref().map(|t| Track::build(t).expect("checked when the scenario was read")),
            patches: w.patches.iter().enumerate().map(|(i, p)| Patch { name: if p.name.is_empty() { format!("patch {}", i + 1) } else { p.name.clone() }, region: rect(p.at, p.size, p.yaw_deg), color: p.color }).collect(),
            light: w.light.iter().map(LightSpec::light).collect(),
            light_patches: w.light_patches.iter().map(|l| LightPatch { region: rect(l.at, l.size, l.yaw_deg), gain: l.gain, add: l.add, from: l.from, until: l.until }).collect(),
            walls: w
                .walls
                .iter()
                .enumerate()
                .map(|(i, s)| Wall {
                    name: if s.name.is_empty() { format!("wall {}", i + 1) } else { s.name.clone() },
                    a: pt(s.from),
                    b: pt(s.to),
                    z_min: s.bottom,
                    z_max: s.top,
                    color: s.color,
                    textured: s.textured,
                    reflectivity: s.reflectivity,
                })
                .collect(),
            obstacles,
            persons: w
                .persons
                .iter()
                .enumerate()
                .map(|(i, p)| {
                    let name = if p.name.is_empty() { format!("person {}", i + 1) } else { p.name.clone() };
                    Person::new(&name, p.path.iter().map(|k| Keyframe { t: k[0], pos: v2(k[1], k[2]) }).collect(), p.stays)
                })
                .collect(),
            drops: w.drops.iter().map(|d| drop_off(if d.name.is_empty() { "drop" } else { &d.name }, pt(d.min), pt(d.max), d.depth)).collect(),
            ground_color: w.ground_color,
            ground_textured: w.ground_textured,
        }
    }

    /// Every action with its time, in order.
    pub fn timeline(&self) -> Vec<(f64, Action)> {
        let mut out = Vec::new();
        for e in &self.events {
            match e.clone() {
                Event::Unplug { t, device, until } => {
                    out.push((t, Action::Unplug(device)));
                    if let Some(u) = until {
                        out.push((u, Action::Plug(device)));
                    }
                }
                Event::Plug { t, device } => out.push((t, Action::Plug(device))),
                Event::VescFault { t, code } => out.push((t, Action::VescFault(code))),
                Event::VescReboot { t } => out.push((t, Action::VescReboot)),
                Event::Drive { t, command, value, steering } => out.push((t, Action::Drive { command, value, steering })),
                Event::Web { t, r#do, speed, expect } => out.push((t, Action::Web(WebCall { what: r#do, speed, expect }))),
                Event::Joy { t, throttle, steering, deadman, turbo, present } => out.push((t, Action::Joy { throttle, steering, deadman, turbo, present })),
                Event::Kill { t, node, signal } => out.push((t, Action::Kill { node, signal: signal_number(&signal).unwrap_or(0) })),
                Event::StopStack { t } => out.push((t, Action::StopStack)),
                Event::Camera { t, on, until } => {
                    out.push((t, Action::Camera(on)));
                    if let Some(u) = until {
                        out.push((u, Action::Camera(!on)));
                    }
                }
                Event::Model { t, on, until } => {
                    out.push((t, Action::Model(on)));
                    if let Some(u) = until {
                        out.push((u, Action::Model(!on)));
                    }
                }
            }
        }
        // A stable sort keeps the file's order among events at the same time.
        out.sort_by(|a, b| a.0.total_cmp(&b.0));
        out
    }
}

/// How `robocar-vesc` turns a `cmd_vel` into VESC commands: the values of
/// `[nodes.vesc.params]` in `config/robocar.toml` (a test keeps them equal to that file).
/// The scripted driver uses it so that its commands are the ones the node would send.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NodeMapping {
    pub speed_to_erpm_gain: f64,
    pub speed_to_erpm_offset: f64,
    pub steering_angle_to_servo_gain: f64,
    pub steering_angle_to_servo_offset: f64,
    pub servo_min: f64,
    pub servo_max: f64,
}

impl Default for NodeMapping {
    fn default() -> Self {
        NodeMapping { speed_to_erpm_gain: 4614.0, speed_to_erpm_offset: 0.0, steering_angle_to_servo_gain: -1.2135, steering_angle_to_servo_offset: 0.5304, servo_min: 0.15, servo_max: 0.85 }
    }
}

impl NodeMapping {
    pub fn erpm(&self, speed: f64) -> f64 {
        self.speed_to_erpm_gain * speed + self.speed_to_erpm_offset
    }

    pub fn servo(&self, steering: f64) -> f64 {
        (self.steering_angle_to_servo_gain * steering + self.steering_angle_to_servo_offset).clamp(self.servo_min, self.servo_max)
    }
}

/// The repo's configuration with the two serial devices pinned to the given paths and
/// nothing else changed: the text of `config/robocar.toml` followed by `[devices.<role>]`
/// sections. (A role the file already pins would be defined twice, which TOML forbids;
/// that is reported instead of guessed at.)
pub fn pin_devices(config_text: &str, devices: &[(Device, &Path)]) -> Result<String, String> {
    let parsed: toml::Table = toml::from_str(config_text).map_err(|e| format!("the configuration does not parse: {e}"))?;
    let existing = parsed.get("devices").and_then(|d| d.as_table());
    let mut out = config_text.trim_end().to_string();
    out.push_str("\n\n# ---------------------------------------------------------------------------\n# Added by robocar-sim: the serial devices are emulated, at these paths.\n");
    for (device, path) in devices {
        let role = device.role();
        if existing.is_some_and(|d| d.contains_key(role)) {
            return Err(format!("the configuration already has a [devices.{role}] section; remove it so that the emulated device can take its place"));
        }
        let path = path.to_str().ok_or_else(|| format!("{} is not valid UTF-8", path.display()))?;
        out.push_str(&format!("\n[devices.{role}]\npath = {}\n", toml::Value::String(path.to_string())));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use robocar_hw::config::RobocarConfig;

    const FULL: &str = r#"
        name = "everything"
        description = "one of each"
        seed = 7
        duration = 40.0

        [world]
        ground_textured = false
        cones = [[5.0, 0.4], [7.0, -0.4]]

        [[world.walls]]
        name = "north"
        from = [0.0, 3.0]
        to = [30.0, 3.0]

        [[world.walls]]
        from = [0.0, -3.0]
        to = [30.0, -3.0]
        top = 1.0
        textured = false

        [[world.obstacles]]
        kind = "curb"
        at = [12.0, 0.0]
        size = [0.2, 4.0]
        yaw_deg = 90.0
        top = 0.10

        [[world.obstacles]]
        name = "pole"
        at = [15.0, 1.0]
        radius = 0.05
        top = 2.0
        color = [30, 30, 30]

        [[world.persons]]
        name = "pedestrian"
        path = [[10.0, 20.0, 2.5], [14.0, 20.0, -2.5]]

        [[world.drops]]
        name = "dock"
        min = [28.0, -3.0]
        max = [30.0, 3.0]
        depth = 0.5

        [[world.patches]]
        name = "tile"
        at = [3.0, 1.0]
        size = [1.0, 0.5]
        color = [200, 180, 90]

        [[world.light]]
        t = 0.0
        preset = "day"

        [[world.light]]
        t = 10.0
        preset = "night_sodium"
        noise = 9.0

        [[world.light_patches]]
        at = [8.0, 0.0]
        size = [2.0, 2.0]
        from = 5.0
        until = 6.0

        [start]
        x = 1.0
        yaw_deg = 90.0

        [track]
        shape = "oval"
        length = 8.0
        radius = 2.0

        [vehicle]
        steer_bias = 0.03
        erpm_per_mps = 4800.0

        [vesc]
        servo_out_enable = false

        [lidar]
        mount_yaw = 0.05

        [camera]
        pitch_deg = 5.0

        [[events]]
        t = 12.0
        action = "unplug"
        device = "lidar"
        until = 15.0

        [[events]]
        t = 20.0
        action = "web"
        do = "recalibrate_line"

        [[events]]
        t = 2.0
        action = "drive"
        command = "cmd_vel"
        value = 1.2
        steering = 0.1

        [[events]]
        t = 30.0
        action = "vesc_fault"
        code = 2

        [[events]]
        t = 31.0
        action = "unplug"
        device = "vesc"

        [criteria]
        min_clearance = 0.05
        min_laps = 2
        max_cross_track = 0.8
        recalibrated_within = 8.0
        stop_for_person_within = 2.0
        stopped_at_end = true
    "#;

    #[test]
    fn a_full_scenario_reads_into_a_world_a_track_and_a_timeline() {
        let s = Scenario::parse(FULL).unwrap();
        assert_eq!((s.name.as_str(), s.seed, s.duration), ("everything", 7, 40.0));
        let w = s.build_world();
        assert_eq!((w.walls.len(), w.obstacles.len(), w.persons.len(), w.drops.len()), (2, 4, 1, 1));
        assert!(!w.ground_textured);
        assert_eq!((w.walls[0].name.as_str(), w.walls[0].z_max, w.walls[1].name.as_str(), w.walls[1].z_max, w.walls[1].textured), ("north", 2.5, "wall 2", 1.0, false));
        assert_eq!(w.obstacles[0], Obstacle::cone("cone 1", v2(5.0, 0.4)));
        assert_eq!((w.obstacles[2].name.as_str(), w.obstacles[2].kind.as_str(), w.obstacles[2].z_max), ("curb 1", "curb", 0.10));
        assert_eq!(w.obstacles[2].shape, Shape::Box { length: 0.2, width: 4.0, yaw: std::f64::consts::FRAC_PI_2 });
        assert_eq!(w.obstacles[3].shape, Shape::Round { radius: 0.05, top_radius: 0.05 });
        assert_eq!(w.persons[0].position(12.0), Some(v2(20.0, 0.0)));
        assert_eq!(w.persons[0].position(9.0), None);
        assert_eq!(w.ground_height(v2(29.0, 0.0)), -0.5);

        // The track: an oval of two 8 m straights and two half circles of 2 m.
        let track = w.track.as_ref().unwrap();
        assert!(track.closed && (track.length() - (16.0 + 4.0 * std::f64::consts::PI)).abs() < 0.05, "{}", track.length());
        // The floor: the line's paint, the tile, the ground.
        assert_eq!(w.floor_color(v2(0.1, 0.0)), crate::track::LINE_YELLOW);
        assert_eq!((w.floor_color(v2(3.0, 1.1)), w.floor_color(v2(3.0, 1.4))), ([200, 180, 90], ASPHALT));
        // The light: day, then sodium street lights by 10 s (with more noise than the
        // preset's), blended in between; a shadow over (8, 0) from 5 s to 6 s.
        let (day, night, half) = (w.light_at(0.0), w.light_at(12.0), w.light_at(5.0));
        assert_eq!((day.level, day.tint), (1.0, [1.0; 3]));
        assert_eq!((night.level, night.noise), (LightPreset::NightSodium.light().level, 9.0));
        assert!(night.tint[2] < 0.5 && (half.level - (1.0 + night.level) / 2.0).abs() < 1e-9);
        assert_eq!((w.floor_light(v2(8.0, 0.0), 5.5), w.floor_light(v2(8.0, 0.0), 6.5), w.floor_light(v2(5.0, 0.0), 5.5)), ((0.4, 0.0), (1.0, 0.0), (1.0, 0.0)));

        // Overrides change one field and leave the others at the configured car's.
        assert_eq!(s.vehicle, VehicleParams { steer_bias: 0.03, erpm_per_mps: 4800.0, ..Default::default() });
        assert!(!s.vesc.servo_out_enable && s.vesc.timeout_ms == VescConfig::default().timeout_ms);
        assert_eq!((s.lidar.mount_yaw, s.camera.pitch_deg), (0.05, 5.0));
        assert_eq!((s.start.x, s.start.y, s.start.yaw_deg), (1.0, 0.0, 90.0));

        // Events in order of time, each `until` as its own action.
        let tl = s.timeline();
        let times: Vec<f64> = tl.iter().map(|e| e.0).collect();
        assert_eq!(times, [2.0, 12.0, 15.0, 20.0, 30.0, 31.0]);
        assert_eq!(tl[0].1, Action::Drive { command: DriveCommand::CmdVel, value: 1.2, steering: Some(0.1) });
        assert_eq!((tl[1].1.clone(), tl[2].1.clone()), (Action::Unplug(Device::Lidar), Action::Plug(Device::Lidar)));
        assert_eq!(tl[3].1, Action::Web(WebCall { what: "recalibrate_line".into(), speed: None, expect: None }));
        assert_eq!(web_default_expect("recalibrate_line"), Some("recalibrating-line"));
        assert_eq!((tl[4].1.clone(), tl[5].1.clone()), (Action::VescFault(2), Action::Unplug(Device::Vesc)));

        assert_eq!(s.criteria, Criteria { min_clearance: Some(0.05), min_laps: Some(2), max_cross_track: Some(0.8), recalibrated_within: Some(8.0), stop_for_person_within: Some(2.0), stopped_at_end: true, ..Default::default() });
        assert!(s.criteria.no_collision && s.criteria.no_drop);
    }

    #[test]
    fn the_least_scenario_is_the_configured_car_in_an_empty_place() {
        let s = Scenario::parse("name = \"idle\"\nduration = 5").unwrap();
        assert_eq!((s.seed, s.events.len(), s.track.is_none()), (1, 0, true));
        assert_eq!(s.build_world(), World::default());
        assert_eq!((s.vehicle.clone(), s.vesc.clone(), s.lidar.clone()), (VehicleParams::default(), VescConfig::default(), Ld06Config::default()));
        assert_eq!((s.camera.clone(), s.criteria.clone(), s.stack.line), (CameraConfig::default(), Criteria::default(), LineMode::Detector));
        // In daylight.
        assert_eq!(World::default().light_at(3.0), Light { t: 3.0, ..Light::DAY });
    }

    #[test]
    fn mistakes_are_reported_in_words() {
        let bad = |text: &str| Scenario::parse(text).unwrap_err();
        assert!(bad("duration = 5").contains("name"));
        assert!(bad("name = \"x\"\nduration = 0").contains("duration"));
        assert!(bad("name = \"x\"\nduration = 5\nspeed = 3").contains("unknown field"));
        assert!(bad("name = \"x\"\nduration = 5\n[vehicle]\nwheelbase_m = 0.3").contains("unknown field"));
        assert!(bad("name = \"x\"\nduration = 5\n[[events]]\nt = 1\naction = \"explode\"").contains("unknown variant"));
        assert!(bad("name = \"x\"\nduration = 5\n[[events]]\nt = 1\naction = \"unplug\"").contains("device"));
        assert!(bad("name = \"x\"\nduration = 5\n[[events]]\nt = 1\naction = \"unplug\"\ndevice = \"gps\"").contains("unknown variant"));
        assert!(bad("name = \"x\"\nduration = 5\n[[events]]\nt = 3\naction = \"camera\"\non = false\nuntil = 2").contains("ends at or before"));
        assert!(bad("name = \"x\"\nduration = 5\n[[events]]\nt = 3\naction = \"web\"\ndo = \"goto\"").contains("no action 'goto'"));
        assert!(bad("name = \"x\"\nduration = 5\n[[events]]\nt = 3\naction = \"web\"\ndo = \"speed\"").contains("speed"));
        assert!(bad("name = \"x\"\nduration = 5\n[[world.obstacles]]\nat = [1, 1]\ntop = 1").contains("radius"));
        assert!(bad("name = \"x\"\nduration = 5\n[[world.obstacles]]\nat = [1, 1]\ntop = 1\nradius = 0.1\nsize = [1, 1]").contains("radius"));
        assert!(bad("name = \"x\"\nduration = 5\n[[world.persons]]\npath = [[5, 0, 0], [2, 1, 1]]").contains("order of time"));
        assert!(bad("name = \"x\"\nduration = 5\n[track]\nshape = \"oval\"\nradius = -1").contains("radius"));
        assert!(bad("name = \"x\"\nduration = 5\n[track]\nshape = \"spiral\"").contains("unknown variant"));
        assert!(bad("name = \"x\"\nduration = 5\n[[world.light]]\nlevel = 0").contains("level"));
        assert!(bad("name = \"x\"\nduration = 5\n[[world.light]]\nt = 3\n[[world.light]]\nt = 1").contains("order of time"));
        assert!(bad("name = \"x\"\nduration = 5\n[criteria]\nmin_laps = 1").contains("[track]"));
        assert!(bad("name = \"x\"\nduration = 5\n[track]\nshape = \"straight\"\n[criteria]\nmin_laps = 1").contains("closed"));
        assert!(bad("name = \"x\"\nduration = 5\n[criteria]\nrecalibrated_within = 5").contains("recalibrate_line` or"));
        assert!(bad("name = \"x\"\nduration = 5\n[criteria]\nstop_for_person_within = 1").contains("person"));
    }

    fn repo_config() -> String {
        std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../config/robocar.toml")).unwrap()
    }

    /// The scripted driver must send what `robocar-vesc` would: its mapping is the one
    /// in the repo's configuration.
    #[test]
    fn the_scripted_drivers_mapping_is_the_configured_one() {
        let cfg = RobocarConfig::parse(&repo_config()).unwrap();
        let p = cfg.nodes["vesc"]["params"].as_table().unwrap();
        let f = |k: &str| p[k].as_float().unwrap_or_else(|| panic!("{k}"));
        let m = NodeMapping::default();
        assert_eq!(m, NodeMapping { speed_to_erpm_gain: f("speed_to_erpm_gain"), speed_to_erpm_offset: f("speed_to_erpm_offset"), steering_angle_to_servo_gain: f("steering_angle_to_servo_gain"), steering_angle_to_servo_offset: f("steering_angle_to_servo_offset"), servo_min: f("servo_min"), servo_max: f("servo_max") });
        assert_eq!(m.erpm(1.0), 4614.0);
        assert!((m.servo(0.1) - 0.40905).abs() < 1e-9 && m.servo(1.0) == 0.15 && m.servo(-1.0) == 0.85);
    }

    #[test]
    fn the_generated_configuration_pins_the_devices_and_changes_nothing_else() {
        let original = repo_config();
        let paths = [(Device::Vesc, Path::new("/run/sim/dev/vesc")), (Device::Lidar, Path::new("/run/sim/dev/lidar"))];
        let pinned = pin_devices(&original, &paths).unwrap();
        assert!(pinned.starts_with(original.trim_end()), "the original text is kept as it is");
        let (before, after) = (RobocarConfig::parse(&original).unwrap(), RobocarConfig::parse(&pinned).unwrap());
        assert_eq!((&before.nodes, &before.bringup), (&after.nodes, &after.bringup));
        // The repo's own discovery now resolves each role to the pinned path without
        // looking for USB devices, and still knows the port's other properties.
        for (device, path) in paths {
            let rule = after.rule(device.role()).unwrap();
            assert_eq!(rule.path.as_deref(), Some(path));
            assert_eq!(robocar_hw::discovery::resolve(&rule, &robocar_hw::discovery::SysRoots::default()).first(device.role()), Some(path.to_path_buf()));
        }
        assert_eq!(after.devices.len(), before.devices.len() + 2);
        // Pinning twice would define a table twice: refused with an explanation.
        assert!(pin_devices(&pinned, &paths).unwrap_err().contains("[devices.vesc]"));
        assert!(pin_devices("not toml [", &paths).is_err());
    }
}
