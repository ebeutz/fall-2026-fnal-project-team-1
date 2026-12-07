//! The `[camera]` table of robocar.toml (here rather than in the app, which re-exports it
//! from `robocar_android::media::camera`, so the website checks it as the app reads it).

use serde::{Deserialize, Serialize};

/// The `[camera]` table of robocar.toml.
#[derive(Deserialize, Serialize, Clone, Debug, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct CameraConfig {
    /// Wanted stream size in the sensor's own (usually landscape) orientation; the nearest
    /// size the camera offers is used.
    pub width: u32,
    pub height: u32,
    /// Frames per second handed to the detector; the camera is asked for a frame-rate range
    /// near this and extra frames are dropped before conversion.
    pub fps: u32,
    /// The phone's flashlight as a headlight: lit when the scene is dark ("auto"), always
    /// while the camera streams ("on"), or never ("off").
    pub torch: TorchMode,
    /// "auto" lights the torch once the scene is darker than `torch_on_lux` and puts it out
    /// once it is brighter than `torch_off_lux` (lux, as the camera estimates them, see
    /// `camera_lux`). The gap is wide because the torch brightens the picture it is judged
    /// by; `torch_off_lux` is taken as at least twice `torch_on_lux`.
    pub torch_on_lux: f32,
    pub torch_off_lux: f32,
}

impl Default for CameraConfig {
    fn default() -> Self {
        CameraConfig { width: 640, height: 480, fps: 15, torch: TorchMode::Auto, torch_on_lux: 5.0, torch_off_lux: 50.0 }
    }
}

/// `[camera] torch`.
#[derive(Deserialize, Serialize, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum TorchMode {
    #[default]
    Auto,
    On,
    Off,
}
