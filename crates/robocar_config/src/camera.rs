//! The `[camera]` table of robocar.toml (here rather than in the app, which re-exports it
//! from `robocar_android::media::camera`, so the website checks it as the app reads it).

use serde::{Deserialize, Serialize};

/// `[camera] torch`: the headlight's switch at the start (robocar_core's, which the website,
/// the controller and the screen turn while the app runs).
pub use robocar_core::headlight::TorchMode;
use robocar_core::headlight::HeadlightSettings;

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
    /// while the camera streams ("on"), or never ("off"). Only the start: the website, the
    /// controller and the screen switch it while the app runs (not saved).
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
        let h = HeadlightSettings::default();
        CameraConfig { width: 640, height: 480, fps: 15, torch: h.mode, torch_on_lux: h.on_lux, torch_off_lux: h.off_lux }
    }
}

impl CameraConfig {
    /// The headlight's settings (`torch`, `torch_on_lux`, `torch_off_lux`), for
    /// `Car::configure_headlight`.
    pub fn headlight(&self) -> HeadlightSettings {
        HeadlightSettings { mode: self.torch, on_lux: self.torch_on_lux, off_lux: self.torch_off_lux }
    }
}
