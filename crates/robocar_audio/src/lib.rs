//! robocar-audio as a library: the sound engine, the phone's sound output and the phone
//! website. The app (`robocar_android`) runs it, and the car (`robocar_core::car::Car`)
//! reaches it through [`audio::AudioHandle`].

pub mod audio;
pub mod camera;
pub mod config;
mod recent;
pub mod remote;
pub mod settings;
pub mod speaker;
pub mod web;

pub use audio::{Audio, AudioHandle, Espeak, Synthesizer, Voice};
pub use config::AudioConfig;
pub use speaker::Speaker;
