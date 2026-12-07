//! robocar-audio as a library: the sound engine, the phone's sound output and the phone
//! website. On the Pi a ROS 2 node (main.rs) ran it; on the phone the app does
//! (`robocar_android`), and the car (`robocar_core::car::Car`) reaches it through
//! [`audio::AudioHandle`], so there is no node and no ROS here any more.

pub mod audio;
pub mod camera;
pub mod config;
pub mod remote;
pub mod settings;
pub mod speaker;
pub mod web;

pub use audio::{Audio, AudioHandle, Espeak, Synthesizer, Voice};
pub use config::AudioConfig;
pub use speaker::Speaker;
