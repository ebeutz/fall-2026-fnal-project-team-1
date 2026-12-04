//! Linux joystick API (`/dev/input/js*`, `struct js_event`).
//!
//! Reading the js device needs no SDL or evdev library. Right after opening, the kernel
//! sends one synthetic event (flagged `INIT`) per axis and button with its current state,
//! so the axis and button counts come from those.

use std::fs::File;
use std::io::{self, Read};
use std::path::Path;

pub const EVENT_BUTTON: u8 = 0x01;
pub const EVENT_AXIS: u8 = 0x02;
pub const EVENT_INIT: u8 = 0x80;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct JsEvent {
    pub time_ms: u32,
    pub value: i16,
    pub kind: u8,
    pub number: u8,
}

impl JsEvent {
    /// Decode the 8-byte `struct js_event` (native endianness).
    pub fn from_bytes(b: [u8; 8]) -> JsEvent {
        JsEvent {
            time_ms: u32::from_ne_bytes([b[0], b[1], b[2], b[3]]),
            value: i16::from_ne_bytes([b[4], b[5]]),
            kind: b[6],
            number: b[7],
        }
    }

    pub fn is_axis(&self) -> bool {
        self.kind & !EVENT_INIT == EVENT_AXIS
    }

    pub fn is_button(&self) -> bool {
        self.kind & !EVENT_INIT == EVENT_BUTTON
    }
}

/// Current state of all axes and buttons.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct JoyState {
    pub axes: Vec<i16>,
    pub buttons: Vec<bool>,
}

impl JoyState {
    /// Apply an event. Returns true if the state changed.
    pub fn apply(&mut self, ev: &JsEvent) -> bool {
        let n = ev.number as usize;
        if ev.is_axis() {
            if self.axes.len() <= n {
                self.axes.resize(n + 1, 0);
            }
            let changed = self.axes[n] != ev.value;
            self.axes[n] = ev.value;
            changed
        } else if ev.is_button() {
            if self.buttons.len() <= n {
                self.buttons.resize(n + 1, false);
            }
            let v = ev.value != 0;
            let changed = self.buttons[n] != v;
            self.buttons[n] = v;
            changed
        } else {
            false
        }
    }

    /// Axes scaled to -1..1 the way ROS `joy` does it: sign flipped (stick up / left is
    /// positive) and a dead zone around the centre, rescaled so output still reaches 1.
    pub fn axes_normalized(&self, deadzone: f32) -> Vec<f32> {
        let dz = deadzone.clamp(0.0, 0.9);
        self.axes
            .iter()
            .map(|&v| {
                let x = -(v as f32) / 32767.0;
                if x.abs() < dz {
                    0.0
                } else {
                    (x.signum() * (x.abs() - dz) / (1.0 - dz)).clamp(-1.0, 1.0)
                }
            })
            .collect()
    }
}

/// A joystick device opened for blocking reads.
pub struct Joystick {
    file: File,
}

impl Joystick {
    pub fn open(path: &Path) -> io::Result<Joystick> {
        Ok(Joystick { file: File::open(path)? })
    }

    /// Block until the next event.
    pub fn next_event(&mut self) -> io::Result<JsEvent> {
        let mut b = [0u8; 8];
        self.file.read_exact(&mut b)?;
        Ok(JsEvent::from_bytes(b))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ev(value: i16, kind: u8, number: u8) -> JsEvent {
        let mut b = [0u8; 8];
        b[0..4].copy_from_slice(&1234u32.to_ne_bytes());
        b[4..6].copy_from_slice(&value.to_ne_bytes());
        b[6] = kind;
        b[7] = number;
        JsEvent::from_bytes(b)
    }

    #[test]
    fn decodes_and_tracks_state() {
        let mut s = JoyState::default();
        assert!(!s.apply(&ev(0, EVENT_AXIS | EVENT_INIT, 3)));
        assert_eq!(s.axes.len(), 4);
        assert!(s.apply(&ev(1, EVENT_BUTTON | EVENT_INIT, 4)));
        assert_eq!(s.buttons, vec![false, false, false, false, true]);
        assert!(s.apply(&ev(-32767, EVENT_AXIS, 1)));
        let a = s.axes_normalized(0.05);
        assert_eq!(a[1], 1.0); // stick pushed up -> +1
        assert_eq!(a[0], 0.0);
        s.apply(&ev(1000, EVENT_AXIS, 0)); // inside the dead zone
        assert_eq!(s.axes_normalized(0.05)[0], 0.0);
        assert_eq!(ev(5, EVENT_AXIS, 0).time_ms, 1234);
    }
}
