//! The Xbox controller as Android reports it (Bluetooth, the framework's input events)
//! turned into [`Gamepad`], the state the ROS joy driver used to publish.
//!
//! On the Pi the joy node repeated the last state at 20 Hz for as long as the js device
//! existed. Here the main loop does the same with [`PadState::publish`], and "the device
//! exists" is Android's list of input devices (`InputDevice.getDeviceIds`), checked once
//! a second. One difference: when the app loses the screen (another app, the notification
//! shade, the screen off) the controller's events stop coming to the app, and a release
//! of LB would be missed; the state is then reset to "nothing pressed" ([`PadState::reset`]).

use robocar_core::msgs::Gamepad;
use std::time::{Duration, Instant};

// android.view.KeyEvent key codes of a gamepad's buttons.
pub const KEYCODE_BUTTON_A: i32 = 96;
pub const KEYCODE_BUTTON_B: i32 = 97;
pub const KEYCODE_BUTTON_C: i32 = 98;
pub const KEYCODE_BUTTON_X: i32 = 99;
pub const KEYCODE_BUTTON_Y: i32 = 100;
pub const KEYCODE_BUTTON_Z: i32 = 101;
pub const KEYCODE_BUTTON_L1: i32 = 102;
pub const KEYCODE_BUTTON_R1: i32 = 103;
pub const KEYCODE_BUTTON_L2: i32 = 104;
pub const KEYCODE_BUTTON_R2: i32 = 105;
pub const KEYCODE_BUTTON_THUMBL: i32 = 106;
pub const KEYCODE_BUTTON_THUMBR: i32 = 107;
pub const KEYCODE_BUTTON_START: i32 = 108;
pub const KEYCODE_BUTTON_SELECT: i32 = 109;
pub const KEYCODE_BUTTON_MODE: i32 = 110;

// android.view.InputDevice sources (bit masks; a controller reports several at once,
// e.g. GAMEPAD | JOYSTICK | KEYBOARD).
pub const SOURCE_GAMEPAD: u32 = 0x0000_0401;
pub const SOURCE_JOYSTICK: u32 = 0x0100_0010;
pub const SOURCE_TOUCHSCREEN: u32 = 0x0000_1002;

/// Whether an event's source is a game controller.
pub fn is_controller(source: u32) -> bool {
    source & SOURCE_GAMEPAD == SOURCE_GAMEPAD || source & SOURCE_JOYSTICK == SOURCE_JOYSTICK
}

/// Whether an event's source is the touch screen.
pub fn is_touchscreen(source: u32) -> bool {
    source & SOURCE_TOUCHSCREEN == SOURCE_TOUCHSCREEN
}

/// The axis values of one joystick MotionEvent, as Android reports them: sticks -1..1
/// with right and down positive, triggers 0..1.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Axes {
    /// AXIS_X, AXIS_Y: the left stick.
    pub x: f32,
    pub y: f32,
    /// AXIS_Z, AXIS_RZ: the right stick (Xbox controllers on Android).
    pub z: f32,
    pub rz: f32,
    /// AXIS_LTRIGGER / AXIS_BRAKE and AXIS_RTRIGGER / AXIS_GAS: a controller reports one
    /// pair or both.
    pub ltrigger: f32,
    pub rtrigger: f32,
    pub brake: f32,
    pub gas: f32,
}

/// How often the state is repeated, as the joy node's autorepeat_rate did.
pub const REPEAT: Duration = Duration::from_millis(50);

#[derive(Debug, Default)]
pub struct PadState {
    pad: Gamepad,
    /// The input device the controller events come from.
    device: Option<i32>,
    last_publish: Option<Instant>,
    /// A "disconnected" state is still to be sent once.
    send_disconnect: bool,
}

fn clean(v: f32) -> f32 {
    if v.is_finite() {
        v
    } else {
        0.0
    }
}

impl PadState {
    pub fn device(&self) -> Option<i32> {
        self.device
    }

    /// A joystick MotionEvent from `device`.
    pub fn on_axes(&mut self, device: i32, a: Axes) {
        self.seen(device);
        // Android: right and down positive. Gamepad (as ROS joy): left and up positive.
        self.pad.left_x = -clean(a.x).clamp(-1.0, 1.0);
        self.pad.left_y = -clean(a.y).clamp(-1.0, 1.0);
        self.pad.right_x = -clean(a.z).clamp(-1.0, 1.0);
        self.pad.right_y = -clean(a.rz).clamp(-1.0, 1.0);
        self.pad.left_trigger = clean(a.ltrigger).max(clean(a.brake)).clamp(0.0, 1.0);
        self.pad.right_trigger = clean(a.rtrigger).max(clean(a.gas)).clamp(0.0, 1.0);
    }

    /// A KeyEvent from a controller. Returns whether it was one of the controller's
    /// buttons (and so handled: an unhandled B would come back as BACK and close the app).
    pub fn on_key(&mut self, device: i32, keycode: i32, down: bool) -> bool {
        let p = &mut self.pad;
        let button = match keycode {
            KEYCODE_BUTTON_A => &mut p.a,
            KEYCODE_BUTTON_B => &mut p.b,
            KEYCODE_BUTTON_X => &mut p.x,
            KEYCODE_BUTTON_Y => &mut p.y,
            KEYCODE_BUTTON_L1 => &mut p.lb,
            KEYCODE_BUTTON_R1 => &mut p.rb,
            KEYCODE_BUTTON_START => &mut p.start,
            KEYCODE_BUTTON_SELECT => &mut p.select,
            // Buttons the car has no use for, still the controller's own.
            KEYCODE_BUTTON_C
            | KEYCODE_BUTTON_Z
            | KEYCODE_BUTTON_L2
            | KEYCODE_BUTTON_R2
            | KEYCODE_BUTTON_THUMBL
            | KEYCODE_BUTTON_THUMBR
            | KEYCODE_BUTTON_MODE => {
                self.seen(device);
                return true;
            }
            _ => return false,
        };
        *button = down;
        self.seen(device);
        true
    }

    fn seen(&mut self, device: i32) {
        if self.device != Some(device) {
            log::info!("controller: input device {device}");
        }
        self.device = Some(device);
        self.pad.connected = true;
        self.send_disconnect = false;
    }

    /// Nothing pressed, sticks centred (the app lost the screen: releases would be missed).
    pub fn reset(&mut self) {
        let connected = self.pad.connected;
        self.pad = Gamepad { connected, ..Gamepad::default() };
    }

    /// The list of input devices no longer has the controller.
    pub fn device_gone(&mut self) {
        if self.device.take().is_some() {
            log::warn!("controller disconnected");
            self.pad = Gamepad::default();
            self.send_disconnect = true;
        }
    }

    /// The state to send to the car now, if any: every `REPEAT` while a controller is
    /// connected, once more when it disconnects, nothing before one has been seen. With
    /// `force` the current state goes out at once (it just changed).
    pub fn publish(&mut self, now: Instant, force: bool) -> Option<Gamepad> {
        if self.send_disconnect {
            self.send_disconnect = false;
            self.last_publish = Some(now);
            return Some(Gamepad { stamp: Some(now), ..Gamepad::default() });
        }
        if !self.pad.connected {
            return None;
        }
        let due = force || self.last_publish.is_none_or(|t| now.saturating_duration_since(t) >= REPEAT);
        if !due {
            return None;
        }
        self.last_publish = Some(now);
        Some(Gamepad { stamp: Some(now), ..self.pad })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sources() {
        // An Xbox controller's key events: GAMEPAD | KEYBOARD; its sticks: JOYSTICK.
        assert!(is_controller(0x0000_0501));
        assert!(is_controller(0x0100_0010));
        assert!(!is_controller(0x0000_0101)); // a keyboard
        assert!(is_touchscreen(0x0000_1002));
        assert!(!is_touchscreen(0x0000_2002)); // a mouse
    }

    #[test]
    fn sticks_are_up_and_left_positive() {
        let mut s = PadState::default();
        s.on_axes(7, Axes { x: 0.5, y: -1.0, z: -0.25, rz: 0.75, brake: 0.3, rtrigger: 0.9, ..Axes::default() });
        let p = s.publish(Instant::now(), true).unwrap();
        assert_eq!((p.left_x, p.left_y, p.right_x, p.right_y), (-0.5, 1.0, 0.25, -0.75));
        assert_eq!((p.left_trigger, p.right_trigger), (0.3, 0.9));
        assert!(p.connected);
        assert_eq!(s.device(), Some(7));
        // Out of range or not a number: clamped / zero.
        s.on_axes(7, Axes { x: f32::NAN, y: 3.0, ..Axes::default() });
        let p = s.publish(Instant::now(), true).unwrap();
        assert_eq!((p.left_x, p.left_y), (0.0, -1.0));
    }

    #[test]
    fn buttons() {
        let mut s = PadState::default();
        assert!(s.on_key(3, KEYCODE_BUTTON_L1, true));
        assert!(s.on_key(3, KEYCODE_BUTTON_R1, true));
        assert!(s.on_key(3, KEYCODE_BUTTON_A, true));
        assert!(s.on_key(3, KEYCODE_BUTTON_MODE, true));
        assert!(!s.on_key(3, 4, true)); // BACK is not the controller's
        let p = s.publish(Instant::now(), true).unwrap();
        assert!(p.lb && p.rb && p.a && !p.b);
        s.on_key(3, KEYCODE_BUTTON_L1, false);
        assert!(!s.publish(Instant::now(), true).unwrap().lb);
    }

    #[test]
    fn repeats_and_disconnects() {
        let t0 = Instant::now();
        let mut s = PadState::default();
        assert_eq!(s.publish(t0, false), None, "no controller seen yet");
        s.on_key(1, KEYCODE_BUTTON_L1, true);
        assert!(s.publish(t0, false).is_some());
        assert!(s.publish(t0 + Duration::from_millis(20), false).is_none());
        assert!(s.publish(t0 + Duration::from_millis(20), true).is_some());
        assert!(s.publish(t0 + Duration::from_millis(80), false).is_some());
        s.device_gone();
        let p = s.publish(t0 + Duration::from_millis(90), false).unwrap();
        assert!(!p.connected && !p.lb);
        assert_eq!(s.publish(t0 + Duration::from_millis(200), false), None);
        assert_eq!(s.device(), None);
    }

    #[test]
    fn reset_releases_everything() {
        let mut s = PadState::default();
        s.on_key(1, KEYCODE_BUTTON_L1, true);
        s.on_axes(1, Axes { y: -1.0, ..Axes::default() });
        s.reset();
        let p = s.publish(Instant::now(), true).unwrap();
        assert!(p.connected && !p.lb && p.left_y == 0.0);
    }
}
