//! A game controller as Android reports it (Bluetooth or USB, the framework's input
//! events) turned into [`Gamepad`], the state the ROS joy driver used to publish. Where
//! its right stick and triggers are depends on the controller ([`AxisLayout`]).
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

/// Whether a KeyEvent is one of a controller's buttons: from a controller, or a gamepad
/// button code from a device that says only "keyboard" (some controllers report their
/// buttons that way).
pub fn is_controller_key(source: u32, keycode: i32) -> bool {
    is_controller(source) || (KEYCODE_BUTTON_A..=KEYCODE_BUTTON_MODE).contains(&keycode)
}

/// Whether an event's source is the touch screen.
pub fn is_touchscreen(source: u32) -> bool {
    source & SOURCE_TOUCHSCREEN == SOURCE_TOUCHSCREEN
}

// android.view.MotionEvent axes.
pub const AXIS_X: i32 = 0;
pub const AXIS_Y: i32 = 1;
pub const AXIS_Z: i32 = 11;
pub const AXIS_RX: i32 = 12;
pub const AXIS_RY: i32 = 13;
pub const AXIS_RZ: i32 = 14;
pub const AXIS_LTRIGGER: i32 = 17;
pub const AXIS_RTRIGGER: i32 = 18;
pub const AXIS_GAS: i32 = 22;
pub const AXIS_BRAKE: i32 = 23;

/// The axes whose presence (`InputDevice.getMotionRange`) tells a controller's layout.
pub const LAYOUT_AXES: [i32; 8] = [AXIS_Z, AXIS_RZ, AXIS_RX, AXIS_RY, AXIS_LTRIGGER, AXIS_RTRIGGER, AXIS_BRAKE, AXIS_GAS];

/// Which axes a controller's right stick is on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RightStick {
    /// AXIS_Z / AXIS_RZ: Android's standard mapping (Xbox, PlayStation and most
    /// controllers, through their key layout files; generic HID pads that report X, Y,
    /// Z, Rz).
    #[default]
    ZRz,
    /// AXIS_RX / AXIS_RY: Linux's own mapping, which Android passes on for a controller it
    /// has no key layout file for (Generic.kl): Xbox-compatible pads (xpad), PlayStation
    /// pads on newer kernels (hid-playstation), many generic ones.
    RxRy,
    /// No right stick.
    Absent,
}

/// Which axes a controller's analog triggers are on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Triggers {
    /// AXIS_LTRIGGER / AXIS_RTRIGGER or AXIS_BRAKE / AXIS_GAS (0 released, 1 pressed;
    /// a controller may report both pairs: the larger counts).
    #[default]
    Dedicated,
    /// AXIS_Z / AXIS_RZ, with the right stick on RX / RY (Linux's mapping): centred axes,
    /// -1 released, 1 pressed.
    ZRz,
    /// Buttons only (L2 / R2 as keys), or none.
    Absent,
}

/// Where a controller has its right stick and its triggers, told from which axes it
/// reports (not from its name).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct AxisLayout {
    pub right: RightStick,
    pub triggers: Triggers,
}

impl AxisLayout {
    /// The layout of a controller that reports the axes for which `has` is true. Nothing
    /// known (no device, or JNI failed): the standard mapping.
    pub fn from_axes(has: impl Fn(i32) -> bool) -> AxisLayout {
        if !LAYOUT_AXES.iter().any(|&a| has(a)) {
            return AxisLayout::default();
        }
        let dedicated = (has(AXIS_LTRIGGER) || has(AXIS_BRAKE)) && (has(AXIS_RTRIGGER) || has(AXIS_GAS));
        let z = has(AXIS_Z) && has(AXIS_RZ);
        let r = has(AXIS_RX) && has(AXIS_RY);
        // Both pairs: with triggers of their own, the standard mapping (RX/RY are extra);
        // without, Linux's (Z/RZ are the triggers).
        let right = match (z, r) {
            (true, false) => RightStick::ZRz,
            (true, true) if dedicated => RightStick::ZRz,
            (_, true) => RightStick::RxRy,
            (false, false) => RightStick::Absent,
        };
        let triggers = if dedicated {
            Triggers::Dedicated
        } else if z && right == RightStick::RxRy {
            Triggers::ZRz
        } else {
            Triggers::Absent
        };
        AxisLayout { right, triggers }
    }
}

/// The axis values of one joystick MotionEvent, as Android reports them: sticks -1..1
/// with right and down positive, triggers 0..1 (on Z / RZ: -1..1).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Axes {
    /// AXIS_X, AXIS_Y: the left stick.
    pub x: f32,
    pub y: f32,
    /// AXIS_Z, AXIS_RZ: the right stick, or the triggers (see [`AxisLayout`]).
    pub z: f32,
    pub rz: f32,
    /// AXIS_RX, AXIS_RY: the right stick on some controllers.
    pub rx: f32,
    pub ry: f32,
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
    /// The input device the controller events came from last.
    device: Option<i32>,
    /// Every input device that has sent controller events since the last disconnect: the
    /// state is one for all of them, so any of them going away resets it.
    devices: Vec<i32>,
    last_publish: Option<Instant>,
    /// A "disconnected" state is still to be sent once.
    send_disconnect: bool,
    /// The layout of each controller seen (until it goes away).
    layouts: Vec<(i32, AxisLayout)>,
    /// B went down since the last state sent: the next state says B, even if it was
    /// released in between (a press and release in one batch of events would otherwise
    /// never reach the car, and B is the emergency stop).
    b_pressed: bool,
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

    /// Whether `device`'s layout is known (else find it out: [`Self::set_layout`]).
    pub fn knows_layout(&self, device: i32) -> bool {
        self.layouts.iter().any(|(d, _)| *d == device)
    }

    /// `device`'s layout, from the axes it reports.
    pub fn set_layout(&mut self, device: i32, layout: AxisLayout) {
        self.layouts.retain(|(d, _)| *d != device);
        self.layouts.push((device, layout));
    }

    /// A joystick MotionEvent from `device`.
    pub fn on_axes(&mut self, device: i32, a: Axes) {
        self.seen(device);
        let layout = self.layouts.iter().find(|(d, _)| *d == device).map_or_else(AxisLayout::default, |(_, l)| *l);
        // Android: right and down positive. Gamepad (as ROS joy): left and up positive.
        let stick = |v: f32| -clean(v).clamp(-1.0, 1.0);
        self.pad.left_x = stick(a.x);
        self.pad.left_y = stick(a.y);
        (self.pad.right_x, self.pad.right_y) = match layout.right {
            RightStick::ZRz => (stick(a.z), stick(a.rz)),
            RightStick::RxRy => (stick(a.rx), stick(a.ry)),
            RightStick::Absent => (0.0, 0.0),
        };
        let centred = |v: f32| ((clean(v) + 1.0) / 2.0).clamp(0.0, 1.0);
        (self.pad.left_trigger, self.pad.right_trigger) = match layout.triggers {
            Triggers::Dedicated => (clean(a.ltrigger).max(clean(a.brake)).clamp(0.0, 1.0), clean(a.rtrigger).max(clean(a.gas)).clamp(0.0, 1.0)),
            Triggers::ZRz => (centred(a.z), centred(a.rz)),
            Triggers::Absent => (0.0, 0.0),
        };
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
        if keycode == KEYCODE_BUTTON_B && down {
            self.b_pressed = true;
        }
        self.seen(device);
        true
    }

    fn seen(&mut self, device: i32) {
        if self.device != Some(device) {
            log::info!("controller: input device {device}");
        }
        self.device = Some(device);
        if !self.devices.contains(&device) {
            self.devices.push(device);
        }
        self.pad.connected = true;
        self.send_disconnect = false;
    }

    /// The input devices that exist now (`InputDevice.getDeviceIds`): if one that sent
    /// controller events is gone, the controller is disconnected. With two controllers
    /// the state is shared, so either going away resets it: a button held on the one
    /// that went (LB, the dead-man) is not left held.
    pub fn check_devices(&mut self, present: &[i32]) {
        self.layouts.retain(|(d, _)| present.contains(d));
        if self.devices.iter().any(|d| !present.contains(d)) {
            self.device_gone();
        }
    }

    /// Nothing pressed, sticks centred (the app lost the screen: releases would be missed).
    pub fn reset(&mut self) {
        let connected = self.pad.connected;
        self.pad = Gamepad { connected, ..Gamepad::default() };
    }

    /// The list of input devices no longer has the controller.
    pub fn device_gone(&mut self) {
        self.devices.clear();
        if self.device.take().is_some() {
            log::warn!("controller disconnected");
            self.pad = Gamepad::default();
            self.send_disconnect = true;
            self.b_pressed = false;
        }
    }

    /// The "disconnected" state, once, if it is still to be sent (while the app has no
    /// focus nothing else is sent, and a pending B press is kept for later).
    pub fn take_disconnect(&mut self, now: Instant) -> Option<Gamepad> {
        if !self.send_disconnect {
            return None;
        }
        self.send_disconnect = false;
        self.last_publish = Some(now);
        Some(Gamepad { stamp: Some(now), ..Gamepad::default() })
    }

    /// The state to send to the car now, if any: every `REPEAT` while a controller is
    /// connected, once more when it disconnects, nothing before one has been seen. With
    /// `force` the current state goes out at once (it just changed).
    pub fn publish(&mut self, now: Instant, force: bool) -> Option<Gamepad> {
        if let Some(p) = self.take_disconnect(now) {
            return Some(p);
        }
        if !self.pad.connected {
            return None;
        }
        let due = force || self.b_pressed || self.last_publish.is_none_or(|t| now.saturating_duration_since(t) >= REPEAT);
        if !due {
            return None;
        }
        self.last_publish = Some(now);
        let pressed = std::mem::take(&mut self.b_pressed);
        let b = self.pad.b || pressed;
        Some(Gamepad { stamp: Some(now), b, ..self.pad })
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

    use robocar_core::config::TeleopConfig;
    use robocar_core::teleop::Teleop;

    #[test]
    fn every_button_code() {
        let t = Instant::now();
        let field = |p: &Gamepad| [p.a, p.b, p.x, p.y, p.lb, p.rb, p.start, p.select];
        let mapped = [
            KEYCODE_BUTTON_A,
            KEYCODE_BUTTON_B,
            KEYCODE_BUTTON_X,
            KEYCODE_BUTTON_Y,
            KEYCODE_BUTTON_L1,
            KEYCODE_BUTTON_R1,
            KEYCODE_BUTTON_START,
            KEYCODE_BUTTON_SELECT,
        ];
        for (i, &code) in mapped.iter().enumerate() {
            let mut s = PadState::default();
            assert!(s.on_key(1, code, true));
            let p = s.publish(t, true).unwrap();
            let want: Vec<bool> = (0..8).map(|j| j == i).collect();
            assert_eq!(field(&p).to_vec(), want, "key {code}");
            s.on_key(1, code, false);
            assert_eq!(field(&s.publish(t, true).unwrap()), [false; 8], "key {code} released");
        }
        // The controller's other buttons are consumed (an unhandled one could come back as
        // a system key) but change nothing: C, Z, L2/R2 as buttons (triggers on some
        // controllers), the stick clicks, the Xbox/home button.
        for code in [KEYCODE_BUTTON_C, KEYCODE_BUTTON_Z, KEYCODE_BUTTON_L2, KEYCODE_BUTTON_R2, KEYCODE_BUTTON_THUMBL, KEYCODE_BUTTON_THUMBR, KEYCODE_BUTTON_MODE] {
            let mut s = PadState::default();
            assert!(s.on_key(2, code, true), "key {code}");
            let p = s.publish(t, true).unwrap();
            assert!(p.connected && field(&p) == [false; 8] && p.left_trigger == 0.0 && p.right_trigger == 0.0, "key {code}");
        }
        // Not the controller's: BACK (4), the D-pad (19-23, a hat switch as keys), volume,
        // letters. Left to Android, and they do not make a controller "seen".
        for code in [4, 19, 20, 21, 22, 23, 24, 25, 29, 62, 0, -1, 111, 188] {
            let mut s = PadState::default();
            assert!(!s.on_key(2, code, true), "key {code}");
            assert_eq!(s.publish(t, true), None, "key {code}");
        }
        // Gamepad codes also from a device that says "keyboard"; other keys only from a
        // controller source.
        assert!(is_controller_key(0x0000_0101, KEYCODE_BUTTON_B));
        assert!(is_controller_key(0x0000_0101, KEYCODE_BUTTON_MODE));
        assert!(!is_controller_key(0x0000_0101, 4));
        assert!(!is_controller_key(0x0000_0101, KEYCODE_BUTTON_A - 1));
        assert!(!is_controller_key(0x0000_0101, KEYCODE_BUTTON_MODE + 1));
        assert!(is_controller_key(SOURCE_GAMEPAD | 0x0000_0101, 4));
    }

    #[test]
    fn triggers_as_either_axis_pair() {
        let t = Instant::now();
        let mut s = PadState::default();
        let tr = |s: &mut PadState, a: Axes| {
            s.on_axes(1, a);
            let p = s.publish(t, true).unwrap();
            (p.left_trigger, p.right_trigger)
        };
        // LTRIGGER/RTRIGGER (most), BRAKE/GAS (Xbox on some Android versions), or both
        // (the larger counts).
        assert_eq!(tr(&mut s, Axes { ltrigger: 0.4, rtrigger: 0.6, ..Axes::default() }), (0.4, 0.6));
        assert_eq!(tr(&mut s, Axes { brake: 0.4, gas: 0.6, ..Axes::default() }), (0.4, 0.6));
        assert_eq!(tr(&mut s, Axes { ltrigger: 0.2, brake: 0.7, rtrigger: 0.9, gas: 0.1, ..Axes::default() }), (0.7, 0.9));
        // Out of range, negative (a trigger centred at -1 on a badly mapped controller),
        // not a number.
        assert_eq!(tr(&mut s, Axes { ltrigger: 1.5, rtrigger: -1.0, ..Axes::default() }), (1.0, 0.0));
        assert_eq!(tr(&mut s, Axes { ltrigger: f32::NAN, rtrigger: f32::INFINITY, ..Axes::default() }), (0.0, 0.0));
    }

    #[test]
    fn sticks_at_every_extreme() {
        let t = Instant::now();
        let mut s = PadState::default();
        for v in [-1.0f32, -0.5, 0.0, 0.5, 1.0] {
            s.on_axes(1, Axes { x: v, y: v, z: v, rz: v, ..Axes::default() });
            let p = s.publish(t, true).unwrap();
            assert_eq!([p.left_x, p.left_y, p.right_x, p.right_y], [-v; 4]);
        }
        for (v, want) in [(f32::NEG_INFINITY, 0.0), (-7.0, 1.0), (7.0, -1.0), (-0.0, 0.0)] {
            s.on_axes(1, Axes { y: v, ..Axes::default() });
            assert_eq!(s.publish(t, true).unwrap().left_y, want, "{v}");
        }
        // A joystick event (the sticks) does not touch the buttons.
        s.on_key(1, KEYCODE_BUTTON_L1, true);
        s.on_axes(1, Axes { y: -1.0, ..Axes::default() });
        assert!(s.publish(t, true).unwrap().lb);
    }

    #[test]
    fn b_is_the_emergency_stop_even_when_tapped_between_two_states() {
        // Android delivers the controller's events in batches; the state goes out after
        // each batch. A B press and release in one batch used to leave B false in every
        // state sent, so the car never saw it.
        let c = TeleopConfig::default();
        let t0 = Instant::now();
        let mut s = PadState::default();
        let mut teleop = Teleop::default();
        s.on_axes(1, Axes::default());
        assert!(!teleop.on_gamepad(s.publish(t0, true).unwrap(), 0.0));
        s.on_key(1, KEYCODE_BUTTON_B, true);
        s.on_key(1, KEYCODE_BUTTON_B, false);
        let p = s.publish(t0 + REPEAT, true).unwrap();
        assert!(p.b, "the press is in the next state");
        assert!(teleop.on_gamepad(p, 0.05), "and engages the stop");
        // Only once: the state after says B is up again.
        let p = s.publish(t0 + 2 * REPEAT, false).unwrap();
        assert!(!p.b);
        assert!(!teleop.on_gamepad(p, 0.1));
        // Held down: one stop, then nothing new while held (the rising edge counts).
        s.on_key(1, KEYCODE_BUTTON_B, true);
        assert!(teleop.on_gamepad(s.publish(t0 + 3 * REPEAT, true).unwrap(), 0.15));
        for i in 4..10 {
            assert!(!teleop.on_gamepad(s.publish(t0 + i * REPEAT, false).unwrap(), 0.05 * i as f64));
        }
        // B with LB held still stops; the dead-man alone drives.
        s.on_key(1, KEYCODE_BUTTON_B, false);
        s.on_key(1, KEYCODE_BUTTON_L1, true);
        s.on_axes(1, Axes { y: -1.0, ..Axes::default() });
        teleop.on_gamepad(s.publish(t0 + 10 * REPEAT, true).unwrap(), 0.5);
        assert!(teleop.tick(&c, 0.5).is_some_and(|cmd| cmd.speed > 0.0));
        s.on_key(1, KEYCODE_BUTTON_B, true);
        assert!(teleop.on_gamepad(s.publish(t0 + 11 * REPEAT, true).unwrap(), 0.55));
    }

    #[test]
    fn a_b_press_before_the_car_listens_is_kept() {
        // While the car is starting (or the app has no focus) nothing is sent; a B pressed
        // then still reaches the car with the first state sent.
        let t0 = Instant::now();
        let mut s = PadState::default();
        s.on_key(1, KEYCODE_BUTTON_B, true);
        s.on_key(1, KEYCODE_BUTTON_B, false);
        s.reset(); // focus lost and back
        assert_eq!(s.take_disconnect(t0), None);
        assert!(s.publish(t0 + Duration::from_secs(5), false).unwrap().b);
        // A disconnect forgets it (the controller is gone, the car stops on its own).
        s.on_key(1, KEYCODE_BUTTON_B, true);
        s.on_key(1, KEYCODE_BUTTON_B, false);
        s.device_gone();
        assert!(!s.publish(t0, false).unwrap().b);
    }

    #[test]
    fn disconnect_mid_press() {
        // LB (the dead-man) and the throttle held when the controller is switched off: the
        // car gets one "disconnected" state, nothing held.
        let c = TeleopConfig::default();
        let t0 = Instant::now();
        let mut s = PadState::default();
        let mut teleop = Teleop::default();
        s.on_key(5, KEYCODE_BUTTON_L1, true);
        s.on_axes(5, Axes { y: -1.0, ..Axes::default() });
        teleop.on_gamepad(s.publish(t0, true).unwrap(), 0.0);
        assert!(teleop.tick(&c, 0.0).is_some_and(|cmd| cmd.speed > 0.0));
        s.check_devices(&[1, 2, 5]);
        assert!(s.publish(t0 + REPEAT, false).unwrap().lb, "still there");
        s.check_devices(&[1, 2]);
        let p = s.publish(t0 + 2 * REPEAT, false).unwrap();
        assert!(!p.connected && !p.lb && p.left_y == 0.0);
        teleop.on_gamepad(p, 0.1);
        assert_eq!(teleop.tick(&c, 0.1).map(|cmd| cmd.speed), Some(0.0), "one stop command");
        assert_eq!(teleop.tick(&c, 0.15), None);
        // Then silence until it comes back.
        assert_eq!(s.publish(t0 + Duration::from_secs(1), false), None);
        s.on_axes(5, Axes::default());
        assert!(s.publish(t0 + Duration::from_secs(2), false).unwrap().connected);
    }

    #[test]
    fn two_controllers_share_one_state() {
        // Controller 3 holds LB, controller 4 moves a stick (so it is the latest device).
        // Controller 3 is switched off: LB must not stay held. Regression: only the latest
        // device was checked, so controller 3 leaving went unnoticed and LB stayed down.
        let t0 = Instant::now();
        let mut s = PadState::default();
        s.on_key(3, KEYCODE_BUTTON_L1, true);
        s.on_axes(4, Axes { y: -0.5, ..Axes::default() });
        assert_eq!(s.device(), Some(4));
        let p = s.publish(t0, true).unwrap();
        assert!(p.lb && p.left_y == 0.5);
        s.check_devices(&[4]);
        let p = s.publish(t0 + REPEAT, false).unwrap();
        assert!(!p.connected && !p.lb);
        // Controller 4 carries on from a clean state.
        s.on_axes(4, Axes { y: -0.25, ..Axes::default() });
        let p = s.publish(t0 + 2 * REPEAT, true).unwrap();
        assert!(p.connected && !p.lb && p.left_y == 0.25);
        // Its own release counts as usual; both present: nothing happens.
        s.on_key(3, KEYCODE_BUTTON_L1, true);
        s.check_devices(&[3, 4, 9]);
        assert!(s.publish(t0 + 3 * REPEAT, true).unwrap().lb);
    }

    #[test]
    fn nothing_sent_while_unfocused_but_the_disconnect() {
        let t0 = Instant::now();
        let mut s = PadState::default();
        s.on_key(1, KEYCODE_BUTTON_L1, true);
        assert!(s.publish(t0, true).is_some());
        assert_eq!(s.take_disconnect(t0), None);
        s.device_gone();
        assert!(!s.take_disconnect(t0 + REPEAT).unwrap().connected);
        assert_eq!(s.take_disconnect(t0 + 2 * REPEAT), None);
        assert_eq!(s.publish(t0 + 3 * REPEAT, false), None, "sent once only");
        // A device gone that was never seen changes nothing.
        let mut s = PadState::default();
        s.check_devices(&[]);
        s.device_gone();
        assert_eq!(s.publish(t0, true), None);
    }

    fn layout(axes: &[i32]) -> AxisLayout {
        AxisLayout::from_axes(|a| axes.contains(&a))
    }

    /// The axes controllers report (InputDevice.getMotionRanges): through Android's key
    /// layout files (Vendor_*.kl) or, for a controller it has none for, Generic.kl,
    /// which passes Linux's axes on as they are.
    const XBOX_BLUETOOTH: &[i32] = &[AXIS_X, AXIS_Y, AXIS_Z, AXIS_RZ, AXIS_BRAKE, AXIS_GAS];
    const XBOX_NEWER: &[i32] = &[AXIS_X, AXIS_Y, AXIS_Z, AXIS_RZ, AXIS_BRAKE, AXIS_GAS, AXIS_LTRIGGER, AXIS_RTRIGGER];
    const PLAYSTATION: &[i32] = &[AXIS_X, AXIS_Y, AXIS_Z, AXIS_RZ, AXIS_LTRIGGER, AXIS_RTRIGGER];
    /// xpad clones and PlayStation pads on hid-playstation without their file: sticks on
    /// ABS_X/Y and ABS_RX/RY, triggers on ABS_Z/RZ.
    const LINUX: &[i32] = &[AXIS_X, AXIS_Y, AXIS_Z, AXIS_RX, AXIS_RY, AXIS_RZ];
    /// Generic HID pads (X, Y, Z, Rz usages), triggers as buttons.
    const HID_ZRZ: &[i32] = &[AXIS_X, AXIS_Y, AXIS_Z, AXIS_RZ];
    const HID_RXRY: &[i32] = &[AXIS_X, AXIS_Y, AXIS_RX, AXIS_RY];
    const RXRY_TRIGGERS: &[i32] = &[AXIS_X, AXIS_Y, AXIS_RX, AXIS_RY, AXIS_LTRIGGER, AXIS_RTRIGGER];

    #[test]
    fn layouts_from_the_axes_a_controller_reports() {
        let l = |right, triggers| AxisLayout { right, triggers };
        for (axes, want) in [
            (XBOX_BLUETOOTH, l(RightStick::ZRz, Triggers::Dedicated)),
            (XBOX_NEWER, l(RightStick::ZRz, Triggers::Dedicated)),
            (PLAYSTATION, l(RightStick::ZRz, Triggers::Dedicated)),
            (LINUX, l(RightStick::RxRy, Triggers::ZRz)),
            (HID_ZRZ, l(RightStick::ZRz, Triggers::Absent)),
            (HID_RXRY, l(RightStick::RxRy, Triggers::Absent)),
            (RXRY_TRIGGERS, l(RightStick::RxRy, Triggers::Dedicated)),
            (&[AXIS_X, AXIS_Y, AXIS_Z, AXIS_RX, AXIS_RY, AXIS_RZ, AXIS_LTRIGGER, AXIS_RTRIGGER], l(RightStick::ZRz, Triggers::Dedicated)),
            (&[AXIS_X, AXIS_Y, AXIS_LTRIGGER, AXIS_RTRIGGER], l(RightStick::Absent, Triggers::Dedicated)),
            (&[AXIS_X, AXIS_Y, AXIS_BRAKE, AXIS_RTRIGGER], l(RightStick::Absent, Triggers::Dedicated)),
            // One stick and a D-pad, or nothing known (no device, JNI failed): standard.
            (&[AXIS_X, AXIS_Y], AxisLayout::default()),
            (&[], AxisLayout::default()),
        ] {
            assert_eq!(layout(axes), want, "{axes:?}");
        }
        assert_eq!(AxisLayout::default(), l(RightStick::ZRz, Triggers::Dedicated));
    }

    /// The state for one MotionEvent of a controller with `axes`.
    fn state(axes: &[i32], a: Axes) -> Gamepad {
        let mut s = PadState::default();
        s.set_layout(4, layout(axes));
        s.on_axes(4, a);
        s.publish(Instant::now(), true).unwrap()
    }

    #[test]
    fn a_linux_mapped_pad_at_rest_steers_straight() {
        // Regression: the right stick was read from Z/RZ on every controller. A pad that
        // Android maps as Linux does has its triggers there, at -1 when released: the car
        // steered fully left whenever LB was held, and the right stick did nothing.
        let rest = Axes { z: -1.0, rz: -1.0, ..Axes::default() };
        let p = state(LINUX, rest);
        assert_eq!((p.right_x, p.right_y, p.left_trigger, p.right_trigger), (0.0, 0.0, 0.0, 0.0));
        let c = TeleopConfig::default();
        let mut teleop = Teleop::default();
        teleop.on_gamepad(Gamepad { lb: true, left_y: 0.5, ..p }, 0.0);
        assert_eq!(teleop.tick(&c, 0.0).unwrap().steer, 0.0, "straight ahead");
        // Its right stick steers.
        let p = state(LINUX, Axes { rx: 1.0, ry: -0.5, ..rest });
        assert_eq!((p.right_x, p.right_y), (-1.0, 0.5));
        teleop.on_gamepad(Gamepad { lb: true, ..p }, 0.05);
        assert!(teleop.tick(&c, 0.05).unwrap().steer < 0.0, "right");
        // Its triggers: -1..1 is 0..1.
        let p = state(LINUX, Axes { z: 0.0, rz: 1.0, ..Axes::default() });
        assert_eq!((p.left_trigger, p.right_trigger, p.right_x), (0.5, 1.0, 0.0));
    }

    #[test]
    fn every_layout_reads_its_own_axes() {
        // Every axis at a value of its own: each layout takes the right ones and nothing
        // else moves.
        let a = Axes { x: 0.1, y: 0.2, z: 0.3, rz: 0.4, rx: 0.5, ry: 0.6, ltrigger: 0.7, rtrigger: 0.8, brake: 0.25, gas: 0.9 };
        let sticks = |p: &Gamepad| (p.left_x, p.left_y, p.right_x, p.right_y);
        let triggers = |p: &Gamepad| (p.left_trigger, p.right_trigger);
        for axes in [XBOX_BLUETOOTH, XBOX_NEWER, PLAYSTATION] {
            let p = state(axes, a);
            assert_eq!(sticks(&p), (-0.1, -0.2, -0.3, -0.4), "{axes:?}");
            assert_eq!(triggers(&p), (0.7, 0.9), "{axes:?}: the larger of LTRIGGER/BRAKE, RTRIGGER/GAS");
        }
        let p = state(LINUX, a);
        assert_eq!(sticks(&p), (-0.1, -0.2, -0.5, -0.6));
        assert_eq!(triggers(&p), (0.65, 0.7));
        let p = state(HID_ZRZ, a);
        assert_eq!((sticks(&p), triggers(&p)), ((-0.1, -0.2, -0.3, -0.4), (0.0, 0.0)));
        let p = state(HID_RXRY, a);
        assert_eq!((sticks(&p), triggers(&p)), ((-0.1, -0.2, -0.5, -0.6), (0.0, 0.0)));
        let p = state(RXRY_TRIGGERS, a);
        assert_eq!((sticks(&p), triggers(&p)), ((-0.1, -0.2, -0.5, -0.6), (0.7, 0.9)));
        let p = state(&[AXIS_X, AXIS_Y, AXIS_LTRIGGER, AXIS_RTRIGGER], a);
        assert_eq!((p.right_x, p.right_y), (0.0, 0.0), "no right stick");
        // Out of range and not a number, on the RX/RY and Z/RZ readings too.
        let p = state(LINUX, Axes { rx: f32::NAN, ry: 9.0, z: f32::INFINITY, rz: -9.0, ..Axes::default() });
        assert_eq!((p.right_x, p.right_y, p.left_trigger, p.right_trigger), (0.0, -1.0, 0.5, 0.0));
    }

    #[test]
    fn each_controller_keeps_its_layout_until_it_goes() {
        let mut s = PadState::default();
        assert!(!s.knows_layout(1));
        s.set_layout(1, layout(LINUX));
        s.set_layout(2, layout(PLAYSTATION));
        assert!(s.knows_layout(1) && s.knows_layout(2));
        // Two controllers at once: each read with its own.
        s.on_axes(1, Axes { rx: 1.0, z: -1.0, rz: -1.0, ..Axes::default() });
        assert_eq!(s.publish(Instant::now(), true).unwrap().right_x, -1.0);
        s.on_axes(2, Axes { z: 0.5, rx: 1.0, ..Axes::default() });
        assert_eq!(s.publish(Instant::now(), true).unwrap().right_x, -0.5);
        // One without a layout yet: the standard one.
        s.on_axes(3, Axes { z: 0.25, rx: 1.0, ..Axes::default() });
        assert_eq!(s.publish(Instant::now(), true).unwrap().right_x, -0.25);
        // Gone: forgotten (Android does not give its id to another device, but a
        // controller that comes back is asked again).
        s.check_devices(&[2, 3]);
        assert!(!s.knows_layout(1) && s.knows_layout(2));
        s.set_layout(2, layout(LINUX));
        s.on_axes(2, Axes { rx: 1.0, z: -1.0, rz: -1.0, ..Axes::default() });
        assert_eq!(s.publish(Instant::now(), true).unwrap().right_x, -1.0, "replaced");
    }
}
