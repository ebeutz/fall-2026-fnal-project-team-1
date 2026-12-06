//! Driving with the game controller (was `robocar-teleop`).
//!
//! While LB (the dead-man button) is held, every control cycle gives a command: speed =
//! left stick up/down x `max_speed` (`turbo_speed` while RB is held too), steering angle =
//! right stick left/right x `max_steering` (left positive, as the VESC driver expects),
//! exactly 0 within `deadzone` of the centre.
//! Releasing LB, or the controller going quiet for `joy_timeout`, gives one zero command
//! and then nothing, so the navigator can drive.
//!
//! Changes from the Pi: Android reports a standard gamepad, so there are no axis and
//! button numbers to configure. B engages the emergency stop (released on the phone's screen or the website),
//! whatever else is held. Android sends the controller's state when it changes, not 20
//! times a second as the Linux joystick node did: the app repeats the latest state (see
//! [`crate::car::Car::on_gamepad`]), and `joy_timeout` counts from the last time it did.

use crate::config::TeleopConfig;
use crate::msgs::{Cmd, Gamepad};

/// The controller counts as gone after this long without its state, whatever
/// `joy_timeout` says, s: the app repeats it 20 times a second, so a longer silence is a
/// controller (or an app thread) that has stopped, and its last state is not a dead-man's
/// button held.
pub const MAX_JOY_AGE: f64 = 1.0;

/// `joy_timeout` as used: at most `MAX_JOY_AGE`, the shipped 0.5 s if it is not a number.
fn joy_timeout(c: &TeleopConfig) -> f64 {
    if c.joy_timeout.is_nan() {
        TeleopConfig::default().joy_timeout
    } else {
        c.joy_timeout.min(MAX_JOY_AGE)
    }
}

/// A stick's axis as a number in -1..=1. Some drivers report a little beyond 1, and a
/// broken one anything: that must not ask for more than the full-stick speed (the governor
/// would allow up to its own `max_speed`, 2 m/s as shipped). An axis that is not a number is centred.
fn axis(a: f32) -> f64 {
    if a.is_finite() {
        (a as f64).clamp(-1.0, 1.0)
    } else {
        0.0
    }
}

#[derive(Debug, Default)]
pub struct Teleop {
    pad: Option<(Gamepad, f64)>,
    active: bool,
    b_was_down: bool,
}

impl Teleop {
    /// The controller's state, at `now` (s). Returns true when B was just pressed: engage
    /// the emergency stop.
    pub fn on_gamepad(&mut self, pad: Gamepad, now: f64) -> bool {
        let pressed = pad.b && pad.connected && !self.b_was_down;
        self.b_was_down = pad.b && pad.connected;
        self.pad = Some((pad, now));
        pressed
    }

    /// The controller is connected and was heard from within `joy_timeout`.
    pub fn connected(&self, c: &TeleopConfig, now: f64) -> bool {
        self.pad.is_some_and(|(p, t)| p.connected && now - t <= joy_timeout(c))
    }

    /// LB is held on a connected controller.
    pub fn driving(&self) -> bool {
        self.active
    }

    /// One control cycle: the command to send, if any.
    pub fn tick(&mut self, c: &TeleopConfig, now: f64) -> Option<Cmd> {
        let cmd = self.pad.filter(|(p, t)| p.connected && p.lb && now - *t <= joy_timeout(c)).map(|(p, _)| {
            // A negative speed or angle in the settings is a magnitude: which way the stick
            // drives is `invert_throttle` and `invert_steering`, not a sign somewhere else.
            let speed = if p.rb { c.turbo_speed } else { c.max_speed }.abs();
            let flip = |invert: bool| if invert { -1.0 } else { 1.0 };
            // A stick at rest sits a little off the centre: within the dead zone it is
            // straight ahead, exactly, which is also what lets the heading hold engage.
            let stick = axis(p.right_x);
            let stick = if stick.abs() < c.deadzone { 0.0 } else { stick };
            Cmd { speed: axis(p.left_y) * speed * flip(c.invert_throttle), steer: stick * c.max_steering.abs() * flip(c.invert_steering) }
        });
        match cmd {
            Some(cmd) => {
                self.active = true;
                Some(cmd)
            }
            None if self.active => {
                self.active = false;
                Some(Cmd::default())
            }
            None => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dead_man_turbo_and_one_zero_on_release() {
        let c = TeleopConfig { turbo_speed: 2.5, ..TeleopConfig::default() };
        let mut t = Teleop::default();
        assert_eq!(t.tick(&c, 0.0), None);
        let pad = Gamepad { connected: true, lb: true, left_y: 0.5, right_x: -1.0, ..Default::default() };
        t.on_gamepad(pad, 0.0);
        assert_eq!(t.tick(&c, 0.05), Some(Cmd { speed: 0.5, steer: -0.4 }));
        t.on_gamepad(Gamepad { rb: true, ..pad }, 0.1);
        assert_eq!(t.tick(&c, 0.1).unwrap().speed, 1.25);
        // Not heard from for joy_timeout: one zero, then silence.
        assert_eq!(t.tick(&c, 0.7), Some(Cmd::default()));
        assert_eq!(t.tick(&c, 0.75), None);
        t.on_gamepad(pad, 1.0);
        assert!(t.tick(&c, 1.0).is_some());
        t.on_gamepad(Gamepad { lb: false, ..pad }, 1.05);
        assert_eq!(t.tick(&c, 1.05), Some(Cmd::default()));
        assert_eq!(t.tick(&c, 1.1), None);
        // Disconnected with LB held: no command.
        t.on_gamepad(Gamepad { connected: false, ..pad }, 1.2);
        assert_eq!(t.tick(&c, 1.2), None);
    }

    #[test]
    fn a_stick_at_rest_is_straight_ahead() {
        let c = TeleopConfig::default();
        let mut t = Teleop::default();
        let pad = Gamepad { connected: true, lb: true, left_y: 0.5, right_x: 0.05, ..Default::default() };
        t.on_gamepad(pad, 0.0);
        assert_eq!(t.tick(&c, 0.0).unwrap().steer, 0.0);
        t.on_gamepad(Gamepad { right_x: 0.1, ..pad }, 0.05);
        assert!((t.tick(&c, 0.05).unwrap().steer - 0.04).abs() < 1e-6);
    }

    #[test]
    fn b_engages_the_stop_once_per_press() {
        let mut t = Teleop::default();
        let b = Gamepad { connected: true, b: true, ..Default::default() };
        assert!(t.on_gamepad(b, 0.0));
        assert!(!t.on_gamepad(b, 0.05), "still held");
        assert!(!t.on_gamepad(Gamepad { b: false, ..b }, 0.1));
        assert!(t.on_gamepad(b, 0.2));
    }

    /// A tap of B that lasts one controller sample, pressed and let go before the control
    /// loop ticks, still engages the stop: the press is reported by the sample itself, not
    /// found later by `tick`. (The app used to lose a press and release that arrived in one
    /// input batch before it ever reached here.)
    #[test]
    fn a_one_sample_tap_of_b_engages_the_stop() {
        let c = TeleopConfig::default();
        let mut t = Teleop::default();
        let b = Gamepad { connected: true, lb: true, b: true, ..Default::default() };
        assert!(t.on_gamepad(b, 0.0), "the tap is the stop");
        assert!(!t.on_gamepad(Gamepad { b: false, ..b }, 0.001));
        let _ = t.tick(&c, 0.05);
        // The next tap is a press again.
        assert!(t.on_gamepad(b, 0.06));
    }

    fn pad(left_y: f32, right_x: f32) -> Gamepad {
        Gamepad { connected: true, lb: true, left_y, right_x, ..Default::default() }
    }

    /// LB let go mid-drive, with the stick still forward: one zero, then nothing (the
    /// navigator may drive). LB pressed again: driving again. RB alone drives nothing.
    #[test]
    fn the_dead_man_button_let_go_mid_drive() {
        let c = TeleopConfig::default();
        let mut t = Teleop::default();
        t.on_gamepad(pad(1.0, 0.0), 0.0);
        assert_eq!(t.tick(&c, 0.0), Some(Cmd { speed: 1.0, steer: 0.0 }));
        assert!(t.driving());
        t.on_gamepad(Gamepad { lb: false, ..pad(1.0, 0.0) }, 0.05);
        assert_eq!(t.tick(&c, 0.05), Some(Cmd::default()));
        assert!(!t.driving());
        for now in [0.1, 0.15, 0.2] {
            t.on_gamepad(Gamepad { lb: false, rb: true, ..pad(1.0, 1.0) }, now);
            assert_eq!(t.tick(&c, now), None, "LB up, RB and the sticks held");
        }
        t.on_gamepad(pad(0.5, 0.0), 0.25);
        assert_eq!(t.tick(&c, 0.25), Some(Cmd { speed: 0.5, steer: 0.0 }));
    }

    /// The controller disconnects (Android says so) or goes quiet (out of range, the app's
    /// input stops): one zero, then nothing, and B on a disconnected controller is no stop.
    /// Heard again: driving again.
    #[test]
    fn disconnected_or_quiet_controllers_stop_driving() {
        let c = TeleopConfig::default();
        let mut t = Teleop::default();
        t.on_gamepad(pad(1.0, 0.0), 0.0);
        assert!(t.tick(&c, 0.0).is_some() && t.connected(&c, 0.0));
        assert!(!t.on_gamepad(Gamepad { connected: false, b: true, ..pad(1.0, 0.0) }, 0.05), "B on a disconnected controller");
        assert_eq!(t.tick(&c, 0.05), Some(Cmd::default()));
        assert_eq!(t.tick(&c, 0.1), None);
        assert!(!t.connected(&c, 0.1));
        // Back, then quiet: the last state counts for joy_timeout, exactly, and no longer.
        t.on_gamepad(pad(1.0, 0.0), 1.0);
        assert!(t.tick(&c, 1.0).is_some());
        assert_eq!(t.tick(&c, 1.0 + c.joy_timeout), Some(Cmd { speed: 1.0, steer: 0.0 }));
        assert_eq!(t.tick(&c, 1.0 + c.joy_timeout + 0.01), Some(Cmd::default()));
        assert_eq!(t.tick(&c, 5.0), None);
        // A state stamped after the tick that reads it (another thread): fresh.
        t.on_gamepad(pad(1.0, 0.0), 6.0);
        assert!(t.tick(&c, 5.99).is_some());
    }

    /// The dead zone, the full stick, turbo and the invert flags, across the stick's range.
    #[test]
    fn deadzone_turbo_and_invert_flags() {
        for invert_throttle in [false, true] {
            for invert_steering in [false, true] {
                let c = TeleopConfig { invert_throttle, invert_steering, ..TeleopConfig::default() };
                let (ft, fs) = (if invert_throttle { -1.0 } else { 1.0 }, if invert_steering { -1.0 } else { 1.0 });
                for k in -20..=20 {
                    let x = k as f32 / 20.0;
                    for rb in [false, true] {
                        let mut t = Teleop::default();
                        t.on_gamepad(Gamepad { rb, ..pad(x, x) }, 0.0);
                        let cmd = t.tick(&c, 0.0).unwrap();
                        let full = if rb { c.turbo_speed } else { c.max_speed };
                        assert!((cmd.speed - ft * x as f64 * full).abs() < 1e-6, "{x} {rb}: {cmd:?}");
                        let want = if (x as f64).abs() < c.deadzone { 0.0 } else { fs * x as f64 * c.max_steering };
                        assert!((cmd.steer - want).abs() < 1e-6, "{x}: {cmd:?}");
                        assert!(cmd.speed.abs() <= full + 1e-9 && cmd.steer.abs() <= c.max_steering + 1e-9);
                    }
                }
            }
        }
    }

    /// A stick reported beyond its range, or not a number (a broken driver), asks for no
    /// more than the full stick: before, 5.0 forward asked for 5 m/s and the governor let
    /// 3 m/s through. A NaN axis is centred.
    #[test]
    fn a_stick_beyond_its_range_is_full_stick() {
        let c = TeleopConfig::default();
        for (y, x, speed, steer) in [
            (5.0, -7.0, 1.0, -0.4),
            (-5.0, 7.0, -1.0, 0.4),
            (1.0001, 0.0, 1.0, 0.0),
            (f32::NAN, f32::NAN, 0.0, 0.0),
            (f32::INFINITY, f32::NEG_INFINITY, 0.0, 0.0),
        ] {
            let mut t = Teleop::default();
            t.on_gamepad(pad(y, x), 0.0);
            let cmd = t.tick(&c, 0.0).unwrap();
            assert!((cmd.speed - speed).abs() < 1e-6 && (cmd.steer - steer).abs() < 1e-6, "{y} {x}: {cmd:?}");
        }
    }

    /// `[teleop]` values that make no sense: a negative speed or steering is a magnitude
    /// (the invert flags say which way), a `joy_timeout` of `inf` or 1e9 does not keep a
    /// silent controller's LB held for ever (at most `MAX_JOY_AGE`), and one that is not a
    /// number is the shipped one. A speed that is not a number gives a command the
    /// governor refuses (it stops).
    #[test]
    fn nonsense_teleop_settings() {
        let c = TeleopConfig { max_speed: -1.0, max_steering: -0.4, turbo_speed: -2.5, ..TeleopConfig::default() };
        let mut t = Teleop::default();
        t.on_gamepad(pad(0.5, 1.0), 0.0);
        assert_eq!(t.tick(&c, 0.0), Some(Cmd { speed: 0.5, steer: 0.4 }));
        t.on_gamepad(Gamepad { rb: true, ..pad(0.5, 1.0) }, 0.0);
        assert_eq!(t.tick(&c, 0.0).unwrap().speed, 1.25);
        for (timeout, quiet_after) in [(f64::INFINITY, MAX_JOY_AGE), (1e9, MAX_JOY_AGE), (f64::NAN, 0.5), (0.2, 0.2), (-1.0, -1.0)] {
            let c = TeleopConfig { joy_timeout: timeout, ..TeleopConfig::default() };
            let mut t = Teleop::default();
            t.on_gamepad(pad(1.0, 0.0), 0.0);
            let first = t.tick(&c, 0.0);
            if quiet_after < 0.0 {
                assert_eq!(first, None, "joy_timeout {timeout}: never fresh");
                continue;
            }
            assert_eq!(first, Some(Cmd { speed: 1.0, steer: 0.0 }), "joy_timeout {timeout}");
            assert!(t.tick(&c, quiet_after).is_some_and(|c| c.speed == 1.0), "joy_timeout {timeout}");
            assert_eq!(t.tick(&c, quiet_after + 0.01), Some(Cmd::default()), "joy_timeout {timeout}");
            assert!(!t.connected(&c, quiet_after + 0.01));
        }
        let c = TeleopConfig { max_speed: f64::NAN, ..TeleopConfig::default() };
        let mut t = Teleop::default();
        t.on_gamepad(pad(1.0, 0.0), 0.0);
        assert!(t.tick(&c, 0.0).unwrap().speed.is_nan());
    }
}
