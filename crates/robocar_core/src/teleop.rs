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
        self.pad.is_some_and(|(p, t)| p.connected && now - t <= c.joy_timeout)
    }

    /// LB is held on a connected controller.
    pub fn driving(&self) -> bool {
        self.active
    }

    /// One control cycle: the command to send, if any.
    pub fn tick(&mut self, c: &TeleopConfig, now: f64) -> Option<Cmd> {
        let cmd = self.pad.filter(|(p, t)| p.connected && p.lb && now - *t <= c.joy_timeout).map(|(p, _)| {
            let speed = if p.rb { c.turbo_speed } else { c.max_speed };
            let flip = |invert: bool| if invert { -1.0 } else { 1.0 };
            // A stick at rest sits a little off the centre: within the dead zone it is
            // straight ahead, exactly, which is also what lets the heading hold engage.
            let stick = if (p.right_x as f64).abs() < c.deadzone { 0.0 } else { p.right_x as f64 };
            Cmd { speed: p.left_y as f64 * speed * flip(c.invert_throttle), steer: stick * c.max_steering * flip(c.invert_steering) }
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
        let c = TeleopConfig::default();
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
}
