//! Driving from the website's drive page (`/drive`): an input source beside the game
//! controller ([`crate::teleop`]), with the same limits.
//!
//! The page sends a command about 10 times a second while a finger, a mouse button or a
//! key is held, and one "let go" when released. Each command is like the controller's
//! state with LB held: speed = throttle (-1..1) x `[teleop] max_speed` (`turbo_speed` only
//! if `web_turbo` allows it), steering = steer (-1..1, + = right) x `max_steering`, exactly
//! straight within `deadzone`. A command older than `web_timeout` (0.4 s) is a driver gone
//! (the tab hidden or closed, the Wi-Fi lost, the phone locked): one zero, then nothing, as
//! when LB is let go, and the car says so.
//!
//! One browser drives at a time: the first to send a command holds the slot until it has
//! sent nothing for [`SLOT_IDLE`]; another one is refused ("192.168.1.23 is driving")
//! meanwhile. Who wins ([`crate::control::Control::tick`]): the controller with LB held,
//! then the website, then the navigator. The controller taking over while the website
//! holds its stick makes the website wait until its stick is let go or centred (no surprise
//! drive-off when LB is released). The governor limits whatever is sent, and the emergency
//! stop holds against all of it, as for the controller.

use crate::config::{TeleopConfig, WEB_TIMEOUT_RANGE};
use crate::msgs::Cmd;

/// The website's driver slot is free once its holder has sent nothing for this long, s.
pub const SLOT_IDLE: f64 = 5.0;

/// What the car says when a browser starts driving, and when one stops sending while it
/// drove.
pub const WEB_DRIVING_ALERT: &str = "Website driving.";
pub const WEB_GONE_ALERT: &str = "Website driver gone. Stopping.";

/// One command from the drive page: the stick, as fractions of full.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RemoteInput {
    /// -1 (full reverse) to 1 (full forward).
    pub throttle: f64,
    /// -1 (full left) to 1 (full right).
    pub steer: f64,
    /// Turbo asked for (granted only with `[teleop] web_turbo`).
    pub turbo: bool,
}

/// The website's driving as one browser sees it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RemoteView {
    /// Website driving is on here (`[teleop] web_driving`, and a car that has it).
    pub enabled: bool,
    /// `web_timeout`, s, as used.
    pub timeout: f64,
    /// Turbo is allowed from the website.
    pub turbo: bool,
    /// Who holds the driver slot (their address), if anyone does.
    pub holder: Option<String>,
    /// That is the browser asking.
    pub you: bool,
    /// The website's commands drive the car now (not held back by the controller).
    pub driving: bool,
    /// The game controller drives (LB held): the website waits.
    pub controller: bool,
}

/// `web_timeout` as used: within `WEB_TIMEOUT_RANGE`, the shipped 0.4 s if not a number.
pub fn timeout(c: &TeleopConfig) -> f64 {
    if c.web_timeout.is_nan() {
        TeleopConfig::default().web_timeout
    } else {
        c.web_timeout.clamp(*WEB_TIMEOUT_RANGE.start(), *WEB_TIMEOUT_RANGE.end())
    }
}

/// A fraction of full stick: within -1..=1, 0 if not a number.
fn unit(v: f64) -> f64 {
    if v.is_finite() {
        v.clamp(-1.0, 1.0)
    } else {
        0.0
    }
}

#[derive(Debug)]
struct Holder {
    /// The browser's session (a random cookie), and its address for people to read.
    id: String,
    label: String,
    /// Its last command, s.
    last: f64,
}

#[derive(Debug, Default)]
pub struct Remote {
    holder: Option<Holder>,
    /// The latest command held, and when it came (None: let go).
    input: Option<(RemoteInput, f64)>,
    /// Its commands are being sent.
    active: bool,
    /// The controller took over while the website held its stick: nothing from the
    /// website until it lets go or centres the throttle.
    overridden: bool,
    alerts: Vec<String>,
}

impl Remote {
    /// A command from the browser `id` (`label`: its address) at `now` (s); `None`: let go.
    /// Refused when website driving is off or another browser holds the slot.
    pub fn on_input(&mut self, c: &TeleopConfig, id: &str, label: &str, input: Option<RemoteInput>, now: f64) -> Result<(), String> {
        if !c.web_driving {
            return Err("website driving is off ([teleop] web_driving)".into());
        }
        if id.is_empty() {
            return Err("no session: allow cookies for the car's page".into());
        }
        match &self.holder {
            Some(h) if h.id != id && self.holds(h, now) => return Err(format!("{} is driving", h.label)),
            Some(h) if h.id == id => {}
            _ => {
                // A new driver: whatever the last one held is not theirs.
                if self.holder.is_some() {
                    log::warn!("website: {label} takes the driver slot");
                }
                self.input = None;
                self.alerts.push(WEB_DRIVING_ALERT.into());
            }
        }
        self.holder = Some(Holder { id: id.to_string(), label: label.to_string(), last: now });
        self.input = input.map(|i| (i, now));
        Ok(())
    }

    fn holds(&self, h: &Holder, now: f64) -> bool {
        now - h.last <= SLOT_IDLE
    }

    /// The website's driving as the browser `id` sees it.
    pub fn view(&self, c: &TeleopConfig, id: &str, controller: bool, now: f64) -> RemoteView {
        let holder = self.holder.as_ref().filter(|h| self.holds(h, now));
        RemoteView {
            enabled: c.web_driving,
            timeout: timeout(c),
            turbo: c.web_turbo,
            holder: holder.map(|h| h.label.clone()),
            you: holder.is_some_and(|h| !id.is_empty() && h.id == id),
            driving: self.active,
            controller,
        }
    }

    /// Its commands drive the car.
    pub fn driving(&self) -> bool {
        self.active
    }

    /// Who drives from the website now (their address), for the screen.
    pub fn driver(&self) -> Option<&str> {
        self.holder.as_ref().filter(|_| self.active).map(|h| h.label.as_str())
    }

    /// What happened that the car should say.
    pub fn take_alerts(&mut self) -> Vec<String> {
        std::mem::take(&mut self.alerts)
    }

    /// One control cycle: the command to send, if any. `controller`: the game controller
    /// drives this cycle (it wins).
    pub fn tick(&mut self, c: &TeleopConfig, controller: bool, now: f64) -> Option<Cmd> {
        if !c.web_driving {
            self.input = None;
        }
        let fresh = self.input.filter(|(_, t)| now - *t <= timeout(c)).map(|(i, _)| i);
        if self.input.is_some() && fresh.is_none() {
            // Gone without letting go: the page stopped sending.
            self.input = None;
            if self.active && !controller {
                log::warn!("website: no command for {:.1} s, stopping", timeout(c));
                self.alerts.push(WEB_GONE_ALERT.into());
            }
        }
        if controller {
            // The controller's command goes out instead; its release gives the zero.
            self.overridden |= fresh.is_some_and(|i| unit(i.throttle) != 0.0);
            self.active = false;
            return None;
        }
        if self.overridden && fresh.is_none_or(|i| unit(i.throttle) == 0.0) {
            self.overridden = false;
        }
        let cmd = fresh.filter(|_| !self.overridden).map(|i| {
            let speed = if i.turbo && c.web_turbo { c.turbo_speed } else { c.max_speed }.abs();
            let steer = unit(i.steer);
            let steer = if steer.abs() < c.deadzone { 0.0 } else { steer };
            // The VESC driver's angles are + = left.
            Cmd { speed: unit(i.throttle) * speed, steer: -steer * c.max_steering.abs() }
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

    fn cfg() -> TeleopConfig {
        TeleopConfig::default()
    }

    fn input(throttle: f64, steer: f64) -> Option<RemoteInput> {
        Some(RemoteInput { throttle, steer, turbo: false })
    }

    #[test]
    fn drives_within_the_limits_and_one_zero_on_let_go() {
        let c = cfg();
        let mut r = Remote::default();
        assert_eq!(r.tick(&c, false, 0.0), None);
        r.on_input(&c, "a", "10.0.0.2", input(0.5, 1.0), 0.0).unwrap();
        assert_eq!(r.tick(&c, false, 0.05), Some(Cmd { speed: 0.5, steer: -0.4 }));
        assert!(r.driving() && r.driver() == Some("10.0.0.2"));
        r.on_input(&c, "a", "10.0.0.2", input(-1.0, -0.5), 0.1).unwrap();
        assert_eq!(r.tick(&c, false, 0.1), Some(Cmd { speed: -1.0, steer: 0.2 }));
        // Within the dead zone: straight ahead, exactly.
        r.on_input(&c, "a", "10.0.0.2", input(1.0, 0.05), 0.15).unwrap();
        assert_eq!(r.tick(&c, false, 0.15), Some(Cmd { speed: 1.0, steer: 0.0 }));
        r.on_input(&c, "a", "10.0.0.2", None, 0.2).unwrap();
        assert_eq!(r.tick(&c, false, 0.2), Some(Cmd::default()));
        assert_eq!(r.tick(&c, false, 0.25), None);
        assert_eq!(r.take_alerts(), [WEB_DRIVING_ALERT], "let go is no driver gone");
    }

    /// No command for `web_timeout`: one zero, then nothing, and the car says so.
    #[test]
    fn a_silent_page_stops_after_the_timeout() {
        let c = cfg();
        let mut r = Remote::default();
        r.on_input(&c, "a", "x", input(1.0, 0.0), 1.0).unwrap();
        assert!(r.tick(&c, false, 1.0).is_some());
        assert_eq!(r.tick(&c, false, 1.0 + c.web_timeout).unwrap().speed, 1.0, "exactly the timeout: still fresh");
        assert_eq!(r.tick(&c, false, 1.0 + c.web_timeout + 0.01), Some(Cmd::default()));
        assert_eq!(r.tick(&c, false, 1.5), None);
        assert_eq!(r.take_alerts(), [WEB_DRIVING_ALERT, WEB_GONE_ALERT]);
        // The same browser again: no new "Website driving."
        r.on_input(&c, "a", "x", input(1.0, 0.0), 2.0).unwrap();
        assert!(r.tick(&c, false, 2.0).is_some());
        assert!(r.take_alerts().is_empty());
    }

    /// Steering, speed and turbo that are not numbers or out of range ask for no more than
    /// the full stick; turbo only where allowed.
    #[test]
    fn nonsense_is_clamped_and_turbo_is_refused_unless_allowed() {
        for (throttle, steer, speed, angle) in [
            (5.0, -7.0, 1.0, 0.4),
            (-5.0, 7.0, -1.0, -0.4),
            (f64::NAN, f64::NAN, 0.0, 0.0),
            (f64::INFINITY, f64::NEG_INFINITY, 0.0, 0.0),
        ] {
            let mut r = Remote::default();
            r.on_input(&cfg(), "a", "x", input(throttle, steer), 0.0).unwrap();
            let cmd = r.tick(&cfg(), false, 0.0).unwrap();
            assert!((cmd.speed - speed).abs() < 1e-9 && (cmd.steer - angle).abs() < 1e-9, "{throttle} {steer}: {cmd:?}");
        }
        let turbo = Some(RemoteInput { throttle: 1.0, steer: 0.0, turbo: true });
        let mut r = Remote::default();
        r.on_input(&cfg(), "a", "x", turbo, 0.0).unwrap();
        assert_eq!(r.tick(&cfg(), false, 0.0).unwrap().speed, cfg().max_speed, "no turbo by default");
        let allowed = TeleopConfig { web_turbo: true, ..cfg() };
        assert_eq!(r.tick(&allowed, false, 0.0).unwrap().speed, allowed.turbo_speed);
        // A negative speed in the settings is a magnitude, as for the controller.
        let c = TeleopConfig { max_speed: -0.5, max_steering: -0.3, ..cfg() };
        r.on_input(&c, "a", "x", input(1.0, 1.0), 0.1).unwrap();
        assert_eq!(r.tick(&c, false, 0.1), Some(Cmd { speed: 0.5, steer: -0.3 }));
    }

    /// One browser at a time: another is refused until the first has been quiet for
    /// SLOT_IDLE, then it takes over (and the car says so).
    #[test]
    fn one_driver_at_a_time() {
        let c = cfg();
        let mut r = Remote::default();
        r.on_input(&c, "a", "10.0.0.2", input(1.0, 0.0), 0.0).unwrap();
        let _ = r.take_alerts();
        let e = r.on_input(&c, "b", "10.0.0.3", input(1.0, 0.0), 0.1).unwrap_err();
        assert!(e.contains("10.0.0.2 is driving"), "{e}");
        assert!(r.view(&c, "a", false, 0.1).you && !r.view(&c, "b", false, 0.1).you);
        assert_eq!(r.view(&c, "b", false, 0.1).holder.as_deref(), Some("10.0.0.2"));
        r.on_input(&c, "a", "10.0.0.2", None, 1.0).unwrap();
        assert!(r.on_input(&c, "b", "10.0.0.3", input(1.0, 0.0), 1.0 + SLOT_IDLE).is_err());
        r.on_input(&c, "b", "10.0.0.3", input(0.5, 0.0), 1.1 + SLOT_IDLE).unwrap();
        assert_eq!(r.take_alerts(), [WEB_DRIVING_ALERT]);
        assert_eq!(r.tick(&c, false, 1.1 + SLOT_IDLE).unwrap().speed, 0.5);
        assert!(r.on_input(&c, "a", "10.0.0.2", input(1.0, 0.0), 1.2 + SLOT_IDLE).is_err());
        // No session, or website driving off: refused.
        assert!(Remote::default().on_input(&c, "", "x", input(1.0, 0.0), 0.0).is_err());
        let off = TeleopConfig { web_driving: false, ..c };
        assert!(Remote::default().on_input(&off, "a", "x", input(1.0, 0.0), 0.0).unwrap_err().contains("off"));
        assert!(!Remote::default().view(&off, "a", false, 0.0).enabled);
    }

    /// The controller wins: the website's commands wait while it drives, and after it
    /// until the website's throttle is centred or let go.
    #[test]
    fn the_controller_wins_and_the_website_must_let_go_first() {
        let c = cfg();
        let mut r = Remote::default();
        r.on_input(&c, "a", "x", input(1.0, 0.0), 0.0).unwrap();
        assert!(r.tick(&c, false, 0.0).is_some());
        for k in 1..5 {
            let t = k as f64 * 0.05;
            r.on_input(&c, "a", "x", input(1.0, 0.0), t).unwrap();
            assert_eq!(r.tick(&c, true, t), None);
            assert!(!r.driving());
        }
        // The controller lets go; the website still holds full throttle: nothing.
        r.on_input(&c, "a", "x", input(1.0, 0.0), 0.3).unwrap();
        assert_eq!(r.tick(&c, false, 0.3), None);
        r.on_input(&c, "a", "x", input(0.0, 0.5), 0.35).unwrap();
        assert_eq!(r.tick(&c, false, 0.35), Some(Cmd { speed: 0.0, steer: -0.2 }));
        r.on_input(&c, "a", "x", input(1.0, 0.0), 0.4).unwrap();
        assert_eq!(r.tick(&c, false, 0.4).unwrap().speed, 1.0);
        assert_eq!(r.take_alerts(), [WEB_DRIVING_ALERT]);
    }

    #[test]
    fn the_timeout_is_bounded() {
        for (set, used) in [(0.4, 0.4), (0.05, 0.2), (10.0, 1.0), (f64::NAN, 0.4), (f64::INFINITY, 1.0), (-1.0, 0.2)] {
            assert_eq!(timeout(&TeleopConfig { web_timeout: set, ..cfg() }), used, "{set}");
        }
    }
}
