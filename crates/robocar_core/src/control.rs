//! Everything the car decides, without threads: the controller, the navigator and the
//! safety governor, and what passes between them (the topics of the Raspberry Pi
//! version). [`crate::car::Car`] wraps it in a mutex and calls [`Control::tick`] 20 times a
//! second; the closed-loop tests (`tests/drive`) call the same methods on simulated time.
//!
//! One cycle: the controller's command, then the navigator's (with the governor's state
//! of the cycle before), then the governor picks one and limits its speed. On the Pi these
//! were three processes on their own timers, so a command took up to a cycle per hop.

use crate::config::Config;
use crate::msgs::{Cmd, Detections, Fix, Gamepad};
use crate::navigator::{NavStatus, Navigator};
use crate::obstacles::{self, Radii};
use crate::safety::{Governor, SafetyStatus};
use crate::teleop::Teleop;
use std::path::PathBuf;
use std::time::Instant;

/// The phone's gyroscope is used for the yaw rate while it reported within this long, s.
pub const GYRO_FRESH: f64 = 0.2;

pub struct Control {
    /// Times are seconds since this.
    epoch: Instant,
    pub cfg: Config,
    pub teleop: Teleop,
    pub governor: Governor,
    pub navigator: Navigator,
    radii: Radii,
    /// The gyroscope's yaw rate (rad/s, counter-clockwise) and when it was measured.
    gyro: Option<(f64, f64)>,
    safety: SafetyStatus,
}

impl Control {
    /// Route files are read from and recordings saved to `routes`. `epoch` is the start of
    /// the clock: any Instant before every one passed in.
    pub fn new(cfg: Config, routes: PathBuf, epoch: Instant) -> Control {
        Control {
            epoch,
            teleop: Teleop::default(),
            governor: Governor::new(cfg.safety.clone()),
            navigator: Navigator::new(cfg.navigator.clone(), routes),
            radii: Radii::from(&cfg.safety),
            gyro: None,
            safety: SafetyStatus::default(),
            cfg,
        }
    }

    /// `t` in seconds since the epoch.
    pub fn secs(&self, t: Instant) -> f64 {
        t.saturating_duration_since(self.epoch).as_secs_f64()
    }

    pub fn on_fix(&mut self, fix: &Fix, now: Instant) {
        let now = self.secs(now);
        self.navigator.on_fix(fix, now);
    }

    /// The phone's gyroscope about the vertical (rad/s, counter-clockwise), measured at
    /// `stamp`.
    pub fn on_yaw_rate(&mut self, rate: f64, stamp: Instant) {
        if rate.is_finite() {
            self.gyro = Some((rate, self.secs(stamp)));
        }
    }

    /// The controller's state. B engages the emergency stop.
    pub fn on_gamepad(&mut self, pad: Gamepad, now: Instant) {
        let now = self.secs(now);
        if self.teleop.on_gamepad(pad, now) && !self.governor.estop() {
            log::warn!("B pressed on the controller");
            self.governor.set_estop(true, now);
        }
    }

    /// A camera frame's objects: the obstacles of the governor and the navigator, and the
    /// people in the path.
    pub fn on_detections(&mut self, d: &Detections, now: Instant) {
        let (now, captured) = (self.secs(now), self.secs(d.stamp));
        let points = obstacles::points(d, &self.radii);
        self.governor.on_frame(points.clone(), obstacles::nearest_person_in_path(d), d.people_checked(), captured, now);
        self.navigator.on_frame(points, d.inference_ms, now);
    }

    /// Telemetry from the VESC: the speed (m/s) and the steering angle last sent (rad).
    /// The yaw rate is the gyroscope's while it reports (it also sees the wheels slip and
    /// the steering trim), else the steering angle's on the bicycle model, as on the Pi.
    pub fn on_odometry(&mut self, speed: f64, steer: f64, now: Instant) {
        let now = self.secs(now);
        let yaw_rate = match self.gyro {
            Some((rate, at)) if (now - at).abs() < GYRO_FRESH => rate,
            _ => speed * steer.tan() / self.cfg.vesc.wheelbase.max(0.01),
        };
        self.navigator.on_odom(speed, yaw_rate, now);
    }

    /// Engage (true) or release (false) the emergency stop.
    pub fn set_estop(&mut self, on: bool, now: Instant) {
        let now = self.secs(now);
        self.governor.set_estop(on, now);
    }

    /// A navigator command; its answer is also the navigator's status message.
    pub fn command(&mut self, text: &str) -> Result<String, String> {
        self.navigator.command(text)
    }

    /// One control cycle: the command for the VESC, if any.
    pub fn tick(&mut self, now: Instant) -> Option<Cmd> {
        let now = self.secs(now);
        if let Some(c) = self.teleop.tick(&self.cfg.teleop, now) {
            self.governor.on_teleop(c, now);
        }
        self.navigator.on_safety(self.safety.state, self.governor.estop(), now);
        if let Some(c) = self.navigator.tick(now) {
            self.governor.on_nav(c, now);
        }
        let out = self.governor.tick(now);
        self.safety = out.status;
        out.cmd
    }

    /// The governor's status after the last cycle.
    pub fn safety_status(&self) -> &SafetyStatus {
        &self.safety
    }

    pub fn nav_status(&self, now: Instant) -> NavStatus {
        self.navigator.status(self.secs(now))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use robocar_autonomy::codes::safety as st;
    use std::time::Duration;

    #[test]
    fn the_controller_drives_through_the_governor() {
        let dir = tempfile::tempdir().unwrap();
        let t0 = Instant::now();
        let at = |s: f64| t0 + Duration::from_secs_f64(s);
        let mut c = Control::new(Config::default(), dir.path().to_path_buf(), t0);
        let pad = Gamepad { connected: true, lb: true, left_y: 1.0, ..Default::default() };
        c.on_gamepad(pad, at(0.0));
        // No camera yet: held.
        assert_eq!(c.tick(at(0.0)), Some(Cmd::default()));
        assert_eq!(c.safety_status().state, st::NO_SCAN);
        let frame = Detections { stamp: at(0.0), width: 640, height: 480, inference_ms: 80.0, objects: Vec::new() };
        c.on_detections(&frame, at(0.05));
        c.on_gamepad(pad, at(0.05));
        assert_eq!(c.tick(at(0.05)), Some(Cmd { speed: 1.0, steer: 0.0 }));
        assert_eq!(c.safety_status().source, "teleop");
        // B: the emergency stop.
        c.on_gamepad(Gamepad { b: true, ..pad }, at(0.1));
        assert_eq!(c.tick(at(0.1)), Some(Cmd::default()));
        assert!(c.governor.estop());
    }
}
