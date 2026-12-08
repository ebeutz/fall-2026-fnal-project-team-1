//! New settings while the car runs (the website's Settings page, "Apply"): the parts of
//! [`Control`] built from the settings are built again; what the car has learnt or measured
//! since the start stays (the compass's calibration and the earth's field, the steering's
//! trim and gain, the slope, the light, the website's driver). The emergency stop is engaged
//! and stays engaged: whoever releases it has seen the car stand.

use super::Control;
use crate::config::Config;
use std::time::Instant;

/// The car stands when the wheels turn slower than this, m/s.
pub const STANDING_SPEED: f64 = 0.05;

impl Control {
    /// Whether the wheels stand (or nothing has reported them for half a second: no VESC).
    pub fn standing(&self, now: Instant) -> bool {
        self.ground_speed(self.secs(now)).abs() < STANDING_SPEED
    }

    /// Put `cfg` in force. Refused unless the emergency stop is engaged, the car stands and
    /// no route is being recorded (the recording would be lost with the navigator).
    ///
    /// Built again from `cfg`: the governor (engaged, with the camera's view it had), the
    /// navigator (with the route it had loaded, unless `[navigator] route` changed; its
    /// position estimate starts again from the next GPS fix), the obstacles' radii, the
    /// stall watch and the steering loop (with the trim and gain it had learnt,
    /// while `learn_trim` stays on). Everything else is kept as it is.
    pub fn reconfigure(&mut self, cfg: Config, now: Instant) -> Result<(), String> {
        if !self.governor.estop() {
            return Err("engage the emergency stop first".into());
        }
        if !self.standing(now) {
            return Err("the car is still moving: wait until it stands".into());
        }
        let nav = self.nav_status(now);
        if nav.recording {
            return Err("a route is being recorded: stop and save it (or cancel it) first".into());
        }
        let t = self.secs(now);
        let view = self.governor.camera();
        let (trim, gain) = (self.steering.trim(), self.steering.gain());
        let old_route_setting = self.cfg.navigator.route.clone();
        let fresh = Control::new(cfg, self.navigator.routes_dir().to_path_buf(), self.epoch);

        // The lidar's latest scan and whether it was lost stay, with the new `[lidar]`.
        let mut lidar = std::mem::take(&mut self.governor.lidar);
        lidar.configure(&fresh.cfg.lidar);
        self.governor = fresh.governor;
        self.governor.lidar = lidar;
        self.governor.set_camera(view);
        self.governor.set_estop(true, t);
        self.navigator = fresh.navigator;
        self.navigator.set_view((!fresh.cfg.safety.blind_turns).then_some(view));
        if !nav.route.is_empty() && fresh.cfg.navigator.route == old_route_setting {
            if let Err(e) = self.navigator.command(&format!("load {}", nav.route)) {
                log::warn!("settings applied: route '{}' not loaded again: {e}", nav.route);
            }
        }
        self.radii = fresh.radii;
        self.motion = fresh.motion;
        self.steering = fresh.steering;
        if fresh.cfg.vesc.learn_trim {
            self.steering.set_learned(trim, gain);
        }
        // What the car does about people and traffic cones, said when it changes.
        let (was, now_set) = ((self.cfg.safety.people, self.cfg.safety.cones), (fresh.cfg.safety.people, fresh.cfg.safety.cones));
        self.cfg = fresh.cfg;
        for a in super::protection_alerts(Some(was), now_set.0, now_set.1) {
            self.alert(a.to_string());
        }
        log::warn!("settings applied: emergency stop engaged");
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::{ConeMode, PeopleMode};
    use crate::msgs::{Detections, Gamepad};
    use std::time::Duration;

    /// `[safety] people` and `cones`: a protection that is off is said at the start, and
    /// each change when the settings are applied (once); nothing as shipped.
    #[test]
    fn what_is_off_for_people_and_cones_is_said_at_the_start_and_on_change() {
        let dir = tempfile::tempdir().unwrap();
        let t0 = Instant::now();
        let mut c = Control::new(Config::default(), dir.path().to_path_buf(), t0);
        assert!(c.take_alerts().is_empty(), "nothing as shipped");
        let mut cfg = Config::default();
        cfg.safety.people = PeopleMode::Obstacle;
        let mut c = Control::new(cfg.clone(), dir.path().to_path_buf(), t0);
        assert_eq!(c.take_alerts(), ["Warning: not stopping for people."]);
        c.set_estop(true, t0);
        cfg.safety.cones = ConeMode::Ignore;
        c.reconfigure(cfg.clone(), t0).unwrap();
        assert_eq!(c.take_alerts(), ["Warning: ignoring traffic cones. The car will drive into them."], "only what changed");
        c.reconfigure(cfg.clone(), t0).unwrap();
        assert!(c.take_alerts().is_empty(), "nothing changed, nothing said");
        cfg.safety.people = PeopleMode::Around;
        cfg.safety.cones = ConeMode::Obstacle;
        c.reconfigure(cfg.clone(), t0).unwrap();
        assert_eq!(c.take_alerts(), ["Warning: not stopping for people. Going around them on routes.", "Braking for traffic cones again."]);
        c.reconfigure(Config::default(), t0).unwrap();
        assert_eq!(c.take_alerts(), ["Stopping for people again."]);
        assert_eq!((c.cfg.safety.people, c.cfg.safety.cones), (PeopleMode::Stop, ConeMode::Around));
    }

    /// Refused while the stop is released or the wheels turn; once in force the new limit
    /// holds, the stop stays engaged and what was learnt stays.
    #[test]
    fn new_settings_only_with_the_stop_engaged_and_the_car_standing() {
        let dir = tempfile::tempdir().unwrap();
        let t0 = Instant::now();
        let at = |s: f64| t0 + Duration::from_secs_f64(s);
        let mut c = Control::new(Config::default(), dir.path().to_path_buf(), t0);
        let mut slower = Config::default();
        slower.teleop.max_speed = 0.5;
        assert!(c.reconfigure(slower.clone(), at(0.0)).unwrap_err().contains("emergency stop"));
        c.set_estop(true, at(0.1));
        c.on_odometry(1.0, 0.0, at(0.2));
        assert!(!c.standing(at(0.2)));
        assert!(c.reconfigure(slower.clone(), at(0.2)).unwrap_err().contains("moving"));
        assert_eq!(c.cfg.teleop.max_speed, Config::default().teleop.max_speed, "nothing changed");
        c.on_odometry(0.0, 0.0, at(0.3));
        c.steering.set_learned(0.02, 1.1);
        c.reconfigure(slower, at(0.3)).unwrap();
        assert!(c.governor.estop(), "the stop stays engaged");
        assert_eq!(c.cfg.teleop.max_speed, 0.5);
        assert_eq!((c.steering.trim(), c.steering.gain()), (0.02, 1.1), "the steering's learnt trim and gain stay");

        // Released: the controller at full throttle asks for the new limit.
        c.set_estop(false, at(0.4));
        let pad = Gamepad { connected: true, lb: true, left_y: 1.0, ..Default::default() };
        let frame = Detections { stamp: at(0.4), width: 640, height: 480, inference_ms: 80.0, objects: Vec::new() };
        c.on_detections(&frame, at(0.45));
        c.on_gamepad(pad, at(0.45));
        let cmd = c.tick(at(0.45)).unwrap();
        assert_eq!(cmd.speed, 0.5);
        assert!(cmd.steer != 0.0, "the learnt trim is used: {cmd:?}");
    }
}
