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
    /// impact and stall watch and the steering loop (with the trim and gain it had learnt,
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

        self.governor = fresh.governor;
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
        self.cfg = fresh.cfg;
        log::warn!("settings applied: emergency stop engaged");
        Ok(())
    }
}
