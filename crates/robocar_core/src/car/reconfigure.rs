//! New settings while the car runs, without restarting the app (the website's Settings
//! page): see [`Car::reconfigure`].

use super::{lock, Car};
use crate::config::Config;
use std::sync::atomic::Ordering;
use std::time::Duration;

impl Car {
    /// Whether the car's wheels stand (see [`crate::control::Control::standing`]).
    pub fn standing(&self) -> bool {
        lock(&self.control).standing(self.clock.now())
    }

    /// Wait up to `timeout` for the wheels to stand; whether they do.
    pub fn wait_standing(&self, timeout: Duration) -> bool {
        let until = self.clock.now() + timeout;
        loop {
            if self.standing() {
                return true;
            }
            if self.clock.now() >= until {
                return false;
            }
            self.clock.sleep(Duration::from_millis(50));
        }
    }

    /// Put the car's tables (`[vesc] [teleop] [safety] [navigator]`) of `cfg` in force now.
    /// Only with the emergency stop engaged and the car standing (else Err, and nothing
    /// changes); it stays engaged, and its release follows the usual rules (the 3 s after
    /// the last tap are the website's and the screen's). See
    /// [`crate::control::Control::reconfigure`] for what is built again and what is kept.
    /// The VESC's link stays open: its driver sends the stop and starts again with the new
    /// `[vesc]` values.
    pub fn reconfigure(&self, cfg: Config) -> Result<(), String> {
        let vesc = cfg.vesc.checked();
        lock(&self.control).reconfigure(cfg, self.clock.now())?;
        *lock(&self.vesc_cfg) = vesc;
        self.vesc_end.store(true, Ordering::SeqCst);
        Ok(())
    }
}
