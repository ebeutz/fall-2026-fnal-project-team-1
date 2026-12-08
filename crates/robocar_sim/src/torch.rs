//! A stand-in for the phone camera's torch, for running the car without the phone (the
//! website's `web_sim`, the tests).
//!
//! It does what the app's camera watchdog does with the headlight four times a second:
//! takes the switch's settings when they change, runs the same [`TorchPolicy`] on a scene
//! brightness set from outside (daylight by default, as the simulator's frames are), and
//! reports to the [`Headlight`] what the torch does. Its "phone" has a flash that always
//! obeys at once; it can be told the phone has none, or that the camera is closed (the app
//! off the screen), which puts the light out until it opens again.

use robocar_core::headlight::{CameraReport, Headlight, TorchPolicy};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

/// How often the stand-in looks, as the app's camera watchdog does.
pub const TORCH_TICK: Duration = Duration::from_millis(250);
/// How long a request takes to be settled, as on the phone (see the camera's TORCH_SETTLE).
const SETTLE: Duration = Duration::from_secs(1);
/// The scene the simulator's frames show: daylight, well over any sensible `torch_off_lux`.
pub const DAYLIGHT_LUX: f32 = 300.0;

#[derive(Debug)]
struct State {
    policy: TorchPolicy,
    applied: u64,
    open: bool,
    flash: bool,
    lux: f32,
    asked: bool,
    changed: Instant,
}

/// The torch of a pretend camera; see the module.
#[derive(Debug)]
pub struct TorchStandIn {
    headlight: Arc<Headlight>,
    state: Mutex<State>,
}

impl TorchStandIn {
    /// A camera that is open, has a flash and sees daylight.
    pub fn new(headlight: Arc<Headlight>) -> Arc<TorchStandIn> {
        let (settings, applied) = headlight.settings();
        let state = State { policy: TorchPolicy::new(settings), applied, open: true, flash: true, lux: DAYLIGHT_LUX, asked: false, changed: Instant::now() };
        Arc::new(TorchStandIn { headlight, state: Mutex::new(state) })
    }

    fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(|p| p.into_inner())
    }

    /// The camera opens (the app on the screen) or closes (off it: the light goes out).
    pub fn set_open(&self, open: bool) {
        self.lock().open = open;
    }

    /// Whether the pretend phone has a flash.
    pub fn set_flash(&self, flash: bool) {
        self.lock().flash = flash;
    }

    /// The scene's brightness as the camera estimates it, in lux.
    pub fn set_lux(&self, lux: f32) {
        self.lock().lux = lux;
    }

    /// One look, as the camera watchdog's: follows the switch and reports.
    pub fn tick(&self, now: Instant) {
        let mut s = self.lock();
        let (settings, generation) = self.headlight.settings();
        if generation != s.applied {
            s.policy.configure(settings);
            s.applied = generation;
        }
        if !s.open {
            if s.asked {
                s.asked = false;
                s.changed = now;
            }
            self.headlight.report(None);
            return;
        }
        let lux = s.lux;
        let want = s.policy.update(Some(lux), None, now) && s.flash;
        if want != s.asked {
            s.asked = want;
            s.changed = now;
        }
        let settled = now.saturating_duration_since(s.changed) >= SETTLE;
        self.headlight.report(Some(CameraReport { flash: s.flash, generation: s.applied, asked: s.asked, lit: s.asked, settled }));
    }

    /// Looks every [`TORCH_TICK`] on a thread of its own, for as long as the program runs.
    pub fn spawn(self: &Arc<Self>) {
        let me = self.clone();
        std::thread::Builder::new()
            .name("torch stand-in".into())
            .spawn(move || loop {
                me.tick(Instant::now());
                std::thread::sleep(TORCH_TICK);
            })
            .expect("torch stand-in thread");
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use robocar_core::headlight::{HeadlightSettings, Lamp, TorchMode};

    fn lamp(h: &Headlight) -> (TorchMode, Lamp) {
        let v = h.view();
        (v.mode, v.lamp)
    }

    #[test]
    fn it_follows_the_switch_and_reports_what_it_does() {
        let h = Arc::new(Headlight::new(HeadlightSettings::default()));
        let t0 = Instant::now();
        assert_eq!(lamp(&h), (TorchMode::Auto, Lamp::CameraClosed), "nothing reported yet");
        let torch = TorchStandIn::new(h.clone());
        torch.tick(t0);
        assert_eq!(lamp(&h), (TorchMode::Auto, Lamp::Out), "daylight: out");

        h.set_mode(TorchMode::On);
        assert_eq!(lamp(&h).1, Lamp::Switching, "not yet looked");
        torch.tick(t0 + TORCH_TICK);
        assert_eq!(lamp(&h), (TorchMode::On, Lamp::Lit));
        assert!(h.lit());

        // Back to auto: it stays lit (it starts from the state it is in), and daylight puts
        // it out after the usual 5 s.
        h.set_mode(TorchMode::Auto);
        torch.tick(t0 + TORCH_TICK * 2);
        assert_eq!(lamp(&h), (TorchMode::Auto, Lamp::Lit));
        torch.tick(t0 + TORCH_TICK * 2 + Duration::from_secs(6));
        assert_eq!(lamp(&h), (TorchMode::Auto, Lamp::Out));

        // Night: auto lights it after 2 s of dark.
        torch.set_lux(0.5);
        torch.tick(t0 + Duration::from_secs(10));
        torch.tick(t0 + Duration::from_secs(13));
        assert_eq!(lamp(&h), (TorchMode::Auto, Lamp::Lit));
        h.set_mode(TorchMode::Off);
        torch.tick(t0 + Duration::from_secs(14));
        assert_eq!(lamp(&h), (TorchMode::Off, Lamp::Out));
    }

    #[test]
    fn a_closed_camera_puts_it_out_and_the_open_one_follows_the_switch_again() {
        let h = Arc::new(Headlight::new(HeadlightSettings { mode: TorchMode::On, ..Default::default() }));
        let torch = TorchStandIn::new(h.clone());
        let t0 = Instant::now();
        torch.tick(t0);
        assert_eq!(lamp(&h), (TorchMode::On, Lamp::Lit));
        torch.set_open(false);
        torch.tick(t0 + TORCH_TICK);
        assert_eq!(lamp(&h), (TorchMode::On, Lamp::CameraClosed));
        assert!(!h.lit());
        torch.set_open(true);
        torch.tick(t0 + TORCH_TICK * 2);
        assert_eq!(lamp(&h), (TorchMode::On, Lamp::Lit));

        torch.set_flash(false);
        torch.tick(t0 + TORCH_TICK * 3);
        assert_eq!(lamp(&h), (TorchMode::On, Lamp::NoFlash));
        assert!(!h.lit());
    }
}
