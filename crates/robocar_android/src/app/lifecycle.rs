//! The emergency stop across the activity's lifecycle, kept apart from Android so it is
//! tested on any machine (`start::Process` holds one for the process).
//!
//! - The car starts on a thread of its own and takes a moment: a stop asked for before it
//!   exists (a tap on the bar, the app going to the background) is latched and engaged as
//!   soon as it does.
//! - Pause or Stop (another app, the screen off, a permission dialog) engages the stop:
//!   the camera and with it the people check, and the controller's input, go away with the
//!   screen. Coming back leaves it engaged until someone releases it, on the screen or the
//!   website; the website cannot release it while the app is in the background.
//! - Destroy ends the activity, not the process: the car keeps running (stopped) for the
//!   next activity, which finds the same state.

use robocar_core::drive::{Drive, DriveSnapshot};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex, MutexGuard};

/// What the lifecycle needs of the started car.
pub trait CarStop {
    fn set_estop(&self, on: bool);
    fn estop(&self) -> bool;
}

struct Startup<T> {
    shared: Option<T>,
    /// The stop was asked for before the car existed.
    latched_estop: bool,
}

pub struct Lifecycle<T> {
    startup: Mutex<Startup<T>>,
    /// The activity is paused or stopped.
    paused: AtomicBool,
    /// The stop was engaged by going to the background (cleared once released).
    stopped_by_pause: AtomicBool,
}

impl<T> Default for Lifecycle<T> {
    fn default() -> Self {
        Lifecycle { startup: Mutex::new(Startup { shared: None, latched_estop: false }), paused: AtomicBool::new(false), stopped_by_pause: AtomicBool::new(false) }
    }
}

impl<T: Clone + CarStop> Lifecycle<T> {
    fn lock(&self) -> MutexGuard<'_, Startup<T>> {
        self.startup.lock().unwrap_or_else(|p| p.into_inner())
    }

    /// The car and its threads, once started.
    pub fn shared(&self) -> Option<T> {
        self.lock().shared.clone()
    }

    /// The car has started: a latched stop is engaged before anyone can use it.
    pub fn started(&self, shared: T) {
        let mut st = self.lock();
        if st.latched_estop {
            log::warn!("emergency stop asked for while starting: engaged");
            shared.set_estop(true);
        }
        st.shared = Some(shared);
    }

    /// Engage the emergency stop now, or as soon as the car exists.
    pub fn engage_estop(&self) {
        let mut st = self.lock();
        match &st.shared {
            Some(s) => s.set_estop(true),
            None => st.latched_estop = true,
        }
    }

    /// Whether the stop is engaged (or latched, before the car exists).
    pub fn estop(&self) -> bool {
        let st = self.lock();
        match &st.shared {
            Some(s) => s.estop(),
            None => st.latched_estop,
        }
    }

    pub fn paused(&self) -> bool {
        self.paused.load(Ordering::Relaxed)
    }

    /// The activity went to the background (Pause, Stop) or came back (Resume). Going
    /// there engages the stop once; coming back leaves it engaged.
    pub fn set_paused(&self, paused: bool) {
        let was = self.paused.swap(paused, Ordering::Relaxed);
        if paused && !was {
            log::warn!("app in the background: emergency stop engaged");
            self.engage_estop();
            self.stopped_by_pause.store(true, Ordering::Relaxed);
        } else if !paused && was {
            log::info!("app in the foreground again (emergency stop stays engaged until released)");
        }
    }

    /// For the screen, with the stop's state now: whether it is engaged because the app
    /// was in the background (forgotten once the stop is released).
    pub fn stopped_by_pause(&self, estop: bool) -> bool {
        if !estop {
            self.stopped_by_pause.store(false, Ordering::Relaxed);
        }
        estop && self.stopped_by_pause.load(Ordering::Relaxed)
    }
}

/// The website's view of the car: the car's own, except that while the app is in the
/// background it says so and refuses to release the emergency stop.
pub struct PausedDrive<D: ?Sized, P> {
    pub car: std::sync::Arc<D>,
    /// Whether the app is in the background now.
    pub paused: P,
}

impl<D: Drive + ?Sized, P: Fn() -> bool + Send + Sync> Drive for PausedDrive<D, P> {
    fn snapshot(&self) -> DriveSnapshot {
        let mut s = self.car.snapshot();
        if (self.paused)() {
            let note = "The car's app is not on the phone's screen: emergency stop engaged. Open the app on the phone to drive again.";
            s.message = if s.message.is_empty() { note.to_string() } else { format!("{note} {}", s.message) };
        }
        s
    }

    fn command(&self, cmd: &str) -> Result<(), String> {
        self.car.command(cmd)
    }

    fn set_estop(&self, on: bool) -> Result<(), String> {
        if !on && (self.paused)() {
            return Err("the car's app is not on the phone's screen (no camera, no controller): open it first".into());
        }
        self.car.set_estop(on)
    }

    fn recalibrate_camera(&self) -> Result<(), String> {
        self.car.recalibrate_camera()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use robocar_core::car::{Car, Dirs};
    use robocar_core::platform::Silent;
    use robocar_core::Config;
    use std::sync::Arc;

    /// A car that records what it was told.
    #[derive(Default)]
    struct Fake {
        estop: AtomicBool,
        calls: Mutex<Vec<bool>>,
    }

    impl CarStop for Arc<Fake> {
        fn set_estop(&self, on: bool) {
            self.estop.store(on, Ordering::SeqCst);
            self.calls.lock().unwrap().push(on);
        }
        fn estop(&self) -> bool {
            self.estop.load(Ordering::SeqCst)
        }
    }

    impl Drive for Fake {
        fn snapshot(&self) -> DriveSnapshot {
            DriveSnapshot { estop: self.estop.load(Ordering::SeqCst), ..DriveSnapshot::default() }
        }
        fn command(&self, _: &str) -> Result<(), String> {
            Ok(())
        }
        fn set_estop(&self, on: bool) -> Result<(), String> {
            self.estop.store(on, Ordering::SeqCst);
            Ok(())
        }
        fn recalibrate_camera(&self) -> Result<(), String> {
            Ok(())
        }
    }

    #[test]
    fn a_stop_before_the_car_exists_is_latched() {
        let life: Lifecycle<Arc<Fake>> = Lifecycle::default();
        assert!(!life.estop() && life.shared().is_none());
        // A tap on the bar while starting.
        life.engage_estop();
        assert!(life.estop(), "shown as engaged before the car exists");
        let car = Arc::new(Fake::default());
        life.started(car.clone());
        assert!(car.estop(), "engaged before anyone can drive");
        assert_eq!(*car.calls.lock().unwrap(), vec![true]);
        assert!(life.estop());
    }

    #[test]
    fn nothing_latched_starts_released() {
        let life: Lifecycle<Arc<Fake>> = Lifecycle::default();
        let car = Arc::new(Fake::default());
        life.started(car.clone());
        assert!(!life.estop());
        assert!(car.calls.lock().unwrap().is_empty());
    }

    #[test]
    fn pause_during_startup_then_resume() {
        // The permission dialogs pause the app while the car starts.
        let life: Lifecycle<Arc<Fake>> = Lifecycle::default();
        life.set_paused(true);
        assert!(life.paused() && life.estop());
        life.set_paused(false);
        assert!(!life.paused());
        let car = Arc::new(Fake::default());
        life.started(car.clone());
        assert!(car.estop(), "still engaged once the car exists");
        assert!(life.stopped_by_pause(life.estop()), "the screen says why");
    }

    #[test]
    fn pause_stop_resume_while_driving() {
        let life: Lifecycle<Arc<Fake>> = Lifecycle::default();
        let car = Arc::new(Fake::default());
        life.started(car.clone());
        // Pause and Stop both arrive (each engages once only).
        life.set_paused(true);
        life.set_paused(true);
        assert_eq!(*car.calls.lock().unwrap(), vec![true]);
        // Resume does not release.
        life.set_paused(false);
        assert!(car.estop() && life.stopped_by_pause(true));
        // Released (screen or website): the note goes and stays gone.
        CarStop::set_estop(&car, false);
        assert!(!life.stopped_by_pause(life.estop()));
        CarStop::set_estop(&car, true);
        assert!(!life.stopped_by_pause(true), "a later stop is not the pause's");
        // Pausing again engages again (it was released in between).
        CarStop::set_estop(&car, false);
        life.set_paused(true);
        assert!(car.estop());
        assert!(life.stopped_by_pause(true));
    }

    #[test]
    fn destroy_and_a_new_activity_find_the_same_state() {
        // Destroy ends the activity, not the process: the next activity uses the same
        // Lifecycle (a static) and sees the car, still stopped.
        let life: &'static Lifecycle<Arc<Fake>> = Box::leak(Box::default());
        let car = Arc::new(Fake::default());
        life.started(car.clone());
        life.set_paused(true); // Pause, Stop, Destroy
        let next = life; // the new activity's process() call
        next.set_paused(false); // Resume
        assert!(next.shared().is_some() && next.estop());
    }

    #[test]
    fn the_website_cannot_release_while_in_the_background() {
        let car = Arc::new(Fake::default());
        let paused = Arc::new(AtomicBool::new(true));
        let p = paused.clone();
        let web = PausedDrive { car: car.clone(), paused: move || p.load(Ordering::SeqCst) };
        web.set_estop(true).unwrap();
        let e = web.set_estop(false).unwrap_err();
        assert!(e.contains("not on the phone's screen"), "{e}");
        assert!(car.estop.load(Ordering::SeqCst));
        let s = web.snapshot();
        assert!(s.estop && s.message.starts_with("The car's app is not on the phone's screen"));
        paused.store(false, Ordering::SeqCst);
        web.set_estop(false).unwrap();
        assert!(!web.snapshot().estop);
        assert!(web.snapshot().message.is_empty());
        // Engaging is always allowed.
        paused.store(true, Ordering::SeqCst);
        web.set_estop(true).unwrap();
    }

    /// The real car (robocar_core::Car) behind the lifecycle, as the app has it.
    #[derive(Clone)]
    struct Real(Arc<Car>);

    impl CarStop for Real {
        fn set_estop(&self, on: bool) {
            self.0.set_estop(on);
        }
        fn estop(&self) -> bool {
            Drive::snapshot(&*self.0).estop
        }
    }

    #[test]
    fn with_the_real_car() {
        let dir = std::env::temp_dir().join(format!("robocar-life-test-{}", std::process::id()));
        let dirs = Dirs { routes: dir.join("routes"), data: dir.join("data") };
        std::fs::create_dir_all(&dirs.routes).unwrap();
        std::fs::create_dir_all(&dirs.data).unwrap();
        let life: Lifecycle<Real> = Lifecycle::default();
        life.set_paused(true);
        let car = Car::start(Config::default(), dirs, Arc::new(Silent));
        life.started(Real(car.clone()));
        assert!(life.estop(), "a pause during the start engaged the real car's stop");
        life.set_paused(false);
        assert!(life.estop());
        let web = PausedDrive { car: car.clone(), paused: || false };
        web.set_estop(false).unwrap();
        assert!(!life.estop() && !life.stopped_by_pause(false));
        life.set_paused(true);
        assert!(Drive::snapshot(&*car).estop);
        car.shutdown();
        let _ = std::fs::remove_dir_all(&dir);
    }
}
