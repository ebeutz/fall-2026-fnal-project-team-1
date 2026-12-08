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
//!   next activity, which finds the same state; the GNSS receiver's location updates stop
//!   while no activity exists ([`Lifecycle::location_wanted`]).

use robocar_core::drive::{Drive, DriveSnapshot, RemoteInput, RemoteView};
use robocar_core::headlight::TorchMode;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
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
    /// Activities resumed and not yet destroyed: while there is none the GNSS receiver's
    /// location updates are removed (the process lives on, stopped, for the next one).
    activities: AtomicUsize,
}

impl<T> Default for Lifecycle<T> {
    fn default() -> Self {
        Lifecycle { startup: Mutex::new(Startup { shared: None, latched_estop: false }), paused: AtomicBool::new(false), stopped_by_pause: AtomicBool::new(false), activities: AtomicUsize::new(0) }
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

    /// Whether the GNSS receiver's location updates are wanted: while an activity exists
    /// (from its first Resume to its Destroy).
    pub fn location_wanted(&self) -> bool {
        self.activities.load(Ordering::Relaxed) > 0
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

/// The activity's lifecycle events that `android_main` acts on (android-activity's
/// `MainEvent`s; the others change nothing here).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ActivityEvent {
    Pause,
    Stop,
    Resume,
    LostFocus,
    GainedFocus,
    Destroy,
}

/// What `android_main` has to do after an event, besides what [`ActivityState::on_event`]
/// did to the [`Lifecycle`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Reaction {
    /// Forget the controller's buttons and sticks (its releases would be missed).
    pub reset_pad: bool,
    /// Show Android's dialog for the permissions still missing.
    pub ask_permissions: bool,
}

/// One activity's own state (a new one for every activity in the process; the
/// [`Lifecycle`] is the process's).
#[derive(Debug)]
pub struct ActivityState {
    /// The permissions were asked for at this activity's first Resume.
    asked: bool,
    /// The window has the input focus (the controller's events come to the app).
    focused: bool,
    destroyed: bool,
    /// Counted in [`Lifecycle`]'s activities (from the first Resume to Destroy).
    counted: bool,
}

impl Default for ActivityState {
    fn default() -> Self {
        ActivityState { asked: false, focused: true, destroyed: false, counted: false }
    }
}

impl ActivityState {
    /// One lifecycle event: Pause and Stop engage the emergency stop (once), Resume asks
    /// for the missing permissions the first time, a lost focus drops the controller.
    pub fn on_event<T: Clone + CarStop>(&mut self, event: ActivityEvent, life: &Lifecycle<T>) -> Reaction {
        match event {
            ActivityEvent::Pause | ActivityEvent::Stop => {
                life.set_paused(true);
                Reaction { reset_pad: true, ..Reaction::default() }
            }
            ActivityEvent::Resume => {
                life.set_paused(false);
                if !std::mem::replace(&mut self.counted, true) {
                    life.activities.fetch_add(1, Ordering::Relaxed);
                }
                let first = !std::mem::replace(&mut self.asked, true);
                Reaction { ask_permissions: first, ..Reaction::default() }
            }
            ActivityEvent::LostFocus => {
                // Controller events go elsewhere now (a dialog, the notification shade).
                self.focused = false;
                Reaction { reset_pad: true, ..Reaction::default() }
            }
            ActivityEvent::GainedFocus => {
                self.focused = true;
                Reaction::default()
            }
            ActivityEvent::Destroy => {
                self.destroyed = true;
                if std::mem::replace(&mut self.counted, false) {
                    life.activities.fetch_sub(1, Ordering::Relaxed);
                }
                Reaction::default()
            }
        }
    }

    /// Whether the controller's state goes to the car (else only a "disconnected").
    pub fn controller_live<T: Clone + CarStop>(&self, life: &Lifecycle<T>) -> bool {
        self.focused && !life.paused()
    }

    /// Destroy came: `android_main` returns (the process and the car keep running).
    pub fn destroyed(&self) -> bool {
        self.destroyed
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

    fn remote_drive(&self, id: &str, client: &str, input: Option<RemoteInput>) -> Result<RemoteView, String> {
        // Let go is always passed on; driving waits for the app to be on the screen.
        if input.is_some() && (self.paused)() {
            return Err("the car's app is not on the phone's screen: open it first".into());
        }
        self.car.remote_drive(id, client, input)
    }

    fn remote_view(&self, id: &str) -> RemoteView {
        self.car.remote_view(id)
    }

    /// The headlight works in the background too: the camera is closed then, so it is out
    /// until the app comes back, and then follows the switch.
    fn set_headlight(&self, mode: TorchMode) -> Result<(), String> {
        self.car.set_headlight(mode)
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

    const EVENTS: [ActivityEvent; 6] = [
        ActivityEvent::Pause,
        ActivityEvent::Stop,
        ActivityEvent::Resume,
        ActivityEvent::LostFocus,
        ActivityEvent::GainedFocus,
        ActivityEvent::Destroy,
    ];

    #[test]
    fn every_order_of_lifecycle_events() {
        // Every sequence of up to 5 events (Android's documented orders and the ones it
        // should never send), with the car started before, in the middle or after: the
        // activity against a plain model of the rules.
        let mut sequences: Vec<Vec<ActivityEvent>> = vec![vec![]];
        for _ in 0..5 {
            let n = sequences.last().unwrap().len();
            let longest = sequences.iter().filter(|s| s.len() == n);
            let longer: Vec<Vec<ActivityEvent>> = longest.flat_map(|s| EVENTS.iter().map(move |e| [s.clone(), vec![*e]].concat())).collect();
            sequences.extend(longer);
        }
        assert_eq!(sequences.len(), 1 + 6 + 36 + 216 + 1296 + 7776);
        for seq in &sequences {
            for start_at in [0, seq.len() / 2, seq.len()] {
                let life: Lifecycle<Arc<Fake>> = Lifecycle::default();
                let car = Arc::new(Fake::default());
                let mut activity = ActivityState::default();
                let (mut paused, mut focused, mut asked, mut destroyed, mut stopped, mut alive) = (false, true, false, false, false, false);
                for (i, &e) in seq.iter().enumerate() {
                    if i == start_at {
                        life.started(car.clone());
                    }
                    let r = activity.on_event(e, &life);
                    let want = match e {
                        ActivityEvent::Pause | ActivityEvent::Stop => {
                            paused = true;
                            stopped = true;
                            Reaction { reset_pad: true, ask_permissions: false }
                        }
                        ActivityEvent::Resume => {
                            paused = false;
                            alive = true;
                            Reaction { reset_pad: false, ask_permissions: !std::mem::replace(&mut asked, true) }
                        }
                        ActivityEvent::LostFocus => {
                            focused = false;
                            Reaction { reset_pad: true, ask_permissions: false }
                        }
                        ActivityEvent::GainedFocus => {
                            focused = true;
                            Reaction::default()
                        }
                        ActivityEvent::Destroy => {
                            destroyed = true;
                            alive = false;
                            Reaction::default()
                        }
                    };
                    assert_eq!(r, want, "{seq:?} at {i}");
                    assert_eq!(activity.controller_live(&life), focused && !paused, "{seq:?} at {i}: the controller drives only in the foreground with the focus");
                    assert_eq!(life.paused(), paused, "{seq:?} at {i}");
                    assert_eq!(life.estop(), stopped, "{seq:?} at {i}: the stop is engaged from the first Pause or Stop on, and only then");
                    assert_eq!(activity.destroyed(), destroyed, "{seq:?} at {i}");
                    assert_eq!(life.location_wanted(), alive, "{seq:?} at {i}: location updates from a Resume to the Destroy");
                }
                if start_at == seq.len() {
                    life.started(car.clone());
                }
                // Whenever the car came, a stop from the background reached it.
                assert_eq!(car.estop(), stopped, "{seq:?}, started at {start_at}");
                assert!(car.calls.lock().unwrap().iter().all(|&on| on), "{seq:?}: nothing here releases the stop");
            }
        }
    }

    #[test]
    fn the_permission_dialog_pauses_the_app_once_asked() {
        let life: Lifecycle<Arc<Fake>> = Lifecycle::default();
        let car = Arc::new(Fake::default());
        life.started(car.clone());
        let mut a = ActivityState::default();
        assert!(a.on_event(ActivityEvent::Resume, &life).ask_permissions);
        assert!(a.on_event(ActivityEvent::GainedFocus, &life) == Reaction::default());
        assert!(a.controller_live(&life) && !car.estop());
        // The dialog: focus lost, paused; denied (or granted), back.
        assert!(a.on_event(ActivityEvent::LostFocus, &life).reset_pad);
        assert!(!a.controller_live(&life), "the dialog has the controller's events");
        a.on_event(ActivityEvent::Pause, &life);
        assert!(car.estop());
        assert!(!a.on_event(ActivityEvent::Resume, &life).ask_permissions, "a denied permission is not asked again by itself (a tap asks)");
        a.on_event(ActivityEvent::GainedFocus, &life);
        assert!(a.controller_live(&life));
        assert!(car.estop() && life.stopped_by_pause(true), "back on the screen, still stopped until released");
    }

    #[test]
    fn a_second_activity_in_the_same_process() {
        // Rotation is handled in place (configChanges), but Android may still re-create the
        // activity (a multi-window change, memory): a new android_main with a new
        // ActivityState and the same Lifecycle.
        let life: Lifecycle<Arc<Fake>> = Lifecycle::default();
        let car = Arc::new(Fake::default());
        life.started(car.clone());
        let mut first = ActivityState::default();
        for e in [ActivityEvent::Resume, ActivityEvent::GainedFocus, ActivityEvent::LostFocus, ActivityEvent::Pause, ActivityEvent::Stop, ActivityEvent::Destroy] {
            first.on_event(e, &life);
        }
        assert!(first.destroyed() && car.estop());
        let mut second = ActivityState::default();
        assert!(!second.controller_live(&life), "before its Resume the process is still in the background");
        assert!(second.on_event(ActivityEvent::Resume, &life).ask_permissions, "each activity asks once");
        assert!(second.controller_live(&life));
        assert!(car.estop(), "the stop from the first activity's pause stays engaged");
        assert_eq!(*car.calls.lock().unwrap(), vec![true], "engaged once");
    }

    #[test]
    fn location_updates_only_while_an_activity_exists() {
        // Regression: the GNSS receiver's updates were asked for once and never removed:
        // with the activity destroyed and the process still there the receiver kept going.
        let life: Lifecycle<Arc<Fake>> = Lifecycle::default();
        assert!(!life.location_wanted(), "not before the first activity is on the screen");
        let mut first = ActivityState::default();
        first.on_event(ActivityEvent::Resume, &life);
        assert!(life.location_wanted());
        for e in [ActivityEvent::Pause, ActivityEvent::Stop] {
            first.on_event(e, &life);
            assert!(life.location_wanted(), "kept in the background ({e:?}): the activity comes back");
        }
        // A second activity resumed before the first is destroyed (Android may overlap
        // them): the first's Destroy does not take the updates from the second.
        let mut second = ActivityState::default();
        second.on_event(ActivityEvent::Resume, &life);
        second.on_event(ActivityEvent::Resume, &life);
        first.on_event(ActivityEvent::Destroy, &life);
        first.on_event(ActivityEvent::Destroy, &life);
        assert!(life.location_wanted());
        second.on_event(ActivityEvent::Destroy, &life);
        assert!(!life.location_wanted(), "no activity left");
        // An activity destroyed before it was ever resumed changes nothing.
        let mut third = ActivityState::default();
        third.on_event(ActivityEvent::Destroy, &life);
        assert!(!life.location_wanted());
        let mut fourth = ActivityState::default();
        fourth.on_event(ActivityEvent::Resume, &life);
        assert!(life.location_wanted(), "the next activity asks again");
    }

    #[test]
    fn screen_off_and_on() {
        // Power button: Pause, Stop (and the window goes); power again: Resume.
        let life: Lifecycle<Arc<Fake>> = Lifecycle::default();
        let car = Arc::new(Fake::default());
        life.started(car.clone());
        let mut a = ActivityState::default();
        a.on_event(ActivityEvent::Resume, &life);
        for e in [ActivityEvent::LostFocus, ActivityEvent::Pause, ActivityEvent::Stop] {
            a.on_event(e, &life);
        }
        assert!(car.estop() && !a.controller_live(&life));
        a.on_event(ActivityEvent::Resume, &life);
        assert!(!a.controller_live(&life), "no focus yet (the lock screen)");
        a.on_event(ActivityEvent::GainedFocus, &life);
        assert!(a.controller_live(&life) && car.estop() && life.stopped_by_pause(true));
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
