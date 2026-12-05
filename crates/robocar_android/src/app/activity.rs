//! `android_main`: the activity's lifecycle and input.
//!
//! - Lifecycle: Pause or Stop engages the emergency stop (see `Shared::set_paused`); the
//!   window comes and goes with InitWindow / TerminateWindow; Destroy ends this function,
//!   while the car and its threads keep running for the next activity in this process.
//! - Input: the game controller (sticks, triggers, buttons) becomes `Gamepad` states for
//!   the car, repeated at 20 Hz; a tap on the bottom bar of the screen is the emergency
//!   stop; a tap elsewhere asks again for missing permissions.

use super::estop::Tap;
use super::gamepad::{self, Axes, PadState};
use super::render::{self, Screen};
use super::start::{self, Process};
use crate::jni::{self as aj, input_devices, permissions};
use android_activity::input::{Axis, InputEvent, KeyAction, MotionAction, MotionEvent};
use android_activity::{AndroidApp, InputStatus, MainEvent, PollEvent, WindowManagerFlags};
use std::sync::Once;
use std::time::{Duration, Instant};

fn init_logging() {
    static ONCE: Once = Once::new();
    ONCE.call_once(|| {
        android_logger::init_once(android_logger::Config::default().with_max_level(log::LevelFilter::Info).with_tag("robocar"));
        // A panic's message goes to stderr, which Android throws away: log it.
        let default = std::panic::take_hook();
        std::panic::set_hook(Box::new(move |info| {
            log::error!("panic: {info}");
            default(info);
        }));
    });
}

/// Ask for the missing permissions, on the Java main thread.
fn ask_permissions(app: &AndroidApp) {
    let missing: Vec<&str> = permissions::WANTED.into_iter().filter(|p| !permissions::granted(p)).collect();
    if missing.is_empty() {
        return;
    }
    log::info!("asking for {missing:?}");
    let a = app.clone();
    let wanted: Vec<String> = missing.iter().map(|s| s.to_string()).collect();
    app.run_on_java_main_thread(Box::new(move || {
        let refs: Vec<&str> = wanted.iter().map(String::as_str).collect();
        if let Err(e) = permissions::request(a.activity_as_ptr(), &refs) {
            log::error!("requestPermissions: {e}");
        }
    }));
}

pub fn run(app: AndroidApp) {
    init_logging();
    log::info!("android_main: activity created");
    if let Err(e) = aj::init_app_context(app.activity_as_ptr()) {
        // Without a context nothing of the framework is reachable; still show the screen.
        log::error!("application context: {e}");
    }
    // Starts the car in the background (once per process): this thread must answer
    // Android's lifecycle calls at once.
    let process = start::process(&app);
    app.set_window_flags(WindowManagerFlags::KEEP_SCREEN_ON, WindowManagerFlags::empty());
    let screen = render::spawn(process);

    let mut pad = PadState::default();
    let mut asked = false;
    let mut focused = true;
    let mut last_device_check = Instant::now();
    let mut quit = false;
    while !quit {
        let mut pad_changed = false;
        app.poll_events(Some(Duration::from_millis(20)), |event| {
            if let PollEvent::Main(e) = event {
                match e {
                    MainEvent::InitWindow { .. } => screen.set_window(app.native_window()),
                    MainEvent::TerminateWindow { .. } => screen.set_window(None),
                    MainEvent::Pause | MainEvent::Stop => {
                        process.set_paused(true);
                        pad.reset();
                    }
                    MainEvent::Resume { .. } => {
                        process.set_paused(false);
                        if !asked {
                            asked = true;
                            ask_permissions(&app);
                        }
                    }
                    MainEvent::LostFocus => {
                        // Controller events go elsewhere now (a dialog, the notification
                        // shade): a release of LB would be missed.
                        focused = false;
                        pad.reset();
                    }
                    MainEvent::GainedFocus => focused = true,
                    MainEvent::Destroy => quit = true,
                    _ => {}
                }
            }
        });

        // Input: the controller and touches.
        match app.input_events_iter() {
            Ok(mut iter) => loop {
                let more = iter.next(|event| {
                    let (status, changed) = handle_input(event, &mut pad, process, &screen, &app);
                    pad_changed |= changed;
                    status
                });
                if !more {
                    break;
                }
            },
            Err(e) => log::warn!("input: {e:?}"),
        }

        // A controller switched off or out of range sends nothing: check that its device
        // still exists.
        let now = Instant::now();
        if now.duration_since(last_device_check) >= Duration::from_secs(1) {
            last_device_check = now;
            if let Some(dev) = pad.device() {
                match input_devices::device_ids() {
                    Ok(ids) if !ids.contains(&dev) => pad.device_gone(),
                    Ok(_) => {}
                    Err(e) => log::warn!("InputDevice.getDeviceIds: {e}"),
                }
            }
        }
        // Until the car has started the controller's input goes nowhere.
        if let Some(shared) = process.shared() {
            if !process.paused() && focused {
                if let Some(p) = pad.publish(now, pad_changed) {
                    shared.car.on_gamepad(p);
                }
            } else if let Some(p) = pad.publish(now, false).filter(|p| !p.connected) {
                shared.car.on_gamepad(p);
            }
        }
    }
    screen.stop();
    log::info!("android_main: activity destroyed (the car keeps running)");
}

/// The controller's axes in one MotionEvent (the latest sample of pointer 0).
fn axes(m: &MotionEvent) -> Axes {
    let p = m.pointer_at_index(0);
    Axes {
        x: p.axis_value(Axis::X),
        y: p.axis_value(Axis::Y),
        z: p.axis_value(Axis::Z),
        rz: p.axis_value(Axis::Rz),
        ltrigger: p.axis_value(Axis::Ltrigger),
        rtrigger: p.axis_value(Axis::Rtrigger),
        brake: p.axis_value(Axis::Brake),
        gas: p.axis_value(Axis::Gas),
    }
}

/// One input event; whether it was handled, and whether the controller state changed.
fn handle_input(event: &InputEvent, pad: &mut PadState, process: &Process, screen: &Screen, app: &AndroidApp) -> (InputStatus, bool) {
    match event {
        InputEvent::MotionEvent(m) => {
            let source: u32 = m.source().into();
            if gamepad::is_controller(source) {
                pad.on_axes(m.device_id(), axes(m));
                return (InputStatus::Handled, true);
            }
            if gamepad::is_touchscreen(source) {
                let down = matches!(m.action(), MotionAction::Down | MotionAction::PointerDown);
                if down {
                    let p = m.pointer_at_index(m.pointer_index());
                    touch(p.y(), process, screen, app);
                }
                return (InputStatus::Handled, false);
            }
            (InputStatus::Unhandled, false)
        }
        InputEvent::KeyEvent(k) => {
            let source: u32 = k.source().into();
            let keycode: u32 = k.key_code().into();
            let down = match k.action() {
                KeyAction::Down => true,
                KeyAction::Up => false,
                _ => return (InputStatus::Unhandled, false),
            };
            // The controller's buttons, also when the source says only "keyboard"
            // (some controllers report their buttons that way).
            let controller = gamepad::is_controller(source) || (gamepad::KEYCODE_BUTTON_A..=gamepad::KEYCODE_BUTTON_MODE).contains(&(keycode as i32));
            if controller && pad.on_key(k.device_id(), keycode as i32, down) {
                return (InputStatus::Handled, k.repeat_count() == 0);
            }
            (InputStatus::Unhandled, false)
        }
        _ => (InputStatus::Unhandled, false),
    }
}

/// A finger touched the screen at height `y` (window pixels).
fn touch(y: f32, process: &Process, screen: &Screen, app: &AndroidApp) {
    let shared = process.shared();
    if screen.touch_in_bar(y) {
        let engaged = process.estop();
        let tap = screen.estop.lock().unwrap_or_else(|p| p.into_inner()).tap(&*process.taps, engaged, Instant::now());
        match (tap, shared) {
            (Tap::Engage, _) => {
                // Before the car exists this is latched and engaged when it does.
                log::warn!("emergency stop: engaged on the screen");
                process.engage_estop();
            }
            (Tap::Release, Some(s)) => {
                log::info!("emergency stop: released on the screen");
                s.car.set_estop(false);
            }
            (Tap::Release, None) => log::info!("emergency stop: no release before the car has started"),
            (Tap::TooSoon, _) => log::info!("emergency stop: release refused (tapped within 3 s)"),
        }
    } else if shared.is_none_or(|s| !s.status().missing.is_empty()) {
        ask_permissions(app);
    }
}
