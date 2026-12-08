//! `android_main`: the activity's lifecycle and input.
//!
//! - Lifecycle: Pause or Stop engages the emergency stop (see `lifecycle::ActivityState`,
//!   tested on the host); the window comes and goes with InitWindow / TerminateWindow;
//!   Destroy ends this function, while the car and its threads keep running for the next
//!   activity in this process.
//! - Input: the game controller (sticks, triggers, buttons) becomes `Gamepad` states for
//!   the car, repeated at 20 Hz; a tap on the bottom bar of the screen is the emergency
//!   stop; a tap on the simulator's button turns it on or off; a tap elsewhere asks again
//!   for missing permissions.

use super::estop::Tap;
use super::gamepad::{self, AxisLayout, Axes, PadState};
use super::lifecycle::{ActivityEvent, ActivityState};
use super::render::{self, Screen};
use super::screen::InsetsPoll;
use super::start::{self, Process};
use crate::jni::{self as aj, input_devices, permissions, ui};
use android_activity::input::{Axis, InputEvent, KeyAction, MotionAction, MotionEvent};
use android_activity::{AndroidApp, InputStatus, MainEvent, PollEvent, WindowManagerFlags};
use std::sync::{Arc, Once};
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
    ui::on_activity(app, "requestPermissions", move |env, activity| permissions::request(env, activity, &missing));
}

/// The screen's density and what the system bars and the display cutout cover of the
/// window, for the layout (the insets are read on the Java main thread).
fn refresh_screen(app: &AndroidApp, screen: &Arc<Screen>) {
    screen.set_density(app.config().density());
    let s = screen.clone();
    ui::on_activity(app, "window insets", move |env, activity| {
        if let Some(insets) = ui::window_insets(env, activity)? {
            s.set_insets(insets);
        }
        Ok(())
    });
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
    let mut activity = ActivityState::default();
    let mut last_device_check = Instant::now();
    let mut insets_poll = InsetsPoll::default();
    while !activity.destroyed() {
        let mut pad_changed = false;
        app.poll_events(Some(Duration::from_millis(20)), |event| {
            let PollEvent::Main(e) = event else { return };
            let event = match e {
                MainEvent::InitWindow { .. } => {
                    screen.set_window(app.native_window());
                    return refresh_screen(&app, &screen);
                }
                // Rotated, resized (split screen), the bars shown or hidden, a cutout. Turned
                // over between the two landscapes the size and the configuration stay the
                // same: the redraw Android asks for after any rotation is the sign (and the
                // poll below, sooner after the phone turned).
                MainEvent::WindowResized { .. }
                | MainEvent::RedrawNeeded { .. }
                | MainEvent::ContentRectChanged { .. }
                | MainEvent::ConfigChanged { .. }
                | MainEvent::InsetsChanged { .. } => return refresh_screen(&app, &screen),
                MainEvent::TerminateWindow { .. } => return screen.set_window(None),
                MainEvent::Pause => ActivityEvent::Pause,
                MainEvent::Stop => ActivityEvent::Stop,
                MainEvent::Resume { .. } => ActivityEvent::Resume,
                MainEvent::LostFocus => ActivityEvent::LostFocus,
                MainEvent::GainedFocus => ActivityEvent::GainedFocus,
                MainEvent::Destroy => ActivityEvent::Destroy,
                _ => return,
            };
            let reaction = process.on_event(&mut activity, event);
            if reaction.reset_pad {
                pad.reset();
            }
            if reaction.ask_permissions {
                ask_permissions(&app);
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
        // Insets change without an event of their own on some versions (a navigation mode
        // switched in the settings, the screen turned over from one landscape to the
        // other): read them again once a second, and more often just after the phone turned.
        let turned = process.shared().and_then(|s| s.sensors.device_orientation());
        if insets_poll.due(now, turned) {
            refresh_screen(&app, &screen);
        }
        if now.duration_since(last_device_check) >= Duration::from_secs(1) {
            last_device_check = now;
            if pad.device().is_some() {
                match input_devices::device_ids() {
                    Ok(ids) => pad.check_devices(&ids),
                    Err(e) => log::warn!("InputDevice.getDeviceIds: {e}"),
                }
            }
        }
        // Until the car has started the controller's input goes nowhere.
        if let Some(shared) = process.shared() {
            if process.controller_live(&activity) {
                if let Some(p) = pad.publish(now, pad_changed) {
                    shared.car.on_gamepad(p);
                }
            } else if let Some(p) = pad.take_disconnect(now) {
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
        rx: p.axis_value(Axis::Rx),
        ry: p.axis_value(Axis::Ry),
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
                let device = m.device_id();
                if !pad.knows_layout(device) {
                    // Where its right stick and triggers are, from the axes it has.
                    let layout = match input_devices::axes(device, &gamepad::LAYOUT_AXES) {
                        Ok(have) => AxisLayout::from_axes(|a| have.contains(&a)),
                        Err(e) => {
                            log::warn!("controller {device}: its axes: {e}");
                            AxisLayout::default()
                        }
                    };
                    log::info!("controller {device}: {layout:?}");
                    pad.set_layout(device, layout);
                }
                pad.on_axes(device, axes(m));
                return (InputStatus::Handled, true);
            }
            if gamepad::is_touchscreen(source) {
                let down = matches!(m.action(), MotionAction::Down | MotionAction::PointerDown);
                if down {
                    let p = m.pointer_at_index(m.pointer_index());
                    touch(p.x(), p.y(), process, screen, app);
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
            if gamepad::is_controller_key(source, keycode as i32) && pad.on_key(k.device_id(), keycode as i32, down) {
                return (InputStatus::Handled, k.repeat_count() == 0);
            }
            (InputStatus::Unhandled, false)
        }
        _ => (InputStatus::Unhandled, false),
    }
}

/// A finger touched the screen at (`x`, `y`) (window pixels).
fn touch(x: f32, y: f32, process: &Process, screen: &Screen, app: &AndroidApp) {
    let shared = process.shared();
    if screen.touch_in_bar(y) {
        let engaged = process.estop();
        // The engage or release runs under the shared tap memory's lock (as the website's
        // does), so a stop tapped elsewhere between the 3 s check and the release is not undone.
        let engage = || {
            // Before the car exists this is latched and engaged when it does.
            log::warn!("emergency stop: engaged on the screen");
            process.engage_estop();
        };
        let release = || match &shared {
            Some(s) => {
                log::info!("emergency stop: released on the screen");
                s.car.set_estop(false);
            }
            None => log::info!("emergency stop: no release before the car has started"),
        };
        let tap = screen.estop.lock().unwrap_or_else(|p| p.into_inner()).tap(&*process.taps, engaged, Instant::now(), engage, release);
        if tap == Tap::TooSoon {
            log::info!("emergency stop: release refused (tapped within 3 s)");
        }
    } else if let Some(s) = shared.as_ref().filter(|_| screen.touch_on_sim_button(x, y)) {
        // On or off; either engages the emergency stop. What came of it is on the screen.
        match s.sim.action("toggle", None) {
            Ok(m) => log::info!("simulator (screen): {m}"),
            Err(e) => log::info!("simulator (screen): {e}"),
        }
    } else if shared.is_none_or(|s| !s.status().missing.is_empty()) {
        ask_permissions(app);
    }
}
