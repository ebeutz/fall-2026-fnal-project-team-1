//! `robocar-joy`: Linux joystick driver (a Python-free `joy_linux`).
//!
//! Publishes `joy` (sensor_msgs/Joy) on every change and at `autorepeat_rate` while the
//! controller is connected. Axes follow the ROS joy convention (stick up / left = +1).
//! A Bluetooth controller that disconnects is picked up again when it reconnects (the
//! container must see the host's live /dev, see scripts/run.sh).
//!
//! "Connected" means that the js device exists. The node cannot see the radio link: a
//! controller that is switched off or out of range stays "connected", with its last state
//! repeated, until the Bluetooth stack removes the device (after the link supervision
//! timeout; BlueZ 5.73 to 5.76 do not remove it at all). `idle_timeout` bounds that: after
//! that long without any event the last state is no longer repeated, and `robocar-teleop`
//! stops when `joy` goes quiet. It is off by default because a controller held perfectly
//! still sends no events either.

use anyhow::Result;
use rclrs::*;
use robocar_hw::joystick::{JoyState, Joystick};
use robocar_nodes::{header, init_logging, params, wait_for_port};
use ros_env::sensor_msgs::msg::Joy;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// The controller while its device is open.
struct Live {
    state: JoyState,
    last_event: Instant,
    /// `idle_timeout` has passed since `last_event` (and it has been logged).
    idle: bool,
}

impl Live {
    fn new() -> Live {
        Live { state: JoyState::default(), last_event: Instant::now(), idle: false }
    }
}

fn to_msg(s: &JoyState, deadzone: f64) -> Joy {
    Joy {
        header: header("joy"),
        axes: s.axes_normalized(deadzone as f32),
        buttons: s.buttons.iter().map(|&b| b as i32).collect(),
    }
}

fn main() -> Result<()> {
    init_logging();
    robocar_nodes::exit_on_panic();
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("joy")?;

    let device = params::string(&node, "device", "auto", "joystick device, or 'auto' (name contains Xbox)")?;
    let deadzone = params::declare(&node, "deadzone", 0.05, "axis dead zone (0..0.9)")?;
    let rate = params::declare(&node, "autorepeat_rate", 20.0, "republish rate while connected (Hz), 0 = only on change")?;
    let idle_timeout = params::declare(
        &node,
        "idle_timeout",
        0.0,
        "stop repeating the last state after this long without an event from the controller (s), 0 = never",
    )?;

    let publisher = node.create_publisher::<Joy>("joy")?;
    robocar_nodes::exit_on_signal(|| {});

    // None while disconnected.
    let state: Arc<Mutex<Option<Live>>> = Arc::new(Mutex::new(None));

    let period = Duration::from_secs_f64(1.0 / rate.get().max(0.1));
    let _repeat = {
        let (state, publisher, deadzone, rate) = (state.clone(), publisher.clone(), deadzone.clone(), rate.clone());
        node.create_timer_repeating(period, move || {
            if rate.get() <= 0.0 {
                return;
            }
            if let Some(live) = state.lock().unwrap().as_mut() {
                let limit = idle_timeout.get();
                if limit > 0.0 && live.last_event.elapsed().as_secs_f64() > limit {
                    if !live.idle {
                        log::warn!("no event from the controller for {limit} s: not repeating its last state (idle_timeout)");
                        live.idle = true;
                    }
                    return;
                }
                let _ = publisher.publish(to_msg(&live.state, deadzone.get()));
            }
        })?
    };

    let device_param = device.get().to_string();
    std::thread::spawn(move || loop {
        let path = wait_for_port(&device_param, "joystick");
        let mut js = match Joystick::open(&path) {
            Ok(j) => j,
            Err(e) => {
                log::warn!("cannot open {}: {e}; retrying", path.display());
                std::thread::sleep(Duration::from_secs(1));
                continue;
            }
        };
        log::info!("joystick on {}", path.display());
        *state.lock().unwrap() = Some(Live::new());
        loop {
            match js.next_event() {
                Ok(ev) => {
                    let mut guard = state.lock().unwrap();
                    let live = guard.get_or_insert_with(Live::new);
                    // Any event shows that the controller is there, also one that
                    // changes nothing.
                    live.last_event = Instant::now();
                    live.idle = false;
                    if live.state.apply(&ev) {
                        let _ = publisher.publish(to_msg(&live.state, deadzone.get()));
                    }
                }
                Err(e) => {
                    log::warn!("joystick disconnected ({e})");
                    break;
                }
            }
        }
        *state.lock().unwrap() = None;
        std::thread::sleep(Duration::from_secs(1));
    });

    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}
