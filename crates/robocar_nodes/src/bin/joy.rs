//! `robocar-joy`: Linux joystick driver (a Python-free `joy_linux`).
//!
//! Publishes `joy` (sensor_msgs/Joy) on every change and at `autorepeat_rate` while the
//! controller is connected. Axes follow the ROS joy convention (stick up / left = +1).
//! A Bluetooth controller that disconnects is picked up again when it reconnects (the
//! container must see the host's live /dev, see scripts/run.sh).

use anyhow::Result;
use rclrs::*;
use robocar_hw::joystick::{JoyState, Joystick};
use robocar_nodes::{header, init_logging, params, wait_for_port};
use ros_env::sensor_msgs::msg::Joy;
use std::sync::{Arc, Mutex};
use std::time::Duration;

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

    let publisher = node.create_publisher::<Joy>("joy")?;
    robocar_nodes::exit_on_signal(|| {});

    // None while disconnected.
    let state: Arc<Mutex<Option<JoyState>>> = Arc::new(Mutex::new(None));

    let period = Duration::from_secs_f64(1.0 / rate.get().max(0.1));
    let _repeat = {
        let (state, publisher, deadzone, rate) = (state.clone(), publisher.clone(), deadzone.clone(), rate.clone());
        node.create_timer_repeating(period, move || {
            if rate.get() <= 0.0 {
                return;
            }
            if let Some(s) = state.lock().unwrap().as_ref() {
                let _ = publisher.publish(to_msg(s, deadzone.get()));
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
        *state.lock().unwrap() = Some(JoyState::default());
        loop {
            match js.next_event() {
                Ok(ev) => {
                    let mut guard = state.lock().unwrap();
                    let s = guard.get_or_insert_with(JoyState::default);
                    if s.apply(&ev) {
                        let _ = publisher.publish(to_msg(s, deadzone.get()));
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
