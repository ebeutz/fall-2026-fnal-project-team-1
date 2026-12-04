//! `robocar-teleop`: joystick to `cmd_vel`, with a dead-man button.
//!
//! While `enable_button` is held, publishes geometry_msgs/Twist on `cmd_vel` at 20 Hz:
//! linear.x = throttle axis x max_speed (turbo_speed while `turbo_button` is also held),
//! angular.z = steering axis x max_steering (a steering angle, as robocar-vesc expects).
//! Releasing the button, or losing the joystick for `joy_timeout`, publishes one zero
//! command and then stays silent so an autonomous controller can drive.

use anyhow::Result;
use rclrs::*;
use robocar_nodes::{init_logging, params};
use ros_env::{geometry_msgs::msg::Twist, sensor_msgs::msg::Joy};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

#[derive(Default)]
struct Latest {
    joy: Option<(Joy, Instant)>,
    active: bool,
}

fn main() -> Result<()> {
    init_logging();
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("teleop")?;

    let axis_throttle = params::declare(&node, "axis_throttle", 1i64, "joy axis for speed")?;
    let axis_steering = params::declare(&node, "axis_steering", 3i64, "joy axis for steering")?;
    let enable_button = params::declare(&node, "enable_button", 4i64, "dead-man button (hold to drive)")?;
    let turbo_button = params::declare(&node, "turbo_button", 5i64, "hold with enable for turbo_speed (-1 = none)")?;
    let max_speed = params::declare(&node, "max_speed", 1.0, "speed at full stick (m/s)")?;
    let turbo_speed = params::declare(&node, "turbo_speed", 2.5, "speed at full stick in turbo (m/s)")?;
    let max_steering = params::declare(&node, "max_steering", 0.4, "steering angle at full stick (rad)")?;
    let invert_throttle = params::declare(&node, "invert_throttle", false, "flip the throttle axis")?;
    let invert_steering = params::declare(&node, "invert_steering", false, "flip the steering axis")?;
    let joy_timeout = params::declare(&node, "joy_timeout", 0.5, "stop if no joy message for this long (s)")?;

    let cmd_pub = node.create_publisher::<Twist>("cmd_vel")?;
    let latest = Arc::new(Mutex::new(Latest::default()));

    let _joy_sub = {
        let latest = latest.clone();
        node.create_subscription("joy", move |j: Joy| {
            latest.lock().unwrap().joy = Some((j, Instant::now()));
        })?
    };

    let _timer = node.create_timer_repeating(Duration::from_millis(50), move || {
        let mut l = latest.lock().unwrap();
        let fresh = l.joy.as_ref().filter(|(_, t)| t.elapsed().as_secs_f64() <= joy_timeout.get());
        let button = |j: &Joy, b: i64| b >= 0 && j.buttons.get(b as usize).copied().unwrap_or(0) != 0;
        let axis = |j: &Joy, a: i64| if a >= 0 { j.axes.get(a as usize).copied().unwrap_or(0.0) as f64 } else { 0.0 };

        let cmd = fresh.filter(|(j, _)| button(j, enable_button.get())).map(|(j, _)| {
            let speed = if button(j, turbo_button.get()) { turbo_speed.get() } else { max_speed.get() };
            let mut t = Twist::default();
            t.linear.x = axis(j, axis_throttle.get()) * speed * if invert_throttle.get() { -1.0 } else { 1.0 };
            t.angular.z = axis(j, axis_steering.get()) * max_steering.get() * if invert_steering.get() { -1.0 } else { 1.0 };
            t
        });
        match cmd {
            Some(t) => {
                l.active = true;
                let _ = cmd_pub.publish(&t);
            }
            None if l.active => {
                l.active = false;
                let _ = cmd_pub.publish(Twist::default());
            }
            None => {}
        }
    })?;

    robocar_nodes::exit_on_signal(|| {});
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}
