//! `robocar-vesc`: VESC motor controller driver.
//!
//! Subscribes:
//!   cmd_vel                         geometry_msgs/Twist: linear.x speed (m/s), angular.z
//!                                   steering angle (rad)
//!   commands/motor/duty_cycle       std_msgs/Float64, -1..1
//!   commands/motor/current          std_msgs/Float64, A
//!   commands/motor/brake            std_msgs/Float64, A
//!   commands/motor/speed            std_msgs/Float64, electrical RPM
//!   commands/servo/position         std_msgs/Float64, 0..1
//! Publishes:
//!   vesc/state                      robocar_interfaces/VescState
//!   battery                         sensor_msgs/BatteryState
//!   odom                            nav_msgs/Odometry (wheel + steering dead reckoning)
//!   tf                              odom -> base_link (if publish_tf)
//!
//! A zero speed on `cmd_vel` stops the motor with a zero speed set-point, which makes the
//! VESC brake; zero current would only release the motor and let the car coast. The same
//! stop is sent if no motor command arrives for `cmd_timeout` seconds, and on
//! SIGINT/SIGTERM before exiting. After its own command timeout (1 s by default) the VESC
//! then releases the motor. If the USB port disappears the node keeps retrying and
//! reconnects, wherever the VESC re-enumerates.

use anyhow::Result;
use rclrs::*;
use robocar_hw::{serial, vesc};
use robocar_nodes::{header, init_logging, params, wait_for_port};
use ros_env::{
    geometry_msgs::msg::{Quaternion, TransformStamped, Twist},
    nav_msgs::msg::Odometry,
    robocar_interfaces::msg::VescState,
    sensor_msgs::msg::BatteryState,
    std_msgs::msg::Float64,
    tf2_msgs::msg::TFMessage,
};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError};
use std::sync::Arc;
use std::time::{Duration, Instant};

enum Ctl {
    Motor(vesc::Command),
    Servo(f64),
    Shutdown,
}

struct Params {
    speed_to_erpm_gain: Arc<MandatoryParameter<f64>>,
    speed_to_erpm_offset: Arc<MandatoryParameter<f64>>,
    steer_gain: Arc<MandatoryParameter<f64>>,
    steer_offset: Arc<MandatoryParameter<f64>>,
    servo_min: Arc<MandatoryParameter<f64>>,
    servo_max: Arc<MandatoryParameter<f64>>,
    max_erpm: Arc<MandatoryParameter<f64>>,
    cmd_timeout: Arc<MandatoryParameter<f64>>,
    poll_rate: Arc<MandatoryParameter<f64>>,
    wheelbase: Arc<MandatoryParameter<f64>>,
    publish_odom: Arc<MandatoryParameter<bool>>,
    publish_tf: Arc<MandatoryParameter<bool>>,
    odom_frame: Arc<MandatoryParameter<Arc<str>>>,
    base_frame: Arc<MandatoryParameter<Arc<str>>>,
}

impl Params {
    fn declare(node: &Node) -> Result<Params> {
        Ok(Params {
            speed_to_erpm_gain: params::declare(node, "speed_to_erpm_gain", 4614.0, "ERPM per m/s")?,
            speed_to_erpm_offset: params::declare(node, "speed_to_erpm_offset", 0.0, "ERPM at 0 m/s")?,
            steer_gain: params::declare(node, "steering_angle_to_servo_gain", -1.2135, "servo units per rad")?,
            steer_offset: params::declare(node, "steering_angle_to_servo_offset", 0.5304, "servo position for straight ahead")?,
            servo_min: params::declare(node, "servo_min", 0.15, "lowest servo position")?,
            servo_max: params::declare(node, "servo_max", 0.85, "highest servo position")?,
            max_erpm: params::declare(node, "max_erpm", 20000.0, "speed limit, ERPM")?,
            cmd_timeout: params::declare(node, "cmd_timeout", 0.5, "stop the motor after this long without a command (s)")?,
            poll_rate: params::declare(node, "poll_rate", 20.0, "telemetry rate (Hz)")?,
            wheelbase: params::declare(node, "wheelbase", 0.33, "front-to-rear axle distance (m), for odometry")?,
            publish_odom: params::declare(node, "publish_odom", true, "publish nav_msgs/Odometry on odom")?,
            publish_tf: params::declare(node, "publish_tf", false, "broadcast odom -> base_link on /tf")?,
            odom_frame: params::string(node, "odom_frame", "odom", "odometry frame")?,
            base_frame: params::string(node, "base_frame", "base_link", "robot frame")?,
        })
    }

    /// `None` for an angle that is not a number: the servo then keeps its position.
    fn servo_for_angle(&self, angle: f64) -> Option<f64> {
        self.servo_limited(self.steer_gain.get() * angle + self.steer_offset.get())
    }

    fn servo_limited(&self, position: f64) -> Option<f64> {
        vesc::servo_position(position, self.servo_min.get(), self.servo_max.get())
    }

    fn angle_for_servo(&self, servo: f64) -> f64 {
        let g = self.steer_gain.get();
        if g == 0.0 { 0.0 } else { (servo - self.steer_offset.get()) / g }
    }

    /// The motor command for a speed in m/s. Zero is a stop (the VESC brakes), not the
    /// ERPM offset and not zero current.
    fn motor_for_speed(&self, v: f64) -> vesc::Command {
        if v == 0.0 {
            return vesc::STOP;
        }
        let erpm = self.speed_to_erpm_gain.get() * v + self.speed_to_erpm_offset.get();
        vesc::speed_command(erpm, self.max_erpm.get())
    }

    fn speed_for_erpm(&self, erpm: f64) -> f64 {
        let g = self.speed_to_erpm_gain.get();
        if g == 0.0 { 0.0 } else { (erpm - self.speed_to_erpm_offset.get()) / g }
    }
}

struct Pubs {
    state: Publisher<VescState>,
    battery: Publisher<BatteryState>,
    odom: Publisher<Odometry>,
    tf: Publisher<TFMessage>,
}

fn main() -> Result<()> {
    init_logging();
    robocar_nodes::exit_on_panic();
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("vesc")?;
    let p = Arc::new(Params::declare(&node)?);
    let port_param = params::string(&node, "port", "auto", "serial port, or 'auto' to find the VESC by USB ID")?;

    let (tx, rx) = mpsc::channel::<Ctl>();

    // cmd_vel: speed and steering angle. (Subscriptions live until the end of main.)
    let _cmd_vel = {
        let (tx, p) = (tx.clone(), p.clone());
        node.create_subscription("cmd_vel", move |t: Twist| {
            let _ = tx.send(Ctl::Motor(p.motor_for_speed(t.linear.x)));
            if let Some(servo) = p.servo_for_angle(t.angular.z) {
                let _ = tx.send(Ctl::Servo(servo));
            }
        })?
    };
    // Raw command topics, as in the f1tenth/UCSD vesc_driver.
    type MakeCmd = fn(f64) -> vesc::Command;
    let raw: [(&str, MakeCmd); 4] = [
        ("commands/motor/duty_cycle", vesc::Command::SetDuty),
        ("commands/motor/current", vesc::Command::SetCurrent),
        ("commands/motor/brake", vesc::Command::SetCurrentBrake),
        ("commands/motor/speed", vesc::Command::SetRpm),
    ];
    let mut _raw_subs = Vec::new();
    for (topic, make) in raw {
        let tx = tx.clone();
        _raw_subs.push(node.create_subscription(topic, move |m: Float64| {
            // NaN would be encoded as 0 and infinity as the largest value: send neither.
            if m.data.is_finite() {
                let _ = tx.send(Ctl::Motor(make(m.data)));
            }
        })?);
    }
    let _servo_sub = {
        let tx = tx.clone();
        node.create_subscription("commands/servo/position", move |m: Float64| {
            let _ = tx.send(Ctl::Servo(m.data));
        })?
    };

    let pubs = Pubs {
        state: node.create_publisher("vesc/state")?,
        battery: node.create_publisher("battery")?,
        odom: node.create_publisher("odom")?,
        tf: node.create_publisher("/tf")?,
    };

    {
        let tx = tx.clone();
        robocar_nodes::exit_on_signal(move || {
            let _ = tx.send(Ctl::Shutdown);
            // Give the I/O thread time to write the stop command.
            std::thread::sleep(Duration::from_millis(200));
        });
    }

    let port = port_param.get().to_string();
    std::thread::spawn(move || io_thread(&port, rx, pubs, p));
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

fn io_thread(port_param: &str, rx: Receiver<Ctl>, pubs: Pubs, p: Arc<Params>) {
    let mut odom = OdomState::default();
    loop {
        let path = wait_for_port(port_param, "vesc");
        let mut port = match serial::open(&path, 115_200, Duration::from_millis(2)) {
            Ok(port) => port,
            Err(e) => {
                log::warn!("cannot open VESC port: {e}; retrying");
                std::thread::sleep(Duration::from_secs(1));
                continue;
            }
        };
        log::info!("VESC on {}", path.display());
        match run(port.as_mut(), &rx, &pubs, &p, &mut odom) {
            Ok(()) => {
                log::info!("motor stopped; exiting");
                robocar_nodes::exit_now(0);
            }
            Err(e) => log::warn!("VESC connection lost ({e}); reconnecting"),
        }
        std::thread::sleep(Duration::from_secs(1));
    }
}

/// Runs until shutdown (Ok) or an I/O error (Err).
fn run(
    port: &mut dyn serial::SerialPort,
    rx: &Receiver<Ctl>,
    pubs: &Pubs,
    p: &Params,
    odom: &mut OdomState,
) -> std::io::Result<()> {
    let mut dec = vesc::Decoder::default();
    let mut buf = [0u8; 512];
    let mut next_poll = Instant::now();
    let mut last_motor: Option<Instant> = None;
    let mut warned_no_reply = false;
    let mut last_reply = Instant::now();
    // The time without telemetry before a reconnect is not time travelled at the new speed.
    odom.last = None;
    // Commands that queued up while there was no port are old by now, however long that
    // was: drop them rather than replay the last one. Whoever still drives sends the next
    // within 50 ms.
    while let Ok(c) = rx.try_recv() {
        if matches!(c, Ctl::Shutdown) {
            port.write_all(&vesc::STOP.frame())?;
            port.flush()?;
            return Ok(());
        }
    }
    port.write_all(&vesc::Command::FwVersion.frame())?;

    loop {
        let wait = next_poll.saturating_duration_since(Instant::now()).min(Duration::from_millis(10));
        // Coalesce queued commands: only the newest motor and servo commands matter.
        let mut motor = None;
        let mut servo = None;
        let mut shutdown = false;
        let mut handle = |c: Ctl| match c {
            Ctl::Motor(m) => motor = Some(m),
            Ctl::Servo(s) => servo = Some(s),
            Ctl::Shutdown => shutdown = true,
        };
        match rx.recv_timeout(wait) {
            Ok(c) => {
                handle(c);
                while let Ok(c) = rx.try_recv() {
                    handle(c);
                }
            }
            Err(RecvTimeoutError::Timeout) => {}
            Err(RecvTimeoutError::Disconnected) => shutdown = true,
        }
        if shutdown {
            port.write_all(&vesc::STOP.frame())?;
            port.flush()?;
            return Ok(());
        }
        if let Some(m) = motor {
            port.write_all(&m.frame())?;
            last_motor = Some(Instant::now());
        }
        if let Some(s) = servo.and_then(|s| p.servo_limited(s)) {
            port.write_all(&vesc::Command::SetServoPos(s).frame())?;
            odom.servo = Some(s);
        }
        if let Some(t) = last_motor {
            if t.elapsed().as_secs_f64() > p.cmd_timeout.get() {
                port.write_all(&vesc::STOP.frame())?;
                last_motor = None;
                log::info!("no motor command for {:.2} s: motor stopped", p.cmd_timeout.get());
            }
        }

        let now = Instant::now();
        if now >= next_poll {
            port.write_all(&vesc::Command::GetValues.frame())?;
            let period = poll_period(p.poll_rate.get());
            next_poll = if now > next_poll + period { now + period } else { next_poll + period };
            if !warned_no_reply && last_reply.elapsed() > Duration::from_secs(3) {
                log::warn!("VESC is not answering (USB connected but no reply; is the battery connected?)");
                warned_no_reply = true;
            }
        }

        match port.read(&mut buf) {
            Ok(0) => return Err(std::io::Error::other("port closed")),
            Ok(n) => {
                for payload in dec.push(&buf[..n]) {
                    last_reply = Instant::now();
                    warned_no_reply = false;
                    if let Some(v) = vesc::Values::parse(&payload) {
                        publish(&v, pubs, p, odom);
                    } else if let Some(fw) = vesc::FwVersion::parse(&payload) {
                        log::info!("VESC firmware {}.{:02}, hardware {}", fw.major, fw.minor, fw.hw_name);
                    }
                }
            }
            Err(e) if serial::is_timeout(&e) => {}
            Err(e) => return Err(e),
        }
    }
}

/// Time between telemetry requests: 1..=200 Hz, and 20 Hz if `poll_rate` is not a number
/// (`Duration::from_secs_f64` panics on NaN).
fn poll_period(rate_hz: f64) -> Duration {
    let rate = if rate_hz.is_nan() { 20.0 } else { rate_hz.clamp(1.0, 200.0) };
    Duration::from_secs_f64(1.0 / rate)
}

#[derive(Default)]
struct OdomState {
    x: f64,
    y: f64,
    yaw: f64,
    last: Option<Instant>,
    /// Last servo position sent (steering angle is derived from it).
    servo: Option<f64>,
}

fn yaw_quaternion(yaw: f64) -> Quaternion {
    Quaternion { x: 0.0, y: 0.0, z: (yaw / 2.0).sin(), w: (yaw / 2.0).cos() }
}

fn publish(v: &vesc::Values, pubs: &Pubs, p: &Params, odom: &mut OdomState) {
    let state = VescState {
        header: header(""),
        temp_fet: v.temp_fet,
        temp_motor: v.temp_motor,
        current_motor: v.current_motor,
        current_input: v.current_input,
        duty_cycle: v.duty_cycle,
        erpm: v.erpm,
        voltage_input: v.voltage_input,
        amp_hours: v.amp_hours,
        amp_hours_charged: v.amp_hours_charged,
        watt_hours: v.watt_hours,
        watt_hours_charged: v.watt_hours_charged,
        tachometer: v.tachometer,
        tachometer_abs: v.tachometer_abs,
        fault_code: v.fault_code,
    };
    let _ = pubs.state.publish(&state);

    let battery = BatteryState {
        header: header(""),
        voltage: v.voltage_input as f32,
        current: -(v.current_input as f32), // ROS: negative while discharging
        temperature: f32::NAN,
        charge: f32::NAN,
        capacity: f32::NAN,
        design_capacity: f32::NAN,
        percentage: f32::NAN,
        power_supply_status: BatteryState::POWER_SUPPLY_STATUS_DISCHARGING,
        present: true,
        ..Default::default()
    };
    let _ = pubs.battery.publish(&battery);

    // Dead reckoning (kinematic bicycle model).
    let now = Instant::now();
    let dt = odom.last.map(|t| (now - t).as_secs_f64()).unwrap_or(0.0).min(0.5);
    odom.last = Some(now);
    let speed = p.speed_for_erpm(v.erpm);
    let steer = odom.servo.map(|s| p.angle_for_servo(s)).unwrap_or(0.0);
    let yaw_rate = speed * steer.tan() / p.wheelbase.get().max(0.01);
    odom.x += speed * odom.yaw.cos() * dt;
    odom.y += speed * odom.yaw.sin() * dt;
    odom.yaw += yaw_rate * dt;

    let odom_frame = p.odom_frame.get().to_string();
    let base_frame = p.base_frame.get().to_string();
    if p.publish_odom.get() {
        let mut msg = Odometry { header: header(&odom_frame), child_frame_id: base_frame.clone(), ..Default::default() };
        msg.pose.pose.position.x = odom.x;
        msg.pose.pose.position.y = odom.y;
        msg.pose.pose.orientation = yaw_quaternion(odom.yaw);
        msg.twist.twist.linear.x = speed;
        msg.twist.twist.angular.z = yaw_rate;
        // Rough, constant uncertainties for wheel odometry.
        for (i, c) in [0.01, 0.01, 1e6, 1e6, 1e6, 0.03].iter().enumerate() {
            msg.pose.covariance[i * 7] = *c;
            msg.twist.covariance[i * 7] = *c;
        }
        let _ = pubs.odom.publish(&msg);
    }
    if p.publish_tf.get() {
        let mut t = TransformStamped { header: header(&odom_frame), child_frame_id: base_frame, ..Default::default() };
        t.transform.translation.x = odom.x;
        t.transform.translation.y = odom.y;
        t.transform.rotation = yaw_quaternion(odom.yaw);
        let _ = pubs.tf.publish(&TFMessage { transforms: vec![t] });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn poll_period_never_panics() {
        assert_eq!(poll_period(20.0), Duration::from_millis(50));
        assert_eq!(poll_period(0.0), Duration::from_secs(1));
        assert_eq!(poll_period(-5.0), Duration::from_secs(1));
        assert_eq!(poll_period(1e9), Duration::from_millis(5));
        assert_eq!(poll_period(f64::INFINITY), Duration::from_millis(5));
        assert_eq!(poll_period(f64::NAN), Duration::from_millis(50));
    }
}
