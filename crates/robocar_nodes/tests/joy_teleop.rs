//! Runs `robocar-joy` and `robocar-teleop` against a joystick emulated with a FIFO that
//! carries `struct js_event` records (linux/joystick.h), numbered as the xpadneo driver
//! numbers an Xbox controller (the layout the default parameters are for): left stick Y
//! axis 1, right stick X axis 3, LB button 4, RB button 5. Checks `cmd_vel` as
//! robocar-safety receives it: signs, the dead-man button, turbo, and what happens when
//! the controller goes away.
//! Needs a working ROS 2 middleware, as every test of this crate needs ROS to link.

use rclrs::*;
use ros_env::geometry_msgs::msg::Twist;
use std::ffi::CString;
use std::fs::File;
use std::io::Write;
use std::process::{Child, Command};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const BUTTON: u8 = 0x01;
const AXIS: u8 = 0x02;
const INIT: u8 = 0x80;

/// `struct js_event { __u32 time; __s16 value; __u8 type; __u8 number; }`
fn event(value: i16, kind: u8, number: u8) -> [u8; 8] {
    let mut b = [0u8; 8];
    b[4..6].copy_from_slice(&value.to_ne_bytes());
    b[6] = kind;
    b[7] = number;
    b
}

struct KillOnDrop(Child);

impl Drop for KillOnDrop {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

#[test]
fn stick_to_cmd_vel_with_dead_man_and_disconnect() {
    let id = std::process::id();
    let dir = std::env::temp_dir().join(format!("joy_teleop_test_{id}"));
    std::fs::create_dir_all(&dir).unwrap();
    let device = dir.join("js0");
    let _ = std::fs::remove_file(&device);
    let c_path = CString::new(device.to_str().unwrap()).unwrap();
    // SAFETY: `c_path` is a valid C string.
    assert_eq!(unsafe { libc::mkfifo(c_path.as_ptr(), 0o600) }, 0);
    // Read-write, so that opening does not wait for the node; this is the only writer.
    let mut js = File::options().read(true).write(true).open(&device).unwrap();

    let ns = format!("/joy_teleop_test_{id}");
    let _joy = KillOnDrop(
        Command::new(env!("CARGO_BIN_EXE_robocar-joy"))
            .args(["--ros-args", "-r", &format!("__node:=joy_teleop_test_{id}_joy"), "-r", &format!("joy:={ns}/joy")])
            .args(["-p", &format!("device:={}", device.display())])
            .spawn()
            .unwrap(),
    );
    let _teleop = KillOnDrop(
        Command::new(env!("CARGO_BIN_EXE_robocar-teleop"))
            .args(["--ros-args", "-r", &format!("__node:=joy_teleop_test_{id}_teleop")])
            .args(["-r", &format!("joy:={ns}/joy"), "-r", &format!("cmd_vel:={ns}/cmd_vel")])
            .spawn()
            .unwrap(),
    );

    let context = Context::default_from_env().unwrap();
    let mut executor = context.create_basic_executor();
    let me = executor.create_node(&*format!("joy_teleop_test_{id}_sub")).unwrap();
    let cmds: Arc<Mutex<Vec<(Instant, Twist)>>> = Arc::default();
    let _sub = {
        let cmds = cmds.clone();
        me.create_subscription(&*format!("{ns}/cmd_vel"), move |t: Twist| cmds.lock().unwrap().push((Instant::now(), t))).unwrap()
    };
    let count = || cmds.lock().unwrap().len();
    let last = || cmds.lock().unwrap().last().map(|(_, t)| (t.linear.x, t.angular.z));
    let near = |a: f64, b: f64| (a - b).abs() < 1e-4;
    let spin_for = |executor: &mut Executor, d: Duration| drop(executor.spin(SpinOptions::default().timeout(d)));
    // Spin until the newest command is (speed, steering).
    let expect = |executor: &mut Executor, what: &str, speed: f64, steering: f64, timeout_s: u64| {
        let started = Instant::now();
        while !last().is_some_and(|(v, s)| near(v, speed) && near(s, steering)) {
            assert!(started.elapsed() < Duration::from_secs(timeout_s), "{what}: wanted ({speed}, {steering}), the newest command is {:?}", last());
            spin_for(executor, Duration::from_millis(20));
        }
    };

    // What the kernel sends on open: the state of every axis and button, flagged INIT.
    // The triggers (axes 2 and 5) rest at their minimum.
    for n in 0..8 {
        js.write_all(&event(if n == 2 || n == 5 { -32767 } else { 0 }, AXIS | INIT, n)).unwrap();
    }
    for n in 0..11 {
        js.write_all(&event(0, BUTTON | INIT, n)).unwrap();
    }
    // Stick fully forward (the kernel reports up as negative) with LB held: forward at
    // max_speed (1 m/s). (The long timeout is for discovery.)
    js.write_all(&event(-32767, AXIS, 1)).unwrap();
    js.write_all(&event(1, BUTTON, 4)).unwrap();
    expect(&mut executor, "LB + stick forward", 1.0, 0.0, 60);

    // Right stick left (the kernel reports left as negative): a positive steering angle,
    // which is a left turn in ROS (max_steering 0.4 rad).
    js.write_all(&event(-32767, AXIS, 3)).unwrap();
    expect(&mut executor, "steer left", 1.0, 0.4, 5);
    js.write_all(&event(32767, AXIS, 3)).unwrap();
    expect(&mut executor, "steer right", 1.0, -0.4, 5);
    js.write_all(&event(0, AXIS, 3)).unwrap();
    // RB: turbo_speed (2.5 m/s).
    js.write_all(&event(1, BUTTON, 5)).unwrap();
    expect(&mut executor, "turbo", 2.5, 0.0, 5);
    js.write_all(&event(0, BUTTON, 5)).unwrap();
    // Stick back: reverse.
    js.write_all(&event(32767, AXIS, 1)).unwrap();
    expect(&mut executor, "reverse", -1.0, 0.0, 5);
    // A stick inside the dead zone (5 %) is zero, not a creep.
    js.write_all(&event(-1000, AXIS, 1)).unwrap();
    expect(&mut executor, "dead zone", 0.0, 0.0, 5);
    js.write_all(&event(-32767, AXIS, 1)).unwrap();
    expect(&mut executor, "forward again", 1.0, 0.0, 5);

    // Releasing LB with the stick still forward: one zero command, then silence (so that
    // the navigator can drive). Without the dead-man button the stick commands nothing.
    js.write_all(&event(0, BUTTON, 4)).unwrap();
    expect(&mut executor, "LB released", 0.0, 0.0, 5);
    let sent = count();
    spin_for(&mut executor, Duration::from_millis(600));
    assert_eq!(count(), sent, "teleop kept publishing after LB was released");

    // The controller disappears while driving (the js device is removed: reads fail).
    js.write_all(&event(1, BUTTON, 4)).unwrap();
    expect(&mut executor, "LB again", 1.0, 0.0, 5);
    let gone = Instant::now();
    drop(js);
    expect(&mut executor, "controller gone", 0.0, 0.0, 5);
    let stopped_after = cmds.lock().unwrap().last().unwrap().0.duration_since(gone);
    // joy_timeout (0.5 s) plus one 50 ms period of each node.
    assert!(stopped_after < Duration::from_millis(900), "zero command {stopped_after:?} after the controller went away");
    let sent = count();
    spin_for(&mut executor, Duration::from_millis(600));
    assert_eq!(count(), sent, "teleop kept publishing after the controller went away");

    let _ = std::fs::remove_dir_all(&dir);
}
