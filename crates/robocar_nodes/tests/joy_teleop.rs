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
use std::path::PathBuf;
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

/// The two nodes, the emulated controller and a subscriber of `cmd_vel`.
struct Rig {
    /// The controller; `None` once it has gone away.
    js: Option<File>,
    cmds: Arc<Mutex<Vec<(Instant, Twist)>>>,
    executor: Executor,
    _sub: Subscription<Twist>,
    _nodes: [KillOnDrop; 2],
    dir: PathBuf,
}

impl Rig {
    fn start(tag: &str, joy_params: &[&str]) -> Rig {
        let id = format!("joy_teleop_test_{}_{tag}", std::process::id());
        let dir = std::env::temp_dir().join(&id);
        std::fs::create_dir_all(&dir).unwrap();
        let device = dir.join("js0");
        let _ = std::fs::remove_file(&device);
        let c_path = CString::new(device.to_str().unwrap()).unwrap();
        // SAFETY: `c_path` is a valid C string.
        assert_eq!(unsafe { libc::mkfifo(c_path.as_ptr(), 0o600) }, 0);
        // Read-write, so that opening does not wait for the node; this is the only writer.
        let mut js = File::options().read(true).write(true).open(&device).unwrap();

        let joy = Command::new(env!("CARGO_BIN_EXE_robocar-joy"))
            .args(["--ros-args", "-r", &format!("__node:={id}_joy"), "-r", &format!("joy:=/{id}/joy")])
            .args(["-p", &format!("device:={}", device.display())])
            .args(joy_params)
            .spawn()
            .unwrap();
        let teleop = Command::new(env!("CARGO_BIN_EXE_robocar-teleop"))
            .args(["--ros-args", "-r", &format!("__node:={id}_teleop")])
            .args(["-r", &format!("joy:=/{id}/joy"), "-r", &format!("cmd_vel:=/{id}/cmd_vel")])
            .spawn()
            .unwrap();

        let executor = Context::default_from_env().unwrap().create_basic_executor();
        let me = executor.create_node(&*format!("{id}_sub")).unwrap();
        let cmds: Arc<Mutex<Vec<(Instant, Twist)>>> = Arc::default();
        let sub = {
            let cmds = cmds.clone();
            me.create_subscription(&*format!("/{id}/cmd_vel"), move |t: Twist| cmds.lock().unwrap().push((Instant::now(), t))).unwrap()
        };

        // What the kernel sends on open: the state of every axis and button, flagged
        // INIT. The triggers (axes 2 and 5) rest at their minimum.
        for n in 0..8 {
            js.write_all(&event(if n == 2 || n == 5 { -32767 } else { 0 }, AXIS | INIT, n)).unwrap();
        }
        for n in 0..11 {
            js.write_all(&event(0, BUTTON | INIT, n)).unwrap();
        }
        Rig { js: Some(js), cmds, executor, _sub: sub, _nodes: [KillOnDrop(joy), KillOnDrop(teleop)], dir }
    }

    fn send(&mut self, value: i16, kind: u8, number: u8) {
        self.js.as_mut().unwrap().write_all(&event(value, kind, number)).unwrap();
    }

    fn count(&self) -> usize {
        self.cmds.lock().unwrap().len()
    }

    /// The newest command: (speed, steering angle).
    fn last(&self) -> Option<(f64, f64)> {
        self.cmds.lock().unwrap().last().map(|(_, t)| (t.linear.x, t.angular.z))
    }

    fn spin_for(&mut self, d: Duration) {
        self.executor.spin(SpinOptions::default().timeout(d));
    }

    /// Spin until the newest command is (speed, steering); returns when it arrived.
    fn expect(&mut self, what: &str, speed: f64, steering: f64, timeout_s: u64) -> Instant {
        let near = |a: f64, b: f64| (a - b).abs() < 1e-4;
        let started = Instant::now();
        while !self.last().is_some_and(|(v, s)| near(v, speed) && near(s, steering)) {
            assert!(
                started.elapsed() < Duration::from_secs(timeout_s),
                "{what}: wanted ({speed}, {steering}), the newest command is {:?}",
                self.last()
            );
            self.spin_for(Duration::from_millis(20));
        }
        self.cmds.lock().unwrap().last().unwrap().0
    }

    /// Nothing more may be published for `d`.
    fn expect_silence(&mut self, what: &str, d: Duration) {
        let sent = self.count();
        self.spin_for(d);
        assert_eq!(self.count(), sent, "teleop kept publishing {what}");
    }
}

impl Drop for Rig {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

#[test]
fn stick_to_cmd_vel_with_dead_man_and_disconnect() {
    let mut rig = Rig::start("drive", &[]);

    // Stick fully forward (the kernel reports up as negative) with LB held: forward at
    // max_speed (1 m/s). (The long timeout is for discovery.)
    rig.send(-32767, AXIS, 1);
    rig.send(1, BUTTON, 4);
    rig.expect("LB + stick forward", 1.0, 0.0, 60);

    // Right stick left (the kernel reports left as negative): a positive steering angle,
    // which is a left turn in ROS (max_steering 0.4 rad).
    rig.send(-32767, AXIS, 3);
    rig.expect("steer left", 1.0, 0.4, 5);
    rig.send(32767, AXIS, 3);
    rig.expect("steer right", 1.0, -0.4, 5);
    rig.send(0, AXIS, 3);
    // RB: turbo_speed (2.5 m/s).
    rig.send(1, BUTTON, 5);
    rig.expect("turbo", 2.5, 0.0, 5);
    rig.send(0, BUTTON, 5);
    // Stick back: reverse.
    rig.send(32767, AXIS, 1);
    rig.expect("reverse", -1.0, 0.0, 5);
    // A stick inside the dead zone (5 %) is zero, not a creep.
    rig.send(-1000, AXIS, 1);
    rig.expect("dead zone", 0.0, 0.0, 5);
    rig.send(-32767, AXIS, 1);
    rig.expect("forward again", 1.0, 0.0, 5);

    // Releasing LB with the stick still forward: one zero command, then silence (so that
    // the navigator can drive). Without the dead-man button the stick commands nothing.
    rig.send(0, BUTTON, 4);
    rig.expect("LB released", 0.0, 0.0, 5);
    rig.expect_silence("after LB was released", Duration::from_millis(600));

    // The controller disappears while driving (the js device is removed: reads fail).
    rig.send(1, BUTTON, 4);
    rig.expect("LB again", 1.0, 0.0, 5);
    let gone = Instant::now();
    rig.js = None;
    let stopped_after = rig.expect("controller gone", 0.0, 0.0, 5).duration_since(gone);
    // joy_timeout (0.5 s) plus one 50 ms period of each node.
    assert!(stopped_after < Duration::from_millis(900), "zero command {stopped_after:?} after the controller went away");
    rig.expect_silence("after the controller went away", Duration::from_millis(600));
}

#[test]
fn idle_timeout_stops_a_controller_that_went_silent() {
    // The radio link is lost with LB held and the stick forward, but the js device stays
    // (until the Bluetooth stack removes it, if it does): no event, no error.
    let mut rig = Rig::start("idle", &["-p", "idle_timeout:=1.0"]);
    rig.send(-32767, AXIS, 1);
    rig.send(1, BUTTON, 4);
    rig.expect("LB + stick forward", 1.0, 0.0, 60);
    // Events keep it alive, also ones that change nothing.
    for _ in 0..15 {
        rig.send(-32767, AXIS, 1);
        rig.spin_for(Duration::from_millis(100));
    }
    assert_eq!(rig.last(), Some((1.0, 0.0)), "stopped although the controller was sending events");

    let silent_from = Instant::now();
    let stopped_after = rig.expect("no events", 0.0, 0.0, 5).duration_since(silent_from);
    // idle_timeout (1 s) + joy_timeout (0.5 s) + one 50 ms period of each node.
    assert!(
        stopped_after > Duration::from_millis(1300) && stopped_after < Duration::from_millis(2000),
        "zero command {stopped_after:?} after the last event"
    );
    rig.expect_silence("while the controller was silent", Duration::from_millis(600));

    // The next event brings it back (LB is still held as far as the kernel knows).
    rig.send(-32767, AXIS, 1);
    rig.expect("events again", 1.0, 0.0, 5);
}
