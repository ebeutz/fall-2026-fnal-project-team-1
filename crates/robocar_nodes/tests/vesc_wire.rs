//! Runs `robocar-vesc` against a VESC emulated on a pseudo-terminal and checks what the
//! node writes to the wire for `cmd_vel`, for a command timeout and for SIGTERM.
//!
//! What the bytes mean to the firmware (`bldc`, `comm/commands.c` and `motor/mcpwm_foc.c`):
//! `COMM_SET_RPM 0` brakes, `COMM_SET_CURRENT 0` releases the motor and the car coasts.
//! Needs a working ROS 2 middleware, as every test of this crate needs ROS to link.

use rclrs::*;
use robocar_hw::vesc::{self, comm};
use ros_env::geometry_msgs::msg::Twist;
use std::ffi::CStr;
use std::fs::File;
use std::io::{Read, Write};
use std::os::fd::{AsRawFd, FromRawFd};
use std::os::unix::fs::OpenOptionsExt;
use std::process::{Child, Command};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// Motor and servo commands the emulated VESC received, with their arrival time.
type Log = Arc<Mutex<Vec<(Instant, Vec<u8>)>>>;

fn open_pty() -> (File, String) {
    // SAFETY: plain libc calls on a descriptor this function owns; `name` is NUL-terminated
    // by ptsname_r.
    unsafe {
        // Close-on-exec: a master inherited by the node would keep the terminal alive
        // after the emulator "unplugs" it.
        let fd = libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY | libc::O_CLOEXEC);
        assert!(fd >= 0, "posix_openpt");
        assert_eq!(libc::grantpt(fd), 0);
        assert_eq!(libc::unlockpt(fd), 0);
        let mut name = [0 as libc::c_char; 128];
        assert_eq!(libc::ptsname_r(fd, name.as_mut_ptr(), name.len()), 0);
        (File::from_raw_fd(fd), CStr::from_ptr(name.as_ptr()).to_str().unwrap().to_owned())
    }
}

/// A `COMM_GET_VALUES` reply as firmware 6.05 sends it: 5000 ERPM, 16.0 V, no fault.
fn values_reply() -> Vec<u8> {
    let mut p = vec![comm::GET_VALUES];
    p.extend_from_slice(&[0; 4]); // temp_fet, temp_motor
    p.extend_from_slice(&[0; 16]); // current motor, input, id, iq
    p.extend_from_slice(&100i16.to_be_bytes()); // duty 0.1
    p.extend_from_slice(&5000i32.to_be_bytes());
    p.extend_from_slice(&160i16.to_be_bytes());
    p.extend_from_slice(&[0; 16]); // Ah, Ah charged, Wh, Wh charged
    p.extend_from_slice(&[0; 8]); // tachometer, tachometer_abs
    p.push(0); // fault
    p.extend_from_slice(&[0; 20]); // pid_pos, controller id, mos temperatures, vd, vq, status
    p
}

/// Answer telemetry requests on `master` and log every other command, until `unplug` is
/// set: then the master side is closed, which is what the node sees when the USB cable
/// comes out.
fn emulate_vesc(mut master: File, log: Log, unplug: Arc<AtomicBool>, requests: Arc<AtomicUsize>) {
    // SAFETY: sets a flag on a descriptor this function owns.
    unsafe { libc::fcntl(master.as_raw_fd(), libc::F_SETFL, libc::O_NONBLOCK) };
    std::thread::spawn(move || {
        let mut dec = vesc::Decoder::default();
        let mut buf = [0u8; 256];
        while !unplug.load(Ordering::Relaxed) {
            // No data yet (or nobody has the other side open): try again.
            let Ok(n) = master.read(&mut buf) else {
                std::thread::sleep(Duration::from_millis(2));
                continue;
            };
            for p in dec.push(&buf[..n]) {
                let reply = match p.first() {
                    Some(&comm::GET_VALUES) => values_reply(),
                    Some(&comm::FW_VERSION) => vec![comm::FW_VERSION, 6, 5, b'6', b'0', 0],
                    _ => {
                        log.lock().unwrap().push((Instant::now(), p));
                        continue;
                    }
                };
                let _ = master.write_all(&vesc::encode(&reply));
                requests.fetch_add(1, Ordering::Relaxed);
            }
        }
    });
}

fn rpm(p: &[u8]) -> Option<i32> {
    (p.len() == 5 && p[0] == comm::SET_RPM).then(|| i32::from_be_bytes([p[1], p[2], p[3], p[4]]))
}

fn servo(p: &[u8]) -> Option<i16> {
    (p.len() == 3 && p[0] == comm::SET_SERVO_POS).then(|| i16::from_be_bytes([p[1], p[2]]))
}

/// The newest motor command (anything that is not a servo position).
fn last_motor(log: &Log) -> Option<(Instant, Vec<u8>)> {
    log.lock().unwrap().iter().rev().find(|(_, p)| servo(p).is_none()).cloned()
}

fn twist(speed: f64, steering: f64) -> Twist {
    let mut t = Twist::default();
    t.linear.x = speed;
    t.angular.z = steering;
    t
}

/// Publish `t` at 20 Hz (as robocar-safety does) until the newest motor command on the wire
/// is `COMM_SET_RPM want`.
fn drive_until(cmd: &Publisher<Twist>, t: &Twist, log: &Log, want: i32, timeout_s: u64) {
    let deadline = Instant::now() + Duration::from_secs(timeout_s);
    loop {
        cmd.publish(t).unwrap();
        std::thread::sleep(Duration::from_millis(50));
        let last = last_motor(log);
        if last.as_ref().and_then(|(_, p)| rpm(p)) == Some(want) {
            return;
        }
        assert!(
            Instant::now() < deadline,
            "cmd_vel {{speed {}, steering {}}}: wanted COMM_SET_RPM {want} on the wire, the newest motor command is {:02x?}",
            t.linear.x,
            t.angular.z,
            last.map(|(_, p)| p)
        );
    }
}

struct KillOnDrop(Child);

impl Drop for KillOnDrop {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

#[test]
fn commands_from_before_a_reconnect_are_not_replayed() {
    let id = std::process::id();
    let dir = std::env::temp_dir().join(format!("vesc_wire_test_{id}"));
    std::fs::create_dir_all(&dir).unwrap();
    // The node is given a path that points at whichever pseudo-terminal is "plugged in".
    let port = dir.join("vesc");
    let _ = std::fs::remove_file(&port);

    let (master, slave) = open_pty();
    let slave_open = File::options().read(true).write(true).custom_flags(libc::O_NOCTTY).open(&slave).unwrap();
    std::os::unix::fs::symlink(&slave, &port).unwrap();
    let (before, unplug) = (Log::default(), Arc::new(AtomicBool::new(false)));
    emulate_vesc(master, before.clone(), unplug.clone(), Arc::default());

    let topic = format!("/vesc_wire_test_{id}/reconnect/cmd_vel");
    let _node = KillOnDrop(
        Command::new(env!("CARGO_BIN_EXE_robocar-vesc"))
            .args(["--ros-args", "-r", &format!("__node:=vesc_wire_test_{id}_reconnect"), "-r", &format!("cmd_vel:={topic}")])
            .args(["-p", &format!("port:={}", port.display()), "-p", "cmd_timeout:=0.5"])
            .spawn()
            .unwrap(),
    );
    let context = Context::default_from_env().unwrap();
    let executor = context.create_basic_executor();
    let me = executor.create_node(&*format!("vesc_wire_test_pub_{id}_reconnect")).unwrap();
    let cmd = me.create_publisher::<Twist>(&*topic).unwrap();
    drive_until(&cmd, &twist(1.0, 0.0), &before, 4614, 60);

    // The cable comes out while the car is driven. Its commands go on for half a second
    // more, and then their sender goes away too.
    unplug.store(true, Ordering::Relaxed);
    drop(slave_open);
    std::fs::remove_file(&port).unwrap();
    for _ in 0..10 {
        cmd.publish(twist(1.0, 0.0)).unwrap();
        std::thread::sleep(Duration::from_millis(50));
    }
    std::thread::sleep(Duration::from_secs(2));

    // The VESC is back. Nobody commands the car now: what the node heard two seconds ago
    // is not a command any more.
    let (master, slave) = open_pty();
    let _slave_open = File::options().read(true).write(true).custom_flags(libc::O_NOCTTY).open(&slave).unwrap();
    let (after, requests) = (Log::default(), Arc::new(AtomicUsize::new(0)));
    emulate_vesc(master, after.clone(), Arc::default(), requests.clone());
    std::os::unix::fs::symlink(&slave, &port).unwrap();

    // Wait until the node has been polling the new connection for a while.
    let plugged = Instant::now();
    while requests.load(Ordering::Relaxed) < 10 {
        assert!(plugged.elapsed() < Duration::from_secs(30), "the node did not reconnect");
        std::thread::sleep(Duration::from_millis(10));
    }
    let replayed: Vec<_> = after.lock().unwrap().iter().filter_map(|(_, p)| rpm(p)).filter(|&r| r != 0).collect();
    assert!(replayed.is_empty(), "stale speed commands were sent after the reconnect: {replayed:?}");
    // And it takes new commands.
    drive_until(&cmd, &twist(0.5, 0.0), &after, 2307, 10);

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn stops_are_brakes_and_garbage_never_reaches_the_wire() {
    let (master, slave) = open_pty();
    // Keep the slave side open here as well, so that the master does not fail with EIO
    // when the node closes it.
    let _slave = File::options().read(true).write(true).custom_flags(libc::O_NOCTTY).open(&slave).unwrap();
    let log = Log::default();
    emulate_vesc(master, log.clone(), Arc::default(), Arc::default());

    let id = std::process::id();
    let topic = format!("/vesc_wire_test_{id}/cmd_vel");
    let mut node = KillOnDrop(
        Command::new(env!("CARGO_BIN_EXE_robocar-vesc"))
            .args(["--ros-args", "-r", &format!("__node:=vesc_wire_test_{id}"), "-r", &format!("cmd_vel:={topic}")])
            .args(["-p", &format!("port:={slave}"), "-p", "cmd_timeout:=0.5"])
            .spawn()
            .unwrap(),
    );

    let context = Context::default_from_env().unwrap();
    let executor = context.create_basic_executor();
    let me = executor.create_node(&*format!("vesc_wire_test_pub_{id}")).unwrap();
    let cmd = me.create_publisher::<Twist>(&*topic).unwrap();

    // Defaults: 4614 ERPM per m/s; servo = -1.2135 * angle + 0.5304. (The long timeout is
    // for the two processes to discover each other.)
    drive_until(&cmd, &twist(1.0, 0.1), &log, 4614, 60);
    assert!(log.lock().unwrap().iter().any(|(_, p)| servo(p) == Some(409)), "steering 0.1 rad is servo position 0.409");

    // Zero speed is a stop: a zero speed set-point, on which the firmware brakes.
    drive_until(&cmd, &twist(0.0, 0.0), &log, 0, 10);

    // A NaN steering angle must not move the servo (it used to be sent as 0.0, full lock).
    drive_until(&cmd, &twist(1.0, f64::NAN), &log, 4614, 10);
    // A speed that is not finite stops (infinity used to be clamped to max_erpm).
    drive_until(&cmd, &twist(f64::INFINITY, 0.0), &log, 0, 10);
    drive_until(&cmd, &twist(1.0, 0.0), &log, 4614, 10);
    drive_until(&cmd, &twist(f64::NAN, 0.0), &log, 0, 10);

    // No command for cmd_timeout: the node stops the motor by itself, well before the
    // firmware's own timeout (1 s) would release it.
    drive_until(&cmd, &twist(1.0, 0.0), &log, 4614, 10);
    let silent_from = Instant::now();
    let stopped_at = loop {
        std::thread::sleep(Duration::from_millis(10));
        match last_motor(&log) {
            Some((at, p)) if rpm(&p) == Some(0) => break at,
            _ => assert!(silent_from.elapsed() < Duration::from_secs(5), "no stop after the command timeout"),
        }
    };
    let after = stopped_at.duration_since(silent_from);
    assert!(after >= Duration::from_millis(400) && after <= Duration::from_millis(1500), "stopped {after:?} after the last command");

    // SIGTERM while driving: the last thing on the wire is the stop, and the node exits.
    drive_until(&cmd, &twist(1.0, 0.0), &log, 4614, 10);
    // SAFETY: signals the child this test started.
    unsafe { libc::kill(node.0.id() as libc::pid_t, libc::SIGTERM) };
    let killed = Instant::now();
    let status = loop {
        match node.0.try_wait().unwrap() {
            Some(status) => break status,
            None => assert!(killed.elapsed() < Duration::from_secs(5), "the node ignored SIGTERM"),
        }
        std::thread::sleep(Duration::from_millis(10));
    };
    assert_eq!(status.code(), Some(0));
    std::thread::sleep(Duration::from_millis(200));
    assert_eq!(last_motor(&log).and_then(|(_, p)| rpm(&p)), Some(0), "the motor was not stopped at exit");

    // From cmd_vel the motor only ever gets speed set-points, and the servo stays within
    // servo_min..servo_max (0.15..0.85).
    for (_, p) in log.lock().unwrap().iter() {
        match servo(p) {
            Some(s) => assert!((150..=850).contains(&s), "servo position {s} is outside the limits"),
            None => assert!(rpm(p).is_some(), "unexpected command on the wire: {p:02x?}"),
        }
    }
}
