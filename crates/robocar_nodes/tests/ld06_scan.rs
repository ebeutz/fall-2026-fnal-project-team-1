//! Runs `robocar-ld06` against an LD06 emulated on a pseudo-terminal and checks the
//! `sensor_msgs/LaserScan` it publishes: which way round the scan is, where its zero is,
//! and how "no return" is encoded.
//!
//! The lidar measures angles clockwise seen from above (LD06 development manual; the
//! vendor's ROS driver turns them round with `laser_scan_dir`). ROS angles are
//! counter-clockwise: an object on the lidar's right must appear at -90 degrees. A mirrored
//! scan would make the car steer into what it should avoid.
//! Needs a working ROS 2 middleware, as every test of this crate needs ROS to link.

use rclrs::*;
use robocar_hw::ld06;
use ros_env::sensor_msgs::msg::LaserScan;
use std::ffi::CStr;
use std::fs::File;
use std::io::Write;
use std::os::fd::{AsRawFd, FromRawFd};
use std::os::unix::fs::OpenOptionsExt;
use std::process::{Child, Command};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

fn open_pty() -> (File, String) {
    // SAFETY: plain libc calls on a descriptor this function owns; `name` is NUL-terminated
    // by ptsname_r.
    unsafe {
        let fd = libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY | libc::O_CLOEXEC);
        assert!(fd >= 0, "posix_openpt");
        assert_eq!(libc::grantpt(fd), 0);
        assert_eq!(libc::unlockpt(fd), 0);
        let mut name = [0 as libc::c_char; 128];
        assert_eq!(libc::ptsname_r(fd, name.as_mut_ptr(), name.len()), 0);
        (File::from_raw_fd(fd), CStr::from_ptr(name.as_ptr()).to_str().unwrap().to_owned())
    }
}

/// What the emulated lidar sees at `deg` (clockwise from its zero mark), in mm.
fn world_mm(deg: f32) -> u16 {
    match deg {
        d if !(5.0..=355.0).contains(&d) => 500, // straight ahead
        d if (85.0..=95.0).contains(&d) => 1000, // on its right
        d if (175.0..=185.0).contains(&d) => 0,  // behind: nothing comes back
        d if (265.0..=275.0).contains(&d) => 2000, // on its left
        _ => 3000,
    }
}

/// One measurement packet as the LD06 sends it: 12 points 0.8 degrees apart, turning at
/// 10 Hz (3600 deg/s).
fn packet(start_cdeg: u32, timestamp_ms: u16) -> Vec<u8> {
    let mut b = vec![0x54, 0x2C];
    b.extend_from_slice(&3600u16.to_le_bytes());
    b.extend_from_slice(&((start_cdeg % 36000) as u16).to_le_bytes());
    for i in 0..12 {
        let cdeg = (start_cdeg + 80 * i) % 36000;
        b.extend_from_slice(&world_mm(cdeg as f32 / 100.0).to_le_bytes());
        b.push(200);
    }
    b.extend_from_slice(&(((start_cdeg + 880) % 36000) as u16).to_le_bytes());
    b.extend_from_slice(&timestamp_ms.to_le_bytes());
    b.push(ld06::crc8(&b));
    assert_eq!(b.len(), ld06::PACKET_LEN);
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
fn scan_is_counterclockwise_with_zero_ahead_and_no_return_is_infinite() {
    let (mut master, slave) = open_pty();
    let slave_open = File::options().read(true).write(true).custom_flags(libc::O_NOCTTY).open(&slave).unwrap();
    // A real lidar is already sending when the driver opens the port. A terminal nobody
    // has configured echoes that back (HARDWARE.md); the emulator must not block on it.
    // SAFETY: termios calls on a descriptor that is open.
    unsafe {
        let mut t: libc::termios = std::mem::zeroed();
        assert_eq!(libc::tcgetattr(slave_open.as_raw_fd(), &mut t), 0);
        libc::cfmakeraw(&mut t);
        assert_eq!(libc::tcsetattr(slave_open.as_raw_fd(), libc::TCSANOW, &t), 0);
    }
    std::thread::spawn(move || {
        let started = Instant::now();
        for k in 0u32.. {
            // 12 points at 4500 points a second: one packet every 2.67 ms.
            let due = started + Duration::from_micros(2667 * k as u64);
            std::thread::sleep(due.saturating_duration_since(Instant::now()));
            if master.write_all(&packet(k * 960, (k * 8 / 3 % 30000) as u16)).is_err() {
                return;
            }
        }
    });

    let id = std::process::id();
    let topic = format!("/ld06_scan_test_{id}/scan");
    let _node = KillOnDrop(
        Command::new(env!("CARGO_BIN_EXE_robocar-ld06"))
            .args(["--ros-args", "-r", &format!("__node:=ld06_scan_test_{id}"), "-r", &format!("scan:={topic}")])
            .args(["-p", &format!("port:={slave}")])
            .spawn()
            .unwrap(),
    );

    let context = Context::default_from_env().unwrap();
    let mut executor = context.create_basic_executor();
    let me = executor.create_node(&*format!("ld06_scan_test_sub_{id}")).unwrap();
    let scans: Arc<Mutex<Vec<LaserScan>>> = Arc::default();
    let _sub = {
        let scans = scans.clone();
        me.create_subscription(&*topic, move |s: LaserScan| scans.lock().unwrap().push(s)).unwrap()
    };
    let started = Instant::now();
    while scans.lock().unwrap().len() < 5 {
        assert!(started.elapsed() < Duration::from_secs(60), "no scans from the node");
        executor.spin(SpinOptions::default().timeout(Duration::from_millis(100)));
    }

    let scans = scans.lock().unwrap();
    let s = &scans[3];
    assert_eq!(s.header.frame_id, "laser");
    assert_eq!(s.ranges.len(), 450);
    assert_eq!(s.intensities.len(), 450);
    let pi = std::f32::consts::PI;
    assert!((s.angle_min + pi).abs() < 1e-6, "angle_min {}", s.angle_min);
    assert!((s.angle_increment - 2.0 * pi / 450.0).abs() < 1e-7, "angle_increment {}", s.angle_increment);
    assert!((s.angle_max - (s.angle_min + 449.0 * s.angle_increment)).abs() < 1e-5, "angle_max {}", s.angle_max);
    assert!((s.scan_time - 0.1).abs() < 1e-6, "scan_time {}", s.scan_time);
    assert!((s.range_min, s.range_max) == (0.02, 12.0));

    // Range at a ROS angle (degrees, counter-clockwise, 0 ahead).
    let at = |deg: f32| {
        let i = ((deg.to_radians() - s.angle_min) / s.angle_increment).round() as usize % s.ranges.len();
        s.ranges[i]
    };
    for d in [-3.0, 0.0, 3.0] {
        assert_eq!(at(d), 0.5, "ahead, at {d} deg");
    }
    for d in [-93.0, -90.0, -87.0] {
        assert_eq!(at(d), 1.0, "the object on the right, at {d} deg");
    }
    for d in [87.0, 90.0, 93.0] {
        assert_eq!(at(d), 2.0, "the object on the left, at {d} deg");
    }
    for d in [45.0, -45.0, 135.0, -135.0] {
        assert_eq!(at(d), 3.0, "at {d} deg");
    }
    // Distance 0 is "no return". It must not become a range of 0 (an obstacle touching
    // the car) or a NaN; +inf is what REP 117 and the consumers here expect.
    for d in [-177.0, 180.0, 177.0] {
        assert!(at(d) == f32::INFINITY, "no return behind, at {d} deg: {}", at(d));
    }
    let finite = s.ranges.iter().filter(|r| r.is_finite()).count();
    assert!(finite >= 430, "{finite} of 450 beams have a range");
    assert!(s.ranges.iter().all(|r| *r == f32::INFINITY || (s.range_min..=s.range_max).contains(r)));

    // One scan per revolution, stamped 0.1 s apart.
    let stamp = |s: &LaserScan| s.header.stamp.sec as f64 + s.header.stamp.nanosec as f64 * 1e-9;
    let dt = stamp(&scans[4]) - stamp(&scans[3]);
    assert!((0.05..0.2).contains(&dt), "scans {dt} s apart");
}
