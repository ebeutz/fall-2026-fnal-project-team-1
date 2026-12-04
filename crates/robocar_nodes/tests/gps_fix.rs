//! Runs `robocar-gps` against a GNSS receiver emulated on a pseudo-terminal: NMEA 4.10
//! sentences with RTCM3 frames between them, as the receiver's port 0 sends (HARDWARE.md).
//! Checks `fix` and `vel` as the navigator receives them.
//! Needs a working ROS 2 middleware, as every test of this crate needs ROS to link.

use rclrs::*;
use ros_env::geometry_msgs::msg::TwistStamped;
use ros_env::sensor_msgs::msg::{NavSatFix, NavSatStatus};
use std::ffi::CStr;
use std::fs::File;
use std::io::Write;
use std::os::fd::{AsRawFd, FromRawFd};
use std::os::unix::fs::OpenOptionsExt;
use std::process::{Child, Command};
use std::sync::atomic::{AtomicU8, Ordering};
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

/// `$body*hh\r\n`, the checksum being the XOR of the body.
fn sentence(body: &str) -> Vec<u8> {
    format!("${body}*{:02X}\r\n", body.bytes().fold(0, |a, b| a ^ b)).into_bytes()
}

/// One epoch of output with GGA quality `quality`: 10 knots due east at UCSD.
fn epoch(quality: u8) -> Vec<u8> {
    let mut out = Vec::new();
    // An RTCM3 frame (0xD3, 10-bit length, payload, CRC-24Q) whose payload happens to hold
    // '$', '*' and line ends.
    out.extend_from_slice(&[0xD3, 0x00, 0x08, b'$', b'G', b'*', 0x0D, 0x0A, 0xFF, 0x00, b'$', 0x12, 0x34, 0x56]);
    out.extend(sentence(&format!("GNGGA,203015.00,3252.70212,N,11714.10598,W,{quality},12,0.84,112.3,M,-34.5,M,,")));
    out.extend_from_slice(&[0xD3, 0x00, 0x02, 0x0A, b'$', 0x01, 0x02, 0x03]);
    out.extend(sentence("GNRMC,203015.00,A,3252.70212,N,11714.10598,W,10.000,90.00,031226,,,A,V"));
    out.extend(sentence("GNGSA,A,3,01,02,03,04,05,06,07,08,09,10,11,12,1.5,0.84,1.2,1"));
    out.extend(sentence("GPGSV,1,1,04,01,40,083,46,02,17,308,41,03,07,344,39,04,22,228,45,1"));
    out
}

struct KillOnDrop(Child);

impl Drop for KillOnDrop {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

#[test]
fn fix_and_velocity_as_the_navigator_gets_them() {
    let (mut master, slave) = open_pty();
    let slave_open = File::options().read(true).write(true).custom_flags(libc::O_NOCTTY).open(&slave).unwrap();
    // The receiver is already sending when the driver opens the port: no echo back at it.
    // SAFETY: termios calls on a descriptor that is open.
    unsafe {
        let mut t: libc::termios = std::mem::zeroed();
        assert_eq!(libc::tcgetattr(slave_open.as_raw_fd(), &mut t), 0);
        libc::cfmakeraw(&mut t);
        assert_eq!(libc::tcsetattr(slave_open.as_raw_fd(), libc::TCSANOW, &t), 0);
    }
    let quality = Arc::new(AtomicU8::new(1));
    {
        let quality = quality.clone();
        std::thread::spawn(move || loop {
            // Written in pieces, as a UART delivers it.
            for piece in epoch(quality.load(Ordering::Relaxed)).chunks(7) {
                if master.write_all(piece).is_err() {
                    return;
                }
            }
            std::thread::sleep(Duration::from_millis(50));
        });
    }

    let id = std::process::id();
    let ns = format!("/gps_fix_test_{id}");
    let _node = KillOnDrop(
        Command::new(env!("CARGO_BIN_EXE_robocar-gps"))
            .args(["--ros-args", "-r", &format!("__node:=gps_fix_test_{id}")])
            .args(["-r", &format!("fix:={ns}/fix"), "-r", &format!("vel:={ns}/vel"), "-r", &format!("time_reference:={ns}/time_reference")])
            .args(["-p", &format!("port:={slave}")])
            .spawn()
            .unwrap(),
    );

    let context = Context::default_from_env().unwrap();
    let mut executor = context.create_basic_executor();
    let me = executor.create_node(&*format!("gps_fix_test_sub_{id}")).unwrap();
    let fixes: Arc<Mutex<Vec<NavSatFix>>> = Arc::default();
    let vels: Arc<Mutex<Vec<TwistStamped>>> = Arc::default();
    let _fix_sub = {
        let fixes = fixes.clone();
        me.create_subscription(&*format!("{ns}/fix"), move |m: NavSatFix| fixes.lock().unwrap().push(m)).unwrap()
    };
    let _vel_sub = {
        let vels = vels.clone();
        me.create_subscription(&*format!("{ns}/vel"), move |m: TwistStamped| vels.lock().unwrap().push(m)).unwrap()
    };
    let mut spin_until = |what: &str, done: &dyn Fn() -> bool| {
        let started = Instant::now();
        while !done() {
            assert!(started.elapsed() < Duration::from_secs(60), "timed out waiting for {what}");
            executor.spin(SpinOptions::default().timeout(Duration::from_millis(50)));
        }
    };

    spin_until("a fix and a velocity", &|| fixes.lock().unwrap().len() >= 3 && vels.lock().unwrap().len() >= 3);
    {
        let fixes = fixes.lock().unwrap();
        let f = fixes.last().unwrap();
        assert_eq!(f.header.frame_id, "gps");
        assert_eq!(f.status.status, NavSatStatus::STATUS_FIX);
        // 3252.70212 N = 32 deg 52.70212 min; 11714.10598 W = -(117 deg 14.10598 min).
        assert!((f.latitude - (32.0 + 52.70212 / 60.0)).abs() < 1e-9, "latitude {}", f.latitude);
        assert!((f.longitude + (117.0 + 14.10598 / 60.0)).abs() < 1e-9, "longitude {}", f.longitude);
        // NavSatFix wants the height above the ellipsoid: MSL altitude + geoid separation.
        assert!((f.altitude - (112.3 - 34.5)).abs() < 1e-9, "altitude {}", f.altitude);
        assert_eq!(f.position_covariance_type, NavSatFix::COVARIANCE_TYPE_APPROXIMATED);
        assert!((f.position_covariance[0] - (0.84f64 * 2.5).powi(2)).abs() < 1e-9);

        // 10 knots on course 090: all of it east (ENU x), none north (ENU y).
        let vels = vels.lock().unwrap();
        let v = &vels.last().unwrap().twist.linear;
        assert!((v.x - 10.0 * 1852.0 / 3600.0).abs() < 1e-6, "east {}", v.x);
        assert!(v.y.abs() < 1e-6, "north {}", v.y);
    }

    // The receiver loses the satellites and goes on dead reckoning (GGA quality 6): the
    // position still looks plausible, but it is not a fix to navigate on.
    quality.store(6, Ordering::Relaxed);
    spin_until("the fix to be withdrawn", &|| fixes.lock().unwrap().last().unwrap().status.status == NavSatStatus::STATUS_NO_FIX);
    let seen = fixes.lock().unwrap().len();
    spin_until("more messages", &|| fixes.lock().unwrap().len() >= seen + 5);
    assert!(fixes.lock().unwrap()[seen..].iter().all(|f| f.status.status == NavSatStatus::STATUS_NO_FIX));
}
