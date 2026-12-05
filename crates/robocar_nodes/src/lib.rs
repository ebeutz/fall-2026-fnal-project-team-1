//! Helpers shared by the robocar nodes.

pub mod params;

use ros_env::{builtin_interfaces, std_msgs};
use std::path::PathBuf;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

/// Wall-clock time as a ROS stamp. The nodes stamp from I/O threads, and wall time is what
/// the ROS clock reports unless `use_sim_time` is set (never on the car).
pub fn now_stamp() -> builtin_interfaces::msg::Time {
    let d = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default();
    builtin_interfaces::msg::Time {
        sec: d.as_secs() as i32,
        nanosec: d.subsec_nanos(),
    }
}

pub fn header(frame_id: &str) -> std_msgs::msg::Header {
    std_msgs::msg::Header {
        stamp: now_stamp(),
        frame_id: frame_id.to_string(),
    }
}

/// Seconds from a stamp (`now_stamp`, on this machine) to now; negative if it is in the
/// future, None for no stamp at all.
pub fn stamp_age(stamp: &builtin_interfaces::msg::Time) -> Option<f64> {
    if stamp.sec == 0 && stamp.nanosec == 0 {
        return None;
    }
    let now = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default().as_secs_f64();
    Some(now - (stamp.sec as f64 + stamp.nanosec as f64 * 1e-9))
}

/// Send the hardware library's `log` output to stderr (default level: info).
pub fn init_logging() {
    let _ = env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info"))
        .format_target(false)
        .try_init();
}

/// Make a panic on any thread end the process (exit code 101, after the usual message).
/// The drivers do their device I/O on a thread of their own while the executor spins on
/// the main thread. Without this, a panic there kills only that thread: the node stays in
/// the graph and does nothing, or, for the joystick, keeps repeating the last state it
/// read. `robocar-bringup` restarts a node that exits; it cannot see one that is stuck.
pub fn exit_on_panic() {
    let default = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        default(info);
        exit_now(101);
    }));
}

/// Resolve a `port` parameter (`auto` = discover the device for `role`). Keeps retrying
/// once a second while the device is absent, so a node started before its device was
/// plugged in (or while it is being replugged) picks it up when it appears.
pub fn wait_for_port(param: &str, role: &str) -> PathBuf {
    let mut warned = false;
    loop {
        match robocar_hw::discovery::resolve_port_param(param, role) {
            Ok(p) if p.exists() => {
                if warned {
                    log::info!("{role}: device appeared at {}", p.display());
                }
                return p;
            }
            Ok(p) => {
                if !warned {
                    log::warn!("{role}: {} does not exist yet; waiting", p.display());
                    warned = true;
                }
            }
            Err(e) => {
                if !warned {
                    log::warn!("{role}: {e}; waiting for it to appear");
                    warned = true;
                }
            }
        }
        std::thread::sleep(Duration::from_secs(1));
    }
}

/// Exit cleanly on SIGINT/SIGTERM, after running `on_stop`.
pub fn exit_on_signal(on_stop: impl Fn() + Send + 'static) {
    ctrlc::set_handler(move || {
        on_stop();
        exit_now(0);
    })
    .expect("install signal handler");
}

/// End the process at once, from any thread. `std::process::exit` would run the C++ static
/// destructors of rcl and Fast DDS while the executor and other threads still publish
/// through them, which corrupts the heap (seen as `malloc_consolidate(): unaligned fastbin
/// chunk` at shutdown). The kernel closes the devices and sockets; DDS peers notice the
/// node is gone when its lease runs out.
pub fn exit_now(code: i32) -> ! {
    use std::io::Write as _;
    let _ = std::io::stdout().flush();
    let _ = std::io::stderr().flush();
    // SAFETY: _exit only ends the process; it touches no Rust state.
    unsafe { libc::_exit(code) }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    /// Runs itself again as a child process, in which a thread other than the main one
    /// panics while the rest of the process would go on for a minute.
    #[test]
    fn a_panic_on_any_thread_ends_the_process() {
        const CHILD: &str = "ROBOCAR_TEST_PANIC_CHILD";
        if std::env::var_os(CHILD).is_some() {
            exit_on_panic();
            std::thread::spawn(|| panic!("I/O thread panic (expected in this test)"));
            std::thread::sleep(Duration::from_secs(60));
            exit_now(0);
        }
        let started = Instant::now();
        let status = std::process::Command::new(std::env::current_exe().unwrap())
            .args(["--exact", "tests::a_panic_on_any_thread_ends_the_process", "--nocapture"])
            .env(CHILD, "1")
            .stdout(std::process::Stdio::null())
            .stderr(std::process::Stdio::null())
            .status()
            .unwrap();
        assert_eq!(status.code(), Some(101));
        assert!(started.elapsed() < Duration::from_secs(30), "the child outlived its panic");
    }
}
