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

/// Send the hardware library's `log` output to stderr (default level: info).
pub fn init_logging() {
    let _ = env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info"))
        .format_target(false)
        .try_init();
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
