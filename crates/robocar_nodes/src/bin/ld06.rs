//! `robocar-ld06`: LD06 lidar driver.
//!
//! Publishes `scan` (sensor_msgs/LaserScan), one message per revolution (~10 Hz), angles
//! counter-clockwise in [-pi, pi) with 0 straight ahead of the lidar's 0 mark (plus
//! `angle_offset_deg`). The port is opened in raw mode, so echo can never be on.

use anyhow::Result;
use rclrs::*;
use robocar_hw::{ld06, serial};
use robocar_nodes::{header, init_logging, params, wait_for_port};
use ros_env::sensor_msgs::msg::LaserScan;
use std::io::Read;
use std::time::{Duration, Instant};

fn main() -> Result<()> {
    init_logging();
    robocar_nodes::exit_on_panic();
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("lidar")?;

    let port = params::string(&node, "port", "auto", "serial port, or 'auto' to find the LD06's CP2102")?;
    let frame_id = params::string(&node, "frame_id", "laser", "frame of the scan")?;
    let beams = params::declare(&node, "beams", 450i64, "beams per revolution")?;
    let ccw = params::declare(&node, "counterclockwise", true, "report angles counter-clockwise (ROS convention)")?;
    let offset = params::declare(&node, "angle_offset_deg", 0.0, "mounting yaw added to every angle (deg)")?;
    let range_min = params::declare(&node, "range_min", 0.02, "shortest valid range (m)")?;
    let range_max = params::declare(&node, "range_max", 12.0, "longest valid range (m)")?;
    let min_intensity = params::declare(&node, "min_intensity", 0i64, "drop points with lower intensity (0-255)")?;

    let publisher = node.create_publisher::<LaserScan>("scan".keep_last(5))?;
    robocar_nodes::exit_on_signal(|| {});

    let port_param = port.get().to_string();
    std::thread::spawn(move || loop {
        let path = wait_for_port(&port_param, "lidar");
        let mut port = match serial::open(&path, ld06::BAUD, Duration::from_millis(200)) {
            Ok(p) => p,
            Err(e) => {
                log::warn!("cannot open lidar port: {e}; retrying");
                std::thread::sleep(Duration::from_secs(1));
                continue;
            }
        };
        log::info!("LD06 on {}", path.display());
        let mut framer = ld06::Framer::default();
        let mut asm = ld06::ScanAssembler::default();
        let mut buf = [0u8; 2048];
        let mut last_data = Instant::now();
        let mut published = 0u64;
        // (revolutions dropped, CRC errors, implausible packets) at the last report.
        let mut reported = (0u64, 0u64, 0u64);
        let mut last_report = Instant::now();
        loop {
            match port.read(&mut buf) {
                Ok(0) => break,
                Ok(n) => {
                    for packet in framer.push(&buf[..n]) {
                        last_data = Instant::now();
                        let Some(rev) = asm.push(&packet) else { continue };
                        let scan_time = rev.duration_s();
                        let layout = ld06::ScanLayout {
                            beams: beams.get().clamp(36, 7200) as usize,
                            counterclockwise: ccw.get(),
                            angle_offset_deg: offset.get() as f32,
                            range_min_m: range_min.get() as f32,
                            range_max_m: range_max.get() as f32,
                            min_intensity: min_intensity.get().clamp(0, 255) as u8,
                        };
                        let (ranges, intensities) = layout.bin(&rev.points);
                        let msg = LaserScan {
                            header: header(&frame_id.get()),
                            angle_min: layout.angle_min(),
                            angle_max: layout.angle_max(),
                            angle_increment: layout.angle_increment(),
                            time_increment: scan_time / layout.beams as f32,
                            scan_time,
                            range_min: layout.range_min_m,
                            range_max: layout.range_max_m,
                            ranges,
                            intensities,
                        };
                        if let Err(e) = publisher.publish(&msg) {
                            log::warn!("publish failed: {e:?}");
                        }
                        published += 1;
                        if published == 1 {
                            log::info!("publishing scans ({} points/rev, {:.1} Hz)", rev.points.len(), rev.speed_dps as f32 / 360.0);
                            // Losses before the first scan are the start-up: finding the
                            // packet boundary and the partial first revolution.
                            reported = (asm.incomplete, framer.crc_errors, framer.implausible);
                        }
                    }
                }
                Err(e) if serial::is_timeout(&e) => {}
                Err(e) => {
                    log::warn!("lidar read error: {e}; reconnecting");
                    break;
                }
            }
            // Also when bytes arrive that are not LD06 packets (wrong port or baud rate).
            if last_data.elapsed() > Duration::from_secs(2) {
                log::warn!("no lidar data for 2 s (motor stopped or wrong port?)");
                last_data = Instant::now();
            }
            // A revolution with a hole is not published (the hole would read as free
            // space), so a lossy link shows up as a low scan rate: say why.
            if last_report.elapsed() > Duration::from_secs(10) {
                let now = (asm.incomplete, framer.crc_errors, framer.implausible);
                if now != reported {
                    log::warn!(
                        "lidar data lost in the last 10 s: {} revolutions not published (points missing), \
                         {} packets with CRC errors, {} implausible packets",
                        now.0 - reported.0,
                        now.1 - reported.1,
                        now.2 - reported.2
                    );
                    reported = now;
                }
                last_report = Instant::now();
            }
        }
        std::thread::sleep(Duration::from_secs(1));
    });

    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}
