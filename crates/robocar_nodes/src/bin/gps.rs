//! `robocar-gps`: NMEA GNSS driver.
//!
//! Publishes `fix` (sensor_msgs/NavSatFix, from GGA), `vel` (geometry_msgs/TwistStamped,
//! ENU velocity from RMC) and `time_reference` (sensor_msgs/TimeReference, from RMC).
//! Defaults to CP2105 port 1 (role `gps`), which carries NMEA only.

use anyhow::Result;
use rclrs::*;
use robocar_hw::{nmea, serial};
use robocar_nodes::{header, init_logging, params, wait_for_port};
use ros_env::{
    builtin_interfaces::msg::Time,
    geometry_msgs::msg::TwistStamped,
    sensor_msgs::msg::{NavSatFix, NavSatStatus, TimeReference},
};
use std::io::Read;
use std::time::{Duration, Instant};

fn status_for(g: &nmea::Gga) -> i8 {
    // Dead reckoning (6), manual (7) and simulated (8) positions are not fixes: whoever
    // navigates on `fix` must not take them for where the car is.
    if !g.is_fix() {
        return NavSatStatus::STATUS_NO_FIX;
    }
    match g.quality {
        2 | 9 => NavSatStatus::STATUS_SBAS_FIX,
        4 | 5 => NavSatStatus::STATUS_GBAS_FIX,
        _ => NavSatStatus::STATUS_FIX,
    }
}

fn service_for(talker: &str) -> u16 {
    match talker {
        "GP" => NavSatStatus::SERVICE_GPS,
        "GL" => NavSatStatus::SERVICE_GLONASS,
        "GA" => NavSatStatus::SERVICE_GALILEO,
        "GB" | "BD" => NavSatStatus::SERVICE_COMPASS,
        _ => NavSatStatus::SERVICE_GPS | NavSatStatus::SERVICE_GLONASS | NavSatStatus::SERVICE_GALILEO | NavSatStatus::SERVICE_COMPASS,
    }
}

fn main() -> Result<()> {
    init_logging();
    robocar_nodes::exit_on_panic();
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("gps")?;

    let port = params::string(&node, "port", "auto", "serial port, or 'auto'")?;
    let role = params::string(&node, "role", "gps", "device role used by 'auto': gps (CP2105 port 1) or gps_rtcm (port 0)")?;
    let baud = params::declare(&node, "baud", 460_800i64, "baud rate")?;
    let frame_id = params::string(&node, "frame_id", "gps", "frame of the antenna")?;
    let uere = params::declare(&node, "position_uere", 2.5, "position error at HDOP 1 (m)")?;

    let fix_pub = node.create_publisher::<NavSatFix>("fix")?;
    let vel_pub = node.create_publisher::<TwistStamped>("vel")?;
    let time_pub = node.create_publisher::<TimeReference>("time_reference")?;
    robocar_nodes::exit_on_signal(|| {});

    let (port_param, role) = (port.get().to_string(), role.get().to_string());
    std::thread::spawn(move || loop {
        let path = wait_for_port(&port_param, &role);
        let mut port = match serial::open(&path, baud.get() as u32, Duration::from_millis(500)) {
            Ok(p) => p,
            Err(e) => {
                log::warn!("cannot open GPS port: {e}; retrying");
                std::thread::sleep(Duration::from_secs(1));
                continue;
            }
        };
        log::info!("GNSS on {} at {} baud", path.display(), baud.get());
        let mut framer = nmea::Framer::default();
        let mut buf = [0u8; 1024];
        let mut last_status_log = Instant::now() - Duration::from_secs(60);
        let mut last_quality = None;
        loop {
            match port.read(&mut buf) {
                Ok(0) => break,
                Ok(n) => {
                    for sentence in framer.push(&buf[..n]) {
                        match nmea::parse(&sentence) {
                            Some(nmea::Sentence::Gga(g)) => {
                                let frame = frame_id.get();
                                let mut fix = NavSatFix {
                                    header: header(&frame),
                                    status: NavSatStatus { status: status_for(&g), service: service_for(&g.talker) },
                                    latitude: g.latitude.unwrap_or(f64::NAN),
                                    longitude: g.longitude.unwrap_or(f64::NAN),
                                    altitude: g.altitude_ellipsoid().unwrap_or(f64::NAN),
                                    ..Default::default()
                                };
                                if let Some(hdop) = g.hdop {
                                    let h = (hdop * uere.get()).powi(2);
                                    fix.position_covariance = [h, 0.0, 0.0, 0.0, h, 0.0, 0.0, 0.0, 4.0 * h];
                                    fix.position_covariance_type = NavSatFix::COVARIANCE_TYPE_APPROXIMATED;
                                } else {
                                    fix.position_covariance_type = NavSatFix::COVARIANCE_TYPE_UNKNOWN;
                                }
                                let _ = fix_pub.publish(&fix);
                                if last_quality != Some(g.quality) || last_status_log.elapsed() > Duration::from_secs(30) {
                                    if g.quality == 0 {
                                        log::info!("no fix yet, {} satellites (the antenna needs a view of the sky)", g.satellites);
                                    } else if !g.is_fix() {
                                        log::warn!(
                                            "GGA quality {} is not a position from satellites (6 = dead reckoning): published as no fix",
                                            g.quality
                                        );
                                    } else {
                                        log::info!("fix quality {}, {} satellites, HDOP {:?}", g.quality, g.satellites, g.hdop);
                                    }
                                    last_status_log = Instant::now();
                                    last_quality = Some(g.quality);
                                }
                            }
                            Some(nmea::Sentence::Rmc(r)) if r.valid => {
                                if let (Some(v), Some(course)) = (r.speed_mps(), r.course_deg) {
                                    // Course is clockwise from north; ENU x = east, y = north.
                                    let c = course.to_radians();
                                    let mut vel = TwistStamped { header: header(&frame_id.get()), ..Default::default() };
                                    vel.twist.linear.x = v * c.sin();
                                    vel.twist.linear.y = v * c.cos();
                                    let _ = vel_pub.publish(&vel);
                                }
                                if let Some(t) = r.unix_time() {
                                    let _ = time_pub.publish(&TimeReference {
                                        header: header(&frame_id.get()),
                                        time_ref: Time { sec: t.floor() as i32, nanosec: ((t - t.floor()) * 1e9) as u32 },
                                        source: format!("{}RMC", r.talker),
                                    });
                                }
                            }
                            _ => {}
                        }
                    }
                }
                Err(e) if serial::is_timeout(&e) => {}
                Err(e) => {
                    log::warn!("GPS read error: {e}; reconnecting");
                    break;
                }
            }
        }
        std::thread::sleep(Duration::from_secs(1));
    });

    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}
