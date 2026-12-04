//! Protocol probes: open a device briefly and check it answers like the expected hardware.
//!
//! A port a running robocar driver holds is locked (TIOCEXCL and `flock`), so probing it
//! fails with "busy" instead of stealing data from the driver.

use anyhow::Result;
use robocar_hw::config::{DeviceKind, DeviceRule};
use robocar_hw::{joystick, ld06, nmea, serial, vesc};
use std::path::Path;
use std::time::{Duration, Instant};

pub fn probe(role: &str, rule: &DeviceRule, path: &Path) -> Result<String, String> {
    match (rule.kind, role) {
        (DeviceKind::Joystick, _) => probe_joystick(path),
        (DeviceKind::Usb, _) => Ok("present (USB device; not opened)".into()),
        (DeviceKind::Tty, "vesc") => probe_vesc(path),
        (DeviceKind::Tty, "lidar") => probe_ld06(path, rule.baud.unwrap_or(ld06::BAUD)),
        (DeviceKind::Tty, r) if r.starts_with("gps") => probe_nmea(path, rule.baud.unwrap_or(460_800)),
        (DeviceKind::Tty, _) => Ok("present (no probe for this role)".into()),
    }
}

fn open(path: &Path, baud: u32) -> Result<Box<dyn serial::SerialPort>, String> {
    serial::open(path, baud, Duration::from_millis(100)).map_err(|e| busy_hint(e.to_string()))
}

/// Say what a failed open means when the port is held by a driver. Without CAP_SYS_ADMIN
/// the kernel refuses the open (EBUSY, TIOCEXCL); as root it is the `flock` that fails,
/// with a message that does not say "busy".
fn busy_hint(error: String) -> String {
    if error.contains("busy") || error.contains("Busy") || error.contains("exclusive lock") {
        format!("busy: a driver has it open ({error})")
    } else {
        error
    }
}

/// Read for up to `dur`, feeding `f` until it returns `Some`.
fn read_for<T>(
    port: &mut dyn serial::SerialPort,
    dur: Duration,
    mut f: impl FnMut(&[u8]) -> Option<T>,
) -> Result<Option<T>, String> {
    let deadline = Instant::now() + dur;
    let mut buf = [0u8; 1024];
    while Instant::now() < deadline {
        match port.read(&mut buf) {
            Ok(0) => {}
            Ok(n) => {
                if let Some(t) = f(&buf[..n]) {
                    return Ok(Some(t));
                }
            }
            Err(e) if serial::is_timeout(&e) => {}
            Err(e) => return Err(e.to_string()),
        }
    }
    Ok(None)
}

fn probe_vesc(path: &Path) -> Result<String, String> {
    let mut port = open(path, 115_200)?;
    let mut dec = vesc::Decoder::default();
    port.write_all(&vesc::Command::FwVersion.frame()).map_err(|e| e.to_string())?;
    let fw = read_for(port.as_mut(), Duration::from_secs(1), |b| {
        dec.push(b).iter().find_map(|p| vesc::FwVersion::parse(p))
    })?
    .ok_or("no reply to COMM_FW_VERSION (is the VESC powered from the battery?)")?;
    port.write_all(&vesc::Command::GetValues.frame()).map_err(|e| e.to_string())?;
    let vals = read_for(port.as_mut(), Duration::from_secs(1), |b| {
        dec.push(b).iter().find_map(|p| vesc::Values::parse(p))
    })?;
    let mut msg = format!("VESC firmware {}.{:02} ({})", fw.major, fw.minor, fw.hw_name);
    if let Some(v) = vals {
        msg += &format!(", input {:.1} V, FET {:.0} C, fault {}", v.voltage_input, v.temp_fet, v.fault_code);
    }
    Ok(msg)
}

fn probe_ld06(path: &Path, baud: u32) -> Result<String, String> {
    let mut port = open(path, baud)?;
    let mut framer = ld06::Framer::default();
    let mut packets = 0u32;
    let mut speed = 0u16;
    read_for(port.as_mut(), Duration::from_millis(800), |b| {
        for p in framer.push(b) {
            packets += 1;
            speed = p.speed_dps;
        }
        None::<()>
    })?;
    if packets == 0 {
        return Err(format!(
            "no LD06 packets at {baud} baud ({} bad CRCs); is the lidar spinning?",
            framer.crc_errors
        ));
    }
    Ok(format!(
        "LD06: {packets} packets in 0.8 s, {:.1} rev/s",
        speed as f64 / 360.0
    ))
}

fn probe_nmea(path: &Path, baud: u32) -> Result<String, String> {
    let mut port = open(path, baud)?;
    let mut framer = nmea::Framer::default();
    let mut kinds = std::collections::BTreeSet::new();
    let mut fix = None;
    read_for(port.as_mut(), Duration::from_millis(2500), |b| {
        for s in framer.push(b) {
            match nmea::parse(&s) {
                Some(nmea::Sentence::Gga(g)) => {
                    kinds.insert("GGA".to_string());
                    fix = Some((g.quality, g.satellites));
                }
                Some(nmea::Sentence::Rmc(_)) => {
                    kinds.insert("RMC".to_string());
                }
                Some(nmea::Sentence::Other(k)) => {
                    kinds.insert(k.get(2..).unwrap_or(&k).to_string());
                }
                None => {}
            }
        }
        None::<()>
    })?;
    if kinds.is_empty() {
        return Err(format!("no NMEA at {baud} baud in 2.5 s"));
    }
    let fix = match fix {
        Some((0, sats)) => format!("no fix, {sats} satellites (needs a view of the sky)"),
        Some((q, sats)) => format!("fix quality {q}, {sats} satellites"),
        None => "no GGA yet".into(),
    };
    Ok(format!(
        "NMEA {}; {fix}",
        kinds.into_iter().collect::<Vec<_>>().join(",")
    ))
}

fn probe_joystick(path: &Path) -> Result<String, String> {
    let mut js = joystick::Joystick::open(path).map_err(|e| e.to_string())?;
    // The kernel sends the initial state at once; read it on a thread so a silent device
    // cannot block the probe.
    let (tx, rx) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        while let Ok(ev) = js.next_event() {
            if tx.send(ev).is_err() {
                break;
            }
        }
    });
    let mut state = joystick::JoyState::default();
    let deadline = Instant::now() + Duration::from_millis(300);
    while let Some(left) = deadline.checked_duration_since(Instant::now()) {
        match rx.recv_timeout(left) {
            Ok(ev) => {
                state.apply(&ev);
            }
            Err(_) => break,
        }
    }
    Ok(format!("{} axes, {} buttons", state.axes.len(), state.buttons.len()))
}

pub fn joy_test(path: &Path) -> Result<()> {
    let mut js = joystick::Joystick::open(path)?;
    println!("Reading {} (Ctrl-C to stop). Move sticks and press buttons:", path.display());
    let mut state = joystick::JoyState::default();
    loop {
        let ev = js.next_event()?;
        if state.apply(&ev) || ev.kind & joystick::EVENT_INIT != 0 {
            let what = if ev.is_axis() { "axis  " } else { "button" };
            let init = if ev.kind & joystick::EVENT_INIT != 0 { " (initial)" } else { "" };
            let shown = if ev.is_axis() {
                format!("{:+.2}", state.axes_normalized(0.0)[ev.number as usize])
            } else {
                ev.value.to_string()
            };
            println!("{what} {:>2} = {shown}{init}", ev.number);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_port_held_by_a_driver_is_reported_as_busy() {
        // The two ways `open` fails on a locked port: EBUSY, and as root the flock.
        for error in ["/dev/ttyACM0: Device or resource busy", "/dev/ttyACM0: Unable to acquire exclusive lock on serial port"] {
            assert!(busy_hint(error.into()).starts_with("busy: a driver has it open"), "{error}");
        }
        let other = "/dev/ttyACM0: No such file or directory";
        assert_eq!(busy_hint(other.into()), other);
    }
}
