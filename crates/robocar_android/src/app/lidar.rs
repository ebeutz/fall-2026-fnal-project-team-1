//! The `lidar` thread: finds the LD06's USB adapter (CP210x or CH34x, through the OTG
//! hub with the VESC), reads its packets at 230400 baud, hands each revolution to the car
//! (`Car::on_lidar`), says what the link does on the screen (`Car::set_lidar_link`) and
//! opens it again after an unplug. Not looked for while `[lidar] enabled = "off"`.
//!
//! [`Reader`] (the packets, the revolutions and what to say while none come) is plain
//! logic, tested on any machine; the loop around the USB link only runs on the phone.

use robocar_hw::ld06::{Framer, Revolution, ScanAssembler};
use std::time::{Duration, Instant};

/// No byte for this long after opening: the lidar is not powered (or not wired).
pub const NO_DATA: Duration = Duration::from_secs(2);

/// The bytes of one open link, made into revolutions.
#[derive(Debug)]
pub struct Reader {
    framer: Framer,
    scans: ScanAssembler,
    opened: Instant,
    last_byte: Option<Instant>,
    last_scan: Option<Instant>,
}

impl Reader {
    pub fn new(now: Instant) -> Reader {
        Reader { framer: Framer::default(), scans: ScanAssembler::default(), opened: now, last_byte: None, last_scan: None }
    }

    /// Bytes read at `now`: the revolutions they complete.
    pub fn push(&mut self, bytes: &[u8], now: Instant) -> Vec<Revolution> {
        if !bytes.is_empty() {
            self.last_byte = Some(now);
        }
        let revs: Vec<Revolution> = self.framer.push(bytes).iter().filter_map(|p| self.scans.push(p)).collect();
        if !revs.is_empty() {
            self.last_scan = Some(now);
        }
        revs
    }

    /// What the screen says of the link of the lidar `name` while no revolution comes
    /// (None while they come: the car's own line says it).
    pub fn note(&self, name: &str, now: Instant) -> Option<String> {
        let quiet = |since: Option<Instant>| now.saturating_duration_since(since.unwrap_or(self.opened)) >= NO_DATA;
        if !quiet(self.last_scan) {
            return None;
        }
        if quiet(self.last_byte) {
            let what = if self.last_byte.is_some() { "data stopped" } else { "USB open, no data" };
            return Some(format!("!lidar {name}: {what}: is it powered? (5 V, 180 mA: a powered hub or the car's 5 V)"));
        }
        Some(format!(
            "!lidar {name}: data but no scans ({} bad packets, {} broken revolutions): an LD06 at 230400 baud?",
            self.framer.crc_errors + self.framer.implausible,
            self.scans.incomplete
        ))
    }
}

#[cfg(target_os = "android")]
pub use phone::lidar_loop;

#[cfg(target_os = "android")]
mod phone {
    use super::Reader;
    use crate::jni::usb::{Found, UsbHost, UsbLink};
    use crate::jni::usb_serial::Role;
    use robocar_core::car::Car;
    use robocar_core::platform::VescTransport;
    use std::sync::Arc;
    use std::thread;
    use std::time::{Duration, Instant};

    /// Find the lidar, read it until the link fails or it is turned off, close, look again
    /// a second later.
    pub fn lidar_loop(car: Arc<Car>) {
        let mut host: Option<UsbHost> = None;
        loop {
            let set = |note: Option<String>| car.set_lidar_link(note);
            if !car.lidar_wanted() {
                set(None);
                thread::sleep(Duration::from_secs(2));
                continue;
            }
            if host.is_none() {
                match UsbHost::for_role(Role::Lidar) {
                    Ok(h) => host = Some(h),
                    Err(e) => {
                        set(Some(format!("!lidar: no USB host ({e})")));
                        thread::sleep(Duration::from_secs(5));
                        continue;
                    }
                }
            }
            let Some(h) = host.as_mut() else { continue };
            match h.find() {
                Ok(Found::None) => set(None),
                Ok(Found::NoPermission { name }) => set(Some(match h.waiting_for() {
                    Some(other) => format!("!lidar {name}: waiting for the {}'s USB dialog first", other.label()),
                    None => format!("!lidar {name}: allow USB access in the dialog (replug to ask again)"),
                })),
                Ok(Found::Ready { name, device }) => match h.open(&device) {
                    Ok(mut link) => {
                        log::info!("lidar {name}: open ({})", link.chip.label());
                        let r = read(&car, &mut link, &name);
                        link.close();
                        match r {
                            Ok(()) => set(None),
                            Err(e) => {
                                log::warn!("lidar {name}: {e}");
                                set(Some(format!("!lidar {name}: link lost ({e})")));
                            }
                        }
                    }
                    Err(e) => {
                        log::warn!("lidar {name}: {e}");
                        set(Some(format!("!lidar {name}: {e}")));
                    }
                },
                Err(e) => {
                    log::warn!("lidar: {e}");
                    set(Some(format!("!lidar: {e}")));
                }
            }
            thread::sleep(Duration::from_secs(1));
        }
    }

    /// Revolutions to the car until the link fails (Err) or the lidar is turned off (Ok).
    fn read(car: &Car, link: &mut UsbLink, name: &str) -> std::io::Result<()> {
        let mut reader = Reader::new(Instant::now());
        let mut buf = [0u8; 512];
        let mut said: Option<String> = None;
        loop {
            if !car.lidar_wanted() {
                return Ok(());
            }
            let n = link.serial.read(&mut buf, Duration::from_millis(100))?;
            let now = Instant::now();
            for rev in reader.push(&buf[..n], now) {
                car.on_lidar(&rev);
            }
            let note = reader.note(name, now);
            if note != said {
                car.set_lidar_link(note.clone());
                said = note;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use robocar_hw::ld06::{crc8, PACKET_LEN};

    /// One LD06 packet: 12 points from `start` to `start + 7.33°` at 2 m.
    fn packet(start: f32) -> Vec<u8> {
        let mut b = vec![0x54, 0x2c];
        b.extend_from_slice(&3600u16.to_le_bytes());
        b.extend_from_slice(&((start * 100.0) as u16).to_le_bytes());
        for _ in 0..12 {
            b.extend_from_slice(&2000u16.to_le_bytes());
            b.push(200);
        }
        b.extend_from_slice(&((((start + 8.0 * 11.0 / 12.0) % 360.0) * 100.0) as u16).to_le_bytes());
        b.extend_from_slice(&0u16.to_le_bytes());
        b.push(crc8(&b));
        assert_eq!(b.len(), PACKET_LEN);
        b
    }

    /// Packets of `turns` revolutions, 45 packets each.
    fn stream(turns: usize) -> Vec<u8> {
        (0..45 * turns).flat_map(|i| packet((i % 45) as f32 * 8.0)).collect()
    }

    #[test]
    fn revolutions_from_bytes_in_any_pieces() {
        let t0 = Instant::now();
        let mut r = Reader::new(t0);
        let bytes = stream(3);
        // The first revolution ends at the first wrap; the bytes come in USB packets of 64.
        let revs: Vec<_> = bytes.chunks(64).flat_map(|c| r.push(c, t0)).collect();
        assert_eq!(revs.len(), 2);
        assert!(revs.iter().all(|v| v.points.len() == 540 && v.is_complete()));
        assert_eq!(r.note("/dev/bus/usb/001/005", t0 + Duration::from_secs(1)), None);
    }

    #[test]
    fn what_is_said_while_no_scan_comes() {
        let t0 = Instant::now();
        let at = |s: f64| t0 + Duration::from_secs_f64(s);
        let mut r = Reader::new(t0);
        assert_eq!(r.note("a", at(1.0)), None, "give it time to spin up");
        let unpowered = r.note("a", at(2.5)).unwrap();
        assert!(unpowered.starts_with("!lidar a: USB open, no data: is it powered?"), "{unpowered}");
        // Garbage at the wrong rate: bytes, no scans.
        r.push(&[0x55; 300], at(3.0));
        let wrong = r.note("a", at(3.0)).unwrap();
        assert!(wrong.contains("data but no scans"), "{wrong}");
        // Scans: nothing to say; then the motor stops and the bytes too.
        r.push(&stream(2), at(4.0));
        assert_eq!(r.note("a", at(5.0)), None);
        assert!(r.note("a", at(6.5)).unwrap().contains("data stopped: is it powered?"));
    }
}
