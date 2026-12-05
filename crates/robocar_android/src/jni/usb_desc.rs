//! Finding the VESC's serial port in its USB descriptors.
//!
//! The VESC is an STM32 "virtual COM port": a USB CDC-ACM device with a communication
//! interface (class 0x02, where the line settings go) and a data interface (class 0x0A)
//! with one bulk IN and one bulk OUT endpoint, which carry the bytes. On the Pi the
//! kernel's cdc_acm driver did this and the node opened /dev/ttyACM0; on the phone the app
//! gets the raw device (UsbDeviceConnection.getRawDescriptors) and talks to the endpoints
//! itself.

/// What the app needs to talk to a CDC-ACM device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CdcPorts {
    /// The communication interface (class requests go to it); None if the device has
    /// none (a bare bulk pair).
    pub comm: Option<u8>,
    /// The data interface.
    pub data: u8,
    pub ep_in: u8,
    pub ep_out: u8,
    /// wMaxPacketSize of the IN endpoint: reads ask for exactly one packet.
    pub in_packet: u16,
}

const DESC_INTERFACE: u8 = 4;
const DESC_ENDPOINT: u8 = 5;
const CLASS_CDC: u8 = 0x02;
const CLASS_CDC_DATA: u8 = 0x0a;
const ATTR_BULK: u8 = 2;

#[derive(Debug, Default)]
struct Intf {
    number: u8,
    alt: u8,
    class: u8,
    bulk_in: Option<(u8, u16)>,
    bulk_out: Option<u8>,
}

/// Parse the device descriptor and configuration descriptors (as one byte string, the way
/// Linux usbfs returns them) and find the CDC interfaces of the first configuration.
pub fn find_cdc(raw: &[u8]) -> Result<CdcPorts, String> {
    let mut intfs: Vec<Intf> = Vec::new();
    let mut configs = 0;
    let mut i = 0;
    while i + 2 <= raw.len() {
        let len = raw[i] as usize;
        let kind = raw[i + 1];
        if len < 2 || i + len > raw.len() {
            break; // truncated or corrupt: use what was read so far
        }
        let d = &raw[i..i + len];
        match kind {
            2 => {
                configs += 1;
                if configs > 1 {
                    break; // only the first configuration (the VESC has one)
                }
            }
            // A descriptor of a known kind too short for its fields is corrupt: stop, as
            // for a truncated one. (Skipping only it would hand the endpoints that follow
            // a short interface descriptor to the interface before it.)
            DESC_INTERFACE if len < 9 => break,
            DESC_ENDPOINT if len < 7 => break,
            DESC_INTERFACE => {
                intfs.push(Intf { number: d[2], alt: d[3], class: d[5], ..Intf::default() });
            }
            DESC_ENDPOINT => {
                if let Some(intf) = intfs.last_mut() {
                    let addr = d[2];
                    let packet = u16::from_le_bytes([d[4], d[5]]) & 0x7ff;
                    if d[3] & 3 == ATTR_BULK {
                        if addr & 0x80 != 0 {
                            intf.bulk_in.get_or_insert((addr, packet));
                        } else {
                            intf.bulk_out.get_or_insert(addr);
                        }
                    }
                }
            }
            _ => {}
        }
        i += len;
    }
    let comm = intfs.iter().find(|f| f.class == CLASS_CDC && f.alt == 0).map(|f| f.number);
    let data = intfs
        .iter()
        .filter(|f| f.bulk_in.is_some() && f.bulk_out.is_some())
        .min_by_key(|f| (f.class != CLASS_CDC_DATA, f.alt != 0))
        .ok_or_else(|| format!("no interface with bulk IN and OUT endpoints ({} interfaces)", intfs.len()))?;
    let (ep_in, in_packet) = data.bulk_in.unwrap_or_default();
    Ok(CdcPorts { comm, data: data.number, ep_in, ep_out: data.bulk_out.unwrap_or_default(), in_packet: in_packet.max(8) })
}

/// The interface numbers to claim for `ports`: the communication interface (if any) and
/// the data interface, once each. A device with a single CDC interface carrying both the
/// notification and the bulk endpoints has `comm == Some(data)`: it is one interface, and
/// asking for it twice would never be satisfied.
pub fn interfaces_to_claim(ports: &CdcPorts) -> Vec<u8> {
    let mut v: Vec<u8> = ports.comm.into_iter().collect();
    if !v.contains(&ports.data) {
        v.push(ports.data);
    }
    v
}

/// CDC class request SET_LINE_CODING (bmRequestType 0x21: class, to an interface).
pub const SET_LINE_CODING: u8 = 0x20;
/// CDC class request SET_CONTROL_LINE_STATE.
pub const SET_CONTROL_LINE_STATE: u8 = 0x22;
/// Host to device, class request, recipient interface.
pub const REQUEST_TYPE_CLASS_INTERFACE: u8 = 0x21;
/// wValue of SET_CONTROL_LINE_STATE: DTR (bit 0) and RTS (bit 1).
pub const DTR_RTS: u16 = 0x03;

/// The 7-byte line coding: baud rate, 1 stop bit, no parity, 8 data bits.
pub fn line_coding_8n1(baud: u32) -> [u8; 7] {
    let b = baud.to_le_bytes();
    [b[0], b[1], b[2], b[3], 0, 0, 8]
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An STM32 virtual COM port as the VESC firmware (ChibiOS) presents it.
    const VESC: &[u8] = &[
        // device: 0483:5740, class EF (IAD)
        0x12, 0x01, 0x00, 0x02, 0xef, 0x02, 0x01, 0x40, 0x83, 0x04, 0x40, 0x57, 0x00, 0x02, 0x01, 0x02, 0x03, 0x01, // configuration
        0x09, 0x02, 0x43, 0x00, 0x02, 0x01, 0x00, 0xc0, 0x32, //
        // interface association
        0x08, 0x0b, 0x00, 0x02, 0x02, 0x02, 0x01, 0x00, //
        // interface 0: CDC ACM
        0x09, 0x04, 0x00, 0x00, 0x01, 0x02, 0x02, 0x01, 0x00, //
        0x05, 0x24, 0x00, 0x10, 0x01, 0x05, 0x24, 0x01, 0x00, 0x01, 0x04, 0x24, 0x02, 0x02, 0x05, 0x24, 0x06, 0x00, 0x01,
        // its interrupt IN endpoint 0x82
        0x07, 0x05, 0x82, 0x03, 0x08, 0x00, 0xff, //
        // interface 1: CDC data
        0x09, 0x04, 0x01, 0x00, 0x02, 0x0a, 0x00, 0x00, 0x00, //
        0x07, 0x05, 0x01, 0x02, 0x40, 0x00, 0x00, // bulk OUT 0x01
        0x07, 0x05, 0x81, 0x02, 0x40, 0x00, 0x00, // bulk IN 0x81
    ];

    #[test]
    fn finds_the_vesc_ports() {
        let p = find_cdc(VESC).unwrap();
        assert_eq!(p, CdcPorts { comm: Some(0), data: 1, ep_in: 0x81, ep_out: 0x01, in_packet: 64 });
    }

    #[test]
    fn bulk_pair_without_cdc_classes() {
        // A vendor-specific interface with a bulk pair still works (no comm interface).
        let raw = [
            0x09, 0x02, 0x20, 0x00, 0x01, 0x01, 0x00, 0x80, 0x32, //
            0x09, 0x04, 0x03, 0x00, 0x02, 0xff, 0x00, 0x00, 0x00, //
            0x07, 0x05, 0x82, 0x02, 0x00, 0x02, 0x00, // bulk IN 0x82, 512 bytes (high speed)
            0x07, 0x05, 0x02, 0x02, 0x00, 0x02, 0x00,
        ];
        let p = find_cdc(&raw).unwrap();
        assert_eq!(p, CdcPorts { comm: None, data: 3, ep_in: 0x82, ep_out: 0x02, in_packet: 512 });
    }

    #[test]
    fn corrupt_or_missing() {
        assert!(find_cdc(&[]).is_err());
        assert!(find_cdc(&VESC[..60]).is_err(), "cut before the data interface");
        // A zero length must not loop forever.
        assert!(find_cdc(&[0, 4, 0, 0]).is_err());
        // Only the first configuration counts.
        let mut two = VESC[..18 + 9].to_vec();
        two.extend_from_slice(&VESC[18..]);
        assert!(find_cdc(&two).is_err());
    }

    #[test]
    fn line_coding() {
        assert_eq!(line_coding_8n1(115_200), [0x00, 0xc2, 0x01, 0x00, 0, 0, 8]);
    }

    // ---- Descriptor builders for the odd cases ----

    fn config(n_intf: u8) -> Vec<u8> {
        vec![0x09, 0x02, 0x00, 0x00, n_intf, 0x01, 0x00, 0x80, 0x32]
    }

    fn intf(number: u8, alt: u8, n_ep: u8, class: u8) -> Vec<u8> {
        vec![0x09, 0x04, number, alt, n_ep, class, 0x00, 0x00, 0x00]
    }

    fn ep(addr: u8, attr: u8, packet: u16) -> Vec<u8> {
        let p = packet.to_le_bytes();
        vec![0x07, 0x05, addr, attr, p[0], p[1], 0x00]
    }

    fn iad(first: u8, count: u8) -> Vec<u8> {
        vec![0x08, 0x0b, first, count, 0x02, 0x02, 0x01, 0x00]
    }

    /// The CDC functional descriptors (header, call management, ACM, union) as ChibiOS
    /// sends them.
    fn functional(comm: u8, data: u8) -> Vec<u8> {
        vec![0x05, 0x24, 0x00, 0x10, 0x01, 0x05, 0x24, 0x01, 0x00, data, 0x04, 0x24, 0x02, 0x02, 0x05, 0x24, 0x06, comm, data]
    }

    fn cat(parts: &[Vec<u8>]) -> Vec<u8> {
        parts.concat()
    }

    fn device(class: u8) -> Vec<u8> {
        vec![0x12, 0x01, 0x10, 0x01, class, 0x00, 0x00, 0x40, 0x83, 0x04, 0x40, 0x57, 0x00, 0x02, 0x01, 0x02, 0x03, 0x01]
    }

    /// One CDC-ACM function as ChibiOS's (and so the VESC firmware's) usbcfg.c describes it.
    fn acm(comm: u8, data: u8, notify: u8, ep_out: u8, ep_in: u8, packet: u16) -> Vec<u8> {
        cat(&[
            intf(comm, 0, 1, CLASS_CDC),
            functional(comm, data),
            ep(notify, 0x03, 8),
            intf(data, 0, 2, CLASS_CDC_DATA),
            ep(ep_out, ATTR_BULK, packet),
            ep(ep_in, ATTR_BULK, packet),
        ])
    }

    /// The VESC firmware's own descriptors (ChibiOS usbcfg.c: device class 0x02, no IAD,
    /// 67-byte configuration).
    fn chibios_vesc() -> Vec<u8> {
        let mut v = cat(&[device(0x02), config(2), acm(0, 1, 0x82, 0x01, 0x81, 64)]);
        v[18 + 2] = 67; // wTotalLength
        assert_eq!(v.len(), 18 + 67);
        v
    }

    #[test]
    fn chibios_vesc_without_iad() {
        let p = find_cdc(&chibios_vesc()).unwrap();
        assert_eq!(p, CdcPorts { comm: Some(0), data: 1, ep_in: 0x81, ep_out: 0x01, in_packet: 64 });
        assert_eq!(interfaces_to_claim(&p), vec![0, 1]);
    }

    #[test]
    fn every_truncation_of_a_real_dump() {
        // Cut anywhere: never a panic; only the complete descriptors find the port (the
        // bulk IN endpoint is the last descriptor in both dumps).
        for raw in [VESC.to_vec(), chibios_vesc()] {
            for n in 0..raw.len() {
                assert!(find_cdc(&raw[..n]).is_err(), "cut at {n} of {}", raw.len());
            }
            assert!(find_cdc(&raw).is_ok());
        }
    }

    #[test]
    fn two_acm_functions_pair_the_first() {
        // A dual virtual COM port (IAD + CDC + IAD + CDC, e.g. a debug probe): the first
        // function's comm and data interfaces, not a mix.
        let raw = cat(&[device(0xef), config(4), iad(0, 2), acm(0, 1, 0x83, 0x01, 0x81, 64), iad(2, 2), acm(2, 3, 0x84, 0x02, 0x82, 64)]);
        let p = find_cdc(&raw).unwrap();
        assert_eq!((p.comm, p.data, p.ep_in, p.ep_out), (Some(0), 1, 0x81, 0x01));
    }

    #[test]
    fn cdc_data_wins_over_a_vendor_bulk_pair_before_it() {
        // A composite device whose first interface is a vendor bulk pair (a debug channel):
        // the CDC data interface is the serial port.
        let raw = cat(&[device(0xef), config(3), intf(0, 0, 2, 0xff), ep(0x83, ATTR_BULK, 64), ep(0x03, ATTR_BULK, 64), iad(1, 2), acm(1, 2, 0x84, 0x02, 0x82, 64)]);
        let p = find_cdc(&raw).unwrap();
        assert_eq!((p.comm, p.data, p.ep_in, p.ep_out), (Some(1), 2, 0x82, 0x02));
    }

    #[test]
    fn single_interface_cdc_is_claimed_once() {
        // Some cheap adapters put the notification and the bulk endpoints in one CDC
        // interface. It is both comm and data, and must be claimed once: asking for
        // [0, 0] made the claim loop wait for a second interface that never comes.
        let raw = cat(&[device(0x02), config(1), intf(0, 0, 3, CLASS_CDC), functional(0, 0), ep(0x83, 0x03, 8), ep(0x01, ATTR_BULK, 64), ep(0x81, ATTR_BULK, 64)]);
        let p = find_cdc(&raw).unwrap();
        assert_eq!((p.comm, p.data), (Some(0), 0));
        assert_eq!(interfaces_to_claim(&p), vec![0]);
        assert_eq!(interfaces_to_claim(&CdcPorts { comm: None, data: 4, ep_in: 0x81, ep_out: 1, in_packet: 64 }), vec![4]);
    }

    #[test]
    fn missing_or_wrong_endpoints() {
        let head = cat(&[device(0x02), config(2), intf(0, 0, 1, CLASS_CDC), functional(0, 1), ep(0x82, 0x03, 8)]);
        let with = |tail: Vec<Vec<u8>>| {
            let mut v = head.clone();
            v.extend(tail.concat());
            find_cdc(&v)
        };
        // Comm interface only.
        let e = with(vec![]).unwrap_err();
        assert!(e.contains("1 interfaces"), "{e}");
        // Data interface without endpoints, with one direction only, or with interrupt or
        // isochronous endpoints in place of bulk ones.
        assert!(with(vec![intf(1, 0, 0, CLASS_CDC_DATA)]).is_err());
        assert!(with(vec![intf(1, 0, 1, CLASS_CDC_DATA), ep(0x01, ATTR_BULK, 64)]).is_err());
        assert!(with(vec![intf(1, 0, 1, CLASS_CDC_DATA), ep(0x81, ATTR_BULK, 64)]).is_err());
        assert!(with(vec![intf(1, 0, 2, CLASS_CDC_DATA), ep(0x01, 0x03, 64), ep(0x81, 0x03, 64)]).is_err());
        assert!(with(vec![intf(1, 0, 2, CLASS_CDC_DATA), ep(0x01, 0x01, 64), ep(0x81, 0x01, 64)]).is_err());
        // Two OUT endpoints and one IN: the first of each is used.
        let p = with(vec![intf(1, 0, 3, CLASS_CDC_DATA), ep(0x02, ATTR_BULK, 64), ep(0x03, ATTR_BULK, 64), ep(0x85, ATTR_BULK, 64)]).unwrap();
        assert_eq!((p.ep_out, p.ep_in), (0x02, 0x85));
        // Endpoints before any interface belong to nobody.
        let raw = cat(&[config(1), ep(0x81, ATTR_BULK, 64), ep(0x01, ATTR_BULK, 64)]);
        assert!(find_cdc(&raw).is_err());
    }

    #[test]
    fn packet_sizes() {
        let pair = |packet: u16| {
            let raw = cat(&[config(1), intf(0, 0, 2, CLASS_CDC_DATA), ep(0x01, ATTR_BULK, packet), ep(0x81, ATTR_BULK, packet)]);
            find_cdc(&raw).unwrap().in_packet
        };
        assert_eq!(pair(64), 64); // full speed
        assert_eq!(pair(512), 512); // high speed
        assert_eq!(pair(1024), 1024); // super speed
        // A zero packet size would make every read ask for nothing: at least 8.
        assert_eq!(pair(0), 8);
        // Bits 11-12 (high-bandwidth multipliers) are not part of the size.
        assert_eq!(pair(0x1840), 0x40);
        assert_eq!(pair(0xffff), 0x7ff);
    }

    #[test]
    fn alternate_settings() {
        // Alt 0 and alt 1 both with a bulk pair: alt 0 (no SET_INTERFACE needed).
        let raw = cat(&[config(1), intf(1, 0, 2, CLASS_CDC_DATA), ep(0x01, ATTR_BULK, 64), ep(0x81, ATTR_BULK, 64), intf(1, 1, 2, CLASS_CDC_DATA), ep(0x02, ATTR_BULK, 512), ep(0x82, ATTR_BULK, 512)]);
        let p = find_cdc(&raw).unwrap();
        assert_eq!((p.data, p.ep_in, p.in_packet), (1, 0x81, 64));
        // The comm interface is taken at alt 0 only.
        let raw = cat(&[config(2), intf(0, 1, 0, CLASS_CDC), intf(1, 0, 2, CLASS_CDC_DATA), ep(0x01, ATTR_BULK, 64), ep(0x81, ATTR_BULK, 64)]);
        assert_eq!(find_cdc(&raw).unwrap().comm, None);
    }

    #[test]
    fn zero_short_and_huge_descriptors() {
        let good = chibios_vesc();
        // A zero or one byte length in the middle stops the walk (no endless loop), before
        // the data interface.
        for bad_len in [0u8, 1] {
            let mut raw = good[..18 + 9 + 9].to_vec();
            raw.extend_from_slice(&[bad_len, 0x24, 0, 0]);
            raw.extend_from_slice(&good[18 + 9 + 9..]);
            assert!(find_cdc(&raw).is_err(), "length {bad_len}");
        }
        // A descriptor that claims to run past the end.
        let mut raw = good.clone();
        raw.extend_from_slice(&[0xff, 0x24, 1, 2, 3]);
        assert!(find_cdc(&raw).is_ok(), "trailing junk after the complete dump is harmless");
        // A short interface descriptor is corrupt: the walk stops there rather than giving
        // the endpoints after it to the comm interface before it (regression: they were
        // attributed to interface 0, which then looked like the data interface).
        let raw = cat(&[config(2), intf(0, 0, 0, CLASS_CDC), vec![0x05, 0x04, 0x01, 0x00, 0x02], ep(0x01, ATTR_BULK, 64), ep(0x81, ATTR_BULK, 64)]);
        assert!(find_cdc(&raw).is_err());
        // A short endpoint descriptor likewise.
        let raw = cat(&[config(1), intf(1, 0, 2, CLASS_CDC_DATA), vec![0x04, 0x05, 0x81, 0x02], ep(0x01, ATTR_BULK, 64), ep(0x82, ATTR_BULK, 64)]);
        assert!(find_cdc(&raw).is_err());
        // Longer than usual descriptors (audio-style 9-byte endpoints) are fine.
        let mut long_ep = ep(0x81, ATTR_BULK, 64);
        long_ep[0] = 9;
        long_ep.extend_from_slice(&[0, 0]);
        let mut long_out = ep(0x01, ATTR_BULK, 64);
        long_out[0] = 9;
        long_out.extend_from_slice(&[0, 0]);
        let raw = cat(&[config(1), intf(1, 0, 2, CLASS_CDC_DATA), long_out, long_ep]);
        assert_eq!(find_cdc(&raw).unwrap().ep_in, 0x81);
        // A megabyte of class-specific descriptors before the data interface.
        let mut raw = cat(&[device(0x02), config(2), intf(0, 0, 1, CLASS_CDC)]);
        for _ in 0..(1 << 20) / 255 {
            let mut d = vec![0u8; 255];
            d[0] = 255;
            d[1] = 0x24;
            raw.extend_from_slice(&d);
        }
        raw.extend(cat(&[intf(1, 0, 2, CLASS_CDC_DATA), ep(0x01, ATTR_BULK, 64), ep(0x81, ATTR_BULK, 64)]));
        assert_eq!(find_cdc(&raw).unwrap().data, 1);
        // Only a device descriptor.
        assert!(find_cdc(&device(0x02)).unwrap_err().contains("0 interfaces"));
    }

    #[test]
    fn random_and_mutated_bytes_never_panic() {
        // A small deterministic generator: no dependency, the same bytes every run.
        let mut x: u64 = 0x9e37_79b9_7f4a_7c15;
        let mut next = move || {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            x
        };
        let good = chibios_vesc();
        for round in 0..20_000 {
            let raw: Vec<u8> = if round % 2 == 0 {
                let len = (next() % 200) as usize;
                (0..len).map(|_| next() as u8).collect()
            } else {
                let mut v = good.clone();
                for _ in 0..1 + next() % 4 {
                    let i = (next() as usize) % v.len();
                    v[i] ^= 1 << (next() % 8);
                }
                v
            };
            if let Ok(p) = find_cdc(&raw) {
                assert!(p.ep_in & 0x80 != 0 && p.ep_out & 0x80 == 0, "{p:?}");
                assert!(p.in_packet >= 8 && p.in_packet <= 0x7ff, "{p:?}");
            }
        }
    }
}
