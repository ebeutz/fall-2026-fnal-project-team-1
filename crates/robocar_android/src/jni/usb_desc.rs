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
            DESC_INTERFACE if len >= 9 => {
                intfs.push(Intf { number: d[2], alt: d[3], class: d[5], ..Intf::default() });
            }
            DESC_ENDPOINT if len >= 7 => {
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
        0x12, 0x01, 0x00, 0x02, 0xef, 0x02, 0x01, 0x40, 0x83, 0x04, 0x40, 0x57, 0x00, 0x02, 0x01, 0x02, 0x03, 0x01,
        // configuration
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
}
