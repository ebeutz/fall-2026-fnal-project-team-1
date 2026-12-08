//! Which USB device is what, and how its serial port is set up: the VESC (a CDC-ACM
//! virtual COM port) and the optional LD06 lidar, which comes with a USB-to-serial adapter,
//! usually a Silicon Labs CP2102 (10C4:EA60), sometimes a WCH CH340 (1A86:7523).
//!
//! Neither adapter is CDC-ACM: each has one vendor-specific interface with a bulk IN and a
//! bulk OUT endpoint (found by [`super::usb_desc::find_cdc`], with no communication
//! interface), and is set up with vendor control requests. They are written here from the
//! chips' published protocols (Silicon Labs AN571 for the CP210x; the CH34x's register
//! requests as WCH's own drivers use them), as data: [`ControlRequest`]s that
//! [`super::usbfs::UsbSerial::for_chip`] sends, checked on any machine.
//!
//! All the devices hang off one OTG hub: the app looks at every device in
//! `UsbManager.getDeviceList`, [`pick`]s one per [`Role`], and asks for access one dialog
//! at a time ([`DialogGate`]): Android shows one permission dialog at once, a second
//! request while one is up is lost.

use std::time::{Duration, Instant};

/// What a device is to the app.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Role {
    Vesc,
    Lidar,
}

impl Role {
    /// "VESC", "lidar": as the screen names it.
    pub fn label(self) -> &'static str {
        match self {
            Role::Vesc => "VESC",
            Role::Lidar => "lidar",
        }
    }
}

/// How the device's serial port is set up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Chip {
    /// A USB CDC-ACM device (class requests SET_LINE_CODING and SET_CONTROL_LINE_STATE):
    /// the VESC, and the CH9102 some lidar adapters have.
    CdcAcm,
    /// Silicon Labs CP2102 / CP2104 / CP2109 (one interface).
    Cp210x,
    /// WCH CH340 / CH341.
    Ch34x,
}

impl Chip {
    pub fn label(self) -> &'static str {
        match self {
            Chip::CdcAcm => "CDC-ACM",
            Chip::Cp210x => "CP210x",
            Chip::Ch34x => "CH34x",
        }
    }
}

/// The VESC's USB identity (STM32 virtual COM port, as in HARDWARE.md).
pub const VESC_ID: (u16, u16) = (0x0483, 0x5740);

/// The USB identities the app knows: (vendor, product, what it is, its chip).
pub const KNOWN: &[(u16, u16, Role, Chip)] = &[
    (0x0483, 0x5740, Role::Vesc, Chip::CdcAcm),
    // The LD06's own adapter board (and most CP2102 modules).
    (0x10c4, 0xea60, Role::Lidar, Chip::Cp210x),
    // CH340 and CH341 in serial mode.
    (0x1a86, 0x7523, Role::Lidar, Chip::Ch34x),
    (0x1a86, 0x5523, Role::Lidar, Chip::Ch34x),
    // CH9102: CDC-ACM.
    (0x1a86, 0x55d4, Role::Lidar, Chip::CdcAcm),
];

/// What a device with this vendor and product id is (None: not the app's).
pub fn identify(vendor: u16, product: u16) -> Option<(Role, Chip)> {
    KNOWN.iter().find(|k| (k.0, k.1) == (vendor, product)).map(|k| (k.2, k.3))
}

/// One device in UsbManager's list.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Listed {
    /// "/dev/bus/usb/001/004": new with every plug-in.
    pub name: String,
    pub vendor: u16,
    pub product: u16,
}

/// The device to use for `role` among those plugged in, and its chip: the first by name
/// (the lowest bus address, the same one from one look to the next), so that with two
/// lidars plugged in the app keeps to one of them. None: none plugged in.
pub fn pick(devices: &[Listed], role: Role) -> Option<(usize, Chip)> {
    devices
        .iter()
        .enumerate()
        .filter_map(|(i, d)| identify(d.vendor, d.product).filter(|(r, _)| *r == role).map(|(_, chip)| (i, chip)))
        .min_by(|a, b| devices[a.0].name.cmp(&devices[b.0].name))
}

/// A control request to the device: bmRequestType (bit 7 set: device to host, `length`
/// bytes read; else `data` written), bRequest, wValue, wIndex.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ControlRequest {
    pub request_type: u8,
    pub request: u8,
    pub value: u16,
    pub index: u16,
    pub data: Vec<u8>,
    /// Bytes to read (device to host).
    pub length: u16,
}

impl ControlRequest {
    fn out(request_type: u8, request: u8, value: u16, index: u16, data: Vec<u8>) -> ControlRequest {
        ControlRequest { request_type, request, value, index, data, length: 0 }
    }

    pub fn is_in(&self) -> bool {
        self.request_type & 0x80 != 0
    }
}

/// CP210x (AN571): vendor requests to the interface.
pub mod cp210x {
    /// Host to device, vendor, recipient interface.
    pub const REQTYPE_OUT: u8 = 0x41;
    pub const IFC_ENABLE: u8 = 0x00;
    pub const SET_LINE_CTL: u8 = 0x03;
    pub const SET_MHS: u8 = 0x07;
    pub const PURGE: u8 = 0x12;
    pub const SET_BAUDRATE: u8 = 0x1e;
    /// IFC_ENABLE's wValue: enable the UART.
    pub const UART_ENABLE: u16 = 0x0001;
    /// SET_LINE_CTL's wValue: 8 data bits (bits 8-15), no parity (4-7), 1 stop bit (0-3).
    pub const LINE_8N1: u16 = 0x0800;
    /// SET_MHS's wValue: DTR and RTS high, with their mask bits.
    pub const DTR_RTS_ON: u16 = 0x0303;
    /// PURGE's wValue: clear both transmit and both receive queues.
    pub const PURGE_ALL: u16 = 0x000f;
}

/// The requests that start a CP210x's UART at `baud` 8N1 on `interface`: enable, line
/// settings, the rate (4 bytes, little-endian, in the data stage), DTR and RTS up, and its
/// queues emptied of what came before the app opened it.
pub fn cp210x_init(interface: u8, baud: u32) -> Vec<ControlRequest> {
    use cp210x::*;
    let i = interface as u16;
    vec![
        ControlRequest::out(REQTYPE_OUT, IFC_ENABLE, UART_ENABLE, i, Vec::new()),
        ControlRequest::out(REQTYPE_OUT, SET_LINE_CTL, LINE_8N1, i, Vec::new()),
        ControlRequest::out(REQTYPE_OUT, SET_BAUDRATE, 0, i, baud.to_le_bytes().to_vec()),
        ControlRequest::out(REQTYPE_OUT, SET_MHS, DTR_RTS_ON, i, Vec::new()),
        ControlRequest::out(REQTYPE_OUT, PURGE, PURGE_ALL, i, Vec::new()),
    ]
}

/// CH34x: vendor requests to the device, registers written in pairs.
pub mod ch34x {
    /// Host to device, vendor, recipient device.
    pub const REQTYPE_OUT: u8 = 0x40;
    /// Device to host, vendor, recipient device.
    pub const REQTYPE_IN: u8 = 0xc0;
    pub const READ_VERSION: u8 = 0x5f;
    pub const WRITE_REG: u8 = 0x9a;
    pub const SERIAL_INIT: u8 = 0xa1;
    pub const MODEM_CTRL: u8 = 0xa4;
    /// WRITE_REG's wValue for the prescaler (0x12) and divisor (0x13) registers.
    pub const REG_PRESCALER_DIVISOR: u16 = 0x1312;
    /// WRITE_REG's wValue for the line control registers (0x18 and 0x25).
    pub const REG_LCR: u16 = 0x2518;
    /// The line control: receiver and transmitter on, 8 data bits, no parity, 1 stop bit.
    pub const LCR_8N1: u16 = 0x00c3;
    /// In the prescaler byte: send what was received at once rather than in 32-byte
    /// packets (chips newer than version 0x27).
    pub const NO_BUFFERING: u16 = 0x0080;
    /// The chip's clock, Hz.
    pub const CLOCK: u32 = 48_000_000;
}

/// The CH34x's rate registers for the rate closest to `baud`: the divisor register in the
/// high byte (256 - div), the prescaler in the low (fact << 2 | ps), and the rate that
/// gives. The rate is 48 MHz / (2^(12 - 3 ps - fact) × div), ps 0-3, fact 0-1, div 2-255
/// (9-255 with fact 1). The fastest prescaler wins a tie. None for 0.
pub fn ch34x_divisor(baud: u32) -> Option<(u16, u32)> {
    if baud == 0 {
        return None;
    }
    let mut best: Option<(u16, u32, u32)> = None;
    for ps in (0..=3u32).rev() {
        for fact in 0..=1u32 {
            let clock = ch34x::CLOCK >> (12 - 3 * ps - fact);
            let near = (clock as f64 / baud as f64).round() as u32;
            let min_div = if fact == 1 { 9 } else { 2 };
            for div in [near.saturating_sub(1), near, near + 1] {
                if !(min_div..=255).contains(&div) {
                    continue;
                }
                let rate = clock / div;
                let err = rate.abs_diff(baud);
                if best.is_none_or(|(_, _, e)| err < e) {
                    let reg = ((256 - div) as u16) << 8 | (fact << 2 | ps) as u16;
                    best = Some((reg, rate, err));
                }
            }
        }
    }
    best.map(|(reg, rate, _)| (reg, rate))
}

/// Read the chip's version first (it decides [`ch34x::NO_BUFFERING`]).
pub fn ch34x_version_request() -> ControlRequest {
    ControlRequest { request_type: ch34x::REQTYPE_IN, request: ch34x::READ_VERSION, value: 0, index: 0, data: Vec::new(), length: 2 }
}

/// The requests that start a CH34x (of `version`, the first byte read by
/// [`ch34x_version_request`]) at `baud` 8N1: the serial engine reset, the rate, the line,
/// DTR and RTS up (the modem lines are active low).
pub fn ch34x_init(version: u8, baud: u32) -> Vec<ControlRequest> {
    use ch34x::*;
    let (mut reg, _) = ch34x_divisor(baud).unwrap_or((0, 0));
    if version > 0x27 {
        reg |= NO_BUFFERING;
    }
    let dtr_rts_on = !(1u16 << 5 | 1 << 6);
    vec![
        ControlRequest::out(REQTYPE_OUT, SERIAL_INIT, 0, 0, Vec::new()),
        ControlRequest::out(REQTYPE_OUT, WRITE_REG, REG_PRESCALER_DIVISOR, reg, Vec::new()),
        ControlRequest::out(REQTYPE_OUT, WRITE_REG, REG_LCR, LCR_8N1, Vec::new()),
        ControlRequest::out(REQTYPE_OUT, MODEM_CTRL, dtr_rts_on, 0, Vec::new()),
    ]
}

/// Android shows one "allow access" dialog at a time, and a second request while one is
/// up is not shown. With the VESC and the lidar plugged into one hub, their threads take
/// turns: a role may ask when no other holds the gate; the holder keeps it until it is
/// answered (access allowed, the device unplugged: [`DialogGate::done`]) or for
/// [`DialogGate::HOLD`] (refused, or left unanswered: the other gets its turn).
#[derive(Debug, Default)]
pub struct DialogGate {
    holder: Option<(Role, Instant)>,
}

impl DialogGate {
    /// How long one dialog keeps the others waiting.
    pub const HOLD: Duration = Duration::from_secs(30);

    /// Nobody asking (for a static).
    pub const fn new() -> DialogGate {
        DialogGate { holder: None }
    }

    /// Whether `role` may show its dialog now; if so it holds the gate from `now`.
    pub fn try_ask(&mut self, role: Role, now: Instant) -> bool {
        if let GateView::Other(_) = self.view(role, now) {
            return false;
        }
        self.holder = Some((role, now));
        true
    }

    /// The gate as `role` sees it at `now`: a holder whose [`DialogGate::HOLD`] is over
    /// holds it no longer.
    pub fn view(&self, role: Role, now: Instant) -> GateView {
        match self.holder {
            Some((r, since)) if now.saturating_duration_since(since) < Self::HOLD => {
                if r == role {
                    GateView::Mine
                } else {
                    GateView::Other(r)
                }
            }
            _ => GateView::Free,
        }
    }

    /// `role`'s dialog is over (allowed, or its device is gone).
    pub fn done(&mut self, role: Role) {
        if self.holder.is_some_and(|(r, _)| r == role) {
            self.holder = None;
        }
    }
}

/// The [`DialogGate`] as one role sees it at one moment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GateView {
    /// No dialog is held: nobody asked, it was answered, or its [`DialogGate::HOLD`] is over.
    Free,
    /// This role's own dialog, shown less than [`DialogGate::HOLD`] ago.
    Mine,
    /// Another role's dialog, shown less than [`DialogGate::HOLD`] ago: this one waits.
    Other(Role),
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::jni::usb_desc::{find_cdc, interfaces_to_claim, CdcPorts};

    fn listed(name: &str, vendor: u16, product: u16) -> Listed {
        Listed { name: name.into(), vendor, product }
    }

    #[test]
    fn devices_are_told_apart_by_their_ids() {
        assert_eq!(identify(0x0483, 0x5740), Some((Role::Vesc, Chip::CdcAcm)));
        assert_eq!(identify(0x10c4, 0xea60), Some((Role::Lidar, Chip::Cp210x)));
        assert_eq!(identify(0x1a86, 0x7523), Some((Role::Lidar, Chip::Ch34x)));
        assert_eq!(identify(0x1a86, 0x5523), Some((Role::Lidar, Chip::Ch34x)));
        assert_eq!(identify(0x1a86, 0x55d4), Some((Role::Lidar, Chip::CdcAcm)));
        // A keyboard, a hub, an FTDI cable: not the app's.
        assert_eq!(identify(0x046d, 0xc31c), None);
        assert_eq!(identify(0x05e3, 0x0610), None);
        assert_eq!(identify(0x0403, 0x6001), None);
        assert_eq!(VESC_ID, (KNOWN[0].0, KNOWN[0].1));
    }

    #[test]
    fn one_device_per_role_on_a_hub() {
        let hub = [
            listed("/dev/bus/usb/001/007", 0x10c4, 0xea60),
            listed("/dev/bus/usb/001/002", 0x05e3, 0x0610),
            listed("/dev/bus/usb/001/004", 0x0483, 0x5740),
            listed("/dev/bus/usb/001/005", 0x1a86, 0x7523),
            listed("/dev/bus/usb/001/003", 0x046d, 0xc31c),
        ];
        // Two lidars: the first by name, every time.
        assert_eq!(pick(&hub, Role::Lidar), Some((3, Chip::Ch34x)));
        assert_eq!(pick(&hub, Role::Vesc), Some((2, Chip::CdcAcm)));
        // The CH340 unplugged: the CP2102.
        let fewer: Vec<_> = hub.iter().filter(|d| d.product != 0x7523).cloned().collect();
        assert_eq!(pick(&fewer, Role::Lidar), Some((0, Chip::Cp210x)));
        // Nothing of either.
        assert_eq!(pick(&hub[1..2], Role::Vesc), None);
        assert_eq!(pick(&[], Role::Lidar), None);
    }

    #[test]
    fn cp210x_requests() {
        let r = cp210x_init(0, 230_400);
        let short: Vec<_> = r.iter().map(|r| (r.request_type, r.request, r.value, r.index)).collect();
        assert_eq!(short, [(0x41, 0x00, 1, 0), (0x41, 0x03, 0x0800, 0), (0x41, 0x1e, 0, 0), (0x41, 0x07, 0x0303, 0), (0x41, 0x12, 0x000f, 0)]);
        // 230400 = 0x00038400, little-endian.
        assert_eq!(r[2].data, [0x00, 0x84, 0x03, 0x00]);
        assert!(r.iter().all(|r| !r.is_in() && r.length == 0));
        assert!(r.iter().enumerate().all(|(i, r)| i == 2 || r.data.is_empty()));
        // A second interface (CP2105's second port) is in wIndex.
        assert!(cp210x_init(1, 115_200).iter().all(|r| r.index == 1));
        assert_eq!(cp210x_init(1, 115_200)[2].data, [0x00, 0xc2, 0x01, 0x00]);
    }

    #[test]
    fn ch34x_rates() {
        // The LD06's 230400: 48 MHz / 8 / 26 (230769, 0.2 % fast: the UART takes ±2 %).
        assert_eq!(ch34x_divisor(230_400), Some((0xe603, 230_769)));
        assert_eq!(ch34x_divisor(115_200), Some((0xcc03, 115_384)));
        assert_eq!(ch34x_divisor(9_600), Some((0xb202, 9_615)));
        // Exact ones.
        assert_eq!(ch34x_divisor(921_600).map(|d| d.1), Some(923_076));
        assert_eq!(ch34x_divisor(2_000_000), Some((0xfd03, 2_000_000)));
        assert_eq!(ch34x_divisor(0), None);
        // Every common rate within 2 %, every register a valid one.
        for baud in [300, 1200, 2400, 4800, 9600, 19_200, 38_400, 57_600, 115_200, 230_400, 460_800, 921_600, 1_500_000, 3_000_000] {
            let (reg, rate) = ch34x_divisor(baud).unwrap();
            let (div, ps, fact) = (256 - (reg >> 8) as u32, (reg & 3) as u32, ((reg >> 2) & 1) as u32);
            assert!((2..=255).contains(&div) && (fact == 0 || div >= 9), "{baud}: {reg:#06x}");
            assert_eq!(ch34x::CLOCK / (1 << (12 - 3 * ps - fact)) / div, rate, "{baud}");
            assert!((rate as f64 / baud as f64 - 1.0).abs() < 0.02, "{baud}: {rate}");
        }
    }

    #[test]
    fn ch34x_requests() {
        let v = ch34x_version_request();
        assert_eq!((v.request_type, v.request, v.length, v.is_in()), (0xc0, 0x5f, 2, true));
        let r = ch34x_init(0x30, 230_400);
        let short: Vec<_> = r.iter().map(|r| (r.request_type, r.request, r.value, r.index)).collect();
        assert_eq!(short, [(0x40, 0xa1, 0, 0), (0x40, 0x9a, 0x1312, 0xe683), (0x40, 0x9a, 0x2518, 0x00c3), (0x40, 0xa4, 0xff9f, 0)]);
        // An old chip (0x27 and before) has no "send at once" bit.
        assert_eq!(ch34x_init(0x27, 230_400)[1].index, 0xe603);
        assert!(r.iter().all(|r| !r.is_in() && r.data.is_empty()));
    }

    /// A CP2102 as the LD06's adapter presents it: one vendor interface, bulk OUT 0x01
    /// and IN 0x81 of 64 bytes.
    const CP2102: &[u8] = &[
        0x12, 0x01, 0x10, 0x01, 0x00, 0x00, 0x00, 0x40, 0xc4, 0x10, 0x60, 0xea, 0x00, 0x01, 0x01, 0x02, 0x03, 0x01, //
        0x09, 0x02, 0x20, 0x00, 0x01, 0x01, 0x00, 0x80, 0x32, //
        0x09, 0x04, 0x00, 0x00, 0x02, 0xff, 0x00, 0x00, 0x02, //
        0x07, 0x05, 0x81, 0x02, 0x40, 0x00, 0x00, //
        0x07, 0x05, 0x01, 0x02, 0x40, 0x00, 0x00,
    ];

    /// A CH340: one vendor interface, bulk IN 0x82 and OUT 0x02 of 32 bytes, an interrupt
    /// IN 0x81.
    const CH340: &[u8] = &[
        0x12, 0x01, 0x10, 0x01, 0xff, 0x00, 0x00, 0x08, 0x86, 0x1a, 0x23, 0x75, 0x64, 0x02, 0x00, 0x02, 0x00, 0x01, //
        0x09, 0x02, 0x27, 0x00, 0x01, 0x01, 0x00, 0x80, 0x31, //
        0x09, 0x04, 0x00, 0x00, 0x03, 0xff, 0x01, 0x02, 0x00, //
        0x07, 0x05, 0x82, 0x02, 0x20, 0x00, 0x00, //
        0x07, 0x05, 0x02, 0x02, 0x20, 0x00, 0x00, //
        0x07, 0x05, 0x81, 0x03, 0x08, 0x00, 0x01,
    ];

    #[test]
    fn the_adapters_descriptors() {
        let cp = find_cdc(CP2102).unwrap();
        assert_eq!(cp, CdcPorts { comm: None, data: 0, ep_in: 0x81, ep_out: 0x01, in_packet: 64 });
        assert_eq!(interfaces_to_claim(&cp), [0]);
        let ch = find_cdc(CH340).unwrap();
        assert_eq!(ch, CdcPorts { comm: None, data: 0, ep_in: 0x82, ep_out: 0x02, in_packet: 32 });
        assert_eq!(interfaces_to_claim(&ch), [0]);
        // Their ids, as the device descriptors have them (bytes 8-11).
        for (raw, chip) in [(CP2102, Chip::Cp210x), (CH340, Chip::Ch34x)] {
            let (v, p) = (u16::from_le_bytes([raw[8], raw[9]]), u16::from_le_bytes([raw[10], raw[11]]));
            assert_eq!(identify(v, p), Some((Role::Lidar, chip)));
        }
    }

    #[test]
    fn one_dialog_at_a_time() {
        let t0 = Instant::now();
        let at = |s: u64| t0 + Duration::from_secs(s);
        let mut g = DialogGate::default();
        assert_eq!(g.view(Role::Vesc, at(0)), GateView::Free);
        assert!(g.try_ask(Role::Vesc, at(0)));
        assert_eq!(g.view(Role::Vesc, at(0)), GateView::Mine);
        assert_eq!(g.view(Role::Lidar, at(0)), GateView::Other(Role::Vesc));
        // The lidar waits while the VESC's dialog is up; the VESC may ask again.
        assert!(!g.try_ask(Role::Lidar, at(1)));
        assert!(g.try_ask(Role::Vesc, at(2)));
        // Answered: the lidar's turn.
        g.done(Role::Vesc);
        assert_eq!(g.view(Role::Lidar, at(3)), GateView::Free);
        assert!(g.try_ask(Role::Lidar, at(3)));
        // Done by the other does not release it.
        g.done(Role::Vesc);
        assert_eq!(g.view(Role::Vesc, at(4)), GateView::Other(Role::Lidar));
        // Left unanswered: after HOLD the VESC gets its turn.
        assert!(!g.try_ask(Role::Vesc, at(32)));
        assert_eq!(g.view(Role::Vesc, at(33)), GateView::Free);
        assert_eq!(g.view(Role::Lidar, at(33)), GateView::Free, "the lidar's own hold is over too");
        assert!(g.try_ask(Role::Vesc, at(33)));
        assert!(!g.try_ask(Role::Lidar, at(34)));
        assert_eq!(g.view(Role::Lidar, at(34)), GateView::Other(Role::Vesc));
    }
}
