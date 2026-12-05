//! VESC serial protocol (the framing used by VESC Tool and `bldc` firmware over USB CDC).
//!
//! Frame: `0x02 <len u8>` (or `0x03 <len u16 BE>` for payloads over 255 bytes), the
//! payload, CRC-16/XMODEM of the payload (big-endian), then `0x03`. The first payload byte
//! is the command ID; all integers are big-endian.

/// Command IDs (`COMM_PACKET_ID` in the VESC firmware's `datatypes.h`).
pub mod comm {
    pub const FW_VERSION: u8 = 0;
    pub const GET_VALUES: u8 = 4;
    pub const SET_DUTY: u8 = 5;
    pub const SET_CURRENT: u8 = 6;
    pub const SET_CURRENT_BRAKE: u8 = 7;
    pub const SET_RPM: u8 = 8;
    pub const SET_POS: u8 = 9;
    pub const SET_SERVO_POS: u8 = 12;
    pub const ALIVE: u8 = 30;
}

/// CRC-16/XMODEM (poly 0x1021, init 0), as used by the VESC.
pub fn crc16(data: &[u8]) -> u16 {
    let mut crc: u16 = 0;
    for &b in data {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 { (crc << 1) ^ 0x1021 } else { crc << 1 };
        }
    }
    crc
}

/// Wrap a payload in a frame.
pub fn encode(payload: &[u8]) -> Vec<u8> {
    let mut f = Vec::with_capacity(payload.len() + 6);
    if payload.len() <= 255 {
        f.push(0x02);
        f.push(payload.len() as u8);
    } else {
        f.push(0x03);
        f.extend_from_slice(&(payload.len() as u16).to_be_bytes());
    }
    f.extend_from_slice(payload);
    f.extend_from_slice(&crc16(payload).to_be_bytes());
    f.push(0x03);
    f
}

/// A command to send to the VESC.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Command {
    /// Duty cycle, -1.0..=1.0.
    SetDuty(f64),
    /// Motor current in amps (negative = reverse).
    SetCurrent(f64),
    /// Braking current in amps.
    SetCurrentBrake(f64),
    /// Electrical RPM.
    SetRpm(f64),
    /// Position in degrees.
    SetPos(f64),
    /// Servo position, 0.0..=1.0 (0.5 = centre).
    SetServoPos(f64),
    GetValues,
    FwVersion,
    /// Keep-alive: resets the firmware's command timeout.
    Alive,
}

fn scaled_i32(cmd: u8, v: f64, scale: f64) -> Vec<u8> {
    let mut p = vec![cmd];
    p.extend_from_slice(&((v * scale).round() as i32).to_be_bytes());
    p
}

impl Command {
    pub fn payload(&self) -> Vec<u8> {
        match *self {
            Command::SetDuty(d) => scaled_i32(comm::SET_DUTY, d.clamp(-1.0, 1.0), 100_000.0),
            Command::SetCurrent(a) => scaled_i32(comm::SET_CURRENT, a, 1000.0),
            Command::SetCurrentBrake(a) => scaled_i32(comm::SET_CURRENT_BRAKE, a, 1000.0),
            Command::SetRpm(r) => scaled_i32(comm::SET_RPM, r, 1.0),
            Command::SetPos(p) => scaled_i32(comm::SET_POS, p, 1_000_000.0),
            Command::SetServoPos(s) => {
                let mut p = vec![comm::SET_SERVO_POS];
                p.extend_from_slice(&((s.clamp(0.0, 1.0) * 1000.0).round() as i16).to_be_bytes());
                p
            }
            Command::GetValues => vec![comm::GET_VALUES],
            Command::FwVersion => vec![comm::FW_VERSION],
            Command::Alive => vec![comm::ALIVE],
        }
    }

    pub fn frame(&self) -> Vec<u8> {
        encode(&self.payload())
    }
}

/// The command that stops the car: a speed set-point of zero. While the set-point is below
/// the firmware's minimum ERPM (`s_pid_min_erpm`, 900 by default) the firmware brakes with
/// the motor phases shorted. `SetCurrent(0.0)` is not a stop: it releases the motor and
/// the car coasts.
pub const STOP: Command = Command::SetRpm(0.0);

/// The motor command for a speed set-point in electrical RPM, limited to `±max_erpm`.
/// A set-point that is not a number or not finite stops the car: it comes from a fault
/// upstream, and clamping infinity would mean full speed.
pub fn speed_command(erpm: f64, max_erpm: f64) -> Command {
    let max = max_erpm.abs();
    if !erpm.is_finite() || max.is_nan() {
        return STOP;
    }
    Command::SetRpm(erpm.clamp(-max, max))
}

/// A servo position within the configured limits (taken in either order) and within the
/// 0..=1 the firmware accepts. `None` for a position that is not finite, which must not be
/// sent: `SetServoPos(NaN)` would encode as 0.0, full lock.
pub fn servo_position(position: f64, limit_a: f64, limit_b: f64) -> Option<f64> {
    if !position.is_finite() {
        return None;
    }
    // `f64::min`/`max` ignore a NaN operand, so only two NaN limits leave none.
    let (lo, hi) = (limit_a.min(limit_b), limit_a.max(limit_b));
    let p = if lo.is_nan() { position } else { position.clamp(lo, hi) };
    Some(p.clamp(0.0, 1.0))
}

/// Incremental frame decoder. Feed it bytes as they arrive; it returns complete payloads
/// and resynchronises after garbage or CRC errors.
#[derive(Debug, Default)]
pub struct Decoder {
    buf: Vec<u8>,
    pub crc_errors: u64,
}

const MAX_PAYLOAD: usize = 4096;

enum Frame {
    /// A valid frame: payload range and total frame length.
    Valid(std::ops::Range<usize>, usize),
    Incomplete,
    Invalid,
}

fn try_frame(buf: &[u8]) -> Frame {
    let (hdr, len) = match buf {
        [0x02, l, ..] => (2, *l as usize),
        [0x03, h, l, ..] => (3, u16::from_be_bytes([*h, *l]) as usize),
        [0x02] | [0x03] | [0x03, _] => return Frame::Incomplete,
        _ => return Frame::Invalid,
    };
    if len == 0 || len > MAX_PAYLOAD {
        return Frame::Invalid;
    }
    let total = hdr + len + 3;
    if buf.len() < total {
        return Frame::Incomplete;
    }
    let crc = u16::from_be_bytes([buf[hdr + len], buf[hdr + len + 1]]);
    if buf[total - 1] == 0x03 && crc16(&buf[hdr..hdr + len]) == crc {
        Frame::Valid(hdr..hdr + len, total)
    } else {
        Frame::Invalid
    }
}

impl Decoder {
    pub fn push(&mut self, bytes: &[u8]) -> Vec<Vec<u8>> {
        self.buf.extend_from_slice(bytes);
        let mut out = Vec::new();
        loop {
            // Drop bytes until a possible start byte.
            match self.buf.iter().position(|&b| b == 0x02 || b == 0x03) {
                Some(0) => {}
                Some(n) => {
                    self.buf.drain(..n);
                }
                None => {
                    self.buf.clear();
                    break;
                }
            }
            match try_frame(&self.buf) {
                Frame::Valid(range, total) => {
                    out.push(self.buf[range].to_vec());
                    self.buf.drain(..total);
                }
                Frame::Invalid => {
                    self.crc_errors += 1;
                    self.buf.remove(0);
                }
                Frame::Incomplete => {
                    // The start byte may be noise that claims a long length. If a complete,
                    // valid frame starts later in the buffer, skip to it instead of waiting.
                    let later = (1..self.buf.len()).find(|&j| {
                        matches!(self.buf[j], 0x02 | 0x03)
                            && matches!(try_frame(&self.buf[j..]), Frame::Valid(..))
                    });
                    match later {
                        Some(j) => {
                            self.buf.drain(..j);
                        }
                        None => {
                            if self.buf.len() > 2 * MAX_PAYLOAD {
                                self.buf.clear();
                            }
                            break;
                        }
                    }
                }
            }
        }
        out
    }
}

/// Telemetry from `COMM_GET_VALUES`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Values {
    pub temp_fet: f64,
    pub temp_motor: f64,
    pub current_motor: f64,
    pub current_input: f64,
    pub current_id: f64,
    pub current_iq: f64,
    pub duty_cycle: f64,
    pub erpm: f64,
    pub voltage_input: f64,
    pub amp_hours: f64,
    pub amp_hours_charged: f64,
    pub watt_hours: f64,
    pub watt_hours_charged: f64,
    pub tachometer: i32,
    pub tachometer_abs: i32,
    pub fault_code: u8,
}

struct Reader<'a> {
    b: &'a [u8],
    i: usize,
}

impl Reader<'_> {
    fn take<const N: usize>(&mut self) -> Option<[u8; N]> {
        let s = self.b.get(self.i..self.i + N)?;
        self.i += N;
        s.try_into().ok()
    }
    fn i16(&mut self, scale: f64) -> Option<f64> {
        Some(i16::from_be_bytes(self.take()?) as f64 / scale)
    }
    fn i32(&mut self, scale: f64) -> Option<f64> {
        Some(i32::from_be_bytes(self.take()?) as f64 / scale)
    }
}

impl Values {
    /// Parse a `COMM_GET_VALUES` reply payload (including the command byte).
    pub fn parse(payload: &[u8]) -> Option<Values> {
        if payload.first() != Some(&comm::GET_VALUES) {
            return None;
        }
        let mut r = Reader { b: payload, i: 1 };
        Some(Values {
            temp_fet: r.i16(10.0)?,
            temp_motor: r.i16(10.0)?,
            current_motor: r.i32(100.0)?,
            current_input: r.i32(100.0)?,
            current_id: r.i32(100.0)?,
            current_iq: r.i32(100.0)?,
            duty_cycle: r.i16(1000.0)?,
            erpm: r.i32(1.0)?,
            voltage_input: r.i16(10.0)?,
            amp_hours: r.i32(10_000.0)?,
            amp_hours_charged: r.i32(10_000.0)?,
            watt_hours: r.i32(10_000.0)?,
            watt_hours_charged: r.i32(10_000.0)?,
            tachometer: i32::from_be_bytes(r.take()?),
            tachometer_abs: i32::from_be_bytes(r.take()?),
            fault_code: r.take::<1>()?[0],
        })
    }
}

/// Reply to `COMM_FW_VERSION`.
#[derive(Debug, Clone, PartialEq)]
pub struct FwVersion {
    pub major: u8,
    pub minor: u8,
    pub hw_name: String,
}

impl FwVersion {
    pub fn parse(payload: &[u8]) -> Option<FwVersion> {
        if payload.first() != Some(&comm::FW_VERSION) || payload.len() < 3 {
            return None;
        }
        let rest = &payload[3..];
        let end = rest.iter().position(|&b| b == 0).unwrap_or(rest.len());
        Some(FwVersion {
            major: payload[1],
            minor: payload[2],
            hw_name: String::from_utf8_lossy(&rest[..end]).into_owned(),
        })
    }
}

// What the VESC's side of the link does: read commands and answer with telemetry. Used by
// emulated VESCs (the robocar_core tests drive the real driver against one).

impl Command {
    /// The command in a payload the VESC received; None for anything else (or too short).
    pub fn parse(payload: &[u8]) -> Option<Command> {
        let (&id, rest) = payload.split_first()?;
        let i32_at = |scale: f64| rest.get(..4).map(|b| i32::from_be_bytes(b.try_into().unwrap()) as f64 / scale);
        Some(match id {
            comm::SET_DUTY => Command::SetDuty(i32_at(100_000.0)?),
            comm::SET_CURRENT => Command::SetCurrent(i32_at(1000.0)?),
            comm::SET_CURRENT_BRAKE => Command::SetCurrentBrake(i32_at(1000.0)?),
            comm::SET_RPM => Command::SetRpm(i32_at(1.0)?),
            comm::SET_POS => Command::SetPos(i32_at(1_000_000.0)?),
            comm::SET_SERVO_POS => Command::SetServoPos(i16::from_be_bytes(rest.get(..2)?.try_into().unwrap()) as f64 / 1000.0),
            comm::GET_VALUES => Command::GetValues,
            comm::FW_VERSION => Command::FwVersion,
            comm::ALIVE => Command::Alive,
            _ => return None,
        })
    }
}

impl Values {
    /// The `COMM_GET_VALUES` reply payload for these values (what `parse` reads).
    pub fn payload(&self) -> Vec<u8> {
        let mut p = vec![comm::GET_VALUES];
        let i16s = |p: &mut Vec<u8>, v: f64, scale: f64| p.extend_from_slice(&((v * scale).round() as i16).to_be_bytes());
        let i32s = |p: &mut Vec<u8>, v: f64, scale: f64| p.extend_from_slice(&((v * scale).round() as i32).to_be_bytes());
        i16s(&mut p, self.temp_fet, 10.0);
        i16s(&mut p, self.temp_motor, 10.0);
        for v in [self.current_motor, self.current_input, self.current_id, self.current_iq] {
            i32s(&mut p, v, 100.0);
        }
        i16s(&mut p, self.duty_cycle, 1000.0);
        i32s(&mut p, self.erpm, 1.0);
        i16s(&mut p, self.voltage_input, 10.0);
        for v in [self.amp_hours, self.amp_hours_charged, self.watt_hours, self.watt_hours_charged] {
            i32s(&mut p, v, 10_000.0);
        }
        p.extend_from_slice(&self.tachometer.to_be_bytes());
        p.extend_from_slice(&self.tachometer_abs.to_be_bytes());
        p.push(self.fault_code);
        p
    }
}

impl FwVersion {
    /// The `COMM_FW_VERSION` reply payload.
    pub fn payload(&self) -> Vec<u8> {
        let mut p = vec![comm::FW_VERSION, self.major, self.minor];
        p.extend_from_slice(self.hw_name.as_bytes());
        p.push(0);
        p
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_check_value() {
        assert_eq!(crc16(b"123456789"), 0x31C3);
    }

    #[test]
    fn encodes_commands() {
        // COMM_SET_RPM 1000: 05 bytes payload.
        let f = Command::SetRpm(1000.0).frame();
        assert_eq!(&f[..7], &[0x02, 0x05, 0x08, 0x00, 0x00, 0x03, 0xE8]);
        assert_eq!(*f.last().unwrap(), 0x03);
        assert_eq!(Command::SetServoPos(0.5).payload(), vec![12, 0x01, 0xF4]);
        assert_eq!(Command::SetServoPos(2.0).payload(), vec![12, 0x03, 0xE8]);
        assert_eq!(Command::SetCurrent(-1.5).payload(), [&[6u8][..], &(-1500i32).to_be_bytes()].concat());
        assert_eq!(Command::SetDuty(0.25).payload(), [&[5u8][..], &25_000i32.to_be_bytes()].concat());
    }

    fn values_payload() -> Vec<u8> {
        let mut p = vec![comm::GET_VALUES];
        p.extend_from_slice(&253i16.to_be_bytes()); // 25.3 C
        p.extend_from_slice(&300i16.to_be_bytes());
        p.extend_from_slice(&1234i32.to_be_bytes()); // 12.34 A
        p.extend_from_slice(&(-50i32).to_be_bytes());
        p.extend_from_slice(&0i32.to_be_bytes());
        p.extend_from_slice(&0i32.to_be_bytes());
        p.extend_from_slice(&(-125i16).to_be_bytes()); // -0.125
        p.extend_from_slice(&(-4000i32).to_be_bytes());
        p.extend_from_slice(&168i16.to_be_bytes()); // 16.8 V
        for v in [5000i32, 100, 70000, 0] {
            p.extend_from_slice(&v.to_be_bytes());
        }
        p.extend_from_slice(&(-42i32).to_be_bytes());
        p.extend_from_slice(&4242i32.to_be_bytes());
        p.push(0);
        p.extend_from_slice(&[0u8; 20]); // newer firmware appends more fields
        p
    }

    #[test]
    fn parses_values() {
        let v = Values::parse(&values_payload()).unwrap();
        assert_eq!(v.temp_fet, 25.3);
        assert_eq!(v.current_motor, 12.34);
        assert_eq!(v.duty_cycle, -0.125);
        assert_eq!(v.erpm, -4000.0);
        assert_eq!(v.voltage_input, 16.8);
        assert_eq!(v.amp_hours, 0.5);
        assert_eq!(v.watt_hours, 7.0);
        assert_eq!((v.tachometer, v.tachometer_abs, v.fault_code), (-42, 4242, 0));
        assert!(Values::parse(&values_payload()[..20]).is_none());
    }

    #[test]
    fn decoder_resyncs_and_splits() {
        let a = encode(&values_payload());
        let b = encode(&[comm::FW_VERSION, 6, 5, b'6', b'0', 0, 1, 2]);
        let mut stream = vec![0xFF, 0x02, 0x99, 0x03]; // garbage, incl. a fake start byte
        stream.extend(&a);
        stream.extend(&b);
        let mut d = Decoder::default();
        let mut got = Vec::new();
        for chunk in stream.chunks(7) {
            got.extend(d.push(chunk));
        }
        assert_eq!(got.len(), 2);
        assert!(Values::parse(&got[0]).is_some());
        let fw = FwVersion::parse(&got[1]).unwrap();
        assert_eq!((fw.major, fw.minor, fw.hw_name.as_str()), (6, 5, "60"));
    }

    /// A frame with a bad CRC, one with the wrong end byte, one cut off by the next and one
    /// claiming a payload longer than any: each is counted and skipped, and the good frames
    /// between them come through. The fault code is read (the last field), and a reply one
    /// byte short of it is no reply.
    #[test]
    fn damaged_frames_are_counted_and_skipped() {
        let mut p = values_payload();
        let fault = p.len() - 21;
        p[fault] = 4; // FAULT_CODE_ABS_OVER_CURRENT
        let good = encode(&p);
        let mut bad_crc = good.clone();
        let n = bad_crc.len();
        bad_crc[n - 3] ^= 0x01;
        let mut bad_end = good.clone();
        bad_end[n - 1] = 0x04;
        let cut = good[..n / 2].to_vec();
        let too_long = vec![0x03, 0xFF, 0xFF, 0x00, 0x00];
        let mut d = Decoder::default();
        let mut got = Vec::new();
        for part in [&bad_crc, &good, &bad_end, &good, &cut, &good, &too_long, &good] {
            got.extend(d.push(part));
        }
        assert_eq!(got.len(), 4, "{got:?}");
        for g in &got {
            assert_eq!(Values::parse(g).unwrap().fault_code, 4);
        }
        assert!(d.crc_errors >= 3, "{}", d.crc_errors);
        assert!(Values::parse(&p[..p.len() - 21]).is_none());
        assert!(Values::parse(&p[..p.len() - 20]).is_some());
    }

    #[test]
    fn long_frames_use_16_bit_length() {
        let payload = vec![0x2a; 300];
        let f = encode(&payload);
        assert_eq!(&f[..3], &[0x03, 0x01, 0x2C]);
        assert_eq!(Decoder::default().push(&f), vec![payload]);
    }

    #[test]
    fn fuzz_never_panics_and_resyncs() {
        use crate::fuzz::XorShift;
        let mut rng = XorShift(0x7665_7363_0203_0001);
        // Start bytes, the terminator and small lengths come up often.
        let alphabet: &[u8] = &[0x02, 0x02, 0x03, 0x03, 0x00, 0x01, 0x04, 0x05, 0x10, 0x3A, 0xFF];
        let good = encode(&values_payload());
        let mut d = Decoder::default();
        for round in 0..3000 {
            let len = rng.below(600);
            let mut data = rng.bytes(len, if round % 2 == 0 { None } else { Some(alphabet) });
            // A real frame, sometimes with one byte damaged or cut short.
            let mut f = good.clone();
            match rng.below(4) {
                0 => {
                    let i = rng.below(f.len());
                    f[i] ^= 1 << rng.below(8);
                }
                1 => f.truncate(rng.below(f.len())),
                _ => {}
            }
            data.extend(f);
            for chunk in rng.chunks(&data, 64) {
                for payload in d.push(chunk) {
                    assert!(!payload.is_empty() && payload.len() <= MAX_PAYLOAD);
                    let _ = Values::parse(&payload);
                    let _ = FwVersion::parse(&payload);
                }
                assert!(d.buf.len() <= 2 * MAX_PAYLOAD + 64, "buffer grows: {}", d.buf.len());
            }
            // The reply parsers take any payload, of any length.
            let cut = rng.below(data.len() + 1);
            let _ = Values::parse(&data[..cut]);
            let _ = FwVersion::parse(&data[..cut]);
            let mut values = vec![comm::GET_VALUES];
            values.extend(&data[..cut.min(80)]);
            let _ = Values::parse(&values);
        }
        // After any garbage, two intact frames get the decoder back in step: the first
        // may be swallowed by a false start that claims a long payload.
        let mut got = d.push(&good);
        got.extend(d.push(&good));
        assert!(got.iter().any(|p| Values::parse(p).is_some()));
    }

    #[test]
    fn commands_with_absurd_values_encode() {
        for v in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 1e300, -1e300, 0.0, -0.0] {
            for c in [
                Command::SetDuty(v),
                Command::SetCurrent(v),
                Command::SetCurrentBrake(v),
                Command::SetRpm(v),
                Command::SetPos(v),
                Command::SetServoPos(v),
            ] {
                let f = c.frame();
                assert_eq!(Decoder::default().push(&f), vec![c.payload()]);
            }
        }
        // Rust's float-to-int casts saturate and turn NaN into 0.
        assert_eq!(Command::SetRpm(f64::NAN).payload(), vec![comm::SET_RPM, 0, 0, 0, 0]);
        assert_eq!(Command::SetRpm(1e300).payload(), [&[comm::SET_RPM][..], &i32::MAX.to_be_bytes()].concat());
    }

    #[test]
    fn stop_is_a_zero_speed_set_point_not_zero_current() {
        // COMM_SET_CURRENT 0 releases the motor (the car coasts); COMM_SET_RPM 0 brakes.
        assert_eq!(STOP.payload(), vec![comm::SET_RPM, 0, 0, 0, 0]);
        assert_ne!(STOP.payload()[0], comm::SET_CURRENT);
    }

    #[test]
    fn speed_command_limits_and_stops_on_garbage() {
        assert_eq!(speed_command(5000.0, 20000.0), Command::SetRpm(5000.0));
        assert_eq!(speed_command(50000.0, 20000.0), Command::SetRpm(20000.0));
        assert_eq!(speed_command(-50000.0, 20000.0), Command::SetRpm(-20000.0));
        // A negative limit is a magnitude.
        assert_eq!(speed_command(50000.0, -20000.0), Command::SetRpm(20000.0));
        assert_eq!(speed_command(0.0, 20000.0), STOP);
        // Infinity must not become full speed, and nothing here may panic.
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(speed_command(bad, 20000.0), STOP);
            assert_eq!(speed_command(5000.0, f64::NAN), STOP);
            assert_eq!(speed_command(bad, bad), STOP);
        }
        assert_eq!(speed_command(5000.0, f64::INFINITY), Command::SetRpm(5000.0));
    }

    #[test]
    fn servo_position_respects_limits_in_either_order() {
        assert_eq!(servo_position(0.5, 0.15, 0.85), Some(0.5));
        assert_eq!(servo_position(0.0, 0.15, 0.85), Some(0.15));
        assert_eq!(servo_position(1.0, 0.15, 0.85), Some(0.85));
        // Limits the wrong way round used to panic in `f64::clamp`.
        assert_eq!(servo_position(0.0, 0.85, 0.15), Some(0.15));
        assert_eq!(servo_position(1.0, 0.85, 0.15), Some(0.85));
        // Never outside what the firmware accepts.
        assert_eq!(servo_position(7.0, -3.0, 9.0), Some(1.0));
        assert_eq!(servo_position(-7.0, -3.0, 9.0), Some(0.0));
        // A position that is not a number is not sent at all (it would encode as full lock).
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(servo_position(bad, 0.15, 0.85), None);
        }
        // NaN limits must not panic.
        assert_eq!(servo_position(0.5, f64::NAN, f64::NAN), Some(0.5));
        assert_eq!(servo_position(0.5, f64::NAN, 0.85), Some(0.85));
        let mut rng = crate::fuzz::XorShift(0x5EED_0005);
        for _ in 0..20_000 {
            let f = |r: &mut crate::fuzz::XorShift| f64::from_bits(r.next());
            let (x, a, b) = (f(&mut rng), f(&mut rng), f(&mut rng));
            if let Some(p) = servo_position(x, a, b) {
                assert!((0.0..=1.0).contains(&p), "{x} {a} {b} -> {p}");
            }
            if let Command::SetRpm(r) = speed_command(x, a) {
                assert!(r.is_finite(), "{x} {a} -> {r}");
            }
        }
    }

    #[test]
    fn the_vesc_side_reads_what_the_driver_writes() {
        for c in [Command::SetRpm(-4000.0), Command::SetServoPos(0.53), Command::SetCurrent(-1.5), Command::SetDuty(0.25), Command::GetValues, Command::FwVersion, Command::Alive] {
            assert_eq!(Command::parse(&c.payload()), Some(c));
        }
        assert_eq!(Command::parse(&[comm::SET_RPM, 0, 0]), None);
        assert_eq!(Command::parse(&[]), None);
        let v = Values::parse(&values_payload()).unwrap();
        assert_eq!(Values::parse(&v.payload()), Some(v));
        let fw = FwVersion { major: 6, minor: 2, hw_name: "60".into() };
        assert_eq!(FwVersion::parse(&fw.payload()), Some(fw));
    }
}
