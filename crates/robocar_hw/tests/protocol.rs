//! The VESC protocol against the firmware's documented layout (TEST-NAV), built here byte
//! by byte without the crate's encoder: `bldc`'s `packet.c` (start byte 2 with an 8-bit
//! length, 3 with a 16-bit one, the payload, CRC-16/XMODEM big-endian, end byte 3) and
//! `commands.c` (`buffer_append_int32(value × scale)` / `buffer_get_float16/32`).

use robocar_hw::vesc::{self, comm, Command, Decoder, FwVersion, Values};

struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Rng {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    fn next(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    fn range(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * ((self.next() >> 11) as f64 / (1u64 << 53) as f64)
    }
    fn byte(&mut self) -> u8 {
        (self.next() >> 56) as u8
    }
}

/// CRC-16/XMODEM by its 256-entry table (as `crc.c` in the firmware computes it), not by
/// the bit loop of the crate.
fn crc_table() -> [u16; 256] {
    let mut t = [0u16; 256];
    for (i, e) in t.iter_mut().enumerate() {
        let mut c = (i as u16) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 { (c << 1) ^ 0x1021 } else { c << 1 };
        }
        *e = c;
    }
    t
}

fn crc_by_table(t: &[u16; 256], data: &[u8]) -> u16 {
    data.iter().fold(0u16, |crc, &b| t[((crc >> 8) as u8 ^ b) as usize] ^ (crc << 8))
}

/// `packet.c`'s frame.
fn firmware_frame(t: &[u16; 256], payload: &[u8]) -> Vec<u8> {
    let mut f = Vec::new();
    if payload.len() <= 255 {
        f.extend([2, payload.len() as u8]);
    } else {
        f.extend([3, (payload.len() >> 8) as u8, payload.len() as u8]);
    }
    f.extend_from_slice(payload);
    let crc = crc_by_table(t, payload);
    f.extend([(crc >> 8) as u8, crc as u8, 3]);
    f
}

fn be32(v: i32) -> [u8; 4] {
    [(v >> 24) as u8, (v >> 16) as u8, (v >> 8) as u8, v as u8]
}

/// Situation: every command the driver can send, with values over their whole range.
/// Expected: the frame is the firmware's, byte for byte (command id, value × scale rounded,
/// big-endian, CRC, end byte), and what the firmware reads back is the value to within half
/// a step of its scale.
#[test]
fn every_command_is_the_firmwares_layout() {
    let t = crc_table();
    assert_eq!(crc_by_table(&t, b"123456789"), 0x31C3, "CRC-16/XMODEM's check value");
    assert_eq!(vesc::crc16(b"123456789"), 0x31C3);
    let mut rng = Rng::new(1);
    for _ in 0..20_000 {
        let duty = rng.range(-1.0, 1.0);
        let amps = rng.range(-200.0, 200.0);
        let erpm = rng.range(-100_000.0, 100_000.0);
        let pos = rng.range(-360.0, 360.0);
        let servo = rng.range(0.0, 1.0);
        let cases: [(Command, Vec<u8>, f64, f64); 9] = [
            (Command::SetDuty(duty), [&[comm::SET_DUTY][..], &be32((duty * 1e5).round() as i32)].concat(), duty, 1e5),
            (Command::SetCurrent(amps), [&[comm::SET_CURRENT][..], &be32((amps * 1e3).round() as i32)].concat(), amps, 1e3),
            (Command::SetCurrentBrake(amps), [&[comm::SET_CURRENT_BRAKE][..], &be32((amps * 1e3).round() as i32)].concat(), amps, 1e3),
            (Command::SetRpm(erpm), [&[comm::SET_RPM][..], &be32(erpm.round() as i32)].concat(), erpm, 1.0),
            (Command::SetPos(pos), [&[comm::SET_POS][..], &be32((pos * 1e6).round() as i32)].concat(), pos, 1e6),
            (Command::SetServoPos(servo), vec![comm::SET_SERVO_POS, (((servo * 1e3).round() as i16) >> 8) as u8, ((servo * 1e3).round() as i16) as u8], servo, 1e3),
            (Command::GetValues, vec![4], 0.0, 1.0),
            (Command::FwVersion, vec![0], 0.0, 1.0),
            (Command::Alive, vec![30], 0.0, 1.0),
        ];
        for (cmd, payload, value, scale) in cases {
            assert_eq!(cmd.payload(), payload, "{cmd:?}");
            assert_eq!(cmd.frame(), firmware_frame(&t, &payload), "{cmd:?}");
            // What the firmware reads (the emulated VESC's parse is its `buffer_get_*`).
            let back = Command::parse(&payload).unwrap();
            let read = match back {
                Command::SetDuty(v) | Command::SetCurrent(v) | Command::SetCurrentBrake(v) | Command::SetRpm(v) | Command::SetPos(v) | Command::SetServoPos(v) => v,
                _ => 0.0,
            };
            assert!((read - value).abs() <= 0.5 / scale + 1e-12, "{cmd:?} read as {back:?}");
        }
    }
    // The ids, from `datatypes.h`'s COMM_PACKET_ID.
    assert_eq!((comm::FW_VERSION, comm::GET_VALUES, comm::SET_DUTY, comm::SET_CURRENT, comm::SET_CURRENT_BRAKE, comm::SET_RPM, comm::SET_POS, comm::SET_SERVO_POS, comm::ALIVE), (0, 4, 5, 6, 7, 8, 9, 12, 30));
}

/// Situation: payloads of every length from 1 to 4096 bytes, random content.
/// Expected: the short form up to 255 bytes, the long one (16-bit length) above, both the
/// firmware's; the decoder gives each payload back.
#[test]
fn short_and_long_frames() {
    let t = crc_table();
    let mut rng = Rng::new(2);
    let mut dec = Decoder::default();
    for len in 1..=4096usize {
        let payload: Vec<u8> = (0..len).map(|_| rng.byte()).collect();
        let f = vesc::encode(&payload);
        assert_eq!(f, firmware_frame(&t, &payload), "length {len}");
        assert_eq!(f[0], if len <= 255 { 2 } else { 3 });
        assert_eq!(dec.push(&f), vec![payload], "length {len}");
    }
    assert_eq!(dec.crc_errors, 0);
}

/// The `COMM_GET_VALUES` reply as `commands.c` writes it: temperatures (float16, ×10),
/// four currents (float32, ×100), duty (float16, ×1000), ERPM (float32, ×1), input voltage
/// (float16, ×10), amp and watt hours (float32, ×10000), the two tachometers (int32), the
/// fault code (u8), then fields newer firmware adds (the PID position, the controller id,
/// three MOSFET temperatures, vd, vq, ...), which are ignored.
#[test]
fn telemetry_is_read_at_the_firmwares_offsets() {
    let mut rng = Rng::new(3);
    for _ in 0..5000 {
        let v = [
            rng.range(-20.0, 120.0),
            rng.range(-20.0, 150.0),
            rng.range(-100.0, 100.0),
            rng.range(-50.0, 50.0),
            rng.range(-100.0, 100.0),
            rng.range(-100.0, 100.0),
            rng.range(-1.0, 1.0),
            rng.range(-60_000.0, 60_000.0),
            rng.range(0.0, 60.0),
            rng.range(0.0, 20.0),
            rng.range(0.0, 20.0),
            rng.range(0.0, 500.0),
            rng.range(0.0, 500.0),
        ];
        let tach = (rng.next() as i32, rng.next() as i32);
        let fault = rng.byte();
        let mut p = vec![4u8];
        let i16b = |x: f64, s: f64| ((x * s).round() as i16).to_be_bytes();
        let i32b = |x: f64, s: f64| be32((x * s).round() as i32);
        p.extend(i16b(v[0], 10.0));
        p.extend(i16b(v[1], 10.0));
        for x in &v[2..6] {
            p.extend(i32b(*x, 100.0));
        }
        p.extend(i16b(v[6], 1000.0));
        p.extend(i32b(v[7], 1.0));
        p.extend(i16b(v[8], 10.0));
        for x in &v[9..13] {
            p.extend(i32b(*x, 10_000.0));
        }
        p.extend(be32(tach.0));
        p.extend(be32(tach.1));
        p.push(fault);
        assert_eq!(p.len(), 54);
        // Newer firmware's extra fields.
        let mut longer = p.clone();
        longer.extend((0..20).map(|_| rng.byte()));
        for payload in [&p, &longer] {
            let got = Values::parse(payload).expect("a reply");
            let read = [got.temp_fet, got.temp_motor, got.current_motor, got.current_input, got.current_id, got.current_iq, got.duty_cycle, got.erpm, got.voltage_input, got.amp_hours, got.amp_hours_charged, got.watt_hours, got.watt_hours_charged];
            let scales = [10.0, 10.0, 100.0, 100.0, 100.0, 100.0, 1000.0, 1.0, 10.0, 1e4, 1e4, 1e4, 1e4];
            for k in 0..13 {
                assert!((read[k] - v[k]).abs() <= 0.5 / scales[k] + 1e-9, "field {k}: {} for {}", read[k], v[k]);
            }
            assert_eq!((got.tachometer, got.tachometer_abs, got.fault_code), (tach.0, tach.1, fault));
            // The emulated VESC's reply is the same bytes.
            assert_eq!(got.payload(), p);
        }
        // Any reply cut short is none.
        for n in 0..54 {
            assert!(Values::parse(&p[..n]).is_none(), "{n} bytes");
        }
    }
    let fw = FwVersion { major: 6, minor: 5, hw_name: "60_MK6".into() };
    assert_eq!(fw.payload(), b"\x00\x06\x0560_MK6\x00");
    assert_eq!(FwVersion::parse(&fw.payload()), Some(fw));
}

/// Situation: a stream of replies, short and long, with line noise between them, cut into
/// chunks of any size (USB delivers what it has).
/// Expected: every reply comes out, in order, once, and nothing else.
#[test]
fn a_noisy_chunked_stream_gives_every_frame_once() {
    let t = crc_table();
    for seed in 1..=200 {
        let mut rng = Rng::new(seed);
        let mut stream = Vec::new();
        let mut sent = Vec::new();
        for _ in 0..40 {
            let len = if rng.next() % 4 == 0 { 256 + (rng.next() % 600) as usize } else { 1 + (rng.next() % 80) as usize };
            let payload: Vec<u8> = (0..len).map(|_| rng.byte()).collect();
            stream.extend(firmware_frame(&t, &payload));
            sent.push(payload);
            // Noise, start bytes included (one claims the frames after it as its payload
            // until a complete frame further on shows it was noise).
            for _ in 0..rng.next() % 12 {
                stream.push(rng.byte());
            }
        }
        let mut dec = Decoder::default();
        let mut got = Vec::new();
        let mut i = 0;
        while i < stream.len() {
            let n = (1 + rng.next() % 300) as usize;
            got.extend(dec.push(&stream[i..(i + n).min(stream.len())]));
            i += n;
        }
        assert_eq!(got.len(), sent.len(), "seed {seed}");
        assert!(got == sent, "seed {seed}: a payload came out changed");
    }
}
