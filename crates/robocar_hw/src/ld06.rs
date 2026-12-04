//! LDROBOT LD06 2D lidar protocol (230400 baud, 8N1, the lidar streams on its own).
//!
//! Each 47-byte packet: `0x54 0x2C`, rotation speed (u16 LE, deg/s), start angle
//! (u16 LE, 0.01 deg), 12 x (distance u16 LE mm, intensity u8), end angle (u16 LE,
//! 0.01 deg), timestamp (u16 LE, ms), CRC-8 (poly 0x4D) over the first 46 bytes.
//! The LD06 turns clockwise seen from above; ROS angles are counter-clockwise.

pub const BAUD: u32 = 230_400;
pub const PACKET_LEN: usize = 47;
pub const POINTS_PER_PACKET: usize = 12;
/// Measurements per second (LD06 and LD19).
pub const SAMPLE_RATE_HZ: f32 = 4500.0;
/// A revolution holds 450 points at 10 Hz and 900 at the slowest speed the LD06 is meant
/// to run at (5 Hz). More than this without passing 0 degrees: the motor is not turning.
pub const MAX_REVOLUTION_POINTS: usize = 3600;
const HEADER: u8 = 0x54;
const VER_LEN: u8 = 0x2C;

const fn crc_table() -> [u8; 256] {
    let mut t = [0u8; 256];
    let mut i = 0;
    while i < 256 {
        let mut crc = i as u8;
        let mut bit = 0;
        while bit < 8 {
            crc = if crc & 0x80 != 0 { (crc << 1) ^ 0x4D } else { crc << 1 };
            bit += 1;
        }
        t[i] = crc;
        i += 1;
    }
    t
}

static CRC_TABLE: [u8; 256] = crc_table();

pub fn crc8(data: &[u8]) -> u8 {
    data.iter().fold(0u8, |crc, &b| CRC_TABLE[(crc ^ b) as usize])
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point {
    /// Device angle in degrees, clockwise, 0..360.
    pub angle_deg: f32,
    /// Distance in millimetres; 0 means no return.
    pub distance_mm: u16,
    pub intensity: u8,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Packet {
    pub speed_dps: u16,
    pub timestamp_ms: u16,
    pub points: [Point; POINTS_PER_PACKET],
}

fn le16(b: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([b[i], b[i + 1]])
}

impl Packet {
    /// Parse one complete packet (exactly [`PACKET_LEN`] bytes, CRC checked).
    pub fn parse(b: &[u8]) -> Option<Packet> {
        if b.len() != PACKET_LEN || b[0] != HEADER || b[1] != VER_LEN || crc8(&b[..46]) != b[46] {
            return None;
        }
        // Angles are 0..=359.99 degrees. Anything else is a corrupted packet that got past
        // the 8-bit CRC, and would put points outside 0..360.
        if le16(b, 4) >= 36_000 || le16(b, 42) >= 36_000 {
            return None;
        }
        let start = le16(b, 4) as f32 / 100.0;
        let end = le16(b, 42) as f32 / 100.0;
        let mut span = end - start;
        if span < 0.0 {
            span += 360.0;
        }
        let step = span / (POINTS_PER_PACKET as f32 - 1.0);
        let mut points = [Point { angle_deg: 0.0, distance_mm: 0, intensity: 0 }; POINTS_PER_PACKET];
        for (i, p) in points.iter_mut().enumerate() {
            let o = 6 + 3 * i;
            let mut a = start + step * i as f32;
            if a >= 360.0 {
                a -= 360.0;
            }
            *p = Point { angle_deg: a, distance_mm: le16(b, o), intensity: b[o + 2] };
        }
        Some(Packet { speed_dps: le16(b, 2), timestamp_ms: le16(b, 44), points })
    }

    /// Angle from the first point to the last (degrees, clockwise).
    pub fn span_deg(&self) -> f32 {
        (self.points[POINTS_PER_PACKET - 1].angle_deg - self.points[0].angle_deg).rem_euclid(360.0)
    }

    /// Whether the angles fit the reported rotation speed. The CRC is only 8 bits, so 1 in
    /// 256 corrupted packets passes it; its 12 points would land at arbitrary bearings.
    /// The vendor driver (`lipkg.cpp`) drops packets that span more than 1.5 times what
    /// the speed allows at 4500 points/s. This allows 3 times: the sample packet in the
    /// LD06 manual spans twice that.
    pub fn is_plausible(&self) -> bool {
        let nominal = self.speed_dps as f32 * (POINTS_PER_PACKET as f32 - 1.0) / SAMPLE_RATE_HZ;
        self.span_deg() <= 3.0 * nominal + 0.1
    }
}

/// Finds packets in a byte stream.
#[derive(Debug, Default)]
pub struct Framer {
    buf: Vec<u8>,
    pub crc_errors: u64,
    /// Packets with a valid CRC that were dropped (see [`Packet::is_plausible`]).
    pub implausible: u64,
}

impl Framer {
    pub fn push(&mut self, bytes: &[u8]) -> Vec<Packet> {
        self.buf.extend_from_slice(bytes);
        let mut out = Vec::new();
        let mut i = 0;
        while i + PACKET_LEN <= self.buf.len() {
            if self.buf[i] == HEADER && self.buf[i + 1] == VER_LEN {
                if let Some(p) = Packet::parse(&self.buf[i..i + PACKET_LEN]) {
                    if p.is_plausible() {
                        out.push(p);
                    } else {
                        self.implausible += 1;
                    }
                    i += PACKET_LEN;
                    continue;
                }
                self.crc_errors += 1;
            }
            i += 1;
        }
        self.buf.drain(..i);
        out
    }
}

/// One full revolution of points.
#[derive(Debug, Clone, Default)]
pub struct Revolution {
    pub points: Vec<Point>,
    /// Rotation speed reported by the last packet (deg/s).
    pub speed_dps: u16,
    /// Largest angle between neighbouring points (degrees), around the whole circle.
    pub max_gap_deg: f32,
}

impl Revolution {
    /// Largest angle between neighbouring points, including from the last point round
    /// to the first.
    fn largest_gap(points: &[Point]) -> f32 {
        let (Some(first), Some(last)) = (points.first(), points.last()) else {
            return 360.0;
        };
        let wrap = first.angle_deg + 360.0 - last.angle_deg;
        points.windows(2).map(|w| w[1].angle_deg - w[0].angle_deg).fold(wrap, f32::max)
    }

    /// Whether the points cover the whole circle. A revolution that lacks a packet (CRC
    /// error) or its beginning (the first one after the driver starts) has a hole, and a
    /// hole in a `LaserScan` reads as free space. One lost packet leaves 13 steps between
    /// two points, or at least 7 on one side when it lies across 0 degrees.
    pub fn is_complete(&self) -> bool {
        !self.points.is_empty() && self.max_gap_deg <= 4.0 * 360.0 / self.points.len() as f32
    }

    /// How long this revolution took (s), from the rotation speed the lidar reports. The
    /// time since the previous returned revolution is not it: that doubles whenever a
    /// revolution in between was dropped.
    pub fn duration_s(&self) -> f32 {
        360.0 / self.speed_dps.max(1) as f32
    }
}

/// Groups points into revolutions, split where the angle wraps past 360. Only complete
/// revolutions are returned (see [`Revolution::is_complete`]).
#[derive(Debug, Default)]
pub struct ScanAssembler {
    current: Vec<Point>,
    last_angle: Option<f32>,
    /// Revolutions dropped because points were missing.
    pub incomplete: u64,
}

impl ScanAssembler {
    pub fn push(&mut self, packet: &Packet) -> Option<Revolution> {
        let mut done = None;
        for p in &packet.points {
            if let Some(last) = self.last_angle {
                if p.angle_deg + 180.0 < last && !self.current.is_empty() {
                    let points = std::mem::take(&mut self.current);
                    let rev = Revolution { max_gap_deg: Revolution::largest_gap(&points), points, speed_dps: packet.speed_dps };
                    if rev.is_complete() {
                        done = Some(rev);
                    } else {
                        self.incomplete += 1;
                    }
                }
            }
            if self.current.len() >= MAX_REVOLUTION_POINTS {
                // Never passes 0 degrees: the motor is stalled. Do not collect for ever.
                self.current.clear();
                self.incomplete += 1;
            }
            self.last_angle = Some(p.angle_deg);
            self.current.push(*p);
        }
        done
    }
}

/// How to turn a revolution into `sensor_msgs/LaserScan` arrays.
#[derive(Debug, Clone)]
pub struct ScanLayout {
    /// Number of beams over 360 degrees.
    pub beams: usize,
    /// Report angles counter-clockwise (the ROS convention).
    pub counterclockwise: bool,
    /// Added to every angle (degrees): the lidar's mounting yaw.
    pub angle_offset_deg: f32,
    pub range_min_m: f32,
    pub range_max_m: f32,
    /// Points with lower intensity are dropped.
    pub min_intensity: u8,
}

impl ScanLayout {
    /// `angle_min` of the scan; beams cover `[-pi, pi)`.
    pub fn angle_min(&self) -> f32 {
        -std::f32::consts::PI
    }
    pub fn angle_increment(&self) -> f32 {
        2.0 * std::f32::consts::PI / self.beams as f32
    }
    pub fn angle_max(&self) -> f32 {
        self.angle_min() + self.angle_increment() * (self.beams as f32 - 1.0)
    }

    /// Bin the points: `(ranges_m, intensities)`. Empty beams are `+inf` (no return).
    pub fn bin(&self, points: &[Point]) -> (Vec<f32>, Vec<f32>) {
        let mut ranges = vec![f32::INFINITY; self.beams];
        let mut intens = vec![0.0f32; self.beams];
        if self.beams == 0 || !self.angle_offset_deg.is_finite() {
            return (ranges, intens);
        }
        for p in points {
            if p.distance_mm == 0 || p.intensity < self.min_intensity {
                continue;
            }
            let r = p.distance_mm as f32 / 1000.0;
            if r < self.range_min_m || r > self.range_max_m {
                continue;
            }
            let mut a = if self.counterclockwise { -p.angle_deg } else { p.angle_deg } + self.angle_offset_deg;
            a = (a + 180.0).rem_euclid(360.0); // 0..360 measured from angle_min (-180)
            let idx = ((a / 360.0) * self.beams as f32).round() as usize % self.beams;
            if r < ranges[idx] {
                ranges[idx] = r;
                intens[idx] = p.intensity as f32;
            }
        }
        (ranges, intens)
    }
}

#[cfg(test)]
pub(crate) fn make_packet(speed: u16, start_cdeg: u16, end_cdeg: u16, dist: u16, ts: u16) -> Vec<u8> {
    let mut b = vec![HEADER, VER_LEN];
    b.extend_from_slice(&speed.to_le_bytes());
    b.extend_from_slice(&start_cdeg.to_le_bytes());
    for i in 0..12u16 {
        b.extend_from_slice(&dist.wrapping_add(i).to_le_bytes());
        b.push(200);
    }
    b.extend_from_slice(&end_cdeg.to_le_bytes());
    b.extend_from_slice(&ts.to_le_bytes());
    b.push(crc8(&b));
    b
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_table_matches_ldrobot_sdk() {
        // First entries of the table in the LDROBOT SDK.
        assert_eq!(&CRC_TABLE[..8], &[0x00, 0x4d, 0x9a, 0xd7, 0x79, 0x34, 0xe3, 0xae]);
    }

    #[test]
    fn parses_example_packet_from_ld06_manual() {
        let hex = "542C6808AB7EE000E4DC00E2D900E5D500E3D300E4D000E9CD00E4CA00E2C700E9C500E5C200E5C000E5BE823A1A50";
        let b: Vec<u8> = (0..hex.len()).step_by(2).map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap()).collect();
        let p = Packet::parse(&b).expect("CRC of the manual's packet must check");
        assert_eq!(p.speed_dps, 0x0868);
        assert!((p.points[0].angle_deg - 324.27).abs() < 1e-3);
        assert!((p.points[11].angle_deg - 334.70).abs() < 1e-3);
        assert_eq!((p.points[0].distance_mm, p.points[0].intensity), (0xE0, 0xE4));
        assert_eq!(p.timestamp_ms, 0x1A3A);
    }

    #[test]
    fn parses_packet_and_interpolates_angles() {
        let b = make_packet(3600, 35_000, 1_000, 500, 77); // wraps through 360
        let p = Packet::parse(&b).unwrap();
        assert_eq!(p.speed_dps, 3600);
        assert_eq!(p.timestamp_ms, 77);
        assert!((p.points[0].angle_deg - 350.0).abs() < 1e-3);
        assert!((p.points[11].angle_deg - 10.0).abs() < 1e-3);
        assert_eq!(p.points[3].distance_mm, 503);
        let mut bad = b.clone();
        bad[10] ^= 1;
        assert!(Packet::parse(&bad).is_none());
    }

    #[test]
    fn framer_skips_noise() {
        let mut stream = vec![0x54, 0x00, 0x12];
        stream.extend(make_packet(3600, 0, 1000, 100, 1));
        stream.extend([0x54, 0x2C, 0x00]); // truncated
        stream.extend(make_packet(3600, 1100, 2100, 100, 2));
        let mut f = Framer::default();
        let mut n = 0;
        for c in stream.chunks(10) {
            n += f.push(c).len();
        }
        assert_eq!(n, 2);
    }

    #[test]
    fn assembles_revolutions_and_bins() {
        let mut asm = ScanAssembler::default();
        let mut revs = Vec::new();
        // 36 packets of 10 degrees = 1 revolution, then the start of the next.
        for k in 0..40u16 {
            let start = (k % 36) * 1000;
            let end = start + 917; // 12 points, ~0.83 deg apart
            let p = Packet::parse(&make_packet(3600, start, end, 1000, k)).unwrap();
            if let Some(r) = asm.push(&p) {
                revs.push(r);
            }
        }
        assert_eq!(revs.len(), 1);
        assert_eq!(revs[0].points.len(), 36 * 12);

        let layout = ScanLayout {
            beams: 360,
            counterclockwise: true,
            angle_offset_deg: 0.0,
            range_min_m: 0.02,
            range_max_m: 12.0,
            min_intensity: 0,
        };
        let (ranges, intens) = layout.bin(&revs[0].points);
        assert_eq!(ranges.len(), 360);
        // Device angle 0 -> ROS angle 0 -> beam 180 (angle_min is -pi).
        assert!((ranges[180] - 1.0).abs() < 1e-6);
        assert_eq!(intens[180], 200.0);
        // Device angle 10 (clockwise) -> ROS angle -10 -> beam 170.
        assert!(ranges[170].is_finite());
        let filled = ranges.iter().filter(|r| r.is_finite()).count();
        assert!(filled > 300, "{filled}");
        assert!((layout.angle_max() - (std::f32::consts::PI - layout.angle_increment())).abs() < 1e-6);
    }

    /// Packets of a lidar turning at 10 Hz, starting at `first` (0.01 deg), `skip` left out.
    fn spin(asm: &mut ScanAssembler, first: u32, packets: u32, skip: &[u32]) -> Vec<Revolution> {
        let mut revs = Vec::new();
        for k in 0..packets {
            if skip.contains(&k) {
                continue;
            }
            let start = (first + k * 960) % 36_000; // 12 points, 0.8 deg apart
            let end = (start + 880) % 36_000;
            let p = Packet::parse(&make_packet(3600, start as u16, end as u16, 1000, k as u16)).unwrap();
            revs.extend(asm.push(&p));
        }
        revs
    }

    #[test]
    fn partial_first_revolution_is_not_a_scan() {
        // The driver starts (or reconnects) with the lidar at 200 deg. The 160 deg up to the
        // first wrap are not a revolution: published as a scan, the other 200 deg would read
        // as free space to the safety node.
        let mut asm = ScanAssembler::default();
        let revs = spin(&mut asm, 20_000, 100, &[]);
        assert_eq!(asm.incomplete, 1);
        assert_eq!(revs.len(), 2);
        for r in &revs {
            assert_eq!(r.points.len(), 450);
            assert!(r.max_gap_deg < 1.0, "{}", r.max_gap_deg);
        }
    }

    #[test]
    fn revolution_with_a_lost_packet_is_dropped() {
        // Packet 10 of the second revolution fails its CRC: a 10 deg hole.
        let mut asm = ScanAssembler::default();
        let revs = spin(&mut asm, 0, 38 * 3 + 1, &[38 + 10]);
        assert_eq!(revs.len(), 2);
        assert_eq!(asm.incomplete, 1);
        // Also when the lost packet is the one that crosses 0 deg.
        let mut asm = ScanAssembler::default();
        let revs = spin(&mut asm, 0, 38 * 4 + 1, &[37, 38 * 2]);
        assert_eq!((revs.len(), asm.incomplete), (1, 3));
    }

    #[test]
    fn revolution_duration_comes_from_the_reported_speed() {
        let rev = |speed_dps| Revolution { points: Vec::new(), speed_dps, max_gap_deg: 0.0 };
        assert_eq!(rev(3600).duration_s(), 0.1);
        assert_eq!(rev(2160).duration_s(), 360.0 / 2160.0);
        assert!(rev(0).duration_s().is_finite());
    }

    #[test]
    fn stalled_motor_does_not_grow_the_buffer() {
        let mut asm = ScanAssembler::default();
        for k in 0..2000u16 {
            let p = Packet::parse(&make_packet(0, 9000, 9000, 500, k)).unwrap();
            assert!(asm.push(&p).is_none());
            assert!(asm.current.len() <= MAX_REVOLUTION_POINTS);
        }
        assert!(asm.incomplete > 0);
    }

    #[test]
    fn implausible_span_is_rejected() {
        // The CRC is 8 bits: 1 in 256 corrupted packets passes it. A packet whose 12 points
        // would be smeared over half the circle is not from a lidar turning at 10 Hz.
        let good = make_packet(3600, 1000, 1880, 100, 1);
        let wild = make_packet(3600, 1000, 19_000, 100, 2);
        let backwards = make_packet(3600, 1000, 990, 100, 3); // "359.9 deg" span
        assert!(Packet::parse(&wild).is_some_and(|p| !p.is_plausible()));
        let mut f = Framer::default();
        let stream = [good.clone(), wild, backwards, good].concat();
        assert_eq!(f.push(&stream).len(), 2);
        assert_eq!((f.implausible, f.crc_errors), (2, 0));
        // The manual's sample packet (2152 deg/s) is fine.
        let hex = "542C6808AB7EE000E4DC00E2D900E5D500E3D300E4D000E9CD00E4CA00E2C700E9C500E5C200E5C000E5BE823A1A50";
        let b: Vec<u8> = (0..hex.len()).step_by(2).map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap()).collect();
        assert!(Packet::parse(&b).unwrap().is_plausible());
    }

    #[test]
    fn no_return_and_out_of_range_are_infinite() {
        let layout = ScanLayout {
            beams: 360,
            counterclockwise: true,
            angle_offset_deg: 0.0,
            range_min_m: 0.02,
            range_max_m: 12.0,
            min_intensity: 10,
        };
        let pt = |angle_deg, distance_mm, intensity| Point { angle_deg, distance_mm, intensity };
        let (r, _) = layout.bin(&[pt(10.0, 0, 200), pt(20.0, 10, 200), pt(30.0, 13_000, 200), pt(40.0, 500, 5), pt(90.0, 1500, 200)]);
        assert_eq!(r.iter().filter(|r| r.is_finite()).count(), 1);
        // Device 90 deg is to the right of the lidar: ROS -90 deg, a quarter into the scan.
        assert_eq!(r[90], 1.5);
        // Two points in one beam: the nearer one wins.
        let (r, i) = layout.bin(&[pt(90.2, 3000, 50), pt(90.0, 1500, 200), pt(89.9, 2000, 60)]);
        assert_eq!((r[90], i[90]), (1.5, 200.0));
        // Clockwise output mirrors it.
        let cw = ScanLayout { counterclockwise: false, ..layout.clone() };
        assert_eq!(cw.bin(&[pt(90.0, 1500, 200)]).0[270], 1.5);
    }

    #[test]
    fn fuzz_never_panics() {
        use crate::fuzz::XorShift;
        let mut rng = XorShift(0x6c64_3036_5a5a_0001);
        let alphabet: &[u8] = &[HEADER, HEADER, VER_LEN, VER_LEN, 0x00, 0x10, 0xFF, 0x8C, 0xA0];
        let mut framer = Framer::default();
        let mut asm = ScanAssembler::default();
        let (mut packets, mut revolutions) = (0usize, 0usize);
        let mut angle = 0u32;
        for round in 0..6000 {
            // 200 packets of a healthy lidar, then 200 with everything going wrong.
            let noisy = (round / 200) % 2 == 1;
            let len = if noisy && round % 4 == 0 { rng.below(200) } else { 0 };
            let mut data = rng.bytes(len, if round % 8 == 0 { None } else { Some(alphabet) });
            // A real packet with random distances, the angles following on from the last
            // packet. When noisy: any speed, any end angle, jumps, flipped bits, cut short.
            let speed = if noisy && rng.below(4) == 0 { rng.next() as u16 } else { 3600 };
            let end = if noisy && rng.below(8) == 0 { rng.next() as u16 } else { ((angle + 880) % 36_000) as u16 };
            let mut p = make_packet(speed, (angle % 36_000) as u16, end, rng.next() as u16, round as u16);
            angle += if noisy && rng.below(50) == 0 { rng.below(40_000) as u32 } else { 960 };
            match if noisy { rng.below(40) } else { 2 } {
                0 => {
                    let i = rng.below(p.len());
                    p[i] ^= 1 << rng.below(8);
                }
                1 => p.truncate(rng.below(p.len())),
                _ => {}
            }
            data.extend(p);
            for chunk in rng.chunks(&data, 64) {
                for packet in framer.push(chunk) {
                    packets += 1;
                    assert!(packet.is_plausible());
                    assert!(packet.points.iter().all(|p| (0.0..360.0).contains(&p.angle_deg)));
                    let rev = asm.push(&packet);
                    assert!(asm.current.len() <= MAX_REVOLUTION_POINTS);
                    revolutions += rev.is_some() as usize;
                    assert!(rev.as_ref().is_none_or(|r| r.is_complete() && r.points.len() <= MAX_REVOLUTION_POINTS));
                    // Bin the revolution, or else the packet's own points.
                    let points = rev.map(|r| r.points).unwrap_or(packet.points.to_vec());
                    let beams = [0, 1, 7, 450, 7200][rng.below(5)];
                    let layout = ScanLayout {
                        beams,
                        counterclockwise: round % 2 == 0,
                        angle_offset_deg: [0.0, 90.0, -721.5, 1e9, f32::NAN, f32::INFINITY][rng.below(6)],
                        range_min_m: 0.02,
                        range_max_m: 12.0,
                        min_intensity: rng.byte(),
                    };
                    let (r, i) = layout.bin(&points);
                    assert_eq!((r.len(), i.len()), (beams, beams));
                    assert!(r.iter().all(|r| *r == f32::INFINITY || (0.02..=12.0).contains(r)));
                }
                assert!(framer.buf.len() < PACKET_LEN + 64);
            }
            // parse() itself takes any slice.
            let cut = rng.below(data.len() + 1);
            let _ = Packet::parse(&data[..cut]);
            let _ = Packet::parse(&data[data.len() - cut..]);
        }
        assert!(packets > 3000 && revolutions > 20, "{packets} packets, {revolutions} revolutions");
        assert!(framer.crc_errors > 0 && framer.implausible > 0 && asm.incomplete > 0);
    }
}
