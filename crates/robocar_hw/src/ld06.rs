//! LDROBOT LD06 2D lidar protocol (230400 baud, 8N1, the lidar streams on its own).
//!
//! Each 47-byte packet: `0x54 0x2C`, rotation speed (u16 LE, deg/s), start angle
//! (u16 LE, 0.01 deg), 12 x (distance u16 LE mm, intensity u8), end angle (u16 LE,
//! 0.01 deg), timestamp (u16 LE, ms), CRC-8 (poly 0x4D) over the first 46 bytes.
//! The LD06 turns clockwise seen from above; ROS angles are counter-clockwise.

pub const BAUD: u32 = 230_400;
pub const PACKET_LEN: usize = 47;
pub const POINTS_PER_PACKET: usize = 12;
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
}

/// Finds packets in a byte stream.
#[derive(Debug, Default)]
pub struct Framer {
    buf: Vec<u8>,
    pub crc_errors: u64,
}

impl Framer {
    pub fn push(&mut self, bytes: &[u8]) -> Vec<Packet> {
        self.buf.extend_from_slice(bytes);
        let mut out = Vec::new();
        let mut i = 0;
        while i + PACKET_LEN <= self.buf.len() {
            if self.buf[i] == HEADER && self.buf[i + 1] == VER_LEN {
                if let Some(p) = Packet::parse(&self.buf[i..i + PACKET_LEN]) {
                    out.push(p);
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
}

/// Groups points into revolutions, split where the angle wraps past 360.
#[derive(Debug, Default)]
pub struct ScanAssembler {
    current: Vec<Point>,
    last_angle: Option<f32>,
}

impl ScanAssembler {
    pub fn push(&mut self, packet: &Packet) -> Option<Revolution> {
        let mut done = None;
        for p in &packet.points {
            if let Some(last) = self.last_angle {
                if p.angle_deg + 180.0 < last && !self.current.is_empty() {
                    done = Some(Revolution {
                        points: std::mem::take(&mut self.current),
                        speed_dps: packet.speed_dps,
                    });
                }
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
        b.extend_from_slice(&(dist + i).to_le_bytes());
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
}
