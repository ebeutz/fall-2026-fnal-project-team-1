//! An LDROBOT LD06 lidar as seen from its serial port: the byte stream the spinning sensor
//! sends on its own, 230400 baud, one way.
//!
//! Written from the manufacturer's documents and driver, NOT from the repo's
//! `robocar_hw::ld06`:
//!
//! * LD19 Development Manual V2.3 (the LD19 and the LD06 share the protocol; its example
//!   packet is the one in the LD06 manual):
//!   <https://www.elecrow.com/download/product/SLD06360F/LD19_Development%20Manual_V2.3.pdf>
//!   Section 3: packet of 47 bytes = header 0x54, VerLen 0x2C, speed (u16 LE, degrees per
//!   second), start angle (u16 LE, 0.01 degree), 12 x (distance u16 LE in mm, intensity
//!   u8), end angle (u16 LE, 0.01 degree), timestamp (u16 LE, ms, wraps at 30000), CRC-8
//!   over the 46 bytes before it. The angle of point i is `start + i * (end - start) / 11`.
//!   Section 4: "left-handed coordinate system", the front of the sensor is 0 degrees and
//!   the angle increases clockwise (seen from above).
//! * LD06 datasheet:
//!   <https://www.inno-maker.com/wp-content/uploads/2020/11/LDROBOT_LD06_Datasheet.pdf>
//!   4500 measurements per second, scan rate 10 Hz (5 to 13), range 0.02 to 12 m at 70 %
//!   reflectivity, accuracy +-45 mm, ranging resolution 15 mm, intensity about 200 for a
//!   white target within 6 m.
//! * The manufacturer's ROS 2 driver, for the CRC table (polynomial 0x4D) and for how it
//!   reads "no measurement" (distance 0 and intensity 0):
//!   <https://raw.githubusercontent.com/ldrobotSensorTeam/ldlidar_stl_ros2/master/ldlidar_driver/src/dataprocess/lipkg.cpp>
//!   <https://raw.githubusercontent.com/ldrobotSensorTeam/ldlidar_stl_ros2/master/src/demo.cpp>
//!   and for the noise filter it applies and the repo's node does not
//!   (<https://raw.githubusercontent.com/ldrobotSensorTeam/ldlidar_stl_ros2/master/ldlidar_driver/src/filter/tofbf.cpp>).

use crate::geom::Vec2;
use crate::rng::Rng;
use crate::world::World;

pub const HEADER: u8 = 0x54;
/// Upper three bits: packet type 1; lower five: 12 points per packet.
pub const VER_LEN: u8 = 0x2C;
pub const POINTS_PER_PACKET: usize = 12;
pub const PACKET_LEN: usize = 47;
pub const BAUD: u32 = 230_400;
/// The millisecond timestamp restarts from 0 when it reaches this.
pub const TIMESTAMP_WRAP: u32 = 30_000;

/// The sensor's CRC-8: polynomial 0x4D, initial value 0, not reflected (the driver's
/// `CrcTable` begins 0x00, 0x4d, 0x9a, 0xd7: the table of that polynomial).
pub fn crc8(data: &[u8]) -> u8 {
    let mut crc: u8 = 0;
    for &b in data {
        crc ^= b;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 { (crc << 1) ^ 0x4D } else { crc << 1 };
        }
    }
    crc
}

/// One measurement: distance in mm (0: none) and intensity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Sample {
    pub distance_mm: u16,
    pub intensity: u8,
}

/// Build one packet. Angles in hundredths of a degree, 0..36000.
pub fn encode_packet(speed_dps: u16, start_cdeg: u16, samples: &[Sample; POINTS_PER_PACKET], end_cdeg: u16, timestamp_ms: u16) -> [u8; PACKET_LEN] {
    let mut b = [0u8; PACKET_LEN];
    b[0] = HEADER;
    b[1] = VER_LEN;
    b[2..4].copy_from_slice(&speed_dps.to_le_bytes());
    b[4..6].copy_from_slice(&start_cdeg.to_le_bytes());
    for (i, s) in samples.iter().enumerate() {
        let o = 6 + 3 * i;
        b[o..o + 2].copy_from_slice(&s.distance_mm.to_le_bytes());
        b[o + 2] = s.intensity;
    }
    b[42..44].copy_from_slice(&end_cdeg.to_le_bytes());
    b[44..46].copy_from_slice(&timestamp_ms.to_le_bytes());
    b[46] = crc8(&b[..46]);
    b
}

#[derive(Debug, Clone, PartialEq, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Ld06Config {
    /// Where the sensor's rotation axis is on the car: ahead of the rear axle, to the left
    /// of the centre line, and the height of its scan plane above the ground, m.
    pub mount_x: f64,
    pub mount_y: f64,
    pub mount_z: f64,
    /// Which way the sensor's 0 degree direction points, rad counter-clockwise from the
    /// car's forward direction.
    pub mount_yaw: f64,
    /// Tilt of the scan plane (the datasheet allows up to 2 degrees, and the car may sit
    /// nose up or down): the beam rises by `tan(tilt)` per metre in the direction
    /// `tilt_dir` (rad counter-clockwise from the sensor's 0 direction) and falls opposite.
    pub tilt: f64,
    pub tilt_dir: f64,
    /// Rotation rate, Hz, and how much it wanders (fraction).
    pub spin_hz: f64,
    pub spin_wobble: f64,
    /// Measurements per second.
    pub sample_rate: f64,
    /// Seconds the motor takes to reach its speed after power-on.
    pub spin_up_s: f64,
    pub range_min: f64,
    /// Maximum range for a 70 % reflective target, m; darker ones are lost sooner.
    pub range_max: f64,
    /// Range noise: a constant part (m) and a part proportional to range.
    pub noise_m: f64,
    pub noise_rel: f64,
    /// Probability that a measurement is lost.
    pub dropout: f64,
    /// Probability that a measurement without a return is replaced by a false one: a short
    /// range with low intensity, as bright sunlight produces. The manufacturer's driver
    /// filters these; the repo's node passes them on.
    pub spurious: f64,
    /// Intensity reported with "no measurement".
    pub no_return_intensity: u8,
}

impl Default for Ld06Config {
    fn default() -> Self {
        Ld06Config {
            mount_x: 0.25,
            mount_y: 0.0,
            mount_z: 0.19,
            mount_yaw: 0.0,
            tilt: 0.0,
            tilt_dir: 0.0,
            spin_hz: 10.0,
            spin_wobble: 0.004,
            sample_rate: 4500.0,
            spin_up_s: 1.0,
            range_min: 0.02,
            range_max: 12.0,
            noise_m: 0.008,
            noise_rel: 0.004,
            dropout: 0.002,
            spurious: 0.0,
            no_return_intensity: 0,
        }
    }
}

/// The emulated sensor. Call [`Ld06::step`] once per simulation step; it measures the
/// points that fall into that time from where the car is now, and returns the bytes of the
/// packets completed.
#[derive(Debug, Clone)]
pub struct Ld06 {
    pub cfg: Ld06Config,
    rng: Rng,
    /// Seconds since power-on.
    uptime: f64,
    /// Device angle of the next measurement, degrees clockwise from the sensor's front.
    angle: f64,
    /// Time until the next measurement, s.
    until_next: f64,
    /// Slow random walk of the rotation rate.
    wobble: f64,
    pending: Vec<(f64, Sample)>,
    /// Totals since power-on.
    pub packets: u64,
    pub points: u64,
    pub revolutions: u64,
}

impl Ld06 {
    pub fn new(cfg: Ld06Config, mut rng: Rng) -> Ld06 {
        // The rotor is wherever it stopped.
        let angle = rng.range(0.0, 360.0);
        Ld06 { cfg, rng, uptime: 0.0, angle, until_next: 0.0, wobble: 0.0, pending: Vec::with_capacity(POINTS_PER_PACKET), packets: 0, points: 0, revolutions: 0 }
    }

    /// Power-cycle the sensor (unplugging the USB adapter does that): it spins up again.
    pub fn power_cycle(&mut self) {
        self.uptime = 0.0;
        self.until_next = 0.0;
        self.pending.clear();
    }

    /// Rotation rate now, degrees per second.
    pub fn speed_dps(&self) -> f64 {
        let ramp = if self.cfg.spin_up_s > 0.0 { (self.uptime / self.cfg.spin_up_s).clamp(0.05, 1.0) } else { 1.0 };
        360.0 * self.cfg.spin_hz * ramp * (1.0 + self.wobble)
    }

    /// Where the sensor is and where its 0 degree direction points, for a car pose.
    pub fn pose(&self, car_pos: Vec2, car_yaw: f64) -> (Vec2, f64) {
        (car_pos + Vec2 { x: self.cfg.mount_x, y: self.cfg.mount_y }.rotated(car_yaw), car_yaw + self.cfg.mount_yaw)
    }

    /// Measure in one direction: device angle in degrees clockwise from the sensor's front.
    pub fn measure(&mut self, world: &World, t: f64, origin: Vec2, heading: f64, device_angle_deg: f64) -> Sample {
        let cfg = &self.cfg;
        // Clockwise device angle to counter-clockwise world angle.
        let rel = -device_angle_deg.to_radians();
        let dir = Vec2::from_angle(heading + rel);
        let slope = if cfg.tilt != 0.0 { cfg.tilt.tan() * (rel - cfg.tilt_dir).cos() } else { 0.0 };
        let none = Sample { distance_mm: 0, intensity: cfg.no_return_intensity };
        let hit = world.cast_planar(origin, dir, cfg.mount_z, slope, t, cfg.range_max * 1.2);
        let sample = hit.and_then(|h| {
            // Darker and more oblique surfaces return less light and are lost sooner.
            let strength = (h.reflectivity / 0.7) * (0.3 + 0.7 * h.incidence);
            let reach = cfg.range_max * strength.sqrt().min(1.0);
            if h.dist > reach || h.dist < cfg.range_min || self.rng.chance(cfg.dropout) {
                return None;
            }
            let sigma = cfg.noise_m + cfg.noise_rel * h.dist;
            let measured = h.dist + self.rng.normal(sigma);
            if measured < cfg.range_min {
                return None;
            }
            // About 200 for a white target within 6 m, falling off with distance beyond.
            let falloff = if h.dist > 6.0 { (6.0 / h.dist).powi(2) } else { 1.0 };
            let intensity = 215.0 * strength.min(1.2).sqrt() * falloff + self.rng.normal(4.0);
            Some(Sample { distance_mm: (measured * 1000.0).round().clamp(1.0, 65535.0) as u16, intensity: intensity.clamp(1.0, 255.0) as u8 })
        });
        match sample {
            Some(s) => s,
            None if self.rng.chance(cfg.spurious) => Sample { distance_mm: self.rng.range(100.0, 4000.0) as u16, intensity: self.rng.range(1.0, 40.0) as u8 },
            None => none,
        }
    }

    /// Advance by `dt` seconds at simulation time `t`, with the car at `car_pos`, `car_yaw`.
    /// Returns the bytes sent in that time (whole packets; the serial port paces them).
    pub fn step(&mut self, world: &World, t: f64, dt: f64, car_pos: Vec2, car_yaw: f64) -> Vec<u8> {
        let (origin, heading) = self.pose(car_pos, car_yaw);
        let mut out = Vec::new();
        let period = 1.0 / self.cfg.sample_rate;
        // The motor's speed regulator lets the rate wander a little.
        self.wobble = (self.wobble + self.rng.normal(self.cfg.spin_wobble * (dt / 0.5).sqrt())).clamp(-2.0 * self.cfg.spin_wobble, 2.0 * self.cfg.spin_wobble);
        let mut left = dt;
        while self.until_next <= left {
            left -= self.until_next;
            self.uptime += self.until_next;
            self.until_next = period;

            let angle = self.angle;
            let sample = self.measure(world, t, origin, heading, angle);
            self.pending.push((angle, sample));
            self.points += 1;
            self.angle += self.speed_dps() * period;
            if self.angle >= 360.0 {
                self.angle -= 360.0;
                self.revolutions += 1;
            }
            if self.pending.len() == POINTS_PER_PACKET {
                out.extend_from_slice(&self.flush());
            }
        }
        self.until_next -= left;
        self.uptime += left;
        out
    }

    fn flush(&mut self) -> [u8; PACKET_LEN] {
        let mut samples = [Sample::default(); POINTS_PER_PACKET];
        for (slot, (_, s)) in samples.iter_mut().zip(&self.pending) {
            *slot = *s;
        }
        let cdeg = |a: f64| ((a * 100.0).round() as u32 % 36_000) as u16;
        let (start, end) = (cdeg(self.pending[0].0), cdeg(self.pending[POINTS_PER_PACKET - 1].0));
        let timestamp = ((self.uptime * 1000.0) as u64 % TIMESTAMP_WRAP as u64) as u16;
        let speed = self.speed_dps().round().clamp(0.0, 65535.0) as u16;
        self.pending.clear();
        self.packets += 1;
        encode_packet(speed, start, &samples, end, timestamp)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::v2;
    use crate::world::{wall, Obstacle, CONCRETE};
    use robocar_hw::ld06 as repo;
    use std::f64::consts::FRAC_PI_2;

    /// The example packet of the manual (section 3.1).
    const MANUAL_EXAMPLE: [u8; 47] = [
        0x54, 0x2C, 0x68, 0x08, 0xAB, 0x7E, 0xE0, 0x00, 0xE4, 0xDC, 0x00, 0xE2, 0xD9, 0x00, 0xE5, 0xD5, 0x00, 0xE3, 0xD3, 0x00, 0xE4, 0xD0, 0x00, 0xE9, 0xCD, 0x00, 0xE4, 0xCA, 0x00, 0xE2, 0xC7, 0x00, 0xE9, 0xC5, 0x00, 0xE5, 0xC2, 0x00,
        0xE5, 0xC0, 0x00, 0xE5, 0xBE, 0x82, 0x3A, 0x1A, 0x50,
    ];

    fn quiet() -> Ld06Config {
        Ld06Config { noise_m: 0.0, noise_rel: 0.0, dropout: 0.0, spin_wobble: 0.0, spin_up_s: 0.0, ..Default::default() }
    }

    /// A room: walls 3 m ahead (east), 2 m to the left (north), 4 m behind, 5 m to the right.
    fn room() -> World {
        World {
            walls: vec![
                wall("ahead", v2(3.0, -5.0), v2(3.0, 2.0)),
                wall("left", v2(-4.0, 2.0), v2(3.0, 2.0)),
                wall("behind", v2(-4.0, -5.0), v2(-4.0, 2.0)),
                wall("right", v2(-4.0, -5.0), v2(3.0, -5.0)),
            ],
            ..Default::default()
        }
    }

    /// Run the emulator for `secs` with the car fixed at `pos`, `yaw`; return the stream.
    fn stream(lidar: &mut Ld06, world: &World, secs: f64, pos: Vec2, yaw: f64) -> Vec<u8> {
        let dt = 0.002;
        let mut out = Vec::new();
        for i in 0..(secs / dt).round() as usize {
            out.extend(lidar.step(world, i as f64 * dt, dt, pos, yaw));
        }
        out
    }

    /// The repo's whole pipeline: bytes to packets to revolutions to a LaserScan's ranges.
    fn repo_scans(bytes: &[u8], layout: &repo::ScanLayout) -> Vec<Vec<f32>> {
        let mut framer = repo::Framer::default();
        let mut assembler = repo::ScanAssembler::default();
        let mut scans = Vec::new();
        // In chunks that do not line up with packets, as a serial port delivers them.
        for chunk in bytes.chunks(61) {
            for packet in framer.push(chunk) {
                if let Some(rev) = assembler.push(&packet) {
                    scans.push(layout.bin(&rev.points).0);
                }
            }
        }
        assert_eq!(framer.crc_errors, 0);
        scans
    }

    fn layout() -> repo::ScanLayout {
        // The values of config/robocar.toml.
        repo::ScanLayout { beams: 450, counterclockwise: true, angle_offset_deg: 0.0, range_min_m: 0.02, range_max_m: 12.0, min_intensity: 0 }
    }

    /// Range of the beam nearest to `angle` (rad, ROS convention: counter-clockwise from
    /// the sensor's front) in a scan binned by `layout`.
    fn range_at(l: &repo::ScanLayout, scan: &[f32], angle: f64) -> f32 {
        let i = ((angle as f32 - l.angle_min()) / l.angle_increment()).round() as usize % l.beams;
        // Not every bin gets a point each turn; look at the neighbours too.
        [i, (i + 1) % l.beams, (i + l.beams - 1) % l.beams].into_iter().map(|j| scan[j]).fold(f32::INFINITY, f32::min)
    }

    #[test]
    fn crc_of_the_manuals_example_packet() {
        assert_eq!(crc8(&MANUAL_EXAMPLE[..46]), 0x50);
        assert_eq!(crc8(&MANUAL_EXAMPLE[..46]), MANUAL_EXAMPLE[46]);
        // The first entries of the manufacturer's table.
        assert_eq!([crc8(&[0]), crc8(&[1]), crc8(&[2]), crc8(&[3]), crc8(&[4])], [0x00, 0x4d, 0x9a, 0xd7, 0x79]);
        // The repo's driver computes the same.
        let mut rng = Rng::new(5);
        for len in [1usize, 5, 46, 100] {
            let data: Vec<u8> = (0..len).map(|_| rng.below(256) as u8).collect();
            assert_eq!(crc8(&data), repo::crc8(&data));
        }
    }

    #[test]
    fn encodes_the_manuals_example_packet_byte_for_byte() {
        // The fields as the manual explains them: 2152 degrees/s, 324.27 to 334.70 degrees,
        // first point 224 mm with intensity 228, timestamp 6714 ms.
        let distances = [224u16, 220, 217, 213, 211, 208, 205, 202, 199, 197, 194, 192];
        let intensities = [228u8, 226, 229, 227, 228, 233, 228, 226, 233, 229, 229, 229];
        let mut samples = [Sample::default(); 12];
        for i in 0..12 {
            samples[i] = Sample { distance_mm: distances[i], intensity: intensities[i] };
        }
        assert_eq!(encode_packet(2152, 32427, &samples, 33470, 6714), MANUAL_EXAMPLE);
        // And the repo's driver reads those fields out of it.
        let p = repo::Packet::parse(&MANUAL_EXAMPLE).unwrap();
        assert_eq!((p.speed_dps, p.timestamp_ms), (2152, 6714));
        assert!((p.points[0].angle_deg - 324.27).abs() < 1e-3 && (p.points[11].angle_deg - 334.70).abs() < 1e-3);
        assert_eq!((p.points[0].distance_mm, p.points[0].intensity), (224, 228));
        assert_eq!((p.points[11].distance_mm, p.points[11].intensity), (192, 229));
    }

    #[test]
    fn stream_has_the_sensors_rates() {
        let mut lidar = Ld06::new(Ld06Config { spin_up_s: 0.0, ..Default::default() }, Rng::new(1));
        let bytes = stream(&mut lidar, &room(), 2.0, v2(0.0, 0.0), 0.0);
        // 4500 points/s in packets of 12: 375 packets, 17625 bytes per second (the UART
        // carries 23040).
        assert_eq!(bytes.len() % PACKET_LEN, 0);
        let packets = bytes.len() / PACKET_LEN;
        assert!((749..=751).contains(&packets), "{packets}");
        assert!((19..=21).contains(&lidar.revolutions), "{}", lidar.revolutions);
        let mut framer = repo::Framer::default();
        let parsed = framer.push(&bytes);
        assert_eq!((parsed.len(), framer.crc_errors), (packets, 0));
        let mut last_ts = None;
        for p in &parsed {
            // 10 Hz within the wobble.
            assert!((3550..=3650).contains(&p.speed_dps), "{}", p.speed_dps);
            // 12 points 0.8 degrees apart.
            let span = (p.points[11].angle_deg - p.points[0].angle_deg).rem_euclid(360.0);
            assert!((span - 8.8).abs() < 0.15, "{span}");
            // The timestamp advances 2.67 ms per packet.
            if let Some(last) = last_ts {
                let d = (p.timestamp_ms as i32 - last as i32).rem_euclid(30_000);
                assert!((2..=3).contains(&d), "{d}");
            }
            last_ts = Some(p.timestamp_ms);
        }
        // Successive packets continue each other: the next start is one step after the end.
        for w in parsed.windows(2) {
            let gap = (w[1].points[0].angle_deg - w[0].points[11].angle_deg).rem_euclid(360.0);
            assert!((gap - 0.8).abs() < 0.05, "{gap}");
        }
    }

    /// The direction convention, end to end: the sensor counts clockwise, ROS counts
    /// counter-clockwise, and what is on the car's LEFT must come out at a POSITIVE angle.
    #[test]
    fn the_repos_scan_puts_things_where_they_are() {
        let world = room();
        let l = layout();
        let mut lidar = Ld06::new(quiet(), Rng::new(2));
        // The car's rear axle at (-0.25, 0) puts the sensor at the origin, facing east.
        let scans = repo_scans(&stream(&mut lidar, &world, 0.5, v2(-0.25, 0.0), 0.0), &l);
        assert!(scans.len() >= 3, "{}", scans.len());
        let scan = &scans[2];
        assert!((range_at(&l, scan, 0.0) - 3.0).abs() < 0.01, "ahead: {}", range_at(&l, scan, 0.0));
        assert!((range_at(&l, scan, FRAC_PI_2) - 2.0).abs() < 0.01, "left: {}", range_at(&l, scan, FRAC_PI_2));
        assert!((range_at(&l, scan, -FRAC_PI_2) - 5.0).abs() < 0.01, "right: {}", range_at(&l, scan, -FRAC_PI_2));
        assert!((range_at(&l, scan, 3.13) - 4.0).abs() < 0.01, "behind: {}", range_at(&l, scan, 3.13));
        // 45 degrees to the left: the left wall at 2 * sqrt 2.
        assert!((range_at(&l, scan, std::f64::consts::FRAC_PI_4) - 2.828).abs() < 0.06);
        // A full turn fills (nearly) every one of the 450 beams.
        let filled = scan.iter().filter(|r| r.is_finite()).count();
        assert!(filled >= 440, "{filled}");

        // Turn the car to face north: now the wall "left" (north) is ahead at 2 m, and the
        // wall "ahead" (east) is on the car's right.
        let mut lidar = Ld06::new(quiet(), Rng::new(2));
        let scans = repo_scans(&stream(&mut lidar, &world, 0.5, v2(0.0, -0.25), FRAC_PI_2), &l);
        let scan = &scans[2];
        assert!((range_at(&l, scan, 0.0) - 2.0).abs() < 0.01);
        assert!((range_at(&l, scan, -FRAC_PI_2) - 3.0).abs() < 0.01);
        assert!((range_at(&l, scan, FRAC_PI_2) - 4.0).abs() < 0.01);
    }

    #[test]
    fn mounting_yaw_turns_the_scan() {
        // The sensor mounted with its front to the car's left.
        let cfg = Ld06Config { mount_yaw: FRAC_PI_2, ..quiet() };
        let mut lidar = Ld06::new(cfg, Rng::new(2));
        let l = layout();
        let scans = repo_scans(&stream(&mut lidar, &room(), 0.5, v2(-0.25, 0.0), 0.0), &l);
        // Uncorrected, the scan's 0 is the left wall.
        assert!((range_at(&l, &scans[2], 0.0) - 2.0).abs() < 0.01);
        // The node's angle_offset_deg parameter is the mounting yaw: with it, 0 is ahead.
        let l = repo::ScanLayout { angle_offset_deg: 90.0, ..layout() };
        let mut lidar = Ld06::new(Ld06Config { mount_yaw: FRAC_PI_2, ..quiet() }, Rng::new(2));
        let scans = repo_scans(&stream(&mut lidar, &room(), 0.5, v2(-0.25, 0.0), 0.0), &l);
        assert!((range_at(&l, &scans[2], 0.0) - 3.0).abs() < 0.01);
        assert!((range_at(&l, &scans[2], FRAC_PI_2) - 2.0).abs() < 0.01);
    }

    #[test]
    fn sees_only_what_the_scan_plane_cuts() {
        let mut world = World::default();
        // 2 m ahead of the sensor: a cone; 1 m ahead: a curb 10 cm high; 1.5 m: a beam overhead.
        world.obstacles.push(Obstacle::cone("cone", v2(2.0, 0.0)));
        world.obstacles.push(Obstacle::boxed("curb", "curb", v2(1.0, 0.0), 0.2, 3.0, 0.0, 0.0, 0.10, CONCRETE));
        world.obstacles.push(Obstacle::boxed("beam", "overhang", v2(1.5, 0.0), 0.2, 3.0, 0.0, 0.5, 0.7, CONCRETE));
        let mut lidar = Ld06::new(quiet(), Rng::new(3));
        let s = lidar.measure(&world, 0.0, v2(0.0, 0.0), 0.0, 0.0);
        // The cone at the scan plane's height (0.19 m) is 3.7 cm in radius.
        let r = world.obstacles[0].radius_at(0.19).unwrap();
        assert_eq!(s.distance_mm, ((2.0 - r) * 1000.0).round() as u16);
        assert!(s.intensity > 150);
        // 10 degrees to the side there is nothing in the plane at all: no measurement.
        let s = lidar.measure(&world, 0.0, v2(0.0, 0.0), 0.0, 10.0);
        assert_eq!(s, Sample { distance_mm: 0, intensity: 0 });
        // A sensor mounted at 8 cm sees the curb instead.
        lidar.cfg.mount_z = 0.08;
        assert_eq!(lidar.measure(&world, 0.0, v2(0.0, 0.0), 0.0, 0.0).distance_mm, 900);
        // A scan plane tilted 2 degrees nose-up from 0.19 m meets the cone at 0.26 m, where
        // it is narrower.
        lidar.cfg.mount_z = 0.19;
        lidar.cfg.tilt = 2f64.to_radians();
        let r_up = world.obstacles[0].radius_at(0.19 + 2.0 * 2f64.to_radians().tan()).unwrap();
        let s = lidar.measure(&world, 0.0, v2(0.0, 0.0), 0.0, 0.0);
        assert!((s.distance_mm as f64 / 1000.0 - (2.0 - r_up)).abs() < 0.003 && r_up < r);
        // Tilted 4 degrees down instead, the beam reaches the ground 2.7 m ahead and reports
        // it as an obstacle.
        lidar.cfg.tilt = -4f64.to_radians();
        world.obstacles.clear();
        let s = lidar.measure(&world, 0.0, v2(0.0, 0.0), 0.0, 0.0);
        assert!((s.distance_mm as f64 - 2717.0).abs() < 3.0, "{}", s.distance_mm);
        // At 2 degrees the ground is 5.4 m away and returns too little at that angle.
        lidar.cfg.tilt = -2f64.to_radians();
        assert_eq!(lidar.measure(&world, 0.0, v2(0.0, 0.0), 0.0, 0.0).distance_mm, 0);
        // To the side the tilted plane is level and sees no ground.
        lidar.cfg.tilt = -4f64.to_radians();
        assert_eq!(lidar.measure(&world, 0.0, v2(0.0, 0.0), 0.0, 90.0).distance_mm, 0);
    }

    #[test]
    fn range_limits_noise_and_no_return() {
        let world = World { walls: vec![wall("far", v2(13.0, -50.0), v2(13.0, 50.0)), wall("near", v2(-0.015, -1.0), v2(-0.015, 1.0)), wall("mid", v2(-50.0, 6.0), v2(50.0, 6.0))], ..Default::default() };
        let mut lidar = Ld06::new(Ld06Config { dropout: 0.0, ..Default::default() }, Rng::new(4));
        // 13 m is out of range, 15 mm is under the minimum: both "no measurement".
        assert_eq!(lidar.measure(&world, 0.0, v2(0.0, 0.0), 0.0, 0.0), Sample { distance_mm: 0, intensity: 0 });
        assert_eq!(lidar.measure(&world, 0.0, v2(0.0, 0.0), 0.0, 180.0), Sample { distance_mm: 0, intensity: 0 });
        // 6 m to the left (device angle 270): noise of 8 mm + 0.4 % = 32 mm.
        let n = 4000;
        let d: Vec<f64> = (0..n).map(|_| lidar.measure(&world, 0.0, v2(0.0, 0.0), 0.0, 270.0).distance_mm as f64).collect();
        let mean = d.iter().sum::<f64>() / n as f64;
        let sd = (d.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / n as f64).sqrt();
        assert!((mean - 6000.0).abs() < 3.0, "{mean}");
        assert!((sd - 32.0).abs() < 3.0, "{sd}");
        // With false returns switched on, some of the empty directions report something,
        // weakly.
        lidar.cfg.spurious = 0.2;
        let ghosts: Vec<Sample> = (0..1000).map(|_| lidar.measure(&world, 0.0, v2(0.0, 0.0), 0.0, 0.0)).filter(|s| s.distance_mm > 0).collect();
        assert!((150..250).contains(&ghosts.len()), "{}", ghosts.len());
        assert!(ghosts.iter().all(|s| s.intensity < 40));
    }

    #[test]
    fn spins_up_after_power_on_and_the_timestamp_wraps() {
        let mut lidar = Ld06::new(Ld06Config { spin_wobble: 0.0, ..Default::default() }, Rng::new(6));
        let world = room();
        let bytes = stream(&mut lidar, &world, 0.5, v2(0.0, 0.0), 0.0);
        let packets = repo::Framer::default().push(&bytes);
        assert!(packets[0].speed_dps < 400, "{}", packets[0].speed_dps);
        assert!((1700..1900).contains(&packets.last().unwrap().speed_dps));
        let bytes = stream(&mut lidar, &world, 1.0, v2(0.0, 0.0), 0.0);
        assert_eq!(repo::Framer::default().push(&bytes).last().unwrap().speed_dps, 3600);
        // The millisecond counter restarts at 30000.
        let bytes = stream(&mut lidar, &world, 29.0, v2(0.0, 0.0), 0.0);
        let packets = repo::Framer::default().push(&bytes);
        assert!(packets.iter().all(|p| p.timestamp_ms < 30_000));
        let wraps = packets.windows(2).filter(|w| w[1].timestamp_ms < w[0].timestamp_ms).count();
        assert_eq!(wraps, 1);
        assert!(packets.last().unwrap().timestamp_ms < 600);
        // Unplugged and plugged in again it starts over.
        lidar.power_cycle();
        let bytes = stream(&mut lidar, &world, 0.1, v2(0.0, 0.0), 0.0);
        assert!(repo::Framer::default().push(&bytes)[0].timestamp_ms < 10);
    }

    #[test]
    fn a_moving_person_shows_up_while_they_are_there() {
        use crate::world::{keyframes, Person};
        let mut world = room();
        world.persons.push(Person::new("p", keyframes(&[(1.0, 1.5, 0.0), (2.0, 1.5, 0.0)]), false));
        let l = layout();
        let mut lidar = Ld06::new(quiet(), Rng::new(7));
        let scans = repo_scans(&stream(&mut lidar, &world, 3.0, v2(-0.25, 0.0), 0.0), &l);
        let ahead: Vec<f32> = scans.iter().map(|s| range_at(&l, s, 0.0)).collect();
        // The first scans see the wall at 3 m, then the person's front at 1.25 m, then the wall again.
        assert!((ahead[2] - 3.0).abs() < 0.01);
        assert!(ahead.iter().any(|r| (r - 1.25).abs() < 0.01), "{ahead:?}");
        assert!((ahead.last().unwrap() - 3.0).abs() < 0.01);
    }
}
