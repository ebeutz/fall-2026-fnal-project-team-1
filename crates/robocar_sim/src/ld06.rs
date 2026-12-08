//! A simulated LDROBOT LD06 lidar: the byte stream the spinning sensor sends on its own
//! (230400 baud, one way), measured in the simulated world, for the app's simulator and
//! the closed-loop tests. Ported from the Pi-era simulator; the packets are read back by
//! the car's own parser (`robocar_hw::ld06`), as the app reads the real one.
//!
//! The sensor, from its datasheet and development manual: 4500 measurements a second, 10
//! revolutions a second, 12 measurements per 47-byte packet (header 0x54 0x2C, speed in
//! degrees per second, start angle in 0.01°, 12 × (distance mm, intensity), end angle,
//! a millisecond timestamp wrapping at 30000, CRC-8 with polynomial 0x4D). Its angle
//! increases clockwise seen from above; 0 is the sensor's front. Range 0.02 to 12 m,
//! ±10 mm or so; distance 0 is "no return".
//!
//! The world is circles ([`crate::world`]); the scan plane is `height` above the ground and
//! sees what is taller: posts and walls (which the camera does not see), cones, people,
//! parked cars.

use crate::rng::Rng;
use crate::world::{Kind, Obstacle, Pose};
use robocar_hw::ld06::{crc8, Framer, Revolution, ScanAssembler, PACKET_LEN, POINTS_PER_PACKET};

/// The millisecond timestamp restarts from 0 when it reaches this.
pub const TIMESTAMP_WRAP: f64 = 30_000.0;

/// How tall each kind of thing is, m: the scan plane sees it if it is lower.
pub fn height_of(kind: Kind) -> f64 {
    match kind {
        Kind::Cone => 0.3,
        Kind::Person => 1.7,
        Kind::Vehicle => 1.4,
        Kind::Post => 1.0,
    }
}

/// The sensor and where it sits on the car.
#[derive(Clone, Debug, PartialEq)]
pub struct LidarModel {
    /// Its axis: ahead of the rear axle, left of the centre line, m.
    pub x: f64,
    pub y: f64,
    /// Where its 0° points, degrees counter-clockwise from the car's forward direction.
    pub yaw_deg: f64,
    /// The scan plane above the ground, m.
    pub height: f64,
    /// Revolutions a second.
    pub spin_hz: f64,
    /// Measurements a second.
    pub sample_rate: f64,
    pub range_min: f64,
    pub range_max: f64,
    /// Range noise (one sigma), m.
    pub noise: f64,
    /// Probability that a measurement is lost (distance 0).
    pub dropout: f64,
}

impl Default for LidarModel {
    fn default() -> Self {
        LidarModel { x: 0.25, y: 0.0, yaw_deg: 0.0, height: 0.19, spin_hz: 10.0, sample_rate: 4500.0, range_min: 0.02, range_max: 12.0, noise: 0.01, dropout: 0.002 }
    }
}

/// One packet's bytes. Angles in hundredths of a degree (0..36000).
pub fn encode_packet(speed_dps: u16, start_cdeg: u16, samples: &[(u16, u8); POINTS_PER_PACKET], end_cdeg: u16, timestamp_ms: u16) -> [u8; PACKET_LEN] {
    let mut b = [0u8; PACKET_LEN];
    b[0] = 0x54;
    b[1] = 0x2c;
    b[2..4].copy_from_slice(&speed_dps.to_le_bytes());
    b[4..6].copy_from_slice(&start_cdeg.to_le_bytes());
    for (i, (d, intensity)) in samples.iter().enumerate() {
        let o = 6 + 3 * i;
        b[o..o + 2].copy_from_slice(&d.to_le_bytes());
        b[o + 2] = *intensity;
    }
    b[42..44].copy_from_slice(&end_cdeg.to_le_bytes());
    b[44..46].copy_from_slice(&timestamp_ms.to_le_bytes());
    b[46] = crc8(&b[..46]);
    b
}

/// Where a ray from `o` along the unit vector `u` first meets a circle, m (None: it
/// misses; 0: it starts inside).
pub fn ray_circle(o: (f64, f64), u: (f64, f64), c: (f64, f64), r: f64) -> Option<f64> {
    let d = (o.0 - c.0, o.1 - c.1);
    let b = d.0 * u.0 + d.1 * u.1;
    let cc = d.0 * d.0 + d.1 * d.1 - r * r;
    if cc <= 0.0 {
        return Some(0.0);
    }
    let disc = b * b - cc;
    if disc < 0.0 || b > 0.0 {
        return None;
    }
    Some(-b - disc.sqrt())
}

/// The emulated sensor: call [`Ld06::step`] once per simulation tick.
#[derive(Clone, Debug)]
pub struct Ld06 {
    pub model: LidarModel,
    /// Device angle of the next measurement, degrees clockwise from the sensor's front.
    angle: f64,
    until_next: f64,
    /// Since power-on, s.
    uptime: f64,
    pending: Vec<(f64, (u16, u8))>,
    pub packets: u64,
}

impl Ld06 {
    pub fn new(model: LidarModel, start_angle: f64) -> Ld06 {
        Ld06 { model, angle: start_angle.rem_euclid(360.0), until_next: 0.0, uptime: 0.0, pending: Vec::with_capacity(POINTS_PER_PACKET), packets: 0 }
    }

    /// Where the sensor is in the world and where its 0° points (rad, CCW from east).
    pub fn pose(&self, car: Pose) -> ((f64, f64), f64) {
        let (c, s) = (car.yaw.cos(), car.yaw.sin());
        let m = &self.model;
        ((car.x + m.x * c - m.y * s, car.y + m.x * s + m.y * c), car.yaw + m.yaw_deg.to_radians())
    }

    /// The true range at device angle `angle` (degrees clockwise), m; None: nothing in range.
    pub fn true_range(&self, obstacles: &[Obstacle], t: f64, car: Pose, angle: f64) -> Option<f64> {
        let (o, heading) = self.pose(car);
        let a = heading - angle.to_radians();
        let u = (a.cos(), a.sin());
        obstacles
            .iter()
            .filter(|ob| ob.active(t) && height_of(ob.kind) > self.model.height)
            .filter_map(|ob| ray_circle(o, u, ob.c, ob.r))
            .filter(|d| *d >= self.model.range_min && *d <= self.model.range_max)
            .reduce(f64::min)
    }

    /// Run `dt` seconds at time `t` with the car at `car`: the bytes of the packets
    /// completed in that time.
    pub fn step(&mut self, obstacles: &[Obstacle], t: f64, car: Pose, dt: f64, rng: &mut Rng) -> Vec<u8> {
        let period = 1.0 / self.model.sample_rate;
        let mut out = Vec::new();
        let mut left = dt;
        while self.until_next <= left {
            left -= self.until_next;
            self.uptime += self.until_next;
            self.until_next = period;
            let sample = match self.true_range(obstacles, t, car, self.angle) {
                Some(d) if rng.uniform() >= self.model.dropout => {
                    let mm = ((d + self.model.noise * rng.gauss()) * 1000.0).round().clamp(20.0, 65_535.0) as u16;
                    let intensity = if d < 6.0 { 200 } else { (200.0 * (6.0 / d).powi(2)) as u8 }.max(10);
                    (mm, intensity)
                }
                _ => (0, 0),
            };
            self.pending.push((self.angle, sample));
            self.angle = (self.angle + 360.0 * self.model.spin_hz * period).rem_euclid(360.0);
            if self.pending.len() == POINTS_PER_PACKET {
                out.extend_from_slice(&self.flush());
            }
        }
        self.until_next -= left;
        self.uptime += left;
        out
    }

    fn flush(&mut self) -> [u8; PACKET_LEN] {
        let cdeg = |a: f64| ((a * 100.0).round() as u32 % 36_000) as u16;
        let start = cdeg(self.pending[0].0);
        let end = cdeg(self.pending[POINTS_PER_PACKET - 1].0);
        let mut samples = [(0u16, 0u8); POINTS_PER_PACKET];
        for (s, (_, p)) in samples.iter_mut().zip(&self.pending) {
            *s = *p;
        }
        self.pending.clear();
        self.packets += 1;
        let ts = (self.uptime * 1000.0) % TIMESTAMP_WRAP;
        encode_packet((360.0 * self.model.spin_hz).round() as u16, start, &samples, end, ts as u16)
    }
}

/// The car's side of the serial line: bytes to revolutions, by the car's own parser.
#[derive(Debug, Default)]
pub struct Receiver {
    framer: Framer,
    scans: ScanAssembler,
}

impl Receiver {
    pub fn push(&mut self, bytes: &[u8]) -> Vec<Revolution> {
        let packets = self.framer.push(bytes);
        packets.iter().filter_map(|p| self.scans.push(p)).collect()
    }

    /// Unplugged: what was half received is gone.
    pub fn reset(&mut self) {
        *self = Receiver::default();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(l: &mut Ld06, rx: &mut Receiver, obstacles: &[Obstacle], car: Pose, seconds: f64) -> Vec<Revolution> {
        let mut rng = Rng::new(3);
        let mut revs = Vec::new();
        let mut t = 0.0;
        while t < seconds {
            let bytes = l.step(obstacles, t, car, 0.005, &mut rng);
            revs.extend(rx.push(&bytes));
            t += 0.005;
        }
        revs
    }

    #[test]
    fn rays_and_circles() {
        assert_eq!(ray_circle((0.0, 0.0), (1.0, 0.0), (3.0, 0.0), 1.0), Some(2.0));
        assert_eq!(ray_circle((0.0, 0.0), (-1.0, 0.0), (3.0, 0.0), 1.0), None, "behind");
        assert_eq!(ray_circle((0.0, 0.0), (0.0, 1.0), (3.0, 0.0), 1.0), None, "beside");
        assert_eq!(ray_circle((3.0, 0.5), (1.0, 0.0), (3.0, 0.0), 1.0), Some(0.0), "inside");
    }

    #[test]
    fn ten_revolutions_a_second_through_the_cars_parser() {
        let mut l = Ld06::new(LidarModel { dropout: 0.0, noise: 0.0, ..LidarModel::default() }, 123.0);
        let mut rx = Receiver::default();
        // A post 2 m ahead of the sensor (car at the origin, facing east).
        let post = [Obstacle::post((2.25 + 0.1, 0.0), 0.1)];
        let revs = run(&mut l, &mut rx, &post, Pose::default(), 1.05);
        assert!((9..=10).contains(&revs.len()), "{}", revs.len());
        let r = &revs[2];
        assert!(r.is_complete() && (440..=460).contains(&r.points.len()), "{}", r.points.len());
        assert_eq!(r.speed_dps, 3600);
        // Straight ahead (device 0°, either side of the wrap) the post at 2.0 m (more off
        // its axis, on its round side); elsewhere
        // nothing.
        let ahead: Vec<_> = r.points.iter().filter(|p| p.distance_mm > 0).collect();
        assert!(!ahead.is_empty());
        assert!(ahead.iter().all(|p| (p.angle_deg < 4.0 || p.angle_deg > 356.0) && (2000..=2100).contains(&p.distance_mm)), "{ahead:?}");
    }

    #[test]
    fn clockwise_and_mounted() {
        // The car faces north and the sensor is turned 90° left (its 0° faces west): a
        // post north of the car is on the sensor's right, 90° clockwise.
        let l = Ld06::new(LidarModel { yaw_deg: 90.0, ..LidarModel::default() }, 0.0);
        let car = Pose { x: 0.0, y: 0.0, yaw: std::f64::consts::FRAC_PI_2 };
        let north = [Obstacle::post((0.0, 3.0), 0.2)];
        let d = l.true_range(&north, 0.0, car, 90.0).unwrap();
        assert!((d - (3.0 - 0.25 - 0.2)).abs() < 1e-9, "{d}");
        assert!(l.true_range(&north, 0.0, car, 270.0).is_none());
    }

    #[test]
    fn low_things_pass_under_the_scan_plane() {
        let mut model = LidarModel::default();
        let cone = [Obstacle::cone((2.0, 0.0), 0.15)];
        let l = Ld06::new(model.clone(), 0.0);
        assert!(l.true_range(&cone, 0.0, Pose::default(), 0.0).is_some());
        model.height = 0.35;
        let l = Ld06::new(model, 0.0);
        assert!(l.true_range(&cone, 0.0, Pose::default(), 0.0).is_none());
        // Gone: not there.
        let person = [Obstacle::person((2.0, 0.0), 0.0, 1.0)];
        assert!(l.true_range(&person, 0.5, Pose::default(), 0.0).is_some());
        assert!(l.true_range(&person, 1.5, Pose::default(), 0.0).is_none());
    }
}
