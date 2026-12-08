//! The simulated world on a clock of its own: the car, the emulated VESC and the phone's
//! sensors, stepped in 5 ms ticks up to whatever time it is asked for. The app's simulator
//! asks for the real time (see [`crate::link`]); a test can ask for any.
//!
//! Bytes written to the VESC arrive after the car model's command latency, and its replies
//! are there to read from the next tick on. The sensors' readings come out after their
//! latencies, stamped with the Instant of their simulated time.

use crate::config::SimConfig;
use crate::ld06::{LidarModel, Ld06, Receiver};
use crate::rng::Rng;
use crate::models::{BaroModel, CameraModel, CarModel, GnssModel, GyroModel, ImuModel, MagModel};
use crate::physics::{Held, Physics};
use crate::sensors::{exposure_for, SensorGen};
use crate::vesc::{EmulatedVesc, Motor};
use crate::world::{Kind, Obstacle, Pose};
use robocar_autonomy::compass::Reference;
use robocar_autonomy::geo::{LatLon, LocalFrame};
use robocar_core::config::VescConfig;
use robocar_core::drive::SimObject;
use robocar_core::msgs::{Detection, Detections, Fix, Imu, Lighting, Magnetic, MagneticReference};
use robocar_hw::ld06::Revolution;
use std::collections::VecDeque;
use std::time::{Duration, Instant};

/// One tick, s.
pub const DT: f64 = 0.005;
/// Behind by more than this (the phone was busy, a debugger stopped it), the world skips
/// the rest rather than run it all at once, s.
pub const MAX_CATCH_UP: f64 = 1.0;
/// At most this many virtual obstacles; the oldest go.
pub const MAX_OBSTACLES: usize = 20;
/// The farthest ahead a virtual obstacle is put, m.
pub const MAX_AHEAD: f64 = 50.0;
/// A virtual wall's radius ([`Engine::add_wall`]), m.
pub const WALL_RADIUS: f64 = 1.5;
const TRAIL_STEP: f64 = 0.3;
const TRAIL_MAX: usize = 3000;
const FIXES_MAX: usize = 60;

/// What the phone's sensors give the car.
#[derive(Clone, Debug)]
pub enum Out {
    Fix(Fix),
    /// The gyroscope alone (without the accelerometer): yaw rate and when.
    YawRate(f64, Instant),
    Imu(Imu),
    Magnetic(Magnetic),
    /// hPa, and when.
    Pressure(f64, Instant),
    Detections(Detections),
    Lighting(Lighting),
    /// One revolution of the simulated lidar, read back from its bytes by the car's
    /// parser, and when it ended.
    Lidar(Revolution, Instant),
}

/// Where the simulated car starts: degrees, and its heading (rad, counter-clockwise from
/// east).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Start {
    pub lat: f64,
    pub lon: f64,
    pub yaw: f64,
}

pub struct Engine {
    pub car: CarModel,
    pub gnss: GnssModel,
    pub gyro: GyroModel,
    pub imu: ImuModel,
    pub mag: MagModel,
    pub baro: BaroModel,
    pub camera: CameraModel,
    pub vesc_cfg: VescConfig,
    /// The camera's frames are made here, of the virtual obstacles (no real camera).
    pub frames: bool,
    /// The GNSS delivers nothing (a tunnel, the receiver off), and the extra error of bad
    /// reception, m per axis (0: none). For tests: the app's simulator leaves them be.
    pub gnss_off: bool,
    pub gnss_bad: f64,
    phys: Physics,
    vesc: EmulatedVesc,
    sens: SensorGen,
    epoch: Instant,
    tick: u64,
    obstacles: Vec<Obstacle>,
    to_vesc: VecDeque<(u64, Vec<u8>)>,
    from_vesc: VecDeque<u8>,
    out: VecDeque<(u64, Out)>,
    trail: VecDeque<(f64, f64)>,
    fixes: VecDeque<(f64, f64)>,
    /// The obstacle the car touches now, if any.
    touching: Option<Kind>,
    touched: u32,
    /// The true distance driven, m.
    distance: f64,
    /// The simulated LD06 (None: the car has none) and the car's end of its serial line.
    lidar: Option<Ld06>,
    lidar_rx: Receiver,
    lidar_rng: Rng,
    /// Its USB cable is out: no bytes (for tests: the lidar lost while driving).
    pub lidar_unplugged: bool,
}

fn reference_of(r: MagneticReference) -> Reference {
    Reference { declination: r.declination, inclination: r.inclination, strength: r.strength }
}

impl Engine {
    /// A world around `start`, with time 0 at `epoch`. `reference` is the earth's field
    /// there (a typical one if not known), `hard_iron` the phone's own field as the car's
    /// compass calibration has it (none if not calibrated).
    pub fn new(start: Start, cfg: &SimConfig, vesc_cfg: VescConfig, reference: Option<MagneticReference>, hard_iron: Option<[f64; 3]>, seed: u64, epoch: Instant) -> Engine {
        let world = LocalFrame::new(LatLon::new(start.lat, start.lon));
        let gnss = cfg.gnss();
        let mut mag = MagModel { enabled: true, hard_iron: hard_iron.unwrap_or([0.0; 3]), ..MagModel::default() };
        if let Some(r) = reference {
            mag.reference = reference_of(r);
        }
        let car = cfg.car();
        let sens = SensorGen::new(seed, world, &gnss);
        Engine {
            phys: Physics::new(Pose { x: 0.0, y: 0.0, yaw: start.yaw }, car.steer_offset),
            car,
            gnss,
            gyro: GyroModel::default(),
            imu: ImuModel { enabled: true, ..ImuModel::default() },
            mag,
            baro: BaroModel { enabled: true, ..BaroModel::default() },
            camera: CameraModel::default(),
            vesc_cfg: vesc_cfg.checked(),
            frames: !cfg.real_camera,
            gnss_off: false,
            gnss_bad: 0.0,
            vesc: EmulatedVesc::default(),
            sens,
            epoch,
            tick: 0,
            obstacles: Vec::new(),
            to_vesc: VecDeque::new(),
            from_vesc: VecDeque::new(),
            out: VecDeque::new(),
            trail: VecDeque::from([(0.0, 0.0)]),
            fixes: VecDeque::new(),
            touching: None,
            touched: 0,
            distance: 0.0,
            lidar: None,
            lidar_rx: Receiver::default(),
            lidar_rng: Rng::new(seed ^ 0x1d06),
            lidar_unplugged: false,
        }
    }

    /// Put a simulated LD06 on the car (None: take it off).
    pub fn set_lidar(&mut self, model: Option<LidarModel>) {
        let start = self.lidar_rng.uniform() * 360.0;
        self.lidar = model.map(|m| Ld06::new(m, start));
        self.lidar_rx.reset();
    }

    /// Whether the car has the simulated lidar.
    pub fn has_lidar(&self) -> bool {
        self.lidar.is_some()
    }

    /// The simulated time, s.
    pub fn t(&self) -> f64 {
        self.tick as f64 * DT
    }

    /// The Instant of simulated time `t`.
    pub fn at(&self, t: f64) -> Instant {
        self.epoch + Duration::from_secs_f64(t.max(0.0))
    }

    /// The earth's field the magnetometer is made of (for the car's compass).
    pub fn reference(&self) -> MagneticReference {
        let r = self.mag.reference;
        MagneticReference { declination: r.declination, inclination: r.inclination, strength: r.strength }
    }

    /// The local frame: metres east and north of the start.
    pub fn frame(&self) -> LocalFrame {
        self.sens.world
    }

    /// The car's true state.
    pub fn physics(&self) -> &Physics {
        &self.phys
    }

    /// The VESC's tachometer (signed, absolute).
    pub fn tachometer(&self) -> (i32, i32) {
        self.vesc.tachometer()
    }

    /// The true distance driven (m), and what the VESC's tachometer makes of it (m, as the
    /// car's [vesc] gain converts it).
    pub fn odometer(&self) -> (f64, f64) {
        let steps = self.vesc.tachometer().1 as f64;
        (self.distance, steps / crate::vesc::TACHO_PER_EREV * 60.0 / self.vesc_cfg.speed_to_erpm_gain)
    }

    /// Times the car has run into a virtual obstacle.
    pub fn collisions(&self) -> u32 {
        self.touched
    }

    /// What the car touches now (the class the camera gives it).
    pub fn touching(&self) -> Option<&'static str> {
        self.touching.map(Kind::class)
    }

    /// What the VESC was last told: the motor, and the steering angle (rad).
    pub fn commanded(&self) -> (Motor, f64) {
        (self.vesc.motor, self.vesc.commanded_angle(&self.vesc_cfg))
    }

    /// The obstacles there now.
    fn present(&self) -> impl Iterator<Item = &Obstacle> + '_ {
        let t = self.t();
        self.obstacles.iter().filter(move |o| o.active(t))
    }

    /// The smallest gap between the car's outline and an obstacle there now, m (infinite:
    /// none).
    pub fn gap(&self) -> f64 {
        let p = self.phys.pose;
        self.present().map(|o| self.car.outline.gap(&p, o)).fold(f64::INFINITY, f64::min)
    }

    /// The obstacles, with when each is there (for tests).
    pub fn obstacle_list(&self) -> &[Obstacle] {
        &self.obstacles
    }

    /// Put an obstacle anywhere, there from `o.from` to `o.until` (s of the engine's time);
    /// a post stops the car but the camera does not see it. At most [`MAX_OBSTACLES`]: the
    /// oldest go.
    pub fn place(&mut self, o: Obstacle) {
        if self.obstacles.len() >= MAX_OBSTACLES {
            self.obstacles.remove(0);
        }
        self.obstacles.push(o);
    }

    /// The GNSS position jumps by (dx, dy) m and stays off by that (multipath that stays).
    pub fn gnss_jump(&mut self, dx: f64, dy: f64) {
        self.sens.jump = (self.sens.jump.0 + dx, self.sens.jump.1 + dy);
    }

    /// How much the engine holds: bytes and messages on their way, the trail, the fixes
    /// and the car's history (for tests that it stays bounded).
    pub fn held(&self) -> [usize; 6] {
        [self.to_vesc.iter().map(|(_, b)| b.len()).sum(), self.from_vesc.len(), self.out.len(), self.trail.len(), self.fixes.len(), self.phys.history.len()]
    }

    /// Run the world up to time `t` (s). More than [`MAX_CATCH_UP`] behind, it skips ahead
    /// and the car stands still in the gap.
    pub fn advance_to(&mut self, t: f64) {
        if !t.is_finite() {
            return;
        }
        if t - self.t() > MAX_CATCH_UP {
            self.tick = ((t - MAX_CATCH_UP) / DT).floor().max(self.tick as f64) as u64;
        }
        while self.t() + DT <= t {
            self.step();
        }
    }

    /// Bytes from the driver to the VESC (they reach it after the command latency).
    pub fn write(&mut self, bytes: &[u8]) {
        if !bytes.is_empty() {
            self.to_vesc.push_back((self.tick + self.car.cmd_latency, bytes.to_vec()));
        }
    }

    /// The VESC's replies so far, up to `buf`'s length.
    pub fn read(&mut self, buf: &mut [u8]) -> usize {
        let n = buf.len().min(self.from_vesc.len());
        for (i, b) in self.from_vesc.drain(..n).enumerate() {
            buf[i] = b;
        }
        n
    }

    /// Whether the VESC has replies waiting.
    pub fn has_reply(&self) -> bool {
        !self.from_vesc.is_empty()
    }

    /// The sensors' readings that have arrived, oldest first.
    pub fn take_out(&mut self) -> Vec<Out> {
        let mut due = Vec::new();
        while self.out.front().is_some_and(|(t, _)| *t <= self.tick) {
            due.push(self.out.pop_front().unwrap().1);
        }
        // Sent with different latencies: the rest are later, in any order.
        let tick = self.tick;
        let (now, later): (Vec<_>, Vec<_>) = std::mem::take(&mut self.out).into_iter().partition(|(t, _)| *t <= tick);
        due.extend(now.into_iter().map(|(_, o)| o));
        self.out = later.into();
        due
    }

    fn send(&mut self, delay_ticks: u64, o: Out) {
        self.out.push_back((self.tick + delay_ticks, o));
    }

    fn every(&self, hz: f64, phase: u64) -> bool {
        let period = (1.0 / hz / DT).round().max(1.0) as u64;
        self.tick % period == phase % period
    }

    fn step(&mut self) {
        let now = self.t();
        while self.to_vesc.front().is_some_and(|(t, _)| *t <= self.tick) {
            let (_, bytes) = self.to_vesc.pop_front().unwrap();
            let (odometry, current) = (self.phys.v * self.car.odom_scale, self.vesc.current(&self.phys));
            let reply = self.vesc.reads(&bytes, now, &self.vesc_cfg, odometry, current);
            self.from_vesc.extend(reply);
        }
        self.sense(now);
        self.vesc.timeout(now);
        let commanded = self.vesc.commanded_angle(&self.vesc_cfg);
        self.phys.step(&self.car, self.vesc.motor, commanded, |_, _| 0.0, &self.obstacles, now, Held::default(), DT);
        self.vesc.turn(self.phys.v * self.car.odom_scale * self.vesc_cfg.speed_to_erpm_gain, DT);
        self.tick += 1;
        self.after_move();
    }

    fn after_move(&mut self) {
        self.distance += self.phys.v.abs() * DT;
        let p = self.phys.pose;
        if self.trail.back().is_none_or(|&(x, y)| (p.x - x).hypot(p.y - y) >= TRAIL_STEP) {
            self.trail.push_back((p.x, p.y));
            if self.trail.len() > TRAIL_MAX {
                self.trail.pop_front();
            }
        }
        let touching = self.present().find(|o| self.car.outline.gap(&p, o) <= 0.0).map(|o| o.kind);
        if touching.is_some() && self.touching.is_none() {
            self.touched += 1;
            log::warn!("simulator: the car ran into a {} at {:.1} m/s", touching.map_or("", Kind::class), self.phys.v.abs());
        }
        self.touching = touching;
    }

    fn sense(&mut self, now: f64) {
        let stamp = self.at(now);
        if self.every(self.gnss.rate_hz, 2) {
            let epoch = self.epoch;
            let at = |t: f64| epoch + Duration::from_secs_f64(t.max(0.0));
            if let Some(fix) = self.sens.gnss(&self.gnss, now, &self.phys, DT, self.gnss_bad, self.gnss_off, at) {
                self.fixes.push_back(self.sens.world.to_local(LatLon::new(fix.lat, fix.lon)));
                if self.fixes.len() > FIXES_MAX {
                    self.fixes.pop_front();
                }
                self.send(0, Out::Fix(fix));
            }
        }
        if self.gyro.enabled && !self.imu.enabled && self.every(self.gyro.rate_hz, 3) {
            let rate = self.sens.gyro_rate(&self.gyro, self.phys.yaw_rate);
            self.send((self.gyro.latency / DT).round() as u64, Out::YawRate(rate, stamp));
        }
        if self.frames && self.camera.enabled && self.every(self.camera.rate_hz, 5) {
            let present: Vec<Obstacle> = self.present().copied().collect();
            let objects = self.sens.camera(&self.camera, &self.car, self.phys.pose, &present, true);
            let delay = (self.camera.latency / DT).round() as u64;
            self.send(delay, Out::Detections(Detections { stamp, width: 640, height: 480, inference_ms: 80.0, objects }));
            // Daylight.
            let (b, e, iso) = exposure_for(2.5);
            self.send(delay, Out::Lighting(Lighting { stamp, ambient_lux: None, image_brightness: Some(b as f32), exposure_ms: Some(e as f32), iso: Some(iso as i32), torch: false }));
        }
        if self.imu.enabled && self.every(self.imu.rate_hz, 1) {
            let imu = self.sens.imu(&self.imu, &self.gyro, &self.phys, stamp);
            self.send((0.01 / DT).round() as u64, Out::Imu(imu));
        }
        if self.mag.enabled && self.every(self.mag.rate_hz, 4) {
            let current = self.vesc.current(&self.phys);
            let field = self.sens.magnetic(&self.mag, self.phys.pose, current);
            self.send((0.02 / DT).round() as u64, Out::Magnetic(Magnetic { stamp, field }));
        }
        if self.baro.enabled && self.every(self.baro.rate_hz, 6) {
            let p = self.sens.pressure(&self.baro, 0.0, self.phys.v, now);
            self.send(2, Out::Pressure(p, stamp));
        }
        self.sense_lidar(now, stamp);
    }

    /// The lidar's bytes in this tick, through the car's parser. Unplugged, it is powered
    /// off with its cable: what was on the line is gone, and it starts at another angle.
    fn sense_lidar(&mut self, now: f64, stamp: Instant) {
        let Some(l) = self.lidar.as_mut() else { return };
        if self.lidar_unplugged {
            self.lidar_rx.reset();
            return;
        }
        let present: Vec<Obstacle> = self.obstacles.iter().filter(|o| o.active(now)).copied().collect();
        let bytes = l.step(&present, now, self.phys.pose, DT, &mut self.lidar_rng);
        for rev in self.lidar_rx.push(&bytes) {
            self.send(0, Out::Lidar(rev, stamp));
        }
    }

    /// What the camera would see of the virtual obstacles now, to add to a real frame.
    pub fn virtual_detections(&mut self) -> Vec<Detection> {
        let present: Vec<Obstacle> = self.present().copied().collect();
        if present.is_empty() {
            return Vec::new();
        }
        self.sens.camera(&self.camera, &self.car, self.phys.pose, &present, true)
    }

    /// Put an obstacle `ahead` metres in front of the car's bumper, in its path: a cone, a
    /// person or a parked car (seen end-on). It stays there.
    pub fn add_obstacle(&mut self, kind: Kind, ahead: f64) -> Result<(), String> {
        if !(ahead.is_finite() && (0.0..=MAX_AHEAD).contains(&ahead)) {
            return Err(format!("say how far ahead, 0 to {MAX_AHEAD:.0} m"));
        }
        let r = match kind {
            Kind::Cone => 0.15,
            Kind::Person => 0.25,
            Kind::Vehicle => 0.9,
            Kind::Post => return Err("the camera does not see posts".into()),
        };
        let p = self.phys.pose;
        let d = self.car.outline.front_x + ahead + r;
        let c = (p.x + d * p.yaw.cos(), p.y + d * p.yaw.sin());
        if self.obstacles.len() >= MAX_OBSTACLES {
            self.obstacles.remove(0);
        }
        self.obstacles.push(Obstacle { c, r, kind, from: f64::NEG_INFINITY, until: f64::INFINITY });
        Ok(())
    }

    /// Put a piece of wall `ahead` metres in front of the car's bumper, across its path: a
    /// post 3 m wide (a circle as big; its face is within 10 cm of straight across the
    /// car's width). The camera does not see it; the lidar does.
    pub fn add_wall(&mut self, ahead: f64) -> Result<(), String> {
        if !(ahead.is_finite() && (0.0..=MAX_AHEAD).contains(&ahead)) {
            return Err(format!("say how far ahead, 0 to {MAX_AHEAD:.0} m"));
        }
        let r = WALL_RADIUS;
        let p = self.phys.pose;
        let d = self.car.outline.front_x + ahead + r;
        self.place(Obstacle::post((p.x + d * p.yaw.cos(), p.y + d * p.yaw.sin()), r));
        Ok(())
    }

    pub fn clear_obstacles(&mut self) {
        self.obstacles.clear();
    }

    /// The virtual obstacles, for the map.
    pub fn obstacles(&self) -> Vec<SimObject> {
        self.present().map(|o| SimObject { class: o.kind.class().to_string(), x: o.c.0, y: o.c.1, r: o.r }).collect()
    }

    /// Where the car has been (every 30 cm, the last ones), at most `max` points.
    pub fn trail(&self, max: usize) -> Vec<(f64, f64)> {
        thin(self.trail.iter().copied(), self.trail.len(), max)
    }

    /// The last GPS fixes given to the car, in the local frame.
    pub fn fixes(&self) -> Vec<(f64, f64)> {
        self.fixes.iter().copied().collect()
    }
}

/// At most `max` of `n` points, evenly spread, always with the last.
pub fn thin(points: impl Iterator<Item = (f64, f64)>, n: usize, max: usize) -> Vec<(f64, f64)> {
    if max == 0 {
        return Vec::new();
    }
    let step = n.div_ceil(max).max(1);
    let mut out: Vec<(f64, f64)> = Vec::with_capacity(max + 1);
    let mut last = None;
    for (i, p) in points.enumerate() {
        if i % step == 0 {
            out.push(p);
        }
        last = Some((i, p));
    }
    if let Some((i, p)) = last {
        if i % step != 0 {
            if out.len() >= max {
                out.pop();
            }
            out.push(p);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use robocar_core::msgs::Cmd;
    use robocar_core::vesc::{Reply, VescDriver};

    fn engine(cfg: &SimConfig) -> Engine {
        Engine::new(Start { lat: 32.88, lon: -117.23, yaw: 0.0 }, cfg, VescConfig::default(), None, None, 1, Instant::now())
    }

    #[test]
    fn drives_when_told_and_the_sensors_follow() {
        let mut e = engine(&SimConfig { gps_noise: 0.0, ..SimConfig::default() });
        let mut drv = VescDriver::new(e.vesc_cfg.clone(), 0.0);
        let mut buf = [0u8; 4096];
        let (mut fixes, mut imu, mut mag, mut baro, mut speed) = (0, 0, 0, 0, 0.0);
        for i in 0..200 {
            let t = i as f64 * 0.05;
            e.write(&drv.command(Cmd { speed: 1.0, steer: 0.0 }, t));
            e.write(&drv.poll(t));
            e.advance_to(t + 0.05);
            let n = e.read(&mut buf);
            for r in drv.on_bytes(&buf[..n], t) {
                if let Reply::Telemetry(tl) = r {
                    speed = tl.speed;
                }
            }
            for o in e.take_out() {
                match o {
                    Out::Fix(_) => fixes += 1,
                    Out::Imu(_) => imu += 1,
                    Out::Magnetic(_) => mag += 1,
                    Out::Pressure(..) => baro += 1,
                    _ => {}
                }
            }
        }
        let p = e.physics().pose;
        assert!((speed - 1.0).abs() < 0.02, "{speed}");
        assert!((p.x - 9.6).abs() < 0.5 && p.y.abs() < 0.2, "{p:?}");
        assert!((9..=11).contains(&fixes) && imu > 900 && mag > 450 && baro > 90, "{fixes} {imu} {mag} {baro}");
        // The tachometer agrees with the distance.
        let metres = e.tachometer().0 as f64 / crate::vesc::TACHO_PER_EREV * 60.0 / e.vesc_cfg.speed_to_erpm_gain;
        assert!((metres - p.x).abs() < 0.05, "{metres} vs {}", p.x);
        // The last fix is where the car was (perfect GPS, 0.3 s late).
        let last = *e.fixes().last().unwrap();
        assert!((last.0 - p.x).abs() < 1.5, "{last:?}");
    }

    #[test]
    fn a_long_pause_is_skipped_and_nonsense_times_ignored() {
        let mut e = engine(&SimConfig::default());
        e.advance_to(f64::NAN);
        e.advance_to(-5.0);
        assert_eq!(e.t(), 0.0);
        e.advance_to(3600.0);
        assert!(e.t() <= 3600.0 && e.t() > 3600.0 - 0.01);
        e.advance_to(f64::INFINITY);
        assert!(e.t() < 3601.0);
    }

    #[test]
    fn obstacles_ahead_and_virtual_detections() {
        let mut e = engine(&SimConfig::default());
        e.camera.miss = 0.0;
        assert!(e.add_obstacle(Kind::Person, -1.0).is_err());
        assert!(e.add_obstacle(Kind::Person, f64::NAN).is_err());
        assert!(e.add_obstacle(Kind::Post, 2.0).is_err());
        e.add_obstacle(Kind::Person, 3.0).unwrap();
        let o = e.obstacles();
        assert_eq!(o.len(), 1);
        assert!((o[0].x - (0.45 + 3.0 + 0.25)).abs() < 1e-9 && o[0].y.abs() < 1e-9);
        let d = e.virtual_detections();
        assert_eq!(d.len(), 1);
        assert!(d[0].in_path && (d[0].distance - 3.05).abs() < 0.4, "{d:?}");
        for _ in 0..30 {
            e.add_obstacle(Kind::Cone, 10.0).unwrap();
        }
        assert_eq!(e.obstacles().len(), MAX_OBSTACLES);
        e.clear_obstacles();
        assert!(e.virtual_detections().is_empty());
    }

    #[test]
    fn thinning() {
        let pts = |n: usize| (0..n).map(|i| (i as f64, 0.0));
        assert!(thin(pts(0), 0, 10).is_empty());
        assert_eq!(thin(pts(5), 5, 10).len(), 5);
        assert!(thin(pts(5), 5, 0).is_empty());
        for (n, max) in [(1000, 10), (1001, 10), (7, 3), (2, 1), (3000, 300)] {
            let t = thin(pts(n), n, max);
            assert!(t.len() <= max && !t.is_empty(), "{n} {max}: {}", t.len());
            assert_eq!(t.last().unwrap().0, (n - 1) as f64, "{n} {max}");
        }
    }
}
