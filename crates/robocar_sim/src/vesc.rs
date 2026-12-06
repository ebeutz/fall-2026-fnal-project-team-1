//! The VESC as the driver sees it: it reads the driver's frames (the real protocol, through
//! `robocar_hw::vesc`), runs the motor in closed-loop speed (braking at 0 rpm, letting go on
//! zero current and after its own command timeout), holds the servo where it was told, and
//! answers COMM_GET_VALUES with the motor's ERPM, current and tachometer and
//! COMM_FW_VERSION.

use crate::physics::Physics;
use robocar_core::config::VescConfig;
use robocar_hw::vesc::{self as proto, Command, Decoder, Values};

/// The firmware's lowest regulated speed (`s_pid_min_erpm`): asked for less, it brakes.
pub const MIN_ERPM: f64 = 900.0;
/// The firmware's own command timeout: the motor is released after this, s.
pub const FIRMWARE_TIMEOUT: f64 = 1.0;
/// The tachometer counts this many steps per electrical revolution (the firmware's count:
/// six commutations).
pub const TACHO_PER_EREV: f64 = 6.0;
/// The battery the emulated VESC reports, V.
pub const VOLTAGE: f64 = 12.0;

/// What the motor does.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Motor {
    /// Closed-loop speed, m/s. At 0 (and below the firmware's lowest ERPM) the VESC brakes
    /// and holds the motor.
    Speed(f64),
    /// No current: the car rolls.
    Coast,
}

/// The emulated VESC.
#[derive(Debug)]
pub struct EmulatedVesc {
    dec: Decoder,
    pub motor: Motor,
    /// When the last motor command arrived (for the firmware's timeout), s.
    pub last_motor: Option<f64>,
    /// The servo position last told (0..1).
    pub servo: Option<f64>,
    /// The tachometer: steps of the motor (signed, and their sum regardless of direction).
    tacho: f64,
    tacho_abs: f64,
}

impl Default for EmulatedVesc {
    fn default() -> Self {
        EmulatedVesc { dec: Decoder::default(), motor: Motor::Coast, last_motor: None, servo: None, tacho: 0.0, tacho_abs: 0.0 }
    }
}

impl EmulatedVesc {
    /// The motor's phase current, A: about 4 A per m/s² the motor gives (a 3 kg car), 1 A to
    /// roll; nothing while it coasts.
    pub fn current(&self, phys: &Physics) -> f64 {
        if self.motor == Motor::Coast {
            0.0
        } else {
            4.0 * phys.motor_accel.abs() + if phys.v.abs() > 0.05 { 1.0 } else { 0.0 }
        }
    }

    /// The firmware's command timeout at `now`: the motor is let go.
    pub fn timeout(&mut self, now: f64) {
        if self.last_motor.is_some_and(|t| now - t > FIRMWARE_TIMEOUT) {
            self.motor = Motor::Coast;
            self.last_motor = None;
        }
    }

    /// The steering angle the servo is told, rad (straight before any command).
    pub fn commanded_angle(&self, cfg: &VescConfig) -> f64 {
        self.servo.map_or(0.0, |s| cfg.angle_for_servo(s))
    }

    /// The motor turned at `erpm` for `dt` seconds: the tachometer counts it.
    pub fn turn(&mut self, erpm: f64, dt: f64) {
        let steps = erpm / 60.0 * TACHO_PER_EREV * dt;
        if steps.is_finite() {
            self.tacho += steps;
            self.tacho_abs += steps.abs();
        }
    }

    /// The tachometer as the VESC reports it: (signed, absolute) steps.
    pub fn tachometer(&self) -> (i32, i32) {
        let clamp = |v: f64| v.round().clamp(i32::MIN as f64, i32::MAX as f64) as i32;
        (clamp(self.tacho), clamp(self.tacho_abs))
    }

    /// The VESC reads `bytes` from the driver at `now`: its replies. `odometry` is the
    /// speed the wheels' rotation stands for (m/s: the true speed times slip and odometry
    /// error), `current` the motor's current.
    pub fn reads(&mut self, bytes: &[u8], now: f64, cfg: &VescConfig, odometry: f64, current: f64) -> Vec<u8> {
        let mut reply = Vec::new();
        for p in self.dec.push(bytes) {
            match Command::parse(&p) {
                Some(Command::SetRpm(erpm)) => {
                    self.motor = if erpm.abs() < MIN_ERPM { Motor::Speed(0.0) } else { Motor::Speed(cfg.speed_for_erpm(erpm)) };
                    self.last_motor = Some(now);
                }
                Some(Command::SetCurrent(_)) => {
                    self.motor = Motor::Coast;
                    self.last_motor = Some(now);
                }
                Some(Command::SetServoPos(s)) => self.servo = Some(s),
                Some(Command::GetValues) => {
                    let erpm = odometry * cfg.speed_to_erpm_gain + cfg.speed_to_erpm_offset;
                    let (tachometer, tachometer_abs) = self.tachometer();
                    reply.extend(proto::encode(&Values { erpm: erpm.round(), voltage_input: VOLTAGE, current_motor: current, tachometer, tachometer_abs, ..Default::default() }.payload()));
                }
                Some(Command::FwVersion) => reply.extend(proto::encode(&proto::FwVersion { major: 6, minor: 2, hw_name: "60".into() }.payload())),
                _ => {}
            }
        }
        reply
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use robocar_core::msgs::Cmd;
    use robocar_core::vesc::{Reply, VescDriver};

    #[test]
    fn answers_the_real_driver() {
        let cfg = VescConfig::default();
        let mut vesc = EmulatedVesc::default();
        let mut drv = VescDriver::new(cfg.clone(), 0.0);
        let phys = Physics::default();
        let reply = vesc.reads(&drv.hello(), 0.0, &cfg, 0.0, 0.0);
        assert!(matches!(drv.on_bytes(&reply, 0.0).as_slice(), [Reply::Firmware(_)]));
        // 1 m/s and a little left.
        vesc.reads(&drv.command(Cmd { speed: 1.0, steer: 0.1 }, 0.1), 0.1, &cfg, 0.0, 0.0);
        assert_eq!(vesc.motor, Motor::Speed(cfg.speed_for_erpm(cfg.speed_to_erpm_gain + cfg.speed_to_erpm_offset)));
        assert!((vesc.commanded_angle(&cfg) - 0.1).abs() < 1e-3);
        // A stop is a brake, zero current a coast; the firmware lets go after 1 s.
        vesc.reads(&drv.command(Cmd { speed: 0.0, steer: 0.0 }, 0.2), 0.2, &cfg, 0.0, 0.0);
        assert_eq!(vesc.motor, Motor::Speed(0.0));
        vesc.timeout(1.1);
        assert_eq!(vesc.motor, Motor::Speed(0.0));
        vesc.timeout(1.21);
        assert_eq!(vesc.motor, Motor::Coast);
        assert_eq!(vesc.current(&phys), 0.0);
        // Telemetry: the ERPM of 2 m/s and the tachometer of 10 m at that speed.
        let erpm = 2.0 * cfg.speed_to_erpm_gain;
        for _ in 0..1000 {
            vesc.turn(erpm, 0.005);
        }
        let mut got = None;
        let ask = drv.poll(2.0);
        let reply = vesc.reads(&ask, 2.0, &cfg, 2.0, 3.5);
        for r in drv.on_bytes(&reply, 2.0) {
            if let Reply::Telemetry(t) = r {
                got = Some(t);
            }
        }
        let t = got.expect("telemetry");
        assert!((t.speed - 2.0).abs() < 1e-3, "{}", t.speed);
        assert_eq!(t.values.current_motor, 3.5);
        assert_eq!(t.values.voltage_input, VOLTAGE);
        let metres = t.values.tachometer as f64 / TACHO_PER_EREV * 60.0 / cfg.speed_to_erpm_gain;
        assert!((metres - 10.0).abs() < 0.01, "{metres}");
        assert_eq!(t.values.tachometer, t.values.tachometer_abs);
        // Backwards: the signed count goes down, the absolute one up.
        vesc.turn(-erpm, 0.5);
        let (s, a) = vesc.tachometer();
        assert!(s < t.values.tachometer && a > t.values.tachometer_abs);
        vesc.turn(f64::NAN, 1.0);
        vesc.turn(f64::INFINITY, 1.0);
        assert_eq!(vesc.tachometer(), (s, a), "nonsense is not counted");
    }

    #[test]
    fn garbage_is_ignored() {
        let cfg = VescConfig::default();
        let mut vesc = EmulatedVesc::default();
        let noise: Vec<u8> = (0..2000u32).map(|i| (i.wrapping_mul(2654435761) >> 13) as u8).collect();
        let _ = vesc.reads(&noise, 0.0, &cfg, 0.0, 0.0);
        assert_eq!(vesc.motor, Motor::Coast);
    }
}
