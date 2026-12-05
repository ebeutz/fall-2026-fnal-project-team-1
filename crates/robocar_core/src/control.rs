//! Everything the car decides, without threads: the controller, the navigator and the
//! safety governor, and what passes between them (the topics of the Raspberry Pi
//! version). [`crate::car::Car`] wraps it in a mutex and calls [`Control::tick`] 20 times a
//! second; the closed-loop tests (`tests/drive`) call the same methods on simulated time.
//!
//! One cycle: the controller's command, then the navigator's (with the governor's state
//! of the cycle before), then the governor picks one and limits its speed. On the Pi these
//! were three processes on their own timers, so a command took up to a cycle per hop.
//!
//! The phone's own sensors, new on the phone, come in here too:
//! * the accelerometer and gyroscope ([`Control::on_imu`]): standing still (the gyroscope's
//!   bias), wheel slip, impacts (emergency stop) and stalls (the route pauses, the
//!   controller's throttle is ignored until released), see `robocar_autonomy::inertial`;
//! * the magnetometer ([`Control::on_magnetic`]): a heading before the car has moved, see
//!   `robocar_autonomy::compass`;
//! * the barometer ([`Control::on_pressure`]) with the tilt: the slope, for braking
//!   downhill and the stall watch uphill, see `robocar_autonomy::grade`;
//! * the light ([`Control::on_lighting`]): slower in the dark, routes wait when it is too
//!   dark for the camera, see `robocar_autonomy::lighting`.
//!
//! What the car should say about them (an impact, a stall, the light changing) is queued
//! in [`Control::take_alerts`] for the voice, the screen and the website.

use crate::config::Config;
use crate::msgs::{Cmd, Detections, Fix, Gamepad, Imu, Lighting, Magnetic, MagneticReference};
use crate::navigator::{NavStatus, Navigator};
use crate::obstacles::{self, Radii};
use crate::safety::{Governor, SafetyStatus};
use crate::teleop::Teleop;
use robocar_autonomy::compass::{Compass, CompassParams, Reference};
use robocar_autonomy::grade::Grade;
use robocar_autonomy::inertial::{Motion, MotionParams, MotionWatch, G};
use robocar_autonomy::lighting::{blur_speed, Light, LightWatch};
use std::path::PathBuf;
use std::time::Instant;

/// The phone's gyroscope is used for the yaw rate while it reported within this long, s.
pub const GYRO_FRESH: f64 = 0.2;

pub struct Control {
    /// Times are seconds since this.
    epoch: Instant,
    pub cfg: Config,
    pub teleop: Teleop,
    pub governor: Governor,
    pub navigator: Navigator,
    radii: Radii,
    /// The gyroscope's yaw rate (rad/s, counter-clockwise) and when it was measured.
    gyro: Option<(f64, f64)>,
    safety: SafetyStatus,
    motion: MotionWatch,
    pub compass: Compass,
    grade: Grade,
    light: LightWatch,
    /// The latest exposure time of the camera, ms.
    exposure_ms: Option<f64>,
    /// The wheels' last speed and when (for their acceleration).
    wheels: Option<(f64, f64)>,
    motor_current: f64,
    /// The speed last sent to the VESC.
    asked: f64,
    /// Stalled: no throttle until the driver lets go.
    stall_hold: bool,
    alerts: Vec<String>,
}

impl Control {
    /// Route files are read from and recordings saved to `routes`. `epoch` is the start of
    /// the clock: any Instant before every one passed in.
    pub fn new(cfg: Config, routes: PathBuf, epoch: Instant) -> Control {
        Control {
            epoch,
            teleop: Teleop::default(),
            governor: Governor::new(cfg.safety.clone()),
            navigator: Navigator::new(cfg.navigator.clone(), routes),
            radii: Radii::from(&cfg.safety),
            gyro: None,
            safety: SafetyStatus::default(),
            motion: MotionWatch::new(MotionParams { impact_accel: cfg.safety.impact_accel, stall_time: cfg.safety.stall_time, min_speed: cfg.safety.min_speed, ..MotionParams::default() }),
            compass: Compass::new(CompassParams::default()),
            grade: Grade::new(),
            light: LightWatch::default(),
            exposure_ms: None,
            wheels: None,
            motor_current: 0.0,
            asked: 0.0,
            stall_hold: false,
            alerts: Vec::new(),
            cfg,
        }
    }

    /// Something to tell the people around (the voice, the screen, the website).
    fn alert(&mut self, text: String) {
        log::warn!("{text}");
        self.alerts.push(text);
    }

    /// What happened since the last call that the car should say.
    pub fn take_alerts(&mut self) -> Vec<String> {
        std::mem::take(&mut self.alerts)
    }

    /// An accelerometer and gyroscope sample in the car's level frame.
    pub fn on_imu(&mut self, s: &Imu) {
        let t = self.secs(s.stamp);
        if s.yaw_rate.is_finite() {
            self.gyro = Some((s.yaw_rate, t));
            self.compass.on_gyro(t, s.yaw_rate - self.navigator.estimator().gyro_bias());
        }
        self.grade.on_tilt(t, s.pitch);
        if let Some(m) = self.motion.on_imu(t, s.accel, s.yaw_rate) {
            self.on_motion(m, t);
        }
    }

    /// A magnetometer sample in the car's level frame.
    pub fn on_magnetic(&mut self, m: &Magnetic) {
        let t = self.secs(m.stamp);
        let speed = self.wheels.map_or(0.0, |w| w.1);
        if let Some((yaw, var)) = self.compass.on_field(t, m.field, self.motor_current, speed) {
            self.navigator.on_compass(t, yaw, var);
        }
    }

    /// The earth's field where the car is (from the World Magnetic Model).
    pub fn set_magnetic_reference(&mut self, r: MagneticReference) {
        self.compass.set_reference(Reference { declination: r.declination, inclination: r.inclination, strength: r.strength });
    }

    /// The barometer, hPa.
    pub fn on_pressure(&mut self, hpa: f64, stamp: Instant) {
        let t = self.secs(stamp);
        self.grade.on_pressure(t, hpa);
    }

    /// The motor current the VESC reports, A.
    pub fn on_motor_current(&mut self, amps: f64) {
        if amps.is_finite() {
            self.motor_current = amps;
        }
    }

    /// How light it is.
    pub fn on_lighting(&mut self, l: &Lighting) {
        let t = self.secs(l.stamp);
        let f = |v: Option<f32>| v.map(f64::from).filter(|v| v.is_finite());
        self.exposure_ms = f(l.exposure_ms);
        if let Some(class) = self.light.update(t, f(l.image_brightness), f(l.exposure_ms), l.iso.map(f64::from), f(l.ambient_lux), l.torch) {
            let text = match class {
                Light::Day => "Daylight again: normal speed.".to_string(),
                Light::Dusk => "It is getting dark: driving slower.".to_string(),
                Light::Night => "It is dark: driving slowly.".to_string(),
                Light::TooDark if l.torch => "Very dark: driving slowly by the headlight.".to_string(),
                Light::TooDark => "Too dark for the camera: routes wait.".to_string(),
            };
            self.alert(text);
        }
    }

    /// The light's class now (None: not known, no news for a while).
    pub fn light(&self, now: Instant) -> Option<Light> {
        self.light.class(self.secs(now))
    }

    /// The light's speed limit (m/s; infinite: none) and the reaction time it adds.
    fn light_limits(&self, now: f64) -> (f64, f64, Option<String>) {
        let c = &self.cfg.safety;
        let class = self.light.class(now);
        let blur = self.exposure_ms.map_or(f64::INFINITY, |e| blur_speed(c.blur_px, c.blur_distance, e, c.focal_px));
        let extra = if matches!(class, Some(Light::Night | Light::TooDark)) { c.night_reaction_time } else { 0.0 };
        let dark = (class == Some(Light::TooDark) && !self.light.torch()).then(|| "waiting: too dark for the camera (turn the headlight on, or drive by controller)".to_string());
        (blur, extra, dark)
    }

    fn on_motion(&mut self, m: Motion, t: f64) {
        match m {
            Motion::Impact { speed, accel } => {
                if !self.governor.estop() {
                    let why = format!("impact at {speed:.1} m/s ({:.1} g): something the camera did not see?", accel / G);
                    self.governor.estop_because(&why, t);
                    self.alert(format!("Impact! Emergency stop. ({why})"));
                }
            }
            Motion::Stalled => {
                self.stall_hold = true;
                self.navigator.pause_for("paused: the car does not move although driven (a kerb, a wall, a slope too steep?); 'resume' to try again");
                self.alert("Stalled: the car does not move. Stopping.".into());
            }
            Motion::Standing { mean_rate, var, .. } => self.navigator.on_standing(t, mean_rate, var),
        }
    }

    /// `t` in seconds since the epoch.
    pub fn secs(&self, t: Instant) -> f64 {
        t.saturating_duration_since(self.epoch).as_secs_f64()
    }

    pub fn on_fix(&mut self, fix: &Fix, now: Instant) {
        let measured = self.secs(fix.measured());
        let now = self.secs(now);
        self.navigator.on_fix(fix, measured.min(now), now);
    }

    /// The phone's gyroscope about the vertical (rad/s, counter-clockwise), measured at
    /// `stamp`.
    pub fn on_yaw_rate(&mut self, rate: f64, stamp: Instant) {
        if rate.is_finite() {
            let t = self.secs(stamp);
            self.gyro = Some((rate, t));
            self.compass.on_gyro(t, rate - self.navigator.estimator().gyro_bias());
        }
    }

    /// The controller's state. B engages the emergency stop.
    pub fn on_gamepad(&mut self, pad: Gamepad, now: Instant) {
        let now = self.secs(now);
        if self.teleop.on_gamepad(pad, now) && !self.governor.estop() {
            log::warn!("B pressed on the controller");
            self.governor.set_estop(true, now);
        }
    }

    /// A camera frame's objects: the obstacles of the governor and the navigator, and the
    /// people in the path.
    pub fn on_detections(&mut self, d: &Detections, now: Instant) {
        let (now, captured) = (self.secs(now), self.secs(d.stamp));
        let points = obstacles::points(d, &self.radii);
        self.governor.on_frame(points.clone(), obstacles::nearest_person_in_path(d), d.people_checked(), captured, now);
        self.navigator.on_frame(points, d.inference_ms, now);
    }

    /// Telemetry from the VESC: the speed (m/s) and the steering angle last sent (rad).
    /// The yaw rate is the gyroscope's while it reports (it also sees the wheels slip and
    /// the steering trim), else the steering angle's on the bicycle model, as on the Pi.
    ///
    /// On a slope the odometry counts the horizontal part of the distance. The wheels'
    /// speed also feeds the motion watch (slip, stalls, standing) and the slope.
    pub fn on_odometry(&mut self, speed: f64, steer: f64, now: Instant) {
        let now = self.secs(now);
        if !speed.is_finite() {
            return;
        }
        let (yaw_rate, gyro) = match self.gyro {
            Some((rate, at)) if (now - at).abs() < GYRO_FRESH => (rate, true),
            _ => (speed * steer.tan() / self.cfg.vesc.wheelbase.max(0.01), false),
        };
        let (ds, accel) = match self.wheels {
            Some((t0, v0)) if now > t0 => (speed * (now - t0).min(0.5), (speed - v0) / (now - t0)),
            _ => (0.0, 0.0),
        };
        self.wheels = Some((now, speed));
        self.grade.on_travel(now, ds, accel);
        let grade = self.grade.grade(now);
        self.motion.set_grade(grade);
        self.governor.set_grade(grade);
        if let Some(m) = self.motion.on_wheels(now, speed, self.asked) {
            self.on_motion(m, now);
        }
        let slip = self.motion.slipping(now);
        let horizontal = speed / (1.0 + grade.unwrap_or(0.0).powi(2)).sqrt();
        self.navigator.on_odom(horizontal, yaw_rate, gyro, slip, now);
    }

    /// Engage (true) or release (false) the emergency stop.
    pub fn set_estop(&mut self, on: bool, now: Instant) {
        let now = self.secs(now);
        self.governor.set_estop(on, now);
    }

    /// A navigator command; its answer is also the navigator's status message.
    pub fn command(&mut self, text: &str) -> Result<String, String> {
        self.navigator.command(text)
    }

    /// One control cycle: the command for the VESC, if any.
    pub fn tick(&mut self, now: Instant) -> Option<Cmd> {
        let now = self.secs(now);
        let (limit, extra, dark) = self.light_limits(now);
        let why = match self.light.class(now) {
            Some(Light::Dusk) => "dusk",
            Some(Light::Night) => "dark",
            Some(Light::TooDark) => "very dark",
            _ => "long exposures",
        };
        self.governor.set_light(limit, extra, why);
        self.navigator.set_dark(dark);
        if let Some(c) = self.teleop.tick(&self.cfg.teleop, now) {
            self.governor.on_teleop(c, now);
        }
        self.navigator.on_safety(self.safety.state, self.governor.estop(), now);
        if let Some(c) = self.navigator.tick(now) {
            self.governor.on_nav(c, now);
        }
        let mut out = self.governor.tick(now);
        // Stalled: no throttle until the driver asks for nothing (lets go of the stick,
        // or the route is paused).
        if self.stall_hold {
            if out.status.requested_speed.abs() < 0.01 {
                self.stall_hold = false;
            } else if let Some(c) = &mut out.cmd {
                c.speed = 0.0;
                out.status.speed = 0.0;
                out.status.reason = "stalled: let go of the throttle to drive again".into();
            }
        }
        self.asked = out.cmd.map_or(0.0, |c| c.speed);
        self.safety = out.status;
        out.cmd
    }

    /// Status lines about the phone's own sensors, for the screen.
    pub fn sensor_lines(&self, now: Instant) -> Vec<String> {
        let t = self.secs(now);
        let est = self.navigator.estimator();
        let mut lines = Vec::new();
        if est.position().is_some() {
            lines.push(format!("position ±{:.1} m, heading ±{:.0}°, gyro bias {:+.2}°/s", est.position_error(), est.yaw_sigma().to_degrees().min(999.0), est.gyro_bias().to_degrees()));
        }
        lines.push(self.compass.quality().describe());
        lines.push(self.grade.describe(t));
        lines.push(match self.light.class(t) {
            Some(l) => format!("light: {}{}", l.name(), if self.light.torch() { ", headlight on" } else { "" }),
            None => "light: not known".into(),
        });
        lines
    }

    /// The compass's state in a few words.
    pub fn compass_line(&self) -> String {
        self.compass.quality().describe()
    }

    /// The light's state in a word or two.
    pub fn light_line(&self, now: Instant) -> String {
        self.light.class(self.secs(now)).map_or("not known", |l| l.name()).to_string()
    }

    /// The governor's status after the last cycle.
    pub fn safety_status(&self) -> &SafetyStatus {
        &self.safety
    }

    pub fn nav_status(&self, now: Instant) -> NavStatus {
        self.navigator.status(self.secs(now))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use robocar_autonomy::codes::safety as st;
    use std::time::Duration;

    #[test]
    fn the_controller_drives_through_the_governor() {
        let dir = tempfile::tempdir().unwrap();
        let t0 = Instant::now();
        let at = |s: f64| t0 + Duration::from_secs_f64(s);
        let mut c = Control::new(Config::default(), dir.path().to_path_buf(), t0);
        let pad = Gamepad { connected: true, lb: true, left_y: 1.0, ..Default::default() };
        c.on_gamepad(pad, at(0.0));
        // No camera yet: held.
        assert_eq!(c.tick(at(0.0)), Some(Cmd::default()));
        assert_eq!(c.safety_status().state, st::NO_SCAN);
        let frame = Detections { stamp: at(0.0), width: 640, height: 480, inference_ms: 80.0, objects: Vec::new() };
        c.on_detections(&frame, at(0.05));
        c.on_gamepad(pad, at(0.05));
        assert_eq!(c.tick(at(0.05)), Some(Cmd { speed: 1.0, steer: 0.0 }));
        assert_eq!(c.safety_status().source, "teleop");
        // B: the emergency stop.
        c.on_gamepad(Gamepad { b: true, ..pad }, at(0.1));
        assert_eq!(c.tick(at(0.1)), Some(Cmd::default()));
        assert!(c.governor.estop());
    }
}
