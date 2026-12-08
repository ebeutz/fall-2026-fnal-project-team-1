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
//!   bias), wheel slip and stalls (the route pauses, the controller's throttle is ignored
//!   until released), see `robocar_autonomy::inertial`;
//! * the magnetometer ([`Control::on_magnetic`]): a heading before the car has moved, see
//!   `robocar_autonomy::compass`;
//! * the barometer ([`Control::on_pressure`]) with the tilt: the slope, for braking
//!   downhill and the stall watch uphill, see `robocar_autonomy::grade`;
//! * the light ([`Control::on_lighting`]): slower in the dark, routes wait when it is too
//!   dark for the camera, see `robocar_autonomy::lighting`.
//!
//! What the car should say about them (a stall, the light changing) is queued
//! in [`Control::take_alerts`] for the voice, the screen and the website.
//!
//! Last in each cycle, the steering by the gyroscope (`robocar_autonomy::steering`): the
//! governor's command asks for a steering angle, a circle; the servo command sent is
//! corrected until the gyroscope measures the yaw rate of that circle, and the servo's
//! trim and the steering's gain are learnt from it. By controller, a centred stick also
//! holds the heading. The governor and the navigator get the steering's real reach.

use crate::config::{Config, ConeMode, PeopleMode};
use crate::msgs::{CameraGround, Cmd, Detections, Fix, Gamepad, Imu, Lighting, Magnetic, MagneticReference};
use crate::navigator::{NavObstacles, NavStatus, Navigator};
use crate::obstacles::{self, Radii};
use crate::safety::{CameraView, Governor, SafetyStatus};
use crate::remote::{Remote, RemoteInput, RemoteView};
use crate::teleop::Teleop;
use robocar_autonomy::compass::{Compass, CompassParams, Reference};
use robocar_autonomy::grade::Grade;
use robocar_autonomy::inertial::{Motion, MotionParams, MotionWatch};
use robocar_autonomy::lighting::{blur_speed, Light, LightWatch};
use robocar_autonomy::steering::{HeadingHold, SideSlope, SteerInput, SteeringLoop, SteeringParams};
use std::path::PathBuf;
use std::time::Instant;

/// Settings changed while running (`Control::reconfigure`).
mod reconfigure;

/// A command slower than this is not "driving" for the stall watch, m/s: the wheels' speed
/// cannot tell it from standing still.
pub const STALL_MIN_SPEED: f64 = 0.1;

/// The phone's gyroscope is used for the yaw rate while it reported within this long, s.
pub const GYRO_FRESH: f64 = 0.2;

pub struct Control {
    /// Times are seconds since this.
    epoch: Instant,
    pub cfg: Config,
    pub teleop: Teleop,
    /// The website's drive page: after the controller, before the navigator.
    pub remote: Remote,
    /// Who fed the governor's manual channel last: "teleop" (the controller) or "web".
    manual: &'static str,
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
    /// The steering by the gyroscope, the controller's heading hold, the road's side slope.
    pub steering: SteeringLoop,
    hold: HeadingHold,
    side: SideSlope,
    /// The gyroscope's readings since the last cycle: sum and count.
    gyro_sum: (f64, u32),
    /// When the driver was last told to straighten the wheels (turning blind).
    blind_said: Option<f64>,
}

/// "Turning blind: straighten the wheels" is said again after this long at the soonest, s.
const BLIND_REPEAT: f64 = 10.0;

/// What the car says (and shows) when something happens to it.
const STALL_ALERT: &str = "Stalled: the car does not move. Stopping.";
const BLIND_ALERT: &str = "Turning blind: straighten the wheels.";
const STEERING_ALERT: &str = "Steering: the gyroscope turns against the steering; correction off until 'reset steering'.";

/// What the car says when the light changes to `class` (`torch`: the headlight is on).
fn light_alert(class: Light, torch: bool) -> &'static str {
    match class {
        Light::Day => "Daylight again: normal speed.",
        Light::Dusk => "It is getting dark: driving slower.",
        Light::Night => "It is dark: driving slowly.",
        Light::TooDark if torch => "Very dark: driving slowly by the headlight.",
        Light::TooDark => "Too dark for the camera: routes wait.",
    }
}

/// What the car says at the start, and when the settings change, about what it does for
/// people and traffic cones (`[safety] people`, `cones`): `old` is what was in force
/// (None at the start, when only a protection that is off is told).
pub fn protection_alerts(old: Option<(PeopleMode, ConeMode)>, people: PeopleMode, cones: ConeMode) -> Vec<&'static str> {
    let mut out = Vec::new();
    let (was_people, was_cones) = old.unwrap_or_default();
    if people != was_people {
        out.push(match people {
            PeopleMode::Stop => "Stopping for people again.",
            PeopleMode::Around => "Warning: not stopping for people. Going around them on routes.",
            PeopleMode::Obstacle => "Warning: not stopping for people.",
            PeopleMode::Ignore => "Warning: ignoring people. The car will drive into them.",
        });
    }
    if cones != was_cones {
        match (was_cones, cones) {
            (_, ConeMode::Ignore) => out.push("Warning: ignoring traffic cones. The car will drive into them."),
            (ConeMode::Ignore, _) => out.push("Braking for traffic cones again."),
            // Going around them or waiting behind them: braked for either way.
            _ => {}
        }
    }
    out
}

/// Every sentence `Control` can say, and the car's headlight switch (for the test that
/// they read as sentences).
#[cfg(test)]
pub(crate) fn every_alert() -> Vec<String> {
    let lights = [Light::Day, Light::Dusk, Light::Night, Light::TooDark].into_iter().flat_map(|l| [light_alert(l, false), light_alert(l, true)]);
    let headlight = crate::headlight::every_sentence();
    let people = [PeopleMode::Stop, PeopleMode::Around, PeopleMode::Obstacle, PeopleMode::Ignore];
    let cones = [ConeMode::Around, ConeMode::Obstacle, ConeMode::Ignore];
    let modes: Vec<(PeopleMode, ConeMode)> = people.iter().flat_map(|&p| cones.iter().map(move |&c| (p, c))).collect();
    let protections = modes.iter().flat_map(|&old| modes.iter().flat_map(move |&(p, c)| protection_alerts(Some(old), p, c)));
    let mut all: Vec<String> = lights
        .chain([STALL_ALERT, BLIND_ALERT, STEERING_ALERT, crate::remote::WEB_DRIVING_ALERT, crate::remote::WEB_GONE_ALERT, crate::navigator::PERSON_WAIT_ALERT])
        .chain(headlight)
        .chain(protections)
        .map(str::to_string)
        .collect();
    all.sort();
    all.dedup();
    all
}

/// The servo's reach as steering angles (right, left), rad, from its stops.
fn servo_reach(v: &crate::config::VescConfig) -> (f64, f64) {
    let (a, b) = (v.angle_for_servo(v.servo_min), v.angle_for_servo(v.servo_max));
    (a.min(b).min(0.0), a.max(b).max(0.0))
}

fn steering_params(c: &Config) -> SteeringParams {
    let v = &c.vesc;
    SteeringParams {
        wheelbase: v.wheelbase,
        reach: servo_reach(v),
        min_speed: v.gyro_steering_min_speed,
        ki: v.gyro_steering_gain.max(0.0),
        max_correction: v.gyro_steering_max.clamp(0.0, 1.0),
        rate: v.gyro_steering_rate.max(0.0),
        max_trim: v.max_trim.abs(),
        ..SteeringParams::default()
    }
}

impl Control {
    /// Route files are read from and recordings saved to `routes`. `epoch` is the start of
    /// the clock: any Instant before every one passed in.
    pub fn new(mut cfg: Config, routes: PathBuf, epoch: Instant) -> Control {
        // Every part reads the safety settings as the governor does: a value that would
        // take a limit away is the shipped one (the obstacles' radii, the stall watch, the
        // night's limits).
        cfg.safety = cfg.safety.checked();
        // The steering's reach comes from the servo's stops: as the VESC driver reads them.
        cfg.vesc = cfg.vesc.checked();
        Control {
            epoch,
            teleop: Teleop::default(),
            remote: Remote::default(),
            manual: "teleop",
            governor: crate::lidar::governor(&cfg),
            navigator: {
                let mut n = Navigator::new(cfg.navigator.clone(), routes);
                n.set_view((!cfg.safety.blind_turns).then(CameraView::default));
                n
            },
            radii: Radii::from(&cfg.safety),
            gyro: None,
            safety: SafetyStatus::default(),
            // The stall watch counts a command of its `min_speed` or more as driving: with a
            // `min_speed` of 0 (a VESC that regulates every speed) a car standing still with
            // nothing asked was "stalled" after `stall_time`, said so and paused its route.
            // Less than STALL_MIN_SPEED is not driving, whatever the VESC can do.
            motion: MotionWatch::new(MotionParams {
                stall_time: cfg.safety.stall_time,
                min_speed: cfg.safety.min_speed.max(STALL_MIN_SPEED),
                ..MotionParams::default()
            }),
            compass: Compass::new(CompassParams::default()),
            grade: Grade::new(),
            light: LightWatch::default(),
            exposure_ms: None,
            wheels: None,
            motor_current: 0.0,
            asked: 0.0,
            stall_hold: false,
            // A protection the settings switch off is said at the start.
            alerts: protection_alerts(None, cfg.safety.people, cfg.safety.cones).into_iter().map(str::to_string).collect(),
            steering: SteeringLoop::new(steering_params(&cfg)),
            hold: HeadingHold::default(),
            side: SideSlope::default(),
            gyro_sum: (0.0, 0),
            blind_said: None,
            cfg,
        }
    }

    /// What the camera sees: its horizontal field of view (degrees), where it sits ahead of
    /// the rear axle (m) and where it looks (degrees, + = left), as the detector uses them
    /// ([`CameraView::new`]). The governor counts the part of a turn outside it as no room
    /// and the navigator steers no tighter than it sees (unless `[safety] blind_turns`).
    /// Until this is called: 65°, 0.40 m, straight ahead.
    pub fn set_camera_view(&mut self, hfov_deg: f64, x: f64, yaw_deg: f64) {
        let view = CameraView::new(hfov_deg, x, yaw_deg);
        self.governor.set_camera(view);
        self.navigator.set_view((!self.cfg.safety.blind_turns).then_some(view));
    }

    /// Something to tell the people around (the voice, the screen, the website).
    fn alert(&mut self, text: String) {
        log::warn!("{text}");
        self.alerts.push(text);
    }

    /// What happened since the last call that the car should say.
    pub fn take_alerts(&mut self) -> Vec<String> {
        let mut alerts = std::mem::take(&mut self.alerts);
        // The lidar coming and going ("Lidar connected.", "Lidar lost.").
        alerts.extend(self.governor.lidar.take_alerts());
        alerts
    }

    /// An accelerometer and gyroscope sample in the car's level frame.
    pub fn on_imu(&mut self, s: &Imu) {
        let t = self.secs(s.stamp);
        if s.yaw_rate.is_finite() {
            self.on_gyro(s.yaw_rate, t);
        }
        self.grade.on_tilt(t, s.pitch);
        self.side.on_roll(t, s.roll);
        self.motion.on_imu(t, s.accel, s.yaw_rate);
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
            self.alert(light_alert(class, l.torch).to_string());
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
            Motion::Stalled => {
                self.stall_hold = true;
                self.navigator.pause_for("paused: the car does not move although driven (a kerb, a wall, a slope too steep?); 'resume' to try again");
                self.alert(STALL_ALERT.into());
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
            self.on_gyro(rate, t);
        }
    }

    fn on_gyro(&mut self, rate: f64, t: f64) {
        self.gyro = Some((rate, t));
        let corrected = rate - self.navigator.estimator().gyro_bias();
        self.compass.on_gyro(t, corrected);
        self.hold.on_gyro(t, corrected);
        self.gyro_sum = (self.gyro_sum.0 + rate, self.gyro_sum.1 + 1);
    }

    /// The yaw rate for this cycle, less the gyroscope's bias: the mean of the readings
    /// since the last cycle (the latest if none came, while it is fresh).
    fn cycle_yaw_rate(&mut self, now: f64) -> Option<f64> {
        let (sum, n) = std::mem::take(&mut self.gyro_sum);
        let rate = match self.gyro {
            Some((_, at)) if (now - at).abs() < GYRO_FRESH && n > 0 => sum / n as f64,
            Some((r, at)) if (now - at).abs() < GYRO_FRESH => r,
            _ => return None,
        };
        Some(rate - self.navigator.estimator().gyro_bias())
    }

    /// What the camera's detector needs of the car to learn its tilt standing still: how
    /// long it has stood (None without fresh wheel speeds: then nobody knows) and the
    /// slope it stands on.
    pub fn camera_ground(&self, now: Instant) -> CameraGround {
        let t = self.secs(now);
        let fresh = self.wheels.is_some_and(|(at, _)| t - at < 0.5);
        CameraGround { standing_s: fresh.then(|| self.motion.standing_since().map_or(0.0, |since| (t - since).max(0.0))), grade: self.grade.grade(t) }
    }

    /// The car's horizontal speed by the wheels now (0 if not heard for half a second).
    fn ground_speed(&self, now: f64) -> f64 {
        match self.wheels {
            Some((t, v)) if now - t < 0.5 => v / (1.0 + self.grade.grade(now).unwrap_or(0.0).powi(2)).sqrt(),
            _ => 0.0,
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

    /// A command from the website's drive page, from the browser `id` (`label`: its
    /// address); `None`: let go. See [`crate::remote`].
    pub fn on_remote(&mut self, id: &str, label: &str, input: Option<RemoteInput>, now: Instant) -> Result<RemoteView, String> {
        let now = self.secs(now);
        self.remote.on_input(&self.cfg.teleop, id, label, input, now)?;
        Ok(self.remote.view(&self.cfg.teleop, id, self.teleop.driving(), now))
    }

    /// The website's driving as the browser `id` sees it.
    pub fn remote_view(&self, id: &str, now: Instant) -> RemoteView {
        self.remote.view(&self.cfg.teleop, id, self.teleop.driving(), self.secs(now))
    }

    /// A camera frame's objects: the obstacles of the governor and the navigator, and the
    /// people in the path, as `[safety] people` and `cones` say ([`obstacles::sort`]).
    pub fn on_detections(&mut self, d: &Detections, now: Instant) {
        let (now, captured) = (self.secs(now), self.secs(d.stamp));
        let s = &self.cfg.safety;
        let sorted = obstacles::sort(d, &self.radii, s.people, s.cones, self.cfg.navigator.avoid_person_margin);
        self.governor.on_frame(sorted.points, sorted.person, d.people_checked(), captured, now);
        self.navigator.on_obstacles(NavObstacles { around: sorted.around, people: sorted.people, wait: sorted.wait }, d.inference_ms, now);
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
        // Without the gyroscope: the angle the servo was sent, through the learnt trim and
        // gain, is the one the car steers at.
        let (yaw_rate, gyro) = match self.gyro {
            Some((rate, at)) if (now - at).abs() < GYRO_FRESH => (rate, true),
            _ => (speed * self.steering.effective(steer).tan() / self.cfg.vesc.wheelbase.max(0.01), false),
        };
        let (ds, accel) = match self.wheels {
            Some((t0, v0)) if now > t0 => (speed * (now - t0).min(0.5), (speed - v0) / (now - t0)),
            _ => (0.0, 0.0),
        };
        self.wheels = Some((now, speed));
        self.grade.on_travel(now, ds, accel);
        self.side.on_travel(ds);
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
        // What the steering really does, for the circles the governor checks and the
        // navigator plans: the learnt reach, and the circle the gyroscope sees driven.
        let yaw_rate = self.cycle_yaw_rate(now);
        let speed = self.ground_speed(now);
        let reach = self.steering.reach();
        let driven = yaw_rate.filter(|_| speed.abs() >= 0.3).map(|r| r / speed);
        self.governor.set_steering(Some(reach), driven);
        self.navigator.set_steering_reach(Some(reach));
        // The controller (LB held) wins over the website, the website over the navigator.
        // Both go to the governor as a driver by hand; the status says which.
        let pad = self.teleop.tick(&self.cfg.teleop, now);
        let web = self.remote.tick(&self.cfg.teleop, self.teleop.driving(), now);
        for a in self.remote.take_alerts() {
            self.alert(a);
        }
        match (pad, web) {
            (Some(c), _) => {
                self.manual = "teleop";
                self.governor.on_teleop(c, now);
            }
            (None, Some(c)) => {
                self.manual = "web";
                self.governor.on_teleop(c, now);
            }
            (None, None) => {}
        }
        // The governor's state is the last cycle's: released since, it is no emergency stop
        // any more (a route started or resumed within a cycle of the release was paused
        // again, "emergency stop: paused").
        let state = match self.safety.state {
            robocar_autonomy::codes::safety::ESTOP if !self.governor.estop() => robocar_autonomy::codes::safety::IDLE,
            s => s,
        };
        self.navigator.on_safety(state, self.governor.estop(), now);
        if let Some(c) = self.navigator.tick(now) {
            self.governor.on_nav(c, now);
        }
        for a in self.navigator.take_alerts() {
            self.alert(a);
        }
        let mut out = self.governor.tick(now);
        if out.status.source == "teleop" {
            out.status.source = self.manual;
        }
        let by_hand = matches!(out.status.source, "teleop" | "web");
        // Stopped on the navigator's circle for not seeing it: it asks for less that way.
        self.navigator.on_turn_blind(out.blind && out.status.source == "nav" && out.status.state == robocar_autonomy::codes::safety::STOP_OBSTACLE);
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
        // Stopped by hand at a steering angle whose circle the camera does not see: say
        // so (the screen and the website show the reason too). The car goes again as soon
        // as the wheels are straighter.
        if out.blind
            && by_hand
            && out.status.requested_speed > 0.0
            && out.status.speed == 0.0
            && self.blind_said.is_none_or(|t| now - t >= BLIND_REPEAT || now < t)
        {
            self.blind_said = Some(now);
            self.alert(BLIND_ALERT.into());
        }
        if let Some(c) = &mut out.cmd {
            c.steer = self.steer(c.steer, by_hand, speed, yaw_rate, now);
        }
        self.asked = out.cmd.map_or(0.0, |c| c.speed);
        self.safety = out.status;
        out.cmd
    }

    /// The servo's steering angle for an asked one: the heading hold (controller, stick
    /// centred), then the gyroscope's correction and the learnt trim and gain.
    fn steer(&mut self, asked: f64, teleop: bool, speed: f64, yaw_rate: Option<f64>, now: f64) -> f64 {
        let (v, t) = (&self.cfg.vesc, &self.cfg.teleop);
        let asked = if teleop && t.heading_hold && t.gyro_steering {
            self.hold.steer(now, asked, speed, yaw_rate, v.gyro_steering_min_speed, v.wheelbase)
        } else {
            self.hold.release();
            asked
        };
        let input = SteerInput {
            t: now,
            asked,
            speed,
            yaw_rate,
            slipping: self.motion.slipping(now),
            side_slope: self.side.slope(now),
            feedback: if teleop { t.gyro_steering } else { v.gyro_steering },
            learn_trim: v.learn_trim,
            learn_gain: v.learn_steering_gain,
        };
        let was = self.steering.distrusted();
        let servo = self.steering.update(&input);
        if !was && self.steering.distrusted() {
            self.alert(STEERING_ALERT.into());
        }
        servo
    }

    /// Status lines about the phone's own sensors, for the screen.
    pub fn sensor_lines(&self, now: Instant) -> Vec<String> {
        let t = self.secs(now);
        let est = self.navigator.estimator();
        let mut lines = Vec::new();
        if est.position().is_some() {
            let heading = heading_text(est.yaw(), est.yaw_sigma());
            lines.push(format!("position ±{:.1} m, heading {heading}, gyro bias {:+.2}°/s", est.position_error(), est.gyro_bias().to_degrees()));
        }
        lines.push(self.compass.quality().describe());
        lines.push(self.steering.describe());
        lines.push(self.grade.describe(t));
        lines.push(match self.light.class(t) {
            // The headlight's switch and state are added by the car (`Car::sensor_lines`).
            Some(l) => format!("light: {}", l.name()),
            None => "light: not known".into(),
        });
        lines
    }

    /// The steering's trim and correction in a few words.
    pub fn steering_line(&self) -> String {
        self.steering.describe()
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

/// The heading's uncertainty for the screen: "±y°", or "unknown" once the estimator has
/// lost it (no heading, or an uncertainty that is not a number or beyond a half turn).
pub fn heading_text(yaw: Option<f64>, sigma_rad: f64) -> String {
    let sigma = sigma_rad.to_degrees();
    if yaw.is_some() && sigma.is_finite() && sigma <= 180.0 {
        format!("±{sigma:.0}°")
    } else {
        "unknown".to_string()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use robocar_autonomy::codes::safety as st;

    #[test]
    fn a_lost_heading_is_shown_as_unknown_not_as_999_degrees() {
        assert_eq!(heading_text(Some(0.3), 5f64.to_radians()), "±5°");
        assert_eq!(heading_text(Some(0.3), std::f64::consts::PI), "±180°");
        for sigma in [f64::INFINITY, f64::NAN, 4.0, 100.0] {
            assert_eq!(heading_text(Some(0.3), sigma), "unknown", "{sigma}");
        }
        assert_eq!(heading_text(None, 0.1), "unknown");
    }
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

    /// B pressed and let go between two control cycles (one sample of the controller): the
    /// emergency stop is latched all the same, and the stick held forward drives nothing.
    #[test]
    fn a_tap_of_b_between_two_cycles_latches_the_stop() {
        let dir = tempfile::tempdir().unwrap();
        let t0 = Instant::now();
        let at = |s: f64| t0 + Duration::from_secs_f64(s);
        let mut c = Control::new(Config::default(), dir.path().to_path_buf(), t0);
        let pad = Gamepad { connected: true, lb: true, left_y: 1.0, ..Default::default() };
        let frame = |t: f64| Detections { stamp: at(t), width: 640, height: 480, inference_ms: 80.0, objects: Vec::new() };
        c.on_detections(&frame(0.0), at(0.0));
        c.on_gamepad(pad, at(0.0));
        assert_eq!(c.tick(at(0.0)), Some(Cmd { speed: 1.0, steer: 0.0 }));
        c.on_gamepad(Gamepad { b: true, ..pad }, at(0.02));
        c.on_gamepad(pad, at(0.03));
        for k in 1..40 {
            let t = 0.05 * k as f64;
            c.on_detections(&frame(t), at(t));
            c.on_gamepad(pad, at(t));
            assert_eq!(c.tick(at(t)), Some(Cmd::default()), "at {t} s");
        }
        assert_eq!(c.safety_status().state, st::ESTOP);
    }

    /// Drive by controller from `from` to `to` s with the wheels at `wheels(t)` m/s and the
    /// accelerometer at `accel(t)`: IMU at 200 Hz, odometry at 50 Hz, the camera and the
    /// control loop at 20 Hz. True if the emergency stop came on.
    fn shake(c: &mut Control, t0: Instant, from: f64, to: f64, wheels: impl Fn(f64) -> f64, accel: impl Fn(f64) -> [f64; 3]) -> bool {
        let at = |s: f64| t0 + Duration::from_secs_f64(s);
        let pad = Gamepad { connected: true, lb: true, left_y: 1.0, ..Default::default() };
        for k in (from * 1000.0).round() as u64..(to * 1000.0).round() as u64 {
            let t = k as f64 / 1000.0;
            if k % 5 == 0 {
                c.on_imu(&Imu { stamp: at(t), accel: accel(t), yaw_rate: 0.0, pitch: f64::NAN, roll: f64::NAN });
            }
            if k % 20 == 0 {
                c.on_odometry(wheels(t), 0.0, at(t));
            }
            if k % 50 == 0 {
                c.on_detections(&Detections { stamp: at(t), width: 640, height: 480, inference_ms: 80.0, objects: Vec::new() }, at(t));
                c.on_gamepad(pad, at(t));
                c.tick(at(t));
            }
        }
        c.governor.estop()
    }

    /// The camera learns its tilt only while the car stands: how long it has, 0 while the
    /// wheels turn, and None without wheel speeds (no VESC).
    #[test]
    fn the_camera_is_told_how_long_the_car_has_stood() {
        let dir = tempfile::tempdir().unwrap();
        let t0 = Instant::now();
        let at = |s: f64| t0 + Duration::from_secs_f64(s);
        let mut c = Control::new(Config::default(), dir.path().to_path_buf(), t0);
        assert_eq!(c.camera_ground(at(0.0)).standing_s, None);
        let feed = |c: &mut Control, from: f64, to: f64, v: f64| {
            for k in (from * 200.0) as u64..(to * 200.0) as u64 {
                let t = k as f64 / 200.0;
                c.on_imu(&Imu { stamp: at(t), accel: [0.0; 3], yaw_rate: 0.0, pitch: 0.05, roll: 0.0 });
                if k % 4 == 0 {
                    c.on_odometry(v, 0.0, at(t));
                }
            }
        };
        feed(&mut c, 0.0, 3.0, 0.0);
        let s = c.camera_ground(at(3.0)).standing_s.unwrap();
        assert!(s > 2.0 && s < 3.0, "{s}");
        feed(&mut c, 3.0, 4.0, 1.0);
        assert_eq!(c.camera_ground(at(4.0)).standing_s, Some(0.0));
        assert_eq!(c.camera_ground(at(5.0)).standing_s, None, "the wheels not heard for a second");
    }

    /// The accelerometer never engages the emergency stop, whatever shakes the phone:
    /// pulling away from a stop (the car rocks back on its springs, the wheels spin up
    /// unevenly), a jolt sideways, a hard knock while the wheels slow.
    #[test]
    fn the_accelerometer_never_engages_the_stop() {
        let dir = tempfile::tempdir().unwrap();
        let t0 = Instant::now();
        let mut c = Control::new(Config::default(), dir.path().to_path_buf(), t0);
        let off = |t: f64| if t < 1.0 { 0.0 } else if t < 1.3 { 1.2 } else { 0.5 };
        let rock = |t: f64| [if (1.0..1.04).contains(&t) { -15.0 } else { 0.0 }, if (1.1..1.14).contains(&t) { 12.0 } else { 0.0 }, 0.0];
        assert!(!shake(&mut c, t0, 0.0, 2.0, off, rock), "pulling away");
        let knock = |t: f64| [if (2.5..2.54).contains(&t) { -40.0 } else { 0.0 }, 0.0, 0.0];
        assert!(!shake(&mut c, t0, 2.0, 3.0, |t| if t < 2.52 { 1.5 } else { 0.4 }, knock), "a knock");
        assert!(c.take_alerts().is_empty());
    }
}
