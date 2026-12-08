//! The car and the phone's sensors, as numbers: what the simulated world is made of. The
//! defaults are the car on the bench and a phone in the open; the tests vary them.

use crate::world::Outline;
use robocar_autonomy::compass::Reference;

/// The physical car.
#[derive(Clone, Copy, Debug)]
pub struct CarModel {
    pub outline: Outline,
    pub wheelbase: f64,
    /// The phone's camera, ahead of the rear axle, m.
    pub camera_x: f64,
    /// Speed loop: first-order lag (s) with acceleration and braking limits (m/s^2).
    pub speed_tau: f64,
    pub accel_max: f64,
    pub brake_max: f64,
    /// Deceleration while the motor freewheels, m/s^2.
    pub coast_decel: f64,
    /// Steering servo slew rate at the wheels, rad/s.
    pub steer_rate: f64,
    /// The wheels' angle when the servo is told "straight", rad (trim error).
    pub steer_offset: f64,
    /// The wheels' angle per radian the servo is told (servo throw, linkage geometry).
    pub steer_gain: f64,
    /// Play in the steering, rad (all of it, both ways): the wheels sit anywhere within it
    /// around where the servo puts them, pushed towards straight by the road while moving.
    pub backlash: f64,
    /// Understeer: the circle driven is that of the wheels' angle / (1 + understeer v²)
    /// (s²/m²; a small car's tyres, about 0.03-0.08).
    pub understeer: f64,
    /// On a slope across the car, the tyres slide downhill: the car turns as if steered
    /// this many radians downhill per unit of side slope (rise over run).
    pub slope_steer: f64,
    /// Odometry speed / true speed (wheel diameter, gear ratio, slip).
    pub odom_scale: f64,
    /// Delay from the driver writing to the VESC acting on it (USB, the loop), ticks.
    pub cmd_latency: u64,
}

impl Default for CarModel {
    fn default() -> Self {
        CarModel {
            outline: Outline { half_width: 0.15, front_x: 0.45, rear_x: 0.10 },
            wheelbase: 0.33,
            camera_x: 0.40,
            speed_tau: 0.2,
            accel_max: 3.0,
            brake_max: 4.0,
            coast_decel: 1.0,
            steer_rate: 3.0,
            steer_offset: 0.0,
            steer_gain: 1.0,
            backlash: 0.0,
            understeer: 0.0,
            slope_steer: 0.3,
            odom_scale: 1.0,
            cmd_latency: 4,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct GnssModel {
    /// Fix rate, Hz (a phone gives 1, a good receiver 10).
    pub rate_hz: f64,
    /// White noise per axis, m.
    pub white_sigma: f64,
    /// Slowly wandering bias: standard deviation per axis (m) and correlation time (s).
    pub bias_sigma: f64,
    pub bias_tau: f64,
    /// Age of the position when the fix arrives, s.
    pub latency: f64,
    /// Velocity noise per axis, m/s: the course over ground is garbage when the car is
    /// slower than a few times this.
    pub vel_sigma: f64,
    /// The fixes carry a velocity (Android: hasSpeed and hasBearing).
    pub velocity: bool,
    /// Each fix is late by `latency` plus up to this much more, s (uniform).
    pub latency_jitter: f64,
    /// Chance per fix that multipath starts: the position is off by 10-40 m in a random
    /// direction for 1-3 fixes, and the reported accuracy does not say so.
    pub multipath: f64,
}

impl Default for GnssModel {
    fn default() -> Self {
        GnssModel { rate_hz: 10.0, white_sigma: 0.5, bias_sigma: 1.0, bias_tau: 60.0, latency: 0.2, vel_sigma: 0.1, velocity: true, latency_jitter: 0.0, multipath: 0.0 }
    }
}

impl GnssModel {
    pub fn perfect() -> Self {
        GnssModel { rate_hz: 10.0, white_sigma: 0.0, bias_sigma: 0.0, bias_tau: 60.0, latency: 0.0, vel_sigma: 0.0, velocity: true, latency_jitter: 0.0, multipath: 0.0 }
    }

    /// A phone's receiver as it is in the open: once a second, 0.3-1 s late, a bias of
    /// 2.5 m wandering over 45 s, 1 m of noise on each fix, a speed good to 0.2 m/s, and a
    /// multipath jump about once a minute.
    pub fn phone() -> Self {
        GnssModel { rate_hz: 1.0, white_sigma: 1.0, bias_sigma: 2.5, bias_tau: 45.0, latency: 0.3, vel_sigma: 0.2, velocity: true, latency_jitter: 0.7, multipath: 0.015 }
    }
}

/// The phone's gyroscope, about the vertical.
#[derive(Clone, Copy, Debug)]
pub struct GyroModel {
    pub enabled: bool,
    pub rate_hz: f64,
    /// White noise (rad/s) and a constant bias (rad/s).
    pub noise: f64,
    pub bias: f64,
    /// Measurement to the app, s.
    pub latency: f64,
}

impl Default for GyroModel {
    fn default() -> Self {
        GyroModel { enabled: true, rate_hz: 50.0, noise: 0.01, bias: 0.004, latency: 0.02 }
    }
}

/// The phone's accelerometer (with the gyroscope's yaw rate, as one `Imu` sample), in the
/// car's level frame as the app delivers it.
#[derive(Clone, Copy, Debug)]
pub struct ImuModel {
    pub enabled: bool,
    pub rate_hz: f64,
    /// White noise of each axis, m/s².
    pub noise: f64,
    /// Vibration from the road and the motor, m/s² per m/s of speed (each axis).
    pub vibration: f64,
    /// The camera's tilt below the horizon in its mount, rad.
    pub mount_tilt: f64,
    /// The phone's lean in its mount, rad (+ left side up).
    pub mount_roll: f64,
}

impl Default for ImuModel {
    fn default() -> Self {
        ImuModel { enabled: false, rate_hz: 100.0, noise: 0.05, vibration: 0.4, mount_tilt: 0.1, mount_roll: 0.04 }
    }
}

/// The phone's magnetometer, uncalibrated, in the car's level frame.
#[derive(Clone, Debug)]
pub struct MagModel {
    pub enabled: bool,
    pub rate_hz: f64,
    /// The earth's field here.
    pub reference: Reference,
    /// White noise of each axis, µT.
    pub noise: f64,
    /// The phone's and the car's own field (hard iron), µT.
    pub hard_iron: [f64; 3],
    /// The field of the motor's current (wires, battery), µT per A.
    pub per_amp: [f64; 3],
    /// Local disturbances: a centre (world m), a radius (m), and the field added at the
    /// centre (µT), falling off linearly to the radius (a manhole cover, a parked car).
    pub anomalies: Vec<((f64, f64), f64, [f64; 3])>,
    /// The app knows the hard iron from an earlier calibration (its saved file).
    pub calibrated: bool,
}

impl Default for MagModel {
    fn default() -> Self {
        MagModel {
            enabled: false,
            rate_hz: 50.0,
            reference: Reference { declination: 11f64.to_radians(), inclination: 58f64.to_radians(), strength: 45.0 },
            noise: 0.4,
            hard_iron: [25.0, -12.0, 30.0],
            per_amp: [0.4, 0.2, -0.3],
            anomalies: Vec::new(),
            calibrated: true,
        }
    }
}

/// The phone's barometer.
#[derive(Clone, Copy, Debug)]
pub struct BaroModel {
    pub enabled: bool,
    pub rate_hz: f64,
    /// White noise, hPa (0.03: a quarter of a metre).
    pub noise: f64,
    /// The weather's drift, hPa/s (0.5 hPa an hour: 0.00014).
    pub drift: f64,
    /// The air rushing past the phone: an error of this many hPa per (m/s)².
    pub airflow: f64,
}

impl Default for BaroModel {
    fn default() -> Self {
        BaroModel { enabled: false, rate_hz: 10.0, noise: 0.03, drift: 0.00014, airflow: 0.006 }
    }
}

/// The phone's camera and the detector.
#[derive(Clone, Copy, Debug)]
pub struct CameraModel {
    pub enabled: bool,
    pub rate_hz: f64,
    /// Capture to detections, s (exposure, the model).
    pub latency: f64,
    pub hfov_deg: f64,
    /// Where it looks, degrees left of straight ahead.
    pub yaw_deg: f64,
    /// Objects further than this are not found, m.
    pub range: f64,
    /// Nearer than this to the lens the object's foot is below the image: no distance.
    pub min_range: f64,
    /// Relative error of the distances (from where the box meets the ground).
    pub range_noise: f64,
    /// Error of the bearing, rad.
    pub bearing_noise: f64,
    /// Probability that an object is missed in a frame.
    pub miss: f64,
    /// Make the detector's boxes and place them as the app does, with a phone's errors,
    /// in place of `range_noise` (None: the true distance with `range_noise`).
    pub pixels: Option<PixelCamera>,
}

/// The phone's camera as pixels: each object's box from where it really is, and its
/// distance from that box by `robocar_autonomy::camera_range` (the ground and the size,
/// as robocar-vision places it) with the tilt and the box's bottom wrong by a set amount.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PixelCamera {
    /// The lens over the ground, m.
    pub height: f64,
    /// Its real tilt, + = down, deg.
    pub pitch_deg: f64,
    /// What the detector takes the tilt to be, less the real tilt, deg (+: it thinks the
    /// camera looks further down than it does, which brings the ground nearer).
    pub tilt_error_deg: f64,
    /// What the detector takes the tilt's σ to be, deg (0.7: learnt standing still).
    pub sigma_tilt_deg: f64,
    /// The box's bottom lower than the feet, px.
    pub bottom_error_px: f64,
    pub width: u32,
    pub rows: u32,
    /// Place by the ground alone (the size only for a box without its bottom), as the app
    /// did before the size was weighed against it.
    pub ground_only: bool,
}

impl Default for PixelCamera {
    fn default() -> Self {
        PixelCamera { height: 0.20, pitch_deg: 0.0, tilt_error_deg: 0.0, sigma_tilt_deg: 0.7, bottom_error_px: 0.0, width: 640, rows: 480, ground_only: false }
    }
}

impl Default for CameraModel {
    fn default() -> Self {
        CameraModel { enabled: true, rate_hz: 10.0, latency: 0.15, hfov_deg: 65.0, yaw_deg: 0.0, range: 15.0, min_range: 0.3, range_noise: 0.05, bearing_noise: 0.01, miss: 0.1, pixels: None }
    }
}

