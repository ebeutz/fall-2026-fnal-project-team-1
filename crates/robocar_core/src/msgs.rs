//! What the parts of the car tell each other: the stand-ins for the ROS messages of the
//! Raspberry Pi version (`robocar_interfaces/*`, `NavSatFix`, `Joy`, ...).

use std::time::Instant;

/// One object the camera sees (was robocar_interfaces/Detection).
#[derive(Clone, Debug, PartialEq)]
pub struct Detection {
    /// COCO class name ("person", "car", "stop sign", ...) or "traffic cone".
    pub class_name: String,
    pub score: f32,
    /// Box in the (upright) image, pixels.
    pub x1: f32,
    pub y1: f32,
    pub x2: f32,
    pub y2: f32,
    /// Distance from the camera, m (NaN if unknown).
    pub distance: f32,
    /// Bearing, rad, counter-clockwise (left positive).
    pub bearing: f32,
    /// Position in the car frame (x forward from the rear axle, y left), m; NaN if unknown.
    pub x: f32,
    pub y: f32,
    /// In the band the car is about to drive through.
    pub in_path: bool,
}

/// Everything found in one camera frame (was robocar_interfaces/Detections).
#[derive(Clone, Debug, PartialEq)]
pub struct Detections {
    /// When the frame was captured.
    pub stamp: Instant,
    /// Size of the upright image the boxes refer to.
    pub width: u32,
    pub height: u32,
    /// Time the camera's model took on this frame, ms. 0 on a frame the model did not see
    /// (loading, failed): nobody looked for people in it, only the cone colours.
    pub inference_ms: f32,
    pub objects: Vec<Detection>,
}

impl Detections {
    /// Whether the camera's model saw this frame, that is, whether it looked for people.
    pub fn people_checked(&self) -> bool {
        self.inference_ms > 0.0
    }
}

/// A position from the phone's GNSS receiver (was sensor_msgs/NavSatFix + TwistStamped).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fix {
    /// When it arrived in the app.
    pub stamp: Instant,
    pub lat: f64,
    pub lon: f64,
    /// Horizontal accuracy (68 %), m; NaN if not reported.
    pub accuracy: f64,
    /// Velocity over ground, ENU (east, north), m/s; None when the receiver reports no
    /// speed or no bearing (standing still, or not supported).
    pub velocity: Option<(f64, f64)>,
}

/// The game controller's state (was sensor_msgs/Joy). Axes are -1..1 with up and left
/// positive for the sticks (as the ROS joy driver reports them), triggers 0..1.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Gamepad {
    pub stamp: Option<Instant>,
    pub left_x: f32,
    pub left_y: f32,
    pub right_x: f32,
    pub right_y: f32,
    pub left_trigger: f32,
    pub right_trigger: f32,
    /// LB: the dead-man button.
    pub lb: bool,
    /// RB: turbo.
    pub rb: bool,
    pub a: bool,
    pub b: bool,
    pub x: bool,
    pub y: bool,
    pub start: bool,
    pub select: bool,
    /// The controller is (still) connected.
    pub connected: bool,
}

/// A speed and steering command (was geometry_msgs/Twist: linear.x, angular.z).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Cmd {
    /// m/s, negative = reverse.
    pub speed: f64,
    /// Steering angle, rad, left positive.
    pub steer: f64,
}

/// How light it is, for driving at night (from the app's camera and light sensor).
///
/// The Pi had no light sensor; its OAK-D's auto exposure simply produced dark, noisy pictures
/// at night and the detector found less in them without anyone being told.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lighting {
    pub stamp: Instant,
    /// The phone's ambient light sensor, lux; None on a phone without one. It sits on the
    /// screen side, so it reads the sky or the car, not the scene the camera sees.
    pub ambient_lux: Option<f32>,
    /// Mean brightness of the camera picture after auto exposure, 0..1.
    pub image_brightness: Option<f32>,
    /// The camera's exposure time (ms) and sensitivity (ISO) for the latest frame: long
    /// exposures blur moving things, high ISO makes the picture noisy.
    pub exposure_ms: Option<f32>,
    pub iso: Option<i32>,
    /// The phone's flashlight is lit as a headlight.
    pub torch: bool,
}
