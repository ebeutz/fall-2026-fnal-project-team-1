//! Closed-loop simulated drives of the car's own code: `robocar_core::control::Control`
//! (the controller, the navigator and the safety governor) and the VESC driver, exactly as
//! the app runs them, on simulated time.
//!
//! ```text
//! cargo test -p robocar_core --test drive -- --nocapture --test-threads=1
//! ```
//! prints what the car did in each scenario.
//!
//! * `sim.rs`: the harness on the models of `robocar_sim` (which the app's simulator also
//!   uses): the car (bicycle model with actuator lag, steering trim, odometry scale),
//!   the VESC (reads the driver's frames, brakes at 0 rpm, answers telemetry), the phone's
//!   GNSS (1 or 10 Hz, white noise, wandering bias, latency, noisy course at low speed),
//!   its gyroscope (noise, bias) and its camera with the detector (about 65° wide, people,
//!   cones and parked cars to 15 m, distance noise, missed objects, a frame rate and a
//!   latency, frames without the model).
//! * `world.rs`: cones, people, parked cars (`robocar_sim::world`); the gap between them
//!   and the car's outline.
//! * `scenarios.rs`: the drives and what must come of them.
//! * `lidar.rs`: the optional LD06 lidar (`robocar_sim::ld06`, its bytes read by the car's
//!   parser): a wall the camera cannot see, ahead and reversing, with and without it; the
//!   lidar unplugged mid-drive; never plugged in.
//!
//! Known limits, no longer driven here without the lidar: on the Raspberry Pi the LD06
//! lidar saw everything around the car at its own height, and the stereo depth what was
//! below it. The phone's camera only sees what its model names, ahead. So these Pi
//! scenarios are gone, and on the phone without the optional lidar (`lidar.rs` drives the
//! wall ahead and behind with it) the car would fail them:
//! * a wall (or fence, hedge, kerb, step) across the route: not seen; the car drives into
//!   it, by hand or on a route;
//! * driving at a wall with the controller (the governor stopped the car short of it);
//! * reversing at a wall, straight and at full lock: nothing behind the car is seen;
//! * a low cone below the lidar's plane, and the lidar seeing the car itself: no lidar;
//! * the camera stopping with a cone in view: the car now stands until the camera is back
//!   (`blind_speed` 0), so there is no stale cone to weave around.
//!
//! Objects beside the car are out of the camera's view too: going around a cone, the cone
//! leaves the picture before the car has passed it. The navigator then keeps the detour,
//! not steering towards it, until the odometry says the car is past it;
//! `cone_on_the_route` and `parked_car_on_the_route` drive that. A parked car square across
//! the car's path, when the turning circle leaves no way around it, stops the car short of
//! it for good (the navigator does not reverse), as a wall did on the Pi.

mod rng;
mod gnss;
mod lidar;
mod modes;
mod nav_matrix;
mod scenarios;
mod safety_matrix;
mod sensors;
mod sim;
mod steering;
mod world;
