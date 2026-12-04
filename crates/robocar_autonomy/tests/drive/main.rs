//! Closed-loop simulated drives of the navigator and the safety governor.
//!
//! ```text
//! cargo test -p robocar_autonomy --test drive -- --nocapture --test-threads=1
//! ```
//! prints what the car did in each scenario.
//!
//! * `nodes.rs`: the decision code of robocar-safety, robocar-navigator and robocar-vesc,
//!   copied statement by statement from `crates/robocar_nodes/src/bin` with ROS taken out
//!   (those binaries need ROS to build; this crate must not). **When a node changes, change
//!   its copy here**: the scenarios test the copy.
//! * `sim.rs`: the car (bicycle model with actuator lag, steering trim, odometry scale),
//!   GNSS (1 or 10 Hz, white noise, wandering bias, latency, noisy course at low speed),
//!   lidar (10 Hz, beams spread over the revolution, dropouts), camera (people, cones,
//!   depth), and the message latencies between the nodes.
//! * `world.rs`: walls, cones, people; the gap between them and the car's outline.
//! * `scenarios.rs`: the drives and what must come of them.

// The copies of the nodes keep fields that no scenario reads.
#![allow(dead_code)]

mod nodes;
mod rng;
mod sim;
mod world;

mod scenarios;
