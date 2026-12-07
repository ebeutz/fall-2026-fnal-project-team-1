//! Closed-loop simulated drives of the track follower and the safety governor.
//!
//! ```text
//! cargo test -p robocar_autonomy --test drive -- --nocapture --test-threads=1
//! ```
//! prints what the car did in each scenario.
//!
//! * `nodes.rs`: robocar-navigator is the library's `follow::TrackFollower`, fed as the
//!   node feeds it; the glue of robocar-safety and robocar-vesc is copied statement by
//!   statement from `crates/robocar_nodes/src/bin` with ROS taken out (those binaries
//!   need ROS to build; this crate must not). **When a node changes, change its copy
//!   here**: the scenarios test the copy.
//! * `sim.rs`: the car (bicycle model with actuator lag, steering trim, odometry scale),
//!   the painted track and the line finding as the navigator gets it (late, noisy,
//!   sometimes missing), lidar (10 Hz, beams spread over the revolution, dropouts),
//!   camera (people, cones, depth), and the message latencies between the nodes.
//! * `world.rs`: walls, cones, people; the gap between them and the car's outline.
//! * `scenarios.rs`: the drives and what must come of them.

// The copies of the nodes keep fields that no scenario reads.
#![allow(dead_code)]

mod nodes;
mod rng;
mod sim;
mod world;

mod scenarios;
