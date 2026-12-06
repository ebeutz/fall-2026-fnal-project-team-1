//! The whole car with the app's simulator, on simulated time (see `rig.rs`): every
//! scenario a person can play with the phone, randomised drives, and the simulator against
//! the closed-loop harness of `robocar_core/tests/drive`.
//!
//! ```text
//! cargo test --release -p robocar_sim --test car -- --nocapture
//! cargo test --release -p robocar_sim --test car -- --ignored --nocapture   # the long fuzz
//! ```

mod rig;
mod scenarios;
mod fuzz;
mod fidelity;

/// The closed-loop harness of the drive tests, to drive the same scenarios through it
/// (`fidelity.rs`).
#[path = "../../../robocar_core/tests/drive/sim.rs"]
#[allow(dead_code)]
mod sim;
/// What `sim.rs` takes the world from (as in the drive tests).
mod world {
    pub use robocar_sim::world::*;
}
