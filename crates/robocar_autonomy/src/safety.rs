//! The safety governor: the last word on every speed command before it reaches the VESC.
//!
//! It never steers; it only lowers the speed. Forward, the speed is capped so the car can
//! stop (after a reaction time, at `decel`) before the obstacle nearest along its current
//! steering arc, with `stop_distance` to spare. A person in the path stops the car
//! outright. Reversing is checked against the space behind.

use crate::codes::safety as state;

#[derive(Clone, Copy, Debug)]
pub struct SafetyParams {
    /// Distance always kept to an obstacle, m.
    pub stop_distance: f64,
    /// Braking deceleration assumed, m/s^2.
    pub decel: f64,
    /// Delay before braking starts (sensor age + control), s.
    pub reaction_time: f64,
    /// Highest speed allowed at all, m/s.
    pub max_speed: f64,
    /// Highest reverse speed, m/s.
    pub max_reverse: f64,
    /// Speed limit while no recent lidar scan is available, m/s (0 = stop).
    pub blind_speed: f64,
}

impl Default for SafetyParams {
    fn default() -> Self {
        SafetyParams { stop_distance: 0.35, decel: 2.0, reaction_time: 0.25, max_speed: 3.0, max_reverse: 1.0, blind_speed: 0.0 }
    }
}

/// What the governor knows this cycle.
#[derive(Clone, Copy, Debug, Default)]
pub struct Situation {
    /// Free distance along the commanded steering arc ahead, m (None: no recent scan).
    pub free_ahead: Option<f64>,
    /// Free distance straight behind, m.
    pub free_behind: Option<f64>,
    /// Distance to the nearest person in the path, m.
    pub person_in_path: Option<f64>,
    pub estop: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Decision {
    pub speed: f64,
    /// SafetyStatus.STATE_*.
    pub state: u8,
    /// The speed the governor would allow right now in the commanded direction, m/s.
    pub limit: f64,
}

/// Highest speed from which the car stops within `room` metres.
pub fn stopping_speed(room: f64, decel: f64, reaction: f64) -> f64 {
    if room <= 0.0 {
        return 0.0;
    }
    // v * t + v^2 / (2a) = room
    let a = decel.max(0.1);
    a * (-reaction + (reaction * reaction + 2.0 * room / a).sqrt())
}

/// Limit `speed` (m/s, negative = reverse).
pub fn govern(speed: f64, s: &Situation, p: &SafetyParams, person_stop_distance: f64) -> Decision {
    if s.estop {
        return Decision { speed: 0.0, state: state::ESTOP, limit: 0.0 };
    }
    let forward = speed >= 0.0;
    let free = if forward { s.free_ahead } else { s.free_behind };
    let max = if forward { p.max_speed } else { p.max_reverse };
    let (limit, mut st) = match free {
        None => (p.blind_speed.min(max), state::NO_SCAN),
        Some(f) => {
            let v = stopping_speed(f - p.stop_distance, p.decel, p.reaction_time).min(max);
            (v, if v <= 0.05 { state::STOP_OBSTACLE } else { state::CLEAR })
        }
    };
    let mut limit = limit;
    if forward {
        if let Some(d) = s.person_in_path {
            if d <= person_stop_distance {
                limit = 0.0;
                st = state::STOP_PERSON;
            }
        }
    }
    let magnitude = speed.abs();
    if magnitude == 0.0 {
        // Holding still is always allowed; report what would block a start.
        return Decision { speed: 0.0, state: if st == state::CLEAR { state::IDLE } else { st }, limit };
    }
    let out = magnitude.min(limit);
    if st == state::CLEAR && out < magnitude - 1e-6 {
        st = state::SLOW;
    }
    if out <= 0.05 && st != state::STOP_PERSON && st != state::NO_SCAN {
        st = state::STOP_OBSTACLE;
    }
    let out = if out <= 0.05 { 0.0 } else { out };
    Decision { speed: if forward { out } else { -out }, state: st, limit }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sit(ahead: f64) -> Situation {
        Situation { free_ahead: Some(ahead), free_behind: Some(5.0), ..Default::default() }
    }

    #[test]
    fn stopping_distance_formula() {
        let v = stopping_speed(1.0, 2.0, 0.25);
        assert!((v * 0.25 + v * v / 4.0 - 1.0).abs() < 1e-9);
        assert_eq!(stopping_speed(-1.0, 2.0, 0.25), 0.0);
    }

    #[test]
    fn open_road_passes_through() {
        let p = SafetyParams::default();
        let d = govern(1.5, &sit(20.0), &p, 3.0);
        assert_eq!((d.speed, d.state), (1.5, state::CLEAR));
        let d = govern(5.0, &sit(100.0), &p, 3.0);
        assert_eq!(d.speed, p.max_speed);
    }

    #[test]
    fn slows_then_stops_for_obstacles() {
        let p = SafetyParams::default();
        let d = govern(2.5, &sit(1.0), &p, 3.0);
        assert_eq!(d.state, state::SLOW);
        assert!(d.speed > 0.3 && d.speed < 2.5);
        let d = govern(1.0, &sit(0.3), &p, 3.0);
        assert_eq!((d.speed, d.state), (0.0, state::STOP_OBSTACLE));
        // Reversing away from a wall in front is fine.
        let d = govern(-0.5, &sit(0.1), &p, 3.0);
        assert_eq!((d.speed, d.state), (-0.5, state::CLEAR));
    }

    #[test]
    fn people_and_estop() {
        let p = SafetyParams::default();
        let mut s = sit(20.0);
        s.person_in_path = Some(2.0);
        let d = govern(1.0, &s, &p, 3.0);
        assert_eq!((d.speed, d.state), (0.0, state::STOP_PERSON));
        s.person_in_path = Some(6.0);
        assert_eq!(govern(1.0, &s, &p, 3.0).state, state::CLEAR);
        s.estop = true;
        assert_eq!(govern(-1.0, &s, &p, 3.0).state, state::ESTOP);
        assert_eq!(govern(0.0, &sit(20.0), &p, 3.0).state, state::IDLE);
    }

    #[test]
    fn no_scan() {
        let p = SafetyParams { blind_speed: 0.3, ..Default::default() };
        let d = govern(1.0, &Situation::default(), &p, 3.0);
        assert_eq!((d.speed, d.state), (0.3, state::NO_SCAN));
        let p = SafetyParams::default();
        let d = govern(1.0, &Situation::default(), &p, 3.0);
        assert_eq!((d.speed, d.state), (0.0, state::NO_SCAN));
    }
}
