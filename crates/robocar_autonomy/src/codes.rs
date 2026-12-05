//! Numeric codes shared with robocar_interfaces (NavStatus.MODE_*, SafetyStatus.STATE_*).
//! The message definitions carry the same values; a test in each node keeps them in sync.

/// `robocar_interfaces/NavStatus.mode`.
pub mod nav {
    pub const IDLE: u8 = 0;
    pub const FOLLOWING: u8 = 1;
    pub const WAITING: u8 = 2;
    pub const AVOIDING: u8 = 3;
    pub const ARRIVED: u8 = 4;
    pub const NO_FIX: u8 = 5;
    pub const PAUSED: u8 = 6;

    pub fn name(mode: u8) -> &'static str {
        match mode {
            IDLE => "idle",
            FOLLOWING => "following route",
            // For a person in the path, or for somebody to look for people: the status
            // message says which.
            WAITING => "waiting",
            AVOIDING => "going around an obstacle",
            ARRIVED => "arrived",
            NO_FIX => "waiting for GPS fix",
            PAUSED => "paused",
            _ => "unknown",
        }
    }
}

/// `robocar_interfaces/SafetyStatus.state`.
pub mod safety {
    pub const IDLE: u8 = 0;
    pub const CLEAR: u8 = 1;
    pub const SLOW: u8 = 2;
    pub const STOP_OBSTACLE: u8 = 3;
    pub const STOP_PERSON: u8 = 4;
    pub const ESTOP: u8 = 5;
    pub const NO_SCAN: u8 = 6;

    pub fn name(state: u8) -> &'static str {
        match state {
            IDLE => "idle",
            CLEAR => "clear",
            SLOW => "slowing for an obstacle",
            STOP_OBSTACLE => "stopped: obstacle",
            STOP_PERSON => "stopped: person in path",
            ESTOP => "EMERGENCY STOP",
            NO_SCAN => "no camera frames (speed limited)",
            _ => "unknown",
        }
    }

    /// True if the governor is holding the car.
    pub fn is_stop(state: u8) -> bool {
        matches!(state, STOP_OBSTACLE | STOP_PERSON | ESTOP)
    }
}
