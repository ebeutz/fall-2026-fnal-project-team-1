//! What the car plays and says: the music mood for each driving situation, and the voice
//! announcements for events (a person in the way, an obstacle, arriving, ...).

use crate::codes::{nav, safety};
use std::collections::HashMap;
use std::time::{Duration, Instant};

/// A driving situation with its own music. Each has a folder of the same name under the
/// music directory.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Mood {
    /// Parked, nothing happening.
    Idle,
    /// Someone is driving with the controller.
    Manual,
    /// Following a route with the road clear.
    Cruise,
    /// Slowing for or going around an obstacle.
    Caution,
    /// Held: a person or an obstacle in the way, or the emergency stop.
    Stopped,
    /// Destination reached.
    Arrived,
}

impl Mood {
    pub const ALL: [Mood; 6] = [Mood::Idle, Mood::Manual, Mood::Cruise, Mood::Caution, Mood::Stopped, Mood::Arrived];

    pub fn folder(self) -> &'static str {
        match self {
            Mood::Idle => "idle",
            Mood::Manual => "manual",
            Mood::Cruise => "cruise",
            Mood::Caution => "caution",
            Mood::Stopped => "stopped",
            Mood::Arrived => "arrived",
        }
    }

    pub fn from_name(s: &str) -> Option<Mood> {
        Mood::ALL.into_iter().find(|m| m.folder() == s)
    }

    /// How long a new situation must last before the music changes: stops change it at
    /// once, the rest wait so the music does not flap.
    pub fn settle_time(self) -> Duration {
        match self {
            Mood::Stopped | Mood::Arrived => Duration::from_millis(500),
            _ => Duration::from_secs(3),
        }
    }
}

/// The car's state as the audio node sees it.
#[derive(Clone, Copy, Debug, Default)]
pub struct DriveState {
    pub nav_mode: u8,
    pub safety_state: u8,
    /// A controller is driving (robocar-safety reports the command source).
    pub manual: bool,
}

pub fn mood(s: &DriveState) -> Mood {
    if safety::is_stop(s.safety_state) || s.nav_mode == nav::WAITING {
        return Mood::Stopped;
    }
    if s.nav_mode == nav::ARRIVED {
        return Mood::Arrived;
    }
    if s.nav_mode == nav::AVOIDING || s.safety_state == safety::SLOW {
        return Mood::Caution;
    }
    if s.manual {
        return Mood::Manual;
    }
    if s.nav_mode == nav::FOLLOWING {
        return Mood::Cruise;
    }
    Mood::Idle
}

/// Debounces mood changes.
#[derive(Debug, Default)]
pub struct MoodTracker {
    current: Option<Mood>,
    candidate: Option<(Mood, Instant)>,
}

impl MoodTracker {
    pub fn current(&self) -> Option<Mood> {
        self.current
    }

    /// Feed the latest mood; returns the new mood when the music should change.
    pub fn update(&mut self, now: Instant, m: Mood) -> Option<Mood> {
        if self.current == Some(m) {
            self.candidate = None;
            return None;
        }
        match self.candidate {
            Some((c, since)) if c == m => {
                if now.duration_since(since) >= m.settle_time() {
                    self.current = Some(m);
                    self.candidate = None;
                    return Some(m);
                }
            }
            _ => self.candidate = Some((m, now)),
        }
        None
    }
}

/// Something the camera sees, for announcements.
#[derive(Clone, Debug)]
pub struct Seen {
    pub class: String,
    /// m, if known.
    pub distance: Option<f64>,
    pub in_path: bool,
}

/// Turns state changes and sightings into sentences, without repeating itself.
#[derive(Debug)]
pub struct Announcer {
    prev_nav: u8,
    prev_safety: u8,
    last_said: HashMap<&'static str, Instant>,
    /// Shortest time between two announcements of the same kind.
    pub repeat_after: Duration,
}

impl Default for Announcer {
    fn default() -> Self {
        Announcer { prev_nav: nav::IDLE, prev_safety: safety::IDLE, last_said: HashMap::new(), repeat_after: Duration::from_secs(20) }
    }
}

impl Announcer {
    fn say(&mut self, now: Instant, key: &'static str, cooldown: Duration, text: String, out: &mut Vec<String>) {
        if self.last_said.get(key).is_some_and(|&t| now.duration_since(t) < cooldown) {
            return;
        }
        self.last_said.insert(key, now);
        out.push(text);
    }

    /// Announcements for changes of the navigator's mode and the safety state.
    pub fn on_status(&mut self, now: Instant, nav_mode: u8, safety_state: u8, route: &str) -> Vec<String> {
        let mut out = Vec::new();
        let short = Duration::from_secs(3);
        let (pn, ps) = (self.prev_nav, self.prev_safety);
        self.prev_nav = nav_mode;
        self.prev_safety = safety_state;

        if safety_state != ps {
            match safety_state {
                safety::ESTOP => self.say(now, "estop", Duration::ZERO, "Emergency stop.".into(), &mut out),
                safety::STOP_PERSON => self.say(now, "person_stop", short, "Person ahead. Stopping.".into(), &mut out),
                safety::STOP_OBSTACLE if nav_mode != nav::IDLE => {
                    self.say(now, "obstacle_stop", self.repeat_after, "Obstacle too close. Stopping.".into(), &mut out)
                }
                _ => {}
            }
            if ps == safety::ESTOP && safety_state != safety::ESTOP {
                self.say(now, "estop_release", Duration::ZERO, "Emergency stop released.".into(), &mut out);
            }
            if ps == safety::STOP_PERSON && !safety::is_stop(safety_state) {
                self.say(now, "person_clear", short, "Thank you. The path is clear. Resuming.".into(), &mut out);
            }
        }
        if nav_mode != pn {
            let route = if route.is_empty() { "the destination".to_string() } else { route.replace(['_', '-'], " ") };
            match nav_mode {
                nav::FOLLOWING if pn == nav::PAUSED => self.say(now, "resume", short, "Resuming the route.".into(), &mut out),
                nav::FOLLOWING if matches!(pn, nav::IDLE | nav::ARRIVED | nav::NO_FIX) => {
                    self.say(now, "start", short, format!("Starting the route to {route}."), &mut out)
                }
                nav::AVOIDING => self.say(now, "avoid", Duration::from_secs(8), "Obstacle ahead. Going around it.".into(), &mut out),
                nav::ARRIVED => self.say(now, "arrived", short, "We have arrived at the destination.".into(), &mut out),
                nav::NO_FIX => self.say(now, "nofix", self.repeat_after, "Waiting for a GPS fix.".into(), &mut out),
                nav::PAUSED => self.say(now, "pause", short, "Route paused.".into(), &mut out),
                nav::IDLE if matches!(pn, nav::FOLLOWING | nav::AVOIDING | nav::WAITING | nav::PAUSED | nav::NO_FIX) => {
                    self.say(now, "stop", short, "Route stopped.".into(), &mut out)
                }
                _ => {}
            }
        }
        out
    }

    /// Announcements for what the camera sees.
    pub fn on_seen(&mut self, now: Instant, seen: &[Seen]) -> Vec<String> {
        let mut out = Vec::new();
        let within = |s: &Seen, m: f64| s.distance.is_none_or(|d| d <= m);
        let every = self.repeat_after;
        for s in seen {
            match s.class.as_str() {
                "stop sign" if within(s, 10.0) => self.say(now, "stop_sign", every * 2, "Stop sign ahead.".into(), &mut out),
                "traffic light" if within(s, 12.0) => self.say(now, "light", every * 2, "Traffic light ahead.".into(), &mut out),
                "traffic cone" | "cone" if s.in_path && within(s, 6.0) => {
                    self.say(now, "cone", every, "Traffic cone ahead.".into(), &mut out)
                }
                "car" | "truck" | "bus" | "motorcycle" if within(s, 6.0) => {
                    self.say(now, "vehicle", every, "Vehicle ahead. Watch out.".into(), &mut out)
                }
                "person" if !s.in_path && within(s, 4.0) => {
                    self.say(now, "greet", every * 3, "Hello there! I am an autonomous robocar.".into(), &mut out)
                }
                "dog" | "cat" if within(s, 5.0) => self.say(now, "pet", every * 3, "Hello, little friend!".into(), &mut out),
                "bicycle" if within(s, 6.0) => self.say(now, "bike", every, "Bicycle nearby.".into(), &mut out),
                _ => {}
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn moods() {
        let st = |nav_mode, safety_state, manual| mood(&DriveState { nav_mode, safety_state, manual });
        assert_eq!(st(nav::IDLE, safety::IDLE, false), Mood::Idle);
        assert_eq!(st(nav::IDLE, safety::CLEAR, true), Mood::Manual);
        assert_eq!(st(nav::FOLLOWING, safety::CLEAR, false), Mood::Cruise);
        assert_eq!(st(nav::FOLLOWING, safety::SLOW, false), Mood::Caution);
        assert_eq!(st(nav::AVOIDING, safety::CLEAR, false), Mood::Caution);
        assert_eq!(st(nav::FOLLOWING, safety::STOP_PERSON, false), Mood::Stopped);
        assert_eq!(st(nav::ARRIVED, safety::IDLE, false), Mood::Arrived);
        assert_eq!(Mood::from_name("cruise"), Some(Mood::Cruise));
    }

    #[test]
    fn mood_changes_settle() {
        let t0 = Instant::now();
        let mut m = MoodTracker::default();
        assert_eq!(m.update(t0, Mood::Cruise), None);
        assert_eq!(m.update(t0 + Duration::from_secs(1), Mood::Cruise), None);
        assert_eq!(m.update(t0 + Duration::from_secs(3), Mood::Cruise), Some(Mood::Cruise));
        // A brief caution does not change the music...
        assert_eq!(m.update(t0 + Duration::from_secs(4), Mood::Caution), None);
        assert_eq!(m.update(t0 + Duration::from_secs(5), Mood::Cruise), None);
        // ...a stop does, quickly.
        assert_eq!(m.update(t0 + Duration::from_secs(6), Mood::Stopped), None);
        assert_eq!(m.update(t0 + Duration::from_millis(6600), Mood::Stopped), Some(Mood::Stopped));
        assert_eq!(m.current(), Some(Mood::Stopped));
    }

    #[test]
    fn announcements() {
        let t0 = Instant::now();
        let mut a = Announcer::default();
        assert_eq!(a.on_status(t0, nav::FOLLOWING, safety::CLEAR, "geisel_library"), vec!["Starting the route to geisel library."]);
        assert_eq!(a.on_status(t0, nav::WAITING, safety::STOP_PERSON, ""), vec!["Person ahead. Stopping."]);
        let s = a.on_status(t0 + Duration::from_secs(5), nav::FOLLOWING, safety::CLEAR, "");
        assert_eq!(s, vec!["Thank you. The path is clear. Resuming."]);
        assert!(a.on_status(t0 + Duration::from_secs(6), nav::FOLLOWING, safety::CLEAR, "").is_empty());
        assert_eq!(a.on_status(t0 + Duration::from_secs(7), nav::ARRIVED, safety::IDLE, ""), vec!["We have arrived at the destination."]);
        assert_eq!(a.on_status(t0 + Duration::from_secs(8), nav::ARRIVED, safety::ESTOP, ""), vec!["Emergency stop."]);
        assert_eq!(a.on_status(t0 + Duration::from_secs(9), nav::ARRIVED, safety::IDLE, ""), vec!["Emergency stop released."]);
    }

    #[test]
    fn sightings_do_not_repeat() {
        let t0 = Instant::now();
        let mut a = Announcer::default();
        let sign = Seen { class: "stop sign".into(), distance: Some(5.0), in_path: false };
        assert_eq!(a.on_seen(t0, std::slice::from_ref(&sign)), vec!["Stop sign ahead."]);
        assert!(a.on_seen(t0 + Duration::from_secs(10), std::slice::from_ref(&sign)).is_empty());
        let far = Seen { class: "car".into(), distance: Some(30.0), in_path: true };
        assert!(a.on_seen(t0, &[far]).is_empty());
        let person = Seen { class: "person".into(), distance: Some(2.0), in_path: false };
        assert_eq!(a.on_seen(t0, &[person]).len(), 1);
    }
}
