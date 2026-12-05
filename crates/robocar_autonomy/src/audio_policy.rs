//! What the car plays and says: the music mood for each driving situation, and the voice
//! announcements for events (a person in the way, an obstacle, the line lost, ...).
//!
//! The track is a loop: the car follows its line until it is stopped, so there is no
//! "arrived". A car that has lost the line and stands is `Stopped`, like one held for a
//! person.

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
    /// Following the line with the track clear.
    Cruise,
    /// Slowing for or going around an obstacle, or looking for the line.
    Caution,
    /// Held: a person or an obstacle in the way, the line lost, waiting for the camera,
    /// or the emergency stop.
    Stopped,
}

impl Mood {
    pub const ALL: [Mood; 5] = [Mood::Idle, Mood::Manual, Mood::Cruise, Mood::Caution, Mood::Stopped];

    pub fn folder(self) -> &'static str {
        match self {
            Mood::Idle => "idle",
            Mood::Manual => "manual",
            Mood::Cruise => "cruise",
            Mood::Caution => "caution",
            Mood::Stopped => "stopped",
        }
    }

    pub fn from_name(s: &str) -> Option<Mood> {
        Mood::ALL.into_iter().find(|m| m.folder() == s)
    }

    /// How long a new situation must last before the music changes: stops change it at
    /// once, the rest wait so the music does not flap.
    pub fn settle_time(self) -> Duration {
        match self {
            Mood::Stopped => Duration::from_millis(500),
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

/// The safety state as far as music and announcements go. While nobody drives, the
/// governor reports what would block a start: a parked car with someone standing in
/// front of it reports "stopped: person in path" all the time. That is not a stop.
fn held_state(safety_state: u8, driving: bool) -> u8 {
    match safety_state {
        safety::STOP_PERSON | safety::STOP_OBSTACLE if !driving => safety::IDLE,
        s => s,
    }
}

pub fn mood(s: &DriveState) -> Mood {
    let held = held_state(s.safety_state, s.manual || nav::active(s.nav_mode));
    if safety::is_stop(held) || matches!(s.nav_mode, nav::WAITING | nav::LOST) {
        return Mood::Stopped;
    }
    if matches!(s.nav_mode, nav::AVOIDING | nav::SEARCHING) || s.safety_state == safety::SLOW {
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
    /// Since when the situation has been another than `current`.
    away_since: Option<Instant>,
}

/// The music changes at the latest when it has not fitted the situation for this long,
/// also if no other situation lasted long enough to settle (driving past obstacles
/// alternates between cruise and caution every second or two).
const UNSETTLED_FOR: Duration = Duration::from_secs(6);

impl MoodTracker {
    pub fn current(&self) -> Option<Mood> {
        self.current
    }

    /// Feed the latest mood; returns the new mood when the music should change.
    pub fn update(&mut self, now: Instant, m: Mood) -> Option<Mood> {
        if self.current == Some(m) {
            self.candidate = None;
            self.away_since = None;
            return None;
        }
        let away_since = *self.away_since.get_or_insert(now);
        let since = match self.candidate {
            Some((c, since)) if c == m => since,
            _ => {
                self.candidate = Some((m, now));
                now
            }
        };
        if now.duration_since(since) >= m.settle_time() || now.duration_since(away_since) >= UNSETTLED_FOR {
            self.current = Some(m);
            self.candidate = None;
            self.away_since = None;
            return Some(m);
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
    /// The navigator's status says that it waits for the camera (nobody looking for
    /// people, `watch::nobody_looking`, or the camera not ready to place the line,
    /// `watch::camera_not_ready`), not for a person. Set it before `on_status`.
    pub unwatched: bool,
    /// The mode the navigator was in before such a wait.
    unwatched_from: Option<u8>,
    last_said: HashMap<&'static str, Instant>,
    /// Shortest time between two announcements of the same kind.
    pub repeat_after: Duration,
}

impl Default for Announcer {
    fn default() -> Self {
        Announcer {
            prev_nav: nav::IDLE,
            prev_safety: safety::IDLE,
            unwatched: false,
            unwatched_from: None,
            last_said: HashMap::new(),
            repeat_after: Duration::from_secs(20),
        }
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
    ///
    /// `nav_mode` and `safety_state` are `None` while there is no recent status from
    /// that node (it is starting, restarting or gone). Nothing is said about a state
    /// that is not known: a safety node that went quiet has not released the emergency
    /// stop. `commanded` says that a speed is being asked for
    /// (`SafetyStatus.requested_speed` is not zero): someone is driving.
    pub fn on_status(&mut self, now: Instant, nav_mode: Option<u8>, safety_state: Option<u8>, commanded: bool) -> Vec<String> {
        let mut out = Vec::new();
        let short = Duration::from_secs(3);
        let (pn, ps) = (self.prev_nav, self.prev_safety);
        let nav_mode = nav_mode.unwrap_or(pn);
        let driving = commanded || nav::active(nav_mode);
        let safety_state = safety_state.map_or(ps, |s| held_state(s, driving));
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
            // "Resuming" only if the car is going to: not when the drive was stopped
            // while the person stood there.
            if ps == safety::STOP_PERSON && !safety::is_stop(safety_state) && driving {
                self.say(now, "person_clear", short, "Thank you. The path is clear. Resuming.".into(), &mut out);
            }
        }
        // After a person, "the path is clear" is what there is to say.
        if safety_state == safety::STOP_PERSON {
            self.unwatched_from = None;
        }
        if nav_mode != pn {
            let unwatched_from = self.unwatched_from.take();
            let from = unwatched_from.unwrap_or(pn);
            match nav_mode {
                // Held with nobody in the way: the navigator waits until the camera can
                // place the line and its model looks for people (again).
                nav::WAITING if self.unwatched => {
                    self.unwatched_from = Some(pn);
                    self.say(now, "unwatched", self.repeat_after, "Waiting for the camera.".into(), &mut out)
                }
                nav::FOLLOWING if from == nav::PAUSED => self.say(now, "resume", short, "Resuming.".into(), &mut out),
                nav::FOLLOWING if from == nav::IDLE => self.say(now, "start", short, "Following the track.".into(), &mut out),
                nav::FOLLOWING if from == nav::LOST => self.say(now, "found", short, "Found the line again.".into(), &mut out),
                nav::FOLLOWING if unwatched_from.is_some() => self.say(now, "resume", short, "Resuming.".into(), &mut out),
                nav::AVOIDING => self.say(now, "avoid", Duration::from_secs(8), "Obstacle ahead. Going around it.".into(), &mut out),
                nav::LOST if matches!(from, nav::IDLE | nav::PAUSED) => {
                    self.say(now, "no_line", short, "I cannot see the line. Put me on the track.".into(), &mut out)
                }
                nav::LOST => self.say(now, "lost", short, "I have lost the line. Stopping.".into(), &mut out),
                nav::PAUSED => self.say(now, "pause", short, "Paused.".into(), &mut out),
                nav::IDLE if nav::active(pn) || pn == nav::PAUSED => self.say(now, "stop", short, "Stopped.".into(), &mut out),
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
        assert_eq!(st(nav::SEARCHING, safety::CLEAR, false), Mood::Caution);
        assert_eq!(st(nav::FOLLOWING, safety::STOP_PERSON, false), Mood::Stopped);
        assert_eq!(st(nav::LOST, safety::CLEAR, false), Mood::Stopped);
        assert_eq!(st(nav::PAUSED, safety::IDLE, false), Mood::Idle);
        assert_eq!(Mood::from_name("cruise"), Some(Mood::Cruise));
        assert_eq!(Mood::from_name("arrived"), None);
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
        let mut on = |s: u64, nav_mode: u8, safety_state: u8| a.on_status(t0 + Duration::from_secs(s), Some(nav_mode), Some(safety_state), false);
        assert_eq!(on(0, nav::FOLLOWING, safety::CLEAR), vec!["Following the track."]);
        assert_eq!(on(0, nav::WAITING, safety::STOP_PERSON), vec!["Person ahead. Stopping."]);
        assert_eq!(on(5, nav::FOLLOWING, safety::CLEAR), vec!["Thank you. The path is clear. Resuming."]);
        assert!(on(6, nav::FOLLOWING, safety::CLEAR).is_empty());
        // A gap in the line: looking for it is not worth a word, losing it is.
        assert!(on(7, nav::SEARCHING, safety::CLEAR).is_empty());
        assert!(on(8, nav::FOLLOWING, safety::CLEAR).is_empty());
        assert!(on(9, nav::SEARCHING, safety::CLEAR).is_empty());
        assert_eq!(on(10, nav::LOST, safety::CLEAR), vec!["I have lost the line. Stopping."]);
        assert_eq!(on(14, nav::FOLLOWING, safety::CLEAR), vec!["Found the line again."]);
        assert_eq!(on(15, nav::PAUSED, safety::ESTOP), vec!["Emergency stop.", "Paused."]);
        assert_eq!(on(16, nav::PAUSED, safety::IDLE), vec!["Emergency stop released."]);
        assert_eq!(on(17, nav::FOLLOWING, safety::CLEAR), vec!["Resuming."]);
        assert_eq!(on(30, nav::IDLE, safety::IDLE), vec!["Stopped."]);
        // Started off the track.
        assert_eq!(on(40, nav::LOST, safety::CLEAR), vec!["I cannot see the line. Put me on the track."]);
    }

    /// The navigator waits while the detector's model is not looking for people
    /// (`require_people_check`), or while the camera cannot place the line yet: the same
    /// mode as waiting for a person, with nobody there.
    #[test]
    fn a_drive_that_waits_for_the_camera_says_so() {
        let t0 = Instant::now();
        let mut a = Announcer::default();
        let mut on = |s: u64, nav_mode: u8, unwatched: bool, safety_state: u8| {
            a.unwatched = unwatched;
            a.on_status(t0 + Duration::from_secs(s), Some(nav_mode), Some(safety_state), false)
        };
        // Started before the model has loaded.
        assert_eq!(on(0, nav::WAITING, true, safety::IDLE), vec!["Waiting for the camera."]);
        assert!(on(5, nav::WAITING, true, safety::IDLE).is_empty());
        assert_eq!(on(10, nav::FOLLOWING, false, safety::CLEAR), vec!["Following the track."]);
        // The camera stops on the way and comes back.
        assert_eq!(on(40, nav::WAITING, true, safety::CLEAR), vec!["Waiting for the camera."]);
        assert_eq!(on(45, nav::FOLLOWING, false, safety::CLEAR), vec!["Resuming."]);
        // A person is not the camera, whatever the governor says when the status is read.
        assert_eq!(on(60, nav::WAITING, false, safety::STOP_PERSON), vec!["Person ahead. Stopping."]);
        assert_eq!(on(70, nav::FOLLOWING, false, safety::CLEAR), vec!["Thank you. The path is clear. Resuming."]);
        assert!(on(80, nav::WAITING, false, safety::SLOW).is_empty());
        assert!(on(85, nav::FOLLOWING, false, safety::CLEAR).is_empty());
        // The camera stops, and when it is back somebody stands there: one sentence when
        // they have gone, not two.
        assert_eq!(on(100, nav::WAITING, true, safety::CLEAR), vec!["Waiting for the camera."]);
        assert_eq!(on(105, nav::WAITING, false, safety::STOP_PERSON), vec!["Person ahead. Stopping."]);
        assert_eq!(on(115, nav::FOLLOWING, false, safety::CLEAR), vec!["Thank you. The path is clear. Resuming."]);
        // Around something right after the camera is back: that is what to say.
        assert_eq!(on(140, nav::WAITING, true, safety::CLEAR), vec!["Waiting for the camera."]);
        assert_eq!(on(145, nav::AVOIDING, false, safety::SLOW), vec!["Obstacle ahead. Going around it."]);
        assert!(on(150, nav::FOLLOWING, false, safety::CLEAR).is_empty());
    }

    #[test]
    fn a_node_that_went_quiet_has_not_changed_state() {
        let t0 = Instant::now();
        let mut a = Announcer::default();
        let mut on = |s: u64, nav_mode: Option<u8>, safety_state: Option<u8>| a.on_status(t0 + Duration::from_secs(s), nav_mode, safety_state, false);
        // Nothing heard yet at start: nothing to say.
        assert!(on(0, None, None).is_empty());
        assert_eq!(on(1, Some(nav::FOLLOWING), Some(safety::CLEAR)), vec!["Following the track."]);
        assert_eq!(on(2, Some(nav::FOLLOWING), Some(safety::ESTOP)), vec!["Emergency stop."]);
        // robocar-safety is restarted: no status for a few seconds. The emergency stop
        // was not released (the website repeats it to the new node), so do not say so.
        assert!(on(5, Some(nav::FOLLOWING), None).is_empty());
        assert!(on(8, Some(nav::FOLLOWING), Some(safety::ESTOP)).is_empty());
        // The navigator is restarted: the drive has not been "stopped" until it says so.
        assert!(on(10, None, Some(safety::ESTOP)).is_empty());
        assert_eq!(on(13, Some(nav::IDLE), Some(safety::ESTOP)), vec!["Stopped."]);
        // A safety node that comes back without the stop did release it.
        assert!(on(15, Some(nav::IDLE), None).is_empty());
        assert_eq!(on(18, Some(nav::IDLE), Some(safety::IDLE)), vec!["Emergency stop released."]);
    }

    #[test]
    fn a_parked_car_does_not_announce_the_people_around_it() {
        use crate::safety::{govern, SafetyParams, Situation};
        // What robocar-safety reports while nobody drives and somebody stands 2 m in
        // front of the car, or the car is parked facing a wall: what would block a start.
        let params = SafetyParams::default();
        let open = Situation { free_ahead: Some(10.0), free_behind: Some(5.0), ..Default::default() };
        let person = govern(0.0, &Situation { person_in_path: Some(2.0), ..open }, &params, 3.0).state;
        let wall = govern(0.0, &Situation { free_ahead: Some(0.2), ..open }, &params, 3.0).state;
        let clear = govern(0.0, &open, &params, 3.0).state;
        assert_eq!((person, wall, clear), (safety::STOP_PERSON, safety::STOP_OBSTACLE, safety::IDLE));

        let t0 = Instant::now();
        let mut a = Announcer::default();
        let mut on = |s: u64, nav_mode: u8, safety_state: u8, commanded: bool| a.on_status(t0 + Duration::from_secs(s), Some(nav_mode), Some(safety_state), commanded);
        // Parked, people walk past, for a minute: silence, and the parked music.
        for s in 0..60 {
            let state = [clear, person, person, clear, wall][s as usize % 5];
            for nav_mode in [nav::IDLE, nav::PAUSED] {
                assert_ne!(mood(&DriveState { nav_mode, safety_state: state, manual: false }), Mood::Stopped);
            }
            assert_eq!(on(s, nav::IDLE, state, false), Vec::<String>::new(), "second {s}");
        }
        // The drive is started while somebody still stands there: now it is a stop.
        assert_eq!(on(60, nav::IDLE, person, false), Vec::<String>::new());
        assert_eq!(on(61, nav::FOLLOWING, person, false), vec!["Person ahead. Stopping.", "Following the track."]);
        assert_eq!(mood(&DriveState { nav_mode: nav::FOLLOWING, safety_state: person, manual: false }), Mood::Stopped);
        assert_eq!(on(70, nav::FOLLOWING, safety::CLEAR, true), vec!["Thank you. The path is clear. Resuming."]);
        // Stopped for a person again, and the drive is stopped from the phone while the
        // person is still there: the car is not "resuming".
        assert_eq!(on(80, nav::WAITING, safety::STOP_PERSON, false), vec!["Person ahead. Stopping."]);
        assert_eq!(on(85, nav::IDLE, person, false), vec!["Stopped."]);
        assert_eq!(on(90, nav::IDLE, clear, false), Vec::<String>::new());
        // Driving with the controller towards somebody is a stop as well.
        assert_eq!(on(100, nav::IDLE, safety::STOP_PERSON, true), vec!["Person ahead. Stopping."]);
        assert_eq!(on(105, nav::IDLE, safety::CLEAR, true), vec!["Thank you. The path is clear. Resuming."]);
    }

    #[test]
    fn every_mood_and_every_announcement_can_happen() {
        let navs = [nav::IDLE, nav::FOLLOWING, nav::WAITING, nav::AVOIDING, nav::SEARCHING, nav::LOST, nav::PAUSED];
        let safeties = [safety::IDLE, safety::CLEAR, safety::SLOW, safety::STOP_OBSTACLE, safety::STOP_PERSON, safety::ESTOP, safety::NO_SCAN];
        let mut moods = std::collections::HashSet::new();
        let mut said = std::collections::BTreeSet::new();
        let t0 = Instant::now();
        for (n1, s1, c1) in navs.iter().flat_map(|n| safeties.iter().flat_map(move |s| [false, true].map(|c| (*n, *s, c)))) {
            moods.insert(mood(&DriveState { nav_mode: n1, safety_state: s1, manual: c1 }));
            // Every change from one published state to another.
            for (n2, s2, c2) in navs.iter().flat_map(|n| safeties.iter().flat_map(move |s| [false, true].map(|c| (*n, *s, c)))) {
                for unwatched in [false, true] {
                    let mut a = Announcer::default();
                    a.on_status(t0, Some(n1), Some(s1), c1);
                    a.unwatched = unwatched;
                    said.extend(a.on_status(t0 + Duration::from_secs(60), Some(n2), Some(s2), c2));
                }
            }
        }
        assert_eq!(moods.len(), Mood::ALL.len(), "{moods:?}");
        let expected = [
            "Emergency stop released.",
            "Emergency stop.",
            "Following the track.",
            "Found the line again.",
            "I cannot see the line. Put me on the track.",
            "I have lost the line. Stopping.",
            "Obstacle ahead. Going around it.",
            "Obstacle too close. Stopping.",
            "Paused.",
            "Person ahead. Stopping.",
            "Resuming.",
            "Stopped.",
            "Thank you. The path is clear. Resuming.",
            "Waiting for the camera.",
        ];
        assert_eq!(said.iter().map(String::as_str).collect::<Vec<_>>(), expected);
    }

    #[test]
    fn music_follows_a_situation_that_never_settles() {
        let t0 = Instant::now();
        let at = |ms: u64| t0 + Duration::from_millis(ms);
        let mut m = MoodTracker::default();
        m.update(at(0), Mood::Stopped);
        assert_eq!(m.update(at(600), Mood::Stopped), Some(Mood::Stopped));
        // The person leaves and the car drives on past obstacles: clear for a second or
        // two, slowed for a second or two, and so on. Neither lasts 3 s, but the
        // "stopped" music must not go on for the rest of the drive.
        let mut changes = Vec::new();
        for step in 0..300u64 {
            let ms = 1_000 + step * 200;
            let situation = if (ms / 2_000) % 2 == 0 { Mood::Cruise } else { Mood::Caution };
            if let Some(new) = m.update(at(ms), situation) {
                changes.push((ms, new));
            }
        }
        assert_eq!(changes.len(), 1, "{changes:?}");
        assert!(changes[0].0 <= 1_000 + 6_000, "{changes:?}");
        assert_ne!(m.current(), Some(Mood::Stopped));
        // A blip shorter than its settle time still changes nothing.
        let now = 100_000;
        let before = m.current().unwrap();
        m.update(at(now), before);
        assert_eq!(m.update(at(now + 200), Mood::Stopped), None);
        assert_eq!(m.update(at(now + 400), before), None);
        assert_eq!(m.current(), Some(before));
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
