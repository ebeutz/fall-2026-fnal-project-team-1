//! What the car plays and says: the music mood for each driving situation, and the voice
//! announcements for events (a person in the way, an obstacle, arriving, ...).

use crate::codes::{nav, safety};
use crate::route::{GOTO_ROUTE, REVERSED_SUFFIX};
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

/// The navigator is driving a route (or held on it by something in the way).
fn on_route(nav_mode: u8) -> bool {
    matches!(nav_mode, nav::FOLLOWING | nav::WAITING | nav::AVOIDING)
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
    let held = held_state(s.safety_state, s.manual || on_route(s.nav_mode));
    if safety::is_stop(held) || s.nav_mode == nav::WAITING {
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

/// A route's name as it is said: words apart by spaces ("geisel_library" is "geisel
/// library"), and no punctuation at its end that would double the sentence's.
fn spoken_name(name: &str) -> String {
    let words: Vec<&str> = name.split(|c: char| c == '_' || c == '-' || c.is_whitespace()).filter(|w| !w.is_empty()).collect();
    words.join(" ").trim_end_matches(['.', ',', ';', ':', '!', '?']).to_string()
}

/// What the car says when it sets off on `route` (the navigator's name for it): a stored
/// route by its name, one driven back to its start ("loop (reversed)") as such, and the
/// website's "Drive straight there" (the navigator's route [`GOTO_ROUTE`]) as a drive to
/// the destination. "Starting the route to goto." is what it used to say for that.
pub fn start_sentence(route: &str) -> String {
    if route == GOTO_ROUTE {
        return "Driving straight to the destination.".into();
    }
    let (name, back) = match route.strip_suffix(REVERSED_SUFFIX) {
        Some(forward) => (spoken_name(forward), true),
        None => (spoken_name(route), false),
    };
    match (name.is_empty(), back) {
        (true, false) => "Starting the route.".into(),
        (true, true) => "Driving the route back to its start.".into(),
        (false, false) => format!("Starting the route {name}."),
        (false, true) => format!("Driving the route {name} back to its start."),
    }
}

/// What is wrong with a sentence the car says, if anything: a placeholder left unfilled,
/// doubled spaces or punctuation, a space before punctuation, a name the navigator uses
/// for itself ("goto", "x (reversed)", "geisel_library"), or not starting with a capital
/// and ending with a full stop, an exclamation or a question mark. For the tests of
/// everything the car can say (here and in `robocar_core`).
pub fn sentence_problem(text: &str) -> Option<String> {
    let problem = |what: &str| Some(format!("{what}: {text:?}"));
    if text.trim() != text || text.is_empty() {
        return problem("blank, or spaces at an end");
    }
    if text.contains('{') || text.contains('}') || text.contains("{{") {
        return problem("an unfilled placeholder");
    }
    if text.contains("  ") {
        return problem("a doubled space");
    }
    let punct = |c: char| matches!(c, '.' | ',' | ';' | ':' | '!' | '?');
    let chars: Vec<char> = text.chars().collect();
    if chars.windows(2).any(|w| punct(w[0]) && punct(w[1])) {
        return problem("doubled punctuation");
    }
    if chars.windows(2).any(|w| w[0].is_whitespace() && punct(w[1])) {
        return problem("a space before punctuation");
    }
    let lower = text.to_lowercase();
    if lower.split(|c: char| !c.is_alphanumeric()).any(|w| w == GOTO_ROUTE) || text.contains('_') || text.contains(REVERSED_SUFFIX.trim()) {
        return problem("a name the navigator uses for itself");
    }
    if !chars[0].is_uppercase() {
        return problem("not in sentence case");
    }
    // Every sentence in it starts with a capital.
    if chars.windows(3).any(|w| matches!(w[0], '.' | '!' | '?') && w[1] == ' ' && w[2].is_lowercase()) {
        return problem("a sentence that does not start with a capital");
    }
    if !matches!(chars[chars.len() - 1], '.' | '!' | '?') {
        return problem("no full stop at the end");
    }
    None
}

/// How long after the car said in its own words that the emergency stop is engaged its
/// "Emergency stop." is left out (the status shows the stop within a few hundred ms).
const ESTOP_TOLD_FOR: Duration = Duration::from_secs(3);

/// Turns state changes and sightings into sentences, without repeating itself.
#[derive(Debug)]
pub struct Announcer {
    prev_nav: u8,
    prev_safety: u8,
    /// The navigator's status says that its route waits because nobody is looking for
    /// people (`watch::nobody_looking`), not for a person. Set it before `on_status`.
    pub unwatched: bool,
    /// The navigator has a GPS fix (its status's `fix`). Set it before `on_status`. A
    /// route waiting with a fix waits for the GPS to settle after a start or to be more
    /// accurate: that is no "Waiting for a GPS fix." (which was said at every start).
    pub fix: bool,
    /// The mode the navigator was in before such a wait.
    unwatched_from: Option<u8>,
    /// A route was waiting for a GPS fix at the last status.
    waiting_for_fix: bool,
    /// When the car last said in its own words that the emergency stop is engaged.
    estop_told: Option<Instant>,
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
            fix: false,
            unwatched_from: None,
            waiting_for_fix: false,
            estop_told: None,
            last_said: HashMap::new(),
            repeat_after: Duration::from_secs(20),
        }
    }
}

impl Announcer {
    /// The car has just said, in its own words, that the emergency stop is engaged
    /// ("Simulation on. Emergency stop engaged; ...", "Impact! Emergency stop. ..."): the
    /// "Emergency stop." for that engagement, if it comes within a few seconds, is not
    /// said after it. Any other engagement still is.
    pub fn estop_told(&mut self, now: Instant) {
        self.estop_told = Some(now);
    }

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
    pub fn on_status(&mut self, now: Instant, nav_mode: Option<u8>, safety_state: Option<u8>, commanded: bool, route: &str) -> Vec<String> {
        let mut out = Vec::new();
        let short = Duration::from_secs(3);
        let (pn, ps) = (self.prev_nav, self.prev_safety);
        let nav_mode = nav_mode.unwrap_or(pn);
        let driving = commanded || on_route(nav_mode);
        let safety_state = safety_state.map_or(ps, |s| held_state(s, driving));
        self.prev_nav = nav_mode;
        self.prev_safety = safety_state;

        if safety_state != ps {
            match safety_state {
                safety::ESTOP => {
                    let told = self.estop_told.take().is_some_and(|t| now.saturating_duration_since(t) <= ESTOP_TOLD_FOR);
                    if told {
                        self.last_said.insert("estop", now);
                    } else {
                        self.say(now, "estop", Duration::ZERO, "Emergency stop.".into(), &mut out)
                    }
                }
                safety::STOP_PERSON => self.say(now, "person_stop", short, "Person ahead. Stopping.".into(), &mut out),
                safety::STOP_OBSTACLE if nav_mode != nav::IDLE => {
                    self.say(now, "obstacle_stop", self.repeat_after, "Obstacle too close. Stopping.".into(), &mut out)
                }
                _ => {}
            }
            if ps == safety::ESTOP && safety_state != safety::ESTOP {
                // What was said of the stop was of this one, released now.
                self.estop_told = None;
                self.say(now, "estop_release", Duration::ZERO, "Emergency stop released.".into(), &mut out);
            }
            // "Resuming" only if the car is going to: not when the route was stopped or
            // ended while the person stood there.
            if ps == safety::STOP_PERSON && !safety::is_stop(safety_state) && driving {
                self.say(now, "person_clear", short, "Thank you. The path is clear. Resuming.".into(), &mut out);
            }
        }
        // After a person, "the path is clear" is what there is to say.
        if safety_state == safety::STOP_PERSON {
            self.unwatched_from = None;
        }
        // A route waiting for a fix it does not have: said when that begins, whatever the
        // navigator did before (also when a fix that it had is lost while it waits).
        let waiting_for_fix = nav_mode == nav::NO_FIX && !self.fix;
        if waiting_for_fix && !std::mem::replace(&mut self.waiting_for_fix, true) {
            self.say(now, "nofix", self.repeat_after, "Waiting for a GPS fix.".into(), &mut out);
        }
        self.waiting_for_fix = waiting_for_fix;
        if nav_mode != pn {
            let unwatched_from = self.unwatched_from.take();
            match nav_mode {
                // Held with nobody in the way: the navigator waits until the detector's
                // model looks for people (again).
                nav::WAITING if self.unwatched => {
                    self.unwatched_from = Some(pn);
                    self.say(now, "unwatched", self.repeat_after, "Waiting for the camera.".into(), &mut out)
                }
                nav::FOLLOWING if pn == nav::PAUSED => self.say(now, "resume", short, "Resuming the route.".into(), &mut out),
                nav::FOLLOWING if matches!(unwatched_from.unwrap_or(pn), nav::IDLE | nav::ARRIVED | nav::NO_FIX) => {
                    self.say(now, "start", short, start_sentence(route), &mut out)
                }
                nav::FOLLOWING if unwatched_from.is_some() => self.say(now, "resume", short, "Resuming the route.".into(), &mut out),
                nav::AVOIDING => self.say(now, "avoid", Duration::from_secs(8), "Obstacle ahead. Going around it.".into(), &mut out),
                nav::ARRIVED => self.say(now, "arrived", short, "We have arrived at the destination.".into(), &mut out),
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
        let mut on = |s: u64, nav_mode: u8, safety_state: u8, route: &str| {
            a.on_status(t0 + Duration::from_secs(s), Some(nav_mode), Some(safety_state), false, route)
        };
        assert_eq!(on(0, nav::FOLLOWING, safety::CLEAR, "geisel_library"), vec!["Starting the route geisel library."]);
        assert_eq!(on(0, nav::WAITING, safety::STOP_PERSON, ""), vec!["Person ahead. Stopping."]);
        assert_eq!(on(5, nav::FOLLOWING, safety::CLEAR, ""), vec!["Thank you. The path is clear. Resuming."]);
        assert!(on(6, nav::FOLLOWING, safety::CLEAR, "").is_empty());
        assert_eq!(on(7, nav::ARRIVED, safety::IDLE, ""), vec!["We have arrived at the destination."]);
        assert_eq!(on(8, nav::ARRIVED, safety::ESTOP, ""), vec!["Emergency stop."]);
        assert_eq!(on(9, nav::ARRIVED, safety::IDLE, ""), vec!["Emergency stop released."]);
    }

    /// The navigator holds a route while the detector's model is not looking for people
    /// (`require_people_check`): the same mode as waiting for a person, with nobody there.
    #[test]
    fn a_route_that_waits_for_the_camera_says_so() {
        let t0 = Instant::now();
        let mut a = Announcer::default();
        let mut on = |s: u64, nav_mode: u8, unwatched: bool, safety_state: u8| {
            a.unwatched = unwatched;
            a.on_status(t0 + Duration::from_secs(s), Some(nav_mode), Some(safety_state), false, "loop")
        };
        // Started before the model has loaded.
        assert_eq!(on(0, nav::WAITING, true, safety::IDLE), vec!["Waiting for the camera."]);
        assert!(on(5, nav::WAITING, true, safety::IDLE).is_empty());
        assert_eq!(on(10, nav::FOLLOWING, false, safety::CLEAR), vec!["Starting the route loop."]);
        // The camera stops on the way and comes back.
        assert_eq!(on(40, nav::WAITING, true, safety::CLEAR), vec!["Waiting for the camera."]);
        assert_eq!(on(45, nav::FOLLOWING, false, safety::CLEAR), vec!["Resuming the route."]);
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
        let mut on = |s: u64, nav_mode: Option<u8>, safety_state: Option<u8>| a.on_status(t0 + Duration::from_secs(s), nav_mode, safety_state, false, "loop");
        // Nothing heard yet at start: nothing to say.
        assert!(on(0, None, None).is_empty());
        assert_eq!(on(1, Some(nav::FOLLOWING), Some(safety::CLEAR)), vec!["Starting the route loop."]);
        assert_eq!(on(2, Some(nav::FOLLOWING), Some(safety::ESTOP)), vec!["Emergency stop."]);
        // robocar-safety is restarted: no status for a few seconds. The emergency stop
        // was not released (the website repeats it to the new node), so do not say so.
        assert!(on(5, Some(nav::FOLLOWING), None).is_empty());
        assert!(on(8, Some(nav::FOLLOWING), Some(safety::ESTOP)).is_empty());
        // The navigator is restarted: the route has not been "stopped" until it says so.
        assert!(on(10, None, Some(safety::ESTOP)).is_empty());
        assert_eq!(on(13, Some(nav::IDLE), Some(safety::ESTOP)), vec!["Route stopped."]);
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
        let mut on = |s: u64, nav_mode: u8, safety_state: u8, commanded: bool| a.on_status(t0 + Duration::from_secs(s), Some(nav_mode), Some(safety_state), commanded, "loop");
        // Parked, people walk past, for a minute: silence, and the parked music.
        for s in 0..60 {
            let state = [clear, person, person, clear, wall][s as usize % 5];
            for nav_mode in [nav::IDLE, nav::ARRIVED, nav::PAUSED, nav::NO_FIX] {
                assert_ne!(mood(&DriveState { nav_mode, safety_state: state, manual: false }), Mood::Stopped);
            }
            assert_eq!(on(s, nav::IDLE, state, false), Vec::<String>::new(), "second {s}");
        }
        // The route is started while somebody still stands there: now it is a stop.
        assert_eq!(on(60, nav::IDLE, person, false), Vec::<String>::new());
        assert_eq!(on(61, nav::FOLLOWING, person, false), vec!["Person ahead. Stopping.", "Starting the route loop."]);
        assert_eq!(mood(&DriveState { nav_mode: nav::FOLLOWING, safety_state: person, manual: false }), Mood::Stopped);
        assert_eq!(on(70, nav::FOLLOWING, safety::CLEAR, true), vec!["Thank you. The path is clear. Resuming."]);
        // Stopped for a person again, and the route is stopped from the phone while the
        // person is still there: the car is not "resuming".
        assert_eq!(on(80, nav::WAITING, safety::STOP_PERSON, false), vec!["Person ahead. Stopping."]);
        assert_eq!(on(85, nav::IDLE, person, false), vec!["Route stopped."]);
        assert_eq!(on(90, nav::IDLE, clear, false), Vec::<String>::new());
        // Driving with the controller towards somebody is a stop as well.
        assert_eq!(on(100, nav::IDLE, safety::STOP_PERSON, true), vec!["Person ahead. Stopping."]);
        assert_eq!(on(105, nav::IDLE, safety::CLEAR, true), vec!["Thank you. The path is clear. Resuming."]);
    }

    #[test]
    fn every_mood_and_every_announcement_can_happen() {
        let navs = [nav::IDLE, nav::FOLLOWING, nav::WAITING, nav::AVOIDING, nav::ARRIVED, nav::NO_FIX, nav::PAUSED];
        let safeties = [safety::IDLE, safety::CLEAR, safety::SLOW, safety::STOP_OBSTACLE, safety::STOP_PERSON, safety::ESTOP, safety::NO_SCAN];
        let mut moods = std::collections::HashSet::new();
        let mut said = std::collections::BTreeSet::new();
        let t0 = Instant::now();
        for (n1, s1, c1) in navs.iter().flat_map(|n| safeties.iter().flat_map(move |s| [false, true].map(|c| (*n, *s, c)))) {
            moods.insert(mood(&DriveState { nav_mode: n1, safety_state: s1, manual: c1 }));
            // Every change from one published state to another.
            for (n2, s2, c2) in navs.iter().flat_map(|n| safeties.iter().flat_map(move |s| [false, true].map(|c| (*n, *s, c)))) {
                for (unwatched, fix) in [(false, false), (true, false), (false, true), (true, true)] {
                    let mut a = Announcer::default();
                    a.fix = fix;
                    a.on_status(t0, Some(n1), Some(s1), c1, "");
                    a.unwatched = unwatched;
                    said.extend(a.on_status(t0 + Duration::from_secs(60), Some(n2), Some(s2), c2, ""));
                }
            }
        }
        assert_eq!(moods.len(), Mood::ALL.len(), "{moods:?}");
        let expected = [
            "Emergency stop released.",
            "Emergency stop.",
            "Obstacle ahead. Going around it.",
            "Obstacle too close. Stopping.",
            "Person ahead. Stopping.",
            "Resuming the route.",
            "Route paused.",
            "Route stopped.",
            "Starting the route.",
            "Thank you. The path is clear. Resuming.",
            "Waiting for a GPS fix.",
            "Waiting for the camera.",
            "We have arrived at the destination.",
        ];
        assert_eq!(said.iter().map(String::as_str).collect::<Vec<_>>(), expected);
    }

    /// Every sentence the announcer can say, for every change of state and with the names
    /// the navigator really gives its routes (a stored one, one in another script, one
    /// driven back to its start, "goto" for "Drive straight there", none): no placeholder
    /// left, no doubled spaces or punctuation, no name the navigator uses for itself, and
    /// sentence case. "Starting the route to goto." is what it said for "Drive straight
    /// there".
    #[test]
    fn every_announcement_reads_as_a_sentence() {
        let routes = ["", GOTO_ROUTE, "loop", "loop (reversed)", "geisel_library", "Campus-Run (reversed)", "校园环线", "Ünï_côdé", "lap.2", "x_-_y"];
        let navs = [nav::IDLE, nav::FOLLOWING, nav::WAITING, nav::AVOIDING, nav::ARRIVED, nav::NO_FIX, nav::PAUSED];
        let safeties = [safety::IDLE, safety::CLEAR, safety::SLOW, safety::STOP_OBSTACLE, safety::STOP_PERSON, safety::ESTOP, safety::NO_SCAN];
        let states: Vec<(u8, u8, bool)> = navs.iter().flat_map(|n| safeties.iter().flat_map(move |s| [false, true].map(|c| (*n, *s, c)))).collect();
        let t0 = Instant::now();
        let mut said = std::collections::BTreeSet::new();
        for route in routes {
            for &(n1, s1, c1) in &states {
                for &(n2, s2, c2) in &states {
                    for (unwatched, fix) in [(false, false), (true, true)] {
                        let mut a = Announcer::default();
                        a.on_status(t0, Some(n1), Some(s1), c1, route);
                        (a.unwatched, a.fix) = (unwatched, fix);
                        said.extend(a.on_status(t0 + Duration::from_secs(60), Some(n2), Some(s2), c2, route));
                    }
                }
            }
        }
        let seen = ["stop sign", "traffic light", "traffic cone", "cone", "car", "truck", "bus", "motorcycle", "person", "dog", "cat", "bicycle"];
        for class in seen {
            for in_path in [false, true] {
                said.extend(Announcer::default().on_seen(t0, &[Seen { class: class.into(), distance: Some(1.0), in_path }]));
            }
        }
        for s in &said {
            assert_eq!(sentence_problem(s), None);
        }
        let starts: Vec<&str> = said.iter().map(String::as_str).filter(|s| s.starts_with("Starting") || s.starts_with("Driving")).collect();
        assert_eq!(
            starts,
            [
                "Driving straight to the destination.",
                "Driving the route Campus Run back to its start.",
                "Driving the route loop back to its start.",
                "Starting the route geisel library.",
                "Starting the route lap.2.",
                "Starting the route loop.",
                "Starting the route x y.",
                "Starting the route Ünï côdé.",
                "Starting the route 校园环线.",
                "Starting the route.",
            ]
        );
        assert_eq!(said.len(), 12 + starts.len() + 7, "{said:#?}");
        // The checker finds what it is for.
        for bad in ["Starting the route to goto.", "Starting the route {route}.", "Route  stopped.", "Route stopped..", "route stopped.", "Starting loop (reversed).", "Starting geisel_library.", "Route stopped", "Done. next.", "Wait , now."] {
            assert!(sentence_problem(bad).is_some(), "{bad}");
        }
    }

    /// "Waiting for a GPS fix." only while a route waits for one it does not have: not at
    /// every start (the GPS settles for a few fixes then, with a fix), not after "Drive
    /// the route back" in the simulator, and not while parked.
    #[test]
    fn waiting_for_a_fix_only_without_one() {
        let t0 = Instant::now();
        let mut a = Announcer::default();
        let mut on = |s: u64, nav_mode: u8, fix: bool| {
            a.fix = fix;
            a.on_status(t0 + Duration::from_secs(s), Some(nav_mode), Some(safety::CLEAR), false, "loop")
        };
        // Parked with or without a fix: nothing.
        assert!(on(0, nav::IDLE, false).is_empty());
        assert!(on(1, nav::IDLE, true).is_empty());
        // Started with a fix: the route waits for 3 good fixes, then goes.
        assert!(on(2, nav::NO_FIX, true).is_empty());
        assert_eq!(on(5, nav::FOLLOWING, true), vec!["Starting the route loop."]);
        // Arrived, and driven back: the same.
        assert_eq!(on(30, nav::ARRIVED, true), vec!["We have arrived at the destination."]);
        assert!(on(31, nav::NO_FIX, true).is_empty());
        assert_eq!(on(34, nav::FOLLOWING, true), vec!["Starting the route loop."]);
        // The fix is lost on the way: now it waits for one.
        assert_eq!(on(40, nav::NO_FIX, false), vec!["Waiting for a GPS fix."]);
        assert!(on(41, nav::NO_FIX, false).is_empty());
        // The fix comes back, but is not good enough yet, then is lost again for long.
        assert!(on(70, nav::NO_FIX, true).is_empty());
        assert_eq!(on(75, nav::NO_FIX, false), vec!["Waiting for a GPS fix."]);
        assert_eq!(on(80, nav::FOLLOWING, true), vec!["Starting the route loop."]);
        // Started without any fix: that is a route waiting for one.
        assert_eq!(on(90, nav::IDLE, true), vec!["Route stopped."]);
        assert_eq!(on(120, nav::NO_FIX, false), vec!["Waiting for a GPS fix."]);
    }

    /// The car said "Simulation on. Emergency stop engaged; ..." itself: the announcer's
    /// "Emergency stop." for the same stop is left out. A stop the car did not tell of
    /// (the website's button), or one that comes later, is still said.
    #[test]
    fn an_emergency_stop_the_car_told_of_is_not_said_twice() {
        let t0 = Instant::now();
        let at = |ms: u64| t0 + Duration::from_millis(ms);
        let mut a = Announcer::default();
        assert!(a.on_status(at(0), Some(nav::IDLE), Some(safety::IDLE), false, "").is_empty());
        a.estop_told(at(100));
        assert!(a.on_status(at(300), Some(nav::IDLE), Some(safety::ESTOP), false, "").is_empty());
        assert_eq!(a.on_status(at(5_000), Some(nav::IDLE), Some(safety::IDLE), false, ""), vec!["Emergency stop released."]);
        // The website's button: said.
        assert_eq!(a.on_status(at(6_000), Some(nav::IDLE), Some(safety::ESTOP), false, ""), vec!["Emergency stop."]);
        assert_eq!(a.on_status(at(7_000), Some(nav::IDLE), Some(safety::IDLE), false, ""), vec!["Emergency stop released."]);
        // Told of while the stop was already engaged (no change to announce), then
        // released and engaged again: that one is said.
        assert_eq!(a.on_status(at(8_000), Some(nav::IDLE), Some(safety::ESTOP), false, ""), vec!["Emergency stop."]);
        a.estop_told(at(8_100));
        assert_eq!(a.on_status(at(8_500), Some(nav::IDLE), Some(safety::IDLE), false, ""), vec!["Emergency stop released."]);
        assert_eq!(a.on_status(at(9_000), Some(nav::IDLE), Some(safety::ESTOP), false, ""), vec!["Emergency stop."]);
        // Told of, but the stop comes only much later: that is another one.
        assert_eq!(a.on_status(at(10_000), Some(nav::IDLE), Some(safety::IDLE), false, ""), vec!["Emergency stop released."]);
        a.estop_told(at(10_100));
        assert_eq!(a.on_status(at(20_000), Some(nav::IDLE), Some(safety::ESTOP), false, ""), vec!["Emergency stop."]);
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
