//! `robocar-audio`: the car's voice and music, and the phone website.
//!
//! Subscribes:
//! - `nav/status`, `safety/status`: the driving situation, which picks the music
//!   (`music_dir/<mood>/`) and triggers announcements ("Person ahead. Stopping.")
//! - `detections`: announcements for what the camera sees (stop signs, cones, people)
//! - `announce`, `tts_request` (std_msgs/String): text to speak (`tts_request` as in
//!   Autonomous-Robocar-Sound)
//! - `camera/calibration` (std_msgs/String): the camera's self-calibration, for the website
//!
//! Publishes:
//! - `nav/command` (std_msgs/String), `safety/estop` (std_msgs/Bool) and
//!   `camera/calibration/reset` (std_msgs/String) from the website
//!
//! Website: http://<car>:8000, without a password. Keep it on a trusted network: anyone
//! who can reach it can drive the car.

use anyhow::Result;
use rclrs::*;
use robocar_audio::audio::{Audio, Speaker, SpeakerKind, Voice};
use robocar_audio::drive::{Drive, DriveSnapshot, SeenObject};
use robocar_audio::speaker;
use robocar_audio::web;
use robocar_autonomy::audio_policy::{self, Announcer, DriveState, MoodTracker, Seen};
use robocar_autonomy::codes::safety as safety_code;
use robocar_nodes::{init_logging, params};
use ros_env::robocar_interfaces::msg::{Detections, NavStatus, SafetyStatus};
use ros_env::std_msgs::msg::{Bool, String as StringMsg};
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

#[derive(Default)]
struct Latest {
    nav: Option<(NavStatus, Instant)>,
    safety: Option<(SafetyStatus, Instant)>,
    seen: Option<(Vec<SeenObject>, Instant)>,
    camera_cal: Option<(String, Instant)>,
    /// The website engaged the emergency stop: repeat it until released, so a
    /// restarted safety node gets it too.
    estop_held: bool,
}

struct RosDrive {
    latest: Mutex<Latest>,
    nav_cmd: Publisher<StringMsg>,
    estop: Publisher<Bool>,
    cal_reset: Publisher<StringMsg>,
}

fn fresh(t: Instant, secs: f64) -> bool {
    t.elapsed().as_secs_f64() <= secs
}

impl Drive for RosDrive {
    fn snapshot(&self) -> DriveSnapshot {
        let l = self.latest.lock().unwrap();
        let mut d = DriveSnapshot::default();
        if let Some((n, t)) = &l.nav {
            d.nav_online = fresh(*t, 2.0);
            d.mode = n.mode;
            d.route = n.route.clone();
            d.recording = n.recording;
            d.recorded_points = n.recorded_points;
            d.waypoint_index = n.waypoint_index;
            d.waypoint_count = n.waypoint_count;
            d.route_length = n.route_length;
            d.distance_remaining = n.distance_remaining;
            d.cross_track = n.cross_track;
            d.latitude = n.latitude;
            d.longitude = n.longitude;
            d.heading = n.heading;
            d.speed = n.speed;
            d.fix = n.fix && d.nav_online;
            d.message = n.message.clone();
        }
        if let Some((s, t)) = &l.safety {
            d.safety_online = fresh(*t, 2.0);
            d.safety_state = s.state;
            d.safety_reason = s.reason.clone();
            d.estop = s.estop;
            if d.safety_online {
                d.source = s.source.clone();
                d.speed = s.speed as f64;
            }
        }
        if !d.nav_online && !d.safety_online {
            // Nobody reports a speed: do not show the last one heard as the current one.
            d.speed = 0.0;
        }
        // Independent of the safety status: the detector reports its calibration also
        // while robocar-safety is not running.
        if let Some((c, t)) = &l.camera_cal {
            if fresh(*t, 5.0) {
                d.camera_calibration = c.clone();
            }
        }
        d.estop |= l.estop_held;
        if let Some((seen, t)) = &l.seen {
            d.camera_online = fresh(*t, 2.0);
            if d.camera_online {
                d.seen = seen.clone();
            }
        }
        d
    }

    fn command(&self, cmd: &str) -> Result<(), String> {
        self.nav_cmd.publish(StringMsg { data: cmd.to_string() }).map_err(|e| format!("{e:?}"))
    }

    fn recalibrate_camera(&self) -> Result<(), String> {
        self.cal_reset.publish(StringMsg { data: "reset".into() }).map_err(|e| format!("{e:?}"))
    }

    fn set_estop(&self, on: bool) -> Result<(), String> {
        self.latest.lock().unwrap().estop_held = on;
        // Released: say so a few times, as DDS discovery may still be settling.
        for _ in 0..if on { 1 } else { 3 } {
            self.estop.publish(Bool { data: on }).map_err(|e| format!("{e:?}"))?;
        }
        Ok(())
    }
}

fn main() -> Result<()> {
    init_logging();
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("audio")?;

    let music_dir = params::string(&node, "music_dir", "/var/lib/robocar/music", "music folder, with one subfolder per driving situation")?;
    let routes_dir = params::string(&node, "routes_dir", "/var/lib/robocar/routes", "route files (shared with robocar-navigator)")?;
    let listen = params::string(&node, "listen", "[::]:8000", "website address ([::]: IPv6 and IPv4, or IPv4 alone where the machine has no IPv6)")?;
    let volume = params::declare(&node, "volume", 0.6, "start volume (0..1)")?;
    let auto_music = params::declare(&node, "auto_music", true, "play music by driving situation at start")?;
    let announcements = params::declare(&node, "announcements", true, "voice announcements at start")?;
    let announce_seen = params::declare(&node, "announce_detections", true, "announce what the camera sees (stop signs, cones, people)")?;
    let voice = params::string(&node, "voice", "en-us", "espeak-ng voice")?;
    let rate = params::declare(&node, "speech_rate", 165i64, "speech speed, words per minute")?;
    let alsa_card = params::string(&node, "alsa_card", "", "wired speaker: ALSA card name or number (see `aplay -l`); empty = PipeWire's (or ALSA's) choice")?;
    let bluetooth_speaker = params::string(&node, "bluetooth_speaker", "", "Bluetooth speaker address (AA:BB:CC:DD:EE:FF), paired on the Pi; empty = none")?;
    let use_pipewire = params::declare(&node, "pipewire", true, "play through PipeWire (Bluetooth speaker, wired fallback); false = straight to the ALSA card")?;

    let card = alsa_card.get().to_string();
    if !card.is_empty() {
        // alsa-lib's default device reads ALSA_CARD. Set before any audio thread starts.
        std::env::set_var("ALSA_CARD", &card);
    }
    let bluetooth = {
        let text = bluetooth_speaker.get().to_string();
        let address = speaker::bluetooth_address(&text);
        if address.is_none() && !text.trim().is_empty() {
            log::error!("bluetooth_speaker = '{text}' is not a Bluetooth address (AA:BB:CC:DD:EE:FF): no Bluetooth speaker");
        }
        address
    };
    let music_dir = PathBuf::from(music_dir.get().to_string());
    for m in audio_policy::Mood::ALL {
        let _ = std::fs::create_dir_all(music_dir.join(m.folder()));
    }
    let routes_dir = PathBuf::from(routes_dir.get().to_string());
    let _ = std::fs::create_dir_all(&routes_dir);

    // Through PipeWire the output is opened (and opened again) by the speaker thread. Straight
    // to ALSA it is opened once here, and must stay alive for as long as audio should play.
    let mode = speaker::Mode::choose(use_pipewire.get());
    let (_output, mixer, direct_speaker) = match mode {
        speaker::Mode::PipeWire => (None, None, None),
        speaker::Mode::Direct => {
            if bluetooth.is_some() {
                log::warn!("bluetooth_speaker needs PipeWire (pipewire = true, in the runtime image): playing to the ALSA card only");
            }
            match speaker::open_direct(&card) {
                Ok(o) => {
                    let mixer = o.mixer().clone();
                    let name = if card.is_empty() { "ALSA default".to_string() } else { format!("ALSA card {card}") };
                    (Some(o), Some(mixer), Some(Speaker { kind: SpeakerKind::Wired, name, note: String::new() }))
                }
                Err(e) => {
                    log::error!("no sound device ({e}): the website and driving controls work, sound does not. Set `alsa_card` (see `aplay -l`)");
                    (None, None, Some(Speaker { note: "no sound device: set alsa_card and restart robocar-audio".into(), ..Speaker::default() }))
                }
            }
        }
    };
    let audio = Arc::new(Audio::new(
        mixer,
        music_dir,
        Voice { voice: voice.get().to_string(), rate: rate.get().clamp(80, 400) as u32 },
        volume.get(),
        auto_music.get(),
        announcements.get(),
    ));
    match direct_speaker {
        Some(s) => audio.set_speaker(s),
        None => speaker::start(audio.clone(), speaker::Config { bluetooth, alsa_card: card })?,
    }

    let drive = Arc::new(RosDrive {
        latest: Mutex::new(Latest::default()),
        nav_cmd: node.create_publisher::<StringMsg>("nav/command")?,
        estop: node.create_publisher::<Bool>("safety/estop")?,
        cal_reset: node.create_publisher::<StringMsg>("camera/calibration/reset")?,
    });
    let announcer = Arc::new(Mutex::new(Announcer::default()));

    let _nav = {
        let d = drive.clone();
        node.create_subscription("nav/status", move |s: NavStatus| d.latest.lock().unwrap().nav = Some((s, Instant::now())))?
    };
    let _safety = {
        let d = drive.clone();
        node.create_subscription("safety/status", move |s: SafetyStatus| d.latest.lock().unwrap().safety = Some((s, Instant::now())))?
    };
    let _det = {
        let (d, audio, announcer) = (drive.clone(), audio.clone(), announcer.clone());
        node.create_subscription("detections", move |m: Detections| {
            let seen: Vec<SeenObject> =
                m.detections.iter().map(|o| SeenObject { class: o.class_name.clone(), distance: o.distance, in_path: o.in_path }).collect();
            if announce_seen.get() {
                let objs: Vec<Seen> = m
                    .detections
                    .iter()
                    .filter(|o| o.score >= 0.5)
                    .map(|o| Seen { class: o.class_name.clone(), distance: o.distance.is_finite().then_some(o.distance as f64), in_path: o.in_path })
                    .collect();
                for line in announcer.lock().unwrap().on_seen(Instant::now(), &objs) {
                    audio.announce(&line);
                }
            }
            d.latest.lock().unwrap().seen = Some((seen, Instant::now()));
        })?
    };
    let _cal = {
        let d = drive.clone();
        node.create_subscription("camera/calibration", move |m: StringMsg| d.latest.lock().unwrap().camera_cal = Some((m.data, Instant::now())))?
    };
    let _announce = {
        let audio = audio.clone();
        node.create_subscription("announce", move |m: StringMsg| {
            audio.announce(&m.data);
        })?
    };
    let _tts = {
        let audio = audio.clone();
        node.create_subscription("tts_request", move |m: StringMsg| {
            let outcome = audio.speak(&m.data);
            if outcome != robocar_audio::audio::Outcome::Accepted {
                log::warn!("ignored tts_request: {}", outcome.message());
            }
        })?
    };

    let mut moods = MoodTracker::default();
    let mut last_estop_repeat = Instant::now();
    let _timer = {
        let (d, audio) = (drive.clone(), audio.clone());
        node.create_timer_repeating(Duration::from_millis(200), move || {
            let now = Instant::now();
            let (state, heard, route, estop_held, unwatched) = {
                let l = d.latest.lock().unwrap();
                let nav = l.nav.as_ref().filter(|(_, t)| fresh(*t, 2.0)).map(|(n, _)| n);
                let safety = l.safety.as_ref().filter(|(_, t)| fresh(*t, 2.0)).map(|(s, _)| s);
                // For the announcements a node that went quiet is unknown, not idle: a
                // restarting robocar-safety has not released the emergency stop. Nor has
                // one that does not report the stop while the website holds it: it has
                // restarted and gets the stop again within half a second (below).
                let safety_heard = safety.filter(|s| !(l.estop_held && s.state != safety_code::ESTOP)).map(|s| s.state);
                (
                    DriveState {
                        nav_mode: nav.map(|n| n.mode).unwrap_or(0),
                        safety_state: safety.map(|s| s.state).unwrap_or(0),
                        manual: safety.is_some_and(|s| s.source == "teleop"),
                    },
                    (nav.map(|n| n.mode), safety_heard, safety.is_some_and(|s| s.requested_speed != 0.0)),
                    nav.map(|n| n.route.clone()).unwrap_or_default(),
                    l.estop_held,
                    nav.is_some_and(|n| robocar_autonomy::watch::nobody_looking(&n.message)),
                )
            };
            let lines = {
                let mut a = announcer.lock().unwrap();
                a.unwatched = unwatched;
                a.on_status(now, heard.0, heard.1, heard.2, &route)
            };
            for line in lines {
                audio.announce(&line);
            }
            if let Some(m) = moods.update(now, audio_policy::mood(&state)) {
                audio.set_mood(m);
            }
            audio.tick();
            if estop_held && now.duration_since(last_estop_repeat) >= Duration::from_millis(500) {
                last_estop_repeat = now;
                let _ = d.estop.publish(Bool { data: true });
            }
        })?
    };

    let app = web::App { audio, drive, routes_dir, estop_taps: Default::default() };
    let addr = listen.get().to_string();
    std::thread::Builder::new().name("web".into()).spawn(move || {
        if let Err(e) = web::serve(app, &addr, 4) {
            log::error!("website: {e}");
            robocar_nodes::exit_now(1);
        }
    })?;

    robocar_nodes::exit_on_signal(|| {});
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}
