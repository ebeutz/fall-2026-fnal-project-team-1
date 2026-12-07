//! Who drives the car, under any sequence of what people and devices do (TEST-NAV): the
//! website's commands (start, stop, pause, resume, load, reverse, goto, speed, record,
//! mark), the emergency stop from the website and from the controller's B, the controller
//! connected, disconnected, silent, its dead-man button held or not, the camera stopping,
//! fixes coming and going, readings that are not numbers. A small world moves the car by
//! the commands it gets, and every control cycle is checked against what must always hold:
//!
//! * while the emergency stop is engaged nothing moves the car;
//! * once released, a route does not set off by itself: only a person's start, resume,
//!   load, reverse or goto lets the navigator drive again;
//! * the controller drives only while connected, heard from, and its dead-man button held;
//! * the speed is within the governor's limits, the steering within the servo's, and
//!   every number and every line for the screen is a number.
//!
//! ```text
//! cargo test -p robocar_core --test arbitration -- --nocapture
//! ```

use robocar_autonomy::codes::{nav, safety as sst};
use robocar_autonomy::geo::{LatLon, LocalFrame};
use robocar_autonomy::route::Route;
use robocar_core::config::Config;
use robocar_core::control::Control;
use robocar_core::msgs::{Detections, Fix, Gamepad};
use robocar_core::remote::RemoteInput;
use std::time::{Duration, Instant};

struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Rng {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    fn next(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    fn uniform(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
    fn chance(&mut self, p: f64) -> bool {
        self.uniform() < p
    }
    fn pick<'a, T>(&mut self, xs: &'a [T]) -> &'a T {
        &xs[(self.next() % xs.len() as u64) as usize]
    }
}

const ORIGIN: LatLon = LatLon { lat: 32.8801, lon: -117.2340 };

/// Commands as typed on the website (some of them wrong).
const COMMANDS: [&str; 18] = [
    "start r",
    "start r",
    "start",
    "stop",
    "pause",
    "pause",
    "resume",
    "resume",
    "load r",
    "reverse",
    "goto 32.88015, -117.23380",
    "speed 9",
    "speed 0.5",
    "record lap",
    "record mark",
    "record stop",
    "start nowhere",
    "jump",
];

/// Whether an accepted command is a person telling the route to drive.
fn sets_off(c: &str) -> bool {
    ["start", "resume", "load", "reverse", "goto"].iter().any(|w| c.starts_with(w))
}

#[test]
fn nothing_drives_the_car_that_should_not() {
    let mut cycles = 0;
    let mut moving = [0u32; 3];
    let mut stops = 0;
    for seed in 1..=24u64 {
        let mut rng = Rng::new(seed);
        let dir = tempfile::tempdir().unwrap();
        let frame = LocalFrame::new(ORIGIN);
        let wps: Vec<LatLon> = [(0.0, 0.0), (30.0, 0.0), (30.0, 20.0)].iter().map(|&(x, y)| frame.to_global(x, y)).collect();
        std::fs::write(dir.path().join("r.gpx"), Route::new("r", wps).cleaned(0.05).to_gpx()).unwrap();
        let cfg = Config::default();
        let (max_speed, max_reverse) = (cfg.safety.max_speed, cfg.safety.max_reverse);
        let joy_timeout = cfg.teleop.joy_timeout;
        let (web_timeout, web_max) = (cfg.teleop.web_timeout, cfg.teleop.max_speed);
        let t0 = Instant::now();
        let at = |s: f64| t0 + Duration::from_secs_f64(s);
        let mut c = Control::new(cfg, dir.path().to_path_buf(), t0);

        // The world: the car's pose and speed.
        let (mut x, mut y, mut yaw, mut v) = (0.0f64, -1.0f64, 0.0f64, 0.0f64);
        // What the people do.
        let mut pad = Gamepad { connected: false, ..Default::default() };
        let mut pad_silent = false;
        let mut last_pad_sent: Option<(Gamepad, f64)> = None;
        let mut estop = false;
        let mut nav_allowed = false;
        let mut camera = true;
        let mut gps = true;
        let mut last_steer = 0.0f64;
        // The website's drive page: what it holds, whether it has gone quiet.
        let mut web: Option<RemoteInput> = None;
        let mut web_silent = false;
        let mut last_web_sent: Option<(Option<RemoteInput>, f64)> = None;
        for k in 0..6000u64 {
            let t = k as f64 * 0.05;
            // People.
            if rng.chance(0.01) {
                let cmd = *rng.pick(&COMMANDS);
                let r = c.command(cmd);
                if r.is_ok() {
                    if sets_off(cmd) {
                        nav_allowed = true;
                    } else if cmd == "stop" || cmd == "pause" {
                        nav_allowed = false;
                    }
                }
            }
            if rng.chance(0.004) {
                estop = !estop;
                c.set_estop(estop, at(t));
                stops += estop as u32;
                if estop {
                    nav_allowed = false;
                }
            }
            if rng.chance(0.02) {
                match rng.next() % 8 {
                    0 => pad.connected = !pad.connected,
                    1 | 2 => pad.lb = !pad.lb,
                    3 => pad.left_y = *rng.pick(&[0.0, 1.0, -1.0, 0.4, 1.3, f32::NAN]),
                    4 => pad.right_x = *rng.pick(&[0.0, 1.0, -1.0, 0.03, f32::INFINITY]),
                    5 => pad.rb = !pad.rb,
                    6 => pad_silent = !pad_silent,
                    _ => {
                        // B tapped.
                        pad.b = true;
                    }
                }
            }
            if !pad_silent {
                c.on_gamepad(pad, at(t));
                last_pad_sent = Some((pad, t));
                if pad.b && pad.connected {
                    estop = true;
                    stops += 1;
                    nav_allowed = false;
                }
                pad.b = false;
            }
            if rng.chance(0.01) {
                match rng.next() % 3 {
                    0 => web = None,
                    1 => {
                        let throttle = *rng.pick(&[0.5, 1.0, -1.0, 0.0, f64::NAN, 3.0]);
                        let steer = *rng.pick(&[0.0, 1.0, -1.0, 0.05, f64::INFINITY]);
                        web = Some(RemoteInput { throttle, steer, turbo: rng.chance(0.5) });
                    }
                    _ => web_silent = !web_silent,
                }
            }
            if !web_silent && (web.is_some() || rng.chance(0.1)) {
                // Two browsers: one is refused while the other holds the slot.
                let id = if rng.chance(0.05) { "other" } else { "browser" };
                if c.on_remote(id, id, web, at(t)).is_ok() {
                    last_web_sent = Some((web, t));
                }
            }
            if rng.chance(0.005) {
                camera = !camera;
            }
            if rng.chance(0.003) {
                gps = !gps;
            }
            // Devices.
            if camera {
                c.on_detections(&Detections { stamp: at(t), width: 640, height: 480, inference_ms: 80.0, objects: Vec::new() }, at(t));
            }
            if gps && k % 4 == 0 {
                let p = frame.to_global(x, y);
                let bad = rng.chance(0.01);
                let mut f = Fix::new(at(t), if bad { f64::NAN } else { p.lat }, p.lon);
                f.accuracy = 1.0;
                f.velocity = Some((v * yaw.cos(), v * yaw.sin()));
                f.speed_accuracy = 0.2;
                c.on_fix(&f, at(t));
            }
            let w = v * last_steer.tan() / 0.33;
            c.on_yaw_rate(if rng.chance(0.01) { f64::NAN } else { w }, at(t));
            c.on_odometry(if rng.chance(0.01) { f64::NAN } else { v }, last_steer, at(t));

            let out = c.tick(at(t));
            cycles += 1;
            let st = c.safety_status().clone();
            let (speed, steer) = out.map_or((0.0, 0.0), |o| (o.speed, o.steer));
            assert!(speed.is_finite() && steer.is_finite(), "seed {seed} at {t:.2}: {out:?}");
            assert!(speed <= max_speed + 1e-9 && speed >= -max_reverse - 1e-9, "seed {seed} at {t:.2}: {speed} m/s");
            assert!(steer.abs() <= 0.6, "seed {seed} at {t:.2}: steering {steer}");
            if estop {
                assert_eq!(speed, 0.0, "seed {seed} at {t:.2}: moving under the emergency stop ({st:?})");
                assert_eq!(st.state, sst::ESTOP, "seed {seed} at {t:.2}");
            }
            if speed != 0.0 {
                match st.source {
                    "nav" => assert!(nav_allowed, "seed {seed} at {t:.2}: the route set off by itself ({})", c.nav_status(at(t)).message),
                    "web" => {
                        let (w, sent) = last_web_sent.expect("a website driver");
                        assert!(w.is_some() && t - sent <= web_timeout + 1e-9, "seed {seed} at {t:.2}: the website drives without holding ({w:?}, {:.2} s old)", t - sent);
                        assert!(speed.abs() <= web_max + 1e-9, "seed {seed} at {t:.2}: {speed} m/s from the website");
                    }
                    "teleop" => {
                        let (p, sent) = last_pad_sent.expect("a controller");
                        assert!(p.connected && p.lb && t - sent <= joy_timeout + 1e-9, "seed {seed} at {t:.2}: the controller drives without its dead-man button ({p:?}, {:.2} s old)", t - sent);
                        assert!(p.left_y != 0.0, "seed {seed} at {t:.2}: a centred stick drives");
                    }
                    s => panic!("seed {seed} at {t:.2}: driven by '{s}'"),
                }
                moving[match st.source { "teleop" => 0, "nav" => 1, _ => 2 }] += 1;
            }
            let ns = c.nav_status(at(t));
            if ns.mode == nav::FOLLOWING || ns.mode == nav::AVOIDING {
                assert!(!estop || c.safety_status().state == sst::ESTOP);
            }
            for line in c.sensor_lines(at(t)).iter().chain([&ns.message, &st.reason, &c.light_line(at(t))]) {
                assert!(!line.contains("NaN") && !line.contains("inf"), "seed {seed} at {t:.2}: {line:?}");
            }
            assert!(st.speed.is_finite() && st.requested_speed.is_finite() && st.speed_limit.is_finite() || st.speed_limit == f64::INFINITY, "{st:?}");
            // The world follows the command.
            v += (speed - v) * 0.3;
            yaw += v * steer.tan() / 0.33 * 0.05;
            x += v * yaw.cos() * 0.05;
            y += v * yaw.sin() * 0.05;
            last_steer = steer;
        }
    }
    eprintln!("{cycles} cycles, {stops} emergency stops, moving by controller {} cycles, by route {}, from the website {}", moving[0], moving[1], moving[2]);
    assert!(moving.iter().all(|&m| m > 1000), "both drivers were exercised: {moving:?}");
}

/// The website's drive page between the controller and the route: it pauses a route by
/// driving, hands back when it lets go or goes quiet (one zero after `web_timeout`, then
/// the route goes on), loses to the controller with LB held (and waits for its stick to be
/// let go after), and holds against nothing under the emergency stop.
#[test]
fn the_website_drives_between_the_controller_and_the_route() {
    let dir = tempfile::tempdir().unwrap();
    let frame = LocalFrame::new(ORIGIN);
    let wps: Vec<LatLon> = [(0.0, 0.0), (60.0, 0.0), (60.0, 40.0)].iter().map(|&(x, y)| frame.to_global(x, y)).collect();
    std::fs::write(dir.path().join("r.gpx"), Route::new("r", wps).cleaned(0.05).to_gpx()).unwrap();
    let cfg = Config::default();
    let timeout = cfg.teleop.web_timeout;
    let t0 = Instant::now();
    let at = |s: f64| t0 + Duration::from_secs_f64(s);
    let mut c = Control::new(cfg, dir.path().to_path_buf(), t0);
    let (mut x, mut y, mut yaw, mut v) = (0.0f64, -0.5f64, 0.0f64, 0.0f64);
    let k = std::cell::Cell::new(0u64);
    // One control cycle of the world, with `people` acting first: (who drove, speed).
    let mut step = |c: &mut Control, people: &mut dyn FnMut(&mut Control, f64)| -> (&'static str, f64) {
        let t = k.get() as f64 * 0.05;
        k.set(k.get() + 1);
        people(c, t);
        c.on_detections(&Detections { stamp: at(t), width: 640, height: 480, inference_ms: 80.0, objects: Vec::new() }, at(t));
        if k.get() % 4 == 0 {
            let p = frame.to_global(x, y);
            let mut f = Fix::new(at(t), p.lat, p.lon);
            f.accuracy = 1.0;
            f.velocity = Some((v * yaw.cos(), v * yaw.sin()));
            f.speed_accuracy = 0.2;
            c.on_fix(&f, at(t));
        }
        let out = c.tick(at(t));
        let (speed, steer) = out.map_or((0.0, 0.0), |o| (o.speed, o.steer));
        c.on_yaw_rate(v * steer.tan() / 0.33, at(t));
        c.on_odometry(v, steer, at(t));
        v += (speed - v) * 0.3;
        yaw += v * steer.tan() / 0.33 * 0.05;
        x += v * yaw.cos() * 0.05;
        y += v * yaw.sin() * 0.05;
        (c.safety_status().source, speed)
    };
    let held = Some(RemoteInput { throttle: 0.6, steer: 0.0, turbo: false });
    let web = |input: Option<RemoteInput>| move |c: &mut Control, t: f64| {
        c.on_remote("browser", "10.0.0.2", input, at(t)).unwrap();
    };
    let nothing = |_: &mut Control, _: f64| {};

    c.command("start r").unwrap();
    let mut route_drove = false;
    for _ in 0..300 {
        let (who, speed) = step(&mut c, &mut { nothing });
        if who == "nav" && speed > 0.0 {
            route_drove = true;
            break;
        }
    }
    assert!(route_drove, "the route drives ({})", c.nav_status(at(k.get() as f64 * 0.05)).message);

    // The website drives: it wins over the route at once.
    let mut fastest = 0.0f64;
    for _ in 0..20 {
        let (who, speed) = step(&mut c, &mut web(held));
        assert_eq!(who, "web");
        assert!((0.0..=0.6 + 1e-9).contains(&speed), "{speed}");
        fastest = fastest.max(speed);
    }
    assert!(fastest > 0.5, "{fastest}");
    assert_eq!(c.remote.driver(), Some("10.0.0.2"));
    // Let go: one zero, then the route again.
    let (who, speed) = step(&mut c, &mut web(None));
    assert_eq!((who, speed), ("web", 0.0));
    let mut back = false;
    for _ in 0..40 {
        let (who, speed) = step(&mut c, &mut { nothing });
        if who == "nav" && speed > 0.0 {
            back = true;
            break;
        }
        assert!(who == "web" && speed == 0.0 || who == "nav", "{who} {speed}");
    }
    assert!(back, "the route goes on after the website lets go");

    // Driving, then the page goes quiet: stopped within the timeout and a cycle, the car
    // says so, and the route goes on.
    for _ in 0..10 {
        let (who, speed) = step(&mut c, &mut web(held));
        assert!(who == "web" && speed > 0.0, "{who} {speed}");
    }
    let _ = c.take_alerts();
    let quiet_from = (k.get() - 1) as f64 * 0.05;
    let mut stopped_at = None;
    for _ in 0..40 {
        let t = k.get() as f64 * 0.05;
        let (who, speed) = step(&mut c, &mut { nothing });
        if who == "web" && speed > 0.0 {
            assert!(t - quiet_from <= timeout + 1e-9, "still driving {:.2} s after the last command", t - quiet_from);
        } else if stopped_at.is_none() {
            stopped_at = Some(t);
        }
    }
    let stopped_at = stopped_at.expect("stopped");
    assert!(stopped_at - quiet_from <= timeout + 0.05 + 1e-9, "stopped {:.2} s after the last command", stopped_at - quiet_from);
    assert!(c.take_alerts().iter().any(|a| a == robocar_core::remote::WEB_GONE_ALERT));
    assert_eq!(c.remote.driver(), None);

    // The controller wins; released, the website must let go before it drives again.
    let pad = Gamepad { connected: true, lb: true, left_y: 0.3, ..Default::default() };
    for _ in 0..10 {
        let (who, _) = step(&mut c, &mut |c: &mut Control, t: f64| {
            c.on_remote("browser", "10.0.0.2", held, at(t)).unwrap();
            c.on_gamepad(pad, at(t));
        });
        assert_eq!(who, "teleop");
    }
    for _ in 0..10 {
        let (who, speed) = step(&mut c, &mut |c: &mut Control, t: f64| {
            c.on_remote("browser", "10.0.0.2", held, at(t)).unwrap();
            c.on_gamepad(Gamepad { lb: false, ..pad }, at(t));
        });
        assert!(!(who == "web" && speed > 0.0), "the website drove on as the controller let go");
    }
    step(&mut c, &mut web(None));
    let (who, speed) = step(&mut c, &mut web(held));
    assert!(who == "web" && speed > 0.0, "{who} {speed}");

    // The emergency stop holds against the website.
    c.set_estop(true, at(k.get() as f64 * 0.05));
    for _ in 0..20 {
        let (_, speed) = step(&mut c, &mut web(held));
        assert_eq!(speed, 0.0);
    }
    assert_eq!(c.safety_status().state, sst::ESTOP);
}
