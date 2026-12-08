//! The app's simulator with the real car (`robocar_core::car::Car`), in real time: the
//! simulated VESC driven through `Car::run_vesc`, the simulated sensors into the car, the
//! camera's frames through `Simulator::for_car`, and the rules for switching between the
//! simulated and a real VESC. Plus a route on the engine's own clock (fast), with the car's
//! control code as `Car` runs it.

use robocar_autonomy::codes::{nav as nav_mode, safety as safety_state};
use robocar_autonomy::geo::{LatLon, LocalFrame};
use robocar_autonomy::route::Route;
use robocar_core::car::{Car, Dirs};
use robocar_core::config::Config;
use robocar_core::control::Control;
use robocar_core::drive::Drive;
use robocar_core::msgs::{Detection, Detections, Fix, Gamepad};
use robocar_core::platform::{AudioSink, VescTransport};
use robocar_core::vesc::{Reply, VescDriver};
use robocar_autonomy::audio_policy::Mood;
use robocar_hw::vesc::{self as proto, Command, Decoder, Values};
use robocar_sim::engine::{Engine, Out, Start};
use robocar_sim::{Hooks, SimConfig, Simulator, WithSimulator};
use std::io;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

const START: (f64, f64) = (32.8801, -117.2340);

/// What the car says.
#[derive(Default)]
struct Voice(Mutex<Vec<String>>);

impl AudioSink for Voice {
    fn announce(&self, text: &str) {
        self.0.lock().unwrap().push(text.to_string());
    }
    fn set_mood(&self, _: Mood) {}
    fn tick(&self) {}
}

impl Voice {
    fn said(&self, what: &str) -> bool {
        self.0.lock().unwrap().iter().any(|s| s.contains(what))
    }
}

struct Rig {
    car: Arc<Car>,
    sim: Arc<Simulator>,
    voice: Arc<Voice>,
    /// What the real camera sees: a person this far ahead in the path (0: nobody).
    person: Arc<AtomicU32>,
    /// The controller: LB held and the left stick at this (×100), or released.
    stick: Arc<Mutex<Option<f32>>>,
    stop: Arc<AtomicBool>,
    estops: Arc<AtomicU32>,
    dir: tempfile::TempDir,
}

impl Drop for Rig {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        self.sim.turn_off();
        self.car.shutdown();
    }
}

fn local() -> LocalFrame {
    LocalFrame::new(LatLon::new(START.0, START.1))
}

/// A car with the simulator, the real camera's frames (nobody in them unless `person`)
/// and the controller repeated as the app does, every 50 ms.
fn rig(cfg: SimConfig, routes: &[(&str, Vec<(f64, f64)>)], steering_file: Option<&str>) -> Rig {
    let dir = tempfile::tempdir().unwrap();
    let dirs = Dirs { routes: dir.path().join("routes"), data: dir.path().join("data") };
    std::fs::create_dir_all(&dirs.routes).unwrap();
    std::fs::create_dir_all(&dirs.data).unwrap();
    if let Some(text) = steering_file {
        std::fs::write(dirs.data.join("steering.txt"), text).unwrap();
    }
    for (name, pts) in routes {
        let wps = pts.iter().map(|&(x, y)| local().to_global(x, y)).collect();
        std::fs::write(dirs.routes.join(format!("{name}.gpx")), Route::new(name, wps).to_gpx()).unwrap();
    }
    let voice = Arc::new(Voice::default());
    let core = Config::default();
    let car = Car::start(core.clone(), dirs.clone(), voice.clone());
    let estops = Arc::new(AtomicU32::new(0));
    let hooks = {
        let (car, estops) = (car.clone(), estops.clone());
        Hooks {
            engage_estop: Box::new(move || {
                estops.fetch_add(1, Ordering::SeqCst);
                car.set_estop(true);
            }),
            field_at: Box::new(|_, _| None),
        }
    };
    let sim = Simulator::new(car.clone(), cfg, core.vesc.clone(), dirs.routes.clone(), hooks);
    sim.spawn();
    let r = Rig { car, sim, voice, person: Arc::default(), stick: Arc::default(), stop: Arc::default(), estops, dir };
    let (car, sim, person, stick, stop) = (r.car.clone(), r.sim.clone(), r.person.clone(), r.stick.clone(), r.stop.clone());
    thread::spawn(move || {
        while !stop.load(Ordering::SeqCst) {
            let ahead = person.load(Ordering::SeqCst) as f32 / 100.0;
            let objects = if ahead > 0.0 {
                vec![Detection { class_name: "person".into(), score: 0.9, x1: 0.0, y1: 0.0, x2: 10.0, y2: 10.0, distance: ahead, bearing: 0.0, x: ahead + 0.4, y: 0.0, in_path: true, distance_sigma: f32::NAN, range_method: Default::default(), ground_distance: f32::NAN }]
            } else {
                Vec::new()
            };
            let frame = Detections { stamp: Instant::now(), width: 640, height: 480, inference_ms: 50.0, objects };
            if let Some(d) = sim.for_car(&frame) {
                car.on_detections(&d);
            }
            let pad = match *stick.lock().unwrap() {
                Some(y) => Gamepad { connected: true, lb: true, left_y: y, ..Default::default() },
                None => Gamepad { connected: true, ..Default::default() },
            };
            car.on_gamepad(pad);
            thread::sleep(Duration::from_millis(50));
        }
    });
    r
}

fn at_start() -> SimConfig {
    SimConfig { start_lat: Some(START.0), start_lon: Some(START.1), start_heading: Some(90.0), gps_noise: 0.5, ..SimConfig::default() }
}

/// Wait up to `secs` for `f`.
fn wait(secs: f64, mut f: impl FnMut() -> bool) -> bool {
    let until = Instant::now() + Duration::from_secs_f64(secs);
    while Instant::now() < until {
        if f() {
            return true;
        }
        thread::sleep(Duration::from_millis(20));
    }
    f()
}

fn speed(r: &Rig) -> f64 {
    r.sim.snapshot().speed
}

fn position(r: &Rig) -> (f64, f64) {
    let c = r.sim.snapshot().car.expect("simulating");
    (c.0, c.1)
}

/// Turned on (the emergency stop engaged by it), then driven by controller: the simulated
/// car moves east, as configured, its tachometer agrees with how far it went, the
/// emergency stop stops it, and turning the simulation off engages the stop again and
/// closes the link. What the steering learnt while simulating is not kept.
#[test]
fn the_simulated_vesc_drives_stops_and_keeps_the_odometry() {
    let r = rig(at_start(), &[], Some("0.0314 0.9\n"));
    let e = r.sim.turn_on(None).unwrap_err();
    assert!(e.contains("not yet known"), "{e}");
    r.sim.set_real_vesc(false);
    assert!(r.sim.available() && !r.sim.active());
    r.sim.turn_on(None).unwrap();
    assert!(r.sim.active() && r.car.simulating());
    assert!(r.car.snapshot().estop, "turning it on engages the stop");
    assert_eq!(r.estops.load(Ordering::SeqCst), 1);
    assert!(r.voice.said("Simulation on"));
    assert!(wait(2.0, || r.car.vesc_connected()), "the simulated VESC is driven");
    assert!(wait(2.0, || r.car.screen_lines().iter().any(|l| l == "VESC: simulated")), "{:?}", r.car.screen_lines());
    assert!(r.car.screen_lines()[0].starts_with("!SIMULATION"), "{:?}", r.car.screen_lines());

    // Stopped: the controller asks, nothing moves.
    *r.stick.lock().unwrap() = Some(0.5);
    thread::sleep(Duration::from_millis(800));
    assert_eq!(speed(&r), 0.0);
    // Released: 0.5 m/s east.
    Drive::set_estop(&*r.car, false).unwrap();
    assert!(wait(3.0, || (speed(&r) - 0.5).abs() < 0.05), "{}", speed(&r));
    thread::sleep(Duration::from_secs(2));
    let (x, y) = position(&r);
    assert!(x > 0.8 && y.abs() < 0.3, "({x:.2}, {y:.2})");
    let s = r.car.snapshot();
    assert_eq!((s.source.as_str(), s.safety_state), ("teleop", safety_state::CLEAR), "{:?}", s.safety_reason);
    let (true_m, tacho_m) = r.sim.odometer().unwrap();
    assert!(true_m > 0.8 && (true_m - tacho_m).abs() < 0.02, "driven {true_m:.3} m, tachometer {tacho_m:.3} m");
    // The car's own odometry (the VESC's telemetry) is the speed driven.
    assert!((r.car.snapshot().speed - 0.5).abs() < 0.1, "{}", r.car.snapshot().speed);

    // The emergency stop stops the simulated car.
    Drive::set_estop(&*r.car, true).unwrap();
    assert!(wait(1.5, || speed(&r) == 0.0), "{}", speed(&r));
    let (x1, _) = position(&r);
    thread::sleep(Duration::from_millis(500));
    assert_eq!(position(&r).0, x1, "stays stopped");

    // Off: the stop is engaged again, the link closes, the car is the car again.
    Drive::set_estop(&*r.car, false).unwrap();
    let before = r.estops.load(Ordering::SeqCst);
    assert_eq!(r.sim.action("off", None).unwrap(), "Simulation off: emergency stop engaged");
    assert_eq!(r.estops.load(Ordering::SeqCst), before + 1);
    assert!(r.car.snapshot().estop && !r.car.simulating() && !r.sim.active());
    assert!(wait(1.0, || !r.car.vesc_connected()));
    assert!(!r.car.screen_lines().iter().any(|l| l.contains("SIMULATION")));
    assert!(r.voice.said("Simulation off"));
    assert!(r.sim.snapshot().car.is_none() && r.sim.odometer().is_none());
    // The steering's file is as it was, and so is the trim in force.
    thread::sleep(Duration::from_millis(300));
    assert_eq!(std::fs::read_to_string(r.dir.path().join("data/steering.txt")).unwrap(), "0.0314 0.9\n");
    assert!(r.car.snapshot().steering.starts_with("steering trim +1.8°"), "{}", r.car.snapshot().steering);
}

/// A VESC that answers telemetry and records what it is told: the real one, on USB.
struct RealVesc {
    dec: Decoder,
    inbox: Vec<u8>,
    told: Arc<Mutex<Vec<Command>>>,
    unplug: Arc<AtomicBool>,
}

impl VescTransport for RealVesc {
    fn write_all(&mut self, data: &[u8]) -> io::Result<()> {
        for p in self.dec.push(data) {
            if let Some(c) = Command::parse(&p) {
                if c == Command::GetValues {
                    self.inbox.extend(proto::encode(&Values { voltage_input: 12.4, ..Default::default() }.payload()));
                }
                self.told.lock().unwrap().push(c);
            }
        }
        Ok(())
    }
    fn read(&mut self, buf: &mut [u8], timeout: Duration) -> io::Result<usize> {
        if self.unplug.load(Ordering::SeqCst) {
            return Err(io::Error::other("unplugged"));
        }
        if self.inbox.is_empty() {
            thread::sleep(timeout);
            return Ok(0);
        }
        let n = buf.len().min(self.inbox.len());
        buf[..n].copy_from_slice(&self.inbox[..n]);
        self.inbox.drain(..n);
        Ok(n)
    }
}

/// A real VESC plugged in while the simulated car drives: the simulation ends, the stop is
/// engaged before the real link opens, the car says so, and the real VESC is only ever
/// told to stop until the stop is released by hand. While it is connected the simulator
/// cannot be turned on.
#[test]
fn a_real_vesc_ends_the_simulation_with_the_stop_engaged() {
    let r = rig(at_start(), &[], None);
    r.sim.set_real_vesc(false);
    r.sim.turn_on(None).unwrap();
    Drive::set_estop(&*r.car, false).unwrap();
    *r.stick.lock().unwrap() = Some(1.0);
    assert!(wait(3.0, || speed(&r) > 0.8), "{}", speed(&r));

    // The app's USB loop finds a VESC: this returns once the simulated link is closed.
    r.sim.set_real_vesc(true);
    assert!(!r.sim.active() && !r.car.simulating());
    assert!(!r.car.vesc_connected(), "the simulated link is closed");
    assert!(r.car.snapshot().estop);
    assert!(r.voice.said("real VESC was connected"), "{:?}", r.voice.0.lock().unwrap());
    assert!(r.car.snapshot().alert.contains("real VESC"), "{}", r.car.snapshot().alert);
    let snap = r.sim.snapshot();
    assert!(!snap.available && !snap.active && snap.note.contains("VESC is connected"), "{snap:?}");
    assert!(r.sim.turn_on(None).unwrap_err().contains("VESC is connected"));

    // The real VESC's link: the controller still asks for 1 m/s; the VESC hears stops.
    let told = Arc::new(Mutex::new(Vec::new()));
    let unplug = Arc::new(AtomicBool::new(false));
    let runner = {
        let (car, told, unplug) = (r.car.clone(), told.clone(), unplug.clone());
        thread::spawn(move || car.run_vesc(&mut RealVesc { dec: Decoder::default(), inbox: Vec::new(), told, unplug }))
    };
    thread::sleep(Duration::from_millis(1000));
    let rpm: Vec<Command> = told.lock().unwrap().iter().filter(|c| matches!(c, Command::SetRpm(_) | Command::SetCurrent(_))).copied().collect();
    assert!(rpm.len() > 10 && rpm.iter().all(|c| *c == proto::STOP), "{rpm:?}");
    assert!(r.sim.action("on", None).is_err() && !r.sim.available());
    // Released by hand (3 s after the last tap, on the phone): now it drives.
    Drive::set_estop(&*r.car, false).unwrap();
    assert!(wait(2.0, || told.lock().unwrap().iter().any(|c| matches!(c, Command::SetRpm(e) if *e > 1000.0))));
    unplug.store(true, Ordering::SeqCst);
    assert!(runner.join().unwrap().is_err());
    r.sim.set_real_vesc(false);
    assert!(wait(1.0, || r.sim.available()));
}

/// The phone's real camera sees a person in front of it: the simulated car stops. A
/// virtual person put on its way stops it too, short of them.
#[test]
fn a_person_seen_or_virtual_stops_the_simulated_car() {
    let r = rig(at_start(), &[], None);
    r.sim.set_real_vesc(false);
    r.sim.turn_on(None).unwrap();
    Drive::set_estop(&*r.car, false).unwrap();
    *r.stick.lock().unwrap() = Some(1.0);
    assert!(wait(3.0, || speed(&r) > 0.8), "{}", speed(&r));
    // Someone steps in front of the phone.
    r.person.store(150, Ordering::SeqCst);
    assert!(wait(1.5, || speed(&r) == 0.0), "{}", speed(&r));
    thread::sleep(Duration::from_millis(500));
    assert_eq!(speed(&r), 0.0);
    assert_eq!(r.car.snapshot().safety_state, safety_state::STOP_PERSON, "{}", r.car.snapshot().safety_reason);
    // They leave; the car goes again (the controller still asks).
    r.person.store(0, Ordering::SeqCst);
    assert!(wait(6.0, || speed(&r) > 0.5), "{}", r.car.snapshot().safety_reason);

    // A virtual person 4 m ahead: seen through the real camera's frames, stopped for.
    assert!(r.sim.action("person", Some("nonsense")).is_err());
    assert!(r.sim.action("person", Some("-3")).is_err());
    r.sim.action("person", Some("4")).unwrap();
    assert_eq!(r.sim.snapshot().obstacles.len(), 1);
    assert!(wait(4.0, || speed(&r) == 0.0), "{}", speed(&r));
    thread::sleep(Duration::from_secs(1));
    assert_eq!(r.sim.collisions(), 0, "stopped short of them");
    let (x, _) = position(&r);
    let p = &r.sim.snapshot().obstacles[0];
    assert!(p.x - x > 0.45 + 0.25 + 0.3, "{:.2} m from them", p.x - x);
    r.sim.action("clear", None).unwrap();
    assert!(r.sim.snapshot().obstacles.is_empty());
    assert!(wait(6.0, || speed(&r) > 0.5), "{}", r.car.snapshot().safety_reason);
}

/// A route driven end to end, in real time: turned on at the route's start, facing along
/// it, started from the website's Drive, arrived at its end.
#[test]
fn a_route_end_to_end_in_real_time() {
    let route = vec![(0.0, 0.0), (0.0, 10.0)];
    let r = rig(SimConfig { gps_noise: 0.5, ..SimConfig::default() }, &[("short", route)], None);
    r.sim.set_real_vesc(false);
    let web = WithSimulator { drive: r.car.clone(), sim: r.sim.clone() };
    assert!(web.simulator_action("on", Some("nowhere")).unwrap_err().contains("no route"));
    let note = web.simulator_action("on", Some("short")).unwrap();
    assert!(note.contains("facing 0°"), "{note}");
    web.set_estop(false).unwrap();
    web.command("start short").unwrap();
    assert!(wait(40.0, || web.snapshot().mode == nav_mode::ARRIVED), "{:?}", web.snapshot().message);
    let (x, y) = position(&r);
    assert!(x.abs() < 1.5 && (y - 10.0).abs() < 2.5, "arrived at ({x:.1}, {y:.1})");
    let s = web.simulator().unwrap();
    assert!(s.active && s.route.len() == 2 && s.trail.len() > 10 && !s.fixes.is_empty(), "{s:?}");
    assert!(s.note.contains("simulated car at"), "{}", s.note);
}

/// `[simulator] enabled`: it starts by itself once no VESC was found and a position is
/// known, with the stop engaged; not with a VESC connected; and not again once turned off.
#[test]
fn enabled_in_the_config_it_starts_by_itself() {
    let r = rig(SimConfig { enabled: true, ..SimConfig::default() }, &[], None);
    thread::sleep(Duration::from_millis(300));
    assert!(!r.sim.active(), "not before the USB has been looked at");
    r.sim.set_real_vesc(false);
    thread::sleep(Duration::from_millis(300));
    assert!(!r.sim.active());
    assert!(r.sim.snapshot().note.contains("no position yet"), "{}", r.sim.snapshot().note);
    // The phone's first fix: it starts there, and from now on real fixes do not reach the car.
    let fix = Fix { accuracy: 4.0, ..Fix::new(Instant::now(), START.0, START.1) };
    assert!(r.sim.on_real_fix(&fix));
    assert!(wait(2.0, || r.sim.active()));
    assert!(r.car.snapshot().estop);
    assert!(!r.sim.on_real_fix(&fix) && !r.sim.real_sensors());
    r.sim.turn_off();
    thread::sleep(Duration::from_millis(1500));
    assert!(!r.sim.active(), "not again by itself");
    assert!(r.sim.on_real_fix(&fix) && r.sim.real_sensors());

    // With a VESC there at the start it does not start.
    let r = rig(SimConfig { enabled: true, ..at_start() }, &[], None);
    r.sim.set_real_vesc(true);
    thread::sleep(Duration::from_millis(1500));
    assert!(!r.sim.active() && !r.car.snapshot().estop);
    assert!(r.sim.snapshot().note.contains("VESC"));
}

/// Without the real camera (`real_camera = false`) the simulator makes the frames: the real
/// camera's do not reach the car, the virtual obstacles do.
#[test]
fn without_the_real_camera_the_virtual_one_sees() {
    let r = rig(SimConfig { real_camera: false, ..at_start() }, &[], None);
    let frame = Detections { stamp: Instant::now(), width: 640, height: 480, inference_ms: 50.0, objects: Vec::new() };
    assert!(r.sim.for_car(&frame).is_some(), "not simulating: the real frame");
    r.sim.set_real_vesc(false);
    r.sim.turn_on(None).unwrap();
    assert!(r.sim.for_car(&frame).is_none() && !r.sim.real_lighting());
    Drive::set_estop(&*r.car, false).unwrap();
    *r.stick.lock().unwrap() = Some(1.0);
    assert!(wait(3.0, || speed(&r) > 0.8), "the simulator's frames let it drive: {}", r.car.snapshot().safety_reason);
    r.sim.action("cone", Some("3")).unwrap();
    r.sim.action("car", None).unwrap();
    assert!(wait(4.0, || speed(&r) == 0.0), "{}", speed(&r));
    assert_eq!(r.sim.collisions(), 0);
    assert!(r.car.snapshot().seen.iter().any(|o| o.class == "traffic cone"), "{:?}", r.car.snapshot().seen);
}

/// The simulator's actions, whatever is asked.
#[test]
fn actions_and_nonsense() {
    let r = rig(at_start(), &[], None);
    for a in ["cone", "person", "car", "clear"] {
        assert!(r.sim.action(a, Some("3")).unwrap_err().contains("off"), "{a}");
    }
    assert!(r.sim.action("launch", None).is_err());
    assert_eq!(r.sim.action("off", None).unwrap(), "the simulator was off");
    r.sim.set_real_vesc(false);
    assert!(r.sim.action("toggle", None).is_ok() && r.sim.active());
    assert_eq!(r.sim.action("on", None).unwrap(), "already simulating");
    for v in ["", " ", "5", "0", "50", "1e1"] {
        assert!(r.sim.action("cone", Some(v)).is_ok(), "{v:?}");
    }
    for v in ["51", "nan", "inf", "-0.1", "five", "1e400"] {
        assert!(r.sim.action("cone", Some(v)).is_err(), "{v:?}");
    }
    assert!(r.sim.action("toggle", None).is_ok() && !r.sim.active());
}

/// A 40 m route with a turn, on the engine's own clock (as fast as it runs): the car's
/// control code (`Control` and the VESC driver, as `Car` runs them) against the engine,
/// which is what the simulator does in real time.
#[test]
fn a_route_on_the_engine_clock() {
    let dir = tempfile::tempdir().unwrap();
    let wps = [(0.0, 0.0), (20.0, 0.0), (20.0, 20.0)].iter().map(|&(x, y)| local().to_global(x, y)).collect();
    std::fs::write(dir.path().join("ell.gpx"), Route::new("ell", wps).to_gpx()).unwrap();
    let epoch = Instant::now();
    let cfg = Config::default();
    let mut control = Control::new(cfg.clone(), dir.path().to_path_buf(), epoch);
    let mut e = Engine::new(Start { lat: START.0, lon: START.1, yaw: 0.0 }, &SimConfig { gps_noise: 1.0, ..SimConfig::default() }, cfg.vesc.clone(), None, None, 7, epoch);
    control.set_magnetic_reference(e.reference());
    let mut drv = VescDriver::new(cfg.vesc.clone(), 0.0);
    e.write(&drv.hello());
    control.command("start ell").unwrap();
    let mut buf = [0u8; 4096];
    let mut arrived = None;
    let at = |t: f64| epoch + Duration::from_secs_f64(t);
    for i in 0..(150.0 / 0.01) as usize {
        let t = i as f64 * 0.01;
        if i % 5 == 0 {
            // The camera: nothing there.
            control.on_detections(&Detections { stamp: at(t), width: 640, height: 480, inference_ms: 50.0, objects: Vec::new() }, at(t));
            if let Some(cmd) = control.tick(at(t)) {
                e.write(&drv.command(cmd, t));
            }
        }
        e.write(&drv.poll(t));
        e.advance_to(t);
        let n = e.read(&mut buf);
        for reply in drv.on_bytes(&buf[..n], t) {
            if let Reply::Telemetry(tl) = reply {
                control.on_motor_current(tl.values.current_motor);
                control.on_odometry(tl.speed, tl.steer, at(t));
            }
        }
        for o in e.take_out() {
            match o {
                Out::Fix(f) => control.on_fix(&f, at(t)),
                Out::Imu(s) => control.on_imu(&s),
                Out::Magnetic(m) => control.on_magnetic(&m),
                Out::Pressure(p, s) => control.on_pressure(p, s),
                Out::YawRate(rate, s) => control.on_yaw_rate(rate, s),
                Out::Detections(d) => control.on_detections(&d, at(t)),
                Out::Lighting(l) => control.on_lighting(&l),
                Out::Lidar(rev, stamp) => control.on_lidar(&rev, stamp, at(t)),
            }
        }
        if control.navigator.mode == nav_mode::ARRIVED && arrived.is_none() {
            arrived = Some(t);
        }
        if arrived.is_some_and(|a| t > a + 2.0) {
            break;
        }
    }
    let p = e.physics().pose;
    println!("engine clock: arrived at {arrived:?} s, at ({:.1}, {:.1}); {}", p.x, p.y, control.navigator.message());
    assert!(arrived.is_some(), "{}", control.navigator.message());
    // As the drive tests find with a phone's GNSS: within the goal tolerance (2 m) and the
    // fixes' error of the end.
    assert!((p.x - 20.0).hypot(p.y - 20.0) < 4.0, "{p:?}");
    let (true_m, tacho_m) = e.odometer();
    assert!(true_m > 34.0 && (true_m - tacho_m).abs() < 0.05, "{true_m} {tacho_m}");
}
