//! The app's simulator: with no VESC connected, the car's own code drives a simulated car
//! in real time, so the whole app can be tried with the phone alone.
//!
//! What is simulated: the VESC (an [`Engine`] behind a [`SimLink`] that `Car::run_vesc`
//! drives in place of the USB link, so every command goes through the real driver, the
//! controller, the governor and the navigator), the car's motion, and the phone's GPS,
//! gyroscope, accelerometer, compass and barometer, made from the simulated car (the phone
//! itself is not moving with it). What stays real: the camera and its detector (a person
//! in front of the phone stops the simulated car; virtual cones, people and parked cars
//! can be added), the controller, the screen, the website, the sound.
//!
//! It must never be mixed up with the real car:
//! * it can only be turned on while no real VESC is connected;
//! * turning it on or off engages the emergency stop (as a tap on its button: released by
//!   hand, 3 s after the last tap), so nothing driving the one goes on driving the other;
//! * a real VESC plugged in while simulating ends the simulation, engages the emergency
//!   stop before the real VESC's link opens, and says so;
//! * while it runs the phone's real position and motion sensors do not reach the car, the
//!   screen and the website say SIMULATION, and what the compass and the steering learn is
//!   not saved (they are back to their saved state afterwards).

use crate::config::SimConfig;
use crate::engine::{thin, Engine, Out, Start};
use crate::ld06::LidarModel;
use crate::link::{lock, SimLink};
use crate::world::Kind;
use robocar_autonomy::geo::{course_to_yaw, LatLon, LocalFrame};
use robocar_core::car::Car;
use robocar_core::config::VescConfig;
use robocar_core::drive::{Drive, DriveSnapshot, RemoteInput, RemoteView, SimSnapshot};
use robocar_core::headlight::TorchMode;
use robocar_core::msgs::{Detections, Fix, Lighting, MagneticReference};
use robocar_core::navigator::load_route;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// What the simulator needs from the app.
pub struct Hooks {
    /// Engage the emergency stop as a tap on its button would (on the phone: through the
    /// memory of taps shared by the screen and the website, so a release waits 3 s).
    pub engage_estop: Box<dyn Fn() + Send + Sync>,
    /// The earth's magnetic field at a place (lat, lon), if known (Android's
    /// GeomagneticField); else a typical one is used.
    pub field_at: Box<dyn Fn(f64, f64) -> Option<MagneticReference> + Send + Sync>,
}

/// How far ahead the virtual obstacles go when not said, m.
const DEFAULT_AHEAD: f64 = 5.0;
/// Most points of a line on the map (the website polls it).
const MAP_POINTS: usize = 300;
/// The real VESC's link waits at least this long after the emergency stop for commands
/// computed before it to be gone.
const STOP_SETTLE: Duration = Duration::from_millis(120);

struct Run {
    engine: Arc<Mutex<Engine>>,
    stop: Arc<AtomicBool>,
    frame: LocalFrame,
    epoch: Instant,
}

#[derive(Default)]
struct State {
    run: Option<Run>,
    /// A real VESC is plugged in (None: not looked yet).
    real_vesc: Option<bool>,
    last_fix: Option<Fix>,
    /// `[simulator] enabled` has been dealt with (started, or turned off by hand).
    auto_done: bool,
    auto_tried: Option<Instant>,
    note: String,
    /// Runs so far (a seed for each).
    runs: u64,
    /// The route on the map: its name and its points in the run's frame.
    route: Option<(String, Vec<(f64, f64)>)>,
    /// What the phone's camera sees (hfov, x, yaw; see [`Simulator::set_camera_view`]).
    view: Option<(f64, f64, f64)>,
    /// The simulated lidar turned on or off by hand (else `[simulator] lidar`).
    lidar: Option<bool>,
}

pub struct Simulator {
    car: Arc<Car>,
    cfg: SimConfig,
    /// The car's `[vesc]` table: the emulated VESC turns ERPM into speed as the car's
    /// driver does, so the odometry matches.
    vesc: VescConfig,
    routes: PathBuf,
    hooks: Hooks,
    st: Mutex<State>,
}

/// "x (reversed)": the route x driven backwards.
const REVERSED: &str = " (reversed)";

fn route_points(dir: &std::path::Path, name: &str) -> Option<Vec<LatLon>> {
    let (stem, reversed) = match name.strip_suffix(REVERSED) {
        Some(s) => (s, true),
        None => (name, false),
    };
    let mut wps = load_route(dir, stem).ok()?.waypoints;
    if reversed {
        wps.reverse();
    }
    (!wps.is_empty()).then_some(wps)
}

impl Simulator {
    /// The simulator for `car`, whose VESC settings are `vesc` and routes are in `routes`.
    pub fn new(car: Arc<Car>, cfg: SimConfig, vesc: VescConfig, routes: PathBuf, hooks: Hooks) -> Arc<Simulator> {
        Arc::new(Simulator { car, cfg, vesc, routes, hooks, st: Mutex::new(State::default()) })
    }

    pub fn config(&self) -> &SimConfig {
        &self.cfg
    }

    /// Simulating now.
    pub fn active(&self) -> bool {
        lock(&self.st).run.is_some()
    }

    /// It can be turned on: no real VESC is connected.
    pub fn available(&self) -> bool {
        self.available_in(&lock(&self.st))
    }

    fn available_in(&self, st: &State) -> bool {
        st.real_vesc == Some(false) && (st.run.is_some() || !self.car.vesc_connected())
    }

    /// `f` on the simulated world, while simulating.
    fn with_engine<T>(&self, f: impl FnOnce(&mut Engine) -> Result<T, String>) -> Result<T, String> {
        let st = lock(&self.st);
        let run = st.run.as_ref().ok_or("the simulator is off")?;
        let mut engine = lock(&run.engine);
        f(&mut engine)
    }

    /// Where to start: a route's first point facing its second, the configured place, or
    /// the phone's last fix (facing the compass's heading).
    fn start_at(&self, st: &State, route: Option<&str>) -> Result<Start, String> {
        let heading = || {
            let snap = self.car.snapshot();
            let course = self.cfg.start_heading.or(snap.heading.is_finite().then_some(snap.heading)).unwrap_or(0.0);
            course_to_yaw(course)
        };
        let from_route = |name: &str| -> Result<Start, String> {
            let wps = route_points(&self.routes, name).ok_or_else(|| format!("no route '{name}'"))?;
            let p = wps[0];
            let yaw = match wps.iter().map(|w| LocalFrame::new(p).to_local(*w)).find(|&(x, y)| x.hypot(y) > 0.5) {
                Some((x, y)) => y.atan2(x),
                None => heading(),
            };
            Ok(Start { lat: p.lat, lon: p.lon, yaw })
        };
        if let Some(name) = route.map(str::trim).filter(|n| !n.is_empty()) {
            return from_route(name);
        }
        if let Some((lat, lon)) = self.cfg.start() {
            return Ok(Start { lat, lon, yaw: heading() });
        }
        if let Some(f) = st.last_fix.filter(|f| LatLon::new(f.lat, f.lon).is_valid()) {
            return Ok(Start { lat: f.lat, lon: f.lon, yaw: heading() });
        }
        let loaded = self.car.snapshot().route;
        if !loaded.is_empty() {
            return from_route(&loaded);
        }
        Err("no position yet: wait for a GPS fix, choose a route to start at, or set start_lat and start_lon under [simulator]".into())
    }

    /// Turn the simulation on, the car at the start of `route` if given. Engages the
    /// emergency stop.
    pub fn turn_on(&self, route: Option<&str>) -> Result<String, String> {
        let mut st = lock(&self.st);
        if st.run.is_some() {
            return Ok("already simulating".into());
        }
        match st.real_vesc {
            Some(false) => {}
            Some(true) => return Err("a VESC is connected: unplug it to simulate".into()),
            None => return Err("not yet known whether a VESC is connected: try again in a moment".into()),
        }
        if self.car.vesc_connected() {
            return Err("the VESC is being driven: unplug it to simulate".into());
        }
        let start = self.start_at(&st, route)?;
        // "Simulation on. Emergency stop engaged; ..." below says it.
        self.car.will_tell_of_estop();
        (self.hooks.engage_estop)();
        st.runs += 1;
        let reference = (self.hooks.field_at)(start.lat, start.lon);
        let epoch = self.car.clock().now();
        let mut engine = Engine::new(start, &self.cfg, self.vesc.clone(), reference, self.car.compass_offset(), st.runs, epoch);
        if let Some(v) = st.view {
            apply_view(&mut engine, v);
        }
        if st.lidar.unwrap_or(self.cfg.lidar) {
            engine.set_lidar(Some(self.lidar_model()));
        }
        self.car.set_magnetic_reference(engine.reference());
        self.car.set_simulation(true);
        let frame = engine.frame();
        st.run = Some(Run { engine: Arc::new(Mutex::new(engine)), stop: Arc::new(AtomicBool::new(false)), frame, epoch });
        st.route = None;
        st.auto_done = true;
        st.note = format!("simulated car at {:.6}, {:.6}, facing {:.0}°", start.lat, start.lon, robocar_autonomy::geo::yaw_to_course(start.yaw));
        let note = st.note.clone();
        drop(st);
        log::warn!("simulator on: {note}");
        self.car.announce("Simulation on. Emergency stop engaged; release it to drive the simulated car.");
        Ok(note)
    }

    /// End the simulation (if on), saying `why`; engages the emergency stop. True if it was on.
    fn end(&self, why: &str) -> bool {
        let mut st = lock(&self.st);
        let Some(run) = st.run.take() else { return false };
        // The stop first, then the link: the last commands to the simulated car are stops.
        // The callers say why ("Simulation off. Emergency stop engaged.").
        self.car.will_tell_of_estop();
        (self.hooks.engage_estop)();
        run.stop.store(true, Ordering::SeqCst);
        st.route = None;
        st.note = why.to_string();
        drop(st);
        self.car.set_simulation(false);
        log::warn!("simulator off: {why}");
        true
    }

    /// What the phone's camera sees, as the car is told (`Car::set_camera_view`): its
    /// horizontal field of view (degrees), where it sits ahead of the rear axle (m) and
    /// where it looks (degrees, + = left). The virtual obstacles are seen through the same
    /// view. Values that make no sense are ignored.
    pub fn set_camera_view(&self, hfov_deg: f64, x: f64, yaw_deg: f64) {
        if !(hfov_deg.is_finite() && (1.0..=179.0).contains(&hfov_deg) && x.is_finite() && x.abs() < 10.0 && yaw_deg.is_finite()) {
            return;
        }
        let v = (hfov_deg, x, yaw_deg);
        let mut st = lock(&self.st);
        if st.view == Some(v) {
            return;
        }
        st.view = Some(v);
        if let Some(run) = &st.run {
            apply_view(&mut lock(&run.engine), v);
        }
    }

    /// Turn the simulation off. Engages the emergency stop.
    pub fn turn_off(&self) -> bool {
        let was = self.end("turned off");
        lock(&self.st).auto_done = true;
        if was {
            self.car.announce("Simulation off. Emergency stop engaged.");
        }
        was
    }

    /// Whether a real VESC is plugged in (the app's USB loop, each time it looks). One
    /// plugged in while simulating ends the simulation with the emergency stop engaged,
    /// and this returns only once the simulated link is closed, so the real VESC's link
    /// opens with the stop in force.
    pub fn set_real_vesc(&self, present: bool) {
        lock(&self.st).real_vesc = Some(present);
        if present && self.end("a real VESC was connected") {
            self.car.announce("A real VESC was connected: simulation stopped. Emergency stop engaged; release it to drive the real car.");
            let clock = self.car.clock();
            let until = clock.now() + Duration::from_secs(1);
            clock.sleep(STOP_SETTLE);
            while self.car.vesc_connected() && clock.now() < until {
                clock.sleep(Duration::from_millis(5));
            }
        }
    }

    /// A fix from the phone's own GNSS: kept as the place to start at, and whether it goes
    /// to the car (not while simulating).
    pub fn on_real_fix(&self, fix: &Fix) -> bool {
        let mut st = lock(&self.st);
        st.last_fix = Some(*fix);
        st.run.is_none()
    }

    /// Whether the phone's real motion sensors (and its real light, with `real_camera`
    /// off) go to the car now.
    pub fn real_sensors(&self) -> bool {
        !self.active()
    }

    /// Whether the real camera's light reading goes to the car (not while the simulator
    /// makes the frames).
    pub fn real_lighting(&self) -> bool {
        !(self.active() && !self.cfg.real_camera)
    }

    /// What of a real camera frame goes to the car: all of it, with the virtual obstacles
    /// the camera would see added while simulating; nothing while the simulator makes the
    /// frames itself (`real_camera = false`).
    pub fn for_car(&self, d: &Detections) -> Option<Detections> {
        let engine = {
            let st = lock(&self.st);
            match &st.run {
                None => return Some(d.clone()),
                Some(_) if !self.cfg.real_camera => return None,
                Some(run) => run.engine.clone(),
            }
        };
        let mut merged = d.clone();
        merged.objects.extend(lock(&engine).virtual_detections());
        Some(merged)
    }

    /// A link to the simulated VESC while simulating.
    pub fn link(&self) -> Option<SimLink> {
        let st = lock(&self.st);
        let run = st.run.as_ref()?;
        Some(SimLink::new(run.engine.clone(), run.stop.clone(), self.car.clock(), run.epoch))
    }

    /// Run the world up to now and give the car what its sensors read; start by itself if
    /// `[simulator] enabled` (once no VESC is found). Called every 10-20 ms.
    pub fn feed(&self) {
        self.auto_start();
        let (engine, epoch) = {
            let st = lock(&self.st);
            match &st.run {
                Some(r) => (r.engine.clone(), r.epoch),
                None => return,
            }
        };
        let t = self.car.clock().now().saturating_duration_since(epoch).as_secs_f64();
        let out = {
            let mut e = lock(&engine);
            e.advance_to(t);
            e.take_out()
        };
        // Deliver only while this run is still the one (not ended meanwhile).
        if !lock(&self.st).run.as_ref().is_some_and(|r| Arc::ptr_eq(&r.engine, &engine)) {
            return;
        }
        let (mut imu, mut magnetic) = (Vec::new(), Vec::new());
        for o in out {
            match o {
                Out::Fix(f) => self.car.on_fix(f),
                Out::YawRate(rate, stamp) => self.car.on_yaw_rate(rate, stamp),
                Out::Imu(s) => imu.push(s),
                Out::Magnetic(m) => magnetic.push(m),
                Out::Pressure(hpa, stamp) => self.car.on_pressure(hpa, stamp),
                Out::Detections(d) => self.car.on_detections(&d),
                // The simulated scene with the headlight as it really is (on the phone, the
                // real camera's torch; on the PC, its stand-in).
                Out::Lighting(l) => self.car.on_lighting(&Lighting { torch: self.car.headlight().lit(), ..l }),
                Out::Lidar(rev, stamp) => self.car.on_lidar_at(&rev, stamp),
            }
        }
        if !imu.is_empty() {
            self.car.on_imu(&imu);
        }
        if !magnetic.is_empty() {
            self.car.on_magnetic(&magnetic);
        }
    }

    fn auto_start(&self) {
        let mut st = lock(&self.st);
        if !self.cfg.enabled || st.auto_done || st.run.is_some() {
            return;
        }
        match st.real_vesc {
            None => return,
            Some(true) => {
                st.note = "[simulator] enabled, but a real VESC is connected: not simulating".into();
                st.auto_done = true;
                return;
            }
            Some(false) => {}
        }
        let now = self.car.clock().now();
        if st.auto_tried.is_some_and(|t| now.saturating_duration_since(t) < Duration::from_secs(1)) {
            return;
        }
        st.auto_tried = Some(now);
        drop(st);
        if let Err(e) = self.turn_on(None) {
            lock(&self.st).note = format!("[simulator] enabled: {e}");
        }
    }

    /// Start the simulator's threads: the simulated VESC (driven by the car) and the
    /// sensors (into the car).
    pub fn spawn(self: &Arc<Self>) {
        let clock = self.car.clock();
        let s = self.clone();
        let vesc = clock.spawn(
            "sim-vesc",
            Box::new(move || loop {
                if let Some(mut link) = s.link() {
                    if !s.car.vesc_connected() {
                        if let Err(e) = s.car.run_vesc(&mut link) {
                            log::info!("simulated VESC: {e}");
                        }
                    }
                }
                s.car.clock().sleep(Duration::from_millis(50));
            }),
        );
        let s = self.clone();
        let sensors = clock.spawn(
            "sim-sensors",
            Box::new(move || loop {
                s.feed();
                s.car.clock().sleep(Duration::from_millis(10));
            }),
        );
        for r in [vesc, sensors] {
            if let Err(e) = r {
                log::error!("cannot start the simulator's threads: {e}");
            }
        }
    }

    /// Add a virtual obstacle `ahead` metres in front of the simulated car.
    pub fn add_obstacle(&self, kind: Kind, ahead: f64) -> Result<String, String> {
        self.with_engine(|e| e.add_obstacle(kind, ahead))?;
        Ok(format!("{} {ahead:.0} m ahead of the simulated car", kind.class()))
    }

    /// The simulated lidar, where the car's `[lidar]` says it sits.
    fn lidar_model(&self) -> LidarModel {
        let l = self.car.lidar_config();
        LidarModel { x: l.x, y: l.y, yaw_deg: l.yaw_deg, height: l.height, ..LidarModel::default() }
    }

    /// Put the simulated lidar on the simulated car or take it off (`on`; None: the other
    /// way). It stays so for the next runs.
    pub fn set_lidar(&self, on: Option<bool>) -> Result<String, String> {
        let mut st = lock(&self.st);
        let on = on.unwrap_or(!st.lidar.unwrap_or(self.cfg.lidar));
        st.lidar = Some(on);
        if let Some(run) = &st.run {
            lock(&run.engine).set_lidar(on.then(|| self.lidar_model()));
        }
        Ok(if on { "simulated lidar on".into() } else { "simulated lidar off (as if unplugged)".into() })
    }

    /// While simulating: the true distance the simulated car drove and what the VESC's
    /// tachometer says (m).
    pub fn odometer(&self) -> Option<(f64, f64)> {
        let st = lock(&self.st);
        st.run.as_ref().map(|r| lock(&r.engine).odometer())
    }

    /// The simulated world while simulating (for tests and tools: the true state, faults
    /// of the sensors, obstacles anywhere).
    pub fn engine(&self) -> Option<Arc<Mutex<Engine>>> {
        lock(&self.st).run.as_ref().map(|r| r.engine.clone())
    }

    /// Times the simulated car ran into a virtual obstacle in this run.
    pub fn collisions(&self) -> u32 {
        let st = lock(&self.st);
        st.run.as_ref().map_or(0, |r| lock(&r.engine).collisions())
    }

    /// What the screen and the website show.
    pub fn snapshot(&self) -> SimSnapshot {
        let route_name = self.car.snapshot().route;
        let mut st = lock(&self.st);
        let available = self.available_in(&st);
        let mut s = SimSnapshot { active: st.run.is_some(), available, note: st.note.clone(), real_camera: self.cfg.real_camera, ..SimSnapshot::default() };
        if !available && st.run.is_none() {
            s.note = match st.real_vesc {
                None => "looking for a VESC".into(),
                Some(_) => "a VESC is connected: no simulator".into(),
            };
        }
        let Some(run) = &st.run else { return s };
        let frame = run.frame;
        {
            let e = lock(&run.engine);
            let p = e.physics();
            s.car = Some((p.pose.x, p.pose.y, p.pose.yaw));
            s.speed = p.v;
            s.trail = e.trail(MAP_POINTS);
            s.fixes = e.fixes();
            s.obstacles = e.obstacles();
            s.lidar = Some(e.has_lidar());
            if let Some(what) = e.touching() {
                s.note = format!("the simulated car ran into the {what}");
            }
        }
        if route_name.is_empty() {
            st.route = None;
        } else if st.route.as_ref().is_none_or(|(n, _)| *n != route_name) {
            let pts: Vec<(f64, f64)> = route_points(&self.routes, &route_name).unwrap_or_default().iter().map(|w| frame.to_local(*w)).collect();
            st.route = Some((route_name, thin(pts.iter().copied(), pts.len(), MAP_POINTS)));
        }
        s.route = st.route.as_ref().map(|(_, p)| p.clone()).unwrap_or_default();
        s
    }

    /// An action from the screen or the website (see [`Drive::simulator_action`]). What
    /// came of it is also the note the screen and the website show.
    pub fn action(&self, action: &str, value: Option<&str>) -> Result<String, String> {
        let r = self.act(action, value);
        lock(&self.st).note = match &r {
            Ok(m) => m.clone(),
            Err(e) => format!("not done: {e}"),
        };
        r
    }

    fn act(&self, action: &str, value: Option<&str>) -> Result<String, String> {
        let ahead = || -> Result<f64, String> {
            match value.map(str::trim).filter(|v| !v.is_empty()) {
                None => Ok(DEFAULT_AHEAD),
                Some(v) => v.parse::<f64>().map_err(|_| format!("'{v}' is not a distance in metres")),
            }
        };
        match action {
            "on" => self.turn_on(value),
            "off" => Ok(if self.turn_off() { "Simulation off: emergency stop engaged".into() } else { "the simulator was off".into() }),
            "toggle" => {
                if self.active() {
                    self.act("off", None)
                } else {
                    self.turn_on(None)
                }
            }
            "cone" => self.add_obstacle(Kind::Cone, ahead()?),
            "person" => self.add_obstacle(Kind::Person, ahead()?),
            "car" => self.add_obstacle(Kind::Vehicle, ahead()?),
            "wall" => {
                let ahead = ahead()?;
                self.with_engine(|e| e.add_wall(ahead))?;
                Ok(format!("a wall {ahead:.0} m ahead of the simulated car (the camera does not see it; the lidar does)"))
            }
            "lidar" => match value.map(str::trim) {
                None | Some("") => self.set_lidar(None),
                Some("on") => self.set_lidar(Some(true)),
                Some("off") => self.set_lidar(Some(false)),
                Some(v) => Err(format!("lidar: 'on' or 'off', not '{v}'")),
            },
            "clear" => self.with_engine(|e| {
                e.clear_obstacles();
                Ok("virtual obstacles removed".into())
            }),
            _ => Err(format!("unknown simulator action '{action}'")),
        }
    }
}

fn apply_view(e: &mut Engine, (hfov_deg, x, yaw_deg): (f64, f64, f64)) {
    e.camera.hfov_deg = hfov_deg;
    e.camera.yaw_deg = yaw_deg;
    e.car.camera_x = x;
}

/// The website's view of the car with the simulator: the car's own (`drive`, an `Arc` of
/// it), plus the simulator's state and actions.
pub struct WithSimulator<D> {
    pub drive: D,
    pub sim: Arc<Simulator>,
}

impl<D> Drive for WithSimulator<D>
where
    D: std::ops::Deref + Send + Sync,
    D::Target: Drive,
{
    fn snapshot(&self) -> DriveSnapshot {
        self.drive.snapshot()
    }

    fn command(&self, cmd: &str) -> Result<(), String> {
        self.drive.command(cmd)
    }

    fn set_estop(&self, on: bool) -> Result<(), String> {
        self.drive.set_estop(on)
    }

    fn recalibrate_camera(&self) -> Result<(), String> {
        self.drive.recalibrate_camera()
    }

    fn remote_drive(&self, id: &str, client: &str, input: Option<RemoteInput>) -> Result<RemoteView, String> {
        self.drive.remote_drive(id, client, input)
    }

    fn remote_view(&self, id: &str) -> RemoteView {
        self.drive.remote_view(id)
    }

    fn simulator(&self) -> Option<SimSnapshot> {
        Some(self.sim.snapshot())
    }

    fn simulator_action(&self, action: &str, value: Option<&str>) -> Result<String, String> {
        self.sim.action(action, value)
    }

    fn set_headlight(&self, mode: TorchMode) -> Result<(), String> {
        self.drive.set_headlight(mode)
    }
}
