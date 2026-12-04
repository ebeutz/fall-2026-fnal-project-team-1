//! The simulation itself: the world, the car and its devices advanced together in fixed
//! steps, with the scenario's events applied on time and the ground truth kept.
//!
//! Nothing here knows about wall-clock time, serial ports or ROS. Bytes go in
//! ([`Sim::vesc_bytes`]) and come out ([`StepOut`]); whoever calls [`Sim::step`] decides
//! how fast time passes. The same core therefore serves the quick deterministic tests
//! (`simulate`: as fast as the processor goes), the real-time `devices` mode with the
//! repo's nodes on the other end of the ptys, and the full-stack runs built on top.
//!
//! Two clocks: `clock` is the time since the devices were switched on and always runs (a
//! lidar spins and a receiver talks whether or not anybody is testing anything); `t` is
//! scenario time, which starts when the run is started and is what events, people's
//! paths, criteria and the logs refer to.

use crate::camera::{Camera, Frame};
use crate::geom::v2;
use crate::gnss::Gnss;
use crate::ld06::Ld06;
use crate::rng::Rng;
use crate::scenario::{Action, Device, DriveCommand, NodeMapping, Scenario};
use crate::truth::{Truth, Verdict};
use crate::vehicle::{proximity, Vehicle};
use crate::vesc::{comm, frame, MotorFeedback, Vesc};
use crate::world::World;

/// The simulation step, s. Small enough for the motor controller's loops and for the
/// lidar's bytes to trickle out as on the wire (23 bytes a step at 230400 baud).
pub const DT: f64 = 0.001;

/// How long the GNSS receiver takes to report a fix again after its USB cable (which
/// powers it) is plugged back in, s. A hot start with a clear sky; a receiver that lost
/// its backup supply takes much longer.
pub const GNSS_RESTART_S: f64 = 5.0;

/// The scripted driver repeats its command this often, s (`robocar-vesc` forwards each
/// `cmd_vel`, which the stack publishes at 20 to 50 Hz).
const SCRIPT_PERIOD: f64 = 0.02;

#[derive(Debug, Clone, Copy)]
struct Script {
    command: DriveCommand,
    value: f64,
    steering: Option<f64>,
    next_send: f64,
}

/// What the devices put on their wires during one step, and what the scenario did.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct StepOut {
    pub lidar: Vec<u8>,
    pub gps: Vec<u8>,
    /// Scenario actions carried out in this step (the caller owns the cables: it must
    /// act on `Unplug` and `Plug`).
    pub actions: Vec<Action>,
}

pub struct Sim {
    pub scenario: Scenario,
    pub world: World,
    pub car: Vehicle,
    pub vesc: Vesc,
    pub lidar: Ld06,
    pub gnss: Gnss,
    pub camera: Camera,
    pub truth: Truth,
    /// How the scripted driver converts speeds and steering angles.
    pub mapping: NodeMapping,
    /// Seconds since the devices were switched on.
    pub clock: f64,
    /// Scenario time, s.
    pub t: f64,
    ticks: u64,
    started_at: Option<u64>,
    timeline: Vec<(f64, Action)>,
    next_action: usize,
    plugged: [bool; 3],
    gnss_scripted_outage: bool,
    gnss_boot_until: f64,
    script: Option<Script>,
    was_in_contact: bool,
}

fn command_i32(id: u8, value: f64) -> Vec<u8> {
    let mut p = vec![id];
    p.extend_from_slice(&(value.round() as i32).to_be_bytes());
    frame(&p)
}

fn command_servo(pos: f64) -> Vec<u8> {
    let mut p = vec![comm::SET_SERVO_POS];
    p.extend_from_slice(&((pos * 1000.0).round() as i16).to_be_bytes());
    frame(&p)
}

impl Sim {
    /// Set the scenario up, started: scenario time runs from the first step. Call
    /// [`Sim::hold`] to keep it at zero until something else is ready.
    pub fn new(scenario: Scenario) -> Sim {
        let rng = Rng::new(scenario.seed);
        let world = scenario.build_world();
        let start = v2(scenario.start.x, scenario.start.y);
        let car = Vehicle::new(scenario.vehicle.clone(), start, scenario.start.yaw_deg.to_radians());
        let truth = Truth::new(&scenario.route_local(), start, scenario.criteria.reach_goal_within);
        Sim {
            vesc: Vesc::new(scenario.vesc.clone()),
            lidar: Ld06::new(scenario.lidar.clone(), rng.fork("lidar")),
            gnss: Gnss::new(scenario.gnss.clone(), world.anchor, rng.fork("gnss")),
            camera: Camera::new(scenario.camera.clone(), rng.fork("camera").next_u64()),
            timeline: scenario.timeline(),
            world,
            car,
            truth,
            mapping: NodeMapping::default(),
            clock: 0.0,
            t: 0.0,
            ticks: 0,
            started_at: Some(0),
            next_action: 0,
            plugged: [true; 3],
            gnss_scripted_outage: false,
            gnss_boot_until: 0.0,
            script: None,
            was_in_contact: false,
            scenario,
        }
    }

    /// Keep scenario time at zero (devices and physics run) until [`Sim::start`].
    pub fn hold(&mut self) {
        self.started_at = None;
        self.t = 0.0;
    }

    pub fn start(&mut self) {
        if self.started_at.is_none() {
            self.started_at = Some(self.ticks);
        }
    }

    pub fn started(&self) -> bool {
        self.started_at.is_some()
    }

    /// The scenario's time is up.
    pub fn finished(&self) -> bool {
        self.t >= self.scenario.duration - 1e-9
    }

    pub fn plugged(&self, device: Device) -> bool {
        self.plugged[device as usize]
    }

    /// Bytes from the VESC's USB port (what the node wrote); returns the VESC's replies.
    pub fn vesc_bytes(&mut self, bytes: &[u8]) -> Vec<u8> {
        if !self.plugged(Device::Vesc) {
            return Vec::new();
        }
        self.vesc.feed(self.clock, bytes)
    }

    fn apply(&mut self, action: &Action) {
        match *action {
            Action::Unplug(d) => self.plugged[d as usize] = false,
            Action::Plug(d) => {
                if !self.plugged[d as usize] {
                    self.plugged[d as usize] = true;
                    // The lidar and the receiver are powered through their cables: they
                    // start again. The VESC runs from the battery and never noticed.
                    match d {
                        Device::Lidar => self.lidar.power_cycle(),
                        Device::Gps => self.gnss_boot_until = self.clock + GNSS_RESTART_S,
                        Device::Vesc => {}
                    }
                }
            }
            Action::GnssOutage(on) => self.gnss_scripted_outage = on,
            Action::VescFault(code) => self.vesc.inject_fault(code),
            Action::VescReboot => self.vesc.reboot(),
            Action::Drive { command, value, steering } => {
                self.script = (command != DriveCommand::Silence).then_some(Script { command, value, steering, next_send: self.clock });
            }
            // For whoever runs the real stack beside the simulation (see `stack`): the
            // caller acts on these; here they are only noted.
            Action::Web(_) | Action::Joy { .. } | Action::Kill { .. } | Action::StopStack | Action::Camera(_) | Action::Model(_) => {}
        }
        self.truth.note(self.t, "scenario", action.describe(), Vec::new());
    }

    /// What the scripted driver sends now, if it is its time.
    fn scripted_bytes(&mut self) -> Vec<u8> {
        let Some(s) = &mut self.script else { return Vec::new() };
        if self.clock + 1e-9 < s.next_send {
            return Vec::new();
        }
        s.next_send += SCRIPT_PERIOD;
        let m = &self.mapping;
        let mut out = match s.command {
            DriveCommand::CmdVel if s.value == 0.0 => command_i32(comm::SET_CURRENT, 0.0),
            DriveCommand::CmdVel => command_i32(comm::SET_RPM, m.erpm(s.value)),
            DriveCommand::Rpm => command_i32(comm::SET_RPM, s.value),
            DriveCommand::Current => command_i32(comm::SET_CURRENT, s.value * 1000.0),
            DriveCommand::CurrentBrake => command_i32(comm::SET_CURRENT_BRAKE, s.value * 1000.0),
            DriveCommand::Duty => command_i32(comm::SET_DUTY, s.value * 100_000.0),
            DriveCommand::Silence => Vec::new(),
        };
        if let Some(angle) = s.steering {
            out.extend(command_servo(m.servo(angle)));
        }
        out
    }

    /// Advance everything by [`DT`].
    pub fn step(&mut self) -> StepOut {
        let mut out = StepOut::default();
        if self.started() {
            while self.next_action < self.timeline.len() && self.timeline[self.next_action].0 <= self.t + 1e-9 {
                let action = self.timeline[self.next_action].1.clone();
                self.next_action += 1;
                self.apply(&action);
                out.actions.push(action);
            }
        }
        let scripted = self.scripted_bytes();
        if !scripted.is_empty() {
            self.vesc_bytes(&scripted);
        }

        self.ticks += 1;
        self.clock = self.ticks as f64 * DT;
        if let Some(from) = self.started_at {
            self.t = (self.ticks - from) as f64 * DT;
        }

        // Motor controller and car.
        let fb = MotorFeedback { erpm: self.car.erpm(), current: self.car.motor_current, duty: self.car.duty, v_in: self.car.params.battery_v };
        let drive = self.vesc.step(self.clock, DT, fb);
        let before = (self.car.pos, self.car.yaw);
        self.car.step(DT, drive, self.vesc.servo());
        let mut prox = proximity(&self.car, &self.world, self.t);
        let mut collided = None;
        if let Some(n) = prox.fixed.filter(|n| n.dist <= 0.0) {
            if !self.was_in_contact {
                // It ran into something solid: it stops there. (It can still back away;
                // driving on pushes against the thing without moving.)
                collided = Some((self.world.describe(n.target), self.car.speed.abs()));
                (self.car.pos, self.car.yaw) = before;
                self.car.speed = 0.0;
                self.car.yaw_rate = 0.0;
                prox = proximity(&self.car, &self.world, self.t);
            }
        }
        self.was_in_contact = prox.fixed.is_some_and(|n| n.dist <= 0.0);

        // Sensors. They are stepped whether plugged in or not, so that their own clocks
        // run on; an unplugged device's bytes go nowhere.
        let lidar = self.lidar.step(&self.world, self.t, DT, self.car.pos, self.car.yaw);
        if self.plugged(Device::Lidar) {
            out.lidar = lidar;
        }
        self.gnss.set_outage(self.gnss_scripted_outage || self.clock < self.gnss_boot_until || !self.plugged(Device::Gps));
        let antenna = v2(self.scenario.gnss.antenna_x, self.scenario.gnss.antenna_y);
        let gps = self.gnss.step(self.clock, self.car.to_world(antenna), self.car.point_velocity(antenna));
        if self.plugged(Device::Gps) {
            out.gps = gps;
        }

        if self.started() {
            self.truth.set_gnss_error(self.gnss.last_epoch().filter(|e| e.has_fix).map(|e| e.reported.dist(e.truth)));
            self.truth.observe(self.t, &self.car, &self.world, (self.vesc.action(), self.vesc.commanded()), &prox, collided);
        }
        out
    }

    /// What the camera sees now.
    pub fn render(&mut self) -> Frame {
        self.camera.render(&self.world, self.t, self.car.pos, self.car.yaw)
    }

    /// Close the records and judge the run.
    pub fn finish(&mut self) -> Verdict {
        self.truth.finish();
        self.truth.judge(&self.scenario.criteria)
    }

    /// Run to the end of the scenario as fast as possible, with nothing on the ports:
    /// only the scenario's own events act (its scripted driver included).
    pub fn run_to_end(&mut self) -> Verdict {
        self.start();
        while !self.finished() {
            self.step();
        }
        self.finish()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ld06::PACKET_LEN;
    use crate::truth::StopOutcome;

    fn scenario(body: &str) -> Scenario {
        Scenario::parse(&format!("name = \"test\"\n{body}")).unwrap()
    }

    fn drive(t: f64, command: &str, value: f64) -> String {
        format!("[[events]]\nt = {t}\naction = \"drive\"\ncommand = \"{command}\"\nvalue = {value}\nsteering = 0.0\n")
    }

    /// The whole chain, command bytes to standstill, for each way of ending a drive at
    /// 1.2 m/s (the navigator's cruise speed). What `robocar-vesc` sends for "stop" is
    /// the first of them, and it is the longest but for silence.
    #[test]
    fn how_far_the_car_rolls_depends_on_how_it_is_told_to_stop() {
        let stop = |command: &str, value: f64| {
            let mut sim = Sim::new(scenario(&format!("duration = 9.0\n{}{}", drive(0.0, "cmd_vel", 1.2), drive(4.0, command, value))));
            let verdict = sim.run_to_end();
            assert!(verdict.passed());
            assert_eq!(sim.truth.stops.len(), 1, "{command}: {:?}", sim.truth.stops);
            let s = sim.truth.stops[0].clone();
            assert!((s.speed - 1.2).abs() < 0.03, "{command}: cruising at {}", s.speed);
            assert_eq!(s.outcome, StopOutcome::Standstill, "{command}");
            // The distance measured from the event is the same thing.
            let from_event = sim.truth.stop_distance_after(4.0).unwrap();
            (s, from_event)
        };
        // cmd_vel 0 is COMM_SET_CURRENT 0: the motor is released and the car coasts.
        let (coast, from_event) = stop("cmd_vel", 0.0);
        assert_eq!(coast.cause, "released");
        assert!((coast.distance - 1.01).abs() < 0.06 && (from_event - coast.distance).abs() < 0.03, "{coast:?} {from_event}");
        assert!(coast.duration > 1.5);
        // COMM_SET_RPM 0: the speed loop brakes.
        let (rpm, _) = stop("rpm", 0.0);
        assert_eq!(rpm.cause, "speed_below_minimum");
        assert!((rpm.distance - 0.27).abs() < 0.06, "{rpm:?}");
        // Brake current: in proportion.
        let (brake20, _) = stop("current_brake", 20.0);
        let (brake5, _) = stop("current_brake", 5.0);
        assert_eq!(brake20.cause, "current_brake");
        assert!((brake20.distance - 0.21).abs() < 0.05 && (brake5.distance - 0.47).abs() < 0.08, "{brake20:?} {brake5:?}");
        // Duty 0: hard.
        let (duty, _) = stop("duty", 0.0);
        assert_eq!(duty.cause, "duty_zero");
        assert!((duty.distance - 0.39).abs() < 0.08, "{duty:?}");
        // Nothing at all: the firmware lets go after its own second, 1.2 m later.
        let (silence, from_event) = stop("silence", 0.0);
        assert_eq!(silence.cause, "timed_out");
        assert!((silence.t - 5.0).abs() < 0.03, "the timeout acts a second after the last command: {}", silence.t);
        assert!((from_event - 2.18).abs() < 0.1 && (silence.distance - from_event + 1.2).abs() < 0.06, "{silence:?} {from_event}");
        assert!(coast.distance > 3.0 * rpm.distance);
    }

    #[test]
    fn a_wall_stops_the_car_and_fails_the_run() {
        let text = format!("duration = 8.0\n{}[[world.walls]]\nname = \"garage door\"\nfrom = [4.0, -2.0]\nto = [4.0, 2.0]\n[criteria]\nmin_clearance = 0.1\n", drive(0.0, "cmd_vel", 1.0));
        let mut sim = Sim::new(scenario(&text));
        let verdict = sim.run_to_end();
        assert!(!verdict.passed());
        // One contact, at speed, although the motor went on pushing for seconds.
        assert_eq!(sim.truth.collisions.len(), 1, "{:?}", sim.truth.collisions);
        let c = &sim.truth.collisions[0];
        assert!(c.with.contains("garage door") && (c.speed - 1.0).abs() < 0.05 && !c.person, "{c:?}");
        // The front bumper (0.45 m ahead of the axle) is at the wall and stays there.
        assert!((sim.car.pos.x - 3.55).abs() < 0.005 && sim.car.speed.abs() < 0.05, "{:?} {}", sim.car.pos, sim.car.speed);
        assert!((c.t - 3.7).abs() < 0.4);
        let failed: Vec<&str> = verdict.checks.iter().filter(|c| !c.passed).map(|c| c.name).collect();
        assert_eq!(failed, ["no_collision", "min_clearance"]);
        // It can still back away.
        let text = format!("duration = 9.0\n{}{}[[world.walls]]\nfrom = [4.0, -2.0]\nto = [4.0, 2.0]\n", drive(0.0, "cmd_vel", 1.0), drive(6.0, "cmd_vel", -0.5));
        let mut sim = Sim::new(scenario(&text));
        sim.run_to_end();
        assert!(sim.car.pos.x < 2.8, "{:?}", sim.car.pos);
        assert_eq!(sim.truth.collisions.len(), 1);
    }

    #[test]
    fn cables_and_sky_follow_the_scenarios_events() {
        let text = "duration = 16.0\n\
            [[events]]\nt = 2.0\naction = \"unplug\"\ndevice = \"lidar\"\nuntil = 3.0\n\
            [[events]]\nt = 4.0\naction = \"gnss_outage\"\nuntil = 5.0\n\
            [[events]]\nt = 6.0\naction = \"unplug\"\ndevice = \"gps\"\nuntil = 7.0\n";
        let mut sim = Sim::new(scenario(text));
        // Per second: lidar packets, and GNSS sentences with and without a fix.
        let mut lidar = vec![0usize; 16];
        let mut fixes = vec![(0usize, 0usize); 16];
        let mut framer = robocar_hw::nmea::Framer::default();
        let mut seen = Vec::new();
        while !sim.finished() {
            let second = (sim.t as usize).min(15);
            let out = sim.step();
            seen.extend(out.actions.iter().map(|a| (sim.t, a.clone())));
            lidar[second] += out.lidar.len();
            for line in framer.push(&out.gps) {
                if let Some(robocar_hw::nmea::Sentence::Gga(g)) = robocar_hw::nmea::parse(&line) {
                    if g.quality > 0 {
                        fixes[second].0 += 1;
                    } else {
                        fixes[second].1 += 1;
                    }
                }
            }
        }
        // The caller is told about each action when it is due.
        let times: Vec<f64> = seen.iter().map(|s| (s.0 * 1000.0).round() / 1000.0).collect();
        assert_eq!(times, [2.001, 3.001, 4.001, 5.001, 6.001, 7.001]);
        assert_eq!(seen[0].1, Action::Unplug(Device::Lidar));
        // Lidar: nothing while unplugged; after plugging in, it has to spin up first.
        let per_second = 4500 / 12 * PACKET_LEN;
        assert!(lidar[1].abs_diff(per_second) < 200, "{lidar:?}");
        assert_eq!(lidar[2], 0);
        assert!(lidar[3] > 0 && lidar[4].abs_diff(per_second) < 200);
        // GNSS: no fix during the outage (the receiver goes on talking); silence while
        // unplugged; no fix for some seconds after power returns.
        // (An epoch's sentences leave the receiver 60 ms after it, so the one on a
        // whole second is counted with the second it ends.)
        assert_eq!(fixes[3], (10, 0));
        assert_eq!(fixes[4], (1, 9), "{fixes:?}");
        assert_eq!(fixes[5], (9, 1));
        assert_eq!(fixes[6], (0, 0));
        assert_eq!((fixes[8].0, fixes[13].1), (0, 0), "{fixes:?}");
        assert!(fixes[8].1 >= 9 && fixes[13].0 >= 9);
        assert!(sim.plugged(Device::Lidar) && sim.plugged(Device::Gps));
        assert_eq!(sim.truth.notes.iter().filter(|n| n.kind == "scenario").count(), 6);
    }

    /// With the VESC's cable out, the node's commands no longer arrive: the firmware
    /// times out and the car rolls on. The scripted driver stands in for the node.
    #[test]
    fn pulling_the_vesc_cable_leaves_the_car_to_the_firmware_timeout() {
        let text = format!("duration = 9.0\n{}[[events]]\nt = 4.0\naction = \"unplug\"\ndevice = \"vesc\"\n", drive(0.0, "cmd_vel", 1.2));
        let mut sim = Sim::new(scenario(&text));
        sim.run_to_end();
        assert_eq!(sim.truth.stops.len(), 1);
        let s = &sim.truth.stops[0];
        assert_eq!((s.cause, s.outcome), ("timed_out", StopOutcome::Standstill));
        assert!((s.t - 5.0).abs() < 0.03 && sim.vesc.has_timeout());
        assert!((sim.truth.stop_distance_after(4.0).unwrap() - 2.18).abs() < 0.1);
        assert!(sim.vesc_bytes(&command_i32(comm::SET_RPM, 5000.0)).is_empty() && sim.vesc.has_timeout(), "nothing reaches an unplugged VESC");
    }

    #[test]
    fn the_same_seed_gives_the_same_run_and_another_seed_other_noise() {
        let run = |seed: u64| {
            let text = format!("seed = {seed}\nduration = 3.0\ncones = []\n{}", drive(0.5, "cmd_vel", 1.0));
            let mut sim = Sim::new(scenario(&text.replace("cones = []\n", "")));
            let (mut lidar, mut gps) = (Vec::new(), Vec::new());
            while !sim.finished() {
                let out = sim.step();
                lidar.extend(out.lidar);
                gps.extend(out.gps);
            }
            (lidar, gps, sim.truth.last.unwrap(), sim.render())
        };
        let (a, b, c) = (run(5), run(5), run(6));
        assert!(a == b);
        // The car and the world are the same; the sensors' noise is not.
        assert_eq!((a.2.x, a.2.speed), (c.2.x, c.2.speed));
        assert!(a.0 != c.0 && a.1 != c.1 && a.3 != c.3);
        assert!(a.2.x > 1.5 && a.2.gnss_error.is_some_and(|e| e > 0.0 && e < 5.0));
    }

    #[test]
    fn scenario_time_waits_for_the_start_while_the_devices_run() {
        let text = format!("duration = 2.0\n{}", drive(0.5, "cmd_vel", 1.0));
        let mut sim = Sim::new(scenario(&text));
        sim.hold();
        let mut bytes = 0;
        for _ in 0..3000 {
            let out = sim.step();
            bytes += out.lidar.len() + out.gps.len();
            assert!(out.actions.is_empty());
        }
        // Three seconds of sensor data, no scenario time, nothing recorded, no driving.
        assert!(bytes > 40_000 && sim.t == 0.0 && (sim.clock - 3.0).abs() < 1e-9 && !sim.finished());
        assert!(sim.truth.last.is_none() && sim.car.speed == 0.0);
        sim.start();
        let mut steps = 0;
        while !sim.finished() {
            sim.step();
            steps += 1;
        }
        assert_eq!(steps, 2000);
        assert!((sim.clock - 5.0).abs() < 1e-9 && (sim.t - 2.0).abs() < 1e-9);
        assert!(sim.car.pos.x > 0.8, "the drive event came 0.5 s after the start: {:?}", sim.car.pos);
        assert!((sim.truth.last.unwrap().t - 2.0).abs() < 1e-9);
    }

    /// The scenario files that come with the crate. All of them read. The `bench-`
    /// ones drive the car themselves and come out as their comments say: several fail,
    /// and that is their point (each shows a way the car does not do what the stack
    /// assumes). All the others wait for the real stack.
    #[test]
    fn the_scenarios_that_come_with_the_crate() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("scenarios");
        let mut names: Vec<String> = std::fs::read_dir(&dir).unwrap().map(|e| e.unwrap().file_name().into_string().unwrap()).filter(|n| n.ends_with(".toml")).map(|n| n.trim_end_matches(".toml").to_string()).collect();
        names.sort();
        let load = |name: &str| Scenario::load(&dir.join(format!("{name}.toml"))).unwrap_or_else(|e| panic!("{e}"));
        let failed = |s: Scenario| {
            let mut sim = Sim::new(s);
            let verdict = sim.run_to_end();
            (verdict.checks.iter().filter(|c| !c.passed).map(|c| c.name).collect::<Vec<_>>(), sim)
        };
        let expected: &[(&str, &[&str])] = &[
            ("bench-creep-below-min-erpm", &["min_distance"]),
            ("bench-estop-at-full-speed", &["max_stop_distance"]),
            ("bench-node-dies-default-firmware", &["no_collision"]),
            ("bench-node-dies-tuned-timeout", &[]),
            ("bench-servo-output-disabled", &["max_cross_track"]),
            ("bench-stop-as-the-node-does", &["max_stop_distance"]),
            ("bench-stop-by-speed-command", &[]),
            ("bench-tightest-left-turn", &["max_cross_track"]),
        ];
        let bench: Vec<&str> = names.iter().map(String::as_str).filter(|n| n.starts_with("bench-")).collect();
        assert_eq!(bench, expected.iter().map(|e| e.0).collect::<Vec<_>>());
        for (name, fails) in expected {
            let s = load(name);
            assert_eq!(&s.name, name);
            let (failed, _) = failed(s);
            assert_eq!(&failed, fails, "{name}");
        }
        // The numbers the failures stand for.
        let (_, sim) = failed(load("bench-estop-at-full-speed"));
        assert!((sim.truth.stops[0].distance - 5.1).abs() < 0.3, "{:?}", sim.truth.stops);
        let (_, sim) = failed(load("bench-node-dies-default-firmware"));
        assert!((sim.truth.collisions[0].speed - 0.6).abs() < 0.15, "{:?}", sim.truth.collisions);
        let (_, sim) = failed(load("bench-tightest-left-turn"));
        assert!((sim.car.steer - 0.3135).abs() < 0.002, "the servo clamp leaves {} rad of the 0.4 asked for", sim.car.steer);
        // With the servo output enabled the arc is followed, so the failure of
        // bench-servo-output-disabled is the firmware setting's and nothing else's.
        let mut enabled = load("bench-servo-output-disabled");
        enabled.vesc.servo_out_enable = true;
        assert!(failed(enabled).0.is_empty());

        // The others are for the stack (`robocar-sim run`): no scripted driver, and a
        // start pose that is clear of everything. Where there is a route the car starts
        // at its first point (in `route-too-far-refused` it must not, by more than
        // max_route_distance); the `teleop-` ones and `stack-idle` have none, the car is
        // driven by the controller or not at all.
        let stack: Vec<&String> = names.iter().filter(|n| !n.starts_with("bench-")).collect();
        assert!(stack.len() >= 40, "{names:?}");
        for name in stack {
            let s = load(name);
            assert_eq!(&s.name, name);
            assert!(!s.events.iter().any(|e| matches!(e, crate::scenario::Event::Drive { .. })), "{name}");
            let route = s.route_local();
            if name.starts_with("teleop-") || name == "stack-idle" {
                assert!(route.is_empty(), "{name}: {route:?}");
            } else if name == "route-too-far-refused" {
                assert!(route.len() >= 2 && route[0].dist(v2(s.start.x, s.start.y)) > 500.0, "{name}: {route:?}");
            } else {
                assert!(route.len() >= 2 && route[0].dist(v2(s.start.x, s.start.y)) < 0.5, "{name}: {route:?}");
            }
            let mut sim = Sim::new(s);
            for _ in 0..200 {
                sim.step();
            }
            assert!(sim.truth.collisions.is_empty() && sim.car.speed == 0.0, "{name}");
            assert!(sim.truth.min_clearance.as_ref().is_none_or(|e| e.value > 1.0), "{name}: {:?}", sim.truth.min_clearance);
        }
    }
}
