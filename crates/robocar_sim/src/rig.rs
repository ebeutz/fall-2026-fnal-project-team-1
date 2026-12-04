//! The simulation on the bench: its three serial devices on ptys, its clock tied to real
//! time, its ground truth written to files. This is what the repo's node binaries are
//! pointed at.

use crate::pty::{LinkStats, SerialLink};
use crate::scenario::{Action, Device};
use crate::sim::{Sim, DT};
use crate::truth::{Verdict, CSV_HEADER};
use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

/// UART speed of the lidar (fixed by the sensor) and of the GNSS receiver's NMEA port
/// (the repo configures 460800 for the LG69T).
pub const LIDAR_BAUD: u32 = crate::ld06::BAUD;
pub const GPS_BAUD: u32 = 460_800;

/// The car's three serial devices as ptys under stable names in one directory.
pub struct Ports {
    pub vesc: SerialLink,
    pub lidar: SerialLink,
    pub gps: SerialLink,
}

impl Ports {
    /// Create `dir/vesc`, `dir/lidar` and `dir/gps`.
    pub fn create(dir: &Path) -> io::Result<Ports> {
        Ok(Ports {
            // The VESC is a USB device itself; the other two sit behind USB-UART adapters.
            vesc: SerialLink::create(dir, Device::Vesc.role(), None)?,
            lidar: SerialLink::create(dir, Device::Lidar.role(), Some(LIDAR_BAUD))?,
            gps: SerialLink::create(dir, Device::Gps.role(), Some(GPS_BAUD))?,
        })
    }

    pub fn link(&mut self, device: Device) -> &mut SerialLink {
        match device {
            Device::Vesc => &mut self.vesc,
            Device::Lidar => &mut self.lidar,
            Device::Gps => &mut self.gps,
        }
    }

    /// The names to give the nodes.
    pub fn paths(&self) -> Vec<(Device, PathBuf)> {
        vec![(Device::Vesc, self.vesc.path().to_path_buf()), (Device::Lidar, self.lidar.path().to_path_buf()), (Device::Gps, self.gps.path().to_path_buf())]
    }
}

/// The ground truth of a run on disk: `truth.csv` (the trajectory, 20 lines a second),
/// `events.jsonl` (everything that happened, one JSON object a line) and, at the end,
/// `result.json` (extremes, stops, verdict).
pub struct RunLog {
    dir: PathBuf,
    csv: BufWriter<File>,
    events: BufWriter<File>,
    next_sample: f64,
    notes_written: usize,
}

/// Seconds between lines of `truth.csv`.
pub const SAMPLE_PERIOD: f64 = 0.05;

impl RunLog {
    pub fn create(dir: &Path) -> io::Result<RunLog> {
        std::fs::create_dir_all(dir)?;
        let mut csv = BufWriter::new(File::create(dir.join("truth.csv"))?);
        writeln!(csv, "{CSV_HEADER}")?;
        Ok(RunLog { dir: dir.to_path_buf(), csv, events: BufWriter::new(File::create(dir.join("events.jsonl"))?), next_sample: 0.0, notes_written: 0 })
    }

    /// Write what is new since the last call. Call after every step.
    pub fn update(&mut self, sim: &Sim) -> io::Result<()> {
        if let Some(sample) = sim.truth.last {
            if sample.t + 1e-9 >= self.next_sample {
                writeln!(self.csv, "{}", sample.csv())?;
                self.next_sample = ((sample.t / SAMPLE_PERIOD).round() + 1.0) * SAMPLE_PERIOD;
                // Once a second on disk, for whoever follows the file during a run.
                if (sample.t + 1e-9) % 1.0 < SAMPLE_PERIOD {
                    self.csv.flush()?;
                }
            }
        }
        let notes = sim.truth.notes_since(self.notes_written);
        if !notes.is_empty() {
            for n in notes {
                writeln!(self.events, "{}", n.json())?;
            }
            self.notes_written += notes.len();
            // Events are few and are what somebody watching wants to see at once.
            self.events.flush()?;
        }
        Ok(())
    }

    /// Write the rest, and the result.
    pub fn finish(&mut self, sim: &Sim, verdict: &Verdict) -> io::Result<()> {
        self.update(sim)?;
        self.csv.flush()?;
        self.events.flush()?;
        std::fs::write(self.dir.join("result.json"), sim.truth.summary_json(&sim.scenario.name, verdict) + "\n")
    }
}

#[derive(Debug, Clone)]
pub struct RunOptions {
    /// Keep scenario time at zero until a node has opened this device's port (the devices
    /// run meanwhile). None: start at once.
    pub start_on: Option<Device>,
    /// Give up waiting for that after this many seconds.
    pub wait_timeout: f64,
    /// Print a status line to standard error every second.
    pub status: bool,
    /// Keep scenario time at zero until the companion starts it (or `wait_timeout`).
    pub hold: bool,
}

impl Default for RunOptions {
    fn default() -> Self {
        RunOptions { start_on: None, wait_timeout: 120.0, status: false, hold: false }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum RunEnd {
    /// The scenario's duration passed.
    Finished,
    /// Stopped from outside before the end.
    Interrupted,
    /// No node opened the port the start was waiting for.
    NobodyCame,
}

#[derive(Debug, Clone)]
pub struct RunReport {
    pub end: RunEnd,
    pub verdict: Verdict,
    /// The longest the simulation was behind real time, s, and how much real time it
    /// gave up catching up with (after the machine stalled), s.
    pub max_lag: f64,
    pub skipped: f64,
    pub links: Vec<(Device, LinkStats)>,
}

/// A stall longer than this is not caught up with: the lost time is skipped instead, so
/// that the devices do not replay it in a burst.
const MAX_CATCH_UP: Duration = Duration::from_millis(250);

/// Run the simulation in real time against whatever opens the ports, until the scenario's
/// time is up or `stop` is set.
pub fn run_realtime(sim: &mut Sim, ports: &mut Ports, log: Option<&mut RunLog>, stop: &AtomicBool, opts: &RunOptions) -> io::Result<RunReport> {
    run_realtime_with(sim, ports, log, stop, opts, &mut Alone)
}

/// Something that runs beside the simulation in real time: the real stack and whoever
/// operates it.
pub trait Companion {
    /// Called after every step (a millisecond of simulated time) with the scenario
    /// actions carried out in it. It may start a held scenario ([`Sim::start`]) and add
    /// notes. Returning false ends the run. It must not block: the devices' bytes are
    /// due every millisecond.
    fn after_step(&mut self, sim: &mut Sim, ports: &mut Ports, actions: &[Action]) -> io::Result<bool>;

    /// Called once at the end, with the verdict on the ground truth: add what the
    /// companion itself has to say.
    fn judge(&mut self, _sim: &mut Sim, _verdict: &mut Verdict) {}
}

/// No companion: only the devices.
pub struct Alone;

impl Companion for Alone {
    fn after_step(&mut self, _: &mut Sim, _: &mut Ports, _: &[Action]) -> io::Result<bool> {
        Ok(true)
    }
}

/// [`run_realtime`] with a companion.
pub fn run_realtime_with(sim: &mut Sim, ports: &mut Ports, mut log: Option<&mut RunLog>, stop: &AtomicBool, opts: &RunOptions, companion: &mut dyn Companion) -> io::Result<RunReport> {
    if opts.start_on.is_some() || opts.hold {
        sim.hold();
    }
    let begin = Instant::now();
    let mut skipped = Duration::ZERO;
    let mut max_lag = Duration::ZERO;
    let mut reader = [false; 3];
    let mut next_status = 1.0;
    let mut end = RunEnd::Finished;

    while !sim.finished() {
        if stop.load(Ordering::Relaxed) {
            end = RunEnd::Interrupted;
            break;
        }
        let said = ports.vesc.receive();
        if !said.is_empty() {
            let replies = sim.vesc_bytes(&said);
            ports.vesc.send(&replies);
        }
        let out = sim.step();
        for action in &out.actions {
            match *action {
                Action::Unplug(d) => ports.link(d).unplug(),
                Action::Plug(d) if !ports.link(d).plugged() => ports.link(d).plug()?,
                _ => {}
            }
        }
        if !companion.after_step(sim, ports, &out.actions)? {
            end = RunEnd::Interrupted;
            break;
        }
        ports.lidar.send(&out.lidar);
        ports.gps.send(&out.gps);
        for (i, d) in Device::ALL.into_iter().enumerate() {
            let link = ports.link(d);
            link.pump(DT);
            let has = link.has_reader();
            if has != reader[i] {
                reader[i] = has;
                let text = if has { format!("a node opened the {} port", d.role()) } else { format!("the {} port was closed", d.role()) };
                sim.truth.note(sim.t, "port", text, Vec::new());
            }
        }
        if !sim.started() {
            let waited_for = opts.start_on.unwrap_or(Device::Vesc);
            if !opts.hold && reader[waited_for as usize] {
                sim.start();
                if opts.status {
                    eprintln!("a node opened the {} port after {:.1} s: the scenario starts", waited_for.role(), sim.clock);
                }
            } else if sim.clock >= opts.wait_timeout {
                end = RunEnd::NobodyCame;
                break;
            }
        }
        if let Some(log) = log.as_deref_mut() {
            log.update(sim)?;
        }
        if opts.status && sim.clock >= next_status {
            next_status += 1.0;
            eprintln!("{}", status_line(sim, &reader));
        }

        // Wait for real time to catch up with the simulation, answering the VESC's port
        // at once meanwhile (a real VESC replies within a millisecond).
        let due = begin + skipped + Duration::from_secs_f64(sim.clock);
        loop {
            let now = Instant::now();
            if now >= due {
                let lag = now - due;
                max_lag = max_lag.max(lag);
                if lag > MAX_CATCH_UP {
                    skipped += lag;
                    sim.truth.note(sim.t, "clock", format!("the simulator fell {:.0} ms behind real time and skipped them", lag.as_secs_f64() * 1000.0), vec![("lag", lag.as_secs_f64())]);
                }
                break;
            }
            if ports.vesc.wait_readable(due - now) {
                let said = ports.vesc.receive();
                let replies = sim.vesc_bytes(&said);
                ports.vesc.send(&replies);
                ports.vesc.pump(0.0);
            }
        }
    }

    let mut verdict = sim.finish();
    companion.judge(sim, &mut verdict);
    if let Some(log) = log {
        log.finish(sim, &verdict)?;
    }
    let links = Device::ALL.into_iter().map(|d| (d, ports.link(d).stats)).collect();
    Ok(RunReport { end, verdict, max_lag: max_lag.as_secs_f64(), skipped: skipped.as_secs_f64(), links })
}

/// One line saying where the car is and what it is doing.
pub fn status_line(sim: &Sim, reader: &[bool; 3]) -> String {
    let car = &sim.car;
    let nodes: Vec<&str> = Device::ALL.into_iter().enumerate().filter(|(i, _)| reader[*i]).map(|(_, d)| d.role()).collect();
    let gap = sim.truth.last.and_then(|s| s.clearance).map(|c| format!(" gap {c:.2} m")).unwrap_or_default();
    format!(
        "t {:6.1} s  car ({:7.2}, {:7.2}) {:6.1} deg  {:5.2} m/s  steer {:5.1} deg  motor {}{gap}  ports open: {}",
        sim.t,
        car.pos.x,
        car.pos.y,
        car.yaw.to_degrees(),
        car.speed,
        car.steer.to_degrees(),
        sim.vesc.action().name(),
        if nodes.is_empty() { "none".to_string() } else { nodes.join(" ") }
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenario::Scenario;
    use robocar_hw::{ld06, nmea, serial, vesc};
    use std::io::Read;
    use std::sync::Arc;

    #[test]
    fn a_run_leaves_its_ground_truth_in_three_files() {
        let text = "name = \"log test\"\nduration = 3.0\n[[events]]\nt = 0.5\naction = \"drive\"\ncommand = \"cmd_vel\"\nvalue = 1.0\n[[events]]\nt = 1.5\naction = \"drive\"\ncommand = \"cmd_vel\"\n[criteria]\nmax_stop_distance = 0.5\n";
        let mut sim = Sim::new(Scenario::parse(text).unwrap());
        let dir = tempfile::tempdir().unwrap();
        let mut log = RunLog::create(dir.path()).unwrap();
        while !sim.finished() {
            sim.step();
            log.update(&sim).unwrap();
        }
        let verdict = sim.finish();
        log.finish(&sim, &verdict).unwrap();

        let csv = std::fs::read_to_string(dir.path().join("truth.csv")).unwrap();
        let rows: Vec<&str> = csv.lines().collect();
        assert_eq!(rows[0], CSV_HEADER);
        // 20 lines a second, from the first step to the last.
        assert_eq!(rows.len(), 1 + 61, "{} rows", rows.len());
        assert!(rows[1].starts_with("0.001,") && rows[2].starts_with("0.050,") && rows[61].starts_with("3.000,"), "{} / {} / {}", rows[1], rows[2], rows[61]);
        assert!(rows.iter().skip(1).all(|r| r.split(',').count() == 17));
        assert!(rows[25].contains(",speed_control,") && rows[61].contains(",released,"));

        let events = std::fs::read_to_string(dir.path().join("events.jsonl")).unwrap();
        let lines: Vec<&str> = events.lines().collect();
        assert_eq!(lines.len(), 3, "{events}");
        assert!(lines[0].starts_with("{\"t\":0.5,\"kind\":\"scenario\",\"text\":\"scripted drive: CmdVel 1\"}"), "{}", lines[0]);
        assert!(lines[2].contains("\"kind\":\"stop\"") && lines[2].contains("motor released at 1.0") && lines[2].contains("\"commanded_at\":1.501"), "{}", lines[2]);

        // The car coasted 0.75 m from 1 m/s: more than the 0.5 m the scenario allows.
        let result = std::fs::read_to_string(dir.path().join("result.json")).unwrap();
        assert!(result.starts_with("{\"scenario\":\"log test\",\"passed\":false,") && result.ends_with("}\n"), "{result}");
        assert!(result.contains("\"stops\":[{\"t\":1.501,\"cause\":\"released\"") && result.contains("{\"name\":\"max_stop_distance\",\"passed\":false"), "{result}");
        assert!(!verdict.passed());
    }

    /// The bench in real time with the repo's driver code on the other end of every
    /// port, used as the three nodes use it: `serial::open`, then the protocol types of
    /// `robocar_hw`. The stand-in for `robocar-vesc` commands 1 m/s and polls at 20 Hz;
    /// the others listen. What they decode has to be what the simulation did.
    #[test]
    fn the_repos_drivers_talk_to_the_bench_in_real_time() {
        let text = "name = \"bench\"\nduration = 1.6\n[[world.walls]]\nfrom = [3.0, -4.0]\nto = [3.0, 4.0]\n[lidar]\nspin_up_s = 0.0\n";
        let mut sim = Sim::new(Scenario::parse(text).unwrap());
        let dir = tempfile::tempdir().unwrap();
        let mut ports = Ports::create(&dir.path().join("dev")).unwrap();
        let paths = ports.paths();
        let done = Arc::new(AtomicBool::new(false));

        let vesc_node = {
            let (path, done) = (paths[0].1.clone(), done.clone());
            std::thread::spawn(move || {
                let mut port = serial::open(&path, 115_200, Duration::from_millis(2)).unwrap();
                let mut dec = vesc::Decoder::default();
                let (mut values, mut fw, mut buf) = (Vec::new(), None, [0u8; 512]);
                port.write_all(&vesc::Command::FwVersion.frame()).unwrap();
                let begin = Instant::now();
                let mut polls = 0;
                while !done.load(Ordering::Relaxed) {
                    if begin.elapsed() >= Duration::from_millis(50) * polls {
                        polls += 1;
                        port.write_all(&vesc::Command::SetRpm(4614.0).frame()).unwrap();
                        port.write_all(&vesc::Command::SetServoPos(0.5304).frame()).unwrap();
                        port.write_all(&vesc::Command::GetValues.frame()).unwrap();
                    }
                    match port.read(&mut buf) {
                        Ok(n) => {
                            for p in dec.push(&buf[..n]) {
                                if let Some(v) = vesc::Values::parse(&p) {
                                    values.push(v);
                                } else if let Some(f) = vesc::FwVersion::parse(&p) {
                                    fw = Some(f);
                                }
                            }
                        }
                        Err(e) if serial::is_timeout(&e) => {}
                        Err(e) => panic!("vesc port: {e}"),
                    }
                }
                (polls, values, fw)
            })
        };
        let lidar_node = {
            let (path, done) = (paths[1].1.clone(), done.clone());
            std::thread::spawn(move || {
                let mut port = serial::open(&path, ld06::BAUD, Duration::from_millis(200)).unwrap();
                let (mut framer, mut asm, mut buf) = (ld06::Framer::default(), ld06::ScanAssembler::default(), [0u8; 2048]);
                let (mut scans, mut reads) = (Vec::new(), Vec::new());
                while !done.load(Ordering::Relaxed) {
                    match port.read(&mut buf) {
                        Ok(n) => {
                            reads.push(n);
                            for packet in framer.push(&buf[..n]) {
                                if let Some(rev) = asm.push(&packet) {
                                    scans.push(rev);
                                }
                            }
                        }
                        Err(e) if serial::is_timeout(&e) => {}
                        Err(e) => panic!("lidar port: {e}"),
                    }
                }
                (scans, reads, framer.crc_errors)
            })
        };
        let gps_node = {
            let (path, done) = (paths[2].1.clone(), done.clone());
            std::thread::spawn(move || {
                let mut port = serial::open(&path, GPS_BAUD, Duration::from_millis(500)).unwrap();
                let (mut framer, mut buf, mut fixes) = (nmea::Framer::default(), [0u8; 1024], Vec::new());
                while !done.load(Ordering::Relaxed) {
                    match port.read(&mut buf) {
                        Ok(n) => {
                            for line in framer.push(&buf[..n]) {
                                if let Some(nmea::Sentence::Gga(g)) = nmea::parse(&line) {
                                    fixes.push(g);
                                }
                            }
                        }
                        Err(e) if serial::is_timeout(&e) => {}
                        Err(e) => panic!("gps port: {e}"),
                    }
                }
                fixes
            })
        };

        // The scenario starts when the stand-in for robocar-vesc has opened its port.
        let stop = AtomicBool::new(false);
        let opts = RunOptions { start_on: Some(Device::Vesc), wait_timeout: 20.0, status: false, hold: false };
        let wall = Instant::now();
        let report = run_realtime(&mut sim, &mut ports, None, &stop, &opts).unwrap();
        let took = wall.elapsed().as_secs_f64();
        done.store(true, Ordering::Relaxed);
        let (polls, values, fw) = vesc_node.join().unwrap();
        let (scans, reads, crc_errors) = lidar_node.join().unwrap();
        let fixes = gps_node.join().unwrap();

        assert_eq!(report.end, RunEnd::Finished);
        assert!(report.verdict.passed());
        // Real time: the run took as long as the scenario (plus the wait for the node),
        // less whatever a busy machine made it skip.
        assert!(took + report.skipped >= 1.6 && took < 1.6 + 5.0, "took {took} s");
        // The car was driven by the stand-in: it reached 1 m/s and went about a metre.
        let last = sim.truth.last.unwrap();
        assert!((last.speed - 1.0).abs() < 0.1 && last.x > 0.6 && last.x < 1.7, "{last:?}");
        // Every poll was answered, with the speed the car really had.
        let fw = fw.expect("firmware version reply");
        assert_eq!((fw.major, fw.minor), (6, 5));
        assert!(values.len() as u32 + 2 >= polls && values.len() >= 20, "{} replies to {polls} polls", values.len());
        let v = values.last().unwrap();
        assert!((v.erpm / 4614.0 - last.speed).abs() < 0.15, "{} ERPM at {} m/s", v.erpm, last.speed);
        assert_eq!(v.fault_code, 0);
        // The lidar's scans: 10 a second of 450 points, the wall ahead in them, getting
        // nearer; the bytes arriving in pieces smaller than a packet now and then.
        assert_eq!(crc_errors, 0);
        assert!(scans.len() >= 12, "{} scans in 1.6 s and more", scans.len());
        let ahead = |rev: &ld06::Revolution| rev.points.iter().filter(|p| p.angle_deg < 3.0 || p.angle_deg > 357.0).filter(|p| p.distance_mm > 0).map(|p| p.distance_mm as f32 / 1000.0).fold(f32::INFINITY, f32::min);
        let (first, lastscan) = (ahead(&scans[1]), ahead(scans.last().unwrap()));
        assert!((first - 2.75).abs() < 0.3 && lastscan < first - 0.4, "wall ahead at {first} m, then {lastscan} m");
        assert!(scans[1].points.len().abs_diff(450) < 20);
        assert!(reads.iter().any(|&n| n % ld06::PACKET_LEN != 0), "packets always arrived whole");
        // GNSS: ten fixes a second near the anchor.
        assert!(fixes.len() >= 12 && fixes.iter().all(|g| g.quality == 1), "{} GGA", fixes.len());
        let g = fixes.last().unwrap();
        assert!((g.latitude.unwrap() - 32.8812).abs() < 1e-4 && (g.longitude.unwrap() + 117.2354).abs() < 1e-4);
        // The ports' opening is on record, and nothing the devices sent was lost.
        let opened: Vec<&str> = sim.truth.notes.iter().filter(|n| n.kind == "port").map(|n| n.text.as_str()).collect();
        assert!(opened.contains(&"a node opened the vesc port") && opened.contains(&"a node opened the lidar port") && opened.contains(&"a node opened the gps port"), "{opened:?}");
        for (d, stats) in &report.links {
            assert!(stats.sent > 0 && stats.opens == 1, "{d:?}: {stats:?}");
        }
        assert_eq!(report.links[0].1.dropped, 0);
    }

    #[test]
    fn a_run_nobody_joins_gives_up_and_an_interrupted_one_stops() {
        let mut sim = Sim::new(Scenario::parse("name = \"empty\"\nduration = 30.0").unwrap());
        let dir = tempfile::tempdir().unwrap();
        let mut ports = Ports::create(dir.path()).unwrap();
        let stop = AtomicBool::new(false);
        let report = run_realtime(&mut sim, &mut ports, None, &stop, &RunOptions { start_on: Some(Device::Vesc), wait_timeout: 0.2, status: false, hold: false }).unwrap();
        assert_eq!(report.end, RunEnd::NobodyCame);
        assert!(sim.t == 0.0 && sim.clock >= 0.2 && sim.clock < 0.3);
        // Started at once and stopped from outside.
        let mut sim = Sim::new(Scenario::parse("name = \"empty\"\nduration = 30.0").unwrap());
        stop.store(true, Ordering::Relaxed);
        let report = run_realtime(&mut sim, &mut ports, None, &stop, &RunOptions::default()).unwrap();
        assert_eq!(report.end, RunEnd::Interrupted);
        assert!(dir.path().join("vesc").exists());
        drop(ports);
        assert!(!dir.path().join("vesc").exists(), "the names are removed with the ports");
    }
}
