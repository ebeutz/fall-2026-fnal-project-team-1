//! `robocar-sim`: the simulated car and its devices, from the command line.

use robocar_sim::rig::{run_realtime, Ports, RunEnd, RunLog, RunOptions};
use robocar_sim::scenario::{pin_devices, Device, Event, Scenario};
use robocar_sim::track::TrackShape;
use robocar_sim::sim::Sim;
use robocar_sim::truth::{StopOutcome, Truth, Verdict};
use std::collections::BTreeMap;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};

const USAGE: &str = "\
robocar-sim: a simulated car whose devices the real robocar nodes can talk to

USAGE
  robocar-sim run      --scenario <file> [--run-dir <dir>] [--config <robocar.toml>]
                       [--detector oracle|model|none] [--seed <n>] [--bin-dir <dir>]
                       [--model <file.onnx>] [--person-photo <picture>] [--web-port <n>]
                       [--line detector|oracle] [--quiet]
      Run the scenario against the real stack: start robocar-bringup (found through
      PATH, or in --bin-dir) with the repo's configuration, the devices emulated on
      pseudo-terminals and the camera's two image topics published in robocar-oakd's
      place (the track's yellow line painted in them); wait until the stack is ready;
      then act as the operator (the website's HTTP API, a controller behind robocar-joy)
      as the scenario says, pressing Start at once if the scenario has a track and no
      website events of its own, and judge what the car did. Needs a build with the
      `ros` feature, in the same container as the nodes.
      The run directory gets everything `devices` writes and bringup.log (all nodes),
      stack.csv (nav/status, track/line, safety/status and cmd_vel over time),
      stack.json, overrides.txt (every difference from the shipped configuration) and
      summary.tsv.
      --line says who finds the line: `detector` (default) is robocar-detector's own
      line finder on the drawn images; `oracle` turns it off and publishes what an ideal
      finder would see, to test the navigator alone.
      --detector says who finds people: `oracle` (default) runs robocar-detector without
      its model and adds the people the camera would see to `detections`; `none` leaves
      the model off and adds nothing; `model` runs the real model. That needs a Vulkan
      device (without a GPU: Mesa's lavapipe, which the run asks for with YVK_CPU=1
      YVK_UBO=0 unless YVK_CPU is set already) and --person-photo, a picture to draw
      people with: a JPEG or PNG showing one person from head to feet, or
      <file>#left,top,right,bottom to use that rectangle of it.

  robocar-sim matrix   --out <dir> [--seeds <n>,<n>...] [--detector ...] [--only <text>]
                       [options of `run`] <scenario file>...
      `run` for each scenario, each of its detectors and each seed ([stack] in the
      scenario file, or --seeds), one after the other; each run in a directory of its
      own under --out, and one line per run in <out>/matrix.tsv. Runs with the real
      model and people are skipped without --person-photo, and so are scenarios with a
      scripted driver (those are for `simulate`). A run counts as KNOWN, and not against
      the matrix, when exactly the criteria fail that its scenario file lists as
      known_failures. scripts/sim-matrix.sh builds everything and runs this in a
      container.

  robocar-sim devices  --scenario <file> [--run-dir <dir>] [--config <robocar.toml>]
                       [--start-on vesc|lidar|now] [--wait <seconds>] [--quiet]
      Run the scenario in real time with the VESC and the LD06 lidar emulated on
      pseudo-terminals. Prints the port names and writes, into the run directory:
      dev/vesc, dev/lidar (the ports), robocar.toml (the repo's configuration with those
      two ports pinned; from --config, or ./config/robocar.toml),
      ports.env, and the ground truth: truth.csv, events.jsonl, result.json.
      Scenario time starts when a node opens the VESC port (--start-on to change that).
      Start the nodes with ROBOCAR_CONFIG=<run-dir>/robocar.toml.

  robocar-sim simulate --scenario <file> [--run-dir <dir>]
      Run the scenario as fast as possible with nothing on the ports: only its own
      events act, its scripted driver included. Deterministic; for scenarios that
      need no node.

  robocar-sim render   --scenario <file> --out <dir> [--at <t>[,<t>...]] [--ideal-depth]
                       [--person-photo <picture>]
      Write what the OAK-D sees at the given scenario times (default 0): the colour
      image (PNG, PPM) and the depth image (16-bit PGM in millimetres, and a PNG to
      look at).

  robocar-sim check    <file>...
      Read scenario files and say what is in them, or what is wrong with them.

EXIT STATUS
  0   the run met the scenario's criteria, or failed exactly those its scenario file
      lists as known_failures (matrix: every run)
  1   it did not, or a scenario is invalid
  2   wrong usage or a set-up error
  3   no node opened the port in time, or the stack did not become ready
  130 interrupted

A scenario is a TOML file: see crates/robocar_sim/scenarios/ and the comments in them.
";

static STOP: AtomicBool = AtomicBool::new(false);

extern "C" fn on_signal(_: libc::c_int) {
    STOP.store(true, Ordering::Relaxed);
}

struct Opts {
    values: BTreeMap<String, String>,
    flags: Vec<String>,
    rest: Vec<String>,
}

impl Opts {
    fn parse(args: &[String], with_value: &[&str], flags: &[&str]) -> Result<Opts, String> {
        let mut out = Opts { values: BTreeMap::new(), flags: Vec::new(), rest: Vec::new() };
        let mut it = args.iter();
        while let Some(arg) = it.next() {
            let Some(name) = arg.strip_prefix("--") else {
                out.rest.push(arg.clone());
                continue;
            };
            let (name, inline) = match name.split_once('=') {
                Some((n, v)) => (n, Some(v.to_string())),
                None => (name, None),
            };
            if with_value.contains(&name) {
                let value = match inline {
                    Some(v) => v,
                    None => it.next().cloned().ok_or_else(|| format!("--{name} needs a value"))?,
                };
                out.values.insert(name.to_string(), value);
            } else if flags.contains(&name) && inline.is_none() {
                out.flags.push(name.to_string());
            } else {
                return Err(format!("unknown option --{name}"));
            }
        }
        Ok(out)
    }

    fn value(&self, name: &str) -> Option<&str> {
        self.values.get(name).map(String::as_str)
    }

    fn flag(&self, name: &str) -> bool {
        self.flags.iter().any(|f| f == name)
    }

    fn scenario(&self) -> Result<Scenario, String> {
        if !self.rest.is_empty() {
            return Err(format!("unexpected argument '{}'", self.rest[0]));
        }
        Scenario::load(Path::new(self.value("scenario").ok_or("--scenario <file> is required")?))
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let result = match args.first().map(String::as_str) {
        Some("devices") => devices(&args[1..]),
        Some("run") => run(&args[1..]),
        Some("matrix") => matrix(&args[1..]),
        Some("simulate") => simulate(&args[1..]),
        Some("render") => render(&args[1..]),
        Some("check") => check(&args[1..]),
        Some("help" | "--help" | "-h") | None => {
            print!("{USAGE}");
            return ExitCode::SUCCESS;
        }
        Some(other) => Err(format!("unknown command '{other}'")),
    };
    match result {
        Ok(code) => ExitCode::from(code),
        Err(message) => {
            eprintln!("robocar-sim: {message}\n(robocar-sim help shows the usage)");
            ExitCode::from(2)
        }
    }
}

/// Does the scenario drive the car itself, or does it wait for the stack to?
fn drives_itself(s: &Scenario) -> bool {
    s.events.iter().any(|e| matches!(e, Event::Drive { .. }))
}

fn describe(s: &Scenario) -> String {
    let w = &s.world;
    let mut parts = vec![format!("{} s", s.duration)];
    if let Some(t) = &s.track {
        if let Ok(track) = robocar_sim::track::Track::build(t) {
            let shape = match t.shape {
                TrackShape::Straight => "straight",
                TrackShape::Oval => "oval",
                TrackShape::FigureEight => "figure-eight",
                TrackShape::Bends => "bends",
                TrackShape::Points => "drawn",
            };
            parts.push(format!("a {shape} track of {:.1} m ({})", track.length(), if track.closed { "closed" } else { "open" }));
        }
    }
    let mut count = |n: usize, one: &str, many: &str| {
        if n > 0 {
            parts.push(format!("{n} {}", if n == 1 { one } else { many }));
        }
    };
    count(w.walls.len(), "wall", "walls");
    count(w.cones.len(), "cone", "cones");
    count(w.obstacles.len(), "obstacle", "obstacles");
    count(w.persons.len(), "person", "persons");
    count(w.drops.len(), "drop-off", "drop-offs");
    count(w.patches.len(), "floor patch", "floor patches");
    count(w.light.len(), "light keyframe", "light keyframes");
    count(w.light_patches.len(), "shadow or glare", "shadows or glare");
    count(s.events.len(), "event", "events");
    parts.push(if drives_itself(s) { "scripted driver".into() } else { "driven by the stack".into() });
    parts.join(", ")
}

fn check(args: &[String]) -> Result<u8, String> {
    let opts = Opts::parse(args, &[], &[])?;
    if opts.rest.is_empty() {
        return Err("check needs at least one scenario file".into());
    }
    let mut bad = 0;
    for file in &opts.rest {
        match Scenario::load(Path::new(file)) {
            Ok(s) => println!("ok    {file}: {} ({})", s.name, describe(&s)),
            Err(e) => {
                bad += 1;
                println!("ERROR {e}");
            }
        }
    }
    Ok(if bad == 0 { 0 } else { 1 })
}

/// The outcome of a run, for a person to read.
fn report(sim: &Sim, verdict: &Verdict, note: &str) -> String {
    let truth: &Truth = &sim.truth;
    let mut out = String::new();
    let mut line = |label: &str, text: String| out.push_str(&format!("{label:<10}{text}\n"));
    let description = if sim.scenario.description.is_empty() { String::new() } else { format!(": {}", sim.scenario.description.trim()) };
    line("scenario", format!("{}{description}", sim.scenario.name));
    line("time", format!("{:.2} s of {} s{note}", sim.t, sim.scenario.duration));
    match truth.last {
        Some(s) => line("car", format!("drove {:.2} m, fastest {:.2} m/s; ended at ({:.2}, {:.2}) heading {:.1} deg at {:.2} m/s", s.odometer, truth.max_speed.value, s.x, s.y, s.yaw.to_degrees(), s.speed)),
        None => line("car", "nothing recorded: the scenario never started".into()),
    }
    for s in &truth.stops {
        let outcome = match s.outcome {
            StopOutcome::Standstill => "stood",
            StopOutcome::Resumed => "driven again",
            StopOutcome::Unfinished => "still moving at the end",
        };
        line("stop", format!("motor {} at {:.2} s from {:.2} m/s: {outcome} after {:.2} m and {:.2} s", s.cause, s.t, s.speed, s.distance, s.duration));
    }
    if let Some(e) = &truth.min_clearance {
        line("gap", format!("nearest to a wall or obstacle: {:.2} m ({} at {:.2} s)", e.value, e.what, e.t));
    }
    if let Some(e) = &truth.min_person {
        line("gap", format!("nearest to a person: {:.2} m ({} at {:.2} s)", e.value, e.what, e.t));
    }
    if let Some(e) = &truth.min_edge {
        line("gap", format!("nearest a wheel came to a drop: {:.2} m ({} at {:.2} s)", e.value, e.what, e.t));
    }
    if let Some(e) = &truth.max_cross_track {
        let laps = truth.lap_times();
        let laps = if laps.is_empty() { "no lap".to_string() } else { format!("laps {}", laps.iter().map(|l| format!("{l:.1} s")).collect::<Vec<_>>().join(", ")) };
        line("line", format!("farthest from it {:.3} m (at {:.2} s), root mean square {:.3} m; {:.1} m along it; {laps}", e.value, e.t, truth.rms_cross_track().unwrap_or(f64::NAN), truth.progress.travelled()));
    }
    for c in &truth.collisions {
        line("contact", format!("{} at {:.2} s, {:.2} m/s", c.with, c.t, c.speed));
    }
    for c in &verdict.checks {
        line(if c.passed { "  pass" } else { "  FAIL" }, format!("{}: {}", c.name, c.detail));
    }
    line("result", if verdict.passed() { "PASS".into() } else { "FAIL".into() });
    out
}

fn simulate(args: &[String]) -> Result<u8, String> {
    let opts = Opts::parse(args, &["scenario", "run-dir"], &[])?;
    let scenario = opts.scenario()?;
    let alone = drives_itself(&scenario);
    let mut sim = Sim::new(scenario);
    let mut log = match opts.value("run-dir") {
        Some(dir) => Some(RunLog::create(Path::new(dir)).map_err(|e| format!("{dir}: {e}"))?),
        None => None,
    };
    while !sim.finished() {
        sim.step();
        if let Some(log) = &mut log {
            log.update(&sim).map_err(|e| format!("writing the log: {e}"))?;
        }
    }
    let verdict = sim.finish();
    if let Some(log) = &mut log {
        log.finish(&sim, &verdict).map_err(|e| format!("writing the log: {e}"))?;
    }
    print!("{}", report(&sim, &verdict, ""));
    if !alone {
        println!("note      this scenario has no scripted driver: it is written for the real stack (see `devices`), and here nobody drove the car");
    }
    if let Some(dir) = opts.value("run-dir") {
        println!("files     {dir}/truth.csv, events.jsonl, result.json");
    }
    Ok(if verdict.passed() { 0 } else { 1 })
}

fn render(args: &[String]) -> Result<u8, String> {
    let opts = Opts::parse(args, &["scenario", "out", "at", "person-photo"], &["ideal-depth"])?;
    let mut scenario = opts.scenario()?;
    scenario.camera.ideal_depth |= opts.flag("ideal-depth");
    if let Some(p) = opts.value("person-photo") {
        scenario.camera.person_photo = Some(p.to_string());
    }
    let out = PathBuf::from(opts.value("out").ok_or("--out <dir> is required")?);
    std::fs::create_dir_all(&out).map_err(|e| format!("{}: {e}", out.display()))?;
    let mut times = Vec::new();
    for part in opts.value("at").unwrap_or("0").split(',') {
        let t: f64 = part.trim().parse().map_err(|_| format!("--at: '{part}' is not a time in seconds"))?;
        if !(0.0..=scenario.duration).contains(&t) {
            return Err(format!("--at: {t} s is outside the scenario's {} s", scenario.duration));
        }
        times.push(t);
    }
    times.sort_by(f64::total_cmp);
    let stem: String = scenario.name.chars().map(|c| if c.is_ascii_alphanumeric() || c == '-' || c == '_' { c } else { '_' }).collect();
    let mut sim = Sim::new(scenario);
    sim.camera.load_person_photo()?;
    for t in times {
        while sim.t + 1e-9 < t {
            sim.step();
        }
        let frame = sim.render();
        let base = out.join(format!("{stem}-t{t:07.3}"));
        let name = |ext: &str| PathBuf::from(format!("{}.{ext}", base.display()));
        let io = |r: std::io::Result<()>| r.map_err(|e| format!("{}: {e}", out.display()));
        io(frame.write_png(&name("rgb.png")))?;
        io(frame.write_ppm(&name("rgb.ppm")))?;
        io(frame.write_depth_pgm(&name("depth.pgm")))?;
        io(frame.write_depth_png(&name("depth.png"), 8.0))?;
        let valid = frame.depth_mm.iter().filter(|&&d| d != 0).count() as f64 / frame.depth_mm.len() as f64;
        println!("t = {t} s: car at ({:.2}, {:.2}) heading {:.1} deg; depth on {:.0} % of the pixels; {}.{{rgb.png,rgb.ppm,depth.pgm,depth.png}}", sim.car.pos.x, sim.car.pos.y, sim.car.yaw.to_degrees(), valid * 100.0, base.display());
    }
    Ok(0)
}

fn devices(args: &[String]) -> Result<u8, String> {
    let opts = Opts::parse(args, &["scenario", "run-dir", "config", "start-on", "wait"], &["quiet"])?;
    let scenario = opts.scenario()?;
    let start_on = match opts.value("start-on").unwrap_or("vesc") {
        "vesc" => Some(Device::Vesc),
        "lidar" => Some(Device::Lidar),
        "now" => None,
        other => return Err(format!("--start-on: '{other}' is not one of vesc, lidar, now")),
    };
    let wait: f64 = match opts.value("wait") {
        Some(v) => v.parse().ok().filter(|w: &f64| *w > 0.0).ok_or_else(|| format!("--wait: '{v}' is not a number of seconds"))?,
        None => 120.0,
    };
    let run_dir = match opts.value("run-dir") {
        Some(d) => PathBuf::from(d),
        None => std::env::temp_dir().join(format!("robocar-sim-{}", std::process::id())),
    };
    std::fs::create_dir_all(&run_dir).map_err(|e| format!("{}: {e}", run_dir.display()))?;
    // The nodes are given absolute names, whatever directory they are started in.
    let run_dir = run_dir.canonicalize().map_err(|e| format!("{}: {e}", run_dir.display()))?;
    let mut ports = Ports::create(&run_dir.join("dev")).map_err(|e| format!("cannot create the ports: {e}"))?;
    let paths = ports.paths();

    println!("scenario  {} ({})", scenario.name, describe(&scenario));
    println!("run dir   {}", run_dir.display());
    for (device, path) in &paths {
        let (speed, target) = match device {
            Device::Vesc => ("USB, 115200", ports.vesc.device()),
            Device::Lidar => ("230400 baud", ports.lidar.device()),
        };
        println!("port      {:<6}{}  ->  {}  ({speed})", device.role(), path.display(), target.map(|t| t.display().to_string()).unwrap_or_default());
    }

    // The configuration for the nodes: the repo's, with the two ports pinned.
    let given = opts.value("config").map(PathBuf::from);
    let source = given.clone().or_else(|| Some(PathBuf::from("config/robocar.toml")).filter(|p| p.exists()));
    let mut env = String::new();
    match source {
        Some(source) => {
            let text = std::fs::read_to_string(&source).map_err(|e| format!("cannot read {}: {e}", source.display()))?;
            let pinned: Vec<(Device, &Path)> = paths.iter().map(|(d, p)| (*d, p.as_path())).collect();
            let config = run_dir.join("robocar.toml");
            std::fs::write(&config, pin_devices(&text, &pinned).map_err(|e| format!("{}: {e}", source.display()))?).map_err(|e| format!("{}: {e}", config.display()))?;
            println!("config    {}  (= {} with the two ports pinned)", config.display(), source.display());
            println!("          start the nodes with  ROBOCAR_CONFIG={}", config.display());
            env.push_str(&format!("ROBOCAR_CONFIG={}\n", config.display()));
        }
        None => println!("config    none written: no config/robocar.toml here (pass --config <file>); give the nodes the port names above"),
    }
    for (device, path) in &paths {
        env.push_str(&format!("ROBOCAR_SIM_{}={}\n", device.role().to_uppercase(), path.display()));
    }
    std::fs::write(run_dir.join("ports.env"), env).map_err(|e| format!("{}: {e}", run_dir.display()))?;
    println!("truth     {}/truth.csv, events.jsonl, result.json", run_dir.display());
    match start_on {
        Some(d) => println!("waiting   for a node to open the {} port, up to {wait} s (the devices are running)", d.role()),
        None => println!("running   the scenario starts now"),
    }
    let _ = std::io::stdout().flush();

    // SAFETY: the handler only stores to an atomic.
    unsafe {
        libc::signal(libc::SIGINT, on_signal as extern "C" fn(libc::c_int) as libc::sighandler_t);
        libc::signal(libc::SIGTERM, on_signal as extern "C" fn(libc::c_int) as libc::sighandler_t);
    }
    let mut sim = Sim::new(scenario);
    let mut log = RunLog::create(&run_dir).map_err(|e| format!("{}: {e}", run_dir.display()))?;
    let options = RunOptions { start_on, wait_timeout: wait, status: !opts.flag("quiet"), hold: false };
    let run = run_realtime(&mut sim, &mut ports, Some(&mut log), &STOP, &options).map_err(|e| format!("the run failed: {e}"))?;

    let note = match run.end {
        RunEnd::Finished => "",
        RunEnd::Interrupted => " (interrupted)",
        RunEnd::NobodyCame => " (no node opened the port)",
    };
    print!("{}", report(&sim, &run.verdict, note));
    for (device, stats) in &run.links {
        println!("port      {:<6}{} bytes to the node, {} from it, {} sent with nobody reading, opened {} time(s)", device.role(), stats.sent, stats.received, stats.dropped, stats.opens);
    }
    println!("clock     at most {:.1} ms behind real time; {:.2} s skipped", run.max_lag * 1000.0, run.skipped);
    Ok(match run.end {
        RunEnd::Finished if run.verdict.passed() => 0,
        RunEnd::Finished => 1,
        RunEnd::Interrupted => 130,
        RunEnd::NobodyCame => 3,
    })
}

#[cfg(not(feature = "ros"))]
fn run(_: &[String]) -> Result<u8, String> {
    Err("`run` starts the ROS 2 nodes: this robocar-sim was built without the `ros` feature".into())
}

/// Run a scenario against the real stack.
#[cfg(feature = "ros")]
fn run(args: &[String]) -> Result<u8, String> {
    use robocar_sim::scenario::{DetectorMode, LineMode};
    use robocar_sim::stack::{run_stack, StackOptions};

    let opts = Opts::parse(args, &["scenario", "run-dir", "config", "bin-dir", "detector", "model", "web-port", "seed", "person-photo", "line"], &["quiet"])?;
    let mut scenario = opts.scenario()?;
    if let Some(v) = opts.value("seed") {
        scenario.seed = v.parse().map_err(|_| format!("--seed: '{v}' is not a whole number"))?;
    }
    if let Some(p) = opts.value("person-photo") {
        scenario.camera.person_photo = Some(p.to_string());
    }
    let detector = match opts.value("detector") {
        None => None,
        Some("oracle") => Some(DetectorMode::Oracle),
        Some("model") => Some(DetectorMode::Model),
        Some("none") => Some(DetectorMode::None),
        Some(other) => return Err(format!("--detector: '{other}' is not one of oracle, model, none")),
    };
    let line = match opts.value("line") {
        None => None,
        Some("detector") => Some(LineMode::Detector),
        Some("oracle") => Some(LineMode::Oracle),
        Some(other) => return Err(format!("--line: '{other}' is not one of detector, oracle")),
    };
    let run_dir = match opts.value("run-dir") {
        Some(d) => PathBuf::from(d),
        None => std::env::temp_dir().join(format!("robocar-sim-{}", std::process::id())),
    };
    std::fs::create_dir_all(&run_dir).map_err(|e| format!("{}: {e}", run_dir.display()))?;
    let run_dir = run_dir.canonicalize().map_err(|e| format!("{}: {e}", run_dir.display()))?;
    // A port of this run's own: the containers share the host's network.
    let domain: u16 = std::env::var("ROS_DOMAIN_ID").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
    let web_port = match opts.value("web-port") {
        Some(v) => v.parse().map_err(|_| format!("--web-port: '{v}' is not a port number"))?,
        None => 18400 + domain,
    };
    let options = StackOptions {
        run_dir: run_dir.clone(),
        shipped_config: PathBuf::from(opts.value("config").unwrap_or("config/robocar.toml")),
        bin_dir: opts.value("bin-dir").map(PathBuf::from),
        detector,
        model: opts.value("model").map(PathBuf::from),
        web_port,
        quiet: opts.flag("quiet"),
        line,
    };
    println!("scenario  {} ({})", scenario.name, describe(&scenario));
    println!("run dir   {}", run_dir.display());
    let _ = std::io::stdout().flush();
    // SAFETY: the handler only stores to an atomic.
    unsafe {
        libc::signal(libc::SIGINT, on_signal as extern "C" fn(libc::c_int) as libc::sighandler_t);
        libc::signal(libc::SIGTERM, on_signal as extern "C" fn(libc::c_int) as libc::sighandler_t);
    }
    let run = run_stack(scenario, &options, &STOP)?;
    let note = match run.report.end {
        RunEnd::Finished => String::new(),
        RunEnd::Interrupted => " (ended early)".to_string(),
        RunEnd::NobodyCame => format!(" (the stack was not ready: {})", run.waiting_for),
    };
    print!("{}", report(&run.sim, &run.report.verdict, &note));
    println!("stack     detector: {}; line: {}; seed {}; website on 127.0.0.1:{web_port}", run.mode.name(), run.sim.scenario.stack.line.name(), run.sim.scenario.seed);
    if let Some(s) = run.colour_learnt_after {
        println!("colour    the line colour was learnt {s:.1} s after the stack was started from cold");
    }
    for r in &run.recals {
        println!("recal     {} recalibration pressed at {:.2} s: \"{}\" after {:.2} s{}", r.which, r.t, r.phase, r.seconds, if r.no_line { " (said \"no line\" on the way)" } else { "" });
    }
    for (device, stats) in &run.report.links {
        println!("port      {:<6}{} bytes to the node, {} from it, {} sent with nobody reading, opened {} time(s)", device.role(), stats.sent, stats.received, stats.dropped, stats.opens);
    }
    println!("clock     at most {:.1} ms behind real time; {:.2} s skipped", run.report.max_lag * 1000.0, run.report.skipped);
    println!("files     {}/: result.json, stack.json, stack.csv, truth.csv, events.jsonl, bringup.log, robocar.toml, overrides.txt", run_dir.display());
    // One line for whoever collects many runs (`robocar-sim matrix`).
    let truth = &run.sim.truth;
    let num = |v: Option<f64>| v.map(|v| format!("{v:.2}")).unwrap_or_else(|| "-".into());
    let num3 = |v: Option<f64>| v.map(|v| format!("{v:.3}")).unwrap_or_else(|| "-".into());
    // Several numbers in one column: "38.1/36.9" ("x" for one that never came).
    let list = |v: Vec<f64>| if v.is_empty() { "-".to_string() } else { v.iter().map(|x| if x.is_finite() { format!("{x:.1}") } else { "x".into() }).collect::<Vec<_>>().join("/") };
    let mut failed: Vec<&str> = run.report.verdict.checks.iter().filter(|c| !c.passed).map(|c| c.name).collect();
    failed.sort();
    failed.dedup();
    // What the scenario file says the stack does not manage here.
    let detector = run.mode.name();
    let seed = format!("seed{}", run.sim.scenario.seed);
    let mut known: Vec<&str> = run
        .sim
        .scenario
        .stack
        .known_failures
        .iter()
        .filter_map(|entry| match entry.split_once(':') {
            Some((only, name)) => (only == detector || only == seed).then_some(name),
            None => Some(entry.as_str()),
        })
        .collect();
    known.sort();
    let result = match run.report.end {
        RunEnd::Finished if !known.is_empty() && failed == known => "KNOWN",
        RunEnd::Finished if !known.is_empty() && failed.is_empty() => "UNEXPECTED-PASS",
        RunEnd::Finished if failed.is_empty() => "PASS",
        RunEnd::Finished => "FAIL",
        RunEnd::Interrupted => "ENDED-EARLY",
        RunEnd::NobodyCame => "NOT-READY",
    };
    if !known.is_empty() {
        println!(
            "known     the scenario file expects these to fail: {}; {}",
            known.join(", "),
            match result {
                "KNOWN" => "so they did, and nothing else",
                "UNEXPECTED-PASS" => "they passed: the scenario file is out of date",
                _ => "that is not what failed",
            }
        );
    }
    let summary = [
        run.sim.scenario.name.clone(),
        run.mode.name().to_string(),
        run.sim.scenario.seed.to_string(),
        result.to_string(),
        if failed.is_empty() { "-".into() } else { failed.join(",") },
        num(run.ready_after),
        num(truth.last.map(|s| s.odometer)),
        num(Some(truth.max_speed.value)),
        num(truth.min_clearance.as_ref().map(|e| e.value)),
        num(truth.min_person.as_ref().map(|e| e.value)),
        num3(truth.max_cross_track.as_ref().map(|e| e.value)),
        num3(truth.rms_cross_track()),
        truth.progress.laps.len().to_string(),
        list(truth.lap_times()),
        num(truth.last.and_then(|s| s.along).map(|_| truth.progress.travelled())),
        list(run.recals.iter().filter(|r| r.which == "line").map(|r| if r.done_at.is_some() { r.seconds } else { f64::NAN }).collect()),
        num(run.colour_learnt_after),
        num(truth.stops.iter().map(|s| s.distance).reduce(f64::max)),
        num(truth.last.map(|s| (s.x * 100.0).round() / 100.0)),
        num(truth.last.map(|s| (s.y * 100.0).round() / 100.0)),
        format!("{:.0}", run.report.max_lag * 1000.0),
        format!("{:.1}{}", run.stall.longest, if run.stall.at_end { "+" } else { "" }),
        num(run.rolled),
        num(truth.min_edge.as_ref().map(|e| e.value)),
    ];
    std::fs::write(run_dir.join("summary.tsv"), summary.join("\t") + "\n").map_err(|e| format!("{}: {e}", run_dir.display()))?;
    Ok(match run.report.end {
        RunEnd::Finished if matches!(result, "PASS" | "KNOWN") => 0,
        RunEnd::Finished => 1,
        RunEnd::Interrupted if STOP.load(Ordering::Relaxed) => 130,
        RunEnd::Interrupted => 1,
        RunEnd::NobodyCame => 3,
    })
}

/// `max_xtrack`, `rms_xtrack`: the rear axle's largest and root mean square distance from
/// the track's line, m. `laps`, `lap_s`: laps driven and how long each took (the first from
/// when the car began to move). `along_m`: the farthest along the line. `recal_s`: for each
/// press of the line recalibrate button, the seconds the website took to say done (`x`:
/// it never did). `colour_s`: seconds from starting the stack cold to the line colour
/// being learnt. `worst_stop`: the longest way from the motor no longer driving the car to
/// standstill. `stall_s`: the longest time the car stood while a speed below the motor
/// controller's minimum was asked for, with a `+` when the run ended that way. `rolled_m`:
/// how far the car still went after a node was killed, the controller went away or the
/// stack was stopped. `min_edge`: the nearest a wheel came to a drop.
const MATRIX_COLUMNS: [&str; 24] = [
    "scenario", "detector", "seed", "result", "failed", "ready_s", "drove_m", "vmax", "min_gap", "min_person", "max_xtrack", "rms_xtrack", "laps", "lap_s", "along_m", "recal_s", "colour_s", "worst_stop", "end_x", "end_y", "lag_ms", "stall_s", "rolled_m", "min_edge",
];

/// Run many scenarios against the real stack, one after the other, each as a process of
/// its own (`robocar-sim run`), and collect their summary lines.
fn matrix(args: &[String]) -> Result<u8, String> {
    use robocar_sim::scenario::DetectorMode;
    let pass_on = ["config", "bin-dir", "model", "person-photo", "web-port", "line"];
    let opts = Opts::parse(args, &["out", "seeds", "detector", "only", "config", "bin-dir", "model", "person-photo", "web-port", "line"], &[])?;
    if opts.rest.is_empty() {
        return Err("matrix needs scenario files".into());
    }
    let out = PathBuf::from(opts.value("out").ok_or("--out <dir> is required")?);
    std::fs::create_dir_all(&out).map_err(|e| format!("{}: {e}", out.display()))?;
    let seeds_given: Option<Vec<u64>> = match opts.value("seeds") {
        Some(v) => Some(v.split(',').map(|s| s.trim().parse().map_err(|_| format!("--seeds: '{s}' is not a whole number"))).collect::<Result<_, _>>()?),
        None => None,
    };
    let exe = std::env::current_exe().map_err(|e| e.to_string())?;
    // SAFETY: the handler only stores to an atomic.
    unsafe {
        libc::signal(libc::SIGINT, on_signal as extern "C" fn(libc::c_int) as libc::sighandler_t);
        libc::signal(libc::SIGTERM, on_signal as extern "C" fn(libc::c_int) as libc::sighandler_t);
    }
    let table = out.join("matrix.tsv");
    let mut lines: Vec<Vec<String>> = Vec::new();
    println!("{}", MATRIX_COLUMNS.join("\t"));
    'files: for file in &opts.rest {
        let scenario = Scenario::load(Path::new(file))?;
        if opts.value("only").is_some_and(|f| !scenario.name.contains(f)) {
            continue;
        }
        if drives_itself(&scenario) {
            // Scripted: for `simulate`, with nothing on the ports.
            continue;
        }
        let detectors: Vec<String> = match opts.value("detector") {
            Some(d) => vec![d.to_string()],
            None if scenario.stack.detectors.is_empty() => vec![scenario.stack.detector.name().to_string()],
            None => scenario.stack.detectors.iter().map(|d| d.name().to_string()).collect(),
        };
        let seeds = seeds_given.clone().unwrap_or_else(|| if scenario.stack.seeds.is_empty() { vec![scenario.seed] } else { scenario.stack.seeds.clone() });
        for detector in &detectors {
            // People have to look like people to the real model.
            let needs_photo = detector == DetectorMode::Model.name() && !scenario.world.persons.is_empty();
            if needs_photo && opts.value("person-photo").is_none() && scenario.camera.person_photo.is_none() {
                println!("{}\t{detector}\t-\tSKIPPED\tno --person-photo to draw people with", scenario.name);
                continue;
            }
            for seed in &seeds {
                if STOP.load(Ordering::Relaxed) {
                    break 'files;
                }
                let dir = out.join(format!("{}__{detector}__s{seed}", scenario.name));
                let _ = std::fs::remove_dir_all(&dir);
                std::fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
                let log = std::fs::File::create(dir.join("run.log")).map_err(|e| format!("{}: {e}", dir.display()))?;
                let mut cmd = std::process::Command::new(&exe);
                cmd.args(["run", "--quiet", "--scenario", file, "--detector", detector, "--seed", &seed.to_string()]).arg("--run-dir").arg(&dir);
                for name in pass_on {
                    if let Some(v) = opts.value(name) {
                        cmd.arg(format!("--{name}")).arg(v);
                    }
                }
                let mut child = cmd.stdout(log.try_clone().map_err(|e| e.to_string())?).stderr(log).spawn().map_err(|e| format!("cannot start {}: {e}", exe.display()))?;
                let status = loop {
                    if let Some(s) = child.try_wait().map_err(|e| e.to_string())? {
                        break s;
                    }
                    if STOP.load(Ordering::Relaxed) {
                        // SAFETY: plain system call.
                        unsafe { libc::kill(child.id() as libc::pid_t, libc::SIGINT) };
                    }
                    std::thread::sleep(std::time::Duration::from_millis(200));
                };
                let line: Vec<String> = match std::fs::read_to_string(dir.join("summary.tsv")) {
                    Ok(s) => s.trim_end().split('\t').map(str::to_string).collect(),
                    Err(_) => vec![scenario.name.clone(), detector.clone(), seed.to_string(), format!("ERROR({status})"), "see run.log".into()],
                };
                println!("{}", line.join("\t"));
                let _ = std::io::stdout().flush();
                lines.push(line);
                let text: String = std::iter::once(MATRIX_COLUMNS.join("\t")).chain(lines.iter().map(|l| l.join("\t"))).map(|l| l + "\n").collect();
                std::fs::write(&table, text).map_err(|e| format!("{}: {e}", table.display()))?;
            }
        }
    }
    let count = |what: &str| lines.iter().filter(|l| l.get(3).is_some_and(|r| r == what)).count();
    let (passed, known) = (count("PASS"), count("KNOWN"));
    println!("{passed} of {} runs passed, {known} failed as their scenario files say, {} did something else; table in {}", lines.len(), lines.len() - passed - known, table.display());
    Ok(if STOP.load(Ordering::Relaxed) { 130 } else if passed + known == lines.len() { 0 } else { 1 })
}
