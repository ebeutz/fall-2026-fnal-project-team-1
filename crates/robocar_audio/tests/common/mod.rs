//! Helpers shared by the black-box tests: a stand-in for the car, a sound output that plays
//! to nowhere, a synthesizer that writes silence, a private temp folder, and a minimal HTTP
//! client that talks raw bytes to the real server (`web::serve`).

#![allow(dead_code)]

use std::error::Error;
use std::io::{Read, Write};
use std::net::{Shutdown, TcpStream};
use std::num::NonZero;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use robocar_audio::audio::{Audio, Synthesizer, Voice};
use robocar_audio::camera::CameraFeed;
use robocar_audio::web::{self, App, EstopTaps};
use robocar_core::drive::{Drive, DriveSnapshot, SimSnapshot};
use robocar_core::headlight::TorchMode;
use rodio::mixer::Mixer;

/// A folder of its own under the system temp directory, removed when dropped.
pub struct TempDir(pub PathBuf);

impl TempDir {
    pub fn new(tag: &str) -> TempDir {
        static N: AtomicU64 = AtomicU64::new(0);
        let dir = std::env::temp_dir().join(format!("robocar-tweb-{tag}-{}-{}", std::process::id(), N.fetch_add(1, Ordering::Relaxed)));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        TempDir(dir)
    }

    pub fn path(&self) -> &Path {
        &self.0
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// The car as the website sees it: a snapshot the test sets, and every command recorded.
#[derive(Default)]
pub struct FakeCar {
    pub snapshot: Mutex<DriveSnapshot>,
    pub log: Mutex<Vec<String>>,
    pub estop: AtomicBool,
    /// Commands fail (the car's channel is gone).
    pub broken: AtomicBool,
    /// The simulator's state (None: the app has none).
    pub sim: Mutex<Option<SimSnapshot>>,
}

impl FakeCar {
    pub fn log(&self) -> Vec<String> {
        self.log.lock().unwrap().clone()
    }

    pub fn take_log(&self) -> Vec<String> {
        std::mem::take(&mut *self.log.lock().unwrap())
    }
}

impl Drive for FakeCar {
    fn snapshot(&self) -> DriveSnapshot {
        let mut s = self.snapshot.lock().unwrap().clone();
        s.estop = self.estop.load(Ordering::SeqCst);
        s
    }

    fn command(&self, cmd: &str) -> Result<(), String> {
        if self.broken.load(Ordering::SeqCst) {
            return Err("navigator gone".into());
        }
        self.log.lock().unwrap().push(cmd.to_string());
        Ok(())
    }

    fn set_estop(&self, on: bool) -> Result<(), String> {
        if self.broken.load(Ordering::SeqCst) {
            return Err("car gone".into());
        }
        self.estop.store(on, Ordering::SeqCst);
        self.log.lock().unwrap().push(format!("estop {on}"));
        Ok(())
    }

    fn recalibrate_camera(&self) -> Result<(), String> {
        self.log.lock().unwrap().push("recalibrate camera".into());
        Ok(())
    }

    fn simulator(&self) -> Option<SimSnapshot> {
        self.sim.lock().unwrap().clone()
    }

    /// Records "headlight <mode>" and turns the snapshot's switch; Err where the snapshot
    /// has no headlight.
    fn set_headlight(&self, mode: TorchMode) -> Result<(), String> {
        if self.broken.load(Ordering::SeqCst) {
            return Err("car gone".into());
        }
        let mut s = self.snapshot.lock().unwrap();
        let Some(h) = s.headlight.as_mut() else { return Err("there is no headlight here".into()) };
        h.mode = mode;
        self.log.lock().unwrap().push(format!("headlight {}", mode.name()));
        Ok(())
    }

    /// Records "sim <action> <value>"; "on" refuses while a VESC is connected (not
    /// available), as the simulator does.
    fn simulator_action(&self, action: &str, value: Option<&str>) -> Result<String, String> {
        self.log.lock().unwrap().push(format!("sim {action} {}", value.unwrap_or("-")));
        let mut sim = self.sim.lock().unwrap();
        let Some(s) = sim.as_mut() else { return Err("there is no simulator here".into()) };
        match action {
            "on" if !s.available => Err("a VESC is connected".into()),
            "on" => {
                s.active = true;
                Ok("on".into())
            }
            "off" => {
                s.active = false;
                Ok("off".into())
            }
            "cone" | "person" | "car" | "wall" | "lidar" | "clear" if s.active => Ok(action.into()),
            _ => Err(format!("no {action}")),
        }
    }
}

/// A sound output that takes samples as fast as they come (a phone speaker that works).
pub fn fast_device() -> Mixer {
    let (mixer, mut out) = rodio::mixer::mixer(NonZero::new(1).unwrap(), NonZero::new(8000).unwrap());
    thread::spawn(move || loop {
        let mut n = 0;
        while n < 800 && out.next().is_some() {
            n += 1;
        }
        thread::sleep(Duration::from_millis(1));
    });
    mixer
}

/// A silent mono 8 kHz WAV of the given length.
pub fn wav_bytes(seconds: f64) -> Vec<u8> {
    let rate = 8000u32;
    let bytes = (seconds * rate as f64) as u32 * 2;
    let mut b = Vec::new();
    b.extend(b"RIFF");
    b.extend((36 + bytes).to_le_bytes());
    b.extend(b"WAVEfmt ");
    b.extend(16u32.to_le_bytes());
    b.extend(1u16.to_le_bytes());
    b.extend(1u16.to_le_bytes());
    b.extend(rate.to_le_bytes());
    b.extend((rate * 2).to_le_bytes());
    b.extend(2u16.to_le_bytes());
    b.extend(16u16.to_le_bytes());
    b.extend(b"data");
    b.extend(bytes.to_le_bytes());
    b.resize(b.len() + bytes as usize, 0);
    b
}

/// How the fake text-to-speech engine behaves.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum SynthMode {
    /// Writes a short silent WAV.
    Ok,
    /// Returns an error (no engine, engine crashed).
    Fail,
    /// Panics (a bug in the engine's binding).
    Panic,
    /// Writes a file that is not a sound.
    Garbage,
}

/// Remembers what it was asked to say; behaves as `mode` says.
pub struct FakeSynth {
    pub said: Mutex<Vec<String>>,
    pub mode: Mutex<SynthMode>,
    /// Time each message takes to synthesize.
    pub delay: Mutex<Duration>,
    pub seconds: f64,
}

impl FakeSynth {
    pub fn new(mode: SynthMode) -> Arc<FakeSynth> {
        Arc::new(FakeSynth { said: Mutex::new(Vec::new()), mode: Mutex::new(mode), delay: Mutex::new(Duration::ZERO), seconds: 0.05 })
    }
}

pub struct SharedSynth(pub Arc<FakeSynth>);

impl Synthesizer for SharedSynth {
    fn synthesize(&self, text: &str, wav: &Path, _voice: &Voice) -> Result<(), Box<dyn Error>> {
        self.0.said.lock().unwrap().push(text.to_string());
        let delay = *self.0.delay.lock().unwrap();
        thread::sleep(delay);
        let mode = *self.0.mode.lock().unwrap();
        match mode {
            SynthMode::Ok => std::fs::write(wav, wav_bytes(self.0.seconds))?,
            SynthMode::Fail => return Err("no text-to-speech engine".into()),
            SynthMode::Panic => panic!("the text-to-speech binding panicked (test)"),
            SynthMode::Garbage => std::fs::write(wav, b"not a wav file at all")?,
        }
        Ok(())
    }
}

/// A website on a fake car, served on a free local port.
pub struct Site {
    pub port: u16,
    pub car: Arc<FakeCar>,
    pub audio: Arc<Audio>,
    pub taps: Arc<EstopTaps>,
    pub routes: PathBuf,
    pub music: PathBuf,
    pub synth: Arc<FakeSynth>,
    pub dir: TempDir,
    /// The live camera view the site serves.
    pub camera: Arc<CameraFeed>,
}

pub struct SiteOptions {
    pub sound: bool,
    pub synth: SynthMode,
    /// The server's limits (None: the defaults `web::serve` uses).
    pub limits: Option<web::ServerLimits>,
    /// The camera view (None: the default one, on a camera that gives no picture).
    pub camera: Option<Arc<CameraFeed>>,
}

impl Default for SiteOptions {
    fn default() -> Self {
        SiteOptions { sound: false, synth: SynthMode::Ok, limits: None, camera: None }
    }
}

pub fn site(tag: &str) -> Site {
    site_with(tag, SiteOptions::default())
}

pub fn site_with(tag: &str, o: SiteOptions) -> Site {
    let dir = TempDir::new(tag);
    let routes = dir.path().join("routes");
    let music = dir.path().join("music");
    std::fs::create_dir_all(&routes).unwrap();
    std::fs::create_dir_all(&music).unwrap();
    let synth = FakeSynth::new(o.synth);
    let mixer = o.sound.then(fast_device);
    let audio = Arc::new(Audio::new(mixer, music.clone(), Voice::default(), 0.5, true, true, Box::new(SharedSynth(synth.clone())), dir.path().join("cache")));
    let car = Arc::new(FakeCar::default());
    car.snapshot.lock().unwrap().nav_online = true;
    let taps = Arc::new(EstopTaps::default());
    let camera = o.camera.unwrap_or_default();
    let app = App { audio: audio.clone(), drive: car.clone(), routes_dir: routes.clone(), estop_taps: taps.clone(), results: Default::default(), camera: camera.clone(), settings: Default::default() };
    let port = std::net::TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
    let limits = o.limits.unwrap_or_default();
    thread::spawn(move || web::serve_with_limits(app, &format!("127.0.0.1:{port}"), 2, limits));
    for _ in 0..250 {
        if TcpStream::connect(("127.0.0.1", port)).is_ok() {
            return Site { port, car, audio, taps, routes, music, synth, dir, camera };
        }
        thread::sleep(Duration::from_millis(20));
    }
    panic!("the test server did not start");
}

/// One HTTP reply.
#[derive(Debug, Clone)]
pub struct Reply {
    pub status: u16,
    pub headers: Vec<(String, String)>,
    pub body: Vec<u8>,
}

impl Reply {
    pub fn header(&self, name: &str) -> Option<&str> {
        self.headers.iter().find(|(k, _)| k.eq_ignore_ascii_case(name)).map(|(_, v)| v.as_str())
    }

    pub fn text(&self) -> String {
        String::from_utf8_lossy(&self.body).into_owned()
    }

    pub fn json(&self) -> serde_json::Value {
        serde_json::from_slice(&self.body).unwrap_or_else(|e| panic!("not JSON ({e}): {}", self.text()))
    }
}

/// Parse one reply off the front of `raw`: the reply and what follows it.
pub fn parse_reply(raw: &[u8], head_request: bool) -> Option<(Reply, &[u8])> {
    let end = raw.windows(4).position(|w| w == b"\r\n\r\n")?;
    let head = String::from_utf8_lossy(&raw[..end]).into_owned();
    let mut lines = head.split("\r\n");
    let status_line = lines.next()?;
    let status: u16 = status_line.split(' ').nth(1)?.parse().ok()?;
    let headers: Vec<(String, String)> = lines.filter_map(|l| l.split_once(':')).map(|(k, v)| (k.trim().to_string(), v.trim().to_string())).collect();
    let rest = &raw[end + 4..];
    let len = headers.iter().find(|(k, _)| k.eq_ignore_ascii_case("content-length")).and_then(|(_, v)| v.parse::<usize>().ok());
    let (body, rest) = match (head_request, len) {
        (true, _) => (Vec::new(), rest),
        (false, Some(n)) => (rest.get(..n)?.to_vec(), &rest[n..]),
        (false, None) => (rest.to_vec(), &rest[rest.len()..]),
    };
    Some((Reply { status, headers, body }, rest))
}

/// Send raw bytes on a new connection, half-close it, and read the reply to the end.
pub fn raw(port: u16, request: &[u8]) -> Reply {
    try_raw(port, request, Duration::from_secs(10)).unwrap_or_else(|e| panic!("no reply: {e}"))
}

pub fn try_raw(port: u16, request: &[u8], wait: Duration) -> Result<Reply, String> {
    let mut s = TcpStream::connect(("127.0.0.1", port)).map_err(|e| e.to_string())?;
    s.set_read_timeout(Some(wait)).unwrap();
    s.write_all(request).map_err(|e| e.to_string())?;
    let _ = s.shutdown(Shutdown::Write);
    let mut out = Vec::new();
    let _ = s.read_to_end(&mut out);
    let head = request.starts_with(b"HEAD ");
    parse_reply(&out, head).map(|(r, _)| r).ok_or_else(|| format!("no HTTP reply in {:?}", String::from_utf8_lossy(&out)))
}

/// A request with `Connection: close` and the given extra headers and body.
pub fn request(method: &str, path: &str, headers: &[(&str, &str)], body: &[u8]) -> Vec<u8> {
    let mut r = format!("{method} {path} HTTP/1.1\r\nConnection: close\r\n");
    if !headers.iter().any(|(k, _)| k.eq_ignore_ascii_case("host")) {
        r.push_str("Host: 127.0.0.1:8000\r\n");
    }
    for (k, v) in headers {
        r.push_str(&format!("{k}: {v}\r\n"));
    }
    if !body.is_empty() || method == "POST" {
        r.push_str(&format!("Content-Length: {}\r\n", body.len()));
    }
    r.push_str("\r\n");
    let mut bytes = r.into_bytes();
    bytes.extend_from_slice(body);
    bytes
}

impl Site {
    pub fn get(&self, path: &str) -> Reply {
        raw(self.port, &request("GET", path, &[], b""))
    }

    /// A JSON API call, as a script would make it.
    pub fn api(&self, path: &str, body: &str) -> Reply {
        raw(self.port, &request("POST", path, &[("X-Car-Request", "1"), ("Content-Type", "application/json")], body.as_bytes()))
    }

    /// A form post from the car's own page.
    pub fn form(&self, path: &str, body: &str) -> Reply {
        raw(
            self.port,
            &request("POST", path, &[("Origin", "http://127.0.0.1:8000"), ("Content-Type", "application/x-www-form-urlencoded")], body.as_bytes()),
        )
    }

    pub fn status(&self) -> serde_json::Value {
        let r = self.get("/api/status");
        assert_eq!(r.status, 200);
        r.json()
    }

    pub fn page(&self) -> String {
        let r = self.get("/");
        assert_eq!(r.status, 200);
        r.text()
    }
}

/// Percent-encode for a form body.
pub fn enc(s: &str) -> String {
    form_urlencoded::byte_serialize(s.as_bytes()).collect()
}
