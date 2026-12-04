//! The person operating the car, for runs with the real stack: a browser on the car's
//! website, hands on the Xbox controller, and (for fault scenarios) whoever kills a
//! process. Everything here goes through the interfaces a person has: HTTP requests as
//! the website's own page makes them, and `struct js_event` records as the kernel's
//! joystick driver delivers them (<https://www.kernel.org/doc/html/latest/input/joydev/joystick-api.html>).

use crate::scenario::RouteFormat;
use std::ffi::CString;
use std::fs::File;
use std::io::{self, Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::os::unix::ffi::OsStrExt;
use std::path::{Path, PathBuf};
use std::time::Duration;

pub fn base64(data: &[u8]) -> String {
    const T: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::new();
    for chunk in data.chunks(3) {
        let b = [chunk[0], *chunk.get(1).unwrap_or(&0), *chunk.get(2).unwrap_or(&0)];
        let n = (b[0] as u32) << 16 | (b[1] as u32) << 8 | b[2] as u32;
        for i in 0..4 {
            if i <= chunk.len() {
                out.push(T[(n >> (18 - 6 * i) & 63) as usize] as char);
            } else {
                out.push('=');
            }
        }
    }
    out
}

/// The answer to one request.
#[derive(Debug, Clone, PartialEq)]
pub struct Reply {
    pub status: u16,
    pub body: String,
}

/// A browser logged in to the car's website.
#[derive(Debug, Clone)]
pub struct Web {
    addr: String,
    auth: String,
    pub timeout: Duration,
}

impl Web {
    /// `addr`: "host:port" of robocar-audio's `listen`; the user is always "car".
    pub fn new(addr: &str, token: &str) -> Web {
        Web { addr: addr.to_string(), auth: base64(format!("car:{token}").as_bytes()), timeout: Duration::from_secs(4) }
    }

    pub fn request(&self, method: &str, path: &str, content_type: &str, body: &[u8]) -> io::Result<Reply> {
        let addr = self.addr.to_socket_addrs()?.next().ok_or_else(|| io::Error::other("no address"))?;
        let mut s = TcpStream::connect_timeout(&addr, self.timeout)?;
        s.set_read_timeout(Some(self.timeout))?;
        s.set_write_timeout(Some(self.timeout))?;
        let mut head = format!("{method} {path} HTTP/1.1\r\nHost: {}\r\nAuthorization: Basic {}\r\nConnection: close\r\n", self.addr, self.auth);
        if method == "POST" {
            // What the page's own scripts send; the site refuses a POST without it
            // (a form on another site cannot set it).
            head.push_str(&format!("X-Car-Request: 1\r\nContent-Type: {content_type}\r\nContent-Length: {}\r\n", body.len()));
        }
        head.push_str("\r\n");
        s.write_all(head.as_bytes())?;
        s.write_all(body)?;
        let mut raw = Vec::new();
        s.read_to_end(&mut raw)?;
        parse_reply(&raw)
    }

    /// `GET /api/status`: what the page shows, as JSON.
    pub fn status(&self) -> io::Result<Reply> {
        self.request("GET", "/api/status", "", b"")
    }

    /// `POST /api/drive`: the page's driving buttons.
    pub fn drive(&self, action: &str, route: Option<&str>, speed: Option<f64>, target: Option<&str>) -> io::Result<Reply> {
        let mut fields = vec![format!("\"action\":{}", crate::truth::json_string(action))];
        if let Some(r) = route {
            fields.push(format!("\"route\":{}", crate::truth::json_string(r)));
        }
        if let Some(v) = speed {
            fields.push(format!("\"speed\":{v}"));
        }
        if let Some(t) = target {
            fields.push(format!("\"target\":{}", crate::truth::json_string(t)));
        }
        self.request("POST", "/api/drive", "application/json", format!("{{{}}}", fields.join(",")).as_bytes())
    }

    /// `POST /api/route?name=...`: a route file or text.
    pub fn upload(&self, name: &str, text: &str) -> io::Result<Reply> {
        self.request("POST", &format!("/api/route?name={name}"), "text/plain", text.as_bytes())
    }
}

fn parse_reply(raw: &[u8]) -> io::Result<Reply> {
    let bad = |what: &str| io::Error::new(io::ErrorKind::InvalidData, format!("not an HTTP reply: {what}"));
    let split = raw.windows(4).position(|w| w == b"\r\n\r\n").ok_or_else(|| bad("no end of headers"))?;
    let head = String::from_utf8_lossy(&raw[..split]);
    let status: u16 = head.split_whitespace().nth(1).and_then(|s| s.parse().ok()).ok_or_else(|| bad("no status"))?;
    let mut body = raw[split + 4..].to_vec();
    if head.lines().any(|l| l.to_ascii_lowercase().replace(' ', "") == "transfer-encoding:chunked") {
        let mut out = Vec::new();
        let mut rest = &body[..];
        while let Some(eol) = rest.windows(2).position(|w| w == b"\r\n") {
            let size = usize::from_str_radix(String::from_utf8_lossy(&rest[..eol]).split(';').next().unwrap_or("").trim(), 16).map_err(|_| bad("chunk size"))?;
            let start = eol + 2;
            if size == 0 || rest.len() < start + size {
                break;
            }
            out.extend_from_slice(&rest[start..start + size]);
            rest = &rest[(start + size + 2).min(rest.len())..];
        }
        body = out;
    }
    Ok(Reply { status, body: String::from_utf8_lossy(&body).into_owned() })
}

/// The text the website's JSON API answers with for each of its result codes (the codes
/// are the ones its HTML pages carry in `?d=<code>`).
pub fn result_text(code: &str) -> Option<&'static str> {
    Some(match code {
        "sent" => "Command sent to the car",
        "estop" => "EMERGENCY STOP engaged",
        "released" => "Emergency stop released",
        "saved" => "Route saved",
        "deleted" => "Route deleted",
        "bad-route" => "Could not read a route",
        "bad-name" => "Give the route a name",
        "no-route" => "No such route",
        "bad-request" => "Invalid request",
        "failed" => "ROS 2 link failed",
        "wait" => "wait 3 seconds",
        _ => return None,
    })
}

/// A string field of a flat JSON object, as far as these replies need it: the value of
/// the first `"key":"..."` (escapes other than `\"` and `\\` are left as they are).
pub fn json_field(body: &str, key: &str) -> Option<String> {
    let at = body.find(&format!("\"{key}\":"))? + key.len() + 3;
    let rest = body[at..].trim_start();
    if let Some(s) = rest.strip_prefix('"') {
        let mut out = String::new();
        let mut chars = s.chars();
        while let Some(c) = chars.next() {
            match c {
                '"' => return Some(out),
                '\\' => out.push(chars.next()?),
                c => out.push(c),
            }
        }
        None
    } else {
        Some(rest.split([',', '}']).next().unwrap_or("").trim().to_string())
    }
}

/// A route as a person would hand it to the website.
pub fn route_text(points: &[(f64, f64)], format: RouteFormat, name: &str) -> String {
    match format {
        RouteFormat::Latlon => points.iter().map(|(lat, lon)| format!("{lat:.7},{lon:.7}\n")).collect(),
        RouteFormat::Google => {
            let stops: Vec<String> = points.iter().map(|(lat, lon)| format!("{lat:.7},{lon:.7}")).collect();
            format!("https://www.google.com/maps/dir/{}/", stops.join("/"))
        }
        RouteFormat::Gpx => {
            let pts: String = points.iter().map(|(lat, lon)| format!("    <rtept lat=\"{lat:.7}\" lon=\"{lon:.7}\"></rtept>\n")).collect();
            format!("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"robocar-sim\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n  <rte>\n    <name>{name}</name>\n{pts}  </rte>\n</gpx>\n")
        }
        RouteFormat::Geojson => {
            let pts: Vec<String> = points.iter().map(|(lat, lon)| format!("[{lon:.7},{lat:.7}]")).collect();
            format!("{{\"type\":\"Feature\",\"properties\":{{\"name\":\"{name}\"}},\"geometry\":{{\"type\":\"LineString\",\"coordinates\":[{}]}}}}\n", pts.join(","))
        }
    }
}

const JS_BUTTON: u8 = 0x01;
const JS_AXIS: u8 = 0x02;
const JS_INIT: u8 = 0x80;
/// How xpadneo numbers an Xbox controller (what the shipped teleop parameters are for).
pub const AXIS_THROTTLE: u8 = 1;
pub const AXIS_STEERING: u8 = 3;
pub const BUTTON_DEADMAN: u8 = 4;
pub const BUTTON_TURBO: u8 = 5;

/// `struct js_event { __u32 time; __s16 value; __u8 type; __u8 number; }`
pub fn js_event(time_ms: u32, value: i16, kind: u8, number: u8) -> [u8; 8] {
    let mut b = [0u8; 8];
    b[..4].copy_from_slice(&time_ms.to_ne_bytes());
    b[4..6].copy_from_slice(&value.to_ne_bytes());
    b[6] = kind;
    b[7] = number;
    b
}

/// An Xbox controller as robocar-joy reads it: a FIFO in place of `/dev/input/js0`.
pub struct Joystick {
    path: PathBuf,
    file: Option<File>,
    throttle: f64,
    steering: f64,
    deadman: bool,
    turbo: bool,
    clock_ms: u32,
}

impl Joystick {
    /// Create the device and connect the controller, sticks centred.
    pub fn create(path: &Path) -> io::Result<Joystick> {
        let mut j = Joystick { path: path.to_path_buf(), file: None, throttle: 0.0, steering: 0.0, deadman: false, turbo: false, clock_ms: 0 };
        j.connect()?;
        Ok(j)
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    pub fn present(&self) -> bool {
        self.file.is_some()
    }

    /// The controller appears: the device node, and the state of every axis and button
    /// flagged INIT, as the kernel sends it to whoever opens the device.
    pub fn connect(&mut self) -> io::Result<()> {
        if self.file.is_some() {
            return Ok(());
        }
        let _ = std::fs::remove_file(&self.path);
        let c = CString::new(self.path.as_os_str().as_bytes())?;
        // SAFETY: `c` is a valid C string.
        if unsafe { libc::mkfifo(c.as_ptr(), 0o600) } != 0 {
            return Err(io::Error::last_os_error());
        }
        // Read-write, so that opening does not wait for the node; this is the only writer.
        let mut f = File::options().read(true).write(true).open(&self.path)?;
        (self.throttle, self.steering, self.deadman, self.turbo) = (0.0, 0.0, false, false);
        for n in 0..8 {
            // The triggers (axes 2 and 5) rest at their minimum.
            f.write_all(&js_event(self.clock_ms, if n == 2 || n == 5 { -32767 } else { 0 }, JS_AXIS | JS_INIT, n))?;
        }
        for n in 0..11 {
            f.write_all(&js_event(self.clock_ms, 0, JS_BUTTON | JS_INIT, n))?;
        }
        self.file = Some(f);
        Ok(())
    }

    /// The controller goes away (battery flat, out of range): the node's read ends and
    /// the device node is gone.
    pub fn disconnect(&mut self) {
        self.file = None;
        let _ = std::fs::remove_file(&self.path);
    }

    fn send(&mut self, value: i16, kind: u8, number: u8) -> io::Result<()> {
        match &mut self.file {
            Some(f) => f.write_all(&js_event(self.clock_ms, value, kind, number)),
            None => Ok(()),
        }
    }

    /// Move the sticks and buttons to a new state; only what changes is reported, as a
    /// real controller does. `now_ms`: the events' time stamp.
    pub fn set(&mut self, now_ms: u32, throttle: Option<f64>, steering: Option<f64>, deadman: Option<bool>, turbo: Option<bool>) -> io::Result<()> {
        self.clock_ms = now_ms;
        // Stick forward and stick left are the negative directions of their axes.
        let axis = |v: f64| (-v.clamp(-1.0, 1.0) * 32767.0).round() as i16;
        if let Some(v) = throttle.filter(|v| *v != self.throttle) {
            self.throttle = v;
            self.send(axis(v), JS_AXIS, AXIS_THROTTLE)?;
        }
        if let Some(v) = steering.filter(|v| *v != self.steering) {
            self.steering = v;
            self.send(axis(v), JS_AXIS, AXIS_STEERING)?;
        }
        if let Some(b) = deadman.filter(|b| *b != self.deadman) {
            self.deadman = b;
            self.send(b as i16, JS_BUTTON, BUTTON_DEADMAN)?;
        }
        if let Some(b) = turbo.filter(|b| *b != self.turbo) {
            self.turbo = b;
            self.send(b as i16, JS_BUTTON, BUTTON_TURBO)?;
        }
        Ok(())
    }
}

impl Drop for Joystick {
    fn drop(&mut self) {
        self.disconnect();
    }
}

/// The processes whose parent is `parent`, with their command lines.
pub fn children_of(parent: u32) -> Vec<(u32, Vec<String>)> {
    let mut out = Vec::new();
    let Ok(dir) = std::fs::read_dir("/proc") else { return out };
    for entry in dir.flatten() {
        let Some(pid) = entry.file_name().to_str().and_then(|s| s.parse::<u32>().ok()) else { continue };
        let Ok(stat) = std::fs::read_to_string(entry.path().join("stat")) else { continue };
        // "pid (comm) state ppid ...": the command may hold spaces and brackets.
        let Some(after) = stat.rfind(')').map(|i| &stat[i + 1..]) else { continue };
        let mut fields = after.split_whitespace();
        let state = fields.next().unwrap_or("");
        if fields.next().and_then(|p| p.parse::<u32>().ok()) != Some(parent) || state == "Z" {
            continue;
        }
        let cmd = std::fs::read(entry.path().join("cmdline")).unwrap_or_default();
        out.push((pid, cmd.split(|b| *b == 0).filter(|a| !a.is_empty()).map(|a| String::from_utf8_lossy(a).into_owned()).collect()));
    }
    out.sort();
    out
}

/// The process robocar-bringup (`bringup`) runs as node `name`: the child started with
/// `-r __node:=<name>`.
pub fn node_pid(bringup: u32, name: &str) -> Option<u32> {
    let wanted = format!("__node:={name}");
    children_of(bringup).into_iter().find(|(_, argv)| argv.iter().any(|a| *a == wanted)).map(|(pid, _)| pid)
}

/// The node names robocar-bringup is running, with their process ids.
pub fn nodes_of(bringup: u32) -> Vec<(String, u32)> {
    children_of(bringup)
        .into_iter()
        .filter_map(|(pid, argv)| argv.iter().find_map(|a| a.strip_prefix("__node:=").map(|n| (n.to_string(), pid))))
        .collect()
}

pub fn signal(pid: u32, sig: i32) -> io::Result<()> {
    // SAFETY: plain system call.
    if unsafe { libc::kill(pid as libc::pid_t, sig) } == 0 {
        Ok(())
    } else {
        Err(io::Error::last_os_error())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;

    #[test]
    fn base64_is_the_standard_one() {
        for (plain, coded) in [("", ""), ("f", "Zg=="), ("fo", "Zm8="), ("foo", "Zm9v"), ("foob", "Zm9vYg=="), ("car:secret-token", "Y2FyOnNlY3JldC10b2tlbg==")] {
            assert_eq!(base64(plain.as_bytes()), coded);
        }
    }

    /// Serve one canned reply; return what the client sent.
    fn serve_once(reply: &'static str) -> (String, std::thread::JoinHandle<String>) {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap().to_string();
        let handle = std::thread::spawn(move || {
            let (mut s, _) = listener.accept().unwrap();
            s.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
            let mut got = Vec::new();
            let mut buf = [0u8; 4096];
            loop {
                let n = s.read(&mut buf).unwrap_or(0);
                got.extend_from_slice(&buf[..n]);
                let text = String::from_utf8_lossy(&got);
                let done = text.split_once("\r\n\r\n").is_some_and(|(head, body)| {
                    let len = head.lines().find_map(|l| l.strip_prefix("Content-Length: ")).and_then(|v| v.parse::<usize>().ok()).unwrap_or(0);
                    body.len() >= len
                });
                if n == 0 || done {
                    break;
                }
            }
            s.write_all(reply.as_bytes()).unwrap();
            String::from_utf8(got).unwrap()
        });
        (addr, handle)
    }

    #[test]
    fn requests_carry_the_login_and_the_header_the_site_demands_of_a_post() {
        let (addr, server) = serve_once("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: 52\r\n\r\n{\"ok\":true,\"result\":\"Command sent to the car (...)\"}\n");
        let web = Web::new(&addr, "secret-token");
        let reply = web.drive("start", Some("loop"), None, None).unwrap();
        assert_eq!(reply.status, 200);
        assert!(reply.body.contains(result_text("sent").unwrap()));
        assert_eq!(json_field(&reply.body, "result").as_deref(), Some("Command sent to the car (...)"));
        assert_eq!(json_field(&reply.body, "ok").as_deref(), Some("true"));
        let sent = server.join().unwrap();
        assert!(sent.starts_with("POST /api/drive HTTP/1.1\r\n"), "{sent}");
        assert!(sent.contains("Authorization: Basic Y2FyOnNlY3JldC10b2tlbg==\r\n") && sent.contains("X-Car-Request: 1\r\n"));
        assert!(sent.ends_with("\r\n\r\n{\"action\":\"start\",\"route\":\"loop\"}"), "{sent}");

        let (addr, server) = serve_once("HTTP/1.1 409 Conflict\r\nTransfer-Encoding: chunked\r\n\r\n8\r\n{\"error\"\r\n9\r\n:\"wait\"}\n\r\n0\r\n\r\n");
        let reply = Web::new(&addr, "secret-token").status().unwrap();
        assert_eq!(reply, Reply { status: 409, body: "{\"error\":\"wait\"}\n".into() });
        let sent = server.join().unwrap();
        assert!(sent.starts_with("GET /api/status HTTP/1.1\r\n") && !sent.contains("X-Car-Request"));
    }

    #[test]
    fn every_route_format_is_one_the_cars_own_parser_reads_back() {
        let points = [(32.8812000, -117.2354000), (32.8812000, -117.2350794), (32.8813353, -117.2350794)];
        for format in [RouteFormat::Latlon, RouteFormat::Google, RouteFormat::Gpx, RouteFormat::Geojson] {
            let text = route_text(&points, format, "test");
            let route = robocar_autonomy::route::parse(&text, "test").unwrap_or_else(|e| panic!("{format:?}: {e:?}\n{text}"));
            assert_eq!(route.waypoints.len(), 3, "{format:?}");
            for (w, p) in route.waypoints.iter().zip(points) {
                assert!((w.lat - p.0).abs() < 1e-6 && (w.lon - p.1).abs() < 1e-6, "{format:?}: {w:?} for {p:?}");
            }
        }
    }

    #[test]
    fn the_controller_reports_its_state_on_connection_and_then_only_changes() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("js0");
        let mut joy = Joystick::create(&path).unwrap();
        // The node's side: a non-blocking reader of the same FIFO.
        let mut node = File::options().read(true).custom_flags_nonblock().open(&path).unwrap();
        let read_events = |node: &mut File| {
            let mut buf = [0u8; 4096];
            let n = node.read(&mut buf).unwrap_or(0);
            buf[..n].chunks(8).map(|e| (i16::from_ne_bytes([e[4], e[5]]), e[6], e[7])).collect::<Vec<_>>()
        };
        let init = read_events(&mut node);
        assert_eq!(init.len(), 19);
        assert!(init.iter().all(|e| e.1 & JS_INIT != 0));
        assert_eq!(init[2], (-32767, JS_AXIS | JS_INIT, 2));
        joy.set(100, Some(1.0), Some(0.5), Some(true), None).unwrap();
        assert_eq!(read_events(&mut node), vec![(-32767, JS_AXIS, 1), (-16384, JS_AXIS, 3), (1, JS_BUTTON, 4)]);
        joy.set(200, Some(1.0), Some(-1.0), Some(true), Some(true)).unwrap();
        assert_eq!(read_events(&mut node), vec![(32767, JS_AXIS, 3), (1, JS_BUTTON, 5)]);
        joy.disconnect();
        assert!(!path.exists() && !joy.present());
        joy.set(300, Some(0.0), None, None, None).unwrap();
        joy.connect().unwrap();
        assert!(path.exists());
    }

    trait NonBlock {
        fn custom_flags_nonblock(&mut self) -> &mut Self;
    }

    impl NonBlock for std::fs::OpenOptions {
        fn custom_flags_nonblock(&mut self) -> &mut Self {
            use std::os::unix::fs::OpenOptionsExt;
            self.custom_flags(libc::O_NONBLOCK)
        }
    }

    #[test]
    fn a_child_process_is_found_by_the_node_name_on_its_command_line() {
        // A shell that waits for a line on its standard input (a builtin: no process of
        // its own), with a node's arguments after the script.
        let mut child = std::process::Command::new("sh")
            .args(["-c", "read line", "sh", "--ros-args", "-r", "__node:=lidar"])
            .stdin(std::process::Stdio::piped())
            .spawn()
            .unwrap();
        std::thread::sleep(Duration::from_millis(100));
        let me = std::process::id();
        assert_eq!(node_pid(me, "lidar"), Some(child.id()));
        assert_eq!(node_pid(me, "gps"), None);
        assert!(nodes_of(me).contains(&("lidar".to_string(), child.id())));
        signal(child.id(), libc::SIGKILL).unwrap();
        child.wait().unwrap();
        assert_eq!(node_pid(me, "lidar"), None);
    }
}
