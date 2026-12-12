//! The website's live camera view, black box: `/camera.mjpg` and `/camera.jpg` from the
//! real server, fed frames as the app's detector loop feeds them (`LatestFrame`).

mod common;

use std::io::{ErrorKind, Read, Write};
use std::net::TcpStream;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use common::*;
use image::{Rgb, RgbImage};
use robocar_audio::camera::{CameraFeed, FeedConfig, LatestFrame, Timing};
use robocar_core::drive::SimSnapshot;
use robocar_core::msgs::{Detection, Detections};

const BOUNDARY: &str = "robocarframe";

fn feed_site(tag: &str, cfg: FeedConfig, timing: Option<Timing>) -> (Site, Arc<LatestFrame>) {
    feed_site_with(tag, cfg, timing, SiteOptions::default(), |f| f)
}

fn feed_site_with(tag: &str, cfg: FeedConfig, timing: Option<Timing>, o: SiteOptions, more: impl FnOnce(CameraFeed) -> CameraFeed) -> (Site, Arc<LatestFrame>) {
    let frames = Arc::new(LatestFrame::default());
    let mut feed = CameraFeed::new(cfg, frames.clone());
    if let Some(t) = timing {
        feed = feed.with_timing(t);
    }
    let site = site_with(tag, SiteOptions { camera: Some(Arc::new(more(feed))), ..o });
    (site, frames)
}

fn picture() -> Arc<RgbImage> {
    Arc::new(RgbImage::from_fn(640, 480, |x, y| Rgb([(x / 3) as u8, (y / 2) as u8, 90])))
}

fn person() -> Detections {
    let o = Detection { class_name: "person".into(), score: 0.9, x1: 100.0, y1: 100.0, x2: 300.0, y2: 400.0, distance: 3.0, bearing: 0.0, x: f32::NAN, y: f32::NAN, in_path: true, distance_sigma: f32::NAN, range_method: Default::default(), ground_distance: f32::NAN };
    Detections { stamp: Instant::now(), width: 640, height: 480, inference_ms: 30.0, objects: vec![o] }
}

/// Sets a frame `fps` times a second until dropped; counts them.
struct Camera {
    stop: Arc<AtomicBool>,
    pub count: Arc<AtomicU64>,
    thread: Option<thread::JoinHandle<()>>,
}

impl Camera {
    fn run(frames: Arc<LatestFrame>, fps: f64) -> Camera {
        let stop = Arc::new(AtomicBool::new(false));
        let count = Arc::new(AtomicU64::new(0));
        let (s, c) = (stop.clone(), count.clone());
        let image = picture();
        let thread = thread::spawn(move || {
            while !s.load(Ordering::SeqCst) {
                frames.set(image.clone(), Instant::now(), Some(person()));
                c.fetch_add(1, Ordering::SeqCst);
                thread::sleep(Duration::from_secs_f64(1.0 / fps));
            }
        });
        Camera { stop, count, thread: Some(thread) }
    }

    fn frames(&self) -> u64 {
        self.count.load(Ordering::SeqCst)
    }
}

impl Drop for Camera {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// An MJPEG client reading parts off the stream (de-chunked).
struct Stream {
    c: TcpStream,
    /// As received.
    raw: Vec<u8>,
    /// The body, de-chunked.
    buf: Vec<u8>,
    chunked: bool,
    /// The zero chunk came (or the connection closed).
    ended: bool,
    head: Reply,
}

/// What came of reading the next part.
#[derive(Debug)]
enum Got {
    Part(Vec<u8>),
    End,
}

fn find(hay: &[u8], needle: &[u8]) -> Option<usize> {
    hay.windows(needle.len()).position(|w| w == needle)
}

impl Stream {
    fn open(port: u16, headers: &[(&str, &str)]) -> Result<Stream, Reply> {
        let mut c = TcpStream::connect(("127.0.0.1", port)).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(10))).unwrap();
        let mut req = String::from("GET /camera.mjpg HTTP/1.1\r\n");
        if !headers.iter().any(|(k, _)| k.eq_ignore_ascii_case("host")) {
            req += "Host: 127.0.0.1:8000\r\n";
        }
        for (k, v) in headers {
            req += &format!("{k}: {v}\r\n");
        }
        req += "\r\n";
        c.write_all(req.as_bytes()).unwrap();
        let mut s = Stream { c, raw: Vec::new(), buf: Vec::new(), chunked: false, ended: false, head: Reply { status: 0, headers: Vec::new(), body: Vec::new() } };
        while find(&s.raw, b"\r\n\r\n").is_none() {
            assert!(s.read_raw(), "the connection closed before the head");
        }
        let end = find(&s.raw, b"\r\n\r\n").unwrap();
        let (head, _) = parse_reply(&s.raw[..end + 4], true).unwrap();
        s.raw.drain(..end + 4);
        if head.status != 200 {
            // A plain reply (the connection stays open): its body by its length.
            let len: usize = head.header("Content-Length").unwrap().parse().unwrap();
            while s.raw.len() < len {
                assert!(s.read_raw());
            }
            return Err(Reply { body: s.raw[..len].to_vec(), ..head });
        }
        s.chunked = head.header("Transfer-Encoding") == Some("chunked");
        assert!(s.chunked, "an HTTP/1.1 stream is chunked, so that its end shows");
        s.head = head;
        // The first boundary comes with the head.
        let first = format!("--{BOUNDARY}\r\n");
        while s.buf.len() < first.len() {
            assert!(s.fill());
        }
        assert!(s.buf.starts_with(first.as_bytes()), "{:?}", String::from_utf8_lossy(&s.buf));
        s.buf.drain(..first.len());
        Ok(s)
    }

    fn read_raw(&mut self) -> bool {
        let mut chunk = [0u8; 16384];
        match self.c.read(&mut chunk) {
            Ok(0) => false,
            Ok(n) => {
                self.raw.extend_from_slice(&chunk[..n]);
                true
            }
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => panic!("the stream sent nothing for 10 s"),
            Err(_) => false,
        }
    }

    /// More of the body into `buf`; false at its end.
    fn fill(&mut self) -> bool {
        loop {
            if self.ended {
                return false;
            }
            if let Some(i) = find(&self.raw, b"\r\n") {
                let size = usize::from_str_radix(std::str::from_utf8(&self.raw[..i]).unwrap().trim(), 16).expect("a chunk size");
                if size == 0 {
                    self.ended = true;
                    return false;
                }
                if self.raw.len() >= i + 4 + size {
                    self.buf.extend_from_slice(&self.raw[i + 2..i + 2 + size]);
                    assert_eq!(&self.raw[i + 2 + size..i + 4 + size], b"\r\n");
                    self.raw.drain(..i + 4 + size);
                    return true;
                }
            }
            if !self.read_raw() {
                self.ended = true;
            }
        }
    }

    /// The next part's JPEG; its headers must be a JPEG's with its size, and the closing
    /// boundary must follow it.
    fn next(&mut self) -> Got {
        while find(&self.buf, b"\r\n\r\n").is_none() {
            if !self.fill() {
                assert!(self.buf.is_empty(), "the stream ended in a part's head: {:?}", String::from_utf8_lossy(&self.buf));
                return Got::End;
            }
        }
        let end = find(&self.buf, b"\r\n\r\n").unwrap();
        let head = String::from_utf8_lossy(&self.buf[..end]).into_owned();
        let mut len = None;
        let mut ctype = None;
        for line in head.split("\r\n") {
            let (k, v) = line.split_once(':').unwrap_or_else(|| panic!("part header {line:?}"));
            match k.trim().to_ascii_lowercase().as_str() {
                "content-length" => len = Some(v.trim().parse::<usize>().unwrap()),
                "content-type" => ctype = Some(v.trim().to_string()),
                _ => {}
            }
        }
        assert_eq!(ctype.as_deref(), Some("image/jpeg"), "{head}");
        let len = len.expect("each part carries its size");
        let tail = format!("\r\n--{BOUNDARY}\r\n");
        while self.buf.len() < end + 4 + len + tail.len() {
            assert!(self.fill(), "the stream ended in a part");
        }
        let jpeg = self.buf[end + 4..end + 4 + len].to_vec();
        assert_eq!(&self.buf[end + 4 + len..end + 4 + len + tail.len()], tail.as_bytes());
        self.buf.drain(..end + 4 + len + tail.len());
        Got::Part(jpeg)
    }

    fn part(&mut self) -> Vec<u8> {
        match self.next() {
            Got::Part(p) => p,
            Got::End => panic!("the stream ended"),
        }
    }
}

fn decode(jpeg: &[u8]) -> RgbImage {
    image::load_from_memory_with_format(jpeg, image::ImageFormat::Jpeg).expect("a valid JPEG").to_rgb8()
}

fn settles(secs: f64, f: impl Fn() -> bool) -> bool {
    let until = Instant::now() + Duration::from_secs_f64(secs);
    while Instant::now() < until {
        if f() {
            return true;
        }
        thread::sleep(Duration::from_millis(20));
    }
    f()
}

#[test]
fn the_stream_is_multipart_jpeg_scaled_down_with_the_boxes_drawn() {
    let (s, frames) = feed_site("mjpeg", FeedConfig::default(), None);
    let cam = Camera::run(frames, 20.0);
    // A stream opened before the first frame starts with the "no camera picture" placeholder
    // (a busy machine can start the camera thread late).
    assert!(settles(5.0, || cam.frames() > 0), "the test camera never sent a frame");
    let mut st = Stream::open(s.port, &[]).unwrap();
    assert_eq!(st.head.header("Content-Type"), Some("multipart/x-mixed-replace; boundary=robocarframe"));
    assert_eq!(st.head.header("Cache-Control"), Some("no-store"));
    assert_eq!(st.head.header("X-Content-Type-Options"), Some("nosniff"));
    assert_eq!(st.head.header("Cross-Origin-Resource-Policy"), Some("same-origin"));
    assert!(st.head.header("Access-Control-Allow-Origin").is_none());
    for _ in 0..5 {
        let img = decode(&st.part());
        assert_eq!(img.dimensions(), (320, 240));
        // The person's box (100..300 x 100..400 at 640x480), red, on its left edge.
        let p = img.get_pixel(50, 120);
        assert!(p[0] > 200 && p[1] < 140 && p[2] < 140, "{p:?}");
    }
    assert_eq!(s.camera.viewers(), 1);
    drop(st);
    assert!(settles(3.0, || s.camera.viewers() == 0), "a viewer that left keeps its place");
}

#[test]
fn the_page_shows_the_view_and_the_still_works() {
    let (s, frames) = feed_site("still", FeedConfig::default(), None);
    let page = s.page();
    assert!(page.contains("<img class=\"cam\" src=\"/camera.mjpg\""), "{page}");
    assert!(page.contains("<a href=\"#camera\">Camera</a>") && page.contains("<a href=\"/camera.jpg\">Open a still</a>"));
    assert!(page.contains("no password"));
    let csp = s.get("/").header("Content-Security-Policy").unwrap().to_string();
    assert!(csp.contains("img-src 'self'"), "{csp}");
    // No picture yet: 503, said in words.
    let r = s.get("/camera.jpg");
    assert_eq!(r.status, 503);
    assert!(r.text().contains("No camera picture"), "{}", r.text());
    frames.set(picture(), Instant::now(), Some(person()));
    let r = s.get("/camera.jpg");
    assert_eq!(r.status, 200);
    assert_eq!(r.header("Content-Type"), Some("image/jpeg"));
    assert_eq!(r.header("Cache-Control"), Some("no-store"));
    assert_eq!(r.header("X-Content-Type-Options"), Some("nosniff"));
    assert_eq!(r.header("Cross-Origin-Resource-Policy"), Some("same-origin"));
    assert_eq!(decode(&r.body).dimensions(), (320, 240));
    // The same frame again is not encoded again.
    assert_eq!(s.get("/camera.jpg").body, r.body);
    assert_eq!(s.camera.encodes(), 1);
    let head = raw(s.port, &request("HEAD", "/camera.jpg", &[], b""));
    assert_eq!((head.status, head.body.len()), (200, 0));
    let head = raw(s.port, &request("HEAD", "/camera.mjpg", &[], b""));
    assert_eq!(head.status, 200);
    assert!(head.header("Content-Type").unwrap().starts_with("multipart/x-mixed-replace"));
    // Only GET and HEAD; a post from elsewhere is refused before that.
    for path in ["/camera.jpg", "/camera.mjpg"] {
        assert_eq!(raw(s.port, &request("POST", path, &[("X-Car-Request", "1")], b"")).status, 405, "{path}");
        assert_eq!(raw(s.port, &request("PUT", path, &[], b"")).status, 405, "{path}");
        assert_eq!(raw(s.port, &request("POST", path, &[("Origin", "http://evil.example")], b"")).status, 403, "{path}");
    }
    frames.clear();
    assert_eq!(s.get("/camera.jpg").status, 503);
}

#[test]
fn the_rate_stays_within_the_cap() {
    let (s, frames) = feed_site("rate", FeedConfig { fps: 5.0, ..FeedConfig::default() }, None);
    let _cam = Camera::run(frames, 30.0);
    let mut st = Stream::open(s.port, &[]).unwrap();
    st.part();
    let start = Instant::now();
    let mut n = 0;
    while start.elapsed() < Duration::from_secs(3) {
        st.part();
        n += 1;
    }
    let secs = start.elapsed().as_secs_f64();
    assert!(n as f64 <= 5.0 * secs + 1.0, "{n} pictures in {secs:.2} s");
    assert!(n as f64 >= 5.0 * secs * 0.6, "only {n} pictures in {secs:.2} s");
}

#[test]
fn each_frame_is_encoded_once_however_many_watch() {
    // Frames slower than the cap: every frame goes to every viewer, encoded once.
    let (s, frames) = feed_site("once", FeedConfig { fps: 10.0, ..FeedConfig::default() }, None);
    let readers: Vec<_> = (0..3)
        .map(|_| {
            let mut st = Stream::open(s.port, &[]).unwrap();
            thread::spawn(move || {
                let mut n = 0;
                let start = Instant::now();
                while start.elapsed() < Duration::from_millis(3000) {
                    st.part();
                    n += 1;
                }
                n
            })
        })
        .collect();
    let cam = Camera::run(frames, 4.0);
    let got: Vec<u32> = readers.into_iter().map(|r| r.join().unwrap()).collect();
    let (made, encodes) = (cam.frames(), s.camera.encodes());
    drop(cam);
    assert!(encodes <= made, "{encodes} encodings of {made} frames");
    for n in &got {
        assert!(*n as u64 + 3 >= encodes, "a viewer got {n} pictures of {encodes} ({got:?})");
    }
    assert!(encodes >= 8, "{encodes}");

    // Frames faster than the cap: at most `fps` encodings a second, for all the viewers.
    let (s, frames) = feed_site("cap3", FeedConfig { fps: 5.0, ..FeedConfig::default() }, None);
    let _cam = Camera::run(frames, 30.0);
    let mut streams: Vec<Stream> = (0..3).map(|_| Stream::open(s.port, &[]).unwrap()).collect();
    let start = Instant::now();
    let base = s.camera.encodes();
    let mut parts = 0;
    while start.elapsed() < Duration::from_secs(3) {
        for st in &mut streams {
            st.part();
            parts += 1;
        }
    }
    let secs = start.elapsed().as_secs_f64();
    let encodes = s.camera.encodes() - base;
    assert!(encodes as f64 <= 5.0 * secs + 2.0, "{encodes} encodings in {secs:.2} s for 3 viewers");
    assert!(parts as f64 >= 3.0 * 5.0 * secs * 0.6, "{parts} pictures in {secs:.2} s");
}

#[test]
fn over_the_cap_the_next_viewer_gets_503_until_one_leaves() {
    let (s, frames) = feed_site("cap", FeedConfig { viewers: 3, ..FeedConfig::default() }, None);
    let _cam = Camera::run(frames, 15.0);
    let mut streams: Vec<Stream> = (0..3).map(|_| Stream::open(s.port, &[]).unwrap()).collect();
    for st in &mut streams {
        st.part();
    }
    let r = Stream::open(s.port, &[]).err().expect("a fourth viewer");
    assert_eq!(r.status, 503);
    assert!(r.text().contains("At most 3 people"), "{}", r.text());
    assert_eq!(r.header("Cache-Control"), Some("no-store"));
    assert_eq!(s.camera.viewers(), 3);
    // One leaves (closes the connection): its place is free again soon.
    streams.pop();
    assert!(settles(3.0, || s.camera.viewers() == 2), "viewers: {}", s.camera.viewers());
    let mut again = Stream::open(s.port, &[]).expect("a place came free");
    again.part();
    // The still is not counted.
    assert_eq!(s.get("/camera.jpg").status, 200);
}

#[test]
fn without_frames_placeholders_come_and_the_stream_ends() {
    let timing = Timing { no_picture_after: Duration::from_millis(300), placeholder_every: Duration::from_millis(300), give_up_after: Duration::from_secs(2) };
    let (s, frames) = feed_site("noframes", FeedConfig::default(), Some(timing));
    // No camera at all: a placeholder at once, again and again, then the end.
    let start = Instant::now();
    let mut st = Stream::open(s.port, &[]).unwrap();
    let first = decode(&st.part());
    assert!(start.elapsed() < Duration::from_secs(1));
    assert_eq!(first.dimensions(), (320, 240));
    let mut n = 1;
    while let Got::Part(p) = st.next() {
        decode(&p);
        n += 1;
    }
    let took = start.elapsed();
    assert!(n >= 4, "{n} placeholders");
    assert!(took >= Duration::from_secs(2) && took < Duration::from_secs(4), "ended after {took:?}");
    assert!(settles(1.0, || s.camera.viewers() == 0));
    assert_eq!(s.camera.encodes(), 0);

    // Frames that stop: the last one, then placeholders after `no_picture_after`.
    frames.set(picture(), Instant::now(), None);
    let mut st = Stream::open(s.port, &[]).unwrap();
    let real = st.part();
    let stopped = Instant::now();
    let next = st.part();
    assert_ne!(next, real);
    assert!(stopped.elapsed() >= Duration::from_millis(250), "{:?}", stopped.elapsed());
    // The camera says it has nothing: a placeholder at once.
    frames.set(picture(), Instant::now(), None);
    let mut st = Stream::open(s.port, &[]).unwrap();
    st.part();
    frames.clear();
    let cleared = Instant::now();
    st.part();
    assert!(cleared.elapsed() < Duration::from_millis(600), "{:?}", cleared.elapsed());
}

#[test]
fn a_stream_outlives_the_idle_limit_while_pictures_flow() {
    let limits = robocar_audio::web::ServerLimits { io_timeout: Some(Duration::from_secs(1)), ..Default::default() };
    let (s, frames) = feed_site_with("idle", FeedConfig::default(), None, SiteOptions { limits: Some(limits), ..Default::default() }, |f| f);
    let _cam = Camera::run(frames, 10.0);
    let mut st = Stream::open(s.port, &[]).unwrap();
    let start = Instant::now();
    while start.elapsed() < Duration::from_millis(2500) {
        st.part();
    }
}

#[test]
fn going_to_the_background_or_closing_ends_the_streams() {
    let paused = Arc::new(AtomicBool::new(false));
    let p = paused.clone();
    let (s, frames) = feed_site_with("paused", FeedConfig::default(), None, SiteOptions::default(), move |f| f.with_paused(move || p.load(Ordering::SeqCst)));
    let _cam = Camera::run(frames, 15.0);
    let mut st = Stream::open(s.port, &[]).unwrap();
    st.part();
    paused.store(true, Ordering::SeqCst);
    let asked = Instant::now();
    // What was under way, the "in the background" picture, then the end.
    let mut n = 0;
    while let Got::Part(p) = st.next() {
        decode(&p);
        n += 1;
    }
    assert!(n <= 3 && asked.elapsed() < Duration::from_secs(1), "{n} parts, {:?}", asked.elapsed());
    assert_eq!(s.get("/camera.jpg").status, 503);
    assert_eq!(Stream::open(s.port, &[]).ok().map(|mut st| matches!(st.next(), Got::Part(_)) && matches!(st.next(), Got::End)), Some(true));
    paused.store(false, Ordering::SeqCst);

    let mut st = Stream::open(s.port, &[]).unwrap();
    st.part();
    s.camera.close();
    let asked = Instant::now();
    while let Got::Part(_) = st.next() {}
    assert!(asked.elapsed() < Duration::from_secs(1), "{:?}", asked.elapsed());
    assert_eq!(Stream::open(s.port, &[]).err().map(|r| r.status), Some(503));
}

#[test]
fn a_public_dns_name_gets_no_picture() {
    let (s, frames) = feed_site("host", FeedConfig::default(), None);
    let cam = Camera::run(frames, 15.0);
    for host in ["evil.example:8000", "car.attacker.com"] {
        let r = Stream::open(s.port, &[("Host", host)]).err().expect("refused");
        assert_eq!(r.status, 403, "{host}");
        assert_eq!(raw(s.port, &request("GET", "/camera.jpg", &[("Host", host)], b"")).status, 403, "{host}");
    }
    assert_eq!(s.camera.viewers(), 0);
    assert_eq!(s.camera.encodes(), 0);
    // By the phone's address or a local name it works, once there is a picture (a busy
    // machine can start the test camera late: a still before it is a 503).
    assert!(settles(5.0, || cam.frames() > 0), "the test camera never sent a frame");
    for host in ["192.168.1.23:8000", "phone.local:8000", "[fe80::1]:8000"] {
        assert_eq!(raw(s.port, &request("GET", "/camera.jpg", &[("Host", host)], b"")).status, 200, "{host}");
    }
}

#[test]
fn turned_off_both_answer_404_and_the_page_says_so() {
    let (s, frames) = feed_site("off", FeedConfig { enabled: false, ..FeedConfig::default() }, None);
    frames.set(picture(), Instant::now(), None);
    for path in ["/camera.mjpg", "/camera.jpg"] {
        let r = s.get(path);
        assert_eq!(r.status, 404, "{path}");
        assert!(r.text().contains("camera_feed = false"), "{}", r.text());
    }
    assert_eq!(raw(s.port, &request("HEAD", "/camera.mjpg", &[], b"")).status, 404);
    let page = s.page();
    assert!(!page.contains("/camera.mjpg") && page.contains("The live camera view is turned off"), "{page}");
    assert_eq!(s.camera.encodes(), 0);
}

#[test]
fn the_simulation_is_marked() {
    let (s, frames) = feed_site("sim", FeedConfig::default(), None);
    frames.set(Arc::new(RgbImage::from_pixel(640, 480, Rgb([0, 0, 0]))), Instant::now(), None);
    *s.car.sim.lock().unwrap() = Some(SimSnapshot { active: true, available: true, real_camera: false, ..SimSnapshot::default() });
    let img = decode(&s.get("/camera.jpg").body);
    // The purple band across the top.
    let p = img.get_pixel(300, 10);
    assert!(p[0] > 80 && p[2] > 180 && p[1] < 110, "{p:?}");
    let page = s.page();
    assert!(page.contains("SIMULATION with <code>real_camera = false</code>"), "{page}");
}

#[test]
fn the_emergency_stop_answers_while_the_most_streams_run() {
    let (s, frames) = feed_site("estop", FeedConfig { viewers: 3, fps: 30.0, ..FeedConfig::default() }, None);
    let _cam = Camera::run(frames, 30.0);
    let stop = Arc::new(AtomicBool::new(false));
    let readers: Vec<_> = (0..3)
        .map(|_| {
            let mut st = Stream::open(s.port, &[]).unwrap();
            let stop = stop.clone();
            thread::spawn(move || {
                let mut n = 0;
                while !stop.load(Ordering::SeqCst) {
                    st.part();
                    n += 1;
                }
                n
            })
        })
        .collect();
    // And one that reads nothing (its picture waits in the socket).
    let stalled = Stream::open(s.port, &[]);
    assert!(stalled.is_err(), "a fourth stream ran");
    thread::sleep(Duration::from_millis(300));
    let mut worst = Duration::ZERO;
    for _ in 0..20 {
        let asked = Instant::now();
        assert_eq!(s.api("/api/drive", r#"{"action":"estop"}"#).status, 200);
        worst = worst.max(asked.elapsed());
        let asked = Instant::now();
        assert_eq!(s.get("/").status, 200);
        assert_eq!(s.get("/api/status").status, 200);
        worst = worst.max(asked.elapsed() / 2);
        thread::sleep(Duration::from_millis(100));
    }
    assert!(worst < Duration::from_secs(1), "the emergency stop took up to {worst:?}");
    assert_eq!(s.car.log().len(), 20);
    stop.store(true, Ordering::SeqCst);
    // The streams ran all along.
    for r in readers {
        let n = r.join().unwrap();
        assert!(n >= 10, "a stream sent {n} pictures");
    }
}
