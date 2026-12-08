//! The website's live camera view: `GET /camera.mjpg` (an MJPEG stream, which an `<img>`
//! shows without any script) and `GET /camera.jpg` (the current picture alone).
//!
//! The phone's detector loop hands each frame it has looked at, with what it found in it,
//! to a [`LatestFrame`]: a lock, an `Arc` and a clone of the detections, nothing more (no
//! scaling and no encoding on the camera's thread). The website's [`CameraFeed`] makes the
//! JPEGs on its own threads, and only while someone watches: each new frame is scaled down,
//! boxed and encoded at most once, whatever the number of viewers, and at most `fps` times
//! a second in all; every viewer's thread sends that one JPEG. At most `viewers` streams run
//! at once (one more is answered 503).
//!
//! A stream ends when its client goes away (a write fails), when the feed is closed
//! ([`CameraFeed::close`]), when the app goes to the background (the `paused` hook) and
//! after a minute without a camera picture. Without a picture it sends a placeholder that
//! says so, again every 2 s, so it never waits on a dead client for long.

use std::io::{self, Write};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, OnceLock};
use std::thread;
use std::time::{Duration, Instant};

use image::codecs::jpeg::JpegEncoder;
use image::{Rgb, RgbImage};
use robocar_core::drive::SimSnapshot;
use robocar_core::msgs::{Detection, Detections};
use tiny_http::{Header, Request, Response};

/// The paths of the stream and of the still.
pub const STREAM_PATH: &str = "/camera.mjpg";
pub const STILL_PATH: &str = "/camera.jpg";
const BOUNDARY: &str = "robocarframe";

/// The `[audio]` keys of the camera view (`camera_feed*`), checked (see
/// `AudioConfig::checked`).
#[derive(Clone, Debug, PartialEq)]
pub struct FeedConfig {
    /// Serve the view at all.
    pub enabled: bool,
    /// Width of the pictures sent, px (never more than the camera's).
    pub width: u32,
    /// JPEG quality, 1..100.
    pub quality: u8,
    /// Most pictures a second, for all viewers together.
    pub fps: f64,
    /// Most streams at once.
    pub viewers: usize,
}

impl Default for FeedConfig {
    fn default() -> Self {
        FeedConfig { enabled: true, width: 320, quality: 70, fps: 5.0, viewers: 3 }
    }
}

/// One camera frame as the detector saw it.
#[derive(Clone, Debug)]
pub struct Frame {
    /// The upright picture.
    pub image: Arc<RgbImage>,
    /// When it was taken.
    pub stamp: Instant,
    /// What the detector found in it (boxes in `image`'s pixels).
    pub detections: Option<Detections>,
    /// Counts up with every frame set.
    pub seq: u64,
}

#[derive(Default)]
struct Slot {
    seq: u64,
    frame: Option<Frame>,
}

/// The camera's newest frame, set by whoever has the camera (the app's detector loop; the
/// host example's test pattern) and read by the website. Setting it costs a lock and two
/// clones (an `Arc` and the detections).
#[derive(Default)]
pub struct LatestFrame {
    slot: Mutex<Slot>,
    changed: Condvar,
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|p| p.into_inner())
}

impl LatestFrame {
    pub fn set(&self, image: Arc<RgbImage>, stamp: Instant, detections: Option<Detections>) {
        let mut slot = lock(&self.slot);
        slot.seq += 1;
        slot.frame = Some(Frame { image, stamp, detections, seq: slot.seq });
        drop(slot);
        self.changed.notify_all();
    }

    /// No picture now (the camera is closed or gives nothing).
    pub fn clear(&self) {
        lock(&self.slot).frame = None;
        self.changed.notify_all();
    }

    pub fn latest(&self) -> Option<Frame> {
        lock(&self.slot).frame.clone()
    }

    /// Wait up to `wait` for a frame newer than `after`.
    pub fn wait_newer(&self, after: u64, wait: Duration) -> Option<Frame> {
        let slot = lock(&self.slot);
        let (slot, _) = self.changed.wait_timeout_while(slot, wait, |s| s.frame.as_ref().is_none_or(|f| f.seq <= after)).unwrap_or_else(|p| p.into_inner());
        slot.frame.clone().filter(|f| f.seq > after)
    }
}

/// What is drawn over the picture besides the boxes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Overlay {
    /// The simulator is on: a SIMULATION band.
    pub simulating: bool,
    /// While simulating, whether the car uses this camera (`[simulator] real_camera`).
    pub real_camera: bool,
}

impl Overlay {
    pub fn of(sim: Option<&SimSnapshot>) -> Overlay {
        sim.filter(|s| s.active).map_or_else(Overlay::default, |s| Overlay { simulating: true, real_camera: s.real_camera })
    }
}

/// How long a stream goes without a camera picture: the first placeholder (after a frame,
/// when the frames stop coming without the camera saying so), placeholders again, the end.
#[derive(Clone, Copy, Debug)]
pub struct Timing {
    pub no_picture_after: Duration,
    pub placeholder_every: Duration,
    pub give_up_after: Duration,
}

impl Default for Timing {
    fn default() -> Self {
        Timing { no_picture_after: Duration::from_secs(3), placeholder_every: Duration::from_secs(2), give_up_after: Duration::from_secs(60) }
    }
}

/// An encoded picture.
#[derive(Debug)]
pub struct Jpeg {
    /// The frame's `seq` (0: a placeholder).
    pub seq: u64,
    pub bytes: Vec<u8>,
}

#[derive(Default)]
struct Encoded {
    jpeg: Option<Arc<Jpeg>>,
    at: Option<Instant>,
}

enum Next {
    /// A picture newer than the viewer's.
    Picture(Arc<Jpeg>),
    /// There is a newer frame, but the rate limit allows its encoding only after this.
    Wait(Duration),
    /// The viewer has the newest frame.
    Unchanged,
    /// The camera gives no picture.
    NoPicture,
}

#[derive(Clone, Copy)]
enum Placeholder {
    NoPicture,
    Paused,
    GaveUp,
}

/// The longest a stream's thread sleeps before it looks again at the feed's state.
const SLICE: Duration = Duration::from_millis(200);

/// The website's camera view: the shared encoder and the viewers' count.
pub struct CameraFeed {
    cfg: FeedConfig,
    source: Arc<LatestFrame>,
    paused: Box<dyn Fn() -> bool + Send + Sync>,
    timing: Timing,
    encoded: Mutex<Encoded>,
    viewers: AtomicUsize,
    encodes: AtomicU64,
    closed: AtomicBool,
    placeholders: [OnceLock<Arc<Jpeg>>; 3],
}

impl Default for CameraFeed {
    /// The default settings, on a camera that never gives a picture.
    fn default() -> Self {
        CameraFeed::new(FeedConfig::default(), Arc::default())
    }
}

/// A viewer's place, given back when dropped.
struct Viewer<'a>(&'a AtomicUsize);

impl Drop for Viewer<'_> {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Ordering::SeqCst);
    }
}

fn header(name: &str, value: &str) -> Header {
    Header::from_bytes(name, value).expect("static header is valid")
}

/// The headers of every camera reply: not kept, not sniffed, and not for other sites'
/// pages (they cannot even show it in an `<img>`; their scripts could never read it).
const HEADERS: [(&str, &str); 4] = [("Cache-Control", "no-store"), ("X-Content-Type-Options", "nosniff"), ("Cross-Origin-Resource-Policy", "same-origin"), ("Pragma", "no-cache")];

impl CameraFeed {
    pub fn new(cfg: FeedConfig, source: Arc<LatestFrame>) -> CameraFeed {
        CameraFeed {
            cfg,
            source,
            paused: Box::new(|| false),
            timing: Timing::default(),
            encoded: Mutex::default(),
            viewers: AtomicUsize::new(0),
            encodes: AtomicU64::new(0),
            closed: AtomicBool::new(false),
            placeholders: Default::default(),
        }
    }

    /// `paused()` true: the app is in the background; streams end and the still is refused.
    pub fn with_paused(mut self, paused: impl Fn() -> bool + Send + Sync + 'static) -> CameraFeed {
        self.paused = Box::new(paused);
        self
    }

    /// Other times than the defaults without a picture (for tests).
    pub fn with_timing(mut self, timing: Timing) -> CameraFeed {
        self.timing = timing;
        self
    }

    pub fn config(&self) -> &FeedConfig {
        &self.cfg
    }

    pub fn enabled(&self) -> bool {
        self.cfg.enabled
    }

    /// Streams running now.
    pub fn viewers(&self) -> usize {
        self.viewers.load(Ordering::SeqCst)
    }

    /// Camera frames encoded so far (placeholders not counted).
    pub fn encodes(&self) -> u64 {
        self.encodes.load(Ordering::SeqCst)
    }

    /// End every stream (within 0.2 s) and refuse new ones: the website is stopping.
    pub fn close(&self) {
        self.closed.store(true, Ordering::SeqCst);
        self.source.changed.notify_all();
    }

    fn interval(&self) -> Duration {
        Duration::from_secs_f64(1.0 / self.cfg.fps.clamp(0.1, 60.0))
    }

    fn take_viewer(&self) -> Option<Viewer<'_>> {
        let max = self.cfg.viewers;
        self.viewers.fetch_update(Ordering::SeqCst, Ordering::SeqCst, |n| (n < max).then_some(n + 1)).ok().map(|_| Viewer(&self.viewers))
    }

    /// The newest frame's JPEG if it is newer than `after`: encoded here unless it already
    /// is (by another viewer), and only if the last encoding is at least 1/fps old.
    /// Encoding holds the lock, so viewers asking at once wait for that one encoding.
    fn next(&self, after: u64, overlay: &dyn Fn() -> Overlay) -> Next {
        let Some(frame) = self.source.latest() else { return Next::NoPicture };
        let now = Instant::now();
        let mut enc = lock(&self.encoded);
        let since = enc.at.map(|t| now.saturating_duration_since(t));
        let due = since.is_none_or(|s| s >= self.interval());
        if let Some(j) = enc.jpeg.as_ref().filter(|j| j.seq > after && (j.seq >= frame.seq || !due)) {
            return Next::Picture(j.clone());
        }
        if frame.seq <= after {
            return Next::Unchanged;
        }
        if !due {
            return Next::Wait(self.interval().saturating_sub(since.unwrap_or_default()));
        }
        let picture = render(&frame, &self.cfg, overlay());
        let jpeg = Arc::new(Jpeg { seq: frame.seq, bytes: encode(&picture, self.cfg.quality) });
        self.encodes.fetch_add(1, Ordering::SeqCst);
        enc.jpeg = Some(jpeg.clone());
        enc.at = Some(now);
        Next::Picture(jpeg)
    }

    fn placeholder(&self, kind: Placeholder) -> Arc<Jpeg> {
        let (i, lines): (usize, &[&str]) = match kind {
            Placeholder::NoPicture => (0, &["NO CAMERA PICTURE", "(camera off, starting,", "or no permission)"]),
            Placeholder::Paused => (1, &["THE APP IS IN THE", "BACKGROUND: NO CAMERA", "Reload when it is back"]),
            Placeholder::GaveUp => (2, &["NO CAMERA PICTURE", "for a minute:", "reload to try again"]),
        };
        self.placeholders[i].get_or_init(|| Arc::new(Jpeg { seq: 0, bytes: encode(&placeholder_image(self.cfg.width, lines), self.cfg.quality) })).clone()
    }

    /// The current picture for `GET /camera.jpg`: Err is why there is none.
    pub fn still(&self, overlay: &dyn Fn() -> Overlay) -> Result<Arc<Jpeg>, &'static str> {
        if (self.paused)() {
            return Err("The car's app is in the background: no camera picture");
        }
        match self.next(0, overlay) {
            Next::Picture(j) => Ok(j),
            Next::NoPicture | Next::Unchanged | Next::Wait(_) => Err("No camera picture right now (the camera is off, starting, or has no permission)"),
        }
    }

    /// `GET /camera.jpg` (`head`: HEAD, no body).
    pub fn still_reply(&self, head: bool, overlay: &dyn Fn() -> Overlay) -> Response<io::Cursor<Vec<u8>>> {
        match self.still(overlay) {
            Ok(j) => {
                let mut r = Response::from_data(if head { Vec::new() } else { j.bytes.clone() }).with_header(header("Content-Type", "image/jpeg"));
                for (k, v) in HEADERS {
                    r.add_header(header(k, v));
                }
                r
            }
            Err(why) => {
                let mut r = Response::from_string(why).with_status_code(503).with_header(header("Content-Type", "text/plain; charset=utf-8")).with_header(header("Retry-After", "2"));
                for (k, v) in HEADERS {
                    r.add_header(header(k, v));
                }
                r
            }
        }
    }

    /// `HEAD /camera.mjpg`.
    pub fn stream_head_reply(&self) -> Response<io::Cursor<Vec<u8>>> {
        let mut r = Response::from_data(Vec::new()).with_header(header("Content-Type", &format!("multipart/x-mixed-replace; boundary={BOUNDARY}")));
        for (k, v) in HEADERS {
            r.add_header(header(k, v));
        }
        r
    }

    /// `GET /camera.mjpg`: the stream, on this thread, for as long as it lasts (see the
    /// module's documentation); 503 when `viewers` streams run already.
    pub fn stream(&self, request: Request, overlay: &dyn Fn() -> Overlay) {
        let slot = if self.closed.load(Ordering::SeqCst) { None } else { self.take_viewer() };
        let Some(_slot) = slot else {
            let text = format!("At most {} people can watch the camera at once: try again later, or open {STILL_PATH}", self.cfg.viewers);
            let mut r = Response::from_string(text).with_status_code(503).with_header(header("Content-Type", "text/plain; charset=utf-8")).with_header(header("Retry-After", "10"));
            for (k, v) in HEADERS {
                r.add_header(header(k, v));
            }
            let _ = request.respond(r);
            return;
        };
        // HTTP/1.1: chunked, so that the client sees where the stream ends. tiny_http
        // closes a connection only when the client does (or after a request that asked
        // it to); a client keeping it open would wait for an end that never comes.
        // HTTP/1.0: up to the end of the connection, which tiny_http then closes.
        let version = request.http_version();
        let chunked = (version.0, version.1) >= (1, 1);
        let mut out = Body { out: request.into_writer(), chunked };
        let mut head = format!("HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary={BOUNDARY}\r\n");
        for (k, v) in HEADERS {
            head += &format!("{k}: {v}\r\n");
        }
        if chunked {
            head += "Transfer-Encoding: chunked\r\n";
        }
        head += "Connection: close\r\n\r\n";
        // The boundary goes after each picture, not before the next: browsers show a
        // picture when its closing boundary arrives.
        let started = out.out.write_all(head.as_bytes()).is_ok() && out.send(format!("--{BOUNDARY}\r\n").as_bytes()).is_ok();
        if started {
            self.run_stream(&mut out, overlay);
            out.end();
        }
    }

    fn run_stream(&self, out: &mut Body, overlay: &dyn Fn() -> Overlay) {
        let interval = self.interval();
        let t = self.timing;
        let mut sent = 0u64;
        let mut last_part: Option<Instant> = None;
        let mut last_frame = Instant::now();
        let mut placeholder_shown = false;
        loop {
            if self.closed.load(Ordering::SeqCst) {
                return;
            }
            if (self.paused)() {
                let _ = send_part(out, &self.placeholder(Placeholder::Paused).bytes);
                return;
            }
            let now = Instant::now();
            if let Some(due) = last_part.map(|p| p + interval).filter(|due| *due > now) {
                thread::sleep((due - now).min(SLICE));
                continue;
            }
            match self.next(sent, overlay) {
                Next::Picture(j) => {
                    if send_part(out, &j.bytes).is_err() {
                        return;
                    }
                    sent = j.seq;
                    last_part = Some(now);
                    last_frame = now;
                    placeholder_shown = false;
                }
                Next::Wait(d) => thread::sleep(d.min(SLICE)),
                quiet @ (Next::Unchanged | Next::NoPicture) => {
                    let without = now.saturating_duration_since(last_frame);
                    if without >= t.give_up_after {
                        let _ = send_part(out, &self.placeholder(Placeholder::GaveUp).bytes);
                        return;
                    }
                    let due = if placeholder_shown {
                        last_part.is_none_or(|p| now.saturating_duration_since(p) >= t.placeholder_every)
                    } else {
                        matches!(quiet, Next::NoPicture) || without >= t.no_picture_after
                    };
                    if due {
                        if send_part(out, &self.placeholder(Placeholder::NoPicture).bytes).is_err() {
                            return;
                        }
                        last_part = Some(now);
                        placeholder_shown = true;
                    } else {
                        self.source.wait_newer(sent, SLICE);
                    }
                }
            }
        }
    }

    /// The camera's part of the page.
    pub fn page_html(&self, overlay: Overlay) -> String {
        if !self.cfg.enabled {
            return "<p>The live camera view is turned off (<code>camera_feed = false</code> under <code>[audio]</code> in robocar.toml).</p>".into();
        }
        let c = &self.cfg;
        let (w, h) = (c.width, c.width * 3 / 4);
        let fps = format!("{:.1}", c.fps);
        let fps = fps.trim_end_matches('0').trim_end_matches('.');
        let mut s = format!(
            "<img class=\"cam\" src=\"{STREAM_PATH}\" width=\"{w}\" height=\"{h}\" alt=\"Live camera view (not shown: the camera view may already have {} viewers)\">\
<p>Live from the phone's camera, up to {fps} pictures a second, with the detector's boxes: <span class=\"k-person\">people</span>, <span class=\"k-vehicle\">vehicles</span>, <span class=\"k-cone\">traffic cones</span>, <span class=\"k-other\">other things</span>. <a href=\"{STILL_PATH}\">Open a still</a> if the picture does not move. At most {} people can watch at once; anyone on the phone's network can (it has no password): <code>camera_feed = false</code> under <code>[audio]</code> in robocar.toml turns it off.</p>",
            c.viewers, c.viewers
        );
        if overlay.simulating && !overlay.real_camera {
            s += "<p class=\"warn\">SIMULATION with <code>real_camera = false</code>: the car does not use this picture, it sees only the virtual obstacles (none are drawn here).</p>";
        } else if overlay.simulating {
            s += "<p class=\"warn\">SIMULATION: this is the phone's real camera; the virtual obstacles are not drawn.</p>";
        }
        s
    }
}

/// A stream's body on the connection: chunked or not.
struct Body {
    out: Box<dyn Write + Send>,
    chunked: bool,
}

impl Body {
    /// `bytes`, sent now (one chunk).
    fn send(&mut self, bytes: &[u8]) -> io::Result<()> {
        if self.chunked {
            self.out.write_all(format!("{:x}\r\n", bytes.len()).as_bytes())?;
            self.out.write_all(bytes)?;
            self.out.write_all(b"\r\n")?;
        } else {
            self.out.write_all(bytes)?;
        }
        self.out.flush()
    }

    /// The end of the stream.
    fn end(&mut self) {
        if self.chunked {
            let _ = self.out.write_all(b"0\r\n\r\n").and_then(|_| self.out.flush());
        }
    }
}

fn send_part(out: &mut Body, jpeg: &[u8]) -> io::Result<()> {
    let mut part = Vec::with_capacity(jpeg.len() + 96);
    part.extend_from_slice(format!("Content-Type: image/jpeg\r\nContent-Length: {}\r\n\r\n", jpeg.len()).as_bytes());
    part.extend_from_slice(jpeg);
    part.extend_from_slice(format!("\r\n--{BOUNDARY}\r\n").as_bytes());
    out.send(&part)
}

/// What kind of thing a class is, for its colour.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Person,
    Vehicle,
    Cone,
    Other,
}

impl Kind {
    pub fn of(class: &str) -> Kind {
        match class {
            "person" => Kind::Person,
            "car" | "truck" | "bus" | "motorcycle" | "bicycle" | "train" => Kind::Vehicle,
            "traffic cone" => Kind::Cone,
            _ => Kind::Other,
        }
    }

    /// The colours of the website's simulator map (people red, cones orange, others grey),
    /// and blue for vehicles.
    pub fn color(self) -> Rgb<u8> {
        match self {
            Kind::Person => Rgb([255, 92, 92]),
            Kind::Vehicle => Rgb([77, 171, 247]),
            Kind::Cone => Rgb([255, 146, 43]),
            Kind::Other => Rgb([173, 181, 189]),
        }
    }
}

/// A box's label: "person 12m+-3" (the distance and half its 68 % interval; the
/// picture's font has no ±), "person 2.1m", "person".
fn box_label(o: &Detection) -> String {
    let m = |v: f32| if v < 10.0 { format!("{v:.1}") } else { format!("{v:.0}") };
    match (o.distance.is_finite(), o.distance_sigma.is_finite() && o.distance_sigma > 0.0) {
        (true, true) => format!("{} {}m+-{}", o.class_name, m(o.distance), m(o.distance_sigma)),
        (true, false) => format!("{} {}m", o.class_name, m(o.distance)),
        _ => o.class_name.clone(),
    }
}

/// The picture as sent: scaled to `cfg.width` (not up), the boxes with their class and
/// distance, and the SIMULATION band.
pub fn render(frame: &Frame, cfg: &FeedConfig, overlay: Overlay) -> RgbImage {
    let src = &*frame.image;
    let (w0, h0) = src.dimensions();
    let mut img = if w0 > cfg.width && w0 > 0 {
        let h = ((h0 as u64 * cfg.width as u64 + w0 as u64 / 2) / w0 as u64).max(1) as u32;
        image::imageops::thumbnail(src, cfg.width, h)
    } else {
        src.clone()
    };
    let (w, h) = img.dimensions();
    if let Some(d) = &frame.detections {
        let (dw, dh) = if d.width > 0 && d.height > 0 { (d.width as f32, d.height as f32) } else { (w0 as f32, h0 as f32) };
        let (sx, sy) = (w as f32 / dw, h as f32 / dh);
        for o in &d.objects {
            if ![o.x1, o.y1, o.x2, o.y2].iter().all(|v| v.is_finite()) {
                continue;
            }
            let color = Kind::of(&o.class_name).color();
            let (x1, y1) = ((o.x1.min(o.x2) * sx) as i32, (o.y1.min(o.y2) * sy) as i32);
            let (x2, y2) = ((o.x1.max(o.x2) * sx) as i32, (o.y1.max(o.y2) * sy) as i32);
            rect_outline(&mut img, x1, y1, x2, y2, if o.in_path { 3 } else { 2 }, color);
            let label = box_label(o);
            // Above the box, or inside it at the top of the picture.
            let ly = if y1 >= 10 { y1 - 10 } else { y1.max(0) + 2 };
            // Kept inside the picture where it fits.
            let lw = 8 * label.chars().count() as i32 + 2;
            let lx = x1.min(w as i32 - lw).max(0);
            fill(&mut img, lx, ly, lx + lw, ly + 10, Rgb([0, 0, 0]));
            draw_text(&mut img, lx + 1, ly + 1, &label, color, 1);
        }
    }
    if overlay.simulating {
        let band = if overlay.real_camera { 22 } else { 32 };
        fill(&mut img, 0, 0, w as i32, band, Rgb([112, 72, 232]));
        draw_text(&mut img, 4, 3, "SIMULATION", Rgb([255, 255, 255]), 2);
        if !overlay.real_camera {
            draw_text(&mut img, 4, 21, "car ignores camera", Rgb([255, 255, 255]), 1);
        }
    }
    img
}

/// A dark picture with `lines` on it, `width` wide (4:3).
fn placeholder_image(width: u32, lines: &[&str]) -> RgbImage {
    let (w, h) = (width.max(16), (width * 3 / 4).max(12));
    let mut img = RgbImage::from_pixel(w, h, Rgb([16, 23, 34]));
    let top = h as i32 / 2 - 6 * lines.len() as i32;
    for (i, line) in lines.iter().enumerate() {
        let x = (w as i32 - 8 * line.len() as i32) / 2;
        draw_text(&mut img, x.max(2), top + 12 * i as i32, line, Rgb([238, 243, 250]), 1);
    }
    img
}

/// JPEG with the `image` crate's own encoder (baseline, 4:2:0).
pub fn encode(img: &RgbImage, quality: u8) -> Vec<u8> {
    let mut out = Vec::with_capacity(16 * 1024);
    if let Err(e) = JpegEncoder::new_with_quality(&mut out, quality.clamp(1, 100)).encode_image(img) {
        log::warn!("camera view: cannot encode a picture: {e}");
        out.clear();
    }
    out
}

/// Fill [x1, x2) x [y1, y2), clipped to the picture.
fn fill(img: &mut RgbImage, x1: i32, y1: i32, x2: i32, y2: i32, color: Rgb<u8>) {
    let (w, h) = (img.width() as i32, img.height() as i32);
    for y in y1.max(0)..y2.min(h) {
        for x in x1.max(0)..x2.min(w) {
            img.put_pixel(x as u32, y as u32, color);
        }
    }
}

fn rect_outline(img: &mut RgbImage, x1: i32, y1: i32, x2: i32, y2: i32, t: i32, color: Rgb<u8>) {
    fill(img, x1, y1, x2 + 1, y1 + t, color);
    fill(img, x1, y2 + 1 - t, x2 + 1, y2 + 1, color);
    fill(img, x1, y1, x1 + t, y2 + 1, color);
    fill(img, x2 + 1 - t, y1, x2 + 1, y2 + 1, color);
}

/// `text` in the 8x8 font (ASCII; anything else as '?'), each font pixel `scale` x `scale`.
pub fn draw_text(img: &mut RgbImage, x: i32, y: i32, text: &str, color: Rgb<u8>, scale: i32) {
    for (i, c) in text.chars().enumerate() {
        let glyph = font8x8::legacy::BASIC_LEGACY[if c.is_ascii() { c as usize } else { b'?' as usize }];
        let gx = x + 8 * scale * i as i32;
        for (row, bits) in glyph.iter().enumerate() {
            for col in 0..8 {
                if bits & (1 << col) != 0 {
                    let px = gx + col * scale;
                    let py = y + row as i32 * scale;
                    fill(img, px, py, px + scale, py + scale, color);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(w: u32, h: u32, objects: Vec<Detection>) -> Frame {
        let d = Detections { stamp: Instant::now(), width: w, height: h, inference_ms: 30.0, objects };
        Frame { image: Arc::new(RgbImage::from_pixel(w, h, Rgb([0, 80, 0]))), stamp: Instant::now(), detections: Some(d), seq: 1 }
    }

    fn det(class: &str, x1: f32, y1: f32, x2: f32, y2: f32) -> Detection {
        Detection { class_name: class.into(), score: 0.9, x1, y1, x2, y2, distance: 3.25, bearing: 0.0, x: f32::NAN, y: f32::NAN, in_path: false, distance_sigma: f32::NAN, range_method: Default::default(), ground_distance: f32::NAN }
    }

    #[test]
    fn scales_down_and_draws_boxes_in_their_kind_colour() {
        let f = frame(640, 480, vec![det("person", 100.0, 200.0, 300.0, 400.0), det("truck", 400.0, 100.0, 600.0, 300.0), det("traffic cone", 10.0, 10.0, 40.0, 60.0), det("dog", 500.0, 400.0, 560.0, 470.0), det("bad", f32::NAN, 0.0, 1.0, 1.0)]);
        let img = render(&f, &FeedConfig::default(), Overlay::default());
        assert_eq!(img.dimensions(), (320, 240));
        // Left edges of the boxes, half way down each.
        assert_eq!(*img.get_pixel(50, 150), Kind::Person.color());
        assert_eq!(*img.get_pixel(200, 100), Kind::Vehicle.color());
        assert_eq!(*img.get_pixel(5, 20), Kind::Cone.color());
        assert_eq!(*img.get_pixel(250, 220), Kind::Other.color());
        // Inside a box: the picture.
        assert_eq!(*img.get_pixel(100, 150), Rgb([0, 80, 0]));
        let mut far = det("person", 0.0, 0.0, 1.0, 1.0);
        assert_eq!(box_label(&far), "person 3.2m");
        (far.distance, far.distance_sigma) = (12.3, 2.6);
        assert_eq!(box_label(&far), "person 12m+-2.6");
        // A label above the person's box: black with lit pixels in its colour.
        let label: Vec<_> = (50..130).map(|x| *img.get_pixel(x, 94)).collect();
        assert!(label.contains(&Rgb([0, 0, 0])) && label.contains(&Kind::Person.color()));
        // Never scaled up.
        let small = render(&frame(160, 120, vec![]), &FeedConfig::default(), Overlay::default());
        assert_eq!(small.dimensions(), (160, 120));
    }

    #[test]
    fn the_simulation_band() {
        let f = frame(320, 240, vec![]);
        let img = render(&f, &FeedConfig::default(), Overlay { simulating: true, real_camera: true });
        assert_eq!(*img.get_pixel(300, 10), Rgb([112, 72, 232]));
        assert_eq!(*img.get_pixel(300, 26), Rgb([0, 80, 0]));
        let img = render(&f, &FeedConfig::default(), Overlay { simulating: true, real_camera: false });
        assert_eq!(*img.get_pixel(300, 26), Rgb([112, 72, 232]));
    }

    #[test]
    fn encodes_a_jpeg_that_decodes() {
        let bytes = encode(&placeholder_image(320, &["NO CAMERA PICTURE"]), 70);
        let back = image::load_from_memory_with_format(&bytes, image::ImageFormat::Jpeg).unwrap();
        assert_eq!((back.width(), back.height()), (320, 240));
    }

    #[test]
    fn each_frame_is_encoded_once_and_no_faster_than_fps() {
        let source = Arc::new(LatestFrame::default());
        let feed = CameraFeed::new(FeedConfig { fps: 10.0, ..FeedConfig::default() }, source.clone());
        let none = || Overlay::default();
        assert!(matches!(feed.next(0, &none), Next::NoPicture));
        source.set(Arc::new(RgbImage::new(640, 480)), Instant::now(), None);
        let Next::Picture(a) = feed.next(0, &none) else { panic!() };
        // Another viewer: the same bytes, not encoded again.
        let Next::Picture(b) = feed.next(0, &none) else { panic!() };
        assert!(Arc::ptr_eq(&a, &b));
        assert!(matches!(feed.next(a.seq, &none), Next::Unchanged));
        assert_eq!(feed.encodes(), 1);
        // A new frame within 1/fps: wait; a viewer that has nothing gets the last one.
        source.set(Arc::new(RgbImage::new(640, 480)), Instant::now(), None);
        assert!(matches!(feed.next(a.seq, &none), Next::Wait(d) if d <= Duration::from_millis(100)));
        assert!(matches!(feed.next(0, &none), Next::Picture(j) if j.seq == a.seq));
        thread::sleep(Duration::from_millis(110));
        assert!(matches!(feed.next(a.seq, &none), Next::Picture(j) if j.seq == a.seq + 1));
        assert_eq!(feed.encodes(), 2);
        source.clear();
        assert!(matches!(feed.next(0, &none), Next::NoPicture));
        assert!(feed.still(&none).is_err());
    }

    #[test]
    fn a_waiter_wakes_for_a_new_frame() {
        let source = Arc::new(LatestFrame::default());
        let s = source.clone();
        let t = thread::spawn(move || {
            thread::sleep(Duration::from_millis(50));
            s.set(Arc::new(RgbImage::new(4, 4)), Instant::now(), None);
        });
        let asked = Instant::now();
        assert_eq!(source.wait_newer(0, Duration::from_secs(5)).map(|f| f.seq), Some(1));
        assert!(asked.elapsed() < Duration::from_secs(2));
        assert!(source.wait_newer(1, Duration::from_millis(20)).is_none());
        t.join().unwrap();
    }
}
