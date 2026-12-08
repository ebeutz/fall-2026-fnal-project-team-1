//! What the phone's own screen shows: the camera picture with the detected objects, the
//! car's status lines, and the emergency stop bar at the bottom; with the simulator, its
//! button, and while simulating a SIMULATION banner and the simulated car's map.
//!
//! The Pi had no screen; the website was the only view. The phone on the car is the
//! obvious place to see what the car sees and to stop it.
//!
//! Text is sized in dp, as Android sizes its own (sp is dp here): the status lines about
//! 12-14 dp a character, the bar's words and the banner at least 16 dp, read at arm's
//! length from a phone on the car ([`text_scale`], [`big_scale`]). Fewer characters fit a
//! line at that size, so the status lines wrap at words, and when the height runs out the
//! least important go ([`Priority`]).
//!
//! The layout: in landscape the picture on the left, as wide as it needs at the full height
//! (with the simulator the picture over the map), at most 3/5 of the width; the status lines
//! on the right, at least 2/5 (where a line is longest). In portrait the picture on top, the
//! full width (the picture and the map side by side), at most half the height; the status
//! lines below. When the most important lines (the alerts, the simulation's) would not
//! fit, the picture yields, down to a quarter of the width (landscape) or height (portrait).

use super::canvas::{self, ellipsize, fit, wrap, Canvas, BLACK, GREY, RED, WHITE, YELLOW};
use super::estop::bar_height;
use super::map::{self, Area};
use robocar_core::drive::SimSnapshot;
use robocar_core::msgs::Detections;
use std::time::{Duration, Instant};

/// Everything drawn in one frame.
pub struct ScreenModel<'a> {
    /// The upright camera picture: packed RGB, width, height.
    pub image: Option<(&'a [u8], u32, u32)>,
    pub detections: Option<&'a Detections>,
    /// The status lines, each with its priority; in the order they are shown within a
    /// priority. Starting with '!': drawn yellow.
    pub lines: &'a [Line],
    pub estop: bool,
    /// "Wait 3 s" after a refused release.
    pub estop_hint: bool,
    /// The simulator, if the app has one.
    pub sim: Option<&'a SimSnapshot>,
    /// What the system bars and the display cutout cover, in canvas pixels: nothing but
    /// the stop bar's colour is drawn there (see [`Geometry`]).
    pub insets: Insets,
    /// Canvas pixels per dp: touch targets and text are sized in dp.
    pub px_per_dp: f32,
}

/// How much a status line matters: when the screen has no room for all, the last ones go
/// first. They are shown in this order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Priority {
    /// The emergency stop's state and what is wrong (missing permissions, robocar.toml,
    /// the car's alerts).
    Alert,
    /// That the car is simulated, and the simulator's note.
    Simulation,
    /// Driving and navigation: the route's state, the VESC, the controller.
    Driving,
    /// The safety governor's state and why.
    Safety,
    Gps,
    /// The phone's sensors and the camera.
    Sensors,
    /// The detector, the devices, the website.
    Device,
}

/// One status line.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Line {
    pub priority: Priority,
    /// Starting with '!': drawn yellow (the '!' is not drawn).
    pub text: String,
}

impl Line {
    pub fn new(priority: Priority, text: impl Into<String>) -> Line {
        Line { priority, text: text.into() }
    }
}

/// The priorities of `Car::screen_lines` (robocar_core), which come in a known order: the
/// simulation notice, the navigation line (the first without a '!'), the safety governor,
/// the GPS, the camera, the VESC, the controller, who drives from the website, the phone's
/// sensors, the car's alert.
pub fn car_lines(lines: Vec<String>) -> impl Iterator<Item = Line> {
    let mut nav_seen = false;
    lines.into_iter().map(move |text| {
        let priority = if text.starts_with("!SIMULATION") {
            Priority::Simulation
        } else if text.starts_with('!') {
            Priority::Alert
        } else if !nav_seen {
            nav_seen = true;
            Priority::Driving
        } else if text.starts_with("safety ") {
            Priority::Safety
        } else if text.starts_with("GPS") {
            Priority::Gps
        } else if text.starts_with("VESC") || text.starts_with("controller") || text.starts_with("website driving") {
            Priority::Driving
        } else {
            Priority::Sensors
        };
        Line { priority, text }
    })
}

/// The edges of the window that the system bars (status, navigation) and the display
/// cutout cover: from Android 15 on (targetSdk 35) the app's window reaches under them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Insets {
    pub left: i32,
    pub top: i32,
    pub right: i32,
    pub bottom: i32,
}

/// A rounded corner of the display where it touches the window
/// (`WindowInsets.getRoundedCorner`, Android 12 and newer): its radius and its centre, in
/// window pixels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RoundCorner {
    pub radius: i32,
    pub x: i32,
    pub y: i32,
}

impl Insets {
    /// These insets grown so that the display's rounded corners at the top (`top_left`,
    /// `top_right`) cut nothing of the area they leave in a window `win_w` wide: each top
    /// corner of that area moves inwards along whichever edge costs fewer pixels (in
    /// landscape under the status bar, usually a few dp sideways). Rounded corners are
    /// left and right in either landscape, so this is the same for both.
    ///
    /// The bottom corners are the stop bar's (at least 64 dp high, more than any phone's
    /// corner radius): its colour may be cut there, its words are centred.
    pub fn clear_of_corners(self, win_w: i32, top_left: Option<RoundCorner>, top_right: Option<RoundCorner>) -> Insets {
        let mut i = self;
        let sane = |c: &RoundCorner| c.radius > 0 && c.radius < 100_000 && c.x.abs() < 100_000 && c.y.abs() < 100_000;
        // The arc, `d` from its centre along one axis: how far it reaches along the other
        // (nothing past the radius).
        let arc = |r: f64, d: f64| if d < r { (r * r - d * d).sqrt() } else { 0.0 };
        if let Some(c) = top_left.filter(sane) {
            let (r, cx, cy) = (c.radius as f64, c.x as f64, c.y as f64);
            let (l, t) = (i.left as f64, i.top as f64);
            if l < cx && t < cy && (cx - l).hypot(cy - t) > r {
                let to_l = (cx - arc(r, cy - t)).ceil() - l;
                let to_t = (cy - arc(r, cx - l)).ceil() - t;
                if to_l <= to_t {
                    i.left += to_l as i32;
                } else {
                    i.top += to_t as i32;
                }
            }
        }
        if let Some(c) = top_right.filter(sane) {
            let (r, cx, cy) = (c.radius as f64, c.x as f64, c.y as f64);
            // The area's right edge (its last column is one short of it).
            let (e, t) = ((win_w - i.right) as f64, i.top as f64);
            if e > cx && t < cy && (e - cx).hypot(cy - t) > r {
                let to_r = e - (cx + arc(r, cy - t)).floor();
                let to_t = (cy - arc(r, e - cx)).ceil() - t;
                if to_r <= to_t {
                    i.right += to_r as i32;
                } else {
                    i.top += to_t as i32;
                }
            }
        }
        i
    }
}

/// When to read the window's insets again (on the Java main thread, see
/// `jni::ui::window_insets`). Turned over from one landscape to the other the window keeps
/// its size and the configuration its orientation, so Android may say nothing, yet the
/// cutout and the navigation bar change sides. They are read once a second, and four times
/// a second for 3 s after the phone turned (its orientation from gravity, which changes
/// before Android has rotated the screen).
#[derive(Clone, Debug, Default)]
pub struct InsetsPoll {
    last: Option<Instant>,
    turned: Option<u32>,
    fast_until: Option<Instant>,
}

impl InsetsPoll {
    pub const SLOW: Duration = Duration::from_secs(1);
    pub const FAST: Duration = Duration::from_millis(250);
    pub const FAST_FOR: Duration = Duration::from_secs(3);

    /// Whether to read them at `now`, with the phone `turned` (device orientation, None
    /// while unknown).
    pub fn due(&mut self, now: Instant, turned: Option<u32>) -> bool {
        if let Some(o) = turned {
            if self.turned.is_some_and(|old| old != o) {
                self.fast_until = Some(now + Self::FAST_FOR);
            }
            self.turned = Some(o);
        }
        let every = if self.fast_until.is_some_and(|t| now < t) { Self::FAST } else { Self::SLOW };
        if self.last.is_some_and(|t| now.saturating_duration_since(t) < every) {
            return false;
        }
        self.last = Some(now);
        true
    }
}

/// Android's baseline density (`DisplayMetrics.DENSITY_DEFAULT`): 1 px per dp.
pub const DENSITY_DEFAULT: u32 = 160;

/// The emergency stop bar's height outside the insets, at least.
pub const BAR_MIN_DP: f32 = 64.0;
/// Every other button's height, at least (Android's touch target size).
pub const BUTTON_MIN_DP: f32 = 48.0;
/// The status lines' character cell (the 8x8 font's), dp: aimed at this range (Android's
/// body text is 14 sp, its glyphs a little smaller than their line).
pub const TEXT_DP: (f32, f32) = (12.0, 14.0);
/// ... and never smaller than this, unless the window is too narrow for [`MIN_COLS`].
pub const TEXT_MIN_DP: f32 = 10.0;
/// The bar's words and the SIMULATION banner: at least this, dp.
pub const BIG_TEXT_DP: f32 = 16.0;
/// A status line is at least this many characters wide: in a narrower window the text gets
/// smaller (down to the font's own size).
pub const MIN_COLS: i32 = 16;
/// Continuation rows of a wrapped status line are this many characters in.
pub const INDENT: usize = 2;

/// The window's insets and density turned into the canvas's terms (it is drawn at a
/// smaller size and scaled up by the compositor).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Geometry {
    pub insets: Insets,
    pub px_per_dp: f32,
}

impl Geometry {
    /// A window `win_w` x `win_h` whose edges `win_insets` (window pixels) are covered,
    /// at `density_dpi` (AConfiguration's density; the baseline if unknown), drawn into a
    /// `buf_w` x `buf_h` canvas. Insets are rounded up (a covered pixel is never used) and
    /// limited to the window; nonsense comes out as no inset.
    pub fn new(win_w: i32, win_h: i32, buf_w: i32, buf_h: i32, win_insets: Insets, density_dpi: Option<u32>) -> Geometry {
        let scale = |v: i32, buf: i32, win: i32| -> i32 {
            if win <= 0 || buf <= 0 || v <= 0 {
                return 0;
            }
            let v = (v as i64).min(win as i64);
            ((v * buf as i64 + win as i64 - 1) / win as i64) as i32
        };
        let mut insets = Insets {
            left: scale(win_insets.left, buf_w, win_w),
            top: scale(win_insets.top, buf_h, win_h),
            right: scale(win_insets.right, buf_w, win_w),
            bottom: scale(win_insets.bottom, buf_h, win_h),
        };
        // Two insets that meet leave nothing: keep half the window between them rather.
        if insets.left + insets.right >= buf_w {
            (insets.left, insets.right) = (0, 0);
        }
        if insets.top + insets.bottom >= buf_h {
            (insets.top, insets.bottom) = (0, 0);
        }
        let dpi = density_dpi.filter(|d| (60..=2000).contains(d)).unwrap_or(DENSITY_DEFAULT);
        let px_per_dp = if win_h > 0 && buf_h > 0 { dpi as f32 / DENSITY_DEFAULT as f32 * buf_h as f32 / win_h as f32 } else { 1.0 };
        Geometry { insets, px_per_dp }
    }
}

/// `dp` in canvas pixels, rounded up.
pub fn dp(px_per_dp: f32, dp: f32) -> i32 {
    let v = (dp * px_per_dp).ceil();
    if v.is_finite() {
        v.clamp(0.0, 100_000.0) as i32
    } else {
        0
    }
}

/// Canvas pixels per dp, or the baseline at half size for nonsense.
fn sane(px_per_dp: f32) -> f32 {
    if px_per_dp.is_finite() && px_per_dp > 0.0 {
        px_per_dp.min(1000.0)
    } else {
        0.5
    }
}

/// The 8x8 font's cell at `scale`, in dp.
pub fn cell_dp(scale: i32, px_per_dp: f32) -> f32 {
    8.0 * scale as f32 / sane(px_per_dp)
}

/// The font's scale for the status lines at `px_per_dp`: the smallest whose cell is
/// 12 dp or more, or the one below when that is nearer the 12-14 dp range and still
/// [`TEXT_MIN_DP`]; at least 1 (on a low-density screen drawn at half size the font's own
/// size is already 16 dp or more).
pub fn text_scale(px_per_dp: f32) -> i32 {
    let p = sane(px_per_dp);
    let hi = ((TEXT_DP.0 * p / 8.0).ceil() as i32).clamp(1, 64);
    let off = |s: i32| {
        let c = cell_dp(s, p);
        (TEXT_DP.0 - c).max(c - TEXT_DP.1).max(0.0)
    };
    let lo = hi - 1;
    if lo >= 1 && cell_dp(lo, p) >= TEXT_MIN_DP && off(lo) < off(hi) {
        lo
    } else {
        hi
    }
}

/// The font's scale for the bar's words and the banner: the smallest at least
/// [`BIG_TEXT_DP`], at least 1.
pub fn big_scale(px_per_dp: f32) -> i32 {
    ((BIG_TEXT_DP * sane(px_per_dp) / 8.0).ceil() as i32).clamp(1, 64)
}

/// The most window pixels drawn at full size: 1920 x 1200 (a 2400 x 1080 phone has 2.6
/// million, and is dense enough for half size).
pub const FULL_SIZE_MAX_PX: i64 = 1920 * 1200;

/// By how much the window is scaled down for drawing (the compositor scales it up again):
/// 2, a quarter of the pixels to fill, unless the 8x8 font's whole-number scales then miss
/// the status lines' 12-14 dp where full size would hit them, on a window small enough to
/// fill at full size. That is the 280 and 320 dpi phones (720p, 360-412 dp high in
/// landscape), whose text at half size is 16-18 dp: a fifth fewer lines on a screen that
/// has few; and small 480 dpi ones (10.7 dp at half size, 13.3 at full). 1 then.
pub fn draw_divisor(win_w: i32, win_h: i32, density_dpi: Option<u32>) -> i32 {
    if win_w <= 0 || win_h <= 0 || win_w as i64 * win_h as i64 > FULL_SIZE_MAX_PX {
        return 2;
    }
    let dpi = density_dpi.filter(|d| (60..=2000).contains(d)).unwrap_or(DENSITY_DEFAULT);
    let off = |px_per_dp: f32| {
        let c = cell_dp(text_scale(px_per_dp), px_per_dp);
        (TEXT_DP.0 - c).max(c - TEXT_DP.1).max(0.0)
    };
    let full = dpi as f32 / DENSITY_DEFAULT as f32;
    if off(full) < off(full / 2.0) {
        1
    } else {
        2
    }
}

/// Where things ended up (for touches, and to check the layout).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    pub width: i32,
    pub height: i32,
    /// Top of the emergency stop bar; it reaches the bottom of the screen.
    pub bar_top: i32,
    /// The simulator's on/off button, when shown.
    pub sim_button: Option<Area>,
    /// Where the status lines are drawn (nothing of them outside), and their font scale.
    pub text: Area,
    pub text_scale: i32,
    /// The detections' labels' scale.
    pub label_scale: i32,
    /// The scale of the bar's words as drawn (0: none drawn).
    pub bar_scale: i32,
    /// How many status lines were drawn, in priority order (the rest had no room), and
    /// whether the last of them was cut short ("...").
    pub lines_shown: usize,
    pub last_cut: bool,
}

impl Layout {
    pub fn in_bar(&self, y: i32) -> bool {
        y >= self.bar_top && y < self.height
    }

    /// Whether a touch at row `y` of a window `win_h` pixels high is on the bar, when this
    /// layout was drawn into the window's buffer (which may be smaller: the screen is drawn
    /// at half resolution and scaled up by the compositor).
    pub fn window_touch_in_bar(&self, y: f32, win_h: i32) -> bool {
        if win_h <= 0 || !y.is_finite() {
            return false;
        }
        let by = (y * self.height as f32 / win_h as f32).floor() as i32;
        self.in_bar(by)
    }

    /// Whether a touch at window pixel (`x`, `y`) of a window `win_w` x `win_h` is on the
    /// simulator's button (never when it is on the bar).
    pub fn window_touch_on_sim_button(&self, x: f32, y: f32, win_w: i32, win_h: i32) -> bool {
        let Some(b) = self.sim_button else { return false };
        if win_w <= 0 || win_h <= 0 || !x.is_finite() || !y.is_finite() || self.window_touch_in_bar(y, win_h) {
            return false;
        }
        let bx = (x * self.width as f32 / win_w as f32).floor() as i32;
        let by = (y * self.height as f32 / win_h as f32).floor() as i32;
        bx >= b.x && bx < b.x + b.w && by >= b.y && by < b.y + b.h
    }
}

/// The label of a detected object: class and distance.
pub fn label(class: &str, distance: f32) -> String {
    if distance.is_finite() && distance > 0.0 {
        format!("{class} {distance:.1} m")
    } else {
        class.to_string()
    }
}

/// A status line's text without its '!', and its colour.
fn shown(line: &Line) -> (&str, u32) {
    match line.text.strip_prefix('!') {
        Some(t) => (t, YELLOW),
        None => (&line.text, WHITE),
    }
}

/// Rows of text at `scale` are this far apart: one font pixel between them (the font's
/// own last row is blank but for descenders).
fn row_h(scale: i32) -> i32 {
    9 * scale
}

/// How many characters at `scale` fit `w` pixels.
fn cols(w: i32, scale: i32) -> usize {
    (w / (8 * scale.max(1))).max(0) as usize
}

/// How many rows at `scale` fit `h` pixels.
fn rows_in(h: i32, scale: i32) -> usize {
    if h < 8 * scale {
        0
    } else {
        (1 + (h - 8 * scale) / row_h(scale)) as usize
    }
}

/// The height of `rows` rows at `scale`.
fn rows_h(rows: usize, scale: i32) -> i32 {
    if rows == 0 {
        0
    } else {
        8 * scale + (rows as i32 - 1).min(100_000) * row_h(scale)
    }
}

/// Where the picture, the map and the status lines go in `content` (the safe area above
/// the bar).
struct Split {
    picture: Area,
    map: Option<Area>,
    text: Area,
}

/// The picture's size for `w` pixels of width (height for width), or the other way round,
/// at most `max`.
fn scaled(v: i32, num: u32, den: u32, max: i32) -> i32 {
    (v.max(0) as i64 * num as i64 / den.max(1) as i64).clamp(0, max.max(0) as i64) as i32
}

/// The layout (see the module's documentation). `need_h(text_w)`: the height the most
/// important lines (and the simulator's button) need in a text area `text_w` wide.
fn split(content: Area, landscape: bool, simulating: bool, (iw, ih): (u32, u32), min_text_w: i32, need_h: impl Fn(i32) -> i32) -> Split {
    let Area { x, y, w, h } = content;
    if landscape {
        let half = h / 2;
        let natural = if simulating { scaled(half, iw, ih, w).max(half.min(w)) } else { scaled(h, iw, ih, w) };
        let least = natural.min(w / 4);
        let mut mw = natural.min(w * 3 / 5).min(w - min_text_w).max(least);
        if need_h(w - mw) > h {
            mw = least;
        }
        let (picture, map) = if simulating {
            (Area { x, y, w: mw, h: half }, Some(Area { x, y: y + half, w: mw, h: h - half }))
        } else {
            (Area { x, y, w: mw, h }, None)
        };
        Split { picture, map, text: Area { x: x + mw, y, w: w - mw, h } }
    } else {
        let half = w / 2;
        let natural = if simulating { scaled(half, ih, iw, h).max(half.min(h)) } else { scaled(w, ih, iw, h) };
        let least = natural.min(h / 4);
        let mut mh = natural.min(h / 2);
        let need = need_h(w);
        if h - mh < need {
            mh = (h - need).clamp(least, mh);
        }
        let (picture, map) = if simulating {
            (Area { x, y, w: half, h: mh }, Some(Area { x: x + half, y, w: w - half, h: mh }))
        } else {
            (Area { x, y, w, h: mh }, None)
        };
        Split { picture, map, text: Area { x, y: y + mh, w, h: h - mh } }
    }
}

/// The largest scale up to `max` at which `text` wrapped to `w` fits `h` (rows centred).
fn fitting_scale(text: &str, w: i32, h: i32, max: i32) -> Option<i32> {
    (1..=max.max(1)).rev().find(|&s| {
        let n = wrap(text, cols(w, s), 0).count();
        n > 0 && rows_h(n, s) <= h
    })
}

/// Draw `text` wrapped to `w` at `scale`, each row centred on `mid`, from row `y`.
fn centred(c: &mut Canvas, mid: i32, y: i32, w: i32, scale: i32, color: u32, text: &str) {
    for (i, row) in wrap(text, cols(w, scale), 0).enumerate() {
        c.text(mid - canvas::text_width(row, scale) / 2, y + i as i32 * row_h(scale), scale, color, None, row);
    }
}

/// Draw `lines` (sorted by priority) wrapped into `a` at `scale`, as many as fit: the
/// last that fits only in part ends in "...". Returns how many were drawn, and whether
/// the last was cut.
fn draw_lines(c: &mut Canvas, a: Area, scale: i32, lines: &[&Line]) -> (usize, bool) {
    let Some((mut c, ox, oy)) = c.sub(a.x, a.y, a.w, a.h) else { return (0, false) };
    let (x0, y0) = (a.x - ox, a.y - oy);
    let (width, max_rows) = (cols(a.w, scale), rows_in(a.h, scale));
    let indent = if INDENT < width { INDENT } else { 0 };
    let (mut row, mut drawn) = (0, 0);
    for line in lines {
        let (text, color) = shown(line);
        let mut rows = wrap(text, width, indent).peekable();
        if rows.peek().is_none() {
            continue;
        }
        if row >= max_rows {
            return (drawn, false);
        }
        drawn += 1;
        let mut first = true;
        while let Some(r) = rows.next() {
            let x = if first { x0 } else { x0 + 8 * scale * indent as i32 };
            let room = if first { width } else { width - indent };
            first = false;
            let y = y0 + row as i32 * row_h(scale);
            row += 1;
            if row == max_rows && rows.peek().is_some() {
                // The last row there is room for, and the line goes on.
                let cut: String = r.chars().take(room.saturating_sub(3)).chain("...".chars()).collect();
                c.text(x, y, scale, color, None, &ellipsize(&cut, room));
                return (drawn, true);
            }
            c.text(x, y, scale, color, None, r);
        }
    }
    (drawn, false)
}

pub fn draw(c: &mut Canvas, m: &ScreenModel) -> Layout {
    let (w, h) = (c.width as i32, c.height as i32);
    c.fill(0, 0, w, h, BLACK);
    // What the system bars and the cutout leave (the insets clamped to the canvas).
    let ins = m.insets;
    let (sx, sy) = (ins.left.clamp(0, w), ins.top.clamp(0, h));
    let (sw, sh) = ((w - sx - ins.right.max(0)).max(0), (h - sy - ins.bottom.max(0)).max(0));
    let safe_bottom = sy + sh;
    // The bar: its safe part at least BAR_MIN_DP high, and below it the bottom inset down
    // to the edge (a tap there, where the system lets one through, stops the car too).
    let bar_h = bar_height(sh, m.px_per_dp);
    let bar_top = safe_bottom - bar_h;
    let p = m.px_per_dp;
    let (mut ts, big) = (text_scale(p), big_scale(p));
    let pad = dp(p, 4.0).max(2);

    // The status lines most important first (stable: in their order within a priority).
    let mut lines: Vec<&Line> = m.lines.iter().collect();
    lines.sort_by_key(|l| l.priority);
    let simulating = m.sim.is_some_and(|s| s.active);
    let button = m.sim.is_some_and(|s| s.active || s.available);
    let button_h = dp(p, BUTTON_MIN_DP).max(24);

    // The picture (and the map) and the status lines share the safe area above the bar.
    let content = Area { x: sx, y: sy, w: sw, h: (bar_top - sy).max(0) };
    let aspect = m.image.map(|(_, iw, ih)| (iw, ih)).filter(|&(iw, ih)| iw > 0 && ih > 0).unwrap_or((4, 3));
    let need_h = |text_w: i32| {
        let width = cols(text_w - 2 * pad, ts);
        let rows: usize = lines.iter().take_while(|l| l.priority <= Priority::Simulation).map(|l| wrap(shown(l).0, width, INDENT).count()).sum();
        rows_h(rows, ts) + 2 * pad + if button { button_h + pad } else { 0 }
    };
    let Split { picture, map: map_area, text } = split(content, sw > sh, simulating, aspect, MIN_COLS * 8 * ts + 2 * pad, need_h);
    // A window too narrow for MIN_COLS characters: smaller text, down to the font's size.
    while ts > 1 && (cols(text.w - 2 * pad, ts) as i32) < MIN_COLS {
        ts -= 1;
    }

    if let (Some(s), Some(a)) = (m.sim.filter(|s| s.active), map_area) {
        map::draw(c, a, s, ts);
    }
    // The SIMULATION banner at the top left of the picture's place: where it goes is known
    // first, so that no detection's label is put under it.
    let banner = simulating.then(|| banner(picture, big)).flatten();
    let label_scale = ts;
    if let Some((px, iw, ih)) = m.image {
        if let Some(f) = fit(iw, ih, picture.x, picture.y, picture.w, picture.h) {
            c.image(px, iw, ih, f);
            if let (Some(d), Some((mut sub, ox, oy))) = (m.detections, c.sub(f.x, f.y, f.w, f.h)) {
                let avoid = banner.as_ref().map(|b| Area { x: b.0.x - ox, y: b.0.y - oy, ..b.0 });
                draw_boxes(&mut sub, d, iw, ih, canvas::Fit { x: f.x - ox, y: f.y - oy, ..f }, ts, avoid);
            }
        }
    } else {
        let none = Line::new(Priority::Device, "no camera picture");
        let a = Area { x: picture.x + pad, y: picture.y + pad, w: picture.w - 2 * pad, h: picture.h - 2 * pad };
        draw_lines(c, a, ts, &[&none]);
    }
    if let Some((a, s, margin, text)) = banner {
        c.fill(a.x, a.y, a.w, a.h, YELLOW);
        c.text(a.x + margin, a.y + margin, s, BLACK, None, &text);
    }

    // The status lines, and the simulator's button at their bottom, above the bar: a
    // finger's size (BUTTON_MIN_DP at least).
    let inner = Area { x: text.x + pad, y: text.y + pad, w: (text.w - 2 * pad).max(0), h: (text.h - 2 * pad).max(0) };
    let sim_button = m.sim.filter(|_| button).and_then(|s| {
        let label = if s.active { "SIMULATOR OFF" } else { "SIMULATOR ON (no car)" };
        let bh = button_h.max(rows_h(wrap(label, cols(inner.w - 2 * pad, ts), 0).count(), ts) + 2 * pad);
        let b = Area { x: inner.x, y: inner.y + inner.h - bh, w: inner.w, h: bh };
        if b.w < 8 || b.y < inner.y {
            return None;
        }
        let (bg, fg) = if s.active { (YELLOW, BLACK) } else { (GREY, WHITE) };
        c.fill(b.x, b.y, b.w, b.h, bg);
        if let Some((mut sub, ox, oy)) = c.sub(b.x + pad, b.y + pad, b.w - 2 * pad, b.h - 2 * pad) {
            let (lw, lh) = (sub.width as i32, sub.height as i32);
            if let Some(s) = fitting_scale(label, lw, lh, ts) {
                let n = wrap(label, cols(lw, s), 0).count();
                centred(&mut sub, b.x + b.w / 2 - ox, b.y + pad - oy + (lh - rows_h(n, s)) / 2, lw, s, fg, label);
            } else {
                sub.text(0, 0, 1, fg, None, &ellipsize(label, cols(lw, 1)));
            }
        }
        Some(b)
    });
    let lines_area = match sim_button {
        Some(b) => Area { h: (b.y - pad - inner.y).max(0), ..inner },
        None => inner,
    };
    // A window too short for one row of them: smaller, down to the font's size (the most
    // important line is shown rather than nothing).
    while ts > 1 && rows_in(lines_area.h, ts) == 0 {
        ts -= 1;
    }
    let (lines_shown, last_cut) = draw_lines(c, lines_area, ts, &lines);

    // The emergency stop bar: the whole width and down to the bottom edge; its words in
    // its safe part, centred, wrapped when the width is short.
    // (Taller than the safe part when that is small: the words go in the safe part.)
    let (words_top, words_h) = (bar_top.max(sy), safe_bottom - bar_top.max(sy));
    let (bg, fg, title) = if m.estop { (YELLOW, BLACK, "STOPPED - tap to RELEASE") } else { (RED, WHITE, "EMERGENCY STOP") };
    c.fill(0, bar_top, w, h - bar_top, bg);
    let words_w = if sw > 2 * pad + 8 { sw - 2 * pad } else { sw };
    let mid = sx + sw / 2;
    let mut bar_scale = 0;
    if let Some((mut sub, ox, oy)) = c.sub(sx, words_top, sw, words_h) {
        let (mid, top) = (mid - ox, words_top - oy);
        let hint = "released 3 s after the last tap";
        match fitting_scale(title, words_w, words_h, big) {
            Some(s) => {
                bar_scale = s;
                let title_h = rows_h(wrap(title, cols(words_w, s), 0).count(), s);
                // The hint below the words, when it fits (at the status lines' size or less).
                let gap = 2 * ts;
                let hint_at = (m.estop && m.estop_hint).then(|| fitting_scale(hint, words_w, words_h - title_h - gap, ts)).flatten();
                let hint_h = hint_at.map_or(0, |hs| gap + rows_h(wrap(hint, cols(words_w, hs), 0).count(), hs));
                let y = top + (words_h - title_h - hint_h) / 2;
                centred(&mut sub, mid, y, words_w, s, fg, title);
                if let Some(hs) = hint_at {
                    centred(&mut sub, mid, y + title_h + gap, words_w, hs, fg, hint);
                }
            }
            None if words_h >= 8 => {
                bar_scale = 1;
                let title = ellipsize(title, cols(sw, 1));
                sub.text(mid - canvas::text_width(&title, 1) / 2, top + (words_h - 8) / 2, 1, fg, None, &title);
            }
            None => {}
        }
    }
    Layout { width: w, height: h, bar_top, sim_button, text: lines_area, text_scale: ts, label_scale, bar_scale, lines_shown, last_cut }
}

/// The SIMULATION banner in the top left corner of `a`: its box, font scale, margin and
/// text. As large as fits up to `big` (with a margin of one font pixel), else shortened at
/// the font's own size; None without room.
fn banner(a: Area, big: i32) -> Option<(Area, i32, i32, String)> {
    let text = "SIMULATION";
    if let Some(s) = (1..=big).rev().find(|&s| canvas::text_width(text, s) + 2 * s <= a.w && 10 * s <= a.h) {
        return Some((Area { x: a.x, y: a.y, w: canvas::text_width(text, s) + 2 * s, h: 10 * s }, s, s, text.into()));
    }
    let text = ellipsize(text, cols(a.w, 1));
    (!text.is_empty() && a.h >= 8).then(|| (Area { x: a.x, y: a.y, w: canvas::text_width(&text, 1), h: 8 }, 1, 0, text))
}

/// Where a box's label (`lw` x `lh`) goes: above the box, or else just inside its top;
/// anywhere it would be under `avoid` (the banner), just below that, or below the box.
/// Always inside the picture `f` (as far as it fits).
fn label_at(x: i32, y: i32, bh: i32, (lw, lh): (i32, i32), gap: i32, f: Area, avoid: Option<Area>) -> (i32, i32) {
    let lx = x.clamp(f.x, (f.x + f.w - lw).max(f.x));
    let inside = |ly: i32| ly.clamp(f.y, (f.y + f.h - lh).max(f.y));
    let free = |ly: i32| avoid.is_none_or(|a| lx >= a.x + a.w || lx + lw <= a.x || ly >= a.y + a.h || ly + lh <= a.y);
    let above = y - lh - gap;
    let mut candidates = vec![if above >= f.y { above } else { inside(y + gap) }];
    if let Some(a) = avoid {
        candidates.push(inside(a.y + a.h + gap));
    }
    candidates.push(inside(y + bh + gap));
    let ly = candidates.iter().copied().find(|&ly| free(ly)).unwrap_or(candidates[0]);
    (lx, ly)
}

/// The detected objects' boxes and labels on the picture `f` (the canvas is the picture's
/// own: nothing is drawn outside it); no label under `avoid` (the banner, drawn later).
fn draw_boxes(c: &mut Canvas, d: &Detections, iw: u32, ih: u32, f: canvas::Fit, scale: i32, avoid: Option<Area>) {
    // The boxes are in the detector's image; normally the same size as the picture.
    let sx = if d.width > 0 { iw as f32 / d.width as f32 } else { 1.0 } * f.scale;
    let sy = if d.height > 0 { ih as f32 / d.height as f32 } else { 1.0 } * f.scale;
    let pic = Area { x: f.x, y: f.y, w: f.w, h: f.h };
    for o in &d.objects {
        let finite = [o.x1, o.y1, o.x2, o.y2].iter().all(|v| v.is_finite());
        if !finite {
            continue;
        }
        let x = f.x + (o.x1 * sx) as i32;
        let y = f.y + (o.y1 * sy) as i32;
        let bw = ((o.x2 - o.x1) * sx) as i32;
        let bh = ((o.y2 - o.y1) * sy) as i32;
        if bw <= 0 || bh <= 0 {
            continue;
        }
        let color = if o.in_path { RED } else { YELLOW };
        c.outline(x, y, bw, bh, scale.max(2), color);
        let text = label(&o.class_name, o.distance);
        let (lx, ly) = label_at(x, y, bh, (canvas::text_width(&text, scale), 8 * scale), scale, pic, avoid);
        c.text(lx, ly, scale, BLACK, Some(color), &text);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use robocar_core::msgs::Detection;
    use std::time::Instant;

    fn detection() -> Detection {
        Detection {
            class_name: "person".into(),
            score: 0.9,
            x1: 100.0,
            y1: 50.0,
            x2: 200.0,
            y2: 400.0,
            distance: 3.25,
            bearing: 0.0,
            x: 3.0,
            y: 0.0,
            in_path: true,
            distance_sigma: 0.2,
            range_method: robocar_core::msgs::RangeMethod::Ground,
            ground_distance: 3.25,
        }
    }

    /// Status lines from plain texts: '!' ones are alerts, the others device information.
    fn to_lines(v: &[String]) -> Vec<Line> {
        v.iter().map(|t| Line::new(if t.starts_with('!') { Priority::Alert } else { Priority::Device }, t.clone())).collect()
    }

    fn render(w: usize, h: usize, estop: bool) -> (Vec<u32>, Layout) {
        let img = vec![128u8; 640 * 480 * 3];
        let d = Detections {
            stamp: Instant::now(),
            width: 640,
            height: 480,
            inference_ms: 50.0,
            objects: vec![detection(), Detection { x1: f32::NAN, ..detection() }, Detection { x2: 0.0, ..detection() }],
        };
        let lines = to_lines(&["teleop: LB to drive".to_string(), "!camera permission missing".to_string(), "x".repeat(500)]);
        let mut buf = vec![0u32; w * h];
        let mut c = Canvas { px: &mut buf, width: w, height: h, stride: w };
        let layout = draw(&mut c, &ScreenModel { image: Some((&img, 640, 480)), detections: Some(&d), lines: &lines, estop, estop_hint: true, sim: None, insets: Insets::default(), px_per_dp: 0.5 });
        (buf, layout)
    }

    #[test]
    fn draws_portrait_and_landscape() {
        for (w, h) in [(540, 1200), (1200, 540), (100, 100), (8, 8)] {
            for estop in [false, true] {
                let (buf, l) = render(w, h, estop);
                assert_eq!((l.width, l.height), (w as i32, h as i32));
                assert!(l.in_bar(h as i32 - 1) && !l.in_bar(l.bar_top - 1));
                // The bottom row is the bar's colour.
                let bar = buf[(h - 1) * w];
                assert_eq!(bar, if estop { YELLOW } else { RED });
            }
        }
    }

    #[test]
    fn in_path_boxes_are_red() {
        let (buf, _) = render(640, 1400, false);
        // Portrait 640 wide: the picture fills the width at scale 1, so the box's left
        // edge is at x = 100 from y = 50.
        let at = |x: usize, y: usize| buf[y * 640 + x];
        assert_eq!(at(100, 200), RED);
        assert_eq!(at(150, 200), canvas::rgb(128, 128, 128));
    }

    #[test]
    fn labels() {
        assert_eq!(label("person", 3.25), "person 3.2 m");
        assert_eq!(label("stop sign", f32::NAN), "stop sign");
    }

    /// Draws a frame the way the app does: a window `win_w` x `win_h` drawn at half
    /// resolution (at least 1 x 1), with a buffer stride padded to 64 pixels like gralloc.
    fn half_res(win_w: i32, win_h: i32, estop: bool, hint: bool, lines: &[String], image: Option<(&[u8], u32, u32)>) -> (Vec<u32>, usize, Layout) {
        let (w, h) = ((win_w / 2).max(1) as usize, (win_h / 2).max(1) as usize);
        let stride = w.div_ceil(64) * 64;
        let mut buf = vec![0x1234_5678u32; stride * h];
        let lines = to_lines(lines);
        let mut c = Canvas { px: &mut buf, width: w, height: h, stride };
        let layout = draw(&mut c, &ScreenModel { image, detections: None, lines: &lines, estop, estop_hint: hint, sim: None, insets: Insets::default(), px_per_dp: 0.5 });
        (buf, stride, layout)
    }

    /// Window sizes: phones in landscape and portrait (the app is sensorLandscape, but
    /// split screen and freeform windows are any shape), tablets, odd sizes, tiny windows.
    const WINDOWS: [(i32, i32); 12] = [(2400, 1080), (1080, 2400), (1920, 1080), (2560, 1600), (1600, 2560), (2401, 1079), (1001, 333), (333, 1001), (200, 120), (97, 97), (2, 2), (1, 1)];

    #[test]
    fn a_touch_hits_the_bar_exactly_where_it_is_drawn() {
        let lines: Vec<String> = vec!["VESC: connected".into(), "GPS: 41.840000, -88.260000".into()];
        for (ww, wh) in WINDOWS {
            for estop in [false, true] {
                let (buf, stride, l) = half_res(ww, wh, estop, true, &lines, None);
                let (bg, fg) = if estop { (YELLOW, BLACK) } else { (RED, WHITE) };
                for y in 0..wh {
                    // The finger's row in the window, at its middle, mapped like render.rs.
                    let hit = l.window_touch_in_bar(y as f32 + 0.5, wh);
                    let by = ((y as f32 + 0.5) * l.height as f32 / wh as f32) as usize;
                    let row = &buf[by * stride..by * stride + l.width as usize];
                    if hit {
                        // Every pixel under the finger is the bar (its colour or its text).
                        assert!(row.iter().all(|&p| p == bg || p == fg), "{ww}x{wh} estop {estop}: row {y} is a hit but not drawn as the bar");
                    } else {
                        assert!(!row.contains(&bg), "{ww}x{wh} estop {estop}: row {y} shows the bar but is no hit");
                    }
                }
                // The bottom edge is always the bar, and the padding beyond the width is
                // never drawn.
                assert!(l.window_touch_in_bar(wh as f32 - 0.01, wh), "{ww}x{wh}");
                for row in 0..l.height as usize {
                    assert!(buf[row * stride + l.width as usize..(row + 1) * stride].iter().all(|&p| p == 0x1234_5678), "{ww}x{wh}: padding drawn");
                }
            }
        }
    }

    #[test]
    fn the_bar_is_a_good_target_and_leaves_room() {
        for (ww, wh) in WINDOWS {
            let (_, _, l) = half_res(ww, wh, false, false, &[], None);
            let bar_rows = (0..wh).filter(|&y| l.window_touch_in_bar(y as f32 + 0.5, wh)).count() as i32;
            // At least a seventh of the window, or 96 window pixels (48 buffer pixels).
            assert!(bar_rows >= (wh / 7).min(wh) - 2 && bar_rows >= 96.min(wh), "{ww}x{wh}: {bar_rows} rows");
            // On a real screen most of it is left for the picture and the text.
            if wh >= 700 {
                assert!(bar_rows <= wh / 4, "{ww}x{wh}: {bar_rows} rows");
            }
        }
    }

    #[test]
    fn touches_outside_the_window_or_nonsense() {
        let (_, _, l) = half_res(2400, 1080, false, false, &[], None);
        assert!(!l.window_touch_in_bar(-1.0, 1080));
        assert!(!l.window_touch_in_bar(0.0, 1080));
        assert!(!l.window_touch_in_bar(1080.0, 1080), "below the window");
        assert!(!l.window_touch_in_bar(1e9, 1080));
        assert!(!l.window_touch_in_bar(f32::NAN, 1080));
        assert!(!l.window_touch_in_bar(f32::INFINITY, 1080));
        assert!(!l.window_touch_in_bar(1079.0, 0), "no window size known");
        assert!(!l.window_touch_in_bar(1079.0, -5));
        // The same layout, full resolution (no scaling).
        let l = Layout { width: 100, height: 100, bar_top: 80, sim_button: None, text: Area { x: 0, y: 0, w: 0, h: 0 }, text_scale: 1, label_scale: 1, bar_scale: 1, lines_shown: 0, last_cut: false };
        assert!(l.window_touch_in_bar(80.0, 100) && !l.window_touch_in_bar(79.99, 100));
    }

    #[test]
    fn text_never_reaches_into_the_bar_or_past_the_edge() {
        // Long lines, many lines, unicode, control characters, emoji.
        let mut lines: Vec<String> = (0..200).map(|i| format!("!line {i}: {}", "x".repeat(i * 7))).collect();
        lines.push("°±é ß → 😀 \u{0301}\u{200b}\t\r\n\0".into());
        lines.push(String::new());
        lines.push("!".into());
        for (ww, wh) in WINDOWS {
            for estop in [false, true] {
                let (buf, stride, l) = half_res(ww, wh, estop, true, &lines, None);
                let (bg, fg) = if estop { (YELLOW, BLACK) } else { (RED, WHITE) };
                for row in l.bar_top.max(0) as usize..l.height as usize {
                    assert!(buf[row * stride..row * stride + l.width as usize].iter().all(|&p| p == bg || p == fg), "{ww}x{wh} estop {estop}: row {row}");
                }
            }
        }
    }

    #[test]
    fn huge_and_odd_pictures() {
        // A picture much bigger than the screen, a 1-pixel one, a strip, and one whose
        // pixel buffer is too short (drawn as nothing rather than read past its end).
        let big = vec![200u8; 1920 * 1080 * 3];
        let one = [10u8, 20, 30];
        let strip = vec![50u8; 4000 * 3];
        for (ww, wh) in WINDOWS {
            for img in [Some((&big[..], 1920, 1080)), Some((&one[..], 1, 1)), Some((&strip[..], 4000, 1)), Some((&strip[..], 1, 4000)), Some((&one[..], 640, 480)), Some((&one[..], 0, 0))] {
                let (_, _, l) = half_res(ww, wh, false, false, &[], img);
                assert_eq!(l.height, (wh / 2).max(1));
            }
        }
    }

    fn with_sim(win_w: i32, win_h: i32, sim: &SimSnapshot) -> (Vec<u32>, usize, Layout) {
        let (w, h) = ((win_w / 2).max(1) as usize, (win_h / 2).max(1) as usize);
        let stride = w.div_ceil(64) * 64;
        let mut buf = vec![0x1234_5678u32; stride * h];
        let img = vec![128u8; 64 * 48 * 3];
        let lines = to_lines(&(0..60).map(|i| format!("line {i}")).collect::<Vec<_>>());
        let mut c = Canvas { px: &mut buf, width: w, height: h, stride };
        let layout = draw(&mut c, &ScreenModel { image: Some((&img, 64, 48)), detections: None, lines: &lines, estop: true, estop_hint: false, sim: Some(sim), insets: Insets::default(), px_per_dp: 0.5 });
        (buf, stride, layout)
    }

    /// The simulator's button is drawn where a touch finds it, never on the bar; it is
    /// there only when the simulator can be turned on or off; while simulating the banner
    /// and the map are drawn.
    #[test]
    fn the_simulator_button_banner_and_map() {
        use robocar_core::drive::SimObject;
        let off = SimSnapshot { available: true, ..SimSnapshot::default() };
        let on = SimSnapshot {
            active: true,
            available: true,
            car: Some((0.0, 5.0, 1.0)),
            route: vec![(0.0, 0.0), (0.0, 30.0)],
            trail: vec![(0.0, 0.0), (0.0, 5.0)],
            obstacles: vec![SimObject { class: "cone".into(), x: 0.0, y: 10.0, r: 0.15 }],
            ..SimSnapshot::default()
        };
        let none = SimSnapshot::default();
        for (ww, wh) in WINDOWS {
            for s in [&off, &on, &none] {
                let (buf, stride, l) = with_sim(ww, wh, s);
                let Some(b) = l.sim_button else {
                    // Only too small a screen has no room for it, or nothing to turn on.
                    assert!(!(s.active || s.available) || wh < 400, "{ww}x{wh}");
                    continue;
                };
                assert!(s.active || s.available);
                assert!(b.y + b.h <= l.bar_top && b.w > 0 && b.h >= 24, "{ww}x{wh}: {b:?}");
                let bg = if s.active { YELLOW } else { GREY };
                let mut hits = 0;
                for y in (0..wh).step_by(3) {
                    for x in (0..ww).step_by(7) {
                        if l.window_touch_on_sim_button(x as f32 + 0.5, y as f32 + 0.5, ww, wh) {
                            hits += 1;
                            let (bx, by) = (((x as f32 + 0.5) * l.width as f32 / ww as f32) as usize, ((y as f32 + 0.5) * l.height as f32 / wh as f32) as usize);
                            assert!(!l.window_touch_in_bar(y as f32 + 0.5, wh));
                            let p = buf[by * stride + bx];
                            assert!(p == bg || p == if s.active { BLACK } else { WHITE }, "{ww}x{wh}: touch at {x},{y} not on the drawn button");
                        }
                    }
                }
                assert!(hits > 0, "{ww}x{wh}");
            }
        }
        // The banner and the map while simulating, on a phone in landscape.
        let (buf, stride, l) = with_sim(2400, 1080, &on);
        assert_eq!(buf[0], YELLOW, "the banner's background at the top left");
        let map_rows = &buf[(l.bar_top as usize / 2 + 5) * stride..(l.bar_top as usize - 5) * stride];
        assert!(map_rows.contains(&canvas::GREEN) && map_rows.contains(&RED), "the map below the picture");
        let (buf, _, _) = with_sim(2400, 1080, &off);
        assert_ne!(buf[0], YELLOW);
        // Nonsense touches.
        let l = with_sim(2400, 1080, &off).2;
        for (x, y) in [(f32::NAN, 10.0), (10.0, f32::INFINITY), (-1.0, -1.0), (1e9, 1e9)] {
            assert!(!l.window_touch_on_sim_button(x, y, 2400, 1080));
        }
        assert!(!l.window_touch_on_sim_button(2000.0, 900.0, 0, 0));
    }

    #[test]
    fn labels_for_every_distance() {
        assert_eq!(label("cone", 0.0), "cone");
        assert_eq!(label("cone", -1.0), "cone");
        assert_eq!(label("cone", f32::INFINITY), "cone");
        assert_eq!(label("cone", 0.04), "cone 0.0 m");
        assert_eq!(label("cone", 123.456), "cone 123.5 m");
        assert_eq!(label("", 1.0), " 1.0 m");
    }

    /// One frame as the app draws it: a window `win_w` x `win_h` at `dpi`, whose edges
    /// `win_insets` (window pixels) are covered, drawn at half size.
    struct Frame {
        buf: Vec<u32>,
        stride: usize,
        layout: Layout,
        geometry: Geometry,
    }

    fn frame(win_w: i32, win_h: i32, dpi: u32, win_insets: Insets, estop: bool, sim: Option<&SimSnapshot>) -> Frame {
        let lines = to_lines(&(0..60).map(|i| format!("!status line {i} {}", "x".repeat(i * 5))).collect::<Vec<_>>());
        frame_with(win_w, win_h, dpi, win_insets, estop, sim, &lines)
    }

    fn frame_with(win_w: i32, win_h: i32, dpi: u32, win_insets: Insets, estop: bool, sim: Option<&SimSnapshot>, lines: &[Line]) -> Frame {
        let img = vec![128u8; 64 * 48 * 3];
        frame_seeing(win_w, win_h, dpi, win_insets, estop, sim, lines, (&img, 64, 48), None)
    }

    #[allow(clippy::too_many_arguments)]
    fn frame_seeing(win_w: i32, win_h: i32, dpi: u32, win_insets: Insets, estop: bool, sim: Option<&SimSnapshot>, lines: &[Line], image: (&[u8], u32, u32), detections: Option<&Detections>) -> Frame {
        frame_at(2, win_w, win_h, dpi, win_insets, estop, sim, lines, image, detections)
    }

    /// As [`frame_seeing`], drawn at 1/`div` of the window's size.
    #[allow(clippy::too_many_arguments)]
    fn frame_at(div: i32, win_w: i32, win_h: i32, dpi: u32, win_insets: Insets, estop: bool, sim: Option<&SimSnapshot>, lines: &[Line], image: (&[u8], u32, u32), detections: Option<&Detections>) -> Frame {
        let (w, h) = ((win_w / div).max(1) as usize, (win_h / div).max(1) as usize);
        let stride = w.div_ceil(64) * 64;
        let mut buf = vec![0x1234_5678u32; stride * h];
        let geometry = Geometry::new(win_w, win_h, w as i32, h as i32, win_insets, Some(dpi));
        let mut c = Canvas { px: &mut buf, width: w, height: h, stride };
        let model = ScreenModel { image: Some(image), detections, lines, estop, estop_hint: true, sim, insets: geometry.insets, px_per_dp: geometry.px_per_dp };
        let layout = draw(&mut c, &model);
        Frame { buf, stride, layout, geometry }
    }

    /// Window sizes for the density tests: phones full screen in landscape and portrait,
    /// split screen (half and a third of a phone), tablets, a freeform window.
    const SIZES: [(i32, i32); 10] = [(2400, 1080), (1080, 2400), (3120, 1440), (2400, 540), (1080, 1180), (1200, 700), (2560, 1600), (1600, 2560), (1280, 800), (900, 600)];
    const DPIS: [u32; 8] = [120, 160, 240, 320, 420, 480, 560, 640];

    /// The system bars and cutouts a phone has, in window pixels at `dpi`: none, a status
    /// bar with a gesture or a 3-button navigation bar, in landscape a cutout on the left
    /// or on the right with the navigation bar on the other side, all sides at once.
    fn inset_cases(dpi: u32) -> Vec<Insets> {
        let p = |dp: i32| (dp as u32 * dpi).div_ceil(160) as i32;
        vec![
            Insets::default(),
            Insets { top: p(24), bottom: p(24), ..Insets::default() },
            Insets { top: p(32), bottom: p(48), ..Insets::default() },
            Insets { left: p(32), top: p(24), bottom: p(24), ..Insets::default() },
            Insets { right: p(32), top: p(24), bottom: p(24), ..Insets::default() },
            Insets { left: p(32), right: p(48), top: p(24), ..Insets::default() },
            Insets { left: p(48), right: p(32), top: p(24), ..Insets::default() },
            Insets { left: p(40), top: p(40), right: p(40), bottom: p(40) },
            Insets { top: p(80), bottom: p(80), ..Insets::default() },
        ]
    }

    #[test]
    fn nothing_is_drawn_under_the_system_bars_or_the_cutout() {
        // Regression: with targetSdk 35 Android 15 lays the window under the status bar,
        // the navigation bar and the cutout, and the status lines, the simulator's button
        // and the ends of the bar's words were drawn there, under them.
        let off = SimSnapshot { available: true, ..SimSnapshot::default() };
        let on = SimSnapshot { active: true, available: true, car: Some((0.0, 1.0, 0.0)), route: vec![(0.0, 0.0), (0.0, 20.0)], ..SimSnapshot::default() };
        let mut checked = 0;
        for (ww, wh) in SIZES {
            for dpi in [160, 420, 640] {
                for win_insets in inset_cases(dpi) {
                    for (estop, sim) in [(false, None), (true, Some(&off)), (true, Some(&on))] {
                        let f = frame(ww, wh, dpi, win_insets, estop, sim);
                        let (l, ins) = (f.layout, f.geometry.insets);
                        let (w, h) = (l.width, l.height);
                        let (x0, y0, x1, y1) = (ins.left, ins.top, w - ins.right, h - ins.bottom);
                        let (bg, fg) = if estop { (YELLOW, BLACK) } else { (RED, WHITE) };
                        let case = format!("{ww}x{wh} {dpi} dpi {win_insets:?} estop {estop} sim {}", sim.is_some());
                        for y in 0..h {
                            for x in 0..w {
                                let p = f.buf[y as usize * f.stride + x as usize];
                                let safe = x >= x0 && x < x1 && y >= y0 && y < y1;
                                if l.in_bar(y) {
                                    // The bar: its colour everywhere, its words in the safe part only.
                                    assert!(p == bg || (p == fg && safe), "{case}: bar pixel {x},{y}");
                                } else if !safe {
                                    assert_eq!(p, BLACK, "{case}: drawn under a system bar at {x},{y}");
                                }
                            }
                        }
                        // The bar's own safe part: at least 64 dp of the window (the
                        // window's rows on the bar that no system bar covers).
                        let uncovered = |y: i32| (((y as f32 + 0.5) * h as f32 / wh as f32) as i32) < y1;
                        let rows = (0..wh).filter(|&y| uncovered(y) && l.window_touch_in_bar(y as f32 + 0.5, wh)).count() as f32;
                        assert!(rows >= 64.0 * dpi as f32 / 160.0 - 2.0, "{case}: {rows} rows of bar");
                        // Its words are there (not cut away).
                        assert!((l.bar_top.max(y0)..y1).any(|y| f.buf[y as usize * f.stride..][x0 as usize..x1 as usize].contains(&fg)), "{case}: no words on the bar");
                        if let Some(b) = l.sim_button {
                            assert!(b.x >= x0 && b.x + b.w <= x1 && b.y >= y0 && b.y + b.h <= l.bar_top, "{case}: {b:?}");
                        }
                        // The status lines are drawn (in the safe part), where there is room.
                        let yellow = (y0..l.bar_top).any(|y| f.buf[y as usize * f.stride..][x0 as usize..x1 as usize].contains(&YELLOW));
                        let room = l.sim_button.map_or(l.bar_top, |b| b.y) - y0;
                        assert!(yellow || room < 24, "{case}: no status line in {room} rows");
                        checked += 1;
                    }
                }
            }
        }
        assert_eq!(checked, SIZES.len() * 3 * 9 * 3);
    }

    #[test]
    fn the_bar_and_the_buttons_are_big_enough_at_any_density() {
        // Regression: the bar was a seventh of the window and at least 96 window pixels:
        // 24 dp on a 640 dpi phone, less than 48 dp in split screen on any dense one.
        let off = SimSnapshot { available: true, ..SimSnapshot::default() };
        for (ww, wh) in SIZES {
            for dpi in DPIS {
                let f = frame(ww, wh, dpi, Insets::default(), false, Some(&off));
                let l = f.layout;
                let px_per_dp = dpi as f32 / 160.0;
                let case = format!("{ww}x{wh} at {dpi} dpi");
                let rows = (0..wh).filter(|&y| l.window_touch_in_bar(y as f32 + 0.5, wh)).count() as f32;
                assert!(rows >= 64.0 * px_per_dp - 2.0, "{case}: the bar is {} dp", rows / px_per_dp);
                // Not more than it needs to be: a seventh, or 64 dp, or 96 pixels.
                let most = (wh as f32 / 7.0).max(64.0 * px_per_dp).max(96.0) + 4.0;
                assert!(rows <= most, "{case}: the bar is {} dp", rows / px_per_dp);
                // The simulator's button: 48 dp high at least, in any window 150 dp high.
                match l.sim_button {
                    Some(b) => {
                        let win_rows = b.h as f32 * wh as f32 / l.height as f32;
                        assert!(win_rows >= 48.0 * px_per_dp - 2.0, "{case}: the button is {} dp", win_rows / px_per_dp);
                    }
                    None => assert!((wh as f32) < 150.0 * px_per_dp, "{case}: no room for the simulator's button"),
                }
            }
        }
    }

    #[test]
    fn insets_and_density_in_the_canvas_pixels() {
        let none = Insets::default();
        // Half size: halved, rounded up (a covered pixel is never used).
        let g = Geometry::new(2400, 1080, 1200, 540, Insets { left: 101, top: 64, right: 0, bottom: 63 }, Some(420));
        assert_eq!(g.insets, Insets { left: 51, top: 32, right: 0, bottom: 32 });
        assert!((g.px_per_dp - 420.0 / 160.0 / 2.0).abs() < 1e-6);
        // Unknown or nonsense density: Android's baseline.
        for d in [None, Some(0), Some(5), Some(1_000_000)] {
            assert_eq!(Geometry::new(2400, 1080, 1200, 540, none, d).px_per_dp, 0.5, "{d:?}");
        }
        // Insets larger than the window, negative, or meeting: none.
        assert_eq!(Geometry::new(100, 100, 50, 50, Insets { left: 60, right: 60, top: -5, bottom: 1000 }, None).insets, none);
        assert_eq!(Geometry::new(100, 100, 50, 50, Insets { top: 50, bottom: 50, left: 10, right: 0 }, None).insets, Insets { left: 5, ..none });
        // No window: nothing.
        assert_eq!(Geometry::new(0, 0, 1, 1, Insets { left: 9, top: 9, right: 9, bottom: 9 }, Some(420)).insets, none);
        assert_eq!(dp(0.5, 48.0), 24);
        assert_eq!(dp(1.3125, 64.0), 84);
        assert_eq!(dp(f32::NAN, 64.0), 0);
        // A window whose insets leave no room at all: the bar is all there is.
        let f = frame(200, 200, 640, Insets { top: 90, bottom: 90, ..none }, false, None);
        assert!(f.layout.in_bar(0) || f.layout.bar_top <= f.geometry.insets.top);
    }

    /// What the app shows while driving a route in the simulator: `Car::screen_lines` as
    /// robocar_core writes them, then the app's own (as render.rs adds them).
    fn driving_lines() -> Vec<Line> {
        let car = [
            "!SIMULATION: no car; the VESC, the GPS and the motion sensors are simulated",
            "following route: waypoint 3 of 12, 41.2 m to go",
            "safety slowing for an obstacle (detector 0.8 m/s): person 4.1 m ahead",
            "GPS 41.840123, -88.260456 ±3 m",
            "camera 15 fps",
            "VESC: simulated",
            "controller connected: hold LB to drive, B = emergency stop",
            "position ±1.2 m, heading 87° ±4°, gyro bias +0.02°/s",
            "compass: good (field 48 µT, dip 66°)",
            "steering: trim +0.01 learned",
            "slope: level",
            "light: day",
            "!compass: calibrating, drive a full circle",
        ];
        let mut v = vec![Line::new(Priority::Alert, "!The app was in the background: emergency stop engaged"), Line::new(Priority::Simulation, "Simulator: on (no car); turn it off with the button")];
        v.extend(car_lines(car.iter().map(|s| s.to_string()).collect()));
        for (p, t) in [
            (Priority::Device, "VESC: simulated"),
            (Priority::Gps, "GPS: 9 satellites, a fix every 0.2 s"),
            (Priority::Device, "camera: back, 640x480, 15 fps, exposure auto"),
            (Priority::Device, "model: ready: NNAPI qti-gpu (212 of 212 operations), 85 ms"),
            (Priority::Device, "calibration: camera height 0.30 m, pitch 2.0°"),
            (Priority::Sensors, "sensors: accelerometer, gyroscope, magnetometer, barometer (simulated for the car)"),
            (Priority::Device, "website on port 8000"),
            (Priority::Device, "Website: http://192.168.1.23:8000"),
        ] {
            v.push(Line::new(p, t));
        }
        v
    }

    #[test]
    fn the_car_lines_get_their_priorities() {
        let got: Vec<Priority> = driving_lines().iter().map(|l| l.priority).collect();
        use Priority::*;
        assert_eq!(&got[..15], [Alert, Simulation, Simulation, Driving, Safety, Gps, Sensors, Driving, Driving, Sensors, Sensors, Sensors, Sensors, Sensors, Alert]);
        // The navigation line is the first one, whatever its words ("waiting for GPS fix").
        let l: Vec<Line> = car_lines(vec!["waiting for GPS fix".into(), "GPS: no fix".into(), "safety clear".into()]).collect();
        assert_eq!(l.iter().map(|l| l.priority).collect::<Vec<_>>(), [Driving, Gps, Safety]);
    }

    /// A protection switched off in `[safety]` (`people`, `cones`): `Car::screen_lines`
    /// starts it with '!', so it is an alert (yellow), and it is drawn first in any window,
    /// whatever else there is to show.
    #[test]
    fn a_protection_switched_off_is_an_alert_that_is_always_drawn() {
        use robocar_core::config::{ConeMode, PeopleMode, SafetyConfig};
        let s = SafetyConfig { people: PeopleMode::Obstacle, cones: ConeMode::Ignore, ..SafetyConfig::default() };
        let off: Vec<String> = s.protections_off().iter().map(|l| format!("!{l}")).collect();
        let mut car = off.clone();
        car.extend(["following route: waypoint 3 of 12".to_string(), "safety clear".to_string(), "GPS: no fix".to_string()]);
        let mut lines: Vec<Line> = car_lines(car).collect();
        assert_eq!(lines.iter().map(|l| l.priority).collect::<Vec<_>>(), [Priority::Alert, Priority::Alert, Priority::Driving, Priority::Safety, Priority::Gps]);
        lines.extend(driving_lines());
        for (ww, wh) in SIZES {
            for dpi in [160, 420, 640] {
                let f = frame_with(ww, wh, dpi, Insets::default(), true, None, &lines);
                let mut sorted: Vec<&Line> = lines.iter().collect();
                sorted.sort_by_key(|l| l.priority);
                for o in &off {
                    let at = sorted.iter().position(|l| &l.text == o).unwrap();
                    assert!(at < f.layout.lines_shown, "{ww}x{wh} {dpi} dpi: {o} is line {at} of {} shown", f.layout.lines_shown);
                }
            }
        }
    }

    /// Someone driving from the website: the real car's screen line says who, it is a
    /// driving line (as the controller's), and a phone draws it among the first.
    #[test]
    fn the_website_driver_is_on_the_screen() {
        use robocar_core::car::{Car, Dirs};
        use robocar_core::drive::{Drive, RemoteInput};
        let dir = std::env::temp_dir().join(format!("robocar-screen-web-{}", std::process::id()));
        let dirs = Dirs { routes: dir.join("routes"), data: dir.join("data") };
        let car = Car::start(robocar_core::Config::default(), dirs, std::sync::Arc::new(robocar_core::platform::Silent));
        let held = Some(RemoteInput { throttle: 0.5, steer: 0.0, turbo: false });
        let until = Instant::now() + std::time::Duration::from_secs(3);
        let mut lines = Vec::new();
        while Instant::now() < until && !lines.iter().any(|l: &String| l.starts_with("website driving")) {
            car.remote_drive("browser", "192.168.1.23", held).unwrap();
            std::thread::sleep(std::time::Duration::from_millis(50));
            lines = car.screen_lines();
        }
        car.shutdown();
        let _ = std::fs::remove_dir_all(&dir);
        let mut lines: Vec<Line> = car_lines(lines).collect();
        let web = lines.iter().find(|l| l.text == "website driving: 192.168.1.23").unwrap_or_else(|| panic!("{lines:?}"));
        assert_eq!(web.priority, Priority::Driving);
        // As the app shows it, among its own lines: in the lines a phone in portrait draws.
        lines.extend(driving_lines().into_iter().skip(2));
        let f = frame_with(1080, 2400, 420, Insets::default(), false, None, &lines);
        let mut sorted: Vec<&Line> = lines.iter().collect();
        sorted.sort_by_key(|l| l.priority);
        let at = sorted.iter().position(|l| l.text.starts_with("website driving")).unwrap();
        assert!(at < f.layout.lines_shown, "line {at} of {} shown", f.layout.lines_shown);
    }

    #[test]
    fn text_is_sized_in_dp_at_every_density() {
        // Half size, as the app draws: px_per_dp = dpi / 320. Every density between 120 and
        // 640 dpi, not only the named ones.
        for dpi in 120..=640 {
            let p = dpi as f32 / 320.0;
            let (s, big) = (text_scale(p), big_scale(p));
            let cell = cell_dp(s, p);
            let reachable = (1..64).any(|k| (TEXT_DP.0..=TEXT_DP.1).contains(&cell_dp(k, p)));
            if reachable {
                assert!((TEXT_DP.0..=TEXT_DP.1).contains(&cell), "{dpi} dpi: scale {s} is {cell} dp");
            } else {
                // No integer scale is in the range: the nearest, never below the minimum
                // (unless the font's own size is already larger).
                assert!(cell >= TEXT_MIN_DP, "{dpi} dpi: scale {s} is {cell} dp");
                let off = |k: i32| (TEXT_DP.0 - cell_dp(k, p)).max(cell_dp(k, p) - TEXT_DP.1).max(0.0);
                for k in (1..64).filter(|&k| cell_dp(k, p) >= TEXT_MIN_DP) {
                    assert!(off(s) <= off(k) + 1e-4 || s == 1, "{dpi} dpi: scale {s} ({cell} dp), {k} is nearer");
                }
            }
            assert!(cell_dp(big, p) >= BIG_TEXT_DP && (big == 1 || cell_dp(big - 1, p) < BIG_TEXT_DP), "{dpi} dpi: big {big}");
            assert!(big >= s);
        }
        // The named ones, for the record.
        let at = |dpi: u32| text_scale(dpi as f32 / 320.0);
        assert_eq!([at(120), at(160), at(240), at(320), at(420), at(480), at(560), at(640)], [1, 1, 1, 2, 2, 2, 3, 3]);
        // Nonsense density: the baseline.
        for p in [0.0, -1.0, f32::NAN, f32::INFINITY] {
            assert_eq!((text_scale(p), big_scale(p)), (1, 1), "{p}");
        }
    }

    #[test]
    fn the_old_text_size_is_too_small() {
        // Regression: the status lines were the 8x8 font at scale 1 in the half-size buffer:
        // on a 420 dpi phone a character was 6 dp, half of normal text.
        let p = Geometry::new(1080, 2400, 540, 1200, Insets::default(), Some(420)).px_per_dp;
        assert!(cell_dp(1, p) < TEXT_MIN_DP, "{} dp", cell_dp(1, p));
        assert!(cell_dp(1, p) < TEXT_DP.0);
        assert_eq!(text_scale(p), 2);
        assert!((TEXT_DP.0..=TEXT_DP.1).contains(&cell_dp(2, p)));
        // As drawn: a phone in portrait and in landscape.
        for (ww, wh) in [(1080, 2400), (2400, 1080)] {
            let f = frame_with(ww, wh, 420, Insets::default(), false, None, &driving_lines());
            assert_eq!(f.layout.text_scale, 2, "{ww}x{wh}");
            assert!(cell_dp(f.layout.bar_scale, p) >= BIG_TEXT_DP, "{ww}x{wh}");
        }
    }

    /// Insets for the text tests: none, a phone's bars in portrait, a cutout in landscape.
    fn some_insets(dpi: u32) -> [Insets; 3] {
        let c = inset_cases(dpi);
        [c[0], c[2], c[5]]
    }

    #[test]
    fn status_text_is_readable_wrapped_and_prioritised() {
        let lines = driving_lines();
        let alerts = lines.iter().filter(|l| l.priority == Priority::Alert).count();
        let top = lines.iter().filter(|l| l.priority <= Priority::Simulation).count();
        assert_eq!((alerts, top), (2, 4));
        let off = SimSnapshot { available: true, ..SimSnapshot::default() };
        let on = SimSnapshot { active: true, available: true, car: Some((0.0, 1.0, 0.0)), route: vec![(0.0, 0.0), (0.0, 20.0)], ..SimSnapshot::default() };
        let (mut checked, mut big_windows) = (0, 0);
        for (ww, wh) in SIZES {
            for dpi in DPIS {
                for win_insets in some_insets(dpi) {
                    for (estop, sim) in [(false, None), (true, Some(&off)), (true, Some(&on))] {
                        let f = frame_with(ww, wh, dpi, win_insets, estop, sim, &lines);
                        let (l, ins, p) = (f.layout, f.geometry.insets, f.geometry.px_per_dp);
                        let case = format!("{ww}x{wh} {dpi} dpi {win_insets:?} estop {estop} sim {:?}", sim.map(|s| s.active));
                        let t = l.text;
                        // The text's area: in the safe part, above the bar and the button.
                        let empty = t.w == 0 || t.h == 0;
                        assert!(empty || (t.x >= ins.left && t.y >= ins.top && t.x + t.w <= l.width - ins.right && t.y + t.h <= l.bar_top), "{case}: {t:?}");
                        if let Some(b) = l.sim_button {
                            assert!(t.y + t.h <= b.y, "{case}: {t:?} {b:?}");
                            assert!(b.h as f32 >= 48.0 * p - 1.0, "{case}: the button {b:?}");
                        }
                        // The size: as aimed at, unless the window is too narrow or short for it.
                        let ideal = text_scale(p);
                        if l.text_scale < ideal {
                            assert!((cols(t.w, ideal) as i32) < MIN_COLS || rows_in(t.h, ideal) == 0, "{case}: scale {} for {t:?}", l.text_scale);
                        } else {
                            assert_eq!(l.text_scale, ideal, "{case}");
                        }
                        // A phone or tablet window (at least 320 x 240 dp in its safe part): the full size.
                        let (safe_w, safe_h) = ((l.width - ins.left - ins.right) as f32 / p, (l.height - ins.top - ins.bottom) as f32 / p);
                        if safe_w.min(safe_h) >= 240.0 && safe_w.max(safe_h) >= 320.0 {
                            assert_eq!(l.text_scale, ideal, "{case}: {safe_w}x{safe_h} dp");
                            assert!(cell_dp(l.text_scale, p) >= TEXT_MIN_DP || l.text_scale == 1, "{case}");
                            assert!(cell_dp(l.bar_scale, p) >= BIG_TEXT_DP, "{case}: the bar's words {} dp", cell_dp(l.bar_scale, p));
                            // The emergency stop and the alerts: all of them, in a window at
                            // least 300 dp both ways (a phone, either way round, or half of a
                            // big one); from 340 dp, the simulation's lines too. (Below that, at
                            // 12-16 dp a character, a few rows of 20 characters are all there is.)
                            let whole = |n: usize| l.lines_shown > n || (l.lines_shown == n && !l.last_cut);
                            assert!(whole(alerts) || safe_w.min(safe_h) < 300.0, "{case}: {} lines shown, {}", l.lines_shown, l.last_cut);
                            assert!(whole(top) || safe_w.min(safe_h) < 340.0, "{case}: {} lines shown, {}", l.lines_shown, l.last_cut);
                            big_windows += usize::from(safe_w.min(safe_h) >= 340.0);
                        }
                        // The most important line, at least its start, wherever a row fits.
                        if rows_in(t.h, 1) > 0 {
                            assert!(l.lines_shown >= 1, "{case}");
                        }
                        // Status text (white or yellow: the picture is grey) only in its area.
                        if sim.is_none() {
                            for y in ins.top..l.bar_top {
                                for x in ins.left..l.width - ins.right {
                                    let px = f.buf[y as usize * f.stride + x as usize];
                                    if px == WHITE || px == YELLOW {
                                        assert!(x >= t.x && x < t.x + t.w && y >= t.y && y < t.y + t.h, "{case}: text at {x},{y} outside {t:?}");
                                    }
                                }
                            }
                        }
                        checked += 1;
                    }
                }
            }
        }
        assert_eq!(checked, SIZES.len() * DPIS.len() * 3 * 3);
        // Most of them are phone-sized or larger (not only tiny windows).
        assert!(big_windows > checked / 2, "{big_windows} of {checked}");
    }

    #[test]
    fn no_overlay_hides_a_label() {
        // Regression: in landscape the SIMULATION banner (drawn after the boxes) covered the
        // label of a box at the top of the picture. Each layout is drawn twice, the box with
        // its label and the same box with none: the pixels that differ are the label's
        // visible part, and every lit pixel of its glyphs must be among them.
        let on = SimSnapshot { active: true, available: true, car: Some((0.0, 1.0, 0.0)), route: vec![(0.0, 0.0), (0.0, 20.0)], ..SimSnapshot::default() };
        let img = vec![128u8; 640 * 480 * 3];
        let seen = |name: &str, x1: f32, x2: f32| Detections {
            stamp: Instant::now(),
            width: 640,
            height: 480,
            inference_ms: 50.0,
            objects: vec![Detection { class_name: name.into(), x1, y1: 0.0, x2, y2: 300.0, distance: if name.is_empty() { 0.0 } else { 3.25 }, ..detection() }],
        };
        let lines = driving_lines();
        let text = label("person", 3.25);
        let mut checked = 0;
        for (ww, wh) in SIZES {
            for dpi in DPIS {
                for insets in some_insets(dpi) {
                    // At the top left (under the banner), the top middle, the top right.
                    for (x1, x2) in [(0.0, 200.0), (220.0, 420.0), (500.0, 640.0)] {
                        let case = format!("{ww}x{wh} {dpi} dpi {insets:?} box at x {x1}");
                        let with = frame_seeing(ww, wh, dpi, insets, true, Some(&on), &lines, (&img, 640, 480), Some(&seen("person", x1, x2)));
                        let without = frame_seeing(ww, wh, dpi, insets, true, Some(&on), &lines, (&img, 640, 480), Some(&seen("", x1, x2)));
                        let s = with.layout.label_scale;
                        let (lw, lh) = (canvas::text_width(&text, s), 8 * s);
                        let mut glyphs = vec![0u32; (lw * lh) as usize];
                        Canvas { px: &mut glyphs, width: lw as usize, height: lh as usize, stride: lw as usize }.text(0, 0, s, 1, None, &text);
                        let lit = glyphs.iter().filter(|&&p| p == 1).count();
                        let diff = with.buf.iter().zip(&without.buf).filter(|(a, b)| a != b).count();
                        // Where the picture is narrower than the label, its end is cut off
                        // (the picture's own edge, not an overlay).
                        let picture_w = (0..with.layout.height as usize).map(|y| with.buf[y * with.stride..][..with.layout.width as usize].iter().filter(|&&p| p == canvas::rgb(128, 128, 128)).count()).max().unwrap_or(0);
                        if picture_w as i32 >= lw {
                            assert!(diff >= lit, "{case}: {diff} of the label's {lit} glyph pixels visible");
                            checked += 1;
                        }
                        assert!(diff <= (lw * lh) as usize, "{case}: {diff} pixels differ");
                    }
                }
            }
        }
        assert!(checked > SIZES.len() * DPIS.len() * 3 * 3 / 2, "{checked}");
    }

    #[test]
    fn the_most_important_lines_come_first() {
        // Given least important first: the alert is drawn on the first row, the device
        // line last or not at all.
        let lines = [Line::new(Priority::Device, "device info"), Line::new(Priority::Gps, "GPS 1, 2"), Line::new(Priority::Alert, "!alert")];
        let (w, h) = (200usize, 22usize);
        let mut buf = vec![0u32; w * h];
        let mut c = Canvas { px: &mut buf, width: w, height: h, stride: w };
        let refs: Vec<&Line> = { let mut v: Vec<&Line> = lines.iter().collect(); v.sort_by_key(|l| l.priority); v };
        // Two rows of scale 1 (10 px apart) fit 22 px: the alert and the GPS.
        assert_eq!(draw_lines(&mut c, Area { x: 0, y: 0, w: 200, h: 22 }, 1, &refs), (2, false));
        assert!(buf[..8 * w].contains(&YELLOW) && !buf[..8 * w].contains(&WHITE));
        assert!(buf[10 * w..18 * w].contains(&WHITE));
        // A long line in the last row is cut, with "...".
        let long = Line::new(Priority::Alert, "word ".repeat(40));
        let mut buf = vec![0u32; w * h];
        let mut c = Canvas { px: &mut buf, width: w, height: h, stride: w };
        assert_eq!(draw_lines(&mut c, Area { x: 0, y: 0, w: 200, h: 22 }, 1, &[&long]), (1, true));
        // Continuation rows are indented: nothing in the first two columns of the second row.
        assert!((10..18).all(|y| buf[y * w..y * w + 16].iter().all(|&p| p == 0)));
        assert!(buf[10 * w..18 * w].contains(&WHITE));
        // No room: nothing, and no panic.
        let mut c = Canvas { px: &mut buf, width: w, height: h, stride: w };
        assert_eq!(draw_lines(&mut c, Area { x: 0, y: 0, w: 7, h: 22 }, 1, &[&long]), (0, false));
        assert_eq!(draw_lines(&mut c, Area { x: 0, y: 0, w: 200, h: 7 }, 1, &[&long]), (0, false));
        assert_eq!(draw_lines(&mut c, Area { x: -50, y: -50, w: -1, h: 300 }, 1, &[&long]), (0, false));
    }

    #[test]
    fn tiny_windows_and_odd_densities_do_not_panic() {
        let lines = driving_lines();
        let on = SimSnapshot { active: true, available: true, car: Some((0.0, 1.0, 0.0)), ..SimSnapshot::default() };
        let off = SimSnapshot { available: true, ..SimSnapshot::default() };
        for (ww, wh) in WINDOWS.into_iter().chain([(3, 900), (900, 3), (60, 2000), (2000, 60), (400, 300)]) {
            for dpi in [60, 120, 160, 420, 640, 2000] {
                for sim in [None, Some(&on), Some(&off)] {
                    for insets in [Insets::default(), Insets { left: 7, top: 30, right: 11, bottom: 30 }] {
                        let f = frame_with(ww, wh, dpi, insets, true, sim, &lines);
                        assert!(f.layout.text_scale >= 1 && f.layout.text.w >= 0 && f.layout.text.h >= 0, "{ww}x{wh} {dpi}");
                    }
                }
            }
        }
    }

    /// Landscape phone windows (window pixels, dpi): from a small 640 x 360 dp phone to a
    /// 2400 x 1080 one, 20:9 and 16:9, at several densities.
    fn landscape_windows() -> Vec<(i32, i32, u32)> {
        let mut v = Vec::new();
        for (w_dp, h_dp) in [(640, 360), (732, 412), (800, 360), (846, 412), (915, 412), (960, 540)] {
            for dpi in [160, 280, 320, 420, 480, 560] {
                let px = |dp: i32| (dp as u32 * dpi / 160) as i32;
                v.push((px(w_dp), px(h_dp), dpi));
            }
        }
        v.extend([(2400, 1080, 420), (2340, 1080, 400), (1600, 720, 320), (3120, 1440, 560), (1280, 720, 320), (1920, 1080, 480)]);
        v
    }

    /// The insets of a phone in each landscape at `dpi` (window pixels): the cutout (at the
    /// top edge in portrait) on the left in display rotation 90 (USB port right) and on
    /// the right in 270; the status bar on top; a gesture bar at the bottom or a 3-button
    /// bar at the side opposite the cutout. (rotation 90, rotation 270).
    fn flipped_insets(dpi: u32) -> Vec<(Insets, Insets)> {
        let p = |dp: i32| (dp as u32 * dpi).div_ceil(160) as i32;
        let mirror = |i: Insets| Insets { left: i.right, right: i.left, ..i };
        [
            Insets { left: p(32), top: p(24), bottom: p(16), ..Insets::default() },
            Insets { left: p(40), top: p(24), right: p(48), ..Insets::default() },
            Insets { top: p(24), right: p(48), ..Insets::default() },
            Insets { left: p(28), top: p(28), bottom: p(24), ..Insets::default() },
        ]
        .into_iter()
        .map(|i| (i, mirror(i)))
        .collect()
    }

    #[test]
    fn both_landscapes_at_phone_sizes_and_after_a_flip() {
        // The app is sensorLandscape: the phone shows rotation 90 or 270 and flips between
        // them while running. The cutout and the 3-button bar change sides; the window's
        // size does not. Everything must avoid them on either side, and the bar must stay
        // where it was, so a tap mapped with the layout drawn before the flip lands on the
        // bar drawn after it.
        let lines = driving_lines();
        let alerts = lines.iter().filter(|l| l.priority == Priority::Alert).count();
        let on = SimSnapshot { active: true, available: true, car: Some((0.0, 1.0, 0.0)), route: vec![(0.0, 0.0), (0.0, 20.0)], ..SimSnapshot::default() };
        let mut checked = 0;
        for (ww, wh, dpi) in landscape_windows() {
            for (r90, r270) in flipped_insets(dpi) {
                // Drawn at the size the app draws it.
                let div = draw_divisor(ww, wh, Some(dpi));
                let img = vec![128u8; 64 * 48 * 3];
                for (estop, sim) in [(false, None), (true, Some(&on))] {
                    let before = frame_at(div, ww, wh, dpi, r90, estop, sim, &lines, (&img, 64, 48), None);
                    let after = frame_at(div, ww, wh, dpi, r270, estop, sim, &lines, (&img, 64, 48), None);
                    let (bg, fg) = if estop { (YELLOW, BLACK) } else { (RED, WHITE) };
                    for (f, side) in [(&before, "rotation 90"), (&after, "rotation 270")] {
                        let (l, ins, p) = (f.layout, f.geometry.insets, f.geometry.px_per_dp);
                        let case = format!("{ww}x{wh} at {dpi} dpi, {side} {ins:?} estop {estop} sim {}", sim.is_some());
                        let (x0, y0, x1, y1) = (ins.left, ins.top, l.width - ins.right, l.height - ins.bottom);
                        for y in 0..l.height {
                            let row = &f.buf[y as usize * f.stride..][..l.width as usize];
                            for (x, &px) in row.iter().enumerate() {
                                let safe = (x as i32) >= x0 && (x as i32) < x1 && y >= y0 && y < y1;
                                if l.in_bar(y) {
                                    assert!(px == bg || (px == fg && safe), "{case}: bar pixel {x},{y}");
                                } else if !safe {
                                    assert_eq!(px, BLACK, "{case}: drawn under the cutout or a bar at {x},{y}");
                                }
                            }
                            // The bar reaches both edges, under the cutout and the 3-button bar too.
                            if l.in_bar(y) {
                                assert!(row[0] == bg && row[l.width as usize - 1] == bg, "{case}: row {y}");
                            }
                        }
                        // The text: in the safe part, at the size aimed at, the alerts whole.
                        let t = l.text;
                        assert!(t.x >= x0 && t.x + t.w <= x1 && t.y >= y0 && t.y + t.h <= l.bar_top, "{case}: {t:?}");
                        assert_eq!(l.text_scale, text_scale(p), "{case}");
                        // 12-14 dp a character, or 10-12 where the font's scales allow no
                        // better; 16 dp (the font's own size) on a 160 dpi screen.
                        let cell = cell_dp(l.text_scale, p);
                        assert!((TEXT_MIN_DP..=TEXT_DP.1 + 0.3).contains(&cell) || (dpi == 160 && cell == 16.0), "{case}: {cell} dp at 1/{div}");
                        assert!(cell_dp(l.bar_scale, p) >= BIG_TEXT_DP, "{case}: the bar's words {} dp", cell_dp(l.bar_scale, p));
                        assert!(l.lines_shown > alerts || (l.lines_shown == alerts && !l.last_cut), "{case}: {} lines", l.lines_shown);
                        // The bar: 64 dp at least of uncovered window.
                        let rows = (0..wh).filter(|&y| l.window_touch_in_bar(y as f32 + 0.5, wh) && ((y as f32 + 0.5) * l.height as f32 / wh as f32) < y1 as f32).count();
                        assert!(rows as f32 >= 64.0 * dpi as f32 / 160.0 - 2.0, "{case}: {rows} rows of bar");
                        if let Some(b) = l.sim_button {
                            assert!(b.x >= x0 && b.x + b.w <= x1 && b.y >= y0 && b.y + b.h <= l.bar_top, "{case}: {b:?}");
                        }
                    }
                    // The same room either way round: the same sizes, as many lines, the bar
                    // in the same rows; mirrored, the areas keep their width.
                    let (a, b) = (before.layout, after.layout);
                    let case = format!("{ww}x{wh} at {dpi} dpi, {r90:?} flipped, estop {estop}");
                    assert_eq!((a.bar_top, a.text_scale, a.bar_scale, a.lines_shown, a.last_cut), (b.bar_top, b.text_scale, b.bar_scale, b.lines_shown, b.last_cut), "{case}");
                    assert_eq!((a.text.w, a.text.h), (b.text.w, b.text.h), "{case}");
                    for y in 0..wh {
                        let at = y as f32 + 0.5;
                        assert_eq!(a.window_touch_in_bar(at, wh), b.window_touch_in_bar(at, wh), "{case}: window row {y}");
                    }
                    if let (Some(sa), Some(sb)) = (a.sim_button, b.sim_button) {
                        assert_eq!((sa.w, sa.h, sa.y), (sb.w, sb.h, sb.y), "{case}");
                        // A tap on the button where it was drawn before the flip, mapped with the
                        // new layout: on it as long as it covers that spot, never on the bar.
                        let (cx, cy) = ((sa.x + sa.w / 2) as f32 * ww as f32 / a.width as f32, (sa.y + sa.h / 2) as f32 * wh as f32 / a.height as f32);
                        assert!(!b.window_touch_in_bar(cy, wh), "{case}");
                        if (sa.x - sb.x).abs() < sa.w / 2 {
                            assert!(b.window_touch_on_sim_button(cx, cy, ww, wh), "{case}: {sa:?} -> {sb:?}");
                        }
                    }
                    checked += 1;
                }
            }
        }
        assert_eq!(checked, landscape_windows().len() * 4 * 2);
    }

    #[test]
    fn small_landscape_phones_are_drawn_at_full_size() {
        // Regression: a 720p phone (320 dpi, 800 x 360 dp in landscape) drawn at half size
        // had 1 canvas pixel per dp, so the 8x8 font was 8 or 16 dp: 16 dp lines, and on a
        // screen 360 dp high only the alerts and the simulator's lines had room.
        assert_eq!(draw_divisor(1600, 720, Some(320)), 1);
        assert_eq!(draw_divisor(1280, 720, Some(320)), 1);
        assert_eq!(draw_divisor(1520, 720, Some(280)), 1);
        // 480 dpi: 10.7 dp at half size, 13.3 at full.
        assert_eq!(draw_divisor(1920, 1080, Some(480)), 1);
        // Dense phones draw at half size, already in range; so does a 160 dpi one (16 dp
        // either way), and anything too large to fill at full size.
        for (w, h, dpi) in [(2400, 1080, 420), (2340, 1080, 400), (3120, 1440, 560), (2400, 1080, 480), (640, 360, 160), (2560, 1600, 320), (0, 0, 320)] {
            assert_eq!(draw_divisor(w, h, Some(dpi)), 2, "{w}x{h} at {dpi}");
        }
        assert_eq!(draw_divisor(1280, 720, None), 2, "unknown density: the baseline");
        let lines = driving_lines();
        let img = vec![128u8; 64 * 48 * 3];
        let shown = |div: i32| frame_at(div, 1600, 720, 320, Insets { left: 64, top: 48, bottom: 32, ..Insets::default() }, false, None, &lines, (&img, 64, 48), None).layout;
        let (half, full) = (shown(2), shown(1));
        assert_eq!((cell_dp(half.text_scale, 1.0), cell_dp(full.text_scale, 2.0)), (16.0, 12.0));
        assert!(full.lines_shown >= half.lines_shown + 3, "{} lines at full size, {} at half", full.lines_shown, half.lines_shown);
    }

    #[test]
    fn rounded_corners_cut_nothing_but_the_bar() {
        // A 2400 x 1080 phone at 420 dpi with corners of 120 px (46 dp) radius, in either
        // landscape: the status bar's 24 dp alone leaves the top corners of the text and
        // the picture under the curve.
        let (ww, wh, dpi, r) = (2400, 1080, 420, 120);
        let corners = |w: i32| (Some(RoundCorner { radius: r, x: r, y: r }), Some(RoundCorner { radius: r, x: w - r, y: r }));
        let top = 63;
        let (tl, tr) = corners(ww);
        // No cutout on that side: a few pixels sideways, not 57 more rows.
        let i = Insets { top, ..Insets::default() }.clear_of_corners(ww, tl, tr);
        let side = (r as f64 - ((r * r - (r - top) * (r - top)) as f64).sqrt()).ceil() as i32;
        assert_eq!(i, Insets { left: side, top, right: side, bottom: 0 });
        assert!((14..=16).contains(&side), "{side}");
        // The cutout's inset is already clear of the corner on its side.
        let i = Insets { left: 84, top, ..Insets::default() }.clear_of_corners(ww, tl, tr);
        assert_eq!(i, Insets { left: 84, top, right: side, bottom: 0 });
        // No status bar (no top inset): the cheaper of the two, the same both ways.
        let i = Insets::default().clear_of_corners(ww, tl, tr);
        assert_eq!((i.left, i.top, i.right), (r, 0, r));
        // A portrait split-screen window narrower than tall: still sideways when cheaper.
        let i = Insets { top: 90, ..Insets::default() }.clear_of_corners(1080, Some(RoundCorner { radius: r, x: r, y: r }), None);
        assert!(i.left > 0 && i.left < 10 && i.right == 0 && i.top == 90, "{i:?}");
        // Corners that do not touch the window, nonsense, or already clear: unchanged.
        let i0 = Insets { left: 10, top: 20, right: 30, bottom: 40 };
        assert_eq!(i0.clear_of_corners(ww, None, None), i0);
        assert_eq!(i0.clear_of_corners(ww, Some(RoundCorner { radius: 0, x: 5, y: 5 }), Some(RoundCorner { radius: -3, x: 0, y: 0 })), i0);
        assert_eq!(i0.clear_of_corners(ww, Some(RoundCorner { radius: i32::MAX, x: i32::MAX, y: 0 }), None), i0);
        assert_eq!(Insets { left: 200, top: 200, ..i0 }.clear_of_corners(ww, tl, tr).left, 200);
        // Drawn: nothing but the bar's colour outside the rounded screen, in either landscape.
        let lines = driving_lines();
        for (r90, r270) in flipped_insets(dpi) {
            for win_insets in [r90, r270] {
                let (tl, tr) = corners(ww);
                let grown = win_insets.clear_of_corners(ww, tl, tr);
                let f = frame_with(ww, wh, dpi, grown, true, None, &lines);
                let l = f.layout;
                let k = ww as f64 / l.width as f64;
                for y in 0..l.bar_top {
                    for x in 0..l.width {
                        let px = f.buf[y as usize * f.stride + x as usize];
                        if px == BLACK {
                            continue;
                        }
                        // The window pixels this canvas pixel covers, all of them.
                        for (wx, wy) in [(x as f64 * k, y as f64 * k), ((x + 1) as f64 * k - 1.0, y as f64 * k)] {
                            let cut = |cx: f64, cy: f64| (wy < cy) && ((wx < cx && cx < r as f64 + 1.0) || (wx > cx && cx > (ww - r - 1) as f64)) && (wx - cx).hypot(wy - cy) > r as f64;
                            assert!(!cut(r as f64, r as f64) && !cut((ww - r) as f64, r as f64), "{win_insets:?}: drawn at {x},{y} under a rounded corner");
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn insets_are_read_again_soon_after_the_phone_turns() {
        let t0 = Instant::now();
        let at = |ms: u64| t0 + Duration::from_millis(ms);
        let mut p = InsetsPoll::default();
        assert!(p.due(at(0), None), "the first time");
        assert!(!p.due(at(500), Some(270)) && p.due(at(1000), Some(270)) && !p.due(at(1500), Some(270)), "once a second");
        // Turned over: four times a second for three seconds, then once a second again.
        assert!(!p.due(at(1100), Some(90)), "not more often than the fast rate");
        assert!(p.due(at(1250), Some(90)) && !p.due(at(1400), Some(90)) && p.due(at(1500), Some(90)));
        let fast = (16..41).filter(|&k| p.due(at(k * 100), Some(90))).count();
        assert!((7..=10).contains(&fast), "{fast} reads in 2.5 s (polled every 100 ms)");
        assert!(!p.due(at(4300), Some(90)) && p.due(at(5100), Some(90)));
        // Gravity lost for a moment is no turn.
        assert!(!p.due(at(5300), None) && !p.due(at(5400), Some(90)));
    }

    /// Writes the screen as PNG files for a look: `ROBOCAR_SCREENSHOTS=<dir> cargo test -p
    /// robocar_android screenshots -- --ignored`.
    #[test]
    #[ignore]
    fn screenshots() {
        let dir = std::path::PathBuf::from(std::env::var("ROBOCAR_SCREENSHOTS").expect("ROBOCAR_SCREENSHOTS"));
        std::fs::create_dir_all(&dir).unwrap();
        let on = SimSnapshot {
            active: true,
            available: true,
            car: Some((0.0, 12.0, 1.5)),
            route: vec![(0.0, 0.0), (0.0, 20.0), (15.0, 30.0), (30.0, 30.0)],
            trail: vec![(0.0, 0.0), (0.2, 6.0), (0.0, 12.0)],
            obstacles: vec![robocar_core::drive::SimObject { class: "person".into(), x: 0.5, y: 17.0, r: 0.3 }],
            ..SimSnapshot::default()
        };
        // A picture: a gradient with a box where a person is.
        let (iw, ih) = (640u32, 480u32);
        let img: Vec<u8> = (0..iw * ih).flat_map(|i| [(i % iw * 255 / iw) as u8, 90, (i / iw * 255 / ih) as u8]).collect();
        let d = Detections { stamp: std::time::Instant::now(), width: iw, height: ih, inference_ms: 85.0, objects: vec![detection()] };
        let lines = driving_lines();
        let at = |dpi: u32| move |dp: u32| (dp * dpi).div_ceil(160) as i32;
        let p = at(420);
        // Rounded corners of 46 dp at the top of a 2400 x 1080 phone, in either landscape.
        let corners = |ww: i32, i: Insets| i.clear_of_corners(ww, Some(RoundCorner { radius: 120, x: 120, y: 120 }), Some(RoundCorner { radius: 120, x: ww - 120, y: 120 }));
        let (p160, p320) = (at(160), at(320));
        for (name, ww, wh, dpi, insets) in [
            ("portrait-420dpi", 1080, 2400, 420, Insets { top: p(32), bottom: p(48), ..Insets::default() }),
            ("landscape-420dpi", 2400, 1080, 420, Insets { left: p(32), top: p(24), bottom: p(24), ..Insets::default() }),
            // Display rotation 90 (USB port right): the cutout on the left; 270: on the right.
            ("landscape-rot90-2400x1080-420dpi", 2400, 1080, 420, corners(2400, Insets { left: p(32), top: p(24), bottom: p(16), ..Insets::default() })),
            ("landscape-rot270-2400x1080-420dpi", 2400, 1080, 420, corners(2400, Insets { right: p(32), top: p(24), bottom: p(16), ..Insets::default() })),
            ("landscape-rot270-3button-2400x1080-420dpi", 2400, 1080, 420, Insets { left: p(48), right: p(32), top: p(24), ..Insets::default() }),
            // Small phones: 640 x 360 dp and 800 x 360 dp.
            ("landscape-rot90-640x360dp-160dpi", 640, 360, 160, Insets { left: p160(24), top: p160(24), bottom: p160(16), ..Insets::default() }),
            ("landscape-rot270-1280x720-320dpi", 1280, 720, 320, Insets { right: p320(24), top: p320(24), bottom: p320(16), ..Insets::default() }),
            ("landscape-rot90-1600x720-320dpi", 1600, 720, 320, Insets { left: p320(32), top: p320(24), right: p320(48), ..Insets::default() }),
        ] {
            // As the app draws it, simulating and (landscape) driving the real car.
            let div = draw_divisor(ww, wh, Some(dpi));
            let (w, h) = ((ww / div) as usize, (wh / div) as usize);
            let driving: Vec<Line> = lines.iter().filter(|l| l.priority != Priority::Simulation && !l.text.contains("simulat")).cloned().collect();
            let variants: &[(&str, Option<&SimSnapshot>, &[Line])] = if name.starts_with("landscape-rot") { &[("", Some(&on), &lines), ("-driving", None, &driving)] } else { &[("", Some(&on), &lines)] };
            for &(suffix, sim, shown_lines) in variants {
                let mut buf = vec![0u32; w * h];
                let g = Geometry::new(ww, wh, w as i32, h as i32, insets, Some(dpi));
                let mut c = Canvas { px: &mut buf, width: w, height: h, stride: w };
                let model = ScreenModel { image: Some((&img, iw, ih)), detections: Some(&d), lines: shown_lines, estop: true, estop_hint: true, sim, insets: g.insets, px_per_dp: g.px_per_dp };
                let l = draw(&mut c, &model);
                let path = dir.join(format!("{name}{suffix}.png"));
                std::fs::write(&path, png(&buf, w, h)).unwrap();
                eprintln!("{}: {w}x{h} (1/{div}), text scale {} ({:.1} dp), bar {} ({:.1} dp), {} of {} lines", path.display(), l.text_scale, cell_dp(l.text_scale, g.px_per_dp), l.bar_scale, cell_dp(l.bar_scale, g.px_per_dp), l.lines_shown, shown_lines.len());
            }
        }
    }

    /// A PNG of RGBA_8888 pixels (as the window holds them), uncompressed.
    fn png(px: &[u32], w: usize, h: usize) -> Vec<u8> {
        fn crc(data: &[u8]) -> u32 {
            let mut c = !0u32;
            for &b in data {
                c ^= b as u32;
                for _ in 0..8 {
                    c = if c & 1 == 1 { 0xedb8_8320 ^ (c >> 1) } else { c >> 1 };
                }
            }
            !c
        }
        fn chunk(out: &mut Vec<u8>, kind: &[u8], data: &[u8]) {
            out.extend((data.len() as u32).to_be_bytes());
            let body: Vec<u8> = kind.iter().chain(data).copied().collect();
            out.extend(&body);
            out.extend(crc(&body).to_be_bytes());
        }
        let raw: Vec<u8> = (0..h).flat_map(|y| std::iter::once(0u8).chain(px[y * w..(y + 1) * w].iter().flat_map(|p| p.to_le_bytes()))).collect();
        // zlib with stored deflate blocks.
        let mut z = vec![0x78, 0x01];
        for (i, block) in raw.chunks(65_535).enumerate() {
            let last = (i + 1) * 65_535 >= raw.len();
            z.push(last as u8);
            z.extend((block.len() as u16).to_le_bytes());
            z.extend((!(block.len() as u16)).to_le_bytes());
            z.extend(block);
        }
        let (mut a, mut b) = (1u32, 0u32);
        for &byte in &raw {
            a = (a + byte as u32) % 65_521;
            b = (b + a) % 65_521;
        }
        z.extend((b << 16 | a).to_be_bytes());
        let mut out = b"\x89PNG\r\n\x1a\n".to_vec();
        let mut ihdr = Vec::new();
        ihdr.extend((w as u32).to_be_bytes());
        ihdr.extend((h as u32).to_be_bytes());
        ihdr.extend([8, 6, 0, 0, 0]);
        chunk(&mut out, b"IHDR", &ihdr);
        chunk(&mut out, b"IDAT", &z);
        chunk(&mut out, b"IEND", &[]);
        out
    }
}
