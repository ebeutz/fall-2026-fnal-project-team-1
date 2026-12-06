//! What the phone's own screen shows: the camera picture with the detected objects, the
//! car's status lines, and the emergency stop bar at the bottom; with the simulator, its
//! button, and while simulating a SIMULATION banner and the simulated car's map.
//!
//! The Pi had no screen; the website was the only view. The phone on the car is the
//! obvious place to see what the car sees and to stop it.

use super::canvas::{self, ellipsize, fit, Canvas, BLACK, GREY, RED, WHITE, YELLOW};
use super::estop::bar_height;
use super::map::{self, Area};
use robocar_core::drive::SimSnapshot;
use robocar_core::msgs::Detections;

/// Everything drawn in one frame.
pub struct ScreenModel<'a> {
    /// The upright camera picture: packed RGB, width, height.
    pub image: Option<(&'a [u8], u32, u32)>,
    pub detections: Option<&'a Detections>,
    pub lines: &'a [String],
    pub estop: bool,
    /// "Wait 3 s" after a refused release.
    pub estop_hint: bool,
    /// The simulator, if the app has one.
    pub sim: Option<&'a SimSnapshot>,
    /// What the system bars and the display cutout cover, in canvas pixels: nothing but
    /// the stop bar's colour is drawn there (see [`Geometry`]).
    pub insets: Insets,
    /// Canvas pixels per dp: touch targets are sized in dp.
    pub px_per_dp: f32,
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

/// Android's baseline density (`DisplayMetrics.DENSITY_DEFAULT`): 1 px per dp.
pub const DENSITY_DEFAULT: u32 = 160;

/// The emergency stop bar's height outside the insets, at least.
pub const BAR_MIN_DP: f32 = 64.0;
/// Every other button's height, at least (Android's touch target size).
pub const BUTTON_MIN_DP: f32 = 48.0;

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

/// Where things ended up (for touches).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    pub width: i32,
    pub height: i32,
    /// Top of the emergency stop bar; it reaches the bottom of the screen.
    pub bar_top: i32,
    /// The simulator's on/off button, when shown.
    pub sim_button: Option<Area>,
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

/// Text size for a screen this wide: about 45-90 characters per line.
pub fn text_scale(width: i32) -> i32 {
    (width / 480).max(1)
}

/// The label of a detected object: class and distance.
pub fn label(class: &str, distance: f32) -> String {
    if distance.is_finite() && distance > 0.0 {
        format!("{class} {distance:.1} m")
    } else {
        class.to_string()
    }
}

pub fn draw(c: &mut Canvas, m: &ScreenModel) -> Layout {
    let (w, h) = (c.width as i32, c.height as i32);
    c.fill(0, 0, w, h, BLACK);
    // What the system bars and the cutout leave (the insets clamped to the canvas).
    let ins = m.insets;
    let (sx, sy) = (ins.left.clamp(0, w), ins.top.clamp(0, h));
    let (sw, sh) = ((w - sx - ins.right.max(0)).max(0), (h - sy - ins.bottom.max(0)).max(0));
    let (safe_right, safe_bottom) = (sx + sw, sy + sh);
    // The bar: its safe part at least BAR_MIN_DP high, and below it the bottom inset down
    // to the edge (a tap there, where the system lets one through, stops the car too).
    let bar_h = bar_height(sh, m.px_per_dp);
    let bar_top = safe_bottom - bar_h;
    let scale = text_scale(sw.min(sh).max(1) * 4 / 3);
    let line_h = 10 * scale;

    // Camera picture: the top half in portrait, the left 60 % in landscape. While
    // simulating it shares that place with the map: the picture the first half of it.
    let landscape = sw > sh;
    let content_h = (bar_top - sy).max(0);
    let (iw_area, ih_area) = if landscape { (sw * 3 / 5, content_h) } else { (sw, content_h / 2) };
    let simulating = m.sim.is_some_and(|s| s.active);
    let (pw, ph) = match (simulating, landscape) {
        (false, _) => (iw_area, ih_area),
        (true, true) => (iw_area, ih_area / 2),
        (true, false) => (iw_area / 2, ih_area),
    };
    if let Some(s) = m.sim.filter(|s| s.active) {
        let a = if landscape { Area { x: sx, y: sy + ph, w: iw_area, h: ih_area - ph } } else { Area { x: sx + pw, y: sy, w: iw_area - pw, h: ih_area } };
        map::draw(c, a, s, scale);
    }
    if let Some((px, iw, ih)) = m.image {
        if let Some(f) = fit(iw, ih, sx, sy, pw, ph) {
            c.image(px, iw, ih, f);
            if let Some(d) = m.detections {
                draw_boxes(c, d, iw, ih, f, scale);
            }
        }
    } else if 12 * scale <= pw {
        // (Below the picture's place the bar, drawn last, covers what does not fit.)
        let text = ellipsize("no camera picture", ((pw - 4 * scale) / (8 * scale)) as usize);
        c.text(sx + 4 * scale, sy + 4 * scale, scale, GREY, None, &text);
    }

    if simulating && 10 * scale <= pw {
        let banner = ellipsize("SIMULATION", (pw / (8 * scale) - 1) as usize);
        c.text(sx + 2 * scale, sy + 2 * scale, scale, BLACK, Some(YELLOW), &banner);
    }

    // Status lines beside or below the picture.
    let (tx, ty) = if landscape { (sx + iw_area + 4 * scale, sy + 4 * scale) } else { (sx + 4 * scale, sy + ih_area + 4 * scale) };
    let max_chars = ((safe_right - tx - 2 * scale) / (8 * scale)).max(0) as usize;
    // The simulator's button at the bottom of the text, above the bar: a finger's size
    // (BUTTON_MIN_DP at least).
    let sim_button = m.sim.filter(|s| s.active || s.available).and_then(|s| {
        let bh = dp(m.px_per_dp, BUTTON_MIN_DP).max(3 * line_h).max(24);
        let (bx, bw) = (tx, safe_right - tx - 4 * scale);
        let by = bar_top - bh - 2 * scale;
        if bw < 8 * scale || by < ty {
            return None;
        }
        let (bg, fg, label) = if s.active { (YELLOW, BLACK, "SIMULATOR OFF") } else { (GREY, WHITE, "SIMULATOR ON (no car)") };
        c.fill(bx, by, bw, bh, bg);
        let label = ellipsize(label, (bw / (8 * scale)).max(1) as usize);
        c.text(bx + (bw - canvas::text_width(&label, scale)) / 2, by + (bh - 8 * scale) / 2, scale, fg, None, &label);
        Some(Area { x: bx, y: by, w: bw, h: bh })
    });
    let text_bottom = sim_button.map_or(bar_top, |b| b.y - scale);
    let mut y = ty;
    for line in m.lines {
        if y + line_h > text_bottom {
            break;
        }
        let color = if line.starts_with('!') { YELLOW } else { WHITE };
        c.text(tx, y, scale, color, None, &ellipsize(line.trim_start_matches('!'), max_chars));
        y += line_h;
    }

    // The emergency stop bar: the whole width and down to the bottom edge; its words in
    // its safe part, centred.
    // (Taller than the safe part when that is small: the words go in the safe part.)
    let (words_top, words_h) = (bar_top.max(sy), safe_bottom - bar_top.max(sy));
    let big = (words_h / 24).clamp(1, 3 * scale);
    let (bg, fg, title) = if m.estop { (YELLOW, BLACK, "STOPPED - tap to RELEASE") } else { (RED, WHITE, "EMERGENCY STOP") };
    c.fill(0, bar_top, w, h - bar_top, bg);
    let mid = sx + sw / 2;
    if 8 * big <= words_h {
        let title = ellipsize(title, (sw / (8 * big)) as usize);
        c.text(mid - canvas::text_width(&title, big) / 2, words_top + (words_h - 8 * big) / 2, big, fg, None, &title);
    }
    let hint_y = words_top + (words_h - 8 * big) / 2 + 8 * big + 2 * scale;
    if m.estop && m.estop_hint && hint_y + 8 * scale <= safe_bottom {
        let hint = ellipsize("released 3 s after the last tap", (sw / (8 * scale)) as usize);
        c.text(mid - canvas::text_width(&hint, scale) / 2, hint_y, scale, fg, None, &hint);
    }
    Layout { width: w, height: h, bar_top, sim_button }
}

fn draw_boxes(c: &mut Canvas, d: &Detections, iw: u32, ih: u32, f: canvas::Fit, scale: i32) {
    // The boxes are in the detector's image; normally the same size as the picture.
    let sx = if d.width > 0 { iw as f32 / d.width as f32 } else { 1.0 } * f.scale;
    let sy = if d.height > 0 { ih as f32 / d.height as f32 } else { 1.0 } * f.scale;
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
        let ty = if y - 9 * scale >= f.y { y - 9 * scale } else { y + scale };
        c.text(x, ty, scale, BLACK, Some(color), &text);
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
        }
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
        let lines = vec!["teleop: LB to drive".to_string(), "!camera permission missing".to_string(), "x".repeat(500)];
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
        assert_eq!(text_scale(540), 1);
        assert_eq!(text_scale(1080), 2);
    }

    /// Draws a frame the way the app does: a window `win_w` x `win_h` drawn at half
    /// resolution (at least 1 x 1), with a buffer stride padded to 64 pixels like gralloc.
    fn half_res(win_w: i32, win_h: i32, estop: bool, hint: bool, lines: &[String], image: Option<(&[u8], u32, u32)>) -> (Vec<u32>, usize, Layout) {
        let (w, h) = ((win_w / 2).max(1) as usize, (win_h / 2).max(1) as usize);
        let stride = w.div_ceil(64) * 64;
        let mut buf = vec![0x1234_5678u32; stride * h];
        let mut c = Canvas { px: &mut buf, width: w, height: h, stride };
        let layout = draw(&mut c, &ScreenModel { image, detections: None, lines, estop, estop_hint: hint, sim: None, insets: Insets::default(), px_per_dp: 0.5 });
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
        let l = Layout { width: 100, height: 100, bar_top: 80, sim_button: None };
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
        let lines: Vec<String> = (0..60).map(|i| format!("line {i}")).collect();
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
        assert_eq!(buf[2 * stride + 2], YELLOW, "the banner's background at the top left");
        let map_rows = &buf[(l.bar_top as usize / 2 + 5) * stride..(l.bar_top as usize - 5) * stride];
        assert!(map_rows.contains(&canvas::GREEN) && map_rows.contains(&RED), "the map below the picture");
        let (buf, _, _) = with_sim(2400, 1080, &off);
        assert_ne!(buf[2 * stride + 2], YELLOW);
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
        assert_eq!(text_scale(0), 1);
        assert_eq!(text_scale(-5), 1);
        assert_eq!(text_scale(4800), 10);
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
        let (w, h) = ((win_w / 2).max(1) as usize, (win_h / 2).max(1) as usize);
        let stride = w.div_ceil(64) * 64;
        let mut buf = vec![0x1234_5678u32; stride * h];
        let geometry = Geometry::new(win_w, win_h, w as i32, h as i32, win_insets, Some(dpi));
        let img = vec![128u8; 64 * 48 * 3];
        let lines: Vec<String> = (0..60).map(|i| format!("!status line {i} {}", "x".repeat(i * 5))).collect();
        let mut c = Canvas { px: &mut buf, width: w, height: h, stride };
        let model = ScreenModel { image: Some((&img, 64, 48)), detections: None, lines: &lines, estop, estop_hint: true, sim, insets: geometry.insets, px_per_dp: geometry.px_per_dp };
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
}
