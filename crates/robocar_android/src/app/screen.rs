//! What the phone's own screen shows: the camera picture with the detected objects, the
//! car's status lines, and the emergency stop bar at the bottom.
//!
//! The Pi had no screen; the website was the only view. The phone on the car is the
//! obvious place to see what the car sees and to stop it.

use super::canvas::{self, ellipsize, fit, Canvas, BLACK, GREY, RED, WHITE, YELLOW};
use super::estop::bar_height;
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
}

/// Where things ended up (for touches).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    pub width: i32,
    pub height: i32,
    /// Top of the emergency stop bar; it reaches the bottom of the screen.
    pub bar_top: i32,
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
    let bar_h = bar_height(h);
    let bar_top = h - bar_h;
    let scale = text_scale(w.min(h).max(1) * 4 / 3);
    let line_h = 10 * scale;

    // Camera picture: the top half in portrait, the left 60 % in landscape.
    let landscape = w > h;
    let (iw_area, ih_area) = if landscape { (w * 3 / 5, bar_top) } else { (w, bar_top / 2) };
    if let Some((px, iw, ih)) = m.image {
        if let Some(f) = fit(iw, ih, 0, 0, iw_area, ih_area) {
            c.image(px, iw, ih, f);
            if let Some(d) = m.detections {
                draw_boxes(c, d, iw, ih, f, scale);
            }
        }
    } else {
        c.text(4 * scale, 4 * scale, scale, GREY, None, "no camera picture");
    }

    // Status lines beside or below the picture.
    let (tx, ty) = if landscape { (iw_area + 4 * scale, 4 * scale) } else { (4 * scale, ih_area + 4 * scale) };
    let max_chars = ((w - tx - 2 * scale) / (8 * scale)).max(1) as usize;
    let mut y = ty;
    for line in m.lines {
        if y + line_h > bar_top {
            break;
        }
        let color = if line.starts_with('!') { YELLOW } else { WHITE };
        c.text(tx, y, scale, color, None, &ellipsize(line.trim_start_matches('!'), max_chars));
        y += line_h;
    }

    // The emergency stop bar.
    let big = (bar_h / 24).clamp(1, 3 * scale);
    let (bg, fg, title) = if m.estop { (YELLOW, BLACK, "STOPPED - tap to RELEASE") } else { (RED, WHITE, "EMERGENCY STOP") };
    c.fill(0, bar_top, w, bar_h, bg);
    let title = ellipsize(title, (w / (8 * big)).max(1) as usize);
    let tw = canvas::text_width(&title, big);
    c.text((w - tw) / 2, bar_top + (bar_h - 8 * big) / 2, big, fg, None, &title);
    if m.estop && m.estop_hint {
        let hint = ellipsize("released 3 s after the last tap", max_chars.max(10));
        let hw = canvas::text_width(&hint, scale);
        c.text((w - hw) / 2, bar_top + (bar_h - 8 * big) / 2 + 8 * big + 2 * scale, scale, fg, None, &hint);
    }
    Layout { width: w, height: h, bar_top }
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
        let layout = draw(&mut c, &ScreenModel { image: Some((&img, 640, 480)), detections: Some(&d), lines: &lines, estop, estop_hint: true });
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
        let layout = draw(&mut c, &ScreenModel { image, detections: None, lines, estop, estop_hint: hint });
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
        let l = Layout { width: 100, height: 100, bar_top: 80 };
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
}
