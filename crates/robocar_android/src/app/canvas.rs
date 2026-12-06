//! Software drawing into the window's pixel buffer: rectangles, the 8x8 font, and the
//! camera image scaled to fit. The phone's screen only shows status for the person
//! standing next to the car, so nearest-neighbour scaling and a bitmap font are plenty
//! and need no GPU.

use font8x8::legacy::{BASIC_LEGACY, LATIN_LEGACY};

/// An RGBA_8888 colour as the window buffer holds it: bytes R, G, B, A in memory, which
/// is 0xAABBGGRR read as a little-endian u32.
pub const fn rgb(r: u8, g: u8, b: u8) -> u32 {
    0xff00_0000 | (b as u32) << 16 | (g as u32) << 8 | r as u32
}

pub const BLACK: u32 = rgb(0, 0, 0);
pub const WHITE: u32 = rgb(255, 255, 255);
pub const RED: u32 = rgb(220, 20, 20);
pub const GREEN: u32 = rgb(30, 170, 60);
pub const YELLOW: u32 = rgb(250, 210, 0);
pub const GREY: u32 = rgb(60, 60, 60);

/// A locked window buffer (or any pixel slice): `stride` pixels per row.
pub struct Canvas<'a> {
    pub px: &'a mut [u32],
    pub width: usize,
    pub height: usize,
    pub stride: usize,
}

/// Where an image lands when scaled to fit an area: top-left corner, size, and the
/// scale factor from image pixels to canvas pixels.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fit {
    pub x: i32,
    pub y: i32,
    pub w: i32,
    pub h: i32,
    pub scale: f32,
}

/// Scale an `iw` x `ih` image to fit inside the area (`ax`, `ay`, `aw`, `ah`) keeping its
/// aspect ratio, centred.
pub fn fit(iw: u32, ih: u32, ax: i32, ay: i32, aw: i32, ah: i32) -> Option<Fit> {
    if iw == 0 || ih == 0 || aw <= 0 || ah <= 0 {
        return None;
    }
    let scale = (aw as f32 / iw as f32).min(ah as f32 / ih as f32);
    let w = ((iw as f32 * scale).round() as i32).clamp(1, aw);
    let h = ((ih as f32 * scale).round() as i32).clamp(1, ah);
    Some(Fit { x: ax + (aw - w) / 2, y: ay + (ah - h) / 2, w, h, scale })
}

/// The 8x8 glyph for a character: ASCII and Latin-1 (for "°" and "±"), '?' otherwise.
fn glyph(c: char) -> [u8; 8] {
    let n = c as u32;
    match n {
        0x20..=0x7f => BASIC_LEGACY[n as usize],
        0xa0..=0xff => LATIN_LEGACY[(n - 0xa0) as usize],
        _ => BASIC_LEGACY[b'?' as usize],
    }
}

/// Width in pixels of `text` drawn at `scale`.
pub fn text_width(text: &str, scale: i32) -> i32 {
    text.chars().count() as i32 * 8 * scale
}

/// Cut `text` to at most `max_chars` characters, ending in "..." when cut.
pub fn ellipsize(text: &str, max_chars: usize) -> String {
    if text.chars().count() <= max_chars {
        return text.to_string();
    }
    if max_chars <= 3 {
        return text.chars().take(max_chars).collect();
    }
    let mut s: String = text.chars().take(max_chars - 3).collect();
    s.push_str("...");
    s
}

/// The rows of `text` wrapped at spaces to at most `cols` characters each, the rows after
/// the first `indent` characters in (so they hold `cols - indent`; no indent when that
/// leaves nothing). A word longer than a row is cut; the spaces at a break are dropped, and
/// a text of spaces has no rows. Slices of `text`, nothing allocated.
pub fn wrap(text: &str, cols: usize, indent: usize) -> Wrap<'_> {
    Wrap { rest: text, cols, indent: if indent < cols { indent } else { 0 }, first: true }
}

/// The rows of [`wrap`].
#[derive(Clone, Debug)]
pub struct Wrap<'a> {
    rest: &'a str,
    cols: usize,
    indent: usize,
    first: bool,
}

impl<'a> Iterator for Wrap<'a> {
    type Item = &'a str;

    fn next(&mut self) -> Option<&'a str> {
        loop {
            let avail = if self.first { self.cols } else { self.cols - self.indent };
            if !self.first {
                self.rest = self.rest.trim_start_matches(' ');
            }
            if self.rest.is_empty() || avail == 0 {
                return None;
            }
            self.first = false;
            // Where the row's `avail` characters end, and the last space in them (or right
            // after them) to break at.
            let (mut end, mut space) = (self.rest.len(), None);
            for (n, (i, c)) in self.rest.char_indices().enumerate() {
                if n == avail {
                    end = i;
                    if c == ' ' {
                        space = Some(i);
                    }
                    break;
                }
                if c == ' ' && n > 0 {
                    space = Some(i);
                }
            }
            let cut = if end == self.rest.len() { end } else { space.unwrap_or(end) };
            let row = self.rest[..cut].trim_end_matches(' ');
            self.rest = &self.rest[cut..];
            if !row.is_empty() {
                return Some(row);
            }
        }
    }
}

impl Canvas<'_> {
    /// Fill a rectangle, clipped to the canvas.
    pub fn fill(&mut self, x: i32, y: i32, w: i32, h: i32, color: u32) {
        let x0 = x.max(0) as usize;
        let y0 = y.max(0) as usize;
        let x1 = (x.saturating_add(w)).clamp(0, self.width as i32) as usize;
        let y1 = (y.saturating_add(h)).clamp(0, self.height as i32) as usize;
        if x0 >= x1 {
            return;
        }
        for row in y0..y1 {
            let start = row * self.stride;
            self.px[start + x0..start + x1].fill(color);
        }
    }

    /// A rectangle outline `t` pixels thick, inside the given rectangle.
    pub fn outline(&mut self, x: i32, y: i32, w: i32, h: i32, t: i32, color: u32) {
        self.fill(x, y, w, t, color);
        self.fill(x, y + h - t, w, t, color);
        self.fill(x, y, t, h, color);
        self.fill(x + w - t, y, t, h, color);
    }

    /// Draw `text` with its top-left corner at (x, y), each font pixel `scale` x `scale`
    /// canvas pixels, on a background box when `bg` is given. Returns the width drawn.
    pub fn text(&mut self, x: i32, y: i32, scale: i32, color: u32, bg: Option<u32>, text: &str) -> i32 {
        let scale = scale.max(1);
        if let Some(bg) = bg {
            self.fill(x, y, text_width(text, scale), 8 * scale, bg);
        }
        let (cw, ch) = (8 * scale, 8 * scale);
        let on_rows = y.saturating_add(ch) > 0 && y < self.height as i32;
        let mut cx = x;
        for c in text.chars() {
            // Only the glyphs on the canvas; one fill per run of lit pixels in a row (the
            // screen is redrawn ~12 times a second, in software).
            if on_rows && cx.saturating_add(cw) > 0 && cx < self.width as i32 {
                for (row, &bits) in glyph(c).iter().enumerate() {
                    let mut col = 0;
                    while col < 8 {
                        // Bit 0 is the leftmost pixel of the row.
                        if bits >> col & 1 == 0 {
                            col += 1;
                            continue;
                        }
                        let start = col;
                        while col < 8 && bits >> col & 1 == 1 {
                            col += 1;
                        }
                        self.fill(cx + start * scale, y + row as i32 * scale, (col - start) * scale, scale, color);
                    }
                }
            }
            cx = cx.saturating_add(cw);
        }
        cx - x
    }

    /// The part of the canvas in the rectangle (`x`, `y`, `w`, `h`), clipped to the canvas,
    /// as a canvas of its own, and where its top-left corner is: whatever is drawn into it
    /// stays inside the rectangle. None when nothing of it is on the canvas.
    pub fn sub(&mut self, x: i32, y: i32, w: i32, h: i32) -> Option<(Canvas<'_>, i32, i32)> {
        let (cw, ch) = (self.width as i32, self.height as i32);
        let (x0, y0) = (x.clamp(0, cw), y.clamp(0, ch));
        let (x1, y1) = (x.saturating_add(w.max(0)).clamp(0, cw), y.saturating_add(h.max(0)).clamp(0, ch));
        if x0 >= x1 || y0 >= y1 {
            return None;
        }
        let start = y0 as usize * self.stride + x0 as usize;
        let sub = Canvas { px: &mut self.px[start..], width: (x1 - x0) as usize, height: (y1 - y0) as usize, stride: self.stride };
        Some((sub, x0, y0))
    }

    /// A straight line from (x0, y0) to (x1, y1) (canvas pixels, any values: the part on the
    /// canvas is drawn, nothing for non-finite ends), `t` pixels thick.
    pub fn line(&mut self, x0: f64, y0: f64, x1: f64, y1: f64, t: i32, color: u32) {
        let t = t.max(1);
        let Some((x0, y0, x1, y1)) = clip(x0, y0, x1, y1, self.width as f64, self.height as f64, t as f64) else { return };
        let steps = (x1 - x0).abs().max((y1 - y0).abs()).ceil().max(1.0) as i32;
        for i in 0..=steps {
            let k = i as f64 / steps as f64;
            let (x, y) = (x0 + (x1 - x0) * k, y0 + (y1 - y0) * k);
            self.fill(x.round() as i32 - t / 2, y.round() as i32 - t / 2, t, t, color);
        }
    }

    /// Draw a packed RGB image (3 bytes per pixel, `iw` x `ih`) into `f`, nearest
    /// neighbour.
    pub fn image(&mut self, rgb_px: &[u8], iw: u32, ih: u32, f: Fit) {
        // In usize and checked: `iw * ih * 3` in u32 overflowed for big sizes (a debug
        // build panicked, a release build wrapped and then sliced out of bounds).
        let need = (iw as usize).checked_mul(ih as usize).and_then(|n| n.checked_mul(3));
        if need.is_none_or(|n| rgb_px.len() < n) || iw == 0 || ih == 0 || f.w <= 0 || f.h <= 0 {
            return;
        }
        // Source column for each destination column, computed once per frame.
        let cols: Vec<usize> = (0..f.w).map(|dx| ((dx as f32 + 0.5) / f.scale) as usize).map(|sx| sx.min(iw as usize - 1)).collect();
        for dy in 0..f.h {
            let y = f.y + dy;
            if y < 0 || y >= self.height as i32 {
                continue;
            }
            let sy = (((dy as f32 + 0.5) / f.scale) as usize).min(ih as usize - 1);
            let src_row = &rgb_px[sy * iw as usize * 3..(sy + 1) * iw as usize * 3];
            let row = y as usize * self.stride;
            for (dx, &sx) in cols.iter().enumerate() {
                let x = f.x + dx as i32;
                if x < 0 || x >= self.width as i32 {
                    continue;
                }
                let p = &src_row[sx * 3..sx * 3 + 3];
                self.px[row + x as usize] = rgb(p[0], p[1], p[2]);
            }
        }
    }
}

/// The part of a segment inside the canvas widened by `pad` (Liang-Barsky), or None.
fn clip(x0: f64, y0: f64, x1: f64, y1: f64, w: f64, h: f64, pad: f64) -> Option<(f64, f64, f64, f64)> {
    if ![x0, y0, x1, y1].iter().all(|v| v.is_finite()) {
        return None;
    }
    let (dx, dy) = (x1 - x0, y1 - y0);
    if !dx.is_finite() || !dy.is_finite() {
        return None;
    }
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    for (p, q) in [(-dx, x0 + pad), (dx, w + pad - x0), (-dy, y0 + pad), (dy, h + pad - y0)] {
        if p == 0.0 {
            if q < 0.0 {
                return None;
            }
        } else {
            let r = q / p;
            if p < 0.0 {
                t0 = t0.max(r);
            } else {
                t1 = t1.min(r);
            }
        }
    }
    (t0 <= t1).then_some((x0 + t0 * dx, y0 + t0 * dy, x0 + t1 * dx, y0 + t1 * dy))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn canvas(buf: &mut [u32], w: usize, h: usize) -> Canvas<'_> {
        Canvas { px: buf, width: w, height: h, stride: w }
    }

    #[test]
    fn colour_byte_order_is_rgba_in_memory() {
        assert_eq!(rgb(1, 2, 3).to_le_bytes(), [1, 2, 3, 255]);
    }

    #[test]
    fn fit_keeps_aspect_and_centres() {
        // 640x480 into 1000x500: limited by the height.
        let f = fit(640, 480, 0, 100, 1000, 500).unwrap();
        assert_eq!((f.w, f.h), (667, 500));
        assert_eq!((f.x, f.y), (166, 100));
        assert!(fit(0, 480, 0, 0, 10, 10).is_none());
        assert!(fit(640, 480, 0, 0, 0, 10).is_none());
    }

    #[test]
    fn fill_clips_to_canvas() {
        let mut buf = vec![0u32; 4 * 3];
        let mut c = canvas(&mut buf, 4, 3);
        c.fill(-2, -2, 4, 4, 7);
        c.fill(3, 2, 10, 10, 9);
        c.fill(10, 10, 5, 5, 1);
        assert_eq!(buf, vec![7, 7, 0, 0, 7, 7, 0, 0, 0, 0, 0, 9]);
    }

    #[test]
    fn text_draws_glyph_bits_left_to_right() {
        let mut buf = vec![0u32; 16 * 8];
        let mut c = canvas(&mut buf, 16, 8);
        let w = c.text(0, 0, 1, 1, None, "I");
        assert_eq!(w, 8);
        // Every lit pixel matches the font's bit (bit 0 = leftmost).
        let g = BASIC_LEGACY[b'I' as usize];
        for row in 0..8 {
            for col in 0..8 {
                assert_eq!(buf[row * 16 + col] == 1, g[row] >> col & 1 == 1, "row {row} col {col}");
            }
        }
        assert!(buf.contains(&1));
        // The degree sign comes from the Latin-1 table, unknown characters are '?'.
        assert_eq!(glyph('°'), LATIN_LEGACY[0xb0 - 0xa0]);
        assert_eq!(glyph('→'), BASIC_LEGACY[b'?' as usize]);
        assert_eq!(text_width("abc", 2), 48);
    }

    #[test]
    fn ellipsize_cuts_long_lines() {
        assert_eq!(ellipsize("short", 10), "short");
        assert_eq!(ellipsize("a long line", 6), "a l...");
        assert_eq!(ellipsize("abcdef", 2), "ab");
    }

    #[test]
    fn image_is_scaled_nearest_neighbour() {
        // A 2x1 image (red, blue) drawn 4x2.
        let img = [255, 0, 0, 0, 0, 255];
        let mut buf = vec![0u32; 4 * 2];
        let mut c = canvas(&mut buf, 4, 2);
        let f = fit(2, 1, 0, 0, 4, 2).unwrap();
        c.image(&img, 2, 1, f);
        let (r, b) = (rgb(255, 0, 0), rgb(0, 0, 255));
        assert_eq!(buf, vec![r, r, b, b, r, r, b, b]);
    }

    #[test]
    fn image_with_sizes_that_overflow_or_lie() {
        let mut buf = vec![0u32; 16];
        let mut c = canvas(&mut buf, 4, 4);
        let f = Fit { x: 0, y: 0, w: 4, h: 4, scale: 1.0 };
        // 40000 x 40000 x 3 does not fit in a u32 (regression: overflow panic in a debug
        // build, a wrapped size and an out-of-bounds slice in a release build).
        c.image(&[1, 2, 3], 40_000, 40_000, f);
        c.image(&[1, 2, 3], u32::MAX, u32::MAX, f);
        // A zero-sized image with a Fit made by hand.
        c.image(&[], 0, 0, f);
        c.image(&[], 0, 5, f);
        assert!(buf.iter().all(|&p| p == 0));
        // A Fit with a nonsense scale still stays inside the image and the canvas.
        let mut buf = vec![0u32; 16];
        let mut c = canvas(&mut buf, 4, 4);
        for scale in [0.0, f32::NAN, f32::INFINITY, 1e-30, 1e30] {
            c.image(&[9, 9, 9, 8, 8, 8], 2, 1, Fit { x: -3, y: -3, w: 10, h: 10, scale });
        }
    }

    #[test]
    fn canvas_edges() {
        // An empty canvas and rectangles of every odd shape.
        let mut buf: Vec<u32> = Vec::new();
        let mut c = canvas(&mut buf, 0, 0);
        c.fill(0, 0, 10, 10, 1);
        c.text(0, 0, 3, 1, Some(2), "hello");
        c.outline(-5, -5, 20, 20, 3, 1);
        let mut buf = vec![0u32; 6 * 4];
        let mut c = canvas(&mut buf, 6, 4);
        c.fill(2, 1, -3, 2, 5);
        c.fill(2, 1, 2, -3, 5);
        c.fill(i32::MIN, i32::MIN, i32::MAX, i32::MAX, 5);
        c.fill(i32::MAX - 1, 0, i32::MAX, 1, 5);
        assert!(buf.iter().all(|&p| p == 0), "nothing of these is on the canvas");
        let mut c = canvas(&mut buf, 6, 4);
        c.fill(i32::MIN, i32::MIN, i32::MAX, i32::MAX, 5);
        c.fill(-1, -1, i32::MAX, i32::MAX, 6);
        assert!(buf.iter().all(|&p| p == 6));
        // Text at scale 0 or negative is drawn at scale 1; far off the canvas, nothing.
        let mut buf = vec![0u32; 8 * 8];
        let mut c = canvas(&mut buf, 8, 8);
        assert_eq!(c.text(0, 0, 0, 1, None, "I"), 8);
        assert_eq!(c.text(0, 0, -4, 1, None, "I"), 8);
        let lit = buf.iter().filter(|&&p| p == 1).count();
        let mut c = canvas(&mut buf, 8, 8);
        c.text(-100, 500, 2, 7, Some(7), "far away");
        assert_eq!(buf.iter().filter(|&&p| p == 7).count(), 0);
        assert!(lit > 0);
    }

    #[test]
    fn lines_are_clipped_and_odd_ends_draw_nothing() {
        let mut buf = vec![0u32; 10 * 10];
        let mut c = canvas(&mut buf, 10, 10);
        c.line(0.0, 0.0, 9.0, 9.0, 1, 1);
        assert!((0..10).all(|i| buf[i * 10 + i] == 1));
        assert_eq!(buf.iter().filter(|&&p| p == 1).count(), 10);
        let mut buf = vec![0u32; 10 * 10];
        let mut c = canvas(&mut buf, 10, 10);
        // Far outside, crossing from far away, non-finite, a point.
        c.line(-1e300, 5.0, 1e300, 5.0, 1, 2);
        c.line(100.0, 100.0, 200.0, 300.0, 3, 3);
        for v in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            c.line(v, 0.0, 5.0, 5.0, 1, 3);
            c.line(0.0, 0.0, 5.0, v, 1, 3);
        }
        c.line(f64::MAX, 0.0, -f64::MAX, 0.0, 1, 3);
        c.line(2.0, 2.0, 2.0, 2.0, i32::MAX, 4);
        assert!((0..10).all(|x| buf[5 * 10 + x] == 2 || buf[5 * 10 + x] == 4));
        assert!(!buf.contains(&3));
        let mut empty: Vec<u32> = Vec::new();
        canvas(&mut empty, 0, 0).line(0.0, 0.0, 5.0, 5.0, 2, 1);
    }

    #[test]
    fn unicode_text() {
        // Characters, not bytes: multi-byte characters are cut whole and counted once.
        assert_eq!(ellipsize("°±°±°±", 4), "°...");
        assert_eq!(ellipsize("ééé", 3), "ééé");
        assert_eq!(ellipsize("😀😀😀😀", 3), "😀😀😀");
        assert_eq!(ellipsize("😀😀😀😀😀", 4), "😀...");
        assert_eq!(ellipsize("", 0), "");
        assert_eq!(ellipsize("abc", 0), "");
        assert_eq!(text_width("°±😀", 1), 24);
        // Control characters, the C1 range and everything past Latin-1 are '?'; Latin-1
        // has its own glyphs.
        for c in ['\0', '\t', '\n', '\u{1b}', '\u{80}', '\u{9f}', '\u{100}', '→', '😀', '\u{fffd}'] {
            assert_eq!(glyph(c), BASIC_LEGACY[b'?' as usize], "{c:?}");
        }
        assert_eq!(glyph('\u{7f}'), BASIC_LEGACY[0x7f]);
        assert_eq!(glyph('é'), LATIN_LEGACY[0xe9 - 0xa0]);
        assert_eq!(glyph('ÿ'), LATIN_LEGACY[0xff - 0xa0]);
        assert_eq!(glyph(' '), BASIC_LEGACY[0x20]);
    }

    #[test]
    fn wrap_breaks_at_words_and_indents() {
        let rows = |t, cols, indent| wrap(t, cols, indent).collect::<Vec<_>>();
        assert_eq!(rows("GPS 41.840000, -88.260000 ±3 m", 16, 2), ["GPS 41.840000,", "-88.260000 ±3", "m"]);
        assert_eq!(rows("short", 16, 2), ["short"]);
        // A word longer than a row is cut; spaces at the breaks are dropped.
        assert_eq!(rows("abcdefghij kl", 4, 1), ["abcd", "efg", "hij", "kl"]);
        assert_eq!(rows("ab   cd", 3, 0), ["ab", "cd"]);
        assert_eq!(rows("ab cd", 2, 0), ["ab", "cd"]);
        // A space right after a full row is a break too.
        assert_eq!(rows("abc def", 3, 0), ["abc", "def"]);
        // Nothing: no room, no text, only spaces. An indent as wide as the row: none.
        assert!(rows("abc", 0, 0).is_empty());
        assert!(rows("", 5, 0).is_empty());
        assert!(rows("     ", 2, 0).is_empty());
        assert_eq!(rows("abcd", 2, 2), ["ab", "cd"]);
        assert_eq!(rows("  lead", 3, 1), ["le", "ad"]);
        // Characters, not bytes.
        assert_eq!(rows("°±° é😀 x", 3, 0), ["°±°", "é😀", "x"]);
    }

    #[test]
    fn wrapped_rows_never_exceed_the_width_and_keep_every_word() {
        let texts: [String; 6] = [
            "!Permission missing: camera, location (tap here to ask)".into(),
            "following route: waypoint 3 of 12, 41.2 m to go, cross-track 0.4 m".into(),
            "x".repeat(300),
            "a b c d e f g h i j k l m n o p q r s t u v w x y z".into(),
            "°±é ß → 😀 \u{0301}\u{200b}\t\r\n\0  trailing   ".into(),
            String::new(),
        ];
        for t in &texts {
            for cols in 1..40 {
                for indent in [0, 1, 2, 5] {
                    let rows: Vec<&str> = wrap(t, cols, indent).collect();
                    let room = |i: usize| if i == 0 || indent >= cols { cols } else { cols - indent };
                    for (i, r) in rows.iter().enumerate() {
                        assert!(r.chars().count() <= room(i) && !r.is_empty(), "{t:?} {cols} {indent}: {rows:?}");
                    }
                    // Only spaces are lost.
                    let kept: String = rows.concat().chars().filter(|&c| c != ' ').collect();
                    assert_eq!(kept, t.chars().filter(|&c| c != ' ').collect::<String>());
                }
            }
        }
    }

    #[test]
    fn a_sub_canvas_keeps_drawing_inside() {
        let (w, h, stride) = (10usize, 6usize, 13usize);
        for (x, y, sw, sh) in [(2, 1, 5, 3), (-3, -3, 6, 6), (8, 4, 50, 50), (0, 0, 10, 6), (i32::MAX, 0, 5, 5), (3, 3, -2, 4), (3, 3, 0, 0)] {
            let mut buf = vec![0u32; stride * h];
            let mut c = Canvas { px: &mut buf, width: w, height: h, stride };
            let inside = |px: usize, py: usize| {
                let (px, py) = (px as i64, py as i64);
                px < w as i64 && px >= x as i64 && px < x as i64 + sw as i64 && py >= y as i64 && py < y as i64 + sh as i64
            };
            if let Some((mut sub, ox, oy)) = c.sub(x, y, sw, sh) {
                assert_eq!((ox, oy), (x.clamp(0, w as i32), y.clamp(0, h as i32)));
                sub.fill(-100, -100, 1000, 1000, 1);
                sub.text(-3, -2, 3, 2, None, "WWWWWWWWWWWW");
                sub.line(-50.0, -50.0, 50.0, 50.0, 3, 3);
            }
            for py in 0..h {
                for px in 0..stride {
                    assert_eq!(buf[py * stride + px] != 0, inside(px, py), "{x},{y} {sw}x{sh}: pixel {px},{py}");
                }
            }
        }
    }

    #[test]
    fn text_in_runs_draws_the_same_pixels() {
        // Every glyph at scales 1-3, partly off the canvas: the same as one fill per bit.
        let text: String = (0x20u8..0x7f).map(char::from).chain("°±éÿ😀".chars()).collect();
        for scale in 1..=3 {
            for (x, y) in [(0, 0), (-5, -3), (7, 2)] {
                let (w, h) = (900usize, 30usize);
                let mut fast = vec![0u32; w * h];
                Canvas { px: &mut fast, width: w, height: h, stride: w }.text(x, y, scale, 1, None, &text);
                let mut slow = vec![0u32; w * h];
                let mut c = Canvas { px: &mut slow, width: w, height: h, stride: w };
                for (i, ch) in text.chars().enumerate() {
                    for (row, bits) in glyph(ch).iter().enumerate() {
                        for col in 0..8 {
                            if bits >> col & 1 == 1 {
                                c.fill(x + (i as i32 * 8 + col) * scale, y + row as i32 * scale, scale, scale, 1);
                            }
                        }
                    }
                }
                assert!(fast == slow, "scale {scale} at {x},{y}");
            }
        }
    }

    #[test]
    fn fit_in_every_shape() {
        for (iw, ih) in [(1, 1), (640, 480), (480, 640), (4000, 1), (1, 4000), (u32::MAX, 1)] {
            for (aw, ah) in [(1, 1), (100, 100), (3000, 7), (7, 3000), (i32::MAX - 10, 10)] {
                let f = fit(iw, ih, 5, 6, aw, ah).unwrap();
                assert!(f.w >= 1 && f.h >= 1 && f.w <= aw && f.h <= ah, "{iw}x{ih} in {aw}x{ah}: {f:?}");
                let (x, y, w, h) = (f.x as i64, f.y as i64, f.w as i64, f.h as i64);
                assert!(x >= 5 && y >= 6 && x + w <= 5 + aw as i64 && y + h <= 6 + ah as i64, "{iw}x{ih} in {aw}x{ah}: {f:?}");
            }
        }
        assert!(fit(640, 480, 0, 0, -1, 100).is_none());
    }
}
