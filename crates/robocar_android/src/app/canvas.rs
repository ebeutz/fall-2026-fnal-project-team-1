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
        let mut cx = x;
        for c in text.chars() {
            let g = glyph(c);
            for (row, bits) in g.iter().enumerate() {
                for col in 0..8 {
                    // Bit 0 is the leftmost pixel of the row.
                    if bits >> col & 1 == 1 {
                        self.fill(cx + col * scale, y + row as i32 * scale, scale, scale, color);
                    }
                }
            }
            cx += 8 * scale;
        }
        cx - x
    }

    /// Draw a packed RGB image (3 bytes per pixel, `iw` x `ih`) into `f`, nearest
    /// neighbour.
    pub fn image(&mut self, rgb_px: &[u8], iw: u32, ih: u32, f: Fit) {
        if rgb_px.len() < (iw * ih * 3) as usize || f.w <= 0 || f.h <= 0 {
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
        assert!(buf.iter().any(|&p| p == 1));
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
}
