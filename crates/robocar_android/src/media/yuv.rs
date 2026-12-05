//! YUV_420_888 → RGB, rotated so the picture is upright.
//!
//! The camera hands out YUV_420_888 buffers whose layout varies from phone to phone: the chroma
//! planes are either interleaved (NV21/NV12-like, pixel stride 2) or fully planar (pixel stride
//! 1), and every plane may have padding at the end of each row. One pass with integer math
//! converts and rotates at once, so a 640x480 frame costs a few milliseconds on a phone CPU.

/// How the luma and chroma values are scaled.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum YuvRange {
    /// JFIF full range (Y 0..255): what Android cameras produce for YUV_420_888.
    Full,
    /// Video ("studio") range: Y 16..235, chroma 16..240.
    Limited,
}

/// One YUV_420_888 image as the planes `AImage_getPlaneData` returns. The U and V slices may
/// overlap (interleaved chroma); YUV_420_888 guarantees both share one row and pixel stride.
pub struct Yuv420<'a> {
    pub width: usize,
    pub height: usize,
    pub y: &'a [u8],
    pub y_row_stride: usize,
    pub y_pixel_stride: usize,
    pub u: &'a [u8],
    pub v: &'a [u8],
    pub uv_row_stride: usize,
    pub uv_pixel_stride: usize,
}

/// Width and height of the image after a clockwise rotation by `rotation` degrees.
pub fn rotated_size(width: usize, height: usize, rotation: u32) -> (usize, usize) {
    if rotation % 180 == 90 {
        (height, width)
    } else {
        (width, height)
    }
}

/// BT.601 coefficients in 16.16 fixed point: Y scale, Y offset, V→R, U→G, V→G, U→B.
struct Coefficients {
    y_scale: i32,
    y_offset: i32,
    rv: i32,
    gu: i32,
    gv: i32,
    bu: i32,
}

const FULL: Coefficients =
    Coefficients { y_scale: 65536, y_offset: 0, rv: 91881, gu: 22554, gv: 46802, bu: 116130 };
const LIMITED: Coefficients =
    Coefficients { y_scale: 76309, y_offset: 16, rv: 104597, gu: 25675, gv: 53279, bu: 132201 };

#[inline(always)]
fn clamp8(v: i32) -> u8 {
    (v >> 16).clamp(0, 255) as u8
}

/// The smallest plane length that holds `rows` rows of `cols` samples.
fn needed(rows: usize, cols: usize, row_stride: usize, pixel_stride: usize) -> usize {
    (rows - 1) * row_stride + (cols - 1) * pixel_stride + 1
}

/// Converts `src` to packed RGB (3 bytes per pixel, rows top to bottom) rotated clockwise by
/// `rotation` (0, 90, 180 or 270). Returns (width, height, pixels) of the rotated image.
pub fn yuv420_to_rgb(
    src: &Yuv420,
    rotation: u32,
    range: YuvRange,
) -> Result<(usize, usize, Vec<u8>), String> {
    let (w, h) = (src.width, src.height);
    if w == 0 || h == 0 {
        return Err("empty image".into());
    }
    if src.y_pixel_stride == 0 || src.uv_pixel_stride == 0 {
        return Err("zero pixel stride".into());
    }
    let (cw, ch) = (w.div_ceil(2), h.div_ceil(2));
    if src.y.len() < needed(h, w, src.y_row_stride, src.y_pixel_stride) {
        return Err(format!("Y plane too short ({} bytes for {w}x{h})", src.y.len()));
    }
    let chroma = needed(ch, cw, src.uv_row_stride, src.uv_pixel_stride);
    if src.u.len() < chroma || src.v.len() < chroma {
        return Err(format!("chroma planes too short ({}/{} < {chroma} bytes)", src.u.len(), src.v.len()));
    }
    // The output pixel of source pixel (x, y) is base + x*dx + y*dy (in pixels), which turns
    // the rotation into two additions per pixel.
    let (wi, hi) = (w as isize, h as isize);
    let (base, dx, dy) = match rotation {
        0 => (0, 1, wi),
        // Clockwise: the top row becomes the right column, (x, y) → (h-1-y, x).
        90 => (hi - 1, hi, -1),
        180 => (wi * hi - 1, -1, -wi),
        // (x, y) → (y, w-1-x).
        270 => ((wi - 1) * hi, -hi, 1),
        _ => return Err(format!("rotation {rotation} is not a multiple of 90")),
    };
    let k = match range {
        YuvRange::Full => &FULL,
        YuvRange::Limited => &LIMITED,
    };
    let mut out = vec![0u8; w * h * 3];
    let (yps, cps) = (src.y_pixel_stride, src.uv_pixel_stride);
    for row in 0..h {
        let yrow = &src.y[row * src.y_row_stride..];
        let coff = (row / 2) * src.uv_row_stride;
        let (urow, vrow) = (&src.u[coff..], &src.v[coff..]);
        let mut d = base + row as isize * dy;
        for cx in 0..cw {
            let u = urow[cx * cps] as i32 - 128;
            let v = vrow[cx * cps] as i32 - 128;
            let r_add = k.rv * v + 32768;
            let g_add = 32768 - k.gu * u - k.gv * v;
            let b_add = k.bu * u + 32768;
            let x0 = cx * 2;
            for x in x0..(x0 + 2).min(w) {
                let yy = (yrow[x * yps] as i32 - k.y_offset) * k.y_scale;
                let i = d as usize * 3;
                let px = &mut out[i..i + 3];
                px[0] = clamp8(yy + r_add);
                px[1] = clamp8(yy + g_add);
                px[2] = clamp8(yy + b_add);
                d += dx;
            }
        }
    }
    let (ow, oh) = rotated_size(w, h, rotation);
    Ok((ow, oh, out))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Full-range BT.601 RGB → YUV, the inverse of what the camera does.
    fn to_yuv(rgb: [u8; 3]) -> [u8; 3] {
        let (r, g, b) = (rgb[0] as f64, rgb[1] as f64, rgb[2] as f64);
        let y = 0.299 * r + 0.587 * g + 0.114 * b;
        let u = 128.0 + (b - y) / 1.772;
        let v = 128.0 + (r - y) / 1.402;
        let q = |x: f64| x.round().clamp(0.0, 255.0) as u8;
        [q(y), q(u), q(v)]
    }

    /// A test picture whose colour is constant over each 2x2 block, so 4:2:0 subsampling
    /// loses nothing and the conversion must give the colours back.
    fn picture(w: usize, h: usize) -> Vec<[u8; 3]> {
        let mut p = Vec::new();
        for y in 0..h {
            for x in 0..w {
                let (bx, by) = (x / 2, y / 2);
                let c = |v: usize| v as u8;
                p.push([c(40 + bx * 37 % 180), c(30 + by * 53 % 200), c(200 - (bx + by) * 23 % 150)]);
            }
        }
        p
    }

    #[derive(Clone, Copy)]
    enum Layout {
        Planar,
        Nv12,
        Nv21,
    }

    /// Packs a picture as YUV_420_888 with padded rows. Returns (y, chroma buffer, u offset,
    /// v offset, y stride, chroma row stride, chroma pixel stride).
    fn pack(p: &[[u8; 3]], w: usize, h: usize, layout: Layout, pad: usize) -> Packed {
        let (cw, ch) = (w.div_ceil(2), h.div_ceil(2));
        let ys = w + pad;
        let mut y = vec![0xEEu8; ys * h];
        for row in 0..h {
            for x in 0..w {
                y[row * ys + x] = to_yuv(p[row * w + x])[0];
            }
        }
        // Like real buffers, the last row stops right after its last pixel.
        y.truncate(ys * (h - 1) + w);
        let (cps, crs) = match layout {
            Layout::Planar => (1, cw + pad),
            _ => (2, 2 * cw + pad),
        };
        let plane = crs * ch;
        let mut c = vec![0xEEu8; 2 * plane + 2];
        let (uo, vo) = match layout {
            Layout::Planar => (0, plane),
            Layout::Nv12 => (0, 1),
            Layout::Nv21 => (1, 0),
        };
        for cy in 0..ch {
            for cx in 0..cw {
                let yuv = to_yuv(p[(2 * cy) * w + 2 * cx]);
                c[uo + cy * crs + cx * cps] = yuv[1];
                c[vo + cy * crs + cx * cps] = yuv[2];
            }
        }
        Packed { y, ys, c, uo, vo, crs, cps, cw, ch }
    }

    struct Packed {
        y: Vec<u8>,
        ys: usize,
        c: Vec<u8>,
        uo: usize,
        vo: usize,
        crs: usize,
        cps: usize,
        cw: usize,
        ch: usize,
    }

    impl Packed {
        fn view(&self, w: usize, h: usize) -> Yuv420<'_> {
            let len = needed(self.ch, self.cw, self.crs, self.cps);
            Yuv420 {
                width: w,
                height: h,
                y: &self.y,
                y_row_stride: self.ys,
                y_pixel_stride: 1,
                u: &self.c[self.uo..self.uo + len],
                v: &self.c[self.vo..self.vo + len],
                uv_row_stride: self.crs,
                uv_pixel_stride: self.cps,
            }
        }
    }

    /// Where source pixel (x, y) lands after a clockwise rotation, written out independently
    /// of the converter's base/dx/dy.
    fn rotate_xy(x: usize, y: usize, w: usize, h: usize, rotation: u32) -> (usize, usize) {
        match rotation {
            0 => (x, y),
            90 => (h - 1 - y, x),
            180 => (w - 1 - x, h - 1 - y),
            270 => (y, w - 1 - x),
            _ => unreachable!(),
        }
    }

    fn check(w: usize, h: usize, layout: Layout, pad: usize) {
        let p = picture(w, h);
        let packed = pack(&p, w, h, layout, pad);
        for rotation in [0, 90, 180, 270] {
            let (ow, oh, rgb) = yuv420_to_rgb(&packed.view(w, h), rotation, YuvRange::Full).unwrap();
            assert_eq!((ow, oh), rotated_size(w, h, rotation));
            for y in 0..h {
                for x in 0..w {
                    let (ox, oy) = rotate_xy(x, y, w, h, rotation);
                    let got = &rgb[(oy * ow + ox) * 3..][..3];
                    let want = p[y * w + x];
                    for c in 0..3 {
                        assert!(
                            (got[c] as i32 - want[c] as i32).abs() <= 2,
                            "{w}x{h} pad {pad} rot {rotation} at ({x},{y}): {got:?} vs {want:?}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn planar_padded_rows() {
        check(8, 6, Layout::Planar, 0);
        check(8, 6, Layout::Planar, 5);
    }

    #[test]
    fn semi_planar_both_orders() {
        check(8, 6, Layout::Nv12, 3);
        check(8, 6, Layout::Nv21, 3);
        check(16, 4, Layout::Nv21, 0);
    }

    #[test]
    fn odd_sizes_and_strides() {
        check(5, 3, Layout::Planar, 1);
        check(7, 5, Layout::Nv21, 7);
        check(1, 1, Layout::Nv12, 0);
        check(3, 8, Layout::Nv12, 2);
    }

    #[test]
    fn rotation_is_clockwise() {
        // Top half white, bottom half black: after a quarter turn clockwise the top ends up
        // on the right.
        let (w, h) = (4, 4);
        let y: Vec<u8> = (0..16).map(|i| if i < 8 { 255 } else { 0 }).collect();
        let c = vec![128u8; 4];
        let src = Yuv420 {
            width: w,
            height: h,
            y: &y,
            y_row_stride: 4,
            y_pixel_stride: 1,
            u: &c,
            v: &c,
            uv_row_stride: 2,
            uv_pixel_stride: 1,
        };
        let (_, _, rgb) = yuv420_to_rgb(&src, 90, YuvRange::Full).unwrap();
        assert_eq!(rgb[3 * 3], 255, "top-right pixel");
        assert_eq!(rgb[0], 0, "top-left pixel");
        let (_, _, rgb) = yuv420_to_rgb(&src, 270, YuvRange::Full).unwrap();
        assert_eq!(rgb[0], 255, "top-left pixel");
        let (_, _, rgb) = yuv420_to_rgb(&src, 180, YuvRange::Full).unwrap();
        assert_eq!(rgb[0], 0);
        assert_eq!(rgb[15 * 3], 255);
    }

    #[test]
    fn limited_range_black_and_white() {
        let c = [128u8];
        for (y, want) in [(16u8, 0u8), (235, 255), (8, 0), (250, 255)] {
            let yp = [y];
            let src = Yuv420 {
                width: 1,
                height: 1,
                y: &yp,
                y_row_stride: 1,
                y_pixel_stride: 1,
                u: &c,
                v: &c,
                uv_row_stride: 1,
                uv_pixel_stride: 1,
            };
            let (_, _, rgb) = yuv420_to_rgb(&src, 0, YuvRange::Limited).unwrap();
            assert_eq!(rgb, vec![want; 3]);
        }
    }

    #[test]
    fn rejects_short_planes_and_bad_rotation() {
        let p = picture(8, 6);
        let packed = pack(&p, 8, 6, Layout::Nv21, 2);
        let mut v = packed.view(8, 6);
        assert!(yuv420_to_rgb(&v, 45, YuvRange::Full).is_err());
        v.y = &packed.y[..packed.y.len() - 1];
        assert!(yuv420_to_rgb(&v, 0, YuvRange::Full).is_err());
        let mut v = packed.view(8, 6);
        v.u = &v.u[..v.u.len() - 1];
        assert!(yuv420_to_rgb(&v, 0, YuvRange::Full).is_err());
    }
}
