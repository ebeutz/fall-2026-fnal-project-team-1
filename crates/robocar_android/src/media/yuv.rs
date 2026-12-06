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

    #[test]
    fn every_small_size_layout_and_padding() {
        for w in 1..=9 {
            for h in 1..=9 {
                for layout in [Layout::Planar, Layout::Nv12, Layout::Nv21] {
                    for pad in [0, 1, 3, 16] {
                        check(w, h, layout, pad);
                    }
                }
            }
        }
    }

    /// Any strides at all: Y pixel stride `yps` and row stride `yrs`, chroma pixel stride
    /// `cps` and row stride `crs`, U and V in separate buffers each cut to exactly the
    /// length YUV_420_888 promises (no byte after the last sample).
    fn check_strides(w: usize, h: usize, yps: usize, yrs: usize, cps: usize, crs: usize) {
        let p = picture(w, h);
        let (cw, ch) = (w.div_ceil(2), h.div_ceil(2));
        let mut y = vec![0x55u8; needed(h, w, yrs, yps)];
        for row in 0..h {
            for x in 0..w {
                y[row * yrs + x * yps] = to_yuv(p[row * w + x])[0];
            }
        }
        let clen = needed(ch, cw, crs, cps);
        let (mut u, mut v) = (vec![0x66u8; clen], vec![0x77u8; clen]);
        for cy in 0..ch {
            for cx in 0..cw {
                let yuv = to_yuv(p[(2 * cy) * w + 2 * cx]);
                u[cy * crs + cx * cps] = yuv[1];
                v[cy * crs + cx * cps] = yuv[2];
            }
        }
        let src = Yuv420 { width: w, height: h, y: &y, y_row_stride: yrs, y_pixel_stride: yps, u: &u, v: &v, uv_row_stride: crs, uv_pixel_stride: cps };
        for rotation in [0, 90, 180, 270] {
            let (ow, oh, rgb) = yuv420_to_rgb(&src, rotation, YuvRange::Full).unwrap();
            assert_eq!(rgb.len(), w * h * 3);
            for yy in 0..h {
                for x in 0..w {
                    let (ox, oy) = rotate_xy(x, yy, w, h, rotation);
                    let got = &rgb[(oy * ow + ox) * 3..][..3];
                    let want = p[yy * w + x];
                    for c in 0..3 {
                        assert!((got[c] as i32 - want[c] as i32).abs() <= 2, "{w}x{h} strides {yps}/{yrs} {cps}/{crs} rot {rotation} at ({x},{yy})");
                    }
                }
            }
            assert_eq!((ow, oh), rotated_size(w, h, rotation));
        }
        // One byte less in any plane is refused, never read past.
        let short = |b: &[u8]| b[..b.len() - 1].to_vec();
        let (ys, us, vs) = (short(&y), short(&u), short(&v));
        assert!(yuv420_to_rgb(&Yuv420 { y: &ys, ..src }, 0, YuvRange::Full).is_err());
        assert!(yuv420_to_rgb(&Yuv420 { u: &us, ..src }, 0, YuvRange::Full).is_err());
        assert!(yuv420_to_rgb(&Yuv420 { v: &vs, ..src }, 0, YuvRange::Full).is_err());
    }

    #[test]
    fn unusual_strides() {
        for (w, h) in [(1usize, 1usize), (2, 2), (3, 5), (6, 4), (7, 7), (16, 9)] {
            // Planar and semi-planar as phones have them, row strides rounded up to 16, 64.
            check_strides(w, h, 1, w.next_multiple_of(16), 1, w.div_ceil(2).next_multiple_of(16));
            check_strides(w, h, 1, w.next_multiple_of(64), 2, w.next_multiple_of(64));
            // A row stride exactly the width; a Y pixel stride of 2 (Y interleaved with
            // something else); chroma pixel strides of 3 and 4 (exotic packed layouts).
            check_strides(w, h, 1, w, 1, w.div_ceil(2));
            check_strides(w, h, 2, 2 * w + 1, 3, 3 * w.div_ceil(2) + 2);
            check_strides(w, h, 3, 3 * w, 4, 4 * w.div_ceil(2));
        }
    }

    #[test]
    fn camera_sizes_convert_quickly_enough_to_test() {
        // Real stream sizes, odd ones included, with Android's NV21 layout and a padded
        // row: the output has the right size and the corners the right colour.
        for (w, h) in [(640usize, 480usize), (176, 144), (1280, 720), (1920, 1080), (720, 480), (1440, 1080), (4, 3), (5, 3)] {
            let ys = w.next_multiple_of(64);
            let y = vec![200u8; needed(h, w, ys, 1)];
            let c = vec![128u8; needed(h.div_ceil(2), w.div_ceil(2), ys, 2) + 1];
            let src = Yuv420 { width: w, height: h, y: &y, y_row_stride: ys, y_pixel_stride: 1, u: &c[1..], v: &c[..c.len() - 1], uv_row_stride: ys, uv_pixel_stride: 2 };
            for rotation in [0, 90, 180, 270] {
                let (ow, oh, rgb) = yuv420_to_rgb(&src, rotation, YuvRange::Full).unwrap();
                assert_eq!((ow, oh), rotated_size(w, h, rotation));
                assert_eq!(rgb.len(), w * h * 3);
                assert!(rgb.iter().all(|&b| b == 200), "{w}x{h} rotation {rotation}: grey everywhere");
            }
        }
    }

    #[test]
    fn nonsense_is_refused() {
        let b = [128u8; 64];
        let ok = Yuv420 { width: 4, height: 4, y: &b, y_row_stride: 4, y_pixel_stride: 1, u: &b, v: &b, uv_row_stride: 2, uv_pixel_stride: 1 };
        assert!(yuv420_to_rgb(&ok, 0, YuvRange::Full).is_ok());
        assert!(yuv420_to_rgb(&Yuv420 { width: 0, ..ok }, 0, YuvRange::Full).is_err());
        assert!(yuv420_to_rgb(&Yuv420 { height: 0, ..ok }, 0, YuvRange::Full).is_err());
        assert!(yuv420_to_rgb(&Yuv420 { y_pixel_stride: 0, ..ok }, 0, YuvRange::Full).is_err());
        assert!(yuv420_to_rgb(&Yuv420 { uv_pixel_stride: 0, ..ok }, 0, YuvRange::Full).is_err());
        assert!(yuv420_to_rgb(&Yuv420 { y: &[], ..ok }, 0, YuvRange::Full).is_err());
        assert!(yuv420_to_rgb(&Yuv420 { width: 100_000, height: 100_000, ..ok }, 0, YuvRange::Full).is_err());
        for r in [1, 45, 360, 450, u32::MAX] {
            assert!(yuv420_to_rgb(&ok, r, YuvRange::Full).is_err(), "{r}");
        }
        // A row stride of 0 (every row the same bytes) is odd but in bounds.
        assert!(yuv420_to_rgb(&Yuv420 { y_row_stride: 0, uv_row_stride: 0, ..ok }, 0, YuvRange::Full).is_ok());
        assert_eq!(rotated_size(3, 5, 450), (5, 3));
    }

    #[test]
    fn colours_at_the_extremes_clamp() {
        // Saturated chroma with black and white luma: no wrap-around in the fixed point.
        for (yv, uv, vv) in [(0u8, 0u8, 0u8), (255, 255, 255), (0, 255, 0), (255, 0, 255), (16, 128, 128), (235, 128, 128)] {
            let (y, u, v) = ([yv], [uv], [vv]);
            for range in [YuvRange::Full, YuvRange::Limited] {
                let src = Yuv420 { width: 1, height: 1, y: &y, y_row_stride: 1, y_pixel_stride: 1, u: &u, v: &v, uv_row_stride: 1, uv_pixel_stride: 1 };
                let (_, _, rgb) = yuv420_to_rgb(&src, 0, range).unwrap();
                // Grey chroma gives grey; full-range Y 0 / 255 with grey chroma is black / white.
                if uv == 128 && vv == 128 {
                    assert!(rgb[0] == rgb[1] && rgb[1] == rgb[2], "{yv} {range:?}: {rgb:?}");
                }
            }
        }
        let (y, c) = ([255u8], [128u8]);
        let src = Yuv420 { width: 1, height: 1, y: &y, y_row_stride: 1, y_pixel_stride: 1, u: &c, v: &c, uv_row_stride: 1, uv_pixel_stride: 1 };
        assert_eq!(yuv420_to_rgb(&src, 0, YuvRange::Full).unwrap().2, vec![255, 255, 255]);
    }

    /// Every Y, U and V (in steps) against BT.601 in floating point, full range (JFIF, what
    /// Android's camera gives) and video range: within one level, rounded, clamped.
    #[test]
    fn matches_bt601_in_floating_point() {
        for range in [YuvRange::Full, YuvRange::Limited] {
            let mut worst = 0;
            for yv in (0..=255u8).step_by(3) {
                for uv in (0..=255u8).step_by(5) {
                    for vv in (0..=255u8).step_by(5) {
                        let (y, u, v) = ([yv], [uv], [vv]);
                        let src = Yuv420 { width: 1, height: 1, y: &y, y_row_stride: 1, y_pixel_stride: 1, u: &u, v: &v, uv_row_stride: 1, uv_pixel_stride: 1 };
                        let got = yuv420_to_rgb(&src, 0, range).unwrap().2;
                        let (yf, uf, vf) = (yv as f64, uv as f64 - 128.0, vv as f64 - 128.0);
                        let (yf, cs) = match range {
                            YuvRange::Full => (yf, 1.0),
                            YuvRange::Limited => ((yf - 16.0) * 255.0 / 219.0, 255.0 / 224.0),
                        };
                        let want = [yf + 1.402 * cs * vf, yf - 0.344136 * cs * uf - 0.714136 * cs * vf, yf + 1.772 * cs * uf].map(|c| c.round().clamp(0.0, 255.0) as i32);
                        for c in 0..3 {
                            worst = worst.max((got[c] as i32 - want[c]).abs());
                        }
                    }
                }
            }
            assert!(worst <= 1, "{range:?}: off by {worst}");
        }
    }
}
