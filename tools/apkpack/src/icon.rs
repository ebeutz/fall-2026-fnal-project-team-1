//! The launcher icon, drawn here so the repository needs no image files: a side view of a
//! small car on a round badge.

use std::io::Write;

pub const SIZE: u32 = 192; // xxxhdpi launcher icon

/// Signed distance to a rounded box centred at (cx, cy) with half sizes (hw, hh), radius r.
fn rounded_box(x: f32, y: f32, cx: f32, cy: f32, hw: f32, hh: f32, r: f32) -> f32 {
    let dx = ((x - cx).abs() - hw + r).max(0.0);
    let dy = ((y - cy).abs() - hh + r).max(0.0);
    let inside = ((x - cx).abs() - hw + r).max((y - cy).abs() - hh + r).min(0.0);
    (dx * dx + dy * dy).sqrt() + inside - r
}

fn circle(x: f32, y: f32, cx: f32, cy: f32, r: f32) -> f32 {
    ((x - cx).powi(2) + (y - cy).powi(2)).sqrt() - r
}

/// The colour at a point in a 1x1 square (y down), or none outside the badge.
fn shade(x: f32, y: f32) -> Option<[u8; 3]> {
    const BADGE: [u8; 3] = [0x18, 0x2c, 0x4a];
    const BODY: [u8; 3] = [0xf2, 0x8c, 0x28];
    const GLASS: [u8; 3] = [0xbf, 0xe3, 0xf5];
    const TYRE: [u8; 3] = [0x10, 0x10, 0x10];
    const HUB: [u8; 3] = [0xd0, 0xd0, 0xd0];
    if circle(x, y, 0.5, 0.5, 0.47) > 0.0 {
        return None;
    }
    for (cx, wheel) in [(0.30, true), (0.70, true)].map(|(c, w)| (c, w)) {
        if wheel && circle(x, y, cx, 0.64, 0.045) < 0.0 {
            return Some(HUB);
        }
        if wheel && circle(x, y, cx, 0.64, 0.095) < 0.0 {
            return Some(TYRE);
        }
    }
    if rounded_box(x, y, 0.46, 0.43, 0.13, 0.07, 0.04) < 0.0 && y > 0.39 {
        return Some(GLASS);
    }
    if rounded_box(x, y, 0.46, 0.43, 0.16, 0.10, 0.06) < 0.0 && y < 0.52 {
        return Some(BODY);
    }
    if rounded_box(x, y, 0.5, 0.56, 0.32, 0.075, 0.05) < 0.0 {
        return Some(BODY);
    }
    Some(BADGE)
}

/// The icon as a PNG (RGBA, 4x4 supersampled).
pub fn png() -> Vec<u8> {
    const SS: u32 = 4;
    let mut raw = Vec::with_capacity(((SIZE * 4 + 1) * SIZE) as usize);
    for py in 0..SIZE {
        raw.push(0); // filter: none
        for px in 0..SIZE {
            let (mut rgb, mut hits) = ([0u32; 3], 0u32);
            for sy in 0..SS {
                for sx in 0..SS {
                    let x = (px * SS + sx) as f32 / (SIZE * SS) as f32;
                    let y = (py * SS + sy) as f32 / (SIZE * SS) as f32;
                    if let Some(c) = shade(x, y) {
                        for i in 0..3 {
                            rgb[i] += c[i] as u32;
                        }
                        hits += 1;
                    }
                }
            }
            for c in rgb {
                raw.push(c.checked_div(hits).unwrap_or(0) as u8);
            }
            raw.push((hits * 255 / (SS * SS)) as u8);
        }
    }
    let mut png = b"\x89PNG\r\n\x1a\n".to_vec();
    let mut ihdr = Vec::new();
    ihdr.extend_from_slice(&SIZE.to_be_bytes());
    ihdr.extend_from_slice(&SIZE.to_be_bytes());
    ihdr.extend_from_slice(&[8, 6, 0, 0, 0]); // 8-bit RGBA
    png_chunk(&mut png, b"IHDR", &ihdr);
    let mut z = flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::best());
    z.write_all(&raw).unwrap();
    png_chunk(&mut png, b"IDAT", &z.finish().unwrap());
    png_chunk(&mut png, b"IEND", &[]);
    png
}

fn png_chunk(out: &mut Vec<u8>, ty: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    let start = out.len();
    out.extend_from_slice(ty);
    out.extend_from_slice(data);
    let crc = crc32fast::hash(&out[start..]);
    out.extend_from_slice(&crc.to_be_bytes());
}
