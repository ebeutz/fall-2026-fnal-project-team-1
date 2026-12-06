//! The simulator's map on the phone's screen: seen from above, north up, the route (white),
//! where the simulated car went (green), its GPS fixes (yellow dots), the virtual obstacles
//! (red) and the car with a line where it heads.

use super::canvas::{self, Canvas, GREEN, GREY, RED, WHITE, YELLOW};
use robocar_core::drive::SimSnapshot;

/// The smallest stretch of ground the map shows, m.
const MIN_SPAN: f64 = 10.0;
const DARK: u32 = canvas::rgb(15, 25, 35);

/// A rectangle on the canvas.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Area {
    pub x: i32,
    pub y: i32,
    pub w: i32,
    pub h: i32,
}

fn finite(p: &[(f64, f64)]) -> impl Iterator<Item = (f64, f64)> + '_ {
    p.iter().copied().filter(|(x, y)| x.is_finite() && y.is_finite())
}

/// Metres to canvas pixels: everything on the map fits, at least `MIN_SPAN` across.
struct View {
    cx: f64,
    cy: f64,
    k: f64,
    mid_x: f64,
    mid_y: f64,
}

impl View {
    fn new(s: &SimSnapshot, a: Area) -> View {
        let car = s.car.filter(|c| c.0.is_finite() && c.1.is_finite()).map(|c| (c.0, c.1));
        let obstacles = s.obstacles.iter().filter(|o| o.x.is_finite() && o.y.is_finite()).map(|o| (o.x, o.y));
        let (mut x0, mut y0, mut x1, mut y1) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for (x, y) in finite(&s.route).chain(finite(&s.trail)).chain(car).chain(obstacles) {
            (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
        }
        let (mut cx, mut cy) = ((x0 + x1) / 2.0, (y0 + y1) / 2.0);
        let mut span = (x1 - x0).max(y1 - y0) * 1.1;
        if !cx.is_finite() || !cy.is_finite() || !span.is_finite() {
            (cx, cy, span) = car.map_or((0.0, 0.0, MIN_SPAN), |(x, y)| (x, y, MIN_SPAN));
        }
        let span = span.max(MIN_SPAN);
        let k = (a.w.min(a.h).max(1) as f64) / span;
        View { cx, cy, k, mid_x: a.x as f64 + a.w as f64 / 2.0, mid_y: a.y as f64 + a.h as f64 / 2.0 }
    }

    /// Canvas position of a point east `x`, north `y` (m).
    fn px(&self, (x, y): (f64, f64)) -> (f64, f64) {
        (self.mid_x + (x - self.cx) * self.k, self.mid_y - (y - self.cy) * self.k)
    }
}

/// Draw the map into `a` (clipped to it: nothing is drawn outside). `scale` is the text's.
pub fn draw(c: &mut Canvas, a: Area, s: &SimSnapshot, scale: i32) {
    // Only the area: a canvas of the rows and columns it covers.
    let (x0, y0) = (a.x.max(0) as usize, a.y.max(0) as usize);
    let x1 = (a.x.saturating_add(a.w)).clamp(0, c.width as i32) as usize;
    let y1 = (a.y.saturating_add(a.h)).clamp(0, c.height as i32) as usize;
    if x0 >= x1 || y0 >= y1 {
        return;
    }
    let stride = c.stride;
    let mut sub = Canvas { px: &mut c.px[y0 * stride + x0..], width: x1 - x0, height: y1 - y0, stride };
    let local = Area { x: a.x - x0 as i32, y: a.y - y0 as i32, w: a.w, h: a.h };
    draw_in(&mut sub, local, s, scale.max(1));
}

fn draw_in(c: &mut Canvas, a: Area, s: &SimSnapshot, scale: i32) {
    c.fill(a.x, a.y, a.w, a.h, DARK);
    c.outline(a.x, a.y, a.w, a.h, 1, GREY);
    let v = View::new(s, a);
    let t = scale.max(1);
    let path = |c: &mut Canvas, pts: &[(f64, f64)], color: u32| {
        let pts: Vec<(f64, f64)> = finite(pts).map(|p| v.px(p)).collect();
        for w in pts.windows(2) {
            c.line(w[0].0, w[0].1, w[1].0, w[1].1, t, color);
        }
    };
    path(c, &s.route, WHITE);
    path(c, &s.trail, GREEN);
    for p in finite(&s.fixes) {
        let (x, y) = v.px(p);
        if x.abs() < 1e6 && y.abs() < 1e6 {
            c.fill(x as i32 - t, y as i32 - t, 2 * t, 2 * t, YELLOW);
        }
    }
    for o in &s.obstacles {
        let (x, y) = v.px((o.x, o.y));
        let r = if o.r.is_finite() { (o.r * v.k).clamp(t as f64, 1e4) } else { t as f64 };
        if x.is_finite() && y.is_finite() && x.abs() < 1e6 && y.abs() < 1e6 {
            c.fill((x - r) as i32, (y - r) as i32, (2.0 * r) as i32, (2.0 * r) as i32, RED);
        }
    }
    if let Some((x, y, yaw)) = s.car.filter(|c| c.0.is_finite() && c.1.is_finite()) {
        let (px, py) = v.px((x, y));
        let size = (3 * t) as f64;
        if yaw.is_finite() {
            // Where it heads: a line one car-symbol long ahead of it.
            c.line(px, py, px + yaw.cos() * size * 3.0, py - yaw.sin() * size * 3.0, t, YELLOW);
        }
        if px.abs() < 1e6 && py.abs() < 1e6 {
            c.fill((px - size / 2.0) as i32, (py - size / 2.0) as i32, size as i32, size as i32, YELLOW);
        }
    }
    // The scale: how many metres the map is across, top left.
    let across = a.w.min(a.h).max(1) as f64 / v.k;
    c.text(a.x + 2 * t, a.y + 2 * t, scale, GREY, None, &format!("N^ {across:.0} m"));
}

#[cfg(test)]
mod tests {
    use super::*;
    use robocar_core::drive::SimObject;

    fn render(w: usize, h: usize, a: Area, s: &SimSnapshot) -> Vec<u32> {
        let stride = w + 7;
        let mut buf = vec![1u32; stride * h];
        let mut c = Canvas { px: &mut buf, width: w, height: h, stride };
        draw(&mut c, a, s, 1);
        // Nothing outside the area (and never the padding beyond the width).
        for y in 0..h {
            for x in 0..stride {
                let inside = x < w && (x as i32) >= a.x && (x as i32) < a.x + a.w && (y as i32) >= a.y && (y as i32) < a.y + a.h;
                if !inside {
                    assert_eq!(buf[y * stride + x], 1, "drawn outside the area at {x},{y}");
                }
            }
        }
        buf
    }

    fn odd() -> Vec<SimSnapshot> {
        let o = |x: f64, y: f64, r: f64| SimObject { class: "person".into(), x, y, r };
        vec![
            SimSnapshot::default(),
            SimSnapshot { car: Some((0.0, 0.0, 0.0)), ..SimSnapshot::default() },
            SimSnapshot { route: vec![(5.0, 5.0)], ..SimSnapshot::default() },
            SimSnapshot { route: vec![(1.0, 1.0); 3], trail: vec![(1.0, 1.0)], ..SimSnapshot::default() },
            SimSnapshot {
                car: Some((f64::NAN, f64::INFINITY, f64::NAN)),
                route: vec![(f64::NAN, 0.0), (f64::INFINITY, f64::NEG_INFINITY), (0.0, 0.0), (1e300, -1e300), (f64::MAX, f64::MIN)],
                trail: vec![(f64::NAN, f64::NAN)],
                fixes: vec![(f64::INFINITY, 0.0), (1e300, 1e300)],
                obstacles: vec![o(f64::NAN, 0.0, 1.0), o(0.0, 0.0, f64::INFINITY), o(1.0, 1.0, -5.0), o(1e300, 0.0, 1e300)],
                ..SimSnapshot::default()
            },
            SimSnapshot { car: Some((1e9, -1e9, 1e9)), route: (0..1000).map(|i| ((i as f64).sin() * 300.0, i as f64)).collect(), ..SimSnapshot::default() },
        ]
    }

    #[test]
    fn odd_routes_and_areas_draw_without_panicking() {
        let areas = [Area { x: 0, y: 0, w: 100, h: 60 }, Area { x: -50, y: -50, w: 80, h: 80 }, Area { x: 90, y: 50, w: 100, h: 100 }, Area { x: 10, y: 10, w: 0, h: 5 }, Area { x: 10, y: 10, w: -5, h: -5 }, Area { x: 200, y: 200, w: 10, h: 10 }, Area { x: i32::MAX - 1, y: 0, w: i32::MAX, h: 10 }];
        for s in odd() {
            for a in areas {
                render(100, 60, a, &s);
            }
            render(1, 1, Area { x: 0, y: 0, w: 1, h: 1 }, &s);
            let mut empty: Vec<u32> = Vec::new();
            draw(&mut Canvas { px: &mut empty, width: 0, height: 0, stride: 0 }, Area { x: 0, y: 0, w: 10, h: 10 }, &s, 1);
        }
    }

    #[test]
    fn the_route_the_car_and_an_obstacle_are_where_they_are() {
        // A route 20 m north, the car halfway heading north, a person near the end.
        let s = SimSnapshot {
            active: true,
            car: Some((0.0, 10.0, std::f64::consts::FRAC_PI_2)),
            route: vec![(0.0, 0.0), (0.0, 20.0)],
            trail: vec![(0.0, 0.0), (0.0, 10.0)],
            obstacles: vec![SimObject { class: "person".into(), x: 0.0, y: 17.0, r: 0.3 }],
            ..SimSnapshot::default()
        };
        let a = Area { x: 0, y: 0, w: 120, h: 120 };
        let buf = render(120, 120, a, &s);
        let at = |x: usize, y: usize| buf[y * 127 + x];
        // 22 m across 120 px: north is up, the car at the middle, the person above it.
        assert_eq!(at(60, 60), YELLOW, "the car");
        assert!((15..40).any(|y| at(60, y) == RED), "the person ahead");
        assert!((70..110).any(|y| at(60, y) == GREEN), "where it went, below");
        assert!((5..30).any(|y| at(60, y) == WHITE), "the route ahead");
    }
}
