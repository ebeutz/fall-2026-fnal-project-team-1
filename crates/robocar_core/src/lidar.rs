//! The optional LD06 lidar: its `[lidar]` table, its revolutions turned into obstacle
//! points in the car's frame, and what the safety governor does with them.
//!
//! The Raspberry Pi version of the car had an LDROBOT LD06 on top: a full circle around the
//! car at the lidar's own height, ten times a second. The phone dropped it; the camera's
//! objects were all there was ([`crate::obstacles`]). Plugged into the phone again (a USB
//! OTG hub, the VESC on the same hub; see the README), it adds what the camera's model has
//! no name for (walls, posts, fences, kerbs as high as the scan plane) and everything
//! beside and behind the car:
//!
//! * Each revolution's points ([`car_points`]) are put in the car's frame (x forward from
//!   the rear axle, y left) from where the lidar sits (`x`, `y`) and which way its 0° mark
//!   points (`yaw_deg`; the LD06 counts its angles clockwise seen from above, `clockwise`),
//!   without what is nearer or further than its range, inside the mask (the car's own
//!   mount posts) or inside the car's outline (`[safety]` `half_width`, `front_x`,
//!   `rear_x`).
//! * The governor ([`crate::safety::Governor`]) adds them to the camera's discs while both
//!   are fresh: the room along each steering circle, ahead and (new) behind, is then the
//!   room to the nearest of either. The lidar only ever adds obstacles: the camera's rules
//!   stay as they are (people come from the camera alone, a camera that stops is no
//!   driving, turning is no faster than the camera sees).
//! * A scan older than `timeout` (0.3 s) is no scan. A lidar that was there and is gone
//!   ([`Health::Lost`]: unplugged, the hub's power gone, the motor stopped) limits the
//!   speed to `lost_speed` (0: no driving), says "Lidar lost." and shows it, until it is
//!   back ("Lidar connected.") or until the emergency stop is engaged and released (whoever
//!   releases it has seen the lidar is gone: the car then drives on the camera alone, as
//!   without one). A lidar that was never there changes nothing at all, unless `enabled =
//!   "on"` asks for one.
//!
//! [`LidarFeed`] keeps the latest scan and that state; [`Control::on_lidar`] turns a
//! revolution into points for it.

use crate::config::SafetyConfig;
use crate::control::Control;
use crate::safety::Governor;
use robocar_autonomy::lidar::{clearance, CarGeometry};
use robocar_hw::ld06;
use serde::{Deserialize, Serialize};
use std::time::Instant;

/// `[lidar] enabled`: whether the car uses a lidar.
#[derive(Deserialize, Serialize, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum LidarMode {
    /// Used when one is plugged in (shipped). Never plugged in: as without a lidar. Gone
    /// after it was there: lost (`lost_speed`).
    #[default]
    Auto,
    /// The car needs one: without a fresh scan, from the start, the speed is limited to
    /// `lost_speed`.
    On,
    /// Not opened, and its scans are not used.
    Off,
}

impl LidarMode {
    /// The word in `robocar.toml`.
    pub fn name(self) -> &'static str {
        match self {
            LidarMode::Auto => "auto",
            LidarMode::On => "on",
            LidarMode::Off => "off",
        }
    }
}

/// `[lidar]`: the LD06, where it sits and what of its scan is used.
#[derive(Deserialize, Serialize, Clone, Debug, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct LidarConfig {
    pub enabled: LidarMode,
    /// The lidar's rotation axis: ahead of the rear axle and left of the centre line, m.
    pub x: f64,
    pub y: f64,
    /// Which way the lidar's 0° mark (the side its cable leaves from on the LD06) points,
    /// degrees counter-clockwise from straight ahead (+ = left).
    pub yaw_deg: f64,
    /// The lidar counts its angles clockwise seen from above (the LD06 right way up);
    /// false for one mounted upside down.
    pub clockwise: bool,
    /// The scan plane's height above the ground, m: lower things are not seen by it.
    pub height: f64,
    /// Returns nearer or further than this are dropped, m.
    pub range_min: f64,
    pub range_max: f64,
    /// Returns weaker than this are dropped (0-255; the LD06 reports about 200 for a white
    /// wall within 6 m, and low values for sunlight).
    pub min_intensity: u8,
    /// Directions not used, as seen from the lidar: "from..to" in degrees counter-clockwise
    /// from straight ahead (+ = left), from `from` round to `to` (so "160..-160" is behind).
    /// For the car's own mount posts and anything else of the car's in the scan plane.
    pub mask: Vec<String>,
    /// A scan older than this is no scan, s.
    pub timeout: f64,
    /// The speed limit while a lidar that was there is gone (or, with "on", has never
    /// come), m/s; 0: no driving.
    pub lost_speed: f64,
}

impl Default for LidarConfig {
    fn default() -> Self {
        LidarConfig {
            enabled: LidarMode::Auto,
            x: 0.25,
            y: 0.0,
            yaw_deg: 0.0,
            clockwise: true,
            height: 0.19,
            range_min: 0.05,
            range_max: 12.0,
            min_intensity: 0,
            mask: Vec::new(),
            timeout: 0.3,
            lost_speed: 0.0,
        }
    }
}

/// The longest `timeout` the car accepts, s: older than this a scan is the car's past.
pub const MAX_TIMEOUT: f64 = 1.0;

/// One masked sector, degrees counter-clockwise from `from` round to `to`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sector {
    pub from: f64,
    pub to: f64,
}

impl Sector {
    /// "160..-160", "-30 .. 30".
    pub fn parse(text: &str) -> Result<Sector, String> {
        let bad = || format!("mask \"{text}\": write from..to in degrees, e.g. \"160..-160\"");
        let (a, b) = text.split_once("..").ok_or_else(bad)?;
        let from: f64 = a.trim().parse().map_err(|_| bad())?;
        let to: f64 = b.trim().parse().map_err(|_| bad())?;
        if !(from.is_finite() && to.is_finite()) {
            return Err(bad());
        }
        Ok(Sector { from, to })
    }

    /// Whether `bearing` (degrees) is inside, edges included.
    pub fn contains(&self, bearing: f64) -> bool {
        let width = (self.to - self.from).rem_euclid(360.0);
        (bearing - self.from).rem_euclid(360.0) <= width
    }
}

impl LidarConfig {
    /// The table as read, refused if its values make no sense: an error that names the
    /// key (the table then runs on its defaults, as every table does).
    pub fn validated(self) -> Result<LidarConfig, String> {
        let err = |key: &str, why: &str| Err(format!("robocar.toml [lidar] {key}: {why}"));
        for (key, v) in [("x", self.x), ("y", self.y)] {
            if !(v.is_finite() && v.abs() <= 5.0) {
                return err(key, "the lidar's position on the car, -5 to 5 m");
            }
        }
        if !self.yaw_deg.is_finite() {
            return err("yaw_deg", "not a number");
        }
        if !(self.height.is_finite() && (0.0..=3.0).contains(&self.height)) {
            return err("height", "the scan plane's height, 0 to 3 m");
        }
        if !(self.range_min >= 0.0 && self.range_min < self.range_max && self.range_max <= 40.0) {
            return err("range_min", "range_min from 0, below range_max, which is at most 40 m");
        }
        if !(self.timeout > 0.0 && self.timeout <= MAX_TIMEOUT) {
            return err("timeout", "more than 0, at most 1 s");
        }
        if !(self.lost_speed >= 0.0 && self.lost_speed.is_finite()) {
            return err("lost_speed", "0 or more m/s");
        }
        for m in &self.mask {
            if let Err(e) = Sector::parse(m) {
                return err("mask", &e);
            }
        }
        Ok(self)
    }

    /// The mask's sectors (those that parse; `validated` refuses the others).
    pub fn sectors(&self) -> Vec<Sector> {
        self.mask.iter().filter_map(|m| Sector::parse(m).ok()).collect()
    }

    /// The direction of a point the lidar reports at `device_deg` (its own angle), degrees
    /// counter-clockwise from the car's forward, -180 to 180.
    pub fn bearing(&self, device_deg: f64) -> f64 {
        let a = self.yaw_deg + if self.clockwise { -device_deg } else { device_deg };
        (a + 180.0).rem_euclid(360.0) - 180.0
    }
}

/// The car's outline as the governor has it, for dropping the car's own body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Outline {
    pub half_width: f64,
    pub front_x: f64,
    pub rear_x: f64,
}

impl From<&SafetyConfig> for Outline {
    fn from(c: &SafetyConfig) -> Outline {
        Outline { half_width: c.half_width, front_x: c.front_x, rear_x: c.rear_x }
    }
}

impl Outline {
    fn inside(&self, x: f64, y: f64) -> bool {
        x > -self.rear_x && x < self.front_x && y.abs() < self.half_width
    }
}

/// The points of one revolution in the car's frame (x forward from the rear axle, y left,
/// m): without "no return" (distance 0), weak returns, returns outside the range, inside
/// the mask, or inside the car's outline.
pub fn car_points(points: &[ld06::Point], cfg: &LidarConfig, outline: &Outline) -> Vec<(f64, f64)> {
    let sectors = cfg.sectors();
    points
        .iter()
        .filter(|p| p.distance_mm > 0 && p.intensity >= cfg.min_intensity)
        .filter_map(|p| {
            let r = p.distance_mm as f64 / 1000.0;
            if r < cfg.range_min || r > cfg.range_max {
                return None;
            }
            let bearing = cfg.bearing(p.angle_deg as f64);
            if sectors.iter().any(|s| s.contains(bearing)) {
                return None;
            }
            let a = bearing.to_radians();
            let (x, y) = (cfg.x + r * a.cos(), cfg.y + r * a.sin());
            (!outline.inside(x, y)).then_some((x, y))
        })
        .collect()
}

/// What the lidar is to the car now.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Health {
    /// `enabled = "off"`.
    Off,
    /// None has sent a scan (or one was lost and the loss accepted): as without a lidar.
    Absent,
    /// Scans are coming.
    Live,
    /// It was there and is gone (or, with "on", it has not come): `lost_speed`.
    Lost,
}

/// The latest revolution, in the car's frame.
#[derive(Clone, Debug)]
struct Scan {
    points: Vec<(f64, f64)>,
    /// Returns in the revolution (before anything was dropped).
    raw: usize,
    /// How long a revolution takes, s.
    period: f64,
    /// When it arrived and when its first point was measured, s.
    arrived: f64,
    captured: f64,
    /// The nearest point's distance from the car's outline (m) and direction (rad, from
    /// the middle of the car, + = left).
    nearest: Option<(f64, f64)>,
}

/// What the screen and the website show of the lidar.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LidarView {
    /// "live", "lost", "absent" (plugged in, no scan yet) or "off".
    pub state: &'static str,
    /// One line: "lidar: 10 Hz, 450 pts, nearest 1.2 m ahead", "lidar unplugged: ...".
    pub line: String,
    /// Revolutions a second, returns in the last one, the nearest return's distance from
    /// the car (m; NaN: none) and direction ("ahead", "left", ...).
    pub hz: f64,
    pub points: usize,
    pub nearest: f64,
    pub nearest_dir: &'static str,
    /// The last revolution's points used, in the car's frame (x forward, y left, m), at
    /// most [`VIEW_POINTS`].
    pub scan: Vec<(f32, f32)>,
}

/// Most points of a scan the website draws.
pub const VIEW_POINTS: usize = 360;

/// "ahead", "ahead left", "left", ... for a direction (rad, + = left).
pub fn direction(angle: f64) -> &'static str {
    const NAMES: [&str; 8] = ["ahead", "ahead left", "left", "behind left", "behind", "behind right", "right", "ahead right"];
    let k = ((angle.to_degrees() + 22.5).rem_euclid(360.0) / 45.0) as usize;
    NAMES[k.min(7)]
}

/// The lidar as the governor uses it: the latest scan and whether one is missing.
#[derive(Clone, Debug, Default)]
pub struct LidarFeed {
    cfg: LidarConfig,
    scan: Option<Scan>,
    /// A scan has come since the start (or since a loss was accepted).
    seen: bool,
    /// The loss was accepted (the emergency stop released while lost).
    accepted: bool,
    /// The state last told (for "Lidar connected." and "Lidar lost.").
    told: Option<Health>,
    alerts: Vec<String>,
}

/// What the car says when the lidar comes and goes.
pub const CONNECTED_ALERT: &str = "Lidar connected.";
pub const LOST_ALERT: &str = "Lidar lost.";

impl LidarFeed {
    pub fn new(cfg: &LidarConfig) -> LidarFeed {
        LidarFeed { cfg: cfg.clone(), ..LidarFeed::default() }
    }

    /// New settings (the Settings page's Apply): the scan and the state stay.
    pub fn configure(&mut self, cfg: &LidarConfig) {
        self.cfg = cfg.clone();
    }

    pub fn config(&self) -> &LidarConfig {
        &self.cfg
    }

    /// Another car (the simulator turned on or off): its lidar is not this one's. As at
    /// the start, nothing said.
    pub fn forget(&mut self) {
        *self = LidarFeed::new(&self.cfg);
    }

    /// A revolution's points in the car's frame, `raw` returns before filtering, a
    /// revolution taking `period` s, its first point measured at `captured`, arrived at
    /// `now`; `outline` for the nearest point's distance.
    pub fn on_scan(&mut self, points: Vec<(f64, f64)>, raw: usize, period: f64, captured: f64, now: f64, outline: &Outline) {
        if self.cfg.enabled == LidarMode::Off {
            return;
        }
        let middle = (outline.front_x - outline.rear_x) / 2.0;
        let geo = CarGeometry { half_width: outline.half_width, margin: 0.0, lidar_x: middle, front_x: outline.front_x, rear_x: outline.rear_x };
        let range = self.cfg.range_max.max(1.0) * 2.0;
        let c = clearance(&points, &geo, range);
        let nearest = (!points.is_empty() && c.nearest < range).then_some((c.nearest, c.nearest_angle));
        self.scan = Some(Scan { points, raw, period: if period > 0.0 && period.is_finite() { period } else { 0.1 }, arrived: now, captured: captured.min(now), nearest });
        self.seen = true;
        self.accepted = false;
    }

    /// The latest scan while it is fresh: its points and when it was captured (s).
    pub fn fresh(&self, now: f64) -> Option<(&[(f64, f64)], f64)> {
        if self.cfg.enabled == LidarMode::Off {
            return None;
        }
        self.scan.as_ref().filter(|s| now - s.arrived <= self.cfg.timeout).map(|s| (s.points.as_slice(), s.captured))
    }

    pub fn health(&self, now: f64) -> Health {
        match self.cfg.enabled {
            LidarMode::Off => Health::Off,
            _ if self.fresh(now).is_some() => Health::Live,
            LidarMode::On => Health::Lost,
            LidarMode::Auto if self.seen => Health::Lost,
            LidarMode::Auto => Health::Absent,
        }
    }

    /// The speed limit for the lidar now (m/s), if it is lost.
    pub fn limit(&self, now: f64) -> Option<f64> {
        (self.health(now) == Health::Lost).then_some(self.cfg.lost_speed)
    }

    /// Note the state now; a change is said ("Lidar connected.", "Lidar lost.").
    pub fn update(&mut self, now: f64) {
        let h = self.health(now);
        let said = match (self.told, h) {
            (Some(Health::Live), Health::Live) => None,
            (_, Health::Live) => Some(CONNECTED_ALERT),
            (Some(Health::Live), Health::Lost) => Some(LOST_ALERT),
            // "on" with no lidar from the start: said once.
            (None, Health::Lost) => Some(LOST_ALERT),
            _ => None,
        };
        if let Some(a) = said {
            log::warn!("{a}");
            self.alerts.push(a.to_string());
        }
        self.told = Some(h);
    }

    /// The emergency stop was released: a lost lidar is accepted as gone, and the car
    /// drives on the camera alone (as without one) until it is back. Not with "on".
    pub fn release(&mut self, now: f64) {
        if self.cfg.enabled == LidarMode::Auto && self.health(now) == Health::Lost {
            log::warn!("lidar lost: driving without it (emergency stop released)");
            self.seen = false;
            self.accepted = true;
            self.told = Some(Health::Absent);
        }
    }

    /// What the car should say since the last call.
    pub fn take_alerts(&mut self) -> Vec<String> {
        std::mem::take(&mut self.alerts)
    }

    /// The reason the governor gives while the lidar holds the car back.
    pub fn reason(&self, limit: f64) -> String {
        let what = if self.scan.is_none() { "lidar missing" } else { "lidar lost" };
        let how = if limit > 0.0 { format!("limited to {limit:.2} m/s") } else { "not driving".to_string() };
        match self.cfg.enabled {
            LidarMode::On => format!("{what}: {how} ([lidar] enabled = \"on\")"),
            _ => format!("{what}: {how} (engage and release the emergency stop to drive without it)"),
        }
    }

    /// What the screen and the website show; None while there is nothing to say (no lidar
    /// and none expected: as before the lidar).
    pub fn view(&self, now: f64) -> Option<LidarView> {
        let h = self.health(now);
        let age = self.scan.as_ref().map(|s| now - s.arrived);
        match h {
            Health::Off | Health::Absent if !self.accepted => None,
            Health::Off => None,
            Health::Absent => Some(LidarView {
                state: "absent",
                line: "!lidar: lost, driving on the camera alone (the emergency stop was released)".into(),
                nearest: f64::NAN,
                nearest_dir: "",
                ..LidarView::default()
            }),
            Health::Lost => Some(LidarView {
                state: "lost",
                line: match age {
                    Some(a) => format!("!lidar unplugged: no scan for {a:.0} s; {}", self.reason(self.cfg.lost_speed)),
                    None => format!("!lidar: none plugged in; {}", self.reason(self.cfg.lost_speed)),
                },
                nearest: f64::NAN,
                nearest_dir: "",
                ..LidarView::default()
            }),
            Health::Live => {
                let s = self.scan.as_ref()?;
                let hz = 1.0 / s.period;
                let (nearest, nearest_dir) = s.nearest.map_or((f64::NAN, ""), |(d, a)| (d, direction(a)));
                let near = if nearest.is_finite() { format!(", nearest {nearest:.1} m {nearest_dir}") } else { ", nothing in range".to_string() };
                // Evenly thinned to at most VIEW_POINTS.
                let n = s.points.len().min(VIEW_POINTS);
                Some(LidarView {
                    state: "live",
                    line: format!("lidar: {hz:.0} Hz, {} pts{near}", s.raw),
                    hz,
                    points: s.raw,
                    nearest,
                    nearest_dir,
                    scan: (0..n).map(|i| s.points[i * s.points.len() / n]).map(|(x, y)| (x as f32, y as f32)).collect(),
                })
            }
        }
    }
}

/// The governor for `cfg`, with its lidar's settings.
pub fn governor(cfg: &crate::config::Config) -> Governor {
    let mut g = Governor::new(cfg.safety.clone());
    g.lidar = LidarFeed::new(&cfg.lidar);
    g
}

impl Control {
    /// One revolution of the lidar, received at `stamp` (its last point; the first was
    /// measured one revolution earlier), `now` being the time of the call.
    pub fn on_lidar(&mut self, rev: &ld06::Revolution, stamp: Instant, now: Instant) {
        let (now, stamp) = (self.secs(now), self.secs(stamp));
        let period = rev.duration_s() as f64;
        let outline = Outline::from(&self.cfg.safety);
        let points = car_points(&rev.points, &self.cfg.lidar, &outline);
        self.governor.lidar.on_scan(points, rev.points.len(), period, stamp.min(now) - period, now, &outline);
    }

    /// What the screen and the website show of the lidar (see [`LidarFeed::view`]).
    pub fn lidar_view(&self, now: Instant) -> Option<LidarView> {
        self.governor.lidar.view(self.secs(now))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pt(angle_deg: f32, distance_mm: u16) -> ld06::Point {
        ld06::Point { angle_deg, distance_mm, intensity: 200 }
    }

    fn outline() -> Outline {
        Outline::from(&SafetyConfig::default())
    }

    fn near(a: (f64, f64), b: (f64, f64)) -> bool {
        (a.0 - b.0).abs() < 1e-6 && (a.1 - b.1).abs() < 1e-6
    }

    /// The LD06 counts clockwise from its 0° mark: 90° is on its right. Mounted 0.25 m
    /// ahead of the rear axle looking forward, a return 1 m away at 90° is at (0.25, -1).
    #[test]
    fn points_in_the_car_frame() {
        let cfg = LidarConfig::default();
        let p = car_points(&[pt(0.0, 2000), pt(90.0, 1000), pt(180.0, 1500), pt(270.0, 500)], &cfg, &outline());
        assert_eq!(p.len(), 4);
        assert!(near(p[0], (2.25, 0.0)), "{:?}", p[0]);
        assert!(near(p[1], (0.25, -1.0)), "right: {:?}", p[1]);
        assert!(near(p[2], (-1.25, 0.0)), "behind: {:?}", p[2]);
        assert!(near(p[3], (0.25, 0.5)), "left: {:?}", p[3]);
        // Mounted upside down: counter-clockwise.
        let flipped = LidarConfig { clockwise: false, ..cfg.clone() };
        let p = car_points(&[pt(90.0, 1000)], &flipped, &outline());
        assert!(near(p[0], (0.25, 1.0)), "{p:?}");
        // Its 0° mark turned 90° to the left: its 0° is the car's left, its 90° ahead.
        let turned = LidarConfig { yaw_deg: 90.0, ..cfg.clone() };
        let p = car_points(&[pt(0.0, 1000), pt(90.0, 1000)], &turned, &outline());
        assert!(near(p[0], (0.25, 1.0)) && near(p[1], (1.25, 0.0)), "{p:?}");
        // Offset to the left and further back.
        let aside = LidarConfig { x: 0.1, y: 0.05, ..cfg.clone() };
        let p = car_points(&[pt(0.0, 1000)], &aside, &outline());
        assert!(near(p[0], (1.1, 0.05)), "{p:?}");
        assert_eq!(cfg.bearing(90.0), -90.0);
        assert_eq!(cfg.bearing(359.0), 1.0);
        assert_eq!(turned.bearing(300.0), 150.0);
    }

    #[test]
    fn what_is_dropped() {
        let cfg = LidarConfig { min_intensity: 20, ..LidarConfig::default() };
        let weak = ld06::Point { angle_deg: 0.0, distance_mm: 2000, intensity: 10 };
        // No return, too near, too far, weak, and inside the car (the car's own nose 0.15 m
        // ahead of the lidar).
        let p = car_points(&[pt(10.0, 0), pt(20.0, 30), pt(30.0, 12_500), weak, pt(0.0, 150), pt(0.0, 250)], &cfg, &outline());
        assert_eq!(p.len(), 1, "{p:?}");
        assert!(near(p[0], (0.5, 0.0)), "{p:?}");
    }

    #[test]
    fn masks_hide_the_mount_posts() {
        // Two posts behind the lidar, left and right, and the sector behind it.
        let cfg = LidarConfig { mask: vec!["120..150".into(), "-150..-120".into(), "170..-170".into()], ..LidarConfig::default() };
        let all: Vec<ld06::Point> = (0..360).map(|d| pt(d as f32, 3000)).collect();
        let p = car_points(&all, &cfg, &outline());
        let bearings: Vec<f64> = p.iter().map(|&(x, y)| y.atan2(x - cfg.x).to_degrees()).collect();
        for b in &bearings {
            assert!(!(120.0..=150.0).contains(b) && !(-150.0..=-120.0).contains(b) && b.abs() < 170.0, "{b}");
        }
        // 31 + 31 + 21 directions are masked (edges included).
        assert_eq!(p.len(), 360 - 31 - 31 - 21);
        // The mask turns with the car, not with the lidar: the same directions with the
        // lidar's 0° mark turned.
        let turned = LidarConfig { yaw_deg: 45.0, ..cfg.clone() };
        let q = car_points(&all, &turned, &outline());
        assert_eq!(q.len(), p.len());
        for (x, y) in q {
            let b = y.atan2(x - cfg.x).to_degrees();
            assert!(!(120.0..=150.0).contains(&b), "{b}");
        }
        // A sector across 0° and a whole circle.
        assert!(Sector::parse("-10..10").unwrap().contains(0.0));
        assert!(!Sector::parse("-10..10").unwrap().contains(180.0));
        assert!(Sector::parse("10..-10").unwrap().contains(180.0));
        assert!(Sector::parse(" 5 .. 6 ").is_ok());
        for bad in ["", "10", "a..b", "1..nan", "inf..3", "10-20"] {
            assert!(Sector::parse(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn settings_that_make_no_sense_are_refused() {
        let ok = LidarConfig::default();
        assert!(ok.clone().validated().is_ok());
        for (bad, key) in [
            (LidarConfig { x: f64::INFINITY, ..ok.clone() }, "x"),
            (LidarConfig { y: 7.0, ..ok.clone() }, "y"),
            (LidarConfig { yaw_deg: f64::INFINITY, ..ok.clone() }, "yaw_deg"),
            (LidarConfig { height: -0.1, ..ok.clone() }, "height"),
            (LidarConfig { range_min: 5.0, range_max: 4.0, ..ok.clone() }, "range_min"),
            (LidarConfig { range_max: 1e9, ..ok.clone() }, "range_min"),
            (LidarConfig { timeout: 0.0, ..ok.clone() }, "timeout"),
            (LidarConfig { timeout: 5.0, ..ok.clone() }, "timeout"),
            (LidarConfig { lost_speed: -1.0, ..ok.clone() }, "lost_speed"),
            (LidarConfig { mask: vec!["behind".into()], ..ok.clone() }, "mask"),
        ] {
            let e = bad.validated().unwrap_err();
            assert!(e.contains("[lidar]") && e.contains(key), "{e}");
        }
    }

    #[test]
    fn directions() {
        let d = |deg: f64| direction(deg.to_radians());
        assert_eq!([d(0.0), d(30.0), d(90.0), d(135.0), d(180.0), d(-180.0), d(-90.0), d(-40.0), d(359.0)], ["ahead", "ahead left", "left", "behind left", "behind", "behind", "right", "ahead right", "ahead"]);
    }

    fn feed(mode: LidarMode) -> LidarFeed {
        LidarFeed::new(&LidarConfig { enabled: mode, ..LidarConfig::default() })
    }

    fn scan(f: &mut LidarFeed, t: f64) {
        f.on_scan(vec![(1.45, 0.0), (0.0, 2.0)], 450, 0.1, t - 0.1, t, &outline());
    }

    /// Never there: nothing changes, nothing is said. There and gone: lost after
    /// `timeout`, said once; back: said again.
    #[test]
    fn staleness_and_loss() {
        let mut f = feed(LidarMode::Auto);
        for i in 0..50 {
            let t = i as f64 * 0.1;
            f.update(t);
            assert_eq!((f.health(t), f.limit(t)), (Health::Absent, None));
            assert!(f.view(t).is_none());
        }
        assert!(f.take_alerts().is_empty());
        scan(&mut f, 5.0);
        f.update(5.0);
        assert_eq!(f.take_alerts(), [CONNECTED_ALERT]);
        let v = f.view(5.05).unwrap();
        assert_eq!(v.line, "lidar: 10 Hz, 450 pts, nearest 1.0 m ahead");
        assert_eq!((v.state, v.points, v.scan.len()), ("live", 450, 2));
        // Fresh for 0.3 s.
        assert!(f.fresh(5.3).is_some() && f.fresh(5.31).is_none());
        assert_eq!(f.fresh(5.2).unwrap().1, 4.9);
        f.update(5.3);
        assert!(f.take_alerts().is_empty());
        f.update(5.31);
        assert_eq!((f.health(5.31), f.limit(5.31)), (Health::Lost, Some(0.0)));
        assert_eq!(f.take_alerts(), [LOST_ALERT]);
        f.update(6.0);
        assert!(f.take_alerts().is_empty(), "said once");
        let v = f.view(8.0).unwrap();
        assert!(v.line.starts_with("!lidar unplugged: no scan for 3 s; lidar lost: not driving"), "{}", v.line);
        scan(&mut f, 9.0);
        f.update(9.0);
        assert_eq!(f.take_alerts(), [CONNECTED_ALERT]);
        assert_eq!(f.limit(9.0), None);
    }

    #[test]
    fn a_lost_lidar_accepted_by_releasing_the_stop() {
        let mut f = feed(LidarMode::Auto);
        scan(&mut f, 1.0);
        f.update(1.0);
        f.update(2.0);
        assert_eq!(f.limit(2.0), Some(0.0));
        f.release(2.5);
        assert_eq!((f.health(2.5), f.limit(2.5)), (Health::Absent, None));
        f.update(3.0);
        assert_eq!(f.take_alerts(), [CONNECTED_ALERT, LOST_ALERT], "nothing more said");
        assert!(f.view(3.0).unwrap().line.contains("camera alone"));
        // Releasing while it is live changes nothing.
        scan(&mut f, 4.0);
        f.release(4.0);
        assert_eq!(f.health(4.05), Health::Live);
    }

    #[test]
    fn on_and_off() {
        let mut f = feed(LidarMode::On);
        f.update(0.0);
        assert_eq!((f.health(0.0), f.limit(0.0)), (Health::Lost, Some(0.0)));
        assert_eq!(f.take_alerts(), [LOST_ALERT]);
        assert!(f.view(0.0).unwrap().line.contains("none plugged in"));
        f.release(0.5);
        assert_eq!(f.health(0.5), Health::Lost, "\"on\": the release does not do without it");
        scan(&mut f, 1.0);
        assert_eq!(f.health(1.0), Health::Live);
        // Off: scans are not taken and nothing is said.
        let mut f = feed(LidarMode::Off);
        scan(&mut f, 1.0);
        f.update(1.0);
        assert!(f.fresh(1.0).is_none() && f.view(1.0).is_none() && f.take_alerts().is_empty());
        assert_eq!((f.health(1.0), f.limit(1.0)), (Health::Off, None));
        // Turned off on the Settings page while lost: no longer lost.
        let mut f = feed(LidarMode::Auto);
        scan(&mut f, 1.0);
        assert_eq!(f.health(2.0), Health::Lost);
        f.configure(&LidarConfig { enabled: LidarMode::Off, ..LidarConfig::default() });
        assert_eq!(f.limit(2.0), None);
    }

    /// The governor with camera frames (nothing seen) every 50 ms and the lidar's scan of a
    /// wall every 100 ms, the controller asking for `speed`; what it sends at `until`.
    fn governed(wall: Option<Vec<(f64, f64)>>, speed: f64, scans_until: f64, until: f64) -> (f64, crate::safety::SafetyOut) {
        use crate::msgs::Cmd;
        let cfg = crate::config::Config::default();
        let mut g = governor(&cfg);
        let mut t: f64 = 0.0;
        let mut out = None;
        while t <= until + 1e-9 {
            g.on_frame(Vec::new(), None, true, t, t);
            if let Some(w) = wall.as_ref().filter(|_| t <= scans_until + 1e-9 && ((t * 20.0).round() as i64) % 2 == 0) {
                g.lidar.on_scan(w.clone(), 450, 0.1, t - 0.1, t, &Outline::from(&cfg.safety));
            }
            g.on_teleop(Cmd { speed, steer: 0.0 }, t);
            out = Some(g.tick(t));
            t += 0.05;
        }
        let out = out.unwrap();
        (out.cmd.map_or(0.0, |c| c.speed), out)
    }

    /// A wall across the way at `x` m (the car's frame), a point every 5 cm.
    fn wall_at(x: f64) -> Vec<(f64, f64)> {
        (-20..=20).map(|i| (x, i as f64 * 0.05)).collect()
    }

    #[test]
    fn the_governor_takes_the_lidars_points_with_the_cameras() {
        use robocar_autonomy::codes::safety as st;
        // Nothing seen by the camera: full speed asked, full speed given.
        let (v, _) = governed(None, 1.0, 0.0, 2.0);
        assert_eq!(v, 1.0);
        // A wall 0.3 m ahead of the bumper (within stop_distance) the camera does not see:
        // stopped for it.
        let (v, out) = governed(Some(wall_at(0.45 + 0.3)), 1.0, 10.0, 2.0);
        assert_eq!((v, out.status.state), (0.0, st::STOP_OBSTACLE), "{}", out.status.reason);
        assert!(out.status.reason.starts_with("obstacle 0."), "{}", out.status.reason);
        // Far: slowed to what stops in time.
        let (v, _) = governed(Some(wall_at(0.45 + 2.0)), 2.0, 10.0, 2.0);
        assert!(v > 0.2 && v < 2.0, "{v}");
        // Behind (rear_x 0.1): backing up into it is stopped, driving away is not.
        let (v, out) = governed(Some(wall_at(-0.1 - 0.25)), -0.5, 10.0, 2.0);
        assert_eq!(v, 0.0, "{}", out.status.reason);
        assert!(out.status.reason.contains("behind"), "{}", out.status.reason);
        assert_eq!(governed(Some(wall_at(-0.1 - 0.25)), 1.0, 10.0, 2.0).0, 1.0);
    }

    #[test]
    fn a_stale_scan_is_no_scan_and_a_lost_lidar_holds_the_car() {
        use robocar_autonomy::codes::safety as st;
        // The scans stop at 1 s: by 1.5 s (0.3 s old) the wall is not used, and the lidar
        // is lost: lost_speed (0) holds the car, with the lidar's reason.
        let (v, out) = governed(Some(wall_at(5.0)), 1.0, 1.0, 1.5);
        assert_eq!((v, out.status.state), (0.0, st::STOP_OBSTACLE));
        assert!(out.status.reason.starts_with("lidar lost: not driving"), "{}", out.status.reason);
        // lost_speed 0.5: limited to it.
        let cfg = crate::config::Config { lidar: LidarConfig { lost_speed: 0.5, ..LidarConfig::default() }, ..Default::default() };
        let mut g = governor(&cfg);
        g.on_frame(Vec::new(), None, true, 0.0, 0.0);
        g.lidar.on_scan(wall_at(5.0), 450, 0.1, -0.1, 0.0, &Outline::from(&cfg.safety));
        let mut out = None;
        for i in 0..30 {
            let t = i as f64 * 0.05;
            g.on_frame(Vec::new(), None, true, t, t);
            g.on_teleop(crate::msgs::Cmd { speed: -1.0, steer: 0.0 }, t);
            out = Some(g.tick(t));
        }
        let last = out.take().unwrap();
        assert_eq!((last.cmd.unwrap().speed, last.status.state), (-0.5, st::SLOW), "reversing too: {}", last.status.reason);
        assert_eq!(last.status.reason, "lidar lost: limited to 0.50 m/s (engage and release the emergency stop to drive without it)");
        // The stop engaged and released: the loss is accepted, the car drives as without one.
        g.set_estop(true, 1.5);
        g.set_estop(false, 1.6);
        for i in 0..10 {
            let t = 1.6 + i as f64 * 0.05;
            g.on_frame(Vec::new(), None, true, t, t);
            g.on_teleop(crate::msgs::Cmd { speed: 1.0, steer: 0.0 }, t);
            out = Some(g.tick(t));
        }
        assert_eq!(out.unwrap().cmd.unwrap().speed, 1.0);
    }

    #[test]
    fn what_it_says_reads_as_sentences() {
        use robocar_autonomy::audio_policy::sentence_problem;
        for s in [CONNECTED_ALERT, LOST_ALERT] {
            assert_eq!(sentence_problem(s), None, "{s}");
        }
    }
}
