//! The optional LD06 lidar on the car (see [`crate::lidar`]): the app's reader thread hands
//! each revolution to [`Car::on_lidar`] and says what its USB link is doing with
//! [`Car::set_lidar_link`]; the screen and the website show the lidar's line.

use super::{lock, Car};
use crate::lidar::{LidarMode, LidarView};
use robocar_hw::ld06::Revolution;

impl Car {
    /// One revolution of the lidar, just received. Not while simulating: the real lidar
    /// sees the real room, not the simulated car's world (the simulator's own lidar comes
    /// through [`Car::on_lidar_at`], which takes any).
    pub fn on_lidar(&self, rev: &Revolution) {
        if self.simulating() {
            return;
        }
        self.on_lidar_at(rev, self.clock.now());
    }

    /// A revolution received at `stamp`, from whichever lidar (the simulator's included).
    pub fn on_lidar_at(&self, rev: &Revolution, stamp: std::time::Instant) {
        let now = self.clock.now();
        lock(&self.control).on_lidar(rev, stamp, now);
    }

    /// What the app's USB link to the lidar is doing while it sends no scans ("lidar:
    /// allow USB access in the dialog", "lidar: USB open, no data: is it powered?"); None:
    /// no lidar plugged in.
    pub fn set_lidar_link(&self, note: Option<String>) {
        lock(&self.reported).lidar_link = note;
    }

    /// The `[lidar]` table in force (where the lidar sits: the simulator's goes there).
    pub fn lidar_config(&self) -> crate::lidar::LidarConfig {
        lock(&self.control).cfg.lidar.clone()
    }

    /// Whether the app should look for a lidar (`[lidar] enabled` is not "off").
    pub fn lidar_wanted(&self) -> bool {
        lock(&self.control).cfg.lidar.enabled != LidarMode::Off
    }
}

/// The lidar as the screen and the website show it: the car's view of its scans, else what
/// the app says of its USB link (plugged in, no scan yet); None: nothing to show.
pub(super) fn lidar_view(view: Option<LidarView>, link: Option<String>) -> Option<LidarView> {
    match (view, link) {
        (Some(v), _) if v.state == "live" => Some(v),
        // Lost, and the app knows why (unplugged, refused): both.
        (Some(v), Some(l)) => Some(LidarView { line: format!("{}; {}", v.line, l.trim_start_matches('!')), ..v }),
        (Some(v), None) => Some(v),
        (None, Some(l)) => Some(LidarView { state: "absent", line: l, nearest: f64::NAN, ..LidarView::default() }),
        (None, None) => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::car::Dirs;
    use crate::config::Config;
    use crate::drive::Drive;
    use crate::platform::Silent;
    use robocar_hw::ld06::Point;
    use std::sync::Arc;

    /// A revolution of 450 points, a wall `wall` mm away all round except `near` mm at
    /// device angles 0-10° (straight ahead).
    fn revolution(wall: u16, near: u16) -> Revolution {
        let points = (0..450).map(|i| {
            let a = i as f32 * 0.8;
            Point { angle_deg: a, distance_mm: if a < 10.0 { near } else { wall }, intensity: 200 }
        });
        Revolution { points: points.collect(), speed_dps: 3600, max_gap_deg: 0.8 }
    }

    /// Never plugged in: no line, nothing in the snapshot. Plugged in: its line on the
    /// screen and the website, "Lidar connected." said. Unplugged: "Lidar lost." and the
    /// line says so.
    #[test]
    fn the_screen_and_the_website_show_the_lidar() {
        let dir = tempfile::tempdir().unwrap();
        let car = Car::start(Config::default(), Dirs { routes: dir.path().to_path_buf(), data: dir.path().join("data") }, Arc::new(Silent));
        assert!(car.lidar_wanted());
        assert!(!car.screen_lines().iter().any(|l| l.contains("lidar")));
        assert!(car.snapshot().lidar.is_none());
        car.set_lidar_link(Some("!lidar /dev/bus/usb/001/005: allow USB access in the dialog".into()));
        assert!(car.screen_lines().iter().any(|l| l == "!lidar /dev/bus/usb/001/005: allow USB access in the dialog"), "{:?}", car.screen_lines());
        assert_eq!(car.snapshot().lidar.unwrap().state, "absent");
        car.set_lidar_link(None);
        for _ in 0..4 {
            car.on_lidar(&revolution(3000, 1450));
            std::thread::sleep(std::time::Duration::from_millis(60));
        }
        let lines = car.screen_lines();
        assert!(lines.iter().any(|l| l == "lidar: 10 Hz, 450 pts, nearest 1.2 m ahead"), "{lines:?}");
        let v = car.snapshot().lidar.unwrap();
        assert_eq!((v.state, v.points), ("live", 450));
        assert!(v.scan.len() <= crate::lidar::VIEW_POINTS && v.scan.len() > 300);
        assert!(car.snapshot().alert.contains("Lidar connected.") || car.screen_lines().iter().any(|l| l.contains("Lidar connected.")));
        std::thread::sleep(std::time::Duration::from_millis(600));
        let v = car.snapshot().lidar.unwrap();
        assert_eq!(v.state, "lost");
        assert!(v.line.starts_with("!lidar unplugged"), "{}", v.line);
        assert!(car.snapshot().alert.contains("Lidar lost."), "{}", car.snapshot().alert);
        car.shutdown();
    }

    #[test]
    fn off_is_not_looked_for() {
        let dir = tempfile::tempdir().unwrap();
        let mut cfg = Config::default();
        cfg.lidar.enabled = LidarMode::Off;
        let car = Car::start(cfg, Dirs { routes: dir.path().to_path_buf(), data: dir.path().join("data") }, Arc::new(Silent));
        assert!(!car.lidar_wanted());
        car.on_lidar(&revolution(3000, 1450));
        assert!(car.snapshot().lidar.is_none());
        car.shutdown();
    }

    #[test]
    fn the_line_with_what_the_app_knows() {
        let lost = LidarView { state: "lost", line: "!lidar unplugged: no scan for 3 s".into(), ..LidarView::default() };
        let v = lidar_view(Some(lost.clone()), Some("!lidar: not plugged in".into())).unwrap();
        assert_eq!(v.line, "!lidar unplugged: no scan for 3 s; lidar: not plugged in");
        assert_eq!(lidar_view(Some(lost.clone()), None).unwrap(), lost);
        assert!(lidar_view(None, None).is_none());
    }
}
