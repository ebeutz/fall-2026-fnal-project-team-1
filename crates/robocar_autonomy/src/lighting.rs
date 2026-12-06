//! Day, dusk, night or too dark, for how fast the car may drive by what its camera sees.
//!
//! The camera's own view decides: its auto exposure sets the exposure time and the
//! sensitivity (ISO) to bring the picture to a normal brightness, so the scene's light is
//! about `brightness / (exposure × ISO)`. In daylight that is a few hundred (in these
//! units: brightness 0..1, seconds, ISO/100), at dusk a few, at night below one, and when
//! the exposure and the ISO run out the picture itself gets dark. The phone's ambient light
//! sensor faces the other way (the sky, or the car's roof): it is used only when the
//! camera says nothing.
//!
//! A class changes only after the new one has held for `DWELL` seconds and beyond a margin
//! (hysteresis), so a passing shadow or a street lamp does not flip it back and forth.

/// The light classes, darkest last.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Light {
    Day,
    Dusk,
    Night,
    /// Too dark for the camera's detections to be trusted.
    TooDark,
}

impl Light {
    pub fn name(self) -> &'static str {
        match self {
            Light::Day => "day",
            Light::Dusk => "dusk",
            Light::Night => "night",
            Light::TooDark => "too dark",
        }
    }
}

/// log10 of the scene light at the boundaries Day/Dusk, Dusk/Night, Night/TooDark.
const BOUNDS: [f64; 3] = [1.5, 0.3, -1.0];
/// How far past a boundary (in log10) the light must go to change the class.
const MARGIN: f64 = 0.2;
/// How long a new class must hold before it is taken, s.
pub const DWELL: f64 = 3.0;
/// Without news for this long the class is not known, s.
pub const STALE: f64 = 5.0;

/// The scene's light (log10) from the camera: brightness 0..1, exposure in ms, ISO.
pub fn scene_light(brightness: f64, exposure_ms: f64, iso: f64) -> Option<f64> {
    if !(brightness > 0.0 && exposure_ms > 0.0 && iso > 0.0) {
        return None;
    }
    Some((brightness / (exposure_ms / 1000.0 * iso / 100.0)).log10())
}

/// The scene light (log10, camera units) an ambient reading in lux stands for, roughly:
/// daylight (10 000 lux) is a scene light of 2.5, a lit street at night (10 lux) -0.5.
pub fn light_from_lux(lux: f64) -> Option<f64> {
    (lux > 0.0).then(|| lux.log10() - 1.5)
}

fn class_of(level: f64, current: Light) -> Light {
    let classes = [Light::Day, Light::Dusk, Light::Night, Light::TooDark];
    let i = classes.iter().position(|c| *c == current).unwrap_or(0);
    // Stay unless the level is MARGIN past one of the current class's boundaries.
    let upper = if i == 0 { f64::INFINITY } else { BOUNDS[i - 1] + MARGIN };
    let lower = if i == 3 { f64::NEG_INFINITY } else { BOUNDS[i] - MARGIN };
    if level <= upper && level >= lower {
        return current;
    }
    band(level)
}

/// The class of a light level, without hysteresis.
fn band(level: f64) -> Light {
    let classes = [Light::Day, Light::Dusk, Light::Night, Light::TooDark];
    classes[BOUNDS.iter().filter(|b| level < **b).count()]
}

#[derive(Clone, Debug)]
pub struct LightWatch {
    class: Light,
    candidate: Option<(Light, f64)>,
    at: Option<f64>,
    level: Option<f64>,
    torch: bool,
}

impl Default for LightWatch {
    fn default() -> Self {
        LightWatch { class: Light::Day, candidate: None, at: None, level: None, torch: false }
    }
}

impl LightWatch {
    /// A reading at `t`; returns the new class when it changed.
    pub fn update(&mut self, t: f64, brightness: Option<f64>, exposure_ms: Option<f64>, iso: Option<f64>, lux: Option<f64>, torch: bool) -> Option<Light> {
        let camera = match (brightness, exposure_ms, iso) {
            (Some(b), Some(e), Some(i)) => scene_light(b, e, i),
            _ => None,
        };
        let level = camera.or_else(|| lux.and_then(light_from_lux))?;
        // The first reading (or the first after a silence) is taken as it is.
        let first = self.at.is_none_or(|a| t - a >= STALE);
        self.at = Some(t);
        self.level = Some(level);
        self.torch = torch;
        // Taken as it is: without the hysteresis of a class that is no longer known (the
        // first reading of 1.4, dusk, was day because day is where a watch starts).
        let next = if first { band(level) } else { class_of(level, self.class) };
        if first {
            self.candidate = None;
            let changed = next != self.class;
            self.class = next;
            return changed.then_some(next);
        }
        if next == self.class {
            self.candidate = None;
            return None;
        }
        match self.candidate {
            Some((c, since)) if c == next => {
                if t - since >= DWELL {
                    self.class = next;
                    self.candidate = None;
                    return Some(next);
                }
            }
            _ => self.candidate = Some((next, t)),
        }
        None
    }

    /// The class at `t`, None when nothing was heard for `STALE` s.
    pub fn class(&self, t: f64) -> Option<Light> {
        self.at.filter(|a| t - a < STALE).map(|_| self.class)
    }

    pub fn torch(&self) -> bool {
        self.torch
    }

    pub fn level(&self) -> Option<f64> {
        self.level
    }
}

/// The highest speed (m/s) at which the picture smears by at most `blur_px` pixels for an
/// object `distance` m away, crossing the view, during an exposure of `exposure_ms`, with a
/// camera of `focal_px` (pixels per radian: about 500 for 640 pixels over 65°).
pub fn blur_speed(blur_px: f64, distance: f64, exposure_ms: f64, focal_px: f64) -> f64 {
    if !(exposure_ms > 0.0 && focal_px > 0.0) {
        return f64::INFINITY;
    }
    blur_px * distance / (exposure_ms / 1000.0 * focal_px)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scene_light_of_day_dusk_and_night() {
        let day = scene_light(0.45, 2.0, 100.0).unwrap();
        let dusk = scene_light(0.45, 20.0, 400.0).unwrap();
        let night = scene_light(0.3, 33.0, 1600.0).unwrap();
        let dark = scene_light(0.1, 66.0, 3200.0).unwrap();
        assert_eq!(class_of(day, Light::Day), Light::Day);
        assert_eq!(class_of(dusk, Light::Day), Light::Dusk);
        assert_eq!(class_of(night, Light::Day), Light::Night);
        assert_eq!(class_of(dark, Light::Day), Light::TooDark);
    }

    #[test]
    fn hysteresis_and_dwell() {
        let mut w = LightWatch::default();
        assert_eq!(w.class(0.0), None);
        // Daylight.
        assert_eq!(w.update(0.0, Some(0.45), Some(2.0), Some(100.0), None, false), None);
        assert_eq!(w.class(0.0), Some(Light::Day));
        // A shadow for 1 s: no change.
        for k in 1..10 {
            assert_eq!(w.update(k as f64 * 0.1, Some(0.45), Some(30.0), Some(400.0), None, false), None);
        }
        assert_eq!(w.update(1.0, Some(0.45), Some(2.0), Some(100.0), None, false), None);
        // Dusk for 3 s: taken once.
        let mut changes = Vec::new();
        for k in 0..50 {
            changes.extend(w.update(2.0 + k as f64 * 0.1, Some(0.45), Some(20.0), Some(400.0), None, false));
        }
        assert_eq!(changes, vec![Light::Dusk]);
        // Hovering just above the boundary does not go back to day.
        let just_above = 10f64.powf(BOUNDS[0] + 0.1);
        for k in 0..50 {
            assert_eq!(w.update(7.0 + k as f64 * 0.1, Some(just_above * 0.002), Some(2.0), Some(100.0), None, false), None);
        }
        // Stale.
        assert_eq!(w.class(20.0), None);
    }

    #[test]
    fn the_ambient_sensor_only_when_the_camera_says_nothing() {
        let mut w = LightWatch::default();
        let mut got = Vec::new();
        for k in 0..50 {
            got.extend(w.update(k as f64 * 0.1, None, None, None, Some(20.0), false));
        }
        assert_eq!(got, vec![Light::Night]);
        // The camera sees daylight although the sensor faces a dark roof.
        let mut got = Vec::new();
        for k in 0..50 {
            got.extend(w.update(5.0 + k as f64 * 0.1, Some(0.45), Some(2.0), Some(100.0), Some(20.0), false));
        }
        assert_eq!(got, vec![Light::Day]);
    }

    #[test]
    fn blur_limits_the_speed() {
        // 4 px at 4 m with 33 ms and 500 px/rad: about 1 m/s.
        assert!((blur_speed(4.0, 4.0, 33.0, 500.0) - 0.97).abs() < 0.01);
        assert!(blur_speed(4.0, 4.0, 2.0, 500.0) > 10.0);
    }

    /// The first reading, and the first after a silence, is the class its level is in: a
    /// dusk of 10^1.4 was taken for day (the watch starts at day, and 1.4 is within day's
    /// margin), and after night and a silence a dusk of 10^0.4 stayed night.
    #[test]
    fn the_first_reading_is_taken_as_it_is() {
        let mut w = LightWatch::default();
        assert_eq!(w.update(0.0, None, None, None, Some(10f64.powf(1.4 + 1.5)), false), Some(Light::Dusk));
        w.update(1.0, None, None, None, Some(10f64.powf(-0.5 + 1.5)), false);
        w.update(1.0 + DWELL, None, None, None, Some(10f64.powf(-0.5 + 1.5)), false);
        assert_eq!(w.class(1.0 + DWELL), Some(Light::Night));
        assert_eq!(w.update(20.0, None, None, None, Some(10f64.powf(0.4 + 1.5)), false), Some(Light::Dusk));
    }
}
