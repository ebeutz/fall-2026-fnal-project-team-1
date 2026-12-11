//! The `[simulator]` table of robocar.toml.

use crate::models::{CarModel, GnssModel};
use serde::{Deserialize, Serialize};

/// The simulator's settings. Every key is optional.
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct SimConfig {
    /// Simulate from the start (no real VESC must be connected). The screen's and the
    /// website's button turn it on and off either way.
    pub enabled: bool,
    /// The simulated GPS's error, m (about the 68 % radius of a phone's fixes in the open,
    /// a slowly wandering bias and noise on each fix; 0: perfect fixes).
    pub gps_noise: f64,
    /// Where the simulated car starts (degrees), both or neither. Without them: at the
    /// route chosen when turning it on, else at the phone's last GPS fix.
    pub start_lat: Option<f64>,
    pub start_lon: Option<f64>,
    /// Which way it faces there (degrees clockwise from north). Without it: the compass's
    /// heading, else north.
    pub start_heading: Option<f64>,
    /// The simulated car: its speed loop's lag (s), its strongest acceleration (m/s²) and
    /// its wheelbase (m).
    pub speed_lag: f64,
    pub max_accel: f64,
    pub wheelbase: f64,
    /// The phone's real camera stays on and what it sees goes to the car (a person in front
    /// of the phone stops the simulated car), with the virtual obstacles added. false: the
    /// virtual obstacles alone, as a camera that sees perfectly well (no camera needed).
    pub real_camera: bool,
    /// A simulated LD06 lidar on the simulated car, mounted where `[lidar]` says (the
    /// website's Simulator section turns it on and off).
    pub lidar: bool,
}

impl Default for SimConfig {
    fn default() -> Self {
        let car = CarModel::default();
        SimConfig {
            enabled: false,
            gps_noise: 3.0,
            start_lat: None,
            start_lon: None,
            start_heading: None,
            speed_lag: car.speed_tau,
            max_accel: car.accel_max,
            wheelbase: car.wheelbase,
            real_camera: true,
            lidar: false,
        }
    }
}

impl SimConfig {
    /// Read the `[simulator]` table: values that make no sense are the defaults, each with
    /// an error naming the key (for the screen). A table that does not parse is the
    /// defaults, with its error.
    pub fn from_table(table: &toml::Table) -> (SimConfig, Vec<String>) {
        if let Some((key, _)) = table.iter().find(|(_, v)| matches!(v, toml::Value::Float(f) if f.is_nan())) {
            let mut c = table.clone();
            c.remove(key);
            let (cfg, mut errors) = SimConfig::from_table(&c);
            errors.insert(0, format!("robocar.toml [simulator] {key}: nan is not a number"));
            return (cfg, errors);
        }
        match table.clone().try_into::<SimConfig>() {
            Ok(c) => c.checked(),
            Err(e) => {
                let alone = |k: &String, v: &toml::Value| toml::Table::from_iter([(k.clone(), v.clone())]).try_into::<SimConfig>().is_err();
                let msg = match table.iter().find(|(k, v)| alone(k, v)) {
                    Some((key, _)) if !e.message().contains(key.as_str()) => format!("robocar.toml [simulator] {key}: {}", e.message()),
                    _ => format!("robocar.toml [simulator]: {}", e.message()),
                };
                (SimConfig::default(), vec![msg])
            }
        }
    }

    /// The settings with every value that makes no sense replaced by its default, and the
    /// complaints.
    pub fn checked(&self) -> (SimConfig, Vec<String>) {
        let d = SimConfig::default();
        let mut c = self.clone();
        let mut errors = Vec::new();
        let mut fix = |name: &str, value: &mut f64, ok: fn(f64) -> bool, default: f64, range: &str| {
            if !ok(*value) {
                errors.push(format!("robocar.toml [simulator] {name} = {value} makes no sense ({range}): using {default}"));
                *value = default;
            }
        };
        fix("gps_noise", &mut c.gps_noise, |v| (0.0..=100.0).contains(&v), d.gps_noise, "0 to 100 m");
        fix("speed_lag", &mut c.speed_lag, |v| v > 0.0 && v <= 5.0, d.speed_lag, "more than 0, at most 5 s");
        fix("max_accel", &mut c.max_accel, |v| (0.1..=50.0).contains(&v), d.max_accel, "0.1 to 50 m/s²");
        fix("wheelbase", &mut c.wheelbase, |v| (0.05..=5.0).contains(&v), d.wheelbase, "0.05 to 5 m");
        if let Some(h) = c.start_heading.filter(|h| !h.is_finite()) {
            errors.push(format!("robocar.toml [simulator] start_heading = {h} makes no sense: not used"));
            c.start_heading = None;
        }
        match (c.start_lat, c.start_lon) {
            (None, None) => {}
            (Some(lat), Some(lon)) if (-90.0..=90.0).contains(&lat) && (-180.0..=180.0).contains(&lon) => {}
            (lat, lon) => {
                errors.push(format!("robocar.toml [simulator] start_lat = {lat:?}, start_lon = {lon:?}: give both, in degrees (not used)"));
                (c.start_lat, c.start_lon) = (None, None);
            }
        }
        (c, errors)
    }

    /// The configured start (lat, lon), if any.
    pub fn start(&self) -> Option<(f64, f64)> {
        self.start_lat.zip(self.start_lon)
    }

    /// The simulated car.
    pub fn car(&self) -> CarModel {
        CarModel { speed_tau: self.speed_lag, accel_max: self.max_accel, wheelbase: self.wheelbase, ..CarModel::default() }
    }

    /// The simulated GPS: a phone's receiver in the open (once a second, late, a wandering
    /// bias and noise), scaled to `gps_noise`; no multipath jumps.
    pub fn gnss(&self) -> GnssModel {
        let phone = GnssModel::phone();
        let k = self.gps_noise / phone.white_sigma.hypot(phone.bias_sigma);
        if self.gps_noise == 0.0 {
            return GnssModel { rate_hz: 1.0, latency: 0.3, ..GnssModel::perfect() };
        }
        GnssModel { white_sigma: phone.white_sigma * k, bias_sigma: phone.bias_sigma * k, multipath: 0.0, ..phone }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn read(text: &str) -> (SimConfig, Vec<String>) {
        let t: toml::Table = text.parse().unwrap();
        SimConfig::from_table(&t)
    }

    #[test]
    fn defaults_and_a_full_table() {
        assert_eq!(read(""), (SimConfig::default(), vec![]));
        let (c, e) = read("enabled = true\ngps_noise = 1.5\nstart_lat = 32.88\nstart_lon = -117.23\nstart_heading = 90\nspeed_lag = 0.3\nmax_accel = 2.0\nwheelbase = 0.4\nreal_camera = false\n");
        assert!(e.is_empty(), "{e:?}");
        assert!(c.enabled && !c.real_camera);
        assert_eq!(c.start(), Some((32.88, -117.23)));
        assert_eq!(c.start_heading, Some(90.0));
        assert_eq!((c.car().speed_tau, c.car().accel_max, c.car().wheelbase), (0.3, 2.0, 0.4));
        let g = c.gnss();
        assert!((g.white_sigma.hypot(g.bias_sigma) - 1.5).abs() < 1e-9 && g.multipath == 0.0 && g.rate_hz == 1.0);
        let g = read("gps_noise = 0").0.gnss();
        assert_eq!((g.white_sigma, g.bias_sigma), (0.0, 0.0));
    }

    /// config/robocar.toml's [simulator] is the defaults, and documents every key (the start
    /// ones commented out).
    #[test]
    fn the_shipped_table_is_the_defaults() {
        let doc: toml::Table = include_str!("../../../config/robocar.toml").parse().unwrap();
        let t = doc["simulator"].as_table().unwrap();
        assert_eq!(SimConfig::from_table(t), (SimConfig::default(), vec![]));
        let text = include_str!("../../../config/robocar.toml");
        let section = &text[text.find("[simulator]").unwrap()..];
        for key in ["enabled", "gps_noise", "start_lat", "start_lon", "start_heading", "speed_lag", "max_accel", "wheelbase", "real_camera", "lidar"] {
            assert!(section.contains(&format!("{key} = ")), "{key}");
        }
    }

    #[test]
    fn nonsense_is_the_default_with_an_error() {
        for (text, key) in [
            ("gps_noise = -1", "gps_noise"),
            ("gps_noise = inf", "gps_noise"),
            ("gps_noise = nan", "gps_noise"),
            ("gps_noise = 1e9", "gps_noise"),
            ("speed_lag = 0", "speed_lag"),
            ("speed_lag = -inf", "speed_lag"),
            ("max_accel = 0", "max_accel"),
            ("max_accel = nan", "max_accel"),
            ("wheelbase = -0.33", "wheelbase"),
            ("wheelbase = 1e300", "wheelbase"),
            ("start_heading = inf", "start_heading"),
            ("start_heading = nan", "start_heading"),
            ("start_lat = 32.88", "start_lat"),
            ("start_lon = 10.0", "start_lon"),
            ("start_lat = 91.0\nstart_lon = 0.0", "start_lat"),
            ("start_lat = 0.0\nstart_lon = -181.0", "start_lat"),
            ("start_lat = nan\nstart_lon = 0.0", "start_lat"),
            ("gps_noise = \"3 m\"", "gps_noise"),
            ("enabled = \"yes\"", "enabled"),
            ("real_camera = 1", "real_camera"),
            ("start_lat = [1, 2]", "start_lat"),
            ("unknown_key = 1", "unknown_key"),
        ] {
            let (c, e) = read(text);
            assert!(!e.is_empty() && e.iter().all(|e| e.starts_with("robocar.toml [simulator]")), "{text}: {e:?}");
            assert!(e[0].contains(key), "{text}: {}", e[0]);
            // Whatever was wrong, the result is usable.
            let (again, more) = c.checked();
            assert!(more.is_empty() && again == c, "{text}: {more:?}");
            assert!(c.gps_noise.is_finite() && c.speed_lag > 0.0 && c.max_accel > 0.0 && c.wheelbase > 0.0, "{text}");
            assert!(c.start().is_none() && c.start_heading.is_none_or(f64::is_finite), "{text}");
        }
        // Several wrong at once: each said.
        let (c, e) = read("gps_noise = -1\nwheelbase = 0\nenabled = true");
        assert_eq!(e.len(), 2, "{e:?}");
        assert!(c.enabled);
    }
}
