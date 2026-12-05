//! The `[detector]` table of the robocar.toml packed into the APK must parse.

use robocar_vision::{Accelerator, DetectorConfig};

#[test]
fn shipped_detector_table_parses_to_the_defaults() {
    let doc: toml::Table = include_str!("../../../config/robocar.toml").parse().unwrap();
    let cfg: DetectorConfig = doc["detector"].clone().try_into().expect("[detector]");
    assert_eq!(cfg.accelerator, Accelerator::Auto);
    assert_eq!(cfg, DetectorConfig::default());
}
