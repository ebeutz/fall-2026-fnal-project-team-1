//! The robocar.toml packed into the APK must parse: an error there would put the car on its
//! defaults on every phone. (That it is the defaults and names every key is
//! `config_matrix.rs`; that every table names every field of its struct is `docs.rs`.)

#[test]
fn shipped_config_parses() {
    let text = include_str!("../../../config/robocar.toml");
    let cfg = robocar_core::config::Config::from_toml(text).expect("config/robocar.toml");
    // Phones report a fix about once a second: 3 s rides out one late fix (the default
    // too, as every shipped value is).
    assert_eq!(cfg.navigator.fix_timeout, 3.0);
    assert_eq!(cfg.navigator.fix_timeout, robocar_core::config::NavConfig::default().fix_timeout);
    // No camera, no driving.
    assert_eq!(cfg.safety.blind_speed, 0.0);
}
