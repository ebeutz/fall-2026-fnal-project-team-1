//! The robocar.toml packed into the APK must parse: an error there would put the car on its
//! defaults on every phone.

#[test]
fn shipped_config_parses() {
    let text = include_str!("../../../config/robocar.toml");
    let cfg = robocar_core::config::Config::from_toml(text).expect("config/robocar.toml");
    // The one deliberate change from the defaults: phones report a fix about once a second.
    assert_eq!(cfg.navigator.fix_timeout, 3.0);
    assert_eq!(cfg.safety.blind_speed, 0.0);
}
