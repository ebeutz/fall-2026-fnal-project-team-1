//! The `[audio]` table of the robocar.toml packed into the APK must parse.

#[test]
fn shipped_audio_table_parses() {
    let cfg = robocar_audio::AudioConfig::from_toml(include_str!("../../../config/robocar.toml"))
        .expect("[audio]");
    assert_eq!(cfg.listen, "0.0.0.0:8000");
}
