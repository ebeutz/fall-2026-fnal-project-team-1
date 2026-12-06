//! The `[audio]` table of the robocar.toml packed into the APK must parse, say what the code
//! does by default, and every mistake in it must be reported (the app shows it on the
//! screen and runs the table on its defaults).

use robocar_audio::AudioConfig;

const SHIPPED: &str = include_str!("../../../config/robocar.toml");

/// The field names of a struct, from its pretty `Debug` output (`{:#?}`: one field a line,
/// four spaces in).
fn debug_fields(pretty: &str) -> Vec<String> {
    pretty
        .lines()
        .filter_map(|l| l.strip_prefix("    "))
        .filter(|l| !l.starts_with(' '))
        .filter_map(|l| l.split_once(':'))
        .map(|(k, _)| k.to_string())
        .filter(|k| k.chars().all(|c| c.is_ascii_alphanumeric() || c == '_'))
        .collect()
}

fn shipped_audio_table() -> toml::Table {
    let doc: toml::Table = SHIPPED.parse().unwrap();
    doc["audio"].as_table().unwrap().clone()
}

fn with(key: &str, value: &str) -> String {
    format!("[audio]\n{key} = {value}\n")
}

#[test]
fn shipped_audio_table_parses() {
    let cfg = AudioConfig::from_toml(SHIPPED).expect("[audio]");
    assert_eq!(cfg.listen, "0.0.0.0:8000");
}

/// The README: "every key documented there; the defaults in the code are the same values".
#[test]
fn shipped_audio_table_is_the_defaults_and_names_every_key() {
    assert_eq!(AudioConfig::from_toml(SHIPPED).unwrap(), AudioConfig::default());
    let mut fields = debug_fields(&format!("{:#?}", AudioConfig::default()));
    fields.sort();
    let mut keys: Vec<String> = shipped_audio_table().keys().cloned().collect();
    keys.sort();
    assert_eq!(keys, fields, "config/robocar.toml [audio] and AudioConfig differ");
    // Read through the whole file or its table alone, missing table or empty file.
    assert_eq!(AudioConfig::from_toml("").unwrap(), AudioConfig::default());
    assert_eq!(AudioConfig::from_toml("[vesc]\n[camera]\nwidth = 1").unwrap(), AudioConfig::default());
    assert_eq!(AudioConfig::from_toml("[audio]\n").unwrap(), AudioConfig::default());
}

#[test]
fn every_audio_key_with_the_wrong_type_is_an_error_naming_the_table() {
    let wrong: [(&str, &[&str]); 7] = [
        ("volume", &["\"loud\"", "true", "[0.5]", "{ v = 1 }"]),
        ("auto_music", &["\"yes\"", "1", "1.0"]),
        ("announcements", &["\"on\"", "0"]),
        ("announce_detections", &["\"true\"", "[]"]),
        ("voice", &["1", "true", "[\"en\"]"]),
        ("speech_rate", &["\"fast\"", "165.0", "-1", "4294967296", "true"]),
        ("listen", &["8000", "true", "[\"0.0.0.0\", 8000]"]),
    ];
    let shipped = shipped_audio_table();
    for (key, values) in wrong {
        assert!(shipped.contains_key(key), "{key} is not in the shipped file");
        for v in values {
            let e = AudioConfig::from_toml(&with(key, v)).expect_err(&format!("{key} = {v}"));
            assert!(e.contains("[audio]"), "{key} = {v}: {e}");
        }
    }
    // Integers are taken for volume (`volume = 1`).
    assert_eq!(AudioConfig::from_toml(&with("volume", "1")).unwrap().volume, 1.0);
    assert_eq!(AudioConfig::from_toml(&with("volume", "0")).unwrap().volume, 0.0);
}

#[test]
fn unknown_keys_and_broken_files_are_errors_naming_what_is_wrong() {
    for (text, names) in [
        ("[audio]\nvolumee = 0.5", "volumee"),
        ("[audio]\nmusic_dir = \"/sdcard\"", "music_dir"),
        ("[audio]\nroutes_dir = \"/sdcard\"", "routes_dir"),
        ("[audio]\nalsa_card = \"USB\"", "alsa_card"),
        ("[audio]\nVolume = 0.5", "Volume"),
        ("[audio.extra]\nx = 1", "extra"),
    ] {
        let e = AudioConfig::from_toml(text).expect_err(text);
        assert!(e.contains(names), "{text}: {e}");
    }
    for broken in ["[audio\n", "audio = 3", "[audio]\nvolume = ", "[audio]\nvolume = 0.5\nvolume = 0.6", "[audio]\n[audio]", "\u{0}"] {
        assert!(AudioConfig::from_toml(broken).is_err(), "{broken:?}");
    }
}

#[test]
fn numbers_out_of_range() {
    // The volume is a fraction; 60 (meant as percent), negative and NaN are reported.
    for bad in ["60", "1.01", "-0.1", "nan", "inf", "-inf", "1e308"] {
        let e = AudioConfig::from_toml(&with("volume", bad)).expect_err(bad);
        assert!(e.contains("volume"), "{bad}: {e}");
    }
    for ok in ["0.0", "-0.0", "1.0", "0.25"] {
        AudioConfig::from_toml(&with("volume", ok)).unwrap_or_else(|e| panic!("{ok}: {e}"));
    }
    // The speech rate is held to what the engines take (80..400 words a minute).
    for (rate, used) in [("0", 80), ("79", 80), ("165", 165), ("400", 400), ("4294967295", 400)] {
        assert_eq!(AudioConfig::from_toml(&with("speech_rate", rate)).unwrap().voice().rate, used, "{rate}");
    }
    // The voice and the address are free text; a bad address is reported when the website
    // cannot open it (see below), an empty voice is the engine's default language.
    assert_eq!(AudioConfig::from_toml(&with("voice", "\"\"")).unwrap().voice().voice, "");
    assert_eq!(AudioConfig::from_toml(&with("voice", "\"de-DE\"")).unwrap().voice().voice, "de-DE");
}

/// A `listen` the phone cannot open is an error from `web::serve` (shown on the screen),
/// not a panic and not a hang.
#[test]
fn a_bad_listen_address_is_an_error_from_the_website() {
    use robocar_audio::web::{self, App};
    use std::sync::Arc;
    struct NoCar;
    impl robocar_core::drive::Drive for NoCar {
        fn snapshot(&self) -> robocar_core::drive::DriveSnapshot {
            Default::default()
        }
        fn command(&self, _: &str) -> Result<(), String> {
            Ok(())
        }
        fn set_estop(&self, _: bool) -> Result<(), String> {
            Ok(())
        }
        fn recalibrate_camera(&self) -> Result<(), String> {
            Ok(())
        }
    }
    let busy = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let busy_addr = busy.local_addr().unwrap().to_string();
    for listen in ["", "not an address", "0.0.0.0", "0.0.0.0:99999", "999.1.1.1:8000", busy_addr.as_str()] {
        let dir = std::env::temp_dir().join(format!("robocar-listen-{}", std::process::id()));
        let audio = Arc::new(robocar_audio::Audio::new(None, dir.clone(), Default::default(), 0.5, true, true, Box::new(robocar_audio::Espeak), dir.join("tmp")));
        let app = App { audio, drive: Arc::new(NoCar), routes_dir: dir, estop_taps: Default::default(), results: Default::default() };
        let (tx, rx) = std::sync::mpsc::channel();
        let l = listen.to_string();
        std::thread::spawn(move || {
            let _ = tx.send(web::serve(app, &l, 1).map_err(|e| e.to_string()));
        });
        let r = rx.recv_timeout(std::time::Duration::from_secs(10)).unwrap_or_else(|_| panic!("{listen:?}: serve did not return"));
        assert!(r.is_err(), "{listen:?}");
    }
}
