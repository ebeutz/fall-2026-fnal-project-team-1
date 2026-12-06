//! What the car keeps across restarts (TEST-NAV): the compass's calibration and the
//! steering's trim, in files of the data directory that may be anything by the time they
//! are read (a crash while writing, a full disk, a person's editor), and what the screen
//! shows from readings that are not numbers.

use robocar_core::car::{Car, Dirs};
use robocar_core::config::Config;
use robocar_core::drive::Drive;
use robocar_core::msgs::Fix;
use robocar_core::platform::Silent;
use std::sync::Arc;
use std::time::{Duration, Instant};

fn car_with(files: &[(&str, &[u8])]) -> (Arc<Car>, tempfile::TempDir) {
    let dir = tempfile::tempdir().unwrap();
    let data = dir.path().join("data");
    std::fs::create_dir_all(&data).unwrap();
    for (name, content) in files {
        std::fs::write(data.join(name), content).unwrap();
    }
    let car = Car::start(Config::default(), Dirs { routes: dir.path().to_path_buf(), data }, Arc::new(Silent));
    (car, dir)
}

/// Situation: compass.txt holding anything: nothing, too few or too many numbers, numbers
/// that are not (NaN, inf, 1e999), a truncated write, binary noise, two megabytes.
/// Expected: no calibration from any of them (the compass asks for a circle); three
/// finite numbers are one, as written.
#[test]
fn a_compass_file_that_is_not_three_numbers_is_no_calibration() {
    let huge = "1.0 ".repeat(500_000);
    let noise: Vec<u8> = (0..100_000u32).map(|k| (k.wrapping_mul(2_654_435_761) >> 24) as u8).collect();
    let bad: [&[u8]; 11] = [b"", b"\n", b"1.5 -2", b"1.5 -2 3 4", b"NaN 1 2", b"1 inf 2", b"1 2 1e999", b"1.5 -2 3", b"1.5 -2 3x", huge.as_bytes(), &noise];
    for (k, content) in bad.iter().enumerate() {
        let (car, _dir) = car_with(&[("compass.txt", content)]);
        let o = car.compass_offset();
        // "1.5 -2 3" (index 7) is three numbers: it is a calibration.
        if k == 7 {
            assert_eq!(o, Some([1.5, -2.0, 3.0]));
        } else {
            assert_eq!(o, None, "{:?}", String::from_utf8_lossy(&content[..content.len().min(40)]));
        }
        car.shutdown();
    }
}

/// Situation: steering.txt holding anything, or a trim and gain far beyond what can be
/// learnt (a person's edit).
/// Expected: no trim from what is not two finite numbers with a positive gain (the screen
/// says "learning"); one beyond the bounds is taken at the bound (5.7°, gain 0.6-1.3), not
/// as written; the screen never shows a number that is not one.
#[test]
fn a_steering_file_that_is_not_a_trim_is_not_used() {
    let noise: Vec<u8> = (0..50_000u32).map(|k| (k.wrapping_mul(2_246_822_519) >> 24) as u8).collect();
    let cases: [(&[u8], &str); 10] = [
        (b"", "steering trim +0.0°, learning (0%)"),
        (b"0.03", "steering trim +0.0°, learning (0%)"),
        (b"0.03 0.9 7", "steering trim +0.0°, learning (0%)"),
        (b"NaN 1", "steering trim +0.0°, learning (0%)"),
        (b"0.03 0", "steering trim +0.0°, learning (0%)"),
        (b"0.03 inf", "steering trim +0.0°, learning (0%)"),
        (&noise, "steering trim +0.0°, learning (0%)"),
        (b"0.0314 0.9\n", "steering trim +1.8°, learnt, gain 0.90"),
        (b"1e300 1e300", "steering trim +5.7°, learnt, gain 1.30"),
        (b"-3 0.001", "steering trim -5.7°, learnt, gain 0.60"),
    ];
    for (content, expect) in cases {
        let (car, _dir) = car_with(&[("steering.txt", content)]);
        std::thread::sleep(Duration::from_millis(250));
        let s = car.snapshot().steering;
        assert!(s.starts_with(expect), "{:?}: {s}", String::from_utf8_lossy(&content[..content.len().min(40)]));
        assert!(car.screen_lines().iter().all(|l| !l.contains("NaN") && !l.contains("inf")), "{:?}", car.screen_lines());
        car.shutdown();
    }
}

/// Situation: a position that is not one (NaN, out of range, 0,0) from the GNSS.
/// Expected: the screen does not show it ("GPS NaN, NaN" before): it says there is no fix,
/// as the navigator, which ignores it, has none; a good fix after it is shown.
#[test]
fn the_screen_shows_no_position_that_is_not_one() {
    let (car, _dir) = car_with(&[]);
    for (lat, lon) in [(f64::NAN, f64::NAN), (f64::NAN, -117.2), (91.0, 0.0), (0.0, 0.0), (32.88, f64::INFINITY)] {
        let mut f = Fix::new(Instant::now(), lat, lon);
        f.accuracy = f64::NAN;
        car.on_fix(f);
        let lines = car.screen_lines();
        assert!(lines.iter().all(|l| !l.contains("NaN") && !l.contains("inf")), "{lat}, {lon}: {lines:?}");
        assert!(lines.iter().any(|l| l == "GPS: no fix"), "{lat}, {lon}: {lines:?}");
    }
    let mut f = Fix::new(Instant::now(), 32.8801, -117.234);
    f.accuracy = 3.0;
    car.on_fix(f);
    assert!(car.screen_lines().iter().any(|l| l == "GPS 32.880100, -117.234000 ±3 m"), "{:?}", car.screen_lines());
    car.shutdown();
}
