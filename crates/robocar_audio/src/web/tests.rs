use super::*;
use crate::audio::Espeak;
use std::io::Write as _;
use std::net::TcpStream;

/// [`store_route`] without why it failed.
fn save_route(dir: &Path, name: Option<&str>, filename: Option<&str>, text: &str) -> Result<Route, DriveOutcome> {
    store_route(dir, name, filename, text).map_err(|(outcome, _)| outcome)
}

fn render_page(status: &Status, d: &DriveSnapshot, routes_dir: &Path, outcome: Option<Outcome>, drive_outcome: Option<DriveOutcome>) -> String {
    render_page_with(status, d, None, routes_dir, outcome, drive_outcome)
}

fn render_page_with(status: &Status, d: &DriveSnapshot, sim: Option<&SimSnapshot>, routes_dir: &Path, outcome: Option<Outcome>, drive_outcome: Option<DriveOutcome>) -> String {
    render_page_full(status, d, sim, routes_dir, outcome, drive_outcome, &Note::default(), &CameraFeed::default().page_html(Overlay::of(sim)))
}

#[test]
fn template_values_are_not_re_expanded() {
    let out = fill_template("a{{x}}b{{y}}c{{z}}", &[("x", "{{y}}"), ("y", "Y")]);
    assert_eq!(out, "a{{y}}bYc{{z}}");
}

/// The detections list says how sure each distance is and where it came from.
#[test]
fn the_seen_list_shows_each_distance_with_its_error() {
    use robocar_core::drive::SeenObject;
    use robocar_core::msgs::RangeMethod;
    let seen = vec![
        SeenObject { class: "person".into(), distance: 12.2, in_path: false, sigma: 3.1, method: RangeMethod::GroundRejected, ground: 4.1, ignored: false },
        SeenObject { class: "person".into(), distance: 2.1, in_path: true, sigma: 0.3, method: RangeMethod::Both, ground: f32::NAN, ignored: false },
    ];
    let d = DriveSnapshot { camera_online: true, seen, ..DriveSnapshot::default() };
    assert_eq!(
        seen_html(&d),
        "<ul><li>person 12 m ±3 (size, ground rejected: 4.1 m)</li><li>person 2.1 m ±0.3 (ground+size) <b class=\"warn\">in path</b></li></ul>"
    );
}

/// `[safety] people` and `cones` switched off: the Driving section says so first, and
/// the camera's list marks what the car does nothing about.
#[test]
fn what_is_off_for_people_and_cones_is_on_the_main_page() {
    use robocar_core::drive::SeenObject;
    let off = vec!["NOT stopping for people: only braking before contact".to_string(), "IGNORING traffic cones: the car drives into them".to_string()];
    let seen = vec![SeenObject { class: "traffic cone".into(), distance: 3.0, ignored: true, ..Default::default() }, SeenObject { class: "person".into(), distance: 4.0, in_path: true, ..Default::default() }];
    let d = DriveSnapshot { camera_online: true, seen, protections_off: off.clone(), ..DriveSnapshot::default() };
    let html = drive_status_html(&d, false);
    assert!(html.starts_with(&format!("<p class=\"warn\"><b>{}</b>", off[0])), "{html}");
    assert!(html.contains(&off[1]) && html.contains("href=\"/settings#t-safety\""), "{html}");
    assert_eq!(seen_html(&d), "<ul><li>traffic cone 3.0 m <span class=\"warn\">(ignored)</span></li><li>person 4.0 m <b class=\"warn\">in path</b></li></ul>");
    // As shipped: neither.
    let d = DriveSnapshot { camera_online: true, seen: vec![SeenObject { class: "traffic cone".into(), distance: 3.0, ..Default::default() }], ..DriveSnapshot::default() };
    assert!(!drive_status_html(&d, false).contains("people") && !seen_html(&d).contains("ignored"));
}

#[test]
fn escapes_markup() {
    assert_eq!(escape_html("<a href=\"x\">&'"), "&lt;a href=&quot;x&quot;&gt;&amp;&#39;");
}

#[test]
fn the_page_says_where_to_copy_music_and_routes_over_usb() {
    let phone = Path::new("/storage/emulated/0/Android/data/org.example.robocar/files/music");
    assert_eq!(usb_path(phone), "Android/data/org.example.robocar/files/music");
    assert_eq!(usb_path(Path::new("/tmp/stub/music")), "/tmp/stub/music");
    let (app, _drive, dir) = test_app("usb");
    let status = Status { music_dir: phone.to_path_buf(), ..app.audio.status() };
    let html = render_page(&status, &DriveSnapshot::default(), &dir, None, None);
    assert!(html.contains("<code>Android/data/org.example.robocar/files/music/</code> folder"));
    assert!(html.contains(&format!("<code>{}/</code> on the phone", dir.display())));
    assert!(!html.contains("{{"));
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn json_volume_accepts_numbers_and_numeric_strings() {
    assert_eq!(json_volume(Some(&json!(0.25))), Some(0.25));
    assert_eq!(json_volume(Some(&json!("1"))), Some(1.0));
    assert_eq!(json_volume(Some(&json!(true))), None);
    assert_eq!(json_volume(None), None);
}

#[test]
fn multipart_parts() {
    let body = b"--XyZ\r\nContent-Disposition: form-data; name=\"name\"\r\n\r\ncampus\r\n--XyZ\r\nContent-Disposition: form-data; name=\"file\"; filename=\"Campus run.kml\"\r\nContent-Type: application/vnd.google-earth.kml+xml\r\n\r\n<kml>\r\n</kml>\r\n--XyZ--\r\n";
    let parts = parse_multipart(body, "XyZ");
    assert_eq!(parts.len(), 2);
    assert_eq!(parts[0], Part { name: "name".into(), filename: None, data: b"campus".to_vec() });
    assert_eq!(parts[1].filename.as_deref(), Some("Campus run.kml"));
    assert_eq!(parts[1].data, b"<kml>\r\n</kml>");
    assert!(parse_multipart(b"garbage", "XyZ").is_empty());
}

#[test]
fn routes_are_saved_listed_and_drawn() {
    let dir = std::env::temp_dir().join(format!("robocar-web-test-{}", std::process::id()));
    let kml = "<kml><LineString><coordinates>-117.2340,32.8801 -117.2345,32.8805 -117.2350,32.8810</coordinates></LineString></kml>";
    let r = save_route(&dir, None, Some("Campus Run.kml"), kml).unwrap();
    assert_eq!(r.name, "Campus_Run");
    assert_eq!(save_route(&dir, Some("x"), None, "nonsense"), Err(DriveOutcome::RouteInvalid));
    save_route(&dir, Some("lab"), None, "32.88,-117.23\n32.881,-117.231").unwrap();
    assert_eq!(list_routes(&dir), vec!["Campus_Run".to_string(), "lab".to_string()]);
    let loaded = load_route(&dir, "Campus_Run").unwrap();
    assert_eq!(loaded.waypoints.len(), 3);
    let svg = route_svg(&loaded, Some(LatLon::new(32.8803, -117.2342)), 45.0);
    assert!(svg.starts_with("<svg") && svg.contains("polyline") && svg.contains("rotate(45)"));
    assert!(maps_link(&loaded).starts_with("https://www.google.com/maps/dir/32.880100,-117.234000/"));
    assert_eq!(delete_route(&dir, "lab"), DriveOutcome::RouteDeleted);
    assert_eq!(delete_route(&dir, "lab"), DriveOutcome::UnknownRoute);
    std::fs::remove_dir_all(&dir).unwrap();
}

/// The simulator's map with nothing, one point, nonsense and a lot.
#[test]
fn the_simulator_map_with_odd_data() {
    use robocar_core::drive::SimObject;
    let empty = SimSnapshot::default();
    let svg = sim_svg(&empty);
    assert!(svg.starts_with("<svg") && svg.ends_with("</svg>") && svg.contains("10 m across"));
    assert!(!svg.contains("NaN") && !svg.contains("inf"));
    let odd = SimSnapshot {
        active: true,
        car: Some((f64::NAN, 1.0, f64::INFINITY)),
        route: vec![(f64::NAN, 0.0), (1e300, -1e300), (0.0, 0.0), (0.0, 0.0)],
        trail: vec![(f64::INFINITY, 0.0)],
        fixes: vec![(5.0, 5.0)],
        obstacles: vec![SimObject { class: "<b>".into(), x: f64::NAN, y: 0.0, r: 0.2 }, SimObject { class: "person".into(), x: 3.0, y: 0.0, r: f64::INFINITY }],
        ..SimSnapshot::default()
    };
    let svg = sim_svg(&odd);
    assert!(!svg.contains("NaN") && !svg.contains("inf") && !svg.contains("<b>"), "{svg}");
    let many = SimSnapshot { car: Some((0.0, 0.0, 1.0)), trail: (0..5000).map(|i| (i as f64, (i as f64).sin())).collect(), ..SimSnapshot::default() };
    assert!(sim_svg(&many).contains("rotate(33)"));
    let page = simulator_html(&odd, &["<x>".to_string()]);
    assert!(page.contains("SIMULATING") && !page.contains("<x>"));
    let off = simulator_html(&SimSnapshot { available: true, ..SimSnapshot::default() }, &["loop".to_string()]);
    assert!(off.contains("value=\"on\"") && off.contains("the start of route loop"));
    let refused = simulator_html(&SimSnapshot::default(), &[]);
    assert!(!refused.contains("value=\"on\"") && refused.contains("Only without a VESC"));
    assert_eq!(sim_json(&odd)["car"]["x"], Value::Null);
    assert_eq!(sim_json(&odd)["route"].as_array().unwrap().len(), 3);
}

struct FakeDrive(Mutex<Vec<String>>);

impl Drive for FakeDrive {
    fn snapshot(&self) -> DriveSnapshot {
        DriveSnapshot { nav_online: true, ..Default::default() }
    }
    fn command(&self, cmd: &str) -> Result<(), String> {
        self.0.lock().unwrap().push(cmd.to_string());
        Ok(())
    }
    fn set_estop(&self, on: bool) -> Result<(), String> {
        self.0.lock().unwrap().push(format!("estop {on}"));
        Ok(())
    }
    fn recalibrate_camera(&self) -> Result<(), String> {
        self.0.lock().unwrap().push("recalibrate camera".into());
        Ok(())
    }
}

#[test]
fn drive_actions_become_commands() {
    let dir = std::env::temp_dir().join(format!("robocar-web-drive-{}", std::process::id()));
    save_route(&dir, Some("loop"), None, "32.88,-117.23\n32.881,-117.231").unwrap();
    let drive = Arc::new(FakeDrive(Mutex::new(Vec::new())));
    let audio = Arc::new(Audio::new(None, dir.clone(), Default::default(), 0.5, true, true, Box::new(Espeak), dir.join("tmp")));
    let app = App { audio, drive: drive.clone(), routes_dir: dir.clone(), estop_taps: Default::default(), results: Default::default(), camera: Default::default(), settings: Default::default() };
    assert_eq!(app.drive_action("start", Some("loop"), None, None), DriveOutcome::Sent);
    assert_eq!(app.drive_action("start", Some("nope"), None, None), DriveOutcome::UnknownRoute);
    assert_eq!(app.drive_action("estop", None, None, None), DriveOutcome::EStopOn);
    assert_eq!(app.drive_action("speed", None, Some("1.5"), None), DriveOutcome::Sent);
    assert_eq!(app.drive_action("speed", None, Some("99"), None), DriveOutcome::BadRequest);
    assert_eq!(app.drive_action("goto", None, None, Some("https://www.google.com/maps/@32.8801,-117.2340,18z")), DriveOutcome::Sent);
    assert_eq!(app.record_action("start", "my walk"), DriveOutcome::Sent);
    assert_eq!(app.drive_action("launch", None, None, None), DriveOutcome::BadRequest);
    assert_eq!(app.drive_action("recalibrate_camera", None, None, None), DriveOutcome::Recalibrating);
    assert_eq!(app.drive_action("calibrate_compass", None, None, None), DriveOutcome::Sent);
    assert_eq!(app.drive_action("reset_steering", None, None, None), DriveOutcome::Sent);
    assert_eq!(
        *drive.0.lock().unwrap(),
        vec![
            "start loop",
            "estop true",
            "speed 1.5",
            "goto 32.8801000,-117.2340000",
            "record my_walk",
            "recalibrate camera",
            "calibrate compass",
            "reset steering"
        ]
    );
    let html = render_page(&app.audio.status(), &app.drive.snapshot(), &dir, None, Some(DriveOutcome::Sent));
    assert!(html.contains("EMERGENCY STOP") && html.contains("<option value=\"loop\">loop</option>") && !html.contains("{{"));
    assert!(html.contains("recalibrate_camera") && html.contains("<b>Calibration</b>"));
    assert!(html.contains("calibrate_compass") && html.contains("reset_steering") && html.contains("Phone sensors"));
    std::fs::remove_dir_all(&dir).unwrap();
}

/// An App on a fake car, with its own empty routes folder.
fn test_app(tag: &str) -> (App, Arc<FakeDrive>, PathBuf) {
    let dir = std::env::temp_dir().join(format!("robocar-web-{tag}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let drive = Arc::new(FakeDrive(Mutex::new(Vec::new())));
    let audio = Arc::new(Audio::new(None, dir.clone(), Default::default(), 0.5, true, true, Box::new(Espeak), dir.join("tmp")));
    let app = App { audio, drive: drive.clone(), routes_dir: dir.clone(), estop_taps: Default::default(), results: Default::default(), camera: Default::default(), settings: Default::default() };
    (app, drive, dir)
}

#[test]
fn a_second_tap_does_not_release_the_emergency_stop() {
    let (app, drive, dir) = test_app("estop-taps");
    let t0 = Instant::now();
    let at = |ms: u64| t0 + Duration::from_millis(ms);
    let tap = |ms: u64, action: &str| app.drive_action_at(at(ms), action, None, None, None);
    // The page reloads with the release button under the same finger.
    assert_eq!(tap(0, "estop"), DriveOutcome::EStopOn);
    assert_eq!(tap(400, "release"), DriveOutcome::ReleaseTooSoon);
    // Hammering the button keeps the stop engaged, however long it goes on.
    for ms in [1_000, 2_500, 4_000, 5_500, 7_000] {
        assert_eq!(tap(ms, "release"), DriveOutcome::ReleaseTooSoon, "tap at {ms} ms");
    }
    assert_eq!(*drive.0.lock().unwrap(), vec!["estop true"]);
    // A deliberate release, after a pause, goes through.
    assert_eq!(tap(10_100, "release"), DriveOutcome::EStopOff);
    assert_eq!(*drive.0.lock().unwrap(), vec!["estop true", "estop false"]);
    // Stopping again re-arms the hold, also from a second phone's stale page.
    assert_eq!(tap(20_000, "estop"), DriveOutcome::EStopOn);
    assert_eq!(tap(21_000, "estop"), DriveOutcome::EStopOn);
    assert_eq!(tap(23_500, "release"), DriveOutcome::ReleaseTooSoon);
    assert_eq!(tap(26_600, "release"), DriveOutcome::EStopOff);
    // The engaged page says how to release, and the refusal is shown at the top.
    let engaged = DriveSnapshot { estop: true, ..Default::default() };
    let html = render_page(&app.audio.status(), &engaged, &dir, None, Some(DriveOutcome::ReleaseTooSoon));
    assert!(html.contains("EMERGENCY STOP ENGAGED") && html.contains("value=\"release\"") && html.contains("still engaged: wait 3 seconds"));
    assert_eq!(DriveOutcome::from_code("wait"), Some(DriveOutcome::ReleaseTooSoon));
    std::fs::remove_dir_all(&dir).unwrap();
}

/// A car whose release takes a while between being asked for and taking effect.
struct SlowRelease {
    estop: std::sync::atomic::AtomicBool,
    releasing: Mutex<Option<std::sync::mpsc::Sender<()>>>,
}

impl Drive for SlowRelease {
    fn snapshot(&self) -> DriveSnapshot {
        DriveSnapshot::default()
    }
    fn command(&self, _: &str) -> Result<(), String> {
        Ok(())
    }
    fn set_estop(&self, on: bool) -> Result<(), String> {
        if !on {
            if let Some(tx) = self.releasing.lock().unwrap().take() {
                tx.send(()).unwrap();
                thread::sleep(Duration::from_millis(300));
            }
        }
        self.estop.store(on, std::sync::atomic::Ordering::SeqCst);
        Ok(())
    }
    fn recalibrate_camera(&self) -> Result<(), String> {
        Ok(())
    }
}

/// Someone releases (3 s after the last tap, allowed) and at that moment someone else,
/// on another phone, taps the emergency stop. The stop must hold: it used to be undone
/// by the release whose check had passed just before it.
#[test]
fn an_emergency_stop_tapped_during_a_release_is_not_undone_by_it() {
    let (tx, rx) = std::sync::mpsc::channel();
    let car = Arc::new(SlowRelease { estop: true.into(), releasing: Mutex::new(Some(tx)) });
    let (plain, _, dir) = test_app("estop-race");
    let app = Arc::new(App { audio: plain.audio.clone(), drive: car.clone(), routes_dir: dir.clone(), estop_taps: Default::default(), results: Default::default(), camera: Default::default(), settings: Default::default() });
    let releasing = {
        let app = app.clone();
        thread::spawn(move || app.drive_action("release", None, None, None))
    };
    rx.recv().unwrap();
    assert_eq!(app.drive_action("estop", None, None, None), DriveOutcome::EStopOn);
    assert_eq!(releasing.join().unwrap(), DriveOutcome::EStopOff);
    assert!(car.estop.load(std::sync::atomic::Ordering::SeqCst), "the emergency stop was undone by a release that started before it");
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn host_names_a_rebinding_site_could_use_are_not_local() {
    for local in ["192.168.1.23:8000", "192.168.1.23", "[::1]:8000", "localhost", "LOCALHOST:8000", "car", "car:8000", "phone.local:8000", "pixel.lan", "x.home.arpa", "car.:8000"] {
        assert!(local_host(local), "{local}");
    }
    for public in ["evil.example", "evil.example:8000", "evil.example.:8000", "1.2.3.4.nip.io", "192.168.1.23.evil.com:8000", "local.evil.com", "evil.com:local"] {
        assert!(!local_host(public), "{public}");
    }
}

#[test]
fn drive_the_route_back_turns_the_route_around_and_drives_it() {
    let (app, drive, dir) = test_app("reverse");
    save_route(&dir, Some("alpha"), None, "32.87,-117.22\n32.871,-117.221").unwrap();
    save_route(&dir, Some("loop"), None, "32.8801,-117.2340\n32.8805,-117.2345\n32.8810,-117.2350").unwrap();
    // The navigator's `reverse` alone leaves a car that has arrived standing.
    assert_eq!(app.drive_action("reverse", None, None, None), DriveOutcome::Sent);
    assert_eq!(*drive.0.lock().unwrap(), vec!["reverse", "start"]);
    for cmd in drive.0.lock().unwrap().iter() {
        robocar_autonomy::commands::parse(cmd).unwrap();
    }

    // The navigator then reports the route as "loop (reversed)": the page still draws
    // it, from its far end, and keeps "loop" chosen in the list (not "alpha").
    let d = DriveSnapshot { nav_online: true, route: "loop (reversed)".into(), ..Default::default() };
    let html = render_page(&app.audio.status(), &d, &dir, None, None);
    assert!(html.contains("<svg"), "no map for a reversed route");
    assert!(html.contains("https://www.google.com/maps/dir/32.881000,-117.235000/"), "the Maps link does not start at the far end");
    assert!(html.contains("Open 'loop (reversed)' in Google Maps"));
    assert!(html.contains("<option value=\"loop\" selected>") && !html.contains("<option value=\"alpha\" selected>"));
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn a_route_file_copied_to_the_car_by_hand_can_be_started_and_deleted() {
    let (app, drive, dir) = test_app("by-hand");
    let kml = "<kml><LineString><coordinates>-117.2340,32.8801 -117.2345,32.8805</coordinates></LineString></kml>";
    std::fs::write(dir.join("Campus.KML"), kml).unwrap();
    assert_eq!(list_routes(&dir), vec!["Campus".to_string()]);
    // Listed, so it must start (robocar-navigator loads the file whatever its
    // extension looks like) and show on the map...
    assert_eq!(app.drive_action("start", Some("Campus"), None, None), DriveOutcome::Sent);
    assert_eq!(*drive.0.lock().unwrap(), vec!["start Campus"]);
    assert_eq!(load_route(&dir, "Campus").unwrap().waypoints.len(), 2);
    // ...be replaced by an upload of the same name, not kept next to it...
    save_route(&dir, Some("Campus"), None, "32.88,-117.23\n32.881,-117.231\n32.882,-117.232").unwrap();
    assert!(!dir.join("Campus.KML").exists());
    assert_eq!(load_route(&dir, "Campus").unwrap().waypoints.len(), 3);
    // ...and go away when deleted.
    std::fs::write(dir.join("Campus.KML"), kml).unwrap();
    assert_eq!(app.drive_action("delete", Some("Campus"), None, None), DriveOutcome::RouteDeleted);
    assert!(list_routes(&dir).is_empty());
    // With two files of one name the page shows the one the navigator drives: the
    // first by file name.
    std::fs::write(dir.join("two.csv"), "32.88,-117.23\n32.881,-117.231").unwrap();
    std::fs::write(dir.join("two.gpx"), Route::new("two", vec![LatLon::new(32.0, -117.0), LatLon::new(32.001, -117.0), LatLon::new(32.002, -117.0)]).to_gpx()).unwrap();
    assert_eq!(load_route(&dir, "two").unwrap().waypoints.len(), 2);
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn a_recording_cannot_be_named_like_a_recording_command() {
    let (app, drive, dir) = test_app("record-names");
    // "record stop" would stop a recording instead of starting one called "stop".
    for name in ["stop", "save", "cancel", "mark", " stop ", "stop.gpx"] {
        assert_eq!(app.record_action("start", name), DriveOutcome::BadName, "{name:?}");
    }
    assert!(drive.0.lock().unwrap().is_empty());
    for name in ["stopover", "Stop sign loop", "marks"] {
        assert_eq!(app.record_action("start", name), DriveOutcome::Sent, "{name:?}");
    }
    for cmd in drive.0.lock().unwrap().iter() {
        let parsed = robocar_autonomy::commands::parse(cmd).unwrap();
        assert!(matches!(parsed, robocar_autonomy::commands::NavCommand::Record(_)), "{cmd:?} became {parsed:?}");
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn stopping_and_speaking_are_never_greyed_out() {
    let (app, _drive, dir) = test_app("disabled");
    // The page does not update itself: what is greyed out when it loads stays so
    // until it is loaded again.
    let speaking = Status { speaking: true, ..app.audio.status() };
    let offline = DriveSnapshot::default();
    let html = render_page(&speaking, &offline, &dir, None, None);
    for usable in ["value=\"pause\">Pause", "value=\"stop\">Stop", ">Speak through car<", "value=\"Excuse me, please.\">"] {
        assert!(html.contains(usable), "{usable} is missing or disabled");
    }
    // Without a navigator, only what needs one is greyed out.
    assert_eq!(html.matches(" disabled>").count(), 5);
    for greyed in ["value=\"start\" disabled>", "value=\"resume\" disabled>", "value=\"reverse\" disabled>", "value=\"speed\" disabled>", "value=\"goto\" disabled>"] {
        assert!(html.contains(greyed), "{greyed}");
    }
    let online = DriveSnapshot { nav_online: true, ..Default::default() };
    assert_eq!(render_page(&speaking, &online, &dir, None, None).matches(" disabled").count(), 0);
    std::fs::remove_dir_all(&dir).unwrap();
}

/// Start the real server on a free local port.
fn serve_test_app(app: App) -> u16 {
    let port = std::net::TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
    thread::spawn(move || serve(app, &format!("127.0.0.1:{port}"), 2));
    for _ in 0..100 {
        if TcpStream::connect(("127.0.0.1", port)).is_ok() {
            return port;
        }
        thread::sleep(Duration::from_millis(20));
    }
    panic!("the test server did not start");
}

/// Send raw bytes; the status line of the reply, or an error after `wait`.
fn raw_request(port: u16, request: &str, wait: Duration) -> std::io::Result<String> {
    let mut s = TcpStream::connect(("127.0.0.1", port))?;
    s.set_read_timeout(Some(wait))?;
    s.write_all(request.as_bytes())?;
    let mut reply = [0u8; 256];
    let n = s.read(&mut reply)?;
    Ok(String::from_utf8_lossy(&reply[..n]).lines().next().unwrap_or_default().to_string())
}

/// There is no password: the page and the status answer anyone, and what keeps a web
/// page from another site (open on the same phone) from driving the car is that only
/// the car's own page may post.
#[test]
fn anyone_may_look_and_only_the_page_itself_may_command() {
    let (app, drive, dir) = test_app("origin");
    let port = serve_test_app(app);
    let wait = Duration::from_secs(5);
    assert_eq!(raw_request(port, "GET / HTTP/1.1\r\nHost: car:8000\r\nConnection: close\r\n\r\n", wait).unwrap(), "HTTP/1.1 200 OK");
    assert_eq!(raw_request(port, "GET /api/status HTTP/1.1\r\nHost: car:8000\r\nConnection: close\r\n\r\n", wait).unwrap(), "HTTP/1.1 200 OK");
    let post = |headers: &str, action: &str| {
        let r = format!("POST /drive HTTP/1.1\r\nHost: car:8000\r\n{headers}Content-Type: application/x-www-form-urlencoded\r\nContent-Length: {}\r\nConnection: close\r\n\r\naction={action}", 7 + action.len());
        raw_request(port, &r, wait).unwrap()
    };
    let foreign = ["Origin: http://elsewhere.example\r\n", "Origin: http://car:8000.elsewhere.example\r\n", "Referer: http://elsewhere.example/car:8000/\r\n", "Sec-Fetch-Site: cross-site\r\n", ""];
    for f in foreign {
        assert_eq!(post(f, "release"), "HTTP/1.1 403 Forbidden", "{f:?}");
    }
    assert!(drive.0.lock().unwrap().is_empty());
    // Except the emergency stop: stopping the car is never refused.
    for f in foreign {
        assert_eq!(post(f, "estop"), "HTTP/1.1 303 See Other", "{f:?}");
    }
    drive.0.lock().unwrap().clear();
    assert_eq!(post("Origin: http://car:8000\r\n", "estop"), "HTTP/1.1 303 See Other");
    assert_eq!(post("Referer: http://car:8000/?drive=sent\r\n", "estop"), "HTTP/1.1 303 See Other");
    assert_eq!(*drive.0.lock().unwrap(), vec!["estop true", "estop true"]);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn stalled_and_oversized_requests_do_not_hold_up_the_emergency_stop() {
    let (app, drive, dir) = test_app("serve");
    let port = serve_test_app(app);
    let estop = "POST /api/drive HTTP/1.1\r\nHost: car\r\nX-Car-Request: 1\r\nContent-Length: 18\r\nConnection: close\r\n\r\n{\"action\":\"estop\"}";
    // Eight clients announce a body and never send it. Each
    // used to occupy one of the server's request threads until it hung up.
    let stalled: Vec<TcpStream> = (0..8)
        .map(|_| {
            let mut s = TcpStream::connect(("127.0.0.1", port)).unwrap();
            s.write_all(b"POST / HTTP/1.1\r\nHost: car\r\nContent-Length: 5000\r\n\r\n").unwrap();
            s
        })
        .collect();
    thread::sleep(Duration::from_millis(300));
    let asked = Instant::now();
    assert_eq!(raw_request(port, estop, Duration::from_secs(5)).unwrap(), "HTTP/1.1 200 OK");
    assert!(asked.elapsed() < Duration::from_secs(1), "the emergency stop took {:?}", asked.elapsed());
    assert_eq!(*drive.0.lock().unwrap(), vec!["estop true"]);

    // A body nobody could send: refused unread. It used to abort the process when
    // the request was dropped ("memory allocation of 1000000000000 bytes failed").
    let huge = "POST / HTTP/1.1\r\nHost: car\r\nContent-Length: 1000000000000\r\n\r\n";
    assert!(raw_request(port, huge, Duration::from_secs(5)).unwrap().starts_with("HTTP/1.1 413"));
    assert_eq!(raw_request(port, estop, Duration::from_secs(5)).unwrap(), "HTTP/1.1 200 OK");
    assert_eq!(drive.0.lock().unwrap().len(), 2);
    drop(stalled);
    let _ = std::fs::remove_dir_all(&dir);
}

/// A car whose snapshot the test sets.
use robocar_core::drive::SeenObject;

struct SetDrive(Mutex<DriveSnapshot>, Mutex<Option<SimSnapshot>>);

impl Drive for SetDrive {
    fn snapshot(&self) -> DriveSnapshot {
        self.0.lock().unwrap().clone()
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
    fn simulator(&self) -> Option<SimSnapshot> {
        self.1.lock().unwrap().clone()
    }
}

/// Text shows a number that is not one ("NaN", "inf").
fn shows_a_non_number(text: &str) -> bool {
    text.contains("NaN") || text.match_indices("inf").any(|(i, _)| !text[i + 3..].starts_with(|c: char| c.is_ascii_alphabetic()) && !text[..i].ends_with(|c: char| c.is_ascii_alphabetic()))
}

fn body_of(reply: Reply) -> Vec<u8> {
    let mut out = Vec::new();
    reply.into_reader().read_to_end(&mut out).unwrap();
    out
}

/// The page and the status for random states: every number odd (NaN, infinite, huge,
/// tiny, negative), every text odd (markup, quotes, the template's own braces, control
/// characters, emoji, long). The page renders, shows no "NaN" or "inf", escapes every
/// text, and the status is JSON a strict parser takes, with the texts unchanged.
#[test]
fn page_and_status_for_random_states() {
    let (plain, _, dir) = test_app("fuzz");
    save_route(&dir, Some("loop"), None, "32.88,-117.23\n32.881,-117.231").unwrap();
    let car = Arc::new(SetDrive(Mutex::new(DriveSnapshot::default()), Mutex::new(None)));
    let app = App { audio: plain.audio.clone(), drive: car.clone(), routes_dir: dir.clone(), estop_taps: Default::default(), results: Default::default(), camera: Default::default(), settings: Default::default() };
    let numbers = [0.0, -0.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 1e300, -1e300, 1e-300, 32.88, -117.23, 4.5, f64::MAX, f64::MIN_POSITIVE];
    let texts = ["", "ünïcødé 🚗 \u{2028}\u{2029}", "<script>alert(1)</script>", "\"'&<>{{status}}{{", "\u{0}\u{1}\u{1f}\u{7f}", "loop", "loop (reversed)", "x\ny\r\nz\t"];
    let long = "é".repeat(5000);
    let mut seed = 0x2545_f491_4f6c_dd1du64;
    let mut next = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        seed
    };
    for round in 0..400 {
        let mut num = || numbers[(next() % numbers.len() as u64) as usize];
        let n: Vec<f64> = (0..16).map(|_| num()).collect();
        let mut text = || if next() % 13 == 0 { long.as_str() } else { texts[(next() % texts.len() as u64) as usize] };
        let t: Vec<&str> = (0..12).map(|_| text()).collect();
        let r = next();
        let d = DriveSnapshot {
            nav_online: r & 1 != 0,
            mode: (r >> 1) as u8,
            route: t[0].into(),
            recording: r & 4 != 0,
            recorded_points: (r >> 8) as u32,
            record_spacing: n[15],
            waypoint_index: if r & 8 != 0 { u32::MAX } else { (r >> 16) as u32 % 5 },
            waypoint_count: (r >> 24) as u32 % 7,
            route_length: n[0],
            distance_remaining: n[1],
            cross_track: n[2],
            latitude: n[3],
            longitude: n[4],
            heading: n[5],
            speed: n[6],
            fix: r & 16 != 0,
            message: t[1].into(),
            safety_online: r & 32 != 0,
            safety_state: (r >> 32) as u8,
            safety_reason: t[2].into(),
            source: t[3].into(),
            estop: r & 64 != 0,
            camera_online: r & 128 != 0,
            seen: vec![SeenObject { class: t[4].into(), distance: n[7] as f32, in_path: r & 256 != 0, ..Default::default() }],
            camera_calibration: t[5].into(),
            position_error: n[8],
            compass: t[6].into(),
            lighting: t[7].into(),
            steering: t[8].into(),
            alert: t[9].into(),
            headlight: (r & 8192 != 0).then(|| HeadlightView {
                mode: TorchMode::ALL[(r >> 44) as usize % 3],
                lamp: [Lamp::CameraClosed, Lamp::NoFlash, Lamp::Switching, Lamp::Lit, Lamp::Out, Lamp::PutOut][(r >> 46) as usize % 6],
            }),
            protections_off: if r & 16384 != 0 { vec![t[10].into()] } else { Vec::new() },
            lidar: (r & 32768 != 0).then(|| LidarView {
                state: ["live", "lost", "absent"][(r >> 50) as usize % 3],
                line: t[11].into(),
                hz: n[7],
                points: (r >> 52) as usize % 600,
                nearest: n[8],
                nearest_dir: "ahead",
                scan: vec![(n[0] as f32, n[1] as f32), (n[2] as f32, 0.0)],
            }),
        };
        let sim = (r & 512 != 0).then(|| SimSnapshot {
            active: r & 1024 != 0,
            available: r & 2048 != 0,
            note: t[10].into(),
            real_camera: r & 4096 != 0,
            car: Some((n[9], n[10], n[11])),
            speed: n[12],
            route: vec![(n[13], n[14]), (0.0, 0.0), (n[15], 1.0)],
            trail: vec![(n[0], n[1])],
            fixes: vec![(n[2], n[3])],
            obstacles: vec![robocar_core::drive::SimObject { class: t[11].into(), x: n[4], y: n[5], r: n[6] }],
            lidar: (r & 65536 != 0).then_some(r & 131072 != 0),
        });
        *car.0.lock().unwrap() = d.clone();
        *car.1.lock().unwrap() = sim.clone();
        let outcome = DriveOutcome::ALL.get((r >> 40) as usize % 20).copied();
        let html = render_page_with(&app.audio.status(), &d, sim.as_ref(), &dir, None, outcome);
        assert!(!html.contains("<script>"), "round {round}: unescaped text");
        assert!(!shows_a_non_number(&html), "round {round}: a non-number on the page: {d:?} {sim:?}");
        let json: Value = serde_json::from_slice(&body_of(app.status_json())).unwrap_or_else(|e| panic!("round {round}: not JSON: {e}"));
        assert_eq!(json["drive"]["message"], json!(d.message));
        assert_eq!(json["drive"]["route"], json!(d.route));
        assert_eq!(json["drive"]["seen"][0]["class"], json!(d.seen[0].class));
        assert_eq!(json["drive"]["protections_off"], json!(d.protections_off));
        match &d.headlight {
            Some(h) => {
                assert_eq!(json["drive"]["headlight"]["mode"], json!(h.mode.name()));
                assert_eq!(json["drive"]["headlight"]["lit"], json!(h.lamp == Lamp::Lit));
                let pressed = format!("value=\"{}\" class=\"on\" aria-pressed=\"true\"", h.mode.name());
                assert!(html.contains(&pressed) && html.matches("aria-pressed=\"true\"").count() == 1, "round {round}");
            }
            None => assert!(json["drive"]["headlight"].is_null() && !html.contains("action=\"/headlight\"")),
        }
        if let Some(s) = &sim {
            assert_eq!(json["simulator"]["note"], json!(s.note));
            let api: Value = serde_json::from_str(&sim_json(s).to_string()).unwrap();
            assert_eq!(api["obstacles"][0]["class"], json!(s.obstacles[0].class));
        }
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// Every link of the page's menu leads to a section that is on the page (the
/// simulator's only where there is one), and every field has a name a screen reader
/// can say, not only a placeholder that goes when something is typed.
#[test]
fn the_menu_leads_somewhere_and_every_field_is_labelled() {
    let (app, _, dir) = test_app("menu");
    save_route(&dir, Some("loop"), None, "32.88,-117.23\n32.881,-117.231").unwrap();
    let on = SimSnapshot { available: true, ..SimSnapshot::default() };
    for sim in [None, Some(&on)] {
        for d in [DriveSnapshot::default(), DriveSnapshot { recording: true, estop: true, nav_online: true, ..Default::default() }] {
            let html = render_page_with(&app.audio.status(), &d, sim, &dir, None, None);
            let ids: Vec<&str> = html.split(" id=\"").skip(1).map(|r| &r[..r.find('"').unwrap()]).collect();
            for target in html.split("href=\"#").skip(1).map(|r| &r[..r.find('"').unwrap()]) {
                assert!(ids.contains(&target), "a link to #{target}, which is not on the page (sim: {})", sim.is_some());
            }
            for section in ["drive", "routes", "camera", "sensors", "speech", "music"] {
                assert!(html.contains(&format!("href=\"#{section}\"")), "no link to #{section}");
            }
            assert_eq!(html.contains("href=\"#simulator\""), sim.is_some());
            for tag in ["<input ", "<select ", "<textarea "] {
                for field in html.split(tag).skip(1).map(|r| &r[..r.find('>').unwrap()]) {
                    assert!(field.contains("aria-label=\""), "{tag}{field}> has no label");
                }
            }
        }
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// The page says what the navigator does when recording (`[navigator] record_spacing`),
/// not a fixed "every 2 m"; and its file picker offers every kind of route file the
/// routes folder holds (".url", a saved Google Maps link, was not offered).
#[test]
fn the_page_follows_the_settings_and_offers_every_route_file() {
    let (app, _, dir) = test_app("spacing");
    let page = |spacing: f64| render_page_with(&app.audio.status(), &DriveSnapshot { record_spacing: spacing, ..Default::default() }, None, &dir, None, None);
    assert!(page(2.0).contains("a waypoint is stored every 2 m."));
    for (spacing, says) in [(5.0, "every 5 m."), (0.5, "every 0.5 m."), (2.25, "every 2.25 m.")] {
        let html = page(spacing);
        assert!(html.contains(says) && !html.contains("every 2 m"), "{spacing}: {}", &html[html.find("Record a route").unwrap()..][..200]);
    }
    for spacing in [f64::NAN, 0.0, -1.0, f64::INFINITY] {
        assert!(page(spacing).contains("waypoints are stored as it moves."), "{spacing}");
    }
    let html = page(2.0);
    let accept = html.split("accept=\"").nth(1).map(|r| &r[..r.find('"').unwrap()]).unwrap();
    let offered: Vec<&str> = accept.split(',').collect();
    for ext in ROUTE_EXTENSIONS {
        assert!(offered.contains(&format!(".{ext}").as_str()), ".{ext} is not offered: {accept}");
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// The result of an action is at the top of the page, which the page then scrolls away
/// from (to the section the button was in): on a phone nobody saw "Route saved" or
/// "Could not read a route". With a result the line stays in view (sticky); without
/// one it is the plain "Connected" line.
#[test]
fn the_result_of_an_action_stays_in_view() {
    let (app, _, dir) = test_app("notice");
    let plain = render_page(&app.audio.status(), &DriveSnapshot::default(), &dir, None, None);
    assert!(plain.contains("<p id=\"status\" role=\"status\">Connected</p>"), "{plain}");
    let saved = render_page(&app.audio.status(), &DriveSnapshot::default(), &dir, None, Some(DriveOutcome::RouteInvalid));
    assert!(saved.contains("<p id=\"status\" role=\"status\" class=\"notice\">Could not read a route"));
    assert!(PAGE_TEMPLATE.contains("#status.notice{position:sticky;top:0"));
    let spoken = render_page(&app.audio.status(), &DriveSnapshot::default(), &dir, Some(Outcome::SpeechRejected), None);
    assert!(spoken.contains("class=\"notice\">Busy or invalid message"));
    // And where there is no music, the page says where to read how to add some: above.
    assert!(plain.contains("No music on the phone yet (see above)") && plain.find("To add music").unwrap() < plain.find("No music on the phone yet").unwrap());
    std::fs::remove_dir_all(&dir).unwrap();
}

/// A result is shown to the client whose form it was, and only while it is that
/// client's last one: a link naming a result (sent by anyone) shows nothing of it.
#[test]
fn results_are_each_clients_own_and_recent() {
    let results = Results::default();
    let (me, other): (IpAddr, IpAddr) = ("192.168.43.2".parse().unwrap(), "192.168.43.3".parse().unwrap());
    let t0 = Instant::now();
    let released = Code::Drive(DriveOutcome::EStopOff);
    assert_eq!(Code::of_location("/?d=released#top"), Some(released));
    assert_eq!(Code::of_location("/?r=no-speech#speech"), Some(Code::Audio(Outcome::SpeechUnavailable)));
    assert_eq!(Code::of_location("/?d=nonsense#top"), None);
    assert_eq!(results.shown(me, t0, &[released]), None, "nothing done, nothing shown");
    let note = Note { why: "line 1: 'NaN,NaN'".into(), name: "loop".into(), text: "NaN,NaN".into() };
    results.record(me, t0, Code::Drive(DriveOutcome::RouteInvalid), note.clone());
    results.record(other, t0, released, Note::default());
    // Mine: the refused route, with its text. Not the other phone's release.
    assert_eq!(results.shown(me, t0, &[Code::Drive(DriveOutcome::RouteInvalid)]), Some((Code::Drive(DriveOutcome::RouteInvalid), note)));
    assert_eq!(results.shown(me, t0, &[released]), None);
    assert_eq!(results.shown(other, t0, &[released]), Some((released, Note::default())));
    // The next form replaces it; and it does not last.
    results.record(me, t0, Code::Audio(Outcome::Accepted), Note::default());
    assert_eq!(results.shown(me, t0, &[Code::Drive(DriveOutcome::RouteInvalid)]), None);
    assert!(results.shown(me, t0 + crate::recent::KEPT, &[Code::Audio(Outcome::Accepted)]).is_none());
    // A crowd of clients does not grow it without end.
    for i in 0..crate::recent::CLIENTS as u32 * 2 {
        results.record(IpAddr::from(std::net::Ipv4Addr::from(0x0a00_0000 + i)), t0 + Duration::from_millis(i.into()), Code::Audio(Outcome::Accepted), Note::default());
    }
    assert_eq!(results.0.len(), crate::recent::CLIENTS);
    // A long pasted text is not kept, and the page says so.
    let long = "1,2\n".repeat(DRAFT_MAX_BYTES);
    let kept = Note::refused("line 1: why".into(), Some("n"), Some(&long));
    assert!(kept.text.is_empty() && kept.why.contains("too long to keep"));
}

/// Route names in any language, letter case or Unicode form: one name, one route, as
/// on the phone's storage (where "Loop.gpx" and "loop.gpx" are one file) and for the
/// navigator (`route::same_name`).
#[test]
fn route_names_are_one_route_whatever_the_case_or_unicode_form() {
    let (app, drive, dir) = test_app("names");
    let two = "32.88,-117.23\n32.881,-117.231";
    // A file copied from a Mac: its name decomposed ("U" + a combining diaeresis).
    std::fs::write(dir.join("U\u{308}ber_Loop.csv"), two).unwrap();
    std::fs::write(dir.join("\u{6563}\u{6b69}.csv"), two).unwrap();
    // Both listed (it used to show neither: only ASCII names were), the first composed.
    assert_eq!(list_routes(&dir), vec!["\u{dc}ber_Loop".to_string(), "\u{6563}\u{6b69}".to_string()]);
    assert_eq!(load_route(&dir, "\u{fc}ber_loop").map(|r| r.waypoints.len()), Some(2));
    assert_eq!(app.drive_action("start", Some("\u{6563}\u{6b69}"), None, None), DriveOutcome::Sent);
    // Saving "LOOP" after "loop" replaces it (two files of one name on a phone's
    // storage are one file); listed once.
    save_route(&dir, Some("loop"), None, two).unwrap();
    save_route(&dir, Some("LOOP"), None, "32.88,-117.23\n32.881,-117.231\n32.882,-117.232").unwrap();
    let loops: Vec<_> = list_routes(&dir).into_iter().filter(|n| same_ascii(n, "loop")).collect();
    assert_eq!(loops, vec!["LOOP".to_string()]);
    assert_eq!(load_route(&dir, "loop").unwrap().waypoints.len(), 3);
    assert_eq!(delete_route(&dir, "Loop"), DriveOutcome::RouteDeleted);
    assert!(load_route(&dir, "LOOP").is_none());
    assert_eq!(drive.0.lock().unwrap().last().map(String::as_str), Some("start \u{6563}\u{6b69}"));
    std::fs::remove_dir_all(&dir).unwrap();
}

fn same_ascii(a: &str, b: &str) -> bool {
    a.eq_ignore_ascii_case(b)
}

#[test]
fn a_refused_route_is_explained_and_its_form_filled_in_again() {
    let (app, _, dir) = test_app("draft");
    let note = Note { why: "line 1: 'NaN,NaN': latitude and longitude must be numbers".into(), name: "\"><b>loop".into(), text: "NaN,NaN\n1,2</textarea><b>".into() };
    let html = render_page_full(&app.audio.status(), &DriveSnapshot::default(), None, &dir, None, Some(DriveOutcome::RouteInvalid), &note, "");
    assert!(html.contains("class=\"notice\">Could not read a route from that file or text: line 1: &#39;NaN,NaN&#39;: latitude and longitude must be numbers</p>"), "{html}");
    assert!(html.contains("aria-label=\"Route name\" value=\"&quot;&gt;&lt;b&gt;loop\">"), "{html}");
    assert!(html.contains("aria-label=\"Route as text\">NaN,NaN\n1,2&lt;/textarea&gt;&lt;b&gt;</textarea>"), "{html}");
    // Without a note the form is empty.
    let plain = render_page(&app.audio.status(), &DriveSnapshot::default(), &dir, None, None);
    assert!(plain.contains("aria-label=\"Route name\" value=\"\">") && plain.contains("aria-label=\"Route as text\"></textarea>"));
    std::fs::remove_dir_all(&dir).unwrap();
}
