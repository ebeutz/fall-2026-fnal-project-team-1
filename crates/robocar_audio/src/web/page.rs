//! The car's state as the website shows it: the main page's HTML (its sections, the route,
//! simulator and lidar maps as inline SVG) and the parts of `/api/status` that the drive
//! page shares.

use super::*;

pub(crate) fn escape_html(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    for c in text.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&#39;"),
            c => out.push(c),
        }
    }
    out
}

/// Replace `{{key}}` placeholders in one pass, so substituted text is never re-expanded.
pub(crate) fn fill_template(template: &str, values: &[(&str, &str)]) -> String {
    let mut out = String::with_capacity(template.len() * 2);
    let mut rest = template;
    while let Some(start) = rest.find("{{") {
        out.push_str(&rest[..start]);
        let after = &rest[start + 2..];
        match after.find("}}") {
            Some(end) => {
                let key = &after[..end];
                match values.iter().find(|(k, _)| *k == key) {
                    Some((_, value)) => out.push_str(value),
                    None => out.push_str(&rest[start..start + 2 + end + 2]),
                }
                rest = &after[end + 2..];
            }
            None => {
                out.push_str(&rest[start..]);
                rest = "";
            }
        }
    }
    out.push_str(rest);
    out
}

/// The route and the car drawn as inline SVG, north up.
pub(super) fn route_svg(r: &Route, car: Option<LatLon>, heading_deg: f64) -> String {
    let frame = LocalFrame::new(r.waypoints[0]);
    let mut pts: Vec<(f64, f64)> = r.waypoints.iter().map(|p| frame.to_local(*p)).collect();
    let car_xy = car.filter(LatLon::is_valid).map(|p| frame.to_local(p));
    let (mut x0, mut x1, mut y0, mut y1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
    for &(x, y) in pts.iter().chain(car_xy.iter()) {
        x0 = x0.min(x);
        x1 = x1.max(x);
        y0 = y0.min(y);
        y1 = y1.max(y);
    }
    let span = (x1 - x0).max(y1 - y0).max(10.0);
    let (w, h, pad) = (320.0, 240.0, 16.0);
    let scale = ((w - 2.0 * pad) / span).min((h - 2.0 * pad) / span);
    let (cx, cy) = ((x0 + x1) / 2.0, (y0 + y1) / 2.0);
    let map = |(x, y): (f64, f64)| (w / 2.0 + (x - cx) * scale, h / 2.0 - (y - cy) * scale);
    for p in &mut pts {
        *p = map(*p);
    }
    let mut s = format!("<svg viewBox=\"0 0 {w} {h}\" width=\"100%\" role=\"img\" aria-label=\"Route map\" style=\"background:#0b1220;border-radius:10px\">");
    let line: Vec<String> = pts.iter().map(|(x, y)| format!("{x:.1},{y:.1}")).collect();
    let _ = write!(s, "<polyline points=\"{}\" fill=\"none\" stroke=\"#6ea8fe\" stroke-width=\"3\" stroke-linejoin=\"round\"/>", line.join(" "));
    let (sx, sy) = pts[0];
    let (ex, ey) = *pts.last().unwrap();
    let _ = write!(s, "<circle cx=\"{sx:.1}\" cy=\"{sy:.1}\" r=\"6\" fill=\"#3ecf6e\"/><circle cx=\"{ex:.1}\" cy=\"{ey:.1}\" r=\"6\" fill=\"#ff5c5c\"/>");
    if let Some(c) = car_xy {
        let (px, py) = map(c);
        if heading_deg.is_finite() {
            s += &car_arrow(px, py, heading_deg);
        } else {
            let _ = write!(s, "<circle cx=\"{px:.1}\" cy=\"{py:.1}\" r=\"7\" fill=\"#ffd43b\" stroke=\"#000\"/>");
        }
    }
    let _ = write!(s, "<text x=\"8\" y=\"{:.0}\" fill=\"#8899aa\" font-size=\"11\">{:.0} m across</text></svg>", h - 8.0, span);
    s
}

/// The car on a map: an arrow at (`x`, `y`) pointing `rotation` degrees clockwise from up
/// (SVG's rotation).
fn car_arrow(x: f64, y: f64, rotation: f64) -> String {
    format!("<g transform=\"translate({x:.1},{y:.1}) rotate({rotation:.0})\"><polygon points=\"0,-11 7,8 0,4 -7,8\" fill=\"#ffd43b\" stroke=\"#000\"/></g>")
}

/// A Google Maps link showing the route (start, up to 8 stops, end).
pub(super) fn maps_link(r: &Route) -> String {
    let n = r.waypoints.len();
    let picks: Vec<LatLon> = if n <= 10 {
        r.waypoints.clone()
    } else {
        (0..10).map(|i| r.waypoints[i * (n - 1) / 9]).collect()
    };
    let stops: Vec<String> = picks.iter().map(|p| format!("{:.6},{:.6}", p.lat, p.lon)).collect();
    format!("https://www.google.com/maps/dir/{}", stops.join("/"))
}

/// Finite points only.
pub(super) fn finite(points: &[(f64, f64)]) -> impl Iterator<Item = (f64, f64)> + '_ {
    points.iter().copied().filter(|(x, y)| x.is_finite() && y.is_finite())
}

/// The simulator's map as inline SVG, north up: the route (blue), where the car has been
/// (green), the GPS fixes it was given (orange dots), the virtual obstacles and the car
/// (an arrow along its heading).
pub(super) fn sim_svg(s: &SimSnapshot) -> String {
    let car = s.car.filter(|c| c.0.is_finite() && c.1.is_finite());
    let obstacles: Vec<_> = s.obstacles.iter().filter(|o| o.x.is_finite() && o.y.is_finite()).collect();
    let all = finite(&s.route).chain(finite(&s.trail)).chain(finite(&s.fixes)).chain(car.map(|c| (c.0, c.1))).chain(obstacles.iter().map(|o| (o.x, o.y)));
    let (mut x0, mut x1, mut y0, mut y1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
    for (x, y) in all {
        x0 = x0.min(x);
        x1 = x1.max(x);
        y0 = y0.min(y);
        y1 = y1.max(y);
    }
    if x0 > x1 {
        (x0, x1, y0, y1) = (0.0, 0.0, 0.0, 0.0);
    }
    let span = (x1 - x0).max(y1 - y0).clamp(10.0, 1e7);
    let (w, h, pad) = (320.0, 240.0, 16.0);
    let scale = ((w - 2.0 * pad) / span).min((h - 2.0 * pad) / span);
    let (cx, cy) = ((x0 + x1) / 2.0, (y0 + y1) / 2.0);
    let map = |(x, y): (f64, f64)| (w / 2.0 + (x - cx) * scale, h / 2.0 - (y - cy) * scale);
    let line = |pts: &[(f64, f64)]| finite(pts).map(&map).map(|(x, y)| format!("{x:.1},{y:.1}")).collect::<Vec<_>>().join(" ");
    let mut out = format!("<svg viewBox=\"0 0 {w} {h}\" width=\"100%\" role=\"img\" aria-label=\"Simulator map\" style=\"background:#0b1220;border-radius:10px\">");
    let _ = write!(out, "<polyline points=\"{}\" fill=\"none\" stroke=\"#6ea8fe\" stroke-width=\"3\" stroke-linejoin=\"round\"/>", line(&s.route));
    let _ = write!(out, "<polyline points=\"{}\" fill=\"none\" stroke=\"#3ecf6e\" stroke-width=\"2\"/>", line(&s.trail));
    for p in finite(&s.fixes) {
        let (x, y) = map(p);
        let _ = write!(out, "<circle cx=\"{x:.1}\" cy=\"{y:.1}\" r=\"2\" fill=\"#ffa94d\"/>");
    }
    for o in &obstacles {
        let (x, y) = map((o.x, o.y));
        let r = if o.r.is_finite() { (o.r * scale).clamp(3.0, 40.0) } else { 3.0 };
        let color = match o.class.as_str() {
            "person" => "#ff5c5c",
            "traffic cone" => "#ff922b",
            _ => "#adb5bd",
        };
        let _ = write!(out, "<circle cx=\"{x:.1}\" cy=\"{y:.1}\" r=\"{r:.1}\" fill=\"{color}\"><title>{}</title></circle>", escape_html(&o.class));
    }
    if let Some((x, y, yaw)) = car {
        let (px, py) = map((x, y));
        // SVG rotation is clockwise from up; the yaw counter-clockwise from east.
        let rot = if yaw.is_finite() { 90.0 - yaw.to_degrees() } else { 0.0 };
        out += &car_arrow(px, py, rot);
    }
    let _ = write!(out, "<text x=\"8\" y=\"{:.0}\" fill=\"#8899aa\" font-size=\"11\">{:.0} m across</text></svg>", h - 8.0, span);
    out
}

/// The optional lidar's line, for the Driving section: a warning when it starts with "!"
/// (lost, unplugged); nothing without a lidar.
pub(super) fn lidar_line_html(d: &DriveSnapshot) -> String {
    let Some(l) = &d.lidar else { return String::new() };
    match l.line.strip_prefix('!') {
        Some(warn) => format!("<p class=\"warn\">{}</p>", escape_html(warn)),
        None => format!("<p>{}</p>", escape_html(&l.line)),
    }
}

/// The lidar's last scan seen from above as inline SVG, the car's front up: each point
/// where something was (m, in the car's frame), the car an arrow at its rear axle, a ring
/// a metre apart.
pub(super) fn lidar_svg(v: &LidarView) -> String {
    let pts: Vec<(f32, f32)> = v.scan.iter().copied().filter(|(x, y)| x.is_finite() && y.is_finite()).collect();
    let far = pts.iter().map(|(x, y)| x.abs().max(y.abs())).fold(0.0f32, f32::max);
    let span = (far.ceil() as f64).clamp(2.0, 12.0);
    let (w, h) = (240.0, 240.0);
    let scale = (w / 2.0 - 8.0) / span;
    // x forward is up, y left is left.
    let map = |(x, y): (f32, f32)| (w / 2.0 - y as f64 * scale, h / 2.0 - x as f64 * scale);
    let mut out = format!("<svg viewBox=\"0 0 {w} {h}\" width=\"100%\" style=\"max-width:320px;background:#0b1220;border-radius:10px\" role=\"img\" aria-label=\"Lidar scan seen from above, the car's front up\">");
    for r in 1..=(span as usize) {
        let _ = write!(out, "<circle cx=\"{:.0}\" cy=\"{:.0}\" r=\"{:.1}\" fill=\"none\" stroke=\"#1f2a3a\"/>", w / 2.0, h / 2.0, r as f64 * scale);
    }
    for p in &pts {
        let (x, y) = map(*p);
        if (0.0..=w).contains(&x) && (0.0..=h).contains(&y) {
            let _ = write!(out, "<circle cx=\"{x:.1}\" cy=\"{y:.1}\" r=\"1.6\" fill=\"#3ecf6e\"/>");
        }
    }
    let _ = write!(out, "<polygon points=\"{0:.0},{1:.0} {2:.0},{3:.0} {4:.0},{3:.0}\" fill=\"#ffd43b\" stroke=\"#000\"/>", w / 2.0, h / 2.0 - 10.0, w / 2.0 + 6.0, h / 2.0 + 6.0, w / 2.0 - 6.0);
    let _ = write!(out, "<text x=\"8\" y=\"{:.0}\" fill=\"#8899aa\" font-size=\"11\">rings 1 m apart</text></svg>", h - 8.0);
    out
}

/// The Camera section's lidar part: its line and its last scan; nothing without a lidar.
pub(super) fn lidar_html(d: &DriveSnapshot) -> String {
    let Some(l) = &d.lidar else { return String::new() };
    let mut out = String::from("<h2>Lidar sees</h2>");
    out += &lidar_line_html(d);
    if l.state == "live" {
        out += &lidar_svg(l);
        out += "<p>What is in the lidar's plane, around the car: walls, posts, kerbs as high as it, people's legs. The camera's obstacles and these both slow and stop the car.</p>";
    }
    out
}

/// A number for /api/status, to the centimetre; null if it is not finite.
fn cents(v: f64) -> Value {
    if v.is_finite() {
        json!((v * 100.0).round() / 100.0)
    } else {
        Value::Null
    }
}

/// The lidar for /api/status (null without one).
pub(super) fn lidar_json(l: Option<&LidarView>) -> Value {
    let Some(l) = l else { return Value::Null };
    json!({
        "state": l.state,
        "line": l.line.trim_start_matches('!'),
        "hz": cents(l.hz),
        "points": l.points,
        "nearest_m": cents(l.nearest),
        "nearest_direction": l.nearest_dir,
        "scan": l.scan.iter().map(|(x, y)| json!([cents(*x as f64), cents(*y as f64)])).collect::<Vec<_>>(),
    })
}

/// The simulator's section of the page.
pub(super) fn simulator_html(s: &SimSnapshot, routes: &[String]) -> String {
    let mut out = String::from("<section id=\"simulator\"><h2>Simulator</h2><p>Try the app with the phone alone: the car's own code drives a simulated car, with a simulated VESC, GPS and motion sensors. The camera stays real: someone in front of the phone stops the simulated car. Turning it on or off engages the emergency stop.</p>");
    if !s.note.is_empty() {
        let _ = write!(out, "<p class=\"msg\">{}</p>", escape_html(&s.note));
    }
    if s.active {
        let speed = if s.speed.is_finite() { s.speed } else { 0.0 };
        let _ = write!(out, "<p><b>SIMULATING</b> · simulated speed {speed:.1} m/s · {} the real camera</p>", if s.real_camera { "with" } else { "without" });
        out += &sim_svg(s);
        out += "<form method=\"post\" action=\"/simulator\"><input name=\"value\" type=\"number\" min=\"0\" max=\"50\" step=\"0.5\" value=\"5\" aria-label=\"Metres ahead of the simulated car\"><div class=\"row\"><button name=\"action\" value=\"person\">Person ahead</button><button name=\"action\" value=\"cone\">Cone ahead</button><button name=\"action\" value=\"car\">Parked car ahead</button><button name=\"action\" value=\"wall\">Wall ahead (lidar only)</button></div><button name=\"action\" value=\"clear\">Remove the obstacles</button></form>";
        let lidar = s.lidar.unwrap_or(false);
        let _ = write!(
            out,
            "<form method=\"post\" action=\"/simulator\"><p>Simulated lidar: <b>{}</b></p><button name=\"action\" value=\"lidar\">{}</button><input type=\"hidden\" name=\"value\" value=\"{}\"></form>",
            if lidar { "on" } else { "off" },
            if lidar { "Unplug the simulated lidar" } else { "Put a simulated lidar on the car" },
            if lidar { "off" } else { "on" }
        );
        out += "<form method=\"post\" action=\"/simulator\"><button class=\"primary\" name=\"action\" value=\"off\">Turn the simulator off</button></form>";
    } else if s.available {
        let options: String = std::iter::once("<option value=\"\">where the phone is (or [simulator] start)</option>".to_string())
            .chain(routes.iter().map(|r| {
                let r = escape_html(r);
                format!("<option value=\"{r}\">the start of route {r}</option>")
            }))
            .collect();
        let _ = write!(out, "<form method=\"post\" action=\"/simulator\"><select name=\"route\" aria-label=\"Where the simulated car starts\">{options}</select><button class=\"primary\" name=\"action\" value=\"on\">Turn the simulator on</button></form>");
    } else {
        out += "<p>Only without a VESC connected.</p>";
    }
    out += "</section>";
    out
}

/// The simulator's state for /api/status: the map in metres east and north of where the
/// simulated car started.
pub(super) fn sim_json(s: &SimSnapshot) -> Value {
    let pts = |p: &[(f64, f64)]| finite(p).map(|(x, y)| json!([cents(x), cents(y)])).collect::<Vec<_>>();
    json!({
        "active": s.active,
        "available": s.available,
        "note": s.note,
        "real_camera": s.real_camera,
        "speed": cents(s.speed),
        "car": s.car.map_or(Value::Null, |(x, y, yaw)| json!({"x": cents(x), "y": cents(y), "heading_deg": cents(robocar_autonomy::geo::yaw_to_course(yaw))})),
        "route": pts(&s.route),
        "trail": pts(&s.trail),
        "fixes": pts(&s.fixes),
        "obstacles": s.obstacles.iter().map(|o| json!({"class": o.class, "x": cents(o.x), "y": cents(o.y), "r": cents(o.r)})).collect::<Vec<_>>(),
        "lidar": s.lidar,
    })
}

/// "a waypoint is stored every 2 m", as the navigator records (`[navigator] record_spacing`).
pub(super) fn record_spacing_text(spacing: f64) -> String {
    if (0.01..1000.0).contains(&spacing) {
        // 2 → "2", 0.5 → "0.5", 2.25 → "2.25".
        let n = format!("{spacing:.2}");
        let n = n.trim_end_matches('0').trim_end_matches('.');
        format!("a waypoint is stored every {n} m")
    } else {
        "waypoints are stored as it moves".to_owned()
    }
}

pub(super) fn fmt_m(m: f64) -> String {
    if !m.is_finite() {
        "–".into()
    } else if m >= 1000.0 {
        format!("{:.2} km", m / 1000.0)
    } else {
        format!("{m:.0} m")
    }
}

/// The Driving section; `simulating`: the simulator is on (its GPS, not the phone's).
pub(super) fn drive_status_html(d: &DriveSnapshot, simulating: bool) -> String {
    let mut s = String::new();
    // A protection switched off in the settings (`[safety] people`, `cones`): first.
    for line in &d.protections_off {
        let _ = write!(s, "<p class=\"warn\"><b>{}</b> (<a href=\"/settings#t-safety\">Settings</a>)</p>", escape_html(line));
    }
    if !d.nav_online {
        s += "<p class=\"warn\">Navigator not running.</p>";
    }
    let mode = nav_mode::name(d.mode);
    let route = if d.route.is_empty() { "no route loaded".to_string() } else { format!("route <b>{}</b>", escape_html(&d.route)) };
    let _ = write!(s, "<p><b>{}</b> · {route}", escape_html(mode));
    if d.waypoint_count > 0 {
        let _ = write!(s, " · waypoint {}/{} · {} to go of {}", d.waypoint_index.saturating_add(1).min(d.waypoint_count), d.waypoint_count, fmt_m(d.distance_remaining), fmt_m(d.route_length));
        if d.cross_track.is_finite() && d.mode != nav_mode::IDLE {
            let _ = write!(s, " · {:.1} m off the route", d.cross_track.abs());
        }
    }
    s += "</p>";
    if !d.message.is_empty() {
        let _ = write!(s, "<p class=\"msg\">{}</p>", escape_html(&d.message));
    }
    let gps = if d.fix && d.latitude.is_finite() && d.longitude.is_finite() {
        let heading = if d.heading.is_finite() { format!(", heading {:.0}°", d.heading) } else { ", heading unknown".to_string() };
        format!("GPS {:.6}, {:.6}{heading}", d.latitude, d.longitude)
    } else if simulating {
        // Just turned on (the simulated GPS gives a fix a second), or its fixes dropped out:
        // the phone's sky has nothing to do with it.
        "GPS (simulated): no fix yet, one comes every second".to_string()
    } else {
        "GPS: no fix (the phone needs open sky)".to_string()
    };
    let safety = if d.safety_online {
        let mut t = format!("Safety: {}", safety_state::name(d.safety_state));
        if !d.safety_reason.is_empty() {
            let _ = write!(t, " ({})", d.safety_reason);
        }
        t
    } else {
        "Safety governor not running".to_string()
    };
    let who = match d.source.as_str() {
        "teleop" => " · driven by the controller",
        "web" => " · driven from the website",
        "nav" => " · driven by the navigator",
        _ => "",
    };
    let speed = if d.speed.is_finite() { format!("{:.1} m/s", d.speed) } else { "unknown".to_string() };
    let _ = write!(s, "<p>{} · speed {speed}{who}</p><p>{}</p>", escape_html(&gps), escape_html(&safety));
    s += &lidar_line_html(d);
    if !d.alert.is_empty() {
        let _ = write!(s, "<p class=\"warn\">{}</p>", escape_html(&d.alert));
    }
    s
}

/// What the phone's own sensors make of things: how well the position is known, the
/// compass, the light and the gyroscope's steering correction.
pub(super) fn sensors_html(d: &DriveSnapshot) -> String {
    let position = if d.position_error.is_finite() { format!("position known to ±{:.1} m", d.position_error) } else { "position not known yet".to_string() };
    let or = |t: &str, none: &str| if t.is_empty() { none.to_string() } else { t.to_string() };
    let light = if d.lighting.is_empty() { "light: not known".to_string() } else { format!("light: {}", d.lighting) };
    let items = [position, or(&d.compass, "compass: not reported"), light, or(&d.steering, "steering: not reported")];
    let items: String = items.iter().map(|t| format!("<li>{}</li>", escape_html(t))).collect();
    format!("<ul>{items}</ul>")
}

pub(super) fn seen_html(d: &DriveSnapshot) -> String {
    if !d.camera_online {
        return "<p class=\"warn\">Camera not running: the camera is how the car sees obstacles.</p>".into();
    }
    if d.seen.is_empty() {
        return "<p>Nothing detected.</p>".into();
    }
    let items: String = d
        .seen
        .iter()
        .map(|o| {
            let dist = escape_html(&o.distance_text());
            let path = if o.in_path { " <b class=\"warn\">in path</b>" } else { "" };
            // Seen, and nothing done about it (`[safety] people` or `cones` = "ignore").
            let ignored = if o.ignored { " <span class=\"warn\">(ignored)</span>" } else { "" };
            format!("<li>{}{dist}{path}{ignored}</li>", escape_html(&o.class))
        })
        .collect();
    format!("<ul>{items}</ul>")
}

/// A word for the lamp's state, for the JSON.
pub(super) fn lamp_code(lamp: Lamp) -> &'static str {
    match lamp {
        Lamp::CameraClosed => "camera-closed",
        Lamp::NoFlash => "no-flash",
        Lamp::Switching => "switching",
        Lamp::Lit => "lit",
        Lamp::Out => "out",
        Lamp::PutOut => "put-out",
    }
}

/// The drive page's headlight button: "Headlight: Auto · out (light enough)".
pub(crate) fn headlight_label(h: &HeadlightView) -> String {
    format!("Headlight: {} · {}", h.mode.label(), h.state_text())
}

/// The headlight in the status JSON (`/api/status`, `/drive/status`): its switch, whether it
/// is lit (as the camera reports it), why not, and the same as a text; null where there is
/// none.
pub(crate) fn headlight_json(h: Option<&HeadlightView>) -> Value {
    match h {
        None => Value::Null,
        Some(h) => json!({ "mode": h.mode.name(), "lit": h.lit(), "state": lamp_code(h.lamp), "text": h.text(), "label": headlight_label(h) }),
    }
}

/// The Headlight section: the switch as three plain forms' buttons (the one in force
/// pressed), and what is really lit.
pub(super) fn headlight_html(d: &DriveSnapshot) -> String {
    let Some(h) = &d.headlight else {
        return "<p>This car has no headlight to switch here.</p>".into();
    };
    let warn = matches!(h.lamp, Lamp::CameraClosed | Lamp::NoFlash | Lamp::PutOut);
    let mut s = format!(
        "<p{}>Headlight: <b>{}</b> · {}</p><form method=\"post\" action=\"/headlight\"><div class=\"row\" role=\"group\" aria-label=\"Headlight\">",
        if warn { " class=\"warn\"" } else { "" },
        h.mode.label(),
        escape_html(h.state_text())
    );
    for m in TorchMode::ALL {
        let on = m == h.mode;
        let _ = write!(s, "<button name=\"mode\" value=\"{}\"{} aria-pressed=\"{on}\">{}</button>", m.name(), if on { " class=\"on\"" } else { "" }, m.label());
    }
    s += "</div></form>";
    s
}

pub(super) fn calibration_html(d: &DriveSnapshot) -> String {
    let text = if d.camera_calibration.is_empty() { "not reported yet".to_string() } else { d.camera_calibration.clone() };
    format!("<p><b>Calibration</b>: {}</p>", escape_html(&text))
}

/// Where a folder of the app is found from a computer the phone is plugged into over USB:
/// its path from "Android/data/" on (the phone's shared storage shows as the top of the
/// phone). Elsewhere (the desktop stub) the whole path.
pub(super) fn usb_path(dir: &Path) -> String {
    let path = dir.to_string_lossy();
    match path.find("/Android/data/") {
        Some(i) => path[i + 1..].to_string(),
        None => path.into_owned(),
    }
}

/// The page; `note`: more about the result shown (why, and the route form's draft);
/// `camera`: the live camera view's part (`CameraFeed::page_html`).
#[allow(clippy::too_many_arguments)]
pub(super) fn render_page_full(status: &Status, d: &DriveSnapshot, sim: Option<&SimSnapshot>, routes_dir: &Path, outcome: Option<Outcome>, drive_outcome: Option<DriveOutcome>, note: &Note, camera: &str) -> String {
    let track_options = if status.tracks.is_empty() {
        "<option value=\"\">No music on the phone yet (see above)</option>".to_owned()
    } else {
        status
            .tracks
            .iter()
            .map(|t| {
                let selected = if status.track.as_deref() == Some(t.as_str()) { " selected" } else { "" };
                let t = escape_html(t);
                format!("<option value=\"{t}\"{selected}>{t}</option>")
            })
            .collect()
    };
    let now_playing = match (&status.track, status.playing) {
        (Some(track), true) if status.paused => format!("Paused: {}", escape_html(track)),
        (Some(track), true) => format!("Now playing: {}", escape_html(track)),
        _ => "Nothing playing".to_owned(),
    };
    let message = match (drive_outcome, outcome) {
        (Some(d), _) => d.message(),
        (None, Some(o)) => o.message(),
        (None, None) if status.speaking => "Speaking…",
        (None, None) => "Connected",
    };
    let message = if note.why.is_empty() { escape_html(message) } else { format!("{}: {}", escape_html(message), escape_html(&note.why)) };
    let volume = ((status.volume * 100.0).round() as u32).to_string();

    let estop_block = if d.estop {
        "<form method=\"post\" action=\"/drive\"><p class=\"estop-on\">EMERGENCY STOP ENGAGED</p><button class=\"release\" name=\"action\" value=\"release\">Release emergency stop</button><p>Releasing works 3 seconds after the last tap.</p></form>"
    } else {
        "<form method=\"post\" action=\"/drive\"><button class=\"estop\" name=\"action\" value=\"estop\">EMERGENCY STOP</button></form>"
    };

    let routes = list_routes(routes_dir);
    let route_options = if routes.is_empty() {
        "<option value=\"\">No routes yet: add one below</option>".to_owned()
    } else {
        routes
            .iter()
            .map(|r| {
                let sel = if route::same_name(r, d.route.trim_end_matches(REVERSED_SUFFIX)) { " selected" } else { "" };
                let r = escape_html(r);
                format!("<option value=\"{r}\"{sel}>{r}</option>")
            })
            .collect()
    };
    let shown = if d.route.is_empty() { routes.first().cloned() } else { Some(d.route.clone()) };
    let shown_route = shown.as_deref().and_then(|n| load_named_route(routes_dir, n));
    let car = (d.fix && d.latitude.is_finite() && d.longitude.is_finite()).then(|| LatLon::new(d.latitude, d.longitude));
    let (route_map, maps) = match &shown_route {
        Some(r) => (
            route_svg(r, car, d.heading),
            format!(
                "<p><a href=\"{}\" rel=\"noreferrer\" target=\"_blank\">Open '{}' in Google Maps</a> · {} waypoints, {}</p>",
                escape_html(&maps_link(r)),
                escape_html(&r.name),
                r.waypoints.len(),
                fmt_m(r.length_m())
            ),
        ),
        None => (String::new(), String::new()),
    };
    let record_block = if d.recording {
        format!(
            "<p class=\"msg\">Recording: {} waypoints so far. Drive the route with the controller.</p><form method=\"post\" action=\"/record\"><button name=\"action\" value=\"mark\">Mark waypoint here</button> <button class=\"primary\" name=\"action\" value=\"stop\">Stop and save</button> <button name=\"action\" value=\"cancel\">Cancel</button></form>",
            d.recorded_points
        )
    } else {
        "<form method=\"post\" action=\"/record\"><input name=\"name\" placeholder=\"Name of the new route\" maxlength=\"64\" required aria-label=\"Name of the new route\"><button name=\"action\" value=\"start\">Start recording</button></form>".to_owned()
    };
    let delete_block = if routes.is_empty() {
        String::new()
    } else {
        format!(
            "<form method=\"post\" action=\"/drive\"><select name=\"route\" aria-label=\"Route to delete\">{route_options}</select><button name=\"action\" value=\"delete\">Delete route</button></form>"
        )
    };
    let music_toggle = if status.auto_music {
        "<button name=\"music\" value=\"off\">Situation music: ON (turn off)</button>"
    } else {
        "<button name=\"music\" value=\"on\">Situation music: OFF (turn on)</button>"
    };
    let announce_toggle = if status.announcements {
        "<button name=\"announce\" value=\"off\">Announcements: ON (turn off)</button>"
    } else {
        "<button name=\"announce\" value=\"on\">Announcements: OFF (turn on)</button>"
    };
    let mood = match status.mood {
        Some(m) => format!("Driving situation: <b>{}</b> (music folder <code>{}/</code>)", m.folder(), m.folder()),
        None => "Driving situation: unknown".into(),
    };
    let audio_warning = if status.device { "" } else { "<p class=\"warn\">No sound output: the phone's speaker could not be opened. Restart the app.</p>" };
    let drive_disabled = if d.nav_online { "" } else { " disabled" };

    let status_class = if outcome.is_some() || drive_outcome.is_some() { " class=\"notice\"" } else { "" };
    let sim_nav = if sim.is_some() { "<a href=\"#simulator\">Simulator</a>" } else { "" };
    let sim_banner = match sim {
        Some(s) if s.active => "<p class=\"sim\">SIMULATION: no car is driven. The VESC, the GPS and the motion sensors are simulated (see <a href=\"#simulator\">Simulator</a>).</p>",
        _ => "",
    };
    let simulator = sim.map(|s| simulator_html(s, &routes)).unwrap_or_default();

    fill_template(
        PAGE_TEMPLATE,
        &[
            ("sim_banner", sim_banner),
            ("simulator", &simulator),
            ("estop_block", estop_block),
            ("drive_status", &drive_status_html(d, sim.is_some_and(|s| s.active))),
            ("route_options", &route_options),
            ("drive_disabled", drive_disabled),
            ("route_map", &route_map),
            ("maps_link", &maps),
            ("record_block", &record_block),
            ("record_spacing", &record_spacing_text(d.record_spacing)),
            ("delete_block", &delete_block),
            ("seen", &seen_html(d)),
            ("lidar", &lidar_html(d)),
            ("camera_feed", camera),
            ("camera_calibration", &calibration_html(d)),
            ("headlight", &headlight_html(d)),
            ("sensors", &sensors_html(d)),
            ("track_options", &track_options),
            ("now_playing", &now_playing),
            ("music_toggle", music_toggle),
            ("announce_toggle", announce_toggle),
            ("mood", &mood),
            ("audio_warning", audio_warning),
            ("volume", &volume),
            ("music_folder", &escape_html(&usb_path(&status.music_dir))),
            ("routes_folder", &escape_html(&usb_path(routes_dir))),
            ("status", &message),
            ("route_name", &escape_html(&note.name)),
            ("route_text", &escape_html(&note.text)),
            ("status_class", status_class),
            ("sim_nav", sim_nav),
        ],
    )
}
