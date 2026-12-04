//! Routes: a named list of GPS waypoints, read from what mapping tools export.
//!
//! Accepted inputs (detected from the content, not the file name):
//! * **GPX** 1.0/1.1: track points (`trkpt`), else route points (`rtept`), else waypoints
//!   (`wpt`). What `robocar-navigator` records, and what most GPS tools export.
//! * **KML** (Google My Maps, Google Earth): the coordinates of every `LineString` in
//!   document order, else of `gx:Track`, else every `Point` (placemark) in order.
//! * **GeoJSON**: `LineString`/`MultiLineString` coordinates, else `Point`s.
//! * **Google Maps links** with coordinates: directions
//!   (`google.com/maps/dir/32.88,-117.23/32.881,-117.234/...`, including stops given by
//!   name, whose coordinates are in the link's `data=` part), `?api=1&origin=..&waypoints=
//!   ..|..&destination=..`, and single places (`/@lat,lon` or `?q=lat,lon`). Directions
//!   links carry only the stops, not the road between them: the car drives straight from
//!   stop to stop, so add stops at every turn.
//! * **Text**: one `lat,lon` per line (commas, semicolons, tabs or spaces; `#` comments
//!   and a header line are skipped).

use crate::geo::{distance_m, LatLon};

#[derive(Clone, Debug, PartialEq)]
pub struct Route {
    pub name: String,
    pub waypoints: Vec<LatLon>,
}

impl Route {
    pub fn new(name: &str, waypoints: Vec<LatLon>) -> Self {
        Route { name: name.to_string(), waypoints }
    }

    /// Total length along the waypoints, metres.
    pub fn length_m(&self) -> f64 {
        self.waypoints.windows(2).map(|w| distance_m(w[0], w[1])).sum()
    }

    /// Drop invalid points and points within `min_spacing` m of the previous one.
    pub fn cleaned(mut self, min_spacing: f64) -> Self {
        let mut out: Vec<LatLon> = Vec::with_capacity(self.waypoints.len());
        for p in self.waypoints.into_iter().filter(LatLon::is_valid) {
            if out.last().is_none_or(|&q| distance_m(q, p) >= min_spacing) {
                out.push(p);
            }
        }
        self.waypoints = out;
        self
    }

    /// The route driven the other way (back to the start).
    pub fn reversed(&self) -> Self {
        let mut r = self.clone();
        r.waypoints.reverse();
        // Back again is the route itself, not "x (reversed) (reversed)".
        r.name = match self.name.strip_suffix(" (reversed)") {
            Some(name) => name.to_string(),
            None => format!("{} (reversed)", self.name),
        };
        r
    }

    /// GPX 1.1 with one track: what the navigator stores.
    pub fn to_gpx(&self) -> String {
        let mut s = String::from(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"robocar\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n",
        );
        s += &format!("  <trk>\n    <name>{}</name>\n    <trkseg>\n", xml_escape(&self.name));
        for p in &self.waypoints {
            s += &format!("      <trkpt lat=\"{:.8}\" lon=\"{:.8}\"/>\n", p.lat, p.lon);
        }
        s += "    </trkseg>\n  </trk>\n</gpx>\n";
        s
    }
}

/// Parse a route from any of the supported formats. `name` is used unless the file
/// names the route itself.
pub fn parse(text: &str, name: &str) -> Result<Route, String> {
    let t = text.trim_start_matches('\u{feff}').trim();
    if t.is_empty() {
        return Err("empty route".into());
    }
    let (found_name, points, what) = if t.starts_with('<') {
        if t.contains("<kml") || t.contains("<Placemark") {
            let (n, p) = parse_kml(t);
            (n, p, "KML")
        } else {
            let (n, p) = parse_gpx(t);
            (n, p, "GPX")
        }
    } else if t.starts_with('{') {
        (None, parse_geojson(t)?, "GeoJSON")
    } else if t.starts_with("http") || t.contains("google.") || t.contains("goo.gl") {
        (None, parse_google_url(t)?, "Google Maps link")
    } else {
        (None, parse_text(t), "coordinate list")
    };
    let route = Route::new(
        found_name.filter(|n| !n.trim().is_empty()).as_deref().unwrap_or(name),
        points,
    )
    .cleaned(0.05);
    if route.waypoints.is_empty() {
        return Err(format!("no valid coordinates found in the {what}"));
    }
    Ok(route)
}

/// A route name made safe as a file name: letters, digits, `-`, `_`, `.` and spaces
/// (as `_`), at most 64 characters, never starting with a dot.
pub fn sanitize_name(name: &str) -> Option<String> {
    let s: String = name
        .trim()
        .chars()
        .map(|c| if c == ' ' { '_' } else { c })
        .filter(|c| c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | '.'))
        .take(64)
        .collect();
    let s = s.trim_start_matches('.').to_string();
    let s = s.strip_suffix(".gpx").map(str::to_string).unwrap_or(s);
    (!s.is_empty()).then_some(s)
}

fn xml_escape(s: &str) -> String {
    s.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;").replace('"', "&quot;")
}

fn xml_unescape(s: &str) -> String {
    s.replace("&lt;", "<").replace("&gt;", ">").replace("&quot;", "\"").replace("&apos;", "'").replace("&amp;", "&")
}

/// Start positions of `<tag` (followed by whitespace, `>` or `/`), ignoring `<tagfoo`.
fn tag_starts(xml: &str, tag: &str) -> Vec<usize> {
    let open = format!("<{tag}");
    xml.match_indices(open.as_str())
        .map(|(i, _)| i)
        .filter(|&i| xml[i + open.len()..].chars().next().is_some_and(|c| c.is_whitespace() || c == '>' || c == '/'))
        .collect()
}

/// The attribute `name` of the element starting at `start`.
fn attr(xml: &str, start: usize, name: &str) -> Option<String> {
    let end = start + xml[start..].find('>')?;
    let tag = &xml[start..end];
    let mut rest = tag;
    while let Some(i) = rest.find(name) {
        let before_ok = rest[..i].chars().last().is_some_and(char::is_whitespace);
        let after = rest[i + name.len()..].trim_start();
        if before_ok {
            if let Some(after) = after.strip_prefix('=') {
                let after = after.trim_start();
                let q = after.chars().next()?;
                if q == '"' || q == '\'' {
                    let v = &after[1..];
                    return Some(xml_unescape(&v[..v.find(q)?]));
                }
            }
        }
        rest = &rest[i + name.len()..];
    }
    None
}

/// The text between `<tag ...>` and `</tag>` for each such element in `xml`.
fn elements<'a>(xml: &'a str, tag: &'a str) -> Vec<&'a str> {
    let close = format!("</{tag}>");
    tag_starts(xml, tag)
        .into_iter()
        .filter_map(|i| {
            let body = i + xml[i..].find('>')? + 1;
            if xml[..body].ends_with("/>") {
                return Some("");
            }
            let end = body + xml[body..].find(&close)?;
            Some(&xml[body..end])
        })
        .collect()
}

fn first_text(xml: &str, tag: &str) -> Option<String> {
    elements(xml, tag).first().map(|s| {
        let s = s.trim();
        let s = s.strip_prefix("<![CDATA[").and_then(|s| s.strip_suffix("]]>")).unwrap_or(s);
        xml_unescape(s.trim())
    })
}

fn parse_gpx(xml: &str) -> (Option<String>, Vec<LatLon>) {
    let name = first_text(xml, "name");
    for tag in ["trkpt", "rtept", "wpt"] {
        let pts: Vec<LatLon> = tag_starts(xml, tag)
            .into_iter()
            .filter_map(|i| {
                let lat = attr(xml, i, "lat")?.trim().parse().ok()?;
                let lon = attr(xml, i, "lon")?.trim().parse().ok()?;
                Some(LatLon::new(lat, lon))
            })
            .collect();
        if !pts.is_empty() {
            return (name, pts);
        }
    }
    (name, Vec::new())
}

/// KML coordinates: `lon,lat[,alt]` tuples separated by whitespace.
fn kml_coords(s: &str) -> Vec<LatLon> {
    s.split_whitespace()
        .filter_map(|tuple| {
            let mut it = tuple.split(',');
            let lon = it.next()?.trim().parse().ok()?;
            let lat = it.next()?.trim().parse().ok()?;
            Some(LatLon::new(lat, lon))
        })
        .collect()
}

fn parse_kml(xml: &str) -> (Option<String>, Vec<LatLon>) {
    // The document's name, else the first placemark's.
    let name = elements(xml, "Document").first().and_then(|d| {
        let head = &d[..d.find("<Placemark").unwrap_or(d.len())];
        first_text(head, "name")
    });
    let name = name.or_else(|| first_text(xml, "name"));
    let lines: Vec<LatLon> = elements(xml, "LineString")
        .into_iter()
        .flat_map(|ls| elements(ls, "coordinates").into_iter().flat_map(kml_coords).collect::<Vec<_>>())
        .collect();
    if !lines.is_empty() {
        return (name, lines);
    }
    let track: Vec<LatLon> = elements(xml, "gx:coord")
        .into_iter()
        .filter_map(|c| {
            let mut it = c.split_whitespace();
            let lon: f64 = it.next()?.parse().ok()?;
            let lat: f64 = it.next()?.parse().ok()?;
            Some(LatLon::new(lat, lon))
        })
        .collect();
    if !track.is_empty() {
        return (name, track);
    }
    let points = elements(xml, "Point")
        .into_iter()
        .flat_map(|p| elements(p, "coordinates").into_iter().flat_map(kml_coords).collect::<Vec<_>>())
        .collect();
    (name, points)
}

fn parse_geojson(text: &str) -> Result<Vec<LatLon>, String> {
    let v: serde_json::Value = serde_json::from_str(text).map_err(|e| format!("GeoJSON: {e}"))?;
    let mut lines = Vec::new();
    let mut points = Vec::new();
    collect_geojson(&v, &mut lines, &mut points);
    Ok(if lines.is_empty() { points } else { lines })
}

fn collect_geojson(v: &serde_json::Value, lines: &mut Vec<LatLon>, points: &mut Vec<LatLon>) {
    let pos = |c: &serde_json::Value| -> Option<LatLon> {
        let a = c.as_array()?;
        Some(LatLon::new(a.get(1)?.as_f64()?, a.first()?.as_f64()?))
    };
    match v.get("type").and_then(|t| t.as_str()) {
        Some("FeatureCollection") => {
            for f in v.get("features").and_then(|f| f.as_array()).into_iter().flatten() {
                collect_geojson(f, lines, points);
            }
        }
        Some("Feature") => {
            if let Some(g) = v.get("geometry") {
                collect_geojson(g, lines, points);
            }
        }
        Some("GeometryCollection") => {
            for g in v.get("geometries").and_then(|g| g.as_array()).into_iter().flatten() {
                collect_geojson(g, lines, points);
            }
        }
        Some("LineString") | Some("MultiPoint") => {
            let target = if v["type"] == "LineString" { &mut *lines } else { &mut *points };
            target.extend(v["coordinates"].as_array().into_iter().flatten().filter_map(pos));
        }
        Some("MultiLineString") => {
            for l in v["coordinates"].as_array().into_iter().flatten() {
                lines.extend(l.as_array().into_iter().flatten().filter_map(pos));
            }
        }
        Some("Point") => points.extend(pos(&v["coordinates"])),
        _ => {}
    }
}

fn percent_decode(s: &str) -> String {
    let b = s.as_bytes();
    let mut out = Vec::with_capacity(b.len());
    let mut i = 0;
    while i < b.len() {
        match b[i] {
            b'+' => out.push(b' '),
            b'%' if i + 2 < b.len() => {
                match u8::from_str_radix(std::str::from_utf8(&b[i + 1..i + 3]).unwrap_or("zz"), 16) {
                    Ok(v) => {
                        out.push(v);
                        i += 2;
                    }
                    Err(_) => out.push(b'%'),
                }
            }
            c => out.push(c),
        }
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

/// "lat,lon" (spaces allowed), as Google Maps writes coordinates.
fn latlon_pair(s: &str) -> Option<LatLon> {
    let s = s.trim().trim_start_matches('@');
    let mut it = s.split(',');
    let lat: f64 = it.next()?.trim().parse().ok()?;
    let lon: f64 = it.next()?.trim().parse().ok()?;
    let p = LatLon::new(lat, lon);
    p.is_valid().then_some(p)
}

/// The stops of a directions link as its `data=` part lists them: the coordinates Google
/// keeps for a stop, or `None` for a stop without any (one given as coordinates in the
/// path, usually).
///
/// The part is a tree written flat, `!<field><type><value>`, where an `m` entry says how
/// many of the entries after it belong to it. Directions are `!4m..!4m..` holding one
/// `!1m..` per stop, with the stop's position as `!1d<lon>!2d<lat>` somewhere inside.
fn data_stops(url: &str) -> Option<Vec<Option<LatLon>>> {
    let data = url.split("data=").nth(1)?.split(['/', '?', '&', '#']).next()?;
    let entries: Vec<(&str, char, &str)> = data
        .split('!')
        .filter(|e| !e.is_empty())
        .map(|e| {
            let i = e.find(|c: char| !c.is_ascii_digit())?;
            let kind = e[i..].chars().next()?;
            Some((&e[..i], kind, &e[i + kind.len_utf8()..]))
        })
        .collect::<Option<_>>()?;
    let is = |i: usize, field: &str, kind: char| entries.get(i).is_some_and(|e| e.0 == field && e.1 == kind);
    let directions = (0..entries.len()).find(|&i| is(i, "4", 'm') && is(i + 1, "4", 'm'))? + 1;
    let end = (directions + 1 + entries[directions].2.parse::<usize>().ok()?).min(entries.len());
    let mut stops = Vec::new();
    let mut i = directions + 1;
    while i < end {
        if entries[i].1 != 'm' {
            i += 1;
            continue;
        }
        let last = (i + 1 + entries[i].2.parse::<usize>().ok()?).min(end);
        if entries[i].0 == "1" {
            let number = |field: &str| entries[i + 1..last].iter().find(|e| e.0 == field && e.1 == 'd').and_then(|e| e.2.parse::<f64>().ok());
            stops.push(match (number("2"), number("1")) {
                (Some(lat), Some(lon)) => Some(LatLon::new(lat, lon)),
                _ => None,
            });
        }
        i = last;
    }
    Some(stops)
}

fn parse_google_url(url: &str) -> Result<Vec<LatLon>, String> {
    let url = url.split_whitespace().next().unwrap_or("");
    if url.contains("goo.gl") || url.contains("maps.app") {
        return Err("short links cannot be expanded on the car: open the link in a browser and copy the full google.com/maps address".into());
    }
    let (path, query) = url.split_once('?').unwrap_or((url, ""));
    let params: Vec<(String, String)> = query
        .split('&')
        .filter_map(|kv| kv.split_once('=').map(|(k, v)| (k.to_string(), percent_decode(v))))
        .collect();
    let param = |k: &str| params.iter().find(|(key, _)| key == k).map(|(_, v)| v.clone());

    // ?api=1&origin=..&waypoints=a|b&destination=..
    if let Some(dest) = param("destination") {
        let mut stops: Vec<String> = param("origin").into_iter().collect();
        stops.extend(param("waypoints").map(|w| w.split('|').map(str::to_string).collect::<Vec<_>>()).unwrap_or_default());
        stops.push(dest);
        let pts: Option<Vec<LatLon>> = stops.iter().map(|s| latlon_pair(s)).collect();
        return pts.ok_or_else(|| "the link names places instead of coordinates; use coordinates (long-press the map in Google Maps to get them)".into());
    }

    // The coordinates of named places, in order, from the data= part: !1d<lon>!2d<lat>.
    let mut named = Vec::new();
    let mut rest = url;
    while let Some(i) = rest.find("!1d") {
        rest = &rest[i + 3..];
        let lon: Option<f64> = rest.split('!').next().and_then(|v| v.parse().ok());
        let lat: Option<f64> = rest.find("!2d").and_then(|j| rest[j + 3..].split(['!', '/', '?']).next()?.parse().ok());
        if let (Some(lon), Some(lat)) = (lon, lat) {
            named.push(LatLon::new(lat, lon));
        }
    }

    if let Some(dir) = path.split("/dir/").nth(1) {
        let stops: Vec<String> = dir
            .split('/')
            .take_while(|seg| !seg.starts_with('@') && !seg.starts_with("data="))
            .filter(|seg| !seg.is_empty() && !seg.starts_with("am="))
            .map(percent_decode)
            .collect();
        // The data part stop by stop, if it can be read that way. Otherwise the coordinates
        // found in it go, in order, to the stops that have none in the path.
        let by_stop = data_stops(url).filter(|d| d.len() == stops.len());
        let mut named = named.into_iter();
        let mut pts = Vec::new();
        for (i, stop) in stops.iter().enumerate() {
            let p = latlon_pair(stop).or_else(|| match &by_stop {
                Some(d) => d[i],
                None => named.next(),
            });
            match p {
                Some(p) => pts.push(p),
                None => return Err(format!("no coordinates for the stop '{stop}' in the link")),
            }
        }
        if pts.is_empty() {
            return Err("the directions link has no stops".into());
        }
        return Ok(pts);
    }
    // One place: ?q=lat,lon, /place/.../@lat,lon or /@lat,lon.
    if let Some(p) = param("q").or_else(|| param("query")).and_then(|q| latlon_pair(&q)) {
        return Ok(vec![p]);
    }
    // A place link carries the place itself as !3d<lat>!4d<lon>. Its @lat,lon is the
    // middle of the map on the screen: tens of metres from the pin whenever the side
    // panel is open or the map has been moved.
    let pin = url.rfind("!3d").and_then(|i| {
        let mut it = url[i + 3..].split('!');
        let lat: f64 = it.next()?.parse().ok()?;
        let lon: f64 = it.next()?.strip_prefix("4d")?.split(['/', '?', '&', '#']).next()?.parse().ok()?;
        Some(LatLon::new(lat, lon)).filter(LatLon::is_valid)
    });
    if let Some(p) = pin {
        return Ok(vec![p]);
    }
    if let Some(p) = named.first() {
        return Ok(vec![*p]);
    }
    // A dropped pin without a data part: the pin is the path segment, "@" still the map.
    let segment = |tag: &str| path.split(tag).nth(1).and_then(|s| s.split('/').next()).map(percent_decode);
    if let Some(p) = segment("/place/").or_else(|| segment("/search/")).and_then(|s| latlon_pair(&s)) {
        return Ok(vec![p]);
    }
    if let Some(at) = path.split('/').find(|s| s.starts_with('@')).and_then(latlon_pair) {
        return Ok(vec![at]);
    }
    Err("no coordinates found in the link".into())
}

fn parse_text(t: &str) -> Vec<LatLon> {
    t.lines()
        .filter_map(|line| {
            let line = line.split('#').next()?.trim();
            let nums: Vec<f64> = line
                .split(|c: char| c == ',' || c == ';' || c.is_whitespace())
                .filter(|s| !s.is_empty())
                .map_while(|s| s.parse().ok())
                .collect();
            if nums.len() < 2 {
                return None;
            }
            // "lon,lat" is only recognisable when the first number cannot be a latitude.
            let (lat, lon) = if nums[0].abs() > 90.0 && nums[1].abs() <= 90.0 { (nums[1], nums[0]) } else { (nums[0], nums[1]) };
            Some(LatLon::new(lat, lon))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: LatLon, lat: f64, lon: f64) -> bool {
        (a.lat - lat).abs() < 1e-9 && (a.lon - lon).abs() < 1e-9
    }

    #[test]
    fn gpx_track_round_trip() {
        let r = Route::new("loop", vec![LatLon::new(32.88, -117.234), LatLon::new(32.881, -117.235)]);
        let back = parse(&r.to_gpx(), "x").unwrap();
        assert_eq!(back.name, "loop");
        assert_eq!(back.waypoints.len(), 2);
        assert!(close(back.waypoints[1], 32.881, -117.235));
    }

    #[test]
    fn gpx_route_points_and_quotes() {
        let gpx = "<?xml version='1.0'?><gpx><rte><name>A &amp; B</name><rtept lon='-117.1' lat='32.7'><ele>3</ele></rtept>\
                   <rtept lat=\"32.71\" lon=\"-117.11\"/></rte></gpx>";
        let r = parse(gpx, "x").unwrap();
        assert_eq!(r.name, "A & B");
        assert_eq!(r.waypoints.len(), 2);
        assert!(close(r.waypoints[0], 32.7, -117.1));
    }

    #[test]
    fn google_my_maps_kml() {
        let kml = r#"<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2"><Document><name>Campus run</name>
<Folder><name>Layer</name>
<Placemark><name>Start</name><Point><coordinates>-117.2,32.8,0</coordinates></Point></Placemark>
<Placemark><name>Line 1</name><LineString><tessellate>1</tessellate><coordinates>
  -117.2340,32.8801,0
  -117.2345,32.8805,0 -117.2350,32.8810,0
</coordinates></LineString></Placemark></Folder></Document></kml>"#;
        let r = parse(kml, "x").unwrap();
        assert_eq!(r.name, "Campus run");
        assert_eq!(r.waypoints.len(), 3, "the LineString wins over the placemark");
        assert!(close(r.waypoints[2], 32.8810, -117.2350));
    }

    #[test]
    fn kml_points_only() {
        let kml = "<kml><Document><Placemark><Point><coordinates>-117.1,32.7</coordinates></Point></Placemark>\
                   <Placemark><Point><coordinates>-117.2,32.8</coordinates></Point></Placemark></Document></kml>";
        let r = parse(kml, "pts").unwrap();
        assert_eq!(r.name, "pts");
        assert_eq!(r.waypoints.len(), 2);
    }

    #[test]
    fn geojson_line() {
        let j = r#"{"type":"FeatureCollection","features":[{"type":"Feature","properties":{},
            "geometry":{"type":"LineString","coordinates":[[-117.1,32.7],[-117.2,32.8]]}},
            {"type":"Feature","geometry":{"type":"Point","coordinates":[-117.3,32.9]}}]}"#;
        let r = parse(j, "g").unwrap();
        assert_eq!(r.waypoints.len(), 2);
        assert!(close(r.waypoints[1], 32.8, -117.2));
    }

    #[test]
    fn google_directions_links() {
        let url = "https://www.google.com/maps/dir/32.8801,-117.2340/32.8812,+-117.2351/@32.88,-117.23,17z/data=!3m1!4b1";
        let r = parse(url, "g").unwrap();
        assert_eq!(r.waypoints.len(), 2);
        assert!(close(r.waypoints[1], 32.8812, -117.2351));

        let named = "https://www.google.com/maps/dir/32.8801,-117.2340/Geisel+Library/@32.88,-117.23,17z/data=!4m9!4m8!1m0!1m5!1m1!1s0x80dc06c3:0x1!2m2!1d-117.2375!2d32.8811!3e2";
        let r = parse(named, "g").unwrap();
        assert_eq!(r.waypoints.len(), 2);
        assert!(close(r.waypoints[1], 32.8811, -117.2375));

        let api = "https://www.google.com/maps/dir/?api=1&origin=32.88,-117.23&waypoints=32.881,-117.231%7C32.882,-117.232&destination=32.883,-117.233";
        let r = parse(api, "g").unwrap();
        assert_eq!(r.waypoints.len(), 4);
        assert!(close(r.waypoints[2], 32.882, -117.232));

        assert!(parse("https://maps.app.goo.gl/abc", "g").unwrap_err().contains("short links"));
        let place = parse("https://www.google.com/maps/@32.8801,-117.2340,18z", "g").unwrap();
        assert_eq!(place.waypoints.len(), 1);
    }

    /// A stop set by a pin keeps its coordinates in the data part too. Counting those as
    /// the next named stop's gave every later stop the coordinates of the one before:
    /// here the library got the pin's position and the route was a single point.
    #[test]
    fn google_directions_with_pins_and_names() {
        let mixed = "https://www.google.com/maps/dir/41.8401,-88.2573/Wilson+Hall/Ramsey+Auditorium/@41.84,-88.257,17z/data=!3m1!4b1!4m20!4m19!1m3!2m2!1d-88.2573!2d41.8401!1m5!1m1!1s0x880e:0x1!2m2!1d-88.2619!2d41.8389!1m5!1m1!1s0x880e:0x2!2m2!1d-88.2631!2d41.8384!3e2";
        let r = parse(mixed, "g").unwrap();
        assert_eq!(r.waypoints.len(), 3);
        assert!(close(r.waypoints[0], 41.8401, -88.2573));
        assert!(close(r.waypoints[1], 41.8389, -88.2619), "{:?}", r.waypoints[1]);
        assert!(close(r.waypoints[2], 41.8384, -88.2631));

        // A pin written as degrees, minutes and seconds in the path: its position is in the data.
        let dms = "https://www.google.com/maps/dir/41%C2%B050'24.4%22N+88%C2%B015'26.3%22W/41.8389,-88.2619/@41.84,-88.257,17z/data=!4m7!4m6!1m3!2m2!1d-88.2573!2d41.8401!1m0!3e2";
        let r = parse(dms, "g").unwrap();
        assert_eq!(r.waypoints.len(), 2);
        assert!(close(r.waypoints[0], 41.8401, -88.2573));
        assert!(close(r.waypoints[1], 41.8389, -88.2619));

        // A named stop without coordinates anywhere is an error, not a guess.
        let lost = "https://www.google.com/maps/dir/41.8401,-88.2573/Wilson+Hall/data=!4m3!4m2!1m0!1m0";
        assert!(parse(lost, "g").unwrap_err().contains("Wilson Hall"));
    }

    /// The `@lat,lon` of a place link is the middle of the screen, not the place.
    #[test]
    fn google_place_link_is_the_pin() {
        let url = "https://www.google.com/maps/place/41%C2%B050'24.4%22N+88%C2%B015'26.3%22W/@41.8405,-88.2601,17z/data=!3m1!4b1!4m4!3m3!8m2!3d41.8401!4d-88.2573?entry=ttu";
        let r = parse(url, "g").unwrap();
        assert_eq!(r.waypoints.len(), 1);
        assert!(close(r.waypoints[0], 41.8401, -88.2573), "{:?}", r.waypoints[0]);

        // The same with the map moved 1.6 km away from the place.
        let panned = "https://www.google.com/maps/place/Geisel+Library/@32.8700,-117.2500,15z/data=!3m1!4b1!4m6!3m5!1s0x0:0x0!8m2!3d32.8810946!4d-117.2375732!16zL20vMDJfcGM?entry=ttu";
        assert!(close(parse(panned, "g").unwrap().waypoints[0], 32.8810946, -117.2375732));
        // A pin given as coordinates in the path, with no data part at all.
        for pin in ["https://www.google.com/maps/place/32.8805,-117.2345/@32.8700,-117.2500,15z", "https://www.google.com/maps/search/32.8805,+-117.2345/@32.8700,-117.2500,15z"] {
            let r = parse(pin, "g").unwrap();
            assert_eq!(r.waypoints.len(), 1);
            assert!(close(r.waypoints[0], 32.8805, -117.2345), "{pin}: {:?}", r.waypoints[0]);
        }
        // A place by name with nothing but the map position: that is all there is.
        let named = "https://www.google.com/maps/place/Geisel+Library/@32.8811,-117.2376,17z";
        assert!(close(parse(named, "g").unwrap().waypoints[0], 32.8811, -117.2376));
    }

    /// Google My Maps, "Export as KML", as the file comes: styles first (with a `$[name]`
    /// template in them), layers as folders, lines and pins mixed, CRLF line ends.
    #[test]
    fn google_my_maps_export_as_written() {
        let kml = r##"<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2">
  <Document>
    <name>Car park laps</name>
    <description/>
    <Style id="line-000000-1200-nodesc-normal">
      <LineStyle><color>ff000000</color><width>1.2</width></LineStyle>
      <BalloonStyle><text><![CDATA[<h3>$[name]</h3>]]></text></BalloonStyle>
    </Style>
    <Folder>
      <name>Untitled layer</name>
      <Placemark>
        <name>Point 1</name>
        <styleUrl>#icon-1899-0288D1-nodesc</styleUrl>
        <Point>
          <coordinates>
            -88.2570000,41.8405000,0
          </coordinates>
        </Point>
      </Placemark>
      <Placemark>
        <name>Line 2</name>
        <styleUrl>#line-000000-1200-nodesc</styleUrl>
        <LineString>
          <tessellate>1</tessellate>
          <coordinates>
            -88.2573100,41.8401200,0
            -88.2571400,41.8403300,0
            -88.2569000,41.8403900,0
          </coordinates>
        </LineString>
      </Placemark>
    </Folder>
    <Folder>
      <name>Way back</name>
      <Placemark>
        <name>Line 3</name>
        <LineString><tessellate>1</tessellate><coordinates>-88.2569000,41.8403900,0 -88.2573100,41.8401200,0</coordinates></LineString>
      </Placemark>
    </Folder>
  </Document>
</kml>
"##
        .replace('\n', "\r\n");
        let r = parse(&format!("\u{feff}{kml}"), "x").unwrap();
        assert_eq!(r.name, "Car park laps");
        // Both lines in document order; the point where they meet once; the pin not at all.
        assert_eq!(r.waypoints.len(), 4);
        assert!(close(r.waypoints[0], 41.84012, -88.25731));
        assert!(close(r.waypoints[2], 41.84039, -88.2569));
        assert!(close(r.waypoints[3], 41.84012, -88.25731));
        assert!((r.length_m() - 93.6).abs() < 0.5, "{}", r.length_m());
    }

    /// A long recording (a phone logging every second for two days) is read in a moment.
    #[test]
    fn a_huge_gpx_is_read() {
        let mut gpx = String::from("<?xml version=\"1.0\"?><gpx version=\"1.1\"><trk><name>long</name><trkseg>\n");
        for i in 0..200_000 {
            gpx += &format!("<trkpt lat=\"{:.7}\" lon=\"{:.7}\"><ele>227.1</ele><time>2026-01-01T00:00:00Z</time></trkpt>\n", 41.84 + i as f64 * 1e-6, -88.25);
        }
        gpx += "</trkseg></trk></gpx>";
        let t = std::time::Instant::now();
        let r = parse(&gpx, "x").unwrap();
        assert_eq!(r.waypoints.len(), 200_000);
        assert!((r.length_m() - 22_226.0).abs() < 30.0, "{}", r.length_m());
        assert!(t.elapsed().as_secs_f64() < 5.0, "{:?}", t.elapsed());
    }

    #[test]
    fn there_and_back_keeps_the_name() {
        let r = Route::new("lap", vec![LatLon::new(41.84, -88.25), LatLon::new(41.841, -88.25)]);
        assert_eq!(r.reversed().name, "lap (reversed)");
        assert_eq!(r.reversed().reversed(), r);
    }

    #[test]
    fn text_lists() {
        let t = "latitude,longitude\n32.88, -117.23 # start\n\n32.881;-117.231\n-117.232 32.882\n";
        let r = parse(t, "t").unwrap();
        assert_eq!(r.waypoints.len(), 3);
        assert!(close(r.waypoints[2], 32.882, -117.232), "lon,lat swapped back");
        assert!(parse("hello", "t").is_err());
    }

    #[test]
    fn cleaning_and_names() {
        let p = LatLon::new(32.88, -117.23);
        let r = Route::new("r", vec![p, p, LatLon::new(0.0, 0.0), LatLon::new(32.8801, -117.23)]).cleaned(0.05);
        assert_eq!(r.waypoints.len(), 2);
        assert!((r.length_m() - 11.09).abs() < 0.1);
        assert_eq!(sanitize_name(" My route.gpx").as_deref(), Some("My_route"));
        assert_eq!(sanitize_name("../../etc/passwd").as_deref(), Some("etcpasswd"));
        assert_eq!(sanitize_name("..."), None);
    }
}
