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
//!
//! Every position in the file must be one: a line, a point or a stop that cannot be read
//! as a valid latitude and longitude (a word, `NaN`, out of range, `0,0`) refuses the
//! whole file, with a message naming it, as a directions link with a stop it cannot place
//! always did. Skipping it would drive another route than the one drawn. A route needs at
//! least 2 different points; one place to drive to is a destination ([`parse_destination`],
//! the website's "Drive straight there").

use crate::geo::{distance_m, LatLon};
use unicode_normalization::UnicodeNormalization;

/// What [`Route::reversed`] adds to the name of a route ("loop (reversed)").
pub const REVERSED_SUFFIX: &str = " (reversed)";

/// The name of the route the navigator makes for `goto` (the website's "Drive straight
/// there"): from where the car is to one place.
pub const GOTO_ROUTE: &str = "goto";

/// The most bytes (UTF-8) of a route's name as a file name. The page's name field takes 64
/// characters, which is at most 192 bytes: every name it sends is kept whole. With the
/// extension it stays far below what ext4 (255 bytes) and FAT (255 UTF-16 units) allow.
pub const MAX_NAME_BYTES: usize = 192;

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
        r.name = match self.name.strip_suffix(REVERSED_SUFFIX) {
            Some(name) => name.to_string(),
            None => format!("{}{REVERSED_SUFFIX}", self.name),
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

/// What a file or a link gives: the positions in it, in order, the name it gives itself
/// (if any), and what it is (for messages).
struct Read {
    name: Option<String>,
    points: Vec<LatLon>,
    what: &'static str,
}

/// Why `p` is not a position the car can drive to, if it is not one.
fn invalid(p: LatLon) -> Option<&'static str> {
    if !p.lat.is_finite() || !p.lon.is_finite() {
        Some("latitude and longitude must be numbers")
    } else if p.lat.abs() > 90.0 || p.lon.abs() > 180.0 {
        Some("latitude must be within ±90 and longitude within ±180")
    } else if !p.is_valid() {
        Some("0,0 is what a GPS without a fix reports, not a place")
    } else {
        None
    }
}

/// `text` as it is quoted in a message: on one line, and not too long.
fn quoted(text: &str) -> String {
    let one_line: String = text.trim().chars().map(|c| if c.is_control() { ' ' } else { c }).collect();
    match one_line.char_indices().nth(40) {
        Some((i, _)) => format!("'{}…'", &one_line[..i]),
        None => format!("'{one_line}'"),
    }
}

/// The positions in `text`, in whatever accepted format it is.
fn read(text: &str) -> Result<Read, String> {
    let t = text.trim_start_matches('\u{feff}').trim();
    if t.is_empty() {
        return Err("empty route".into());
    }
    // XML, but not a link in angle brackets (as mail and chat programs write them).
    let read = if t.starts_with('<') && !t.starts_with("<http") {
        if t.contains("<kml") || t.contains("<Placemark") {
            let (name, points) = parse_kml(t)?;
            Read { name, points, what: "KML" }
        } else {
            let (name, points) = parse_gpx(t)?;
            Read { name, points, what: "GPX" }
        }
    } else if t.starts_with('{') {
        Read { name: None, points: parse_geojson(t)?, what: "GeoJSON" }
    } else if t.starts_with("http") || t.contains("google.") || t.contains("goo.gl") {
        match parse_google_url(t) {
            Ok(points) => Read { name: None, points, what: "Google Maps link" },
            // No link after all: a list of coordinates that names Google in a comment.
            Err(e) if !t.contains("http") && !t.contains("goo.gl") => match parse_text(t) {
                Ok(points) => Read { name: None, points, what: "coordinate list" },
                Err(text_error) if t.lines().filter(|l| !l.trim().is_empty()).count() > 1 => return Err(text_error),
                Err(_) => return Err(e),
            },
            Err(e) => return Err(e),
        }
    } else {
        Read { name: None, points: parse_text(t)?, what: "coordinate list" }
    };
    // Each format checks its own positions; this is for those a link carries in its data.
    for (i, p) in read.points.iter().enumerate() {
        if let Some(why) = invalid(*p) {
            return Err(format!("{}, point {}: {why}", read.what, i + 1));
        }
    }
    Ok(read)
}

/// Parse a route from any of the supported formats. `name` is used unless the file
/// names the route itself. A position that cannot be read refuses the file (the message
/// names it), and so does a route of fewer than 2 different points.
pub fn parse(text: &str, name: &str) -> Result<Route, String> {
    let Read { name: found_name, points, what } = read(text)?;
    let route = Route::new(found_name.filter(|n| !n.trim().is_empty()).as_deref().unwrap_or(name), points).cleaned(0.05);
    match route.waypoints.len() {
        0 => Err(format!("no valid coordinates found in the {what}")),
        1 => Err(format!("a route needs at least 2 different points, and the {what} has only one (to drive to one place, use 'Drive straight there')")),
        _ => Ok(route),
    }
}

/// The place to drive to that `text` gives (the website's "Drive straight there"): one
/// position, a place link, or the last stop of a route or a directions link. As strict
/// as [`parse`] about every position in it.
pub fn parse_destination(text: &str) -> Result<LatLon, String> {
    let Read { points, what, .. } = read(text)?;
    points.last().copied().ok_or_else(|| format!("no valid coordinates found in the {what}"))
}

/// Characters a file name cannot have on Android's shared storage (FAT's rules, which
/// its FUSE layer applies), or that show nothing: path separators, the characters FAT
/// forbids, and the invisible ones that turn or hide text (bidirectional controls, a
/// byte-order mark, soft hyphens, word joiners) so that two names that look alike are the
/// same file. Control characters are refused separately.
fn forbidden_in_name(c: char) -> bool {
    matches!(c, '/' | '\\' | '"' | '*' | ':' | '<' | '>' | '?' | '|')
        || matches!(c, '\u{ad}' | '\u{61c}' | '\u{180e}' | '\u{200b}' | '\u{200e}' | '\u{200f}' | '\u{feff}')
        || ('\u{202a}'..='\u{202e}').contains(&c)
        || ('\u{2060}'..='\u{206f}').contains(&c)
        || ('\u{fff0}'..='\u{ffff}').contains(&c)
}

/// A 32-bit FNV-1a hash of `s`, as 8 hex digits: what tells two long names apart after
/// both were cut to the same length.
fn short_hash(s: &str) -> String {
    let h = s.bytes().fold(0x811c_9dc5u32, |h, b| (h ^ u32::from(b)).wrapping_mul(0x0100_0193));
    format!("{h:08x}")
}

/// A route name made safe as a file name, or None if nothing of it is left.
///
/// Letters and digits of any script stay, with their accents and marks, and so do emoji
/// and other symbols that file systems take: a route may be called "Schloßpark",
/// "校园环线" or "पार्क 🌳". Spaces become `_`; path separators, the characters FAT
/// forbids (`"*:<>?|`), control characters and invisible formatting are dropped, and of
/// ASCII punctuation only `-`, `_` and `.` stay (as before). The name never starts or
/// ends with a dot, never holds "..", and has no ".gpx" at its end. It is in Unicode's
/// composed form (NFC), so the same name typed on two phones (one of them sending "ü"
/// as "u" and a combining diaeresis) is one file.
///
/// At most [`MAX_NAME_BYTES`] bytes. A longer name is cut at a character boundary and
/// ends in a hash of the whole name, so two long names that start alike stay two routes.
/// Names that differ only in what is dropped ("a?b", "ab") or in letter case are the
/// same route ([`same_name`]): saving one replaces the other, as saving a route of the
/// same name always did.
pub fn sanitize_name(name: &str) -> Option<String> {
    let mut s = String::with_capacity(name.len());
    for c in name.trim().nfc() {
        if c.is_whitespace() {
            s.push('_');
        } else if c.is_ascii() {
            if c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | '.') {
                s.push(c);
            }
        } else if !c.is_control() && !forbidden_in_name(c) {
            s.push(c);
        }
    }
    // ".." is no name for anything; nor is a leading dot (hidden) or a trailing one (FAT
    // drops it, so "x." would be "x").
    while s.contains("..") {
        s = s.replace("..", ".");
    }
    let mut s = s.trim_matches('.');
    while let Some(stem) = s.strip_suffix(".gpx") {
        s = stem.trim_end_matches('.');
    }
    if s.is_empty() {
        return None;
    }
    if s.len() <= MAX_NAME_BYTES {
        return Some(s.to_string());
    }
    let hash = short_hash(s);
    let mut cut = MAX_NAME_BYTES - hash.len() - 1;
    while !s.is_char_boundary(cut) {
        cut -= 1;
    }
    // Not after a joiner, which would join the hash's dash to what comes before it.
    let head = s[..cut].trim_end_matches(['\u{200c}', '\u{200d}', '.']);
    Some(format!("{head}-{hash}"))
}

/// Whether two route names are the same route: the same file name, whatever the letter
/// case or the Unicode form. Android's shared storage (where the routes folder is) does
/// not tell "Loop.gpx" from "loop.gpx" either: written as two, they were one file.
pub fn same_name(a: &str, b: &str) -> bool {
    let key = |s: &str| s.nfc().flat_map(char::to_lowercase).collect::<String>();
    key(a) == key(b)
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

/// The track points of a GPX, else its route points, else its waypoints. Every one of
/// the kind read must be a valid position.
fn parse_gpx(xml: &str) -> Result<(Option<String>, Vec<LatLon>), String> {
    let name = first_text(xml, "name");
    for tag in ["trkpt", "rtept", "wpt"] {
        let starts = tag_starts(xml, tag);
        if starts.is_empty() {
            continue;
        }
        let pts = starts
            .into_iter()
            .enumerate()
            .map(|(n, i)| {
                let number = |key: &str| -> Result<f64, String> {
                    let v = attr(xml, i, key).ok_or_else(|| format!("no {key}"))?;
                    v.trim().parse().map_err(|_| format!("{key} {} is not a number", quoted(&v)))
                };
                let p = number("lat").and_then(|lat| Ok(LatLon::new(lat, number("lon")?)));
                p.and_then(|p| invalid(p).map_or(Ok(p), |why| Err(why.to_string()))).map_err(|why| format!("GPX point {} (<{tag}>): {why}", n + 1))
            })
            .collect::<Result<Vec<_>, _>>()?;
        return Ok((name, pts));
    }
    Ok((name, Vec::new()))
}

/// KML coordinates: `lon,lat[,alt]` tuples separated by whitespace, each a valid position.
/// `n` counts the points read so far (for messages).
fn kml_coords(s: &str, n: &mut usize) -> Result<Vec<LatLon>, String> {
    s.split_whitespace()
        .map(|tuple| {
            *n += 1;
            let mut it = tuple.split(',').map(|v| v.trim().parse::<f64>());
            let p = match (it.next(), it.next()) {
                (Some(Ok(lon)), Some(Ok(lat))) => LatLon::new(lat, lon),
                _ => return Err(format!("KML point {n} ({}): not longitude,latitude", quoted(tuple))),
            };
            invalid(p).map_or(Ok(p), |why| Err(format!("KML point {n} ({}): {why}", quoted(tuple))))
        })
        .collect()
}

/// The coordinates of every element `tag` (in `within`), in order.
fn kml_coords_of(xml: &str, tag: &str, n: &mut usize) -> Result<Vec<LatLon>, String> {
    let mut out = Vec::new();
    for e in elements(xml, tag) {
        for c in elements(e, "coordinates") {
            out.extend(kml_coords(c, n)?);
        }
    }
    Ok(out)
}

fn parse_kml(xml: &str) -> Result<(Option<String>, Vec<LatLon>), String> {
    // The document's name, else the first placemark's.
    let name = elements(xml, "Document").first().and_then(|d| {
        let head = &d[..d.find("<Placemark").unwrap_or(d.len())];
        first_text(head, "name")
    });
    let name = name.or_else(|| first_text(xml, "name"));
    let mut n = 0;
    let lines = kml_coords_of(xml, "LineString", &mut n)?;
    if !lines.is_empty() {
        return Ok((name, lines));
    }
    let track = elements(xml, "gx:coord")
        .into_iter()
        .enumerate()
        .map(|(i, c)| {
            let mut it = c.split_whitespace().map(str::parse::<f64>);
            let p = match (it.next(), it.next()) {
                (Some(Ok(lon)), Some(Ok(lat))) => LatLon::new(lat, lon),
                _ => return Err(format!("KML track point {} ({}): not longitude latitude", i + 1, quoted(c))),
            };
            invalid(p).map_or(Ok(p), |why| Err(format!("KML track point {} ({}): {why}", i + 1, quoted(c))))
        })
        .collect::<Result<Vec<_>, _>>()?;
    if !track.is_empty() {
        return Ok((name, track));
    }
    let mut n = 0;
    Ok((name, kml_coords_of(xml, "Point", &mut n)?))
}

fn parse_geojson(text: &str) -> Result<Vec<LatLon>, String> {
    let v: serde_json::Value = serde_json::from_str(text).map_err(|e| format!("GeoJSON: {e}"))?;
    let mut lines = Vec::new();
    let mut points = Vec::new();
    collect_geojson(&v, &mut lines, &mut points)?;
    Ok(if lines.is_empty() { points } else { lines })
}

/// The positions of a GeoJSON object: of its lines into `lines`, of its points into
/// `points`. Every position must be `[longitude, latitude, ...]` of a valid place.
fn collect_geojson(v: &serde_json::Value, lines: &mut Vec<LatLon>, points: &mut Vec<LatLon>) -> Result<(), String> {
    let positions = |kind: &str, c: &serde_json::Value, out: &mut Vec<LatLon>| -> Result<(), String> {
        let list = c.as_array().ok_or_else(|| format!("GeoJSON {kind}: its coordinates are not a list"))?;
        for (i, c) in list.iter().enumerate() {
            let a = c.as_array().map(Vec::as_slice).unwrap_or_default();
            let p = match (a.first().and_then(serde_json::Value::as_f64), a.get(1).and_then(serde_json::Value::as_f64)) {
                (Some(lon), Some(lat)) => LatLon::new(lat, lon),
                _ => return Err(format!("GeoJSON {kind}, position {} ({}): not [longitude, latitude]", i + 1, quoted(&c.to_string()))),
            };
            if let Some(why) = invalid(p) {
                return Err(format!("GeoJSON {kind}, position {} ({}): {why}", i + 1, quoted(&c.to_string())));
            }
            out.push(p);
        }
        Ok(())
    };
    match v.get("type").and_then(|t| t.as_str()) {
        Some("FeatureCollection") => {
            for f in v.get("features").and_then(|f| f.as_array()).into_iter().flatten() {
                collect_geojson(f, lines, points)?;
            }
        }
        // A feature without a geometry ("geometry": null) has no position: nothing to read.
        Some("Feature") => {
            if let Some(g) = v.get("geometry") {
                collect_geojson(g, lines, points)?;
            }
        }
        Some("GeometryCollection") => {
            for g in v.get("geometries").and_then(|g| g.as_array()).into_iter().flatten() {
                collect_geojson(g, lines, points)?;
            }
        }
        Some("LineString") => positions("LineString", &v["coordinates"], lines)?,
        Some("MultiPoint") => positions("MultiPoint", &v["coordinates"], points)?,
        Some("MultiLineString") => {
            for l in v["coordinates"].as_array().into_iter().flatten() {
                positions("MultiLineString", l, lines)?;
            }
        }
        Some("Point") => positions("Point", &serde_json::Value::Array(vec![v["coordinates"].clone()]), points)?,
        _ => {}
    }
    Ok(())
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

/// "lat,lon" (spaces allowed), as Google Maps writes coordinates; a valid position or not.
fn latlon_pair(s: &str) -> Option<LatLon> {
    let s = s.trim().trim_start_matches('@');
    let mut it = s.split(',');
    let lat: f64 = it.next()?.trim().parse().ok()?;
    let lon: f64 = it.next()?.trim().parse().ok()?;
    Some(LatLon::new(lat, lon))
}

/// A stop of a link given as coordinates: an error if they are no valid position.
fn checked_stop(n: usize, stop: &str, p: LatLon) -> Result<LatLon, String> {
    invalid(p).map_or(Ok(p), |why| Err(format!("Google Maps link, stop {n} ({}): {why}", quoted(stop))))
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

fn parse_google_url(text: &str) -> Result<Vec<LatLon>, String> {
    // The link itself: the first word that is one. A link saved as a file (Windows'
    // `.url`: "[InternetShortcut]", then "URL=https://..."), or pasted from a message with
    // words around it, used to be read from its first word, and had no coordinates.
    let url = text
        .split(|c: char| c.is_whitespace() || matches!(c, '<' | '>' | '"'))
        .map(|w| w.find("http").map_or(w, |i| &w[i..]))
        .find(|w| w.starts_with("http") || w.contains("google.") || w.contains("goo.gl"))
        .unwrap_or("");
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
        return stops
            .iter()
            .enumerate()
            .map(|(i, s)| match latlon_pair(s) {
                Some(p) => checked_stop(i + 1, s, p),
                None => Err("the link names places instead of coordinates; use coordinates (long-press the map in Google Maps to get them)".into()),
            })
            .collect();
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
            if let Some(p) = latlon_pair(stop) {
                pts.push(checked_stop(i + 1, stop, p)?);
                continue;
            }
            let p = match &by_stop {
                Some(d) => d[i],
                None => named.next(),
            };
            match p {
                Some(p) => pts.push(checked_stop(i + 1, stop, p)?),
                None => return Err(format!("no coordinates for the stop '{stop}' in the link")),
            }
        }
        if pts.is_empty() {
            return Err("the directions link has no stops".into());
        }
        return Ok(pts);
    }
    // One place: ?q=lat,lon, /place/.../@lat,lon or /@lat,lon.
    if let Some(q) = param("q").or_else(|| param("query")) {
        if let Some(p) = latlon_pair(&q) {
            return Ok(vec![checked_stop(1, &q, p)?]);
        }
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

/// A list of coordinates, one `lat,lon` per line. Blank lines and `#` comments are
/// skipped, and so is a first line without numbers (a header: "latitude,longitude"). Any
/// other line must be a valid position.
fn parse_text(t: &str) -> Result<Vec<LatLon>, String> {
    let mut points = Vec::new();
    let mut first = true;
    for (n, raw) in t.lines().enumerate() {
        let line = raw.split('#').next().unwrap_or_default().trim();
        if line.is_empty() {
            continue;
        }
        // A spreadsheet saved in a European locale writes decimal commas, with the
        // fields apart by ';' or tabs ("32,88;-117,23"): read as "32;88;-117;23" the
        // car was given a point in Tibet.
        let decimal_commas = line.contains(',') && !line.contains('.') && (line.contains(';') || line.contains('\t'));
        let fixed = if decimal_commas { line.replace(',', ".") } else { line.to_string() };
        let words: Vec<&str> = fixed.split(|c: char| c == ',' || c == ';' || c.is_whitespace()).filter(|s| !s.is_empty()).collect();
        let nums: Vec<f64> = words.iter().map_while(|s| s.parse().ok()).collect();
        let header = std::mem::take(&mut first) && !words.iter().any(|w| w.parse::<f64>().is_ok());
        if header {
            continue;
        }
        if nums.len() < 2 {
            return Err(format!("line {}: {} is not latitude,longitude", n + 1, quoted(line)));
        }
        // "lon,lat" is only recognisable when the first number cannot be a latitude.
        let (lat, lon) = if nums[0].abs() > 90.0 && nums[1].abs() <= 90.0 { (nums[1], nums[0]) } else { (nums[0], nums[1]) };
        let p = LatLon::new(lat, lon);
        if let Some(why) = invalid(p) {
            return Err(format!("line {}: {}: {why}", n + 1, quoted(line)));
        }
        points.push(p);
    }
    Ok(points)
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
        // One place is somewhere to drive to, not a route.
        let place = "https://www.google.com/maps/@32.8801,-117.2340,18z";
        assert!(parse(place, "g").unwrap_err().contains("at least 2 different points"));
        assert!(close(parse_destination(place).unwrap(), 32.8801, -117.2340));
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
        let p = parse_destination(url).unwrap();
        assert!(close(p, 41.8401, -88.2573), "{p:?}");
        // A place is a destination, not a route (of one point).
        assert!(parse(url, "g").is_err());

        // The same with the map moved 1.6 km away from the place.
        let panned = "https://www.google.com/maps/place/Geisel+Library/@32.8700,-117.2500,15z/data=!3m1!4b1!4m6!3m5!1s0x0:0x0!8m2!3d32.8810946!4d-117.2375732!16zL20vMDJfcGM?entry=ttu";
        assert!(close(parse_destination(panned).unwrap(), 32.8810946, -117.2375732));
        // A pin given as coordinates in the path, with no data part at all.
        for pin in ["https://www.google.com/maps/place/32.8805,-117.2345/@32.8700,-117.2500,15z", "https://www.google.com/maps/search/32.8805,+-117.2345/@32.8700,-117.2500,15z"] {
            let p = parse_destination(pin).unwrap();
            assert!(close(p, 32.8805, -117.2345), "{pin}: {p:?}");
        }
        // A place by name with nothing but the map position: that is all there is.
        let named = "https://www.google.com/maps/place/Geisel+Library/@32.8811,-117.2376,17z";
        assert!(close(parse_destination(named).unwrap(), 32.8811, -117.2376));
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

    // ---------------------------------------------------------------------------------
    // Every kind of file and link the website may be given (TEST-NAV's matrix).

    fn latlons(r: &Route) -> Vec<(f64, f64)> {
        r.waypoints.iter().map(|p| (p.lat, p.lon)).collect()
    }

    #[test]
    fn gpx_waypoints_only_and_precedence() {
        let wpts = "<gpx><wpt lat=\"32.70\" lon=\"-117.10\"><name>A</name></wpt><wpt lat=\"32.71\" lon=\"-117.11\"/></gpx>";
        let r = parse(wpts, "w").unwrap();
        assert_eq!(latlons(&r), vec![(32.70, -117.10), (32.71, -117.11)]);
        // Track points win over route points and waypoints in the same file.
        let all = "<gpx><wpt lat=\"1.0\" lon=\"1.0\"/><rte><rtept lat=\"2.0\" lon=\"2.0\"/><rtept lat=\"2.1\" lon=\"2.0\"/></rte>\
                   <trk><trkseg><trkpt lat=\"3.0\" lon=\"3.0\"/><trkpt lat=\"3.1\" lon=\"3.0\"/></trkseg></trk></gpx>";
        assert_eq!(latlons(&parse(all, "x").unwrap()), vec![(3.0, 3.0), (3.1, 3.0)]);
        let rte = "<gpx><wpt lat=\"1.0\" lon=\"1.0\"/><rte><rtept lat=\"2.0\" lon=\"2.0\"/><rtept lat=\"2.1\" lon=\"2.0\"/></rte></gpx>";
        assert_eq!(latlons(&parse(rte, "x").unwrap()), vec![(2.0, 2.0), (2.1, 2.0)]);
    }

    #[test]
    fn gpx_segments_attributes_and_bad_points() {
        // Two segments in order; spaces around '='; an attribute whose name ends in "lat";
        // a value that mentions lat=.
        let gpx = "<gpx version=\"1.0\"><trk><trkseg>\n<trkpt lat = \"32.70\" lon = \"-117.10\"/>\n<trkpt desc=\"x lat=5\" mylat=\"9\" lat=\"32.701\" lon=\"-117.10\"/>\n</trkseg>\
                   <trkseg><trkpt lat=\"32.703\" lon=\"-117.10\"></trkpt></trkseg></trk></gpx>";
        let r = parse(gpx, "x").unwrap();
        assert_eq!(latlons(&r), vec![(32.70, -117.10), (32.701, -117.10), (32.703, -117.10)]);
        // A point that is not one refuses the file, and the message says which: they used
        // to be left out, and the car drove a route nobody drew.
        let with = |bad: &str| gpx.replace("<trkpt lat=\"32.703\"", &format!("{bad}<trkpt lat=\"32.703\""));
        for (bad, says) in [
            ("<trkpt lat=\"32.702\"/>", "GPX point 3 (<trkpt>): no lon"),
            ("<trkpt lat=\"north\" lon=\"-117.1\"/>", "GPX point 3 (<trkpt>): lat 'north' is not a number"),
            ("<trkpt lat=\"NaN\" lon=\"1\"/>", "GPX point 3 (<trkpt>): latitude and longitude must be numbers"),
            ("<trkpt lat=\"inf\" lon=\"1\"/>", "GPX point 3 (<trkpt>): latitude and longitude must be numbers"),
            ("<trkpt lat=\"95\" lon=\"10\"/>", "GPX point 3 (<trkpt>): latitude must be within ±90 and longitude within ±180"),
            ("<trkpt lat=\"0\" lon=\"0\"/>", "GPX point 3 (<trkpt>): 0,0 is what a GPS without a fix reports, not a place"),
        ] {
            assert_eq!(parse(&with(bad), "x").unwrap_err(), says, "{bad}");
        }
        // Empty, no points: an error each, not a route.
        for bad in ["<gpx></gpx>", "<gpx><trk><trkseg></trkseg></trk></gpx>"] {
            let e = parse(bad, "x").unwrap_err();
            assert!(e.contains("no valid coordinates") && e.contains("GPX"), "{bad}: {e}");
        }
        // A file that is not XML at all after its '<'.
        assert!(parse("<<<>>>", "x").is_err());
        // A file cut short in a point: that point is no position, so the file is refused.
        let cut = parse("<gpx><trkpt lat=\"32.7\" lon=\"-117.1\"/><trkpt lat=\"32.8\" lon=\"-117.1\"", "x").unwrap_err();
        assert_eq!(cut, "GPX point 2 (<trkpt>): no lat");
    }

    #[test]
    fn empty_and_blank_files() {
        for t in ["", "   ", "\u{feff}", "\u{feff}\r\n\r\n", "\n\t\n"] {
            assert_eq!(parse(t, "x").unwrap_err(), "empty route", "{t:?}");
        }
        for t in ["# only a comment\n", "latitude,longitude\n", "hello world", "1\n2\n3", "{}", "[]", "{\"type\":\"FeatureCollection\",\"features\":[]}"] {
            assert!(parse(t, "x").is_err(), "{t:?}");
        }
    }

    #[test]
    fn one_point_duplicates_and_a_loop() {
        // One point is a place to drive to ("Drive straight there"), not a route: the
        // navigator stood "following" a route of no length.
        let e = parse("32.88,-117.23", "one").unwrap_err();
        assert!(e.contains("at least 2 different points") && e.contains("Drive straight there"), "{e}");
        assert!(close(parse_destination("32.88,-117.23").unwrap(), 32.88, -117.23));
        // The same point many times over is one point; points 3 cm apart too.
        let same = "32.88,-117.23\n32.88,-117.23\n32.8800001,-117.23\n32.88,-117.23";
        assert!(parse(same, "d").unwrap_err().contains("at least 2 different points"));
        // Two different points are a route.
        assert_eq!(parse("32.88,-117.23\n32.8801,-117.23", "two").unwrap().waypoints.len(), 2);
        // A loop keeps its end at its start (not consecutive: not a duplicate).
        let r = parse("32.8800,-117.2300\n32.8801,-117.2300\n32.8801,-117.2301\n32.8800,-117.2300", "loop").unwrap();
        assert_eq!(r.waypoints.len(), 4);
        assert_eq!(r.waypoints[0], *r.waypoints.last().unwrap());
        // Out and back over the same points.
        let r = parse("32.8800,-117.2300\n32.8801,-117.2300\n32.8800,-117.2300", "oab").unwrap();
        assert_eq!(r.waypoints.len(), 3);
        assert!((r.length_m() - 22.2).abs() < 0.2, "{}", r.length_m());
    }

    #[test]
    fn coordinate_lists_with_odd_separators() {
        let want = vec![(32.88, -117.23), (32.881, -117.231)];
        for t in [
            "32.88,-117.23\n32.881,-117.231",
            "32.88, -117.23\r\n32.881 , -117.231\r\n",
            "\u{feff}32.88;-117.23\n32.881;-117.231\n",
            "32.88\t-117.23\n32.881\t-117.231",
            "  32.88   -117.23  \n\n\n   32.881  -117.231   ",
            "lat,lon\n32.88,-117.23,12.5\n32.881,-117.231,13.0 # with altitude",
            "# my route\n32.88,-117.23 # start\n# turn here\n32.881,-117.231",
            "+32.88,-117.23\n3.2881e1,-1.17231e2",
            "-117.23,32.88\n-117.231,32.881",
            // A spreadsheet in a European locale: decimal commas, fields by ';' or tabs.
            "32,88;-117,23\n32,881;-117,231",
            "latitude;longitude\r\n32,88;-117,23\r\n32,881;-117,231\r\n",
            "32,88\t-117,23\n32,881\t-117,231",
        ] {
            let r = parse(t, "t").unwrap_or_else(|e| panic!("{t:?}: {e}"));
            assert_eq!(latlons(&r), want, "{t:?}");
        }
        // A line that is not coordinates refuses the list, and the message names it: it
        // used to be left out, the rest driven.
        assert_eq!(parse("32.88,-117.23\nturn left at the tree\n32.881,-117.231\n", "t").unwrap_err(), "line 2: 'turn left at the tree' is not latitude,longitude");
        assert_eq!(parse("32.88,-117.23\n32.881,-117.231\n12\n", "t").unwrap_err(), "line 3: '12' is not latitude,longitude");
        // A comment that names Google is still a coordinate list.
        let r = parse("# copied from google.com/maps\n32.88,-117.23\n32.881,-117.231\n", "t").unwrap();
        assert_eq!(latlons(&r), want);
    }

    /// A position that is not one refuses the whole list, with the line it is on. They
    /// used to be dropped: "NaN,NaN\n1,2" was saved as a route of the one point (1,2).
    #[test]
    fn invalid_coordinates_refuse_the_list_and_say_where() {
        let good = "32.88,-117.23\n90,180\n-90,-180\n";
        assert_eq!(latlons(&parse(good, "t").unwrap()), vec![(32.88, -117.23), (90.0, 180.0), (-90.0, -180.0)]);
        // -181 is not a longitude and 181 not one either; 1e400 is infinite. (91,10 would
        // be read as lon,lat: 10° N 91° E, a valid place.)
        let range = "latitude must be within ±90 and longitude within ±180";
        let number = "latitude and longitude must be numbers";
        for (bad, why) in [
            ("0,0", "0,0 is what a GPS without a fix reports, not a place"),
            ("91,91", range),
            ("-91,95", range),
            ("45,181", range),
            ("45,-181", range),
            ("nan,1", number),
            ("NaN,NaN", number),
            ("1,inf", number),
            ("1e400,1", number),
        ] {
            assert_eq!(parse(&format!("{good}{bad}\n"), "t").unwrap_err(), format!("line 4: '{bad}': {why}"));
            assert_eq!(parse(&format!("# lap\nlat,lon\n{bad}\n{good}"), "t").unwrap_err(), format!("line 3: '{bad}': {why}"));
            assert!(parse_destination(bad).is_err(), "{bad}");
        }
        // The case reported: not the single point (1,2).
        assert_eq!(parse("NaN,NaN\n1,2", "t").unwrap_err(), format!("line 1: 'NaN,NaN': {number}"));
    }

    #[test]
    fn kml_multigeometry_tracks_and_odd_coordinates() {
        // Two lines in a MultiGeometry, in document order.
        let kml = "<kml><Placemark><MultiGeometry><LineString><coordinates>-117.1,32.7 -117.1,32.701</coordinates></LineString>\
                   <LineString><coordinates>-117.1,32.702\n-117.1,32.703</coordinates></LineString></MultiGeometry></Placemark></kml>";
        let r = parse(kml, "m").unwrap();
        assert_eq!(latlons(&r), vec![(32.7, -117.1), (32.701, -117.1), (32.702, -117.1), (32.703, -117.1)]);
        // Google Earth's gx:Track.
        let track = "<kml xmlns:gx=\"http://www.google.com/kml/ext/2.2\"><Placemark><gx:Track><when>2026-01-01T00:00:00Z</when>\
                     <gx:coord>-117.1 32.7 10</gx:coord><gx:coord>-117.1 32.701 10</gx:coord></gx:Track></Placemark></kml>";
        assert_eq!(latlons(&parse(track, "g").unwrap()), vec![(32.7, -117.1), (32.701, -117.1)]);
        // A placemark without the kml root; tabs and newlines between tuples.
        let bare = "<Placemark><LineString><coordinates>\t-117.1,32.7,0\t\t-117.1,32.701,0\n</coordinates></LineString></Placemark>";
        assert_eq!(parse(bare, "b").unwrap().waypoints.len(), 2);
        // CDATA and a name with an entity.
        let named = "<kml><Document><name><![CDATA[Lap & back]]></name><Placemark><LineString><coordinates>-117.1,32.7 -117.1,32.701</coordinates></LineString></Placemark></Document></kml>";
        assert_eq!(parse(named, "x").unwrap().name, "Lap & back");
        // An area (polygon) only is not a route; neither is an empty line.
        let area = "<kml><Placemark><Polygon><outerBoundaryIs><LinearRing><coordinates>-117.1,32.7 -117.1,32.701 -117.11,32.701 -117.1,32.7</coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark></kml>";
        assert!(parse(area, "a").is_err());
        assert!(parse("<kml><LineString><coordinates></coordinates></LineString></kml>", "e").is_err());
        assert!(parse("<kml><LineString><coordinates/></LineString></kml>", "e").is_err());
        // A tuple that is not a position refuses the file, and the message says which.
        let line = |c: &str| format!("<kml><LineString><coordinates>-117.1,32.7 {c} -117.1,32.701</coordinates></LineString></kml>");
        assert_eq!(parse(&line("junk"), "x").unwrap_err(), "KML point 2 ('junk'): not longitude,latitude");
        assert_eq!(parse(&line("0,0"), "x").unwrap_err(), "KML point 2 ('0,0'): 0,0 is what a GPS without a fix reports, not a place");
        assert_eq!(parse(&line("-117.1 32.7005"), "x").unwrap_err(), "KML point 2 ('-117.1'): not longitude,latitude");
        assert_eq!(parse(&line("NaN,32.7"), "x").unwrap_err(), "KML point 2 ('NaN,32.7'): latitude and longitude must be numbers");
        let track = "<kml><Placemark><gx:Track><gx:coord>-117.1 32.7 10</gx:coord><gx:coord>-117.1 north</gx:coord></gx:Track></Placemark></kml>";
        assert_eq!(parse(track, "x").unwrap_err(), "KML track point 2 ('-117.1 north'): not longitude latitude");
    }

    #[test]
    fn geojson_variants() {
        let p = |j: &str| parse(j, "g").map(|r| latlons(&r));
        let two = Ok(vec![(32.7, -117.1), (32.8, -117.2)]);
        // A bare geometry, a feature, with altitudes, in a GeometryCollection.
        assert_eq!(p(r#"{"type":"LineString","coordinates":[[-117.1,32.7],[-117.2,32.8]]}"#), two);
        assert_eq!(p(r#"{"type":"Feature","geometry":{"type":"LineString","coordinates":[[-117.1,32.7,10],[-117.2,32.8,11]]},"properties":null}"#), two);
        assert_eq!(p(r#"{"type":"GeometryCollection","geometries":[{"type":"Point","coordinates":[-117.3,32.9]},{"type":"LineString","coordinates":[[-117.1,32.7],[-117.2,32.8]]}]}"#), two);
        // Several lines, in order; points only (MultiPoint and Points).
        assert_eq!(p(r#"{"type":"MultiLineString","coordinates":[[[-117.1,32.7]],[[-117.2,32.8]]]}"#), two);
        assert_eq!(p(r#"{"type":"MultiPoint","coordinates":[[-117.1,32.7],[-117.2,32.8]]}"#), two);
        assert_eq!(p(r#"{"type":"FeatureCollection","features":[{"type":"Feature","geometry":{"type":"Point","coordinates":[-117.1,32.7]}},{"type":"Feature","geometry":{"type":"Point","coordinates":[-117.2,32.8]}}]}"#), two);
        // A feature without geometry has no position to read.
        assert_eq!(p(r#"{"type":"FeatureCollection","features":[{"type":"Feature","geometry":null},{"type":"Feature","geometry":{"type":"LineString","coordinates":[[-117.1,32.7],[-117.2,32.8]]}}]}"#), two);
        // A position that is not one refuses the file, and the message says which.
        let line = |c: &str| p(&format!(r#"{{"type":"LineString","coordinates":[[-117.1,32.7],{c},[-117.2,32.8]]}}"#));
        for bad in [r#"["x","y"]"#, "[1]", "[]", "null"] {
            assert_eq!(line(bad), Err(format!("GeoJSON LineString, position 2 ('{bad}'): not [longitude, latitude]")), "{bad}");
        }
        assert_eq!(line("[0,0]"), Err("GeoJSON LineString, position 2 ('[0,0]'): 0,0 is what a GPS without a fix reports, not a place".into()));
        assert_eq!(line("[-117.1,95]"), Err("GeoJSON LineString, position 2 ('[-117.1,95]'): latitude must be within ±90 and longitude within ±180".into()));
        assert!(p(r#"{"type":"Point","coordinates":"here"}"#).unwrap_err().starts_with("GeoJSON Point, position 1"));
        // A polygon, an empty collection, bad JSON, JSON that is not GeoJSON: errors.
        for bad in [r#"{"type":"Polygon","coordinates":[[[-117.1,32.7],[-117.2,32.8],[-117.1,32.8],[-117.1,32.7]]]}"#, r#"{"type":"FeatureCollection"}"#, "{not json", r#"{"lat":32.7,"lon":-117.1}"#] {
            assert!(p(bad).is_err(), "{bad}");
        }
        assert!(p("{not json").unwrap_err().starts_with("GeoJSON"));
        // Nested collections are read; nested too deep for serde_json (128 levels) is an
        // error, not a stack overflow.
        let deep = |n: usize| format!("{}{}{}", r#"{"type":"GeometryCollection","geometries":["#.repeat(n), r#"{"type":"Point","coordinates":[-117.1,32.7]}"#, "]}".repeat(n));
        assert!(close(parse_destination(&deep(40)).unwrap(), 32.7, -117.1));
        assert!(parse_destination(&deep(5000)).unwrap_err().contains("recursion limit"));
    }

    #[test]
    fn google_links_of_every_kind() {
        let one = |u: &str| parse(u, "g").unwrap_or_else(|e| panic!("{u}: {e}")).waypoints;
        let place = |u: &str| parse_destination(u).unwrap_or_else(|e| panic!("{u}: {e}"));
        // Places (destinations, not routes): ?q=, ?query=, maps.google.com, a search link,
        // a link with a trailing fragment, surrounding whitespace.
        for u in [
            "https://www.google.com/maps?q=32.8805,-117.2345",
            "https://maps.google.com/?q=32.8805,-117.2345&z=17",
            "https://www.google.com/maps/search/?api=1&query=32.8805%2C-117.2345",
            "  https://www.google.com/maps/@32.8805,-117.2345,17z  \n",
            "https://www.google.com/maps/place/32.8805,-117.2345/@32.80,-117.20,15z#x",
            "http://google.com/maps?q=32.8805,+-117.2345",
        ] {
            let p = place(u);
            assert!(close(p, 32.8805, -117.2345), "{u}: {p:?}");
            assert!(parse(u, "g").unwrap_err().contains("at least 2 different points"), "{u}");
        }
        // Directions: "Your location" as the origin (an empty stop), stops with spaces,
        // the travel mode and the map position after them.
        let p = place("https://www.google.com/maps/dir//32.8812,-117.2351/@32.88,-117.23,17z/am=t/data=!4m2!4m1!3e2");
        assert!(close(p, 32.8812, -117.2351));
        let w = one("https://www.google.com/maps/dir/32.8801,%20-117.2340/32.8812,-117.2351/32.8820,-117.2360/");
        assert_eq!(w.len(), 3);
        assert!(close(w[2], 32.8820, -117.2360));
        // ?api=1 with only a destination, and with places by name (an error).
        assert!(close(place("https://www.google.com/maps/dir/?api=1&destination=32.8812%2C-117.2351&travelmode=walking"), 32.8812, -117.2351));
        assert!(parse("https://www.google.com/maps/dir/?api=1&origin=Geisel+Library&destination=32.88,-117.23", "g").unwrap_err().contains("names places"));
        // Short links of both kinds.
        for u in ["https://goo.gl/maps/abcdef", "https://maps.app.goo.gl/xyz123", "maps.app.goo.gl/xyz123"] {
            assert!(parse(u, "g").unwrap_err().contains("short links"), "{u}");
        }
        // Links without any coordinates.
        for u in ["https://www.google.com/maps", "https://www.google.com/maps/place/Geisel+Library", "https://www.google.com/maps/dir/Geisel+Library/Price+Center", "https://www.google.com/maps/dir/"] {
            assert!(parse(u, "g").is_err(), "{u}");
        }
        // Coordinates out of range in a link: refused, and the stop named.
        assert_eq!(parse_destination("https://www.google.com/maps?q=132.88,-117.23").unwrap_err(), "Google Maps link, stop 1 ('132.88,-117.23'): latitude must be within ±90 and longitude within ±180");
        assert_eq!(parse("https://www.google.com/maps/dir/32.88,-117.23/0,0", "g").unwrap_err(), "Google Maps link, stop 2 ('0,0'): 0,0 is what a GPS without a fix reports, not a place");
        assert_eq!(parse("https://www.google.com/maps/dir/?api=1&origin=32.88,-117.23&destination=NaN,1", "g").unwrap_err(), "Google Maps link, stop 2 ('NaN,1'): latitude and longitude must be numbers");
        // Broken percent escapes do not panic.
        for u in ["https://www.google.com/maps?q=32.88%2", "https://www.google.com/maps?q=%zz32.88,-117.23", "https://www.google.com/maps/dir/%E2%82/32.88,-117.23", "https://www.google.com/maps/dir/32.88,-117.23/data=!4m5!4m4!1mx"] {
            let _ = parse(u, "g");
        }
    }

    /// A link saved as a file: Windows' Internet Shortcut (`.url`), or pasted with words
    /// around it (from a chat message).
    #[test]
    fn a_link_inside_a_file_or_a_sentence() {
        let link = "https://www.google.com/maps/dir/32.8801,-117.2340/32.8812,-117.2351/";
        for t in [format!("[InternetShortcut]\r\nURL={link}\r\n"), format!("[{{000214A0-0000-0000-C000-000000000046}}]\r\nProp3=19,11\r\n[InternetShortcut]\r\nIDList=\r\nURL={link}\r\n"), format!("Here is the route: {link} see you there"), format!("<{link}>")] {
            let r = parse(&t, "g").unwrap_or_else(|e| panic!("{t:?}: {e}"));
            assert_eq!(r.waypoints.len(), 2, "{t:?}");
            assert!(close(r.waypoints[1], 32.8812, -117.2351));
        }
    }

    /// Routes across the 180th meridian, near the poles and on the equator: the points are
    /// read as written (the local plane is `geo`'s business).
    #[test]
    fn antimeridian_poles_and_the_equator() {
        let r = parse("-16.78,179.9995\n-16.78,-179.9995", "fiji").unwrap();
        assert_eq!(r.waypoints.len(), 2);
        // Across the meridian the two points are 107 m apart, not 40 000 km.
        assert!((r.length_m() - 106.5).abs() < 1.0, "{}", r.length_m());
        let r = parse("89.9995,0\n89.9995,90\n89.9995,180", "pole").unwrap();
        assert!(r.length_m() < 200.0, "{}", r.length_m());
        let r = parse("0.0001,0.0001\n0.0002,0.0001", "equator").unwrap();
        assert_eq!(r.waypoints.len(), 2);
    }

    #[test]
    fn names_from_files() {
        // The file's own name, unless it has none (blank or whitespace).
        let two = "<trkpt lat=\"32.7\" lon=\"-117.1\"/><trkpt lat=\"32.701\" lon=\"-117.1\"/>";
        assert_eq!(parse(&format!("<gpx><trk><name>  </name><trkseg>{two}</trkseg></trk></gpx>"), "fallback").unwrap().name, "fallback");
        assert_eq!(parse(&format!("<gpx><metadata><name>Morning &lt;lap&gt;</name></metadata>{two}</gpx>"), "f").unwrap().name, "Morning <lap>");
        // What a name becomes as a file. ("é" used to become nothing at all.)
        for (name, want) in [("a/b\\c", Some("abc")), ("   ", None), ("é", Some("é")), (".hidden", Some("hidden")), ("lap.GPX", Some("lap.GPX")), ("x.gpx", Some("x")), (".gpx", Some("gpx"))] {
            assert_eq!(sanitize_name(name).as_deref(), want, "{name}");
        }
        // The limit is in bytes (it was 64 characters of ASCII, all a name could have).
        assert_eq!(sanitize_name(&"a".repeat(MAX_NAME_BYTES)).unwrap(), "a".repeat(MAX_NAME_BYTES));
        assert_eq!(sanitize_name(&"a".repeat(200)).unwrap().len(), MAX_NAME_BYTES);
        // A name with markup survives the GPX it is saved as.
        let r = Route::new("<a & \"b\">", vec![LatLon::new(32.7, -117.1), LatLon::new(32.701, -117.1)]);
        assert_eq!(parse(&r.to_gpx(), "x").unwrap().name, "<a & \"b\">");
    }

    /// Route names in any script keep their letters: "ünïcode" became "ncode", and a name in
    /// Chinese or Hindi nothing at all (no route could be saved by its name).
    #[test]
    fn names_in_any_language_keep_their_letters() {
        for (name, want) in [
            ("ünïcode", "ünïcode"),
            ("Schloßpark Runde", "Schloßpark_Runde"),
            ("校园环线 2", "校园环线_2"),
            ("पार्क की सैर", "पार्क_की_सैर"),
            ("Ελληνικά-δρόμος", "Ελληνικά-δρόμος"),
            ("طريق المدرسة", "طريق_المدرسة"),
            ("Café 🚗 loop", "Café_🚗_loop"),
            ("👩‍👩‍👧 walk", "👩‍👩‍👧_walk"),
            ("Ünï/../côdé", "Ünï.côdé"),
            ("a:b*c?d\"e<f>g|h", "abcdefgh"),
            ("tab\there\u{3000}ideographic", "tab_here_ideographic"),
            ("\u{202e}evil\u{200f}", "evil"),
            ("bell\u{7}\u{1b}[31m", "bell31m"),
            ("trailing dot.", "trailing_dot"),
            ("x.gpx.gpx", "x"),
            ("a..b", "a.b"),
        ] {
            assert_eq!(sanitize_name(name).as_deref(), Some(want), "{name:?}");
            // A sanitized name is its own file name (the route list relies on it).
            assert_eq!(sanitize_name(want).as_deref(), Some(want), "{want:?}");
        }
        for nothing in ["..", ".", "/", "???", "\u{202e}\u{feff}", "\u{0}\u{1}"] {
            assert_eq!(sanitize_name(nothing), None, "{nothing:?}");
        }
    }

    /// The same name typed on two phones, one sending "ü" as one character (NFC) and one as
    /// "u" and a combining diaeresis (NFD), is one route, not two files that look alike.
    #[test]
    fn composed_and_decomposed_names_are_one_route() {
        let nfc = "\u{fc}n\u{ef}code";
        let nfd = "u\u{308}ni\u{308}code";
        assert_ne!(nfc, nfd);
        assert_eq!(sanitize_name(nfd).as_deref(), Some(nfc));
        assert_eq!(sanitize_name(nfc).as_deref(), Some(nfc));
        assert!(same_name(nfc, nfd));
        // Letter case does not make another file on the phone's shared storage either.
        assert!(same_name("Loop", "loop") && same_name("ÜNÏCODE", nfd));
        assert!(!same_name("loop", "loops") && !same_name("über", "uber"));
    }

    /// A name longer than the limit is cut at a character (never inside one), and ends in a
    /// hash of the whole name: two long names that start alike are two routes.
    #[test]
    fn long_names_are_cut_at_a_character_and_stay_apart() {
        // 3-byte characters, and a 4-byte one across the cut.
        let long_a = format!("{}🚗{}a", "校".repeat(60), "园".repeat(10));
        let long_b = format!("{}🚗{}b", "校".repeat(60), "园".repeat(10));
        let (a, b) = (sanitize_name(&long_a).unwrap(), sanitize_name(&long_b).unwrap());
        for s in [&a, &b] {
            assert!(s.len() <= MAX_NAME_BYTES && s.len() > MAX_NAME_BYTES - 12, "{} bytes", s.len());
            assert!(s.starts_with(&"校".repeat(60)), "{s}");
            assert_eq!(sanitize_name(s).as_ref(), Some(s), "cutting again changes it");
        }
        assert_ne!(a, b);
        assert!(!same_name(&a, &b));
        // The same long name is the same file every time.
        assert_eq!(sanitize_name(&long_a).unwrap(), a);
        // Every length around the limit, with characters of every width: never a panic,
        // never over the limit, always valid UTF-8 (a cut inside a character would be).
        for width in ["a", "é", "校", "🚗"] {
            for n in 0..80 {
                let name = width.repeat(n) + &"x".repeat(150);
                let s = sanitize_name(&name).unwrap();
                assert!(s.len() <= MAX_NAME_BYTES, "{width} x{n}: {} bytes", s.len());
                assert_eq!(sanitize_name(&s).as_ref(), Some(&s));
            }
        }
    }

    /// Nothing panics on any prefix of any accepted format (a file cut short by the upload).
    #[test]
    fn truncated_files_never_panic() {
        let samples = [
            Route::new("t", vec![LatLon::new(32.7, -117.1), LatLon::new(32.701, -117.1)]).to_gpx(),
            "<kml><Document><name>x</name><Placemark><LineString><coordinates>-117.1,32.7 -117.1,32.701</coordinates></LineString></Placemark></Document></kml>".to_string(),
            r#"{"type":"Feature","geometry":{"type":"LineString","coordinates":[[-117.1,32.7],[-117.2,32.8]]}}"#.to_string(),
            "https://www.google.com/maps/dir/41.8401,-88.2573/Wilson+Hall/@41.84,-88.257,17z/data=!3m1!4b1!4m9!4m8!1m3!2m2!1d-88.2573!2d41.8401!1m3!2m2!1d-88.2619!2d41.8389".to_string(),
            "https://www.google.com/maps/place/x/@41.8405,-88.2601,17z/data=!3m1!4b1!4m4!3m3!8m2!3d41.8401!4d-88.2573".to_string(),
            "lat;lon\n32,88;-117,23\n32.881,-117.231\n".to_string(),
        ];
        for s in &samples {
            for end in (0..=s.len()).filter(|&i| s.is_char_boundary(i)) {
                if let Ok(r) = parse(&s[..end], "t") {
                    assert!(!r.waypoints.is_empty() && r.waypoints.iter().all(LatLon::is_valid), "{:?}", &s[..end]);
                }
            }
        }
    }
}
