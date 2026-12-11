//! The route files in the routes folder: listed, loaded, stored and deleted by name, as the
//! navigator finds them (whatever the letter case and Unicode form of the name).

use super::*;

pub(super) const ROUTE_EXTENSIONS: [&str; 7] = ["gpx", "kml", "geojson", "json", "csv", "txt", "url"];

/// Route names (file stems) in the routes directory, sorted, without duplicates: "Loop"
/// and "loop" are one route (they are one file on the phone's shared storage), and so are
/// a name in composed and in decomposed Unicode (a file named on a Mac).
pub(super) fn list_routes(dir: &Path) -> Vec<String> {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return Vec::new();
    };
    let mut names: Vec<String> = entries
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.is_file())
        .filter(|p| p.extension().and_then(|e| e.to_str()).is_some_and(|e| ROUTE_EXTENSIONS.contains(&e.to_ascii_lowercase().as_str())))
        .filter_map(|p| p.file_stem().and_then(|s| s.to_str()).map(str::to_string))
        .filter_map(|s| route::sanitize_name(&s).filter(|n| route::same_name(n, &s)))
        .collect();
    names.sort();
    let mut unique: Vec<String> = Vec::with_capacity(names.len());
    for n in names {
        if !unique.iter().any(|u| route::same_name(u, &n)) {
            unique.push(n);
        }
    }
    unique
}

/// The files of the route `name` (so also "Campus.KML", copied to the phone by hand), in
/// the order the navigator looks for a route file. The first one is the route the
/// navigator drives.
///
/// The navigator (`robocar_core::navigator::route_file`) takes any file with that stem,
/// whatever its extension, so this does too: with only route extensions, a "loop.bak" (or
/// "loop" without one) left in the folder was driven as "loop" after the page had
/// replaced or deleted the route of that name, while the page showed the upload.
pub(super) fn route_files(dir: &Path, name: &str) -> Vec<PathBuf> {
    let (Some(stem), Ok(entries)) = (route::sanitize_name(name), std::fs::read_dir(dir)) else {
        return Vec::new();
    };
    // Whatever the letter case and Unicode form, as the navigator (`route::same_name`).
    let mut found: Vec<PathBuf> = entries.flatten().map(|e| e.path()).filter(|p| p.is_file() && p.file_stem().and_then(|s| s.to_str()).is_some_and(|s| route::same_name(s, &stem))).collect();
    found.sort();
    found
}

pub(super) fn route_path(dir: &Path, name: &str) -> Option<PathBuf> {
    route_files(dir, name).into_iter().next()
}

pub fn load_route(dir: &Path, name: &str) -> Option<Route> {
    let path = route_path(dir, name)?;
    let text = std::fs::read_to_string(path).ok()?;
    route::parse(&text, name).ok()
}

/// The route the navigator reports by `name`: a stored one, or a stored one driven
/// backwards ("loop (reversed)" after "Drive the route back to its start").
pub(super) fn load_named_route(dir: &Path, name: &str) -> Option<Route> {
    match name.strip_suffix(REVERSED_SUFFIX) {
        Some(forward) => load_named_route(dir, forward).map(|r| r.reversed()),
        None => load_route(dir, name),
    }
}

/// Parse `text` as a route and store it as `<dir>/<name>.gpx`, replacing any route of
/// that name. The name comes from `name`, else the file name, else the route itself. Err:
/// why it failed (the line or point that is wrong, for one).
pub(super) fn store_route(dir: &Path, name: Option<&str>, filename: Option<&str>, text: &str) -> Result<Route, (DriveOutcome, String)> {
    // Some browsers send the whole path of the file, a Windows one with backslashes.
    let base = filename.map(|f| f.rsplit(['/', '\\']).next().unwrap_or(f));
    let fallback = base.and_then(|f| Path::new(f).file_stem()).and_then(|s| s.to_str()).unwrap_or("route");
    let mut r = route::parse(text, fallback).map_err(|e| {
        log::warn!("route upload rejected: {e}");
        let why = match base {
            Some(file) => format!("{file}: {e}"),
            None => e,
        };
        (DriveOutcome::RouteInvalid, why)
    })?;
    let wanted = name.filter(|n| !n.trim().is_empty()).map(str::to_string).or_else(|| filename.map(|_| fallback.to_string())).unwrap_or_else(|| r.name.clone());
    let stem = route::sanitize_name(&wanted).ok_or_else(|| (DriveOutcome::BadName, "that name has no letter or digit to name a file by".to_owned()))?;
    let failed = |e: std::io::Error| (DriveOutcome::Failed, format!("could not write to the routes folder: {e}"));
    std::fs::create_dir_all(dir).map_err(failed)?;
    for old in route_files(dir, &stem) {
        let _ = std::fs::remove_file(old);
    }
    r.name = stem.clone();
    std::fs::write(dir.join(format!("{stem}.gpx")), r.to_gpx()).map_err(failed)?;
    log::info!("route '{stem}' saved: {} waypoints, {:.0} m", r.waypoints.len(), r.length_m());
    Ok(r)
}

pub(super) fn delete_route(dir: &Path, name: &str) -> DriveOutcome {
    if route::sanitize_name(name).is_none() {
        return DriveOutcome::BadName;
    }
    let mut any = false;
    for file in route_files(dir, name) {
        any |= std::fs::remove_file(file).is_ok();
    }
    if any { DriveOutcome::RouteDeleted } else { DriveOutcome::UnknownRoute }
}
