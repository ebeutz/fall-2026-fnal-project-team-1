//! Commands for robocar-navigator on the `nav/command` topic (std_msgs/String), as sent by
//! the phone page or by hand:
//!
//! ```text
//! ros2 topic pub --once /nav/command std_msgs/msg/String "{data: 'start campus_loop'}"
//! ```

use crate::geo::LatLon;

#[derive(Clone, Debug, PartialEq)]
pub enum NavCommand {
    /// Load the named route (if given) and drive it from the nearest point.
    Start(Option<String>),
    /// Load a route without driving.
    Load(String),
    /// Drive straight to one position.
    Goto(LatLon),
    /// Load the current route the other way round (back to its start).
    Reverse,
    Pause,
    Resume,
    /// Stop driving and unload nothing (the route stays loaded).
    Stop,
    /// Start recording a route from GPS fixes.
    Record(String),
    /// Add the current position to the recording now.
    Mark,
    /// Save the recording.
    RecordStop,
    RecordCancel,
    /// Cruise speed, m/s.
    Speed(f64),
}

pub fn parse(s: &str) -> Result<NavCommand, String> {
    let s = s.trim();
    let (word, rest) = s.split_once(char::is_whitespace).map(|(w, r)| (w, r.trim())).unwrap_or((s, ""));
    let arg = || (!rest.is_empty()).then(|| rest.to_string());
    let need = |what: &str| arg().ok_or_else(|| format!("'{word}' needs {what}"));
    Ok(match word.to_ascii_lowercase().as_str() {
        "start" | "go" => NavCommand::Start(arg()),
        "load" => NavCommand::Load(need("a route name")?),
        "goto" => {
            let r = need("lat,lon")?;
            let mut it = r.split(|c: char| c == ',' || c.is_whitespace()).filter(|t| !t.is_empty());
            let lat = it.next().and_then(|v| v.parse().ok());
            let lon = it.next().and_then(|v| v.parse().ok());
            match (lat, lon) {
                (Some(lat), Some(lon)) if LatLon::new(lat, lon).is_valid() => NavCommand::Goto(LatLon::new(lat, lon)),
                _ => return Err(format!("goto: '{r}' is not lat,lon")),
            }
        }
        "reverse" | "return" => NavCommand::Reverse,
        "pause" => NavCommand::Pause,
        "resume" | "continue" => NavCommand::Resume,
        "stop" | "cancel" => NavCommand::Stop,
        "record" => match rest {
            "stop" | "save" => NavCommand::RecordStop,
            "cancel" => NavCommand::RecordCancel,
            "mark" => NavCommand::Mark,
            _ => NavCommand::Record(need("a route name")?),
        },
        "record_stop" | "save" => NavCommand::RecordStop,
        "record_cancel" => NavCommand::RecordCancel,
        "mark" | "waypoint" => NavCommand::Mark,
        "speed" => {
            let v: f64 = need("a speed in m/s")?.parse().map_err(|_| format!("speed: '{rest}' is not a number"))?;
            if !(0.1..=10.0).contains(&v) {
                return Err("speed must be between 0.1 and 10 m/s".into());
            }
            NavCommand::Speed(v)
        }
        _ => return Err(format!("unknown command '{word}'")),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses() {
        assert_eq!(parse("start"), Ok(NavCommand::Start(None)));
        assert_eq!(parse(" start  campus loop "), Ok(NavCommand::Start(Some("campus loop".into()))));
        assert_eq!(parse("goto 32.88, -117.23"), Ok(NavCommand::Goto(LatLon::new(32.88, -117.23))));
        assert!(parse("goto 0,0").is_err());
        assert_eq!(parse("record stop"), Ok(NavCommand::RecordStop));
        assert_eq!(parse("record lab"), Ok(NavCommand::Record("lab".into())));
        assert!(parse("record").is_err());
        assert_eq!(parse("SPEED 1.2"), Ok(NavCommand::Speed(1.2)));
        assert!(parse("speed fast").is_err());
        assert!(parse("fly").is_err());
    }
}
