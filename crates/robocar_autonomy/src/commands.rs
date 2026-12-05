//! Commands for the navigator, as the phone website sends them (one line of text, for
//! example `start campus_loop`).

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
        // Any case, as the command word: "Record Stop" typed by hand started a new
        // recording called "Stop", and the one being made was lost.
        "record" => match rest.to_ascii_lowercase().as_str() {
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

    /// Every command word, its synonyms, case and spacing, and every kind of bad argument.
    #[test]
    fn every_command_and_nonsense() {
        use NavCommand::*;
        let ok = [
            ("go", Start(None)),
            ("START", Start(None)),
            ("\tstart\t lap  1 \r\n", Start(Some("lap  1".into()))),
            ("load lap", Load("lap".into())),
            ("reverse", Reverse),
            ("Return", Reverse),
            ("pause", Pause),
            ("resume", Resume),
            ("continue", Resume),
            ("stop", Stop),
            ("cancel", Stop),
            ("record  my lap ", Record("my lap".into())),
            ("record save", RecordStop),
            ("record cancel", RecordCancel),
            ("record mark", Mark),
            ("record_stop", RecordStop),
            ("save", RecordStop),
            ("record_cancel", RecordCancel),
            ("mark", Mark),
            ("waypoint", Mark),
            ("speed 0.1", Speed(0.1)),
            ("speed 10", Speed(10.0)),
            ("speed 1e0", Speed(1.0)),
            ("goto 32.88 -117.23", Goto(LatLon::new(32.88, -117.23))),
            ("goto 32.88,-117.23,15.0", Goto(LatLon::new(32.88, -117.23))),
            ("goto  32.88 ,  -117.23 ", Goto(LatLon::new(32.88, -117.23))),
            ("goto -16.78,-179.9995", Goto(LatLon::new(-16.78, -179.9995))),
        ];
        for (text, want) in ok {
            assert_eq!(parse(text), Ok(want), "{text:?}");
        }
        let bad = [
            "", "   ", "\n", "fly", "start\u{0}", "stopp", "drive", "calibrate compass", "reset steering",
            "load", "load   ", "goto", "goto 32.88", "goto 32.88,", "goto ,-117.23", "goto north,east", "goto 0,0", "goto 91,10",
            "goto -117.23,32.88", "goto 32.88,181", "goto nan,nan", "goto inf,1", "goto 1e400,1", "goto 32.88;-117.23",
            "record", "record   ", "speed", "speed fast", "speed 0", "speed 0.09", "speed 10.01", "speed -1", "speed nan",
            "speed inf", "speed -inf", "speed 1,5", "speed 1.2 m/s",
        ];
        for text in bad {
            let e = parse(text).expect_err(text);
            assert!(!e.is_empty(), "{text:?}");
        }
        // The words of a command that is not one are named back.
        assert!(parse("fly to the moon").unwrap_err().contains("'fly'"));
        assert!(parse("goto 32.88").unwrap_err().contains("32.88"));
        // "record stop" is the command, "record stopwatch" a recording called so.
        assert_eq!(parse("record stopwatch"), Ok(Record("stopwatch".into())));
        assert_eq!(parse("RECORD STOP"), Ok(RecordStop));
        assert_eq!(parse("Record Cancel"), Ok(RecordCancel));
        assert_eq!(parse("record Lap"), Ok(Record("Lap".into())), "the name keeps its case");
        // Very long input and odd characters do not panic.
        let _ = parse(&"x".repeat(1_000_000));
        let _ = parse("start \u{1F697}\u{200B}");
        let _ = parse("goto \u{FF13}\u{FF12},\u{FF11}");
    }
}
