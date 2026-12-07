//! Commands for robocar-navigator on the `nav/command` topic (std_msgs/String), as sent by
//! the website or by hand:
//!
//! ```text
//! ros2 topic pub --once /nav/command std_msgs/msg/String "{data: 'start'}"
//! ```

#[derive(Clone, Debug, PartialEq)]
pub enum NavCommand {
    /// Follow the line.
    Start,
    Pause,
    Resume,
    Stop,
    /// Cruise speed, m/s.
    Speed(f64),
    /// Forget the learnt steering trim and lookahead, and learn them again.
    SteeringReset,
}

pub fn parse(s: &str) -> Result<NavCommand, String> {
    let s = s.trim();
    let (word, rest) = s.split_once(char::is_whitespace).map(|(w, r)| (w, r.trim())).unwrap_or((s, ""));
    let word = word.to_ascii_lowercase();
    let none = |c: NavCommand| if rest.is_empty() { Ok(c) } else { Err(format!("'{word}' takes nothing after it")) };
    match word.as_str() {
        "start" | "go" => {
            if rest.is_empty() {
                Ok(NavCommand::Start)
            } else {
                Err("'start' takes no route any more: the car follows the yellow line it stands on".into())
            }
        }
        "pause" => none(NavCommand::Pause),
        "resume" | "continue" => none(NavCommand::Resume),
        "stop" | "cancel" => none(NavCommand::Stop),
        "speed" => {
            if rest.is_empty() {
                return Err("'speed' needs a speed in m/s".into());
            }
            let v: f64 = rest.parse().map_err(|_| format!("speed: '{rest}' is not a number"))?;
            if !(0.1..=10.0).contains(&v) {
                return Err("speed must be between 0.1 and 10 m/s".into());
            }
            Ok(NavCommand::Speed(v))
        }
        "steering" | "recalibrate" => match rest.to_ascii_lowercase().as_str() {
            "reset" | "recalibrate" | "steering" => Ok(NavCommand::SteeringReset),
            _ => Err(format!("'{word}' needs 'reset' or 'steering' after it")),
        },
        _ => Err(format!("unknown command '{word}'")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses() {
        assert_eq!(parse("start"), Ok(NavCommand::Start));
        assert_eq!(parse(" GO "), Ok(NavCommand::Start));
        assert!(parse("start campus_loop").unwrap_err().contains("no route"));
        assert_eq!(parse("pause"), Ok(NavCommand::Pause));
        assert_eq!(parse("continue"), Ok(NavCommand::Resume));
        assert_eq!(parse("stop"), Ok(NavCommand::Stop));
        assert!(parse("stop now").is_err());
        assert_eq!(parse("SPEED 1.2"), Ok(NavCommand::Speed(1.2)));
        assert!(parse("speed fast").is_err());
        assert!(parse("speed").is_err());
        assert!(parse("speed 50").is_err());
        assert_eq!(parse("steering reset"), Ok(NavCommand::SteeringReset));
        assert_eq!(parse("recalibrate steering"), Ok(NavCommand::SteeringReset));
        assert!(parse("steering").is_err());
        assert!(parse("goto 32.88,-117.23").is_err());
        assert!(parse("fly").is_err());
    }
}
