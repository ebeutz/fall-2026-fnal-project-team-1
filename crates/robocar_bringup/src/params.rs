//! Turn TOML values into `--ros-args -p name:=value` arguments.
//!
//! rcl parses the value as YAML, so the text must keep its type: floats always carry a
//! decimal point (rcl would read `1` as an integer and the node's `f64` parameter would
//! reject it), and strings are quoted so `"true"` or `"1"` stay strings.
//!
//! A node declares each parameter with one type, and rclrs refuses an override of another
//! type: the node exits at start and bringup restarts it for ever. So values are first
//! brought to the type the built-in configuration uses for that parameter ([`coerce`]):
//! `cruise_speed = 1` is passed as `1.0`, and `alsa_card = 1` as the string `'1'`.

use toml::Value;

/// A YAML string scalar that rcl reads back as exactly `s`.
///
/// Single quotes keep every character literal (a quote is doubled). They cannot hold line
/// breaks, which YAML folds into spaces, or control characters, which libyaml rejects (rcl
/// then fails to parse the arguments and the node does not start): those strings use the
/// double-quoted style with escapes. rcl treats both quoted styles as strings.
fn yaml_string(s: &str) -> String {
    let literal = |c: char| {
        c == '\t' || (c >= ' ' && !matches!(c, '\u{7f}'..='\u{9f}' | '\u{2028}' | '\u{2029}' | '\u{feff}' | '\u{fffe}' | '\u{ffff}'))
    };
    if s.chars().all(literal) {
        return format!("'{}'", s.replace('\'', "''"));
    }
    let mut out = String::with_capacity(s.len() + 8);
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if literal(c) => out.push(c),
            c if (c as u32) <= 0xff => out.push_str(&format!("\\x{:02x}", c as u32)),
            c => out.push_str(&format!("\\u{:04x}", c as u32)),
        }
    }
    out.push('"');
    out
}

pub fn yaml_scalar(v: &Value) -> Option<String> {
    Some(match v {
        Value::String(s) => yaml_string(s),
        Value::Integer(i) => i.to_string(),
        Value::Float(f) => {
            if f.is_finite() {
                let s = format!("{f:?}"); // Debug always prints a '.' or exponent
                if s.contains(['.', 'e', 'E']) { s } else { format!("{s}.0") }
            } else {
                return None;
            }
        }
        Value::Boolean(b) => b.to_string(),
        Value::Array(items) => {
            let parts: Option<Vec<String>> = items.iter().map(yaml_scalar).collect();
            format!("[{}]", parts?.join(", "))
        }
        Value::Datetime(_) | Value::Table(_) => return None,
    })
}

fn kind(v: &Value) -> &'static str {
    match v {
        Value::String(_) => "a string",
        Value::Integer(_) => "an integer",
        Value::Float(_) => "a number with a decimal point",
        Value::Boolean(_) => "true or false",
        Value::Array(_) => "an array",
        Value::Datetime(_) => "a date",
        Value::Table(_) => "a table",
    }
}

/// `value` as the type of `like` (the same parameter in the built-in configuration).
///
/// Converts what has one obvious meaning: an integer where a float is expected (`1` for
/// `1.0`), a whole float where an integer is expected, a number or boolean where a string
/// is expected (`alsa_card = 1`), and a string that spells a number or boolean. Anything
/// else is an error naming the expected type.
pub fn coerce(value: &Value, like: &Value) -> Result<Value, String> {
    let mismatch = || Err(format!("expected {}, got {value}", kind(like)));
    Ok(match (value, like) {
        (Value::Integer(i), Value::Float(_)) => Value::Float(*i as f64),
        (Value::Float(f), Value::Integer(_)) => {
            if f.fract() == 0.0 && f.abs() < 9.0e15 {
                Value::Integer(*f as i64)
            } else {
                return mismatch();
            }
        }
        (Value::Integer(_) | Value::Float(_) | Value::Boolean(_), Value::String(_)) => Value::String(value.to_string()),
        (Value::String(s), Value::Integer(_)) => match s.trim().parse() {
            Ok(i) => Value::Integer(i),
            Err(_) => return mismatch(),
        },
        (Value::String(s), Value::Float(_)) => match s.trim().parse::<f64>() {
            Ok(f) if f.is_finite() => Value::Float(f),
            _ => return mismatch(),
        },
        (Value::String(s), Value::Boolean(_)) => match s.trim() {
            "true" => Value::Boolean(true),
            "false" => Value::Boolean(false),
            _ => return mismatch(),
        },
        _ if std::mem::discriminant(value) == std::mem::discriminant(like) => value.clone(),
        _ => return mismatch(),
    })
}

/// `-p` arguments for a table of parameters (nested tables become dotted names).
///
/// `like` is the same table in the built-in configuration, if there is one: its values give
/// each parameter's type (see [`coerce`]). A value that cannot be brought to that type is
/// passed as written and reported in the second list, as is done for a parameter the
/// built-in configuration does not have: the node itself then accepts or refuses it.
pub fn ros_param_args(params: &toml::Table, like: Option<&toml::Table>) -> Result<(Vec<String>, Vec<String>), String> {
    let mut out = Vec::new();
    let mut warnings = Vec::new();
    flatten("", params, like, &mut out, &mut warnings)?;
    Ok((out, warnings))
}

fn flatten(
    prefix: &str,
    t: &toml::Table,
    like: Option<&toml::Table>,
    out: &mut Vec<String>,
    warnings: &mut Vec<String>,
) -> Result<(), String> {
    for (k, v) in t {
        let name = if prefix.is_empty() { k.clone() } else { format!("{prefix}.{k}") };
        let like_v = like.and_then(|l| l.get(k));
        if let Value::Table(sub) = v {
            flatten(&name, sub, like_v.and_then(Value::as_table), out, warnings)?;
            continue;
        }
        let coerced;
        let v = match like_v.map(|l| coerce(v, l)) {
            Some(Ok(c)) => {
                coerced = c;
                &coerced
            }
            Some(Err(e)) => {
                warnings.push(format!("parameter {name}: {e}"));
                v
            }
            None => v,
        };
        let value = yaml_scalar(v).ok_or_else(|| format!("parameter {name}: unsupported value {v}"))?;
        out.push("-p".into());
        out.push(format!("{name}:={value}"));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(toml_text: &str) -> String {
        let t: toml::Table = toml::from_str(toml_text).unwrap();
        ros_param_args(&t, None).unwrap().0.join(" ")
    }

    #[test]
    fn keeps_types() {
        let joined = args(
            r#"
            port = "auto"
            gain = 4614.0
            whole_float = 2.0
            count = 3
            flag = true
            quoted = "it's"
            looks_bool = "true"
            arr = [1.0, 2.5]
            [limits]
            max = 0.85
            "#,
        );
        for want in [
            "-p port:='auto'",
            "-p gain:=4614.0",
            "-p whole_float:=2.0",
            "-p count:=3",
            "-p flag:=true",
            "-p quoted:='it''s'",
            "-p looks_bool:='true'",
            "-p arr:=[1.0, 2.5]",
            "-p limits.max:=0.85",
        ] {
            assert!(joined.contains(want), "{want} not in {joined}");
        }
    }

    /// Strings that YAML would read as another type, or not at all, without the quotes.
    #[test]
    fn strings_stay_strings() {
        let s = |text: &str| yaml_scalar(&Value::String(text.into())).unwrap();
        // Values from the shipped configuration and the README.
        assert_eq!(s(""), "''"); // class_names = "", alsa_card = ""
        assert_eq!(s("1"), "'1'"); // alsa_card = "1": a card number, still a string
        assert_eq!(s("auto"), "'auto'");
        assert_eq!(s("en-us"), "'en-us'");
        assert_eq!(s("0.0.0.0:8000"), "'0.0.0.0:8000'");
        assert_eq!(s("/var/lib/robocar/calibration/line.json"), "'/var/lib/robocar/calibration/line.json'");
        assert_eq!(
            s("person,bicycle,traffic light,stop sign"),
            "'person,bicycle,traffic light,stop sign'"
        );
        // YAML 1.1 booleans, nulls, numbers, and characters with a meaning in YAML.
        for text in [
            "true", "no", "On", "y", "null", "~", "0x10", "010", "1e3", "-1", ".inf", "1.5", "a: b", "a #b", "[x]",
            "{x}", "- x", "*x", "&x", "!x", "%x", "@x", "`x", "\"x\"", " padded ", "a\\b", "ünïcode",
        ] {
            assert_eq!(s(text), format!("'{text}'"));
        }
        assert_eq!(s("it's"), "'it''s'");
        // A single-quoted scalar would fold the line break into a space; control characters
        // are not allowed in a YAML stream at all.
        assert_eq!(s("one\ntwo"), "\"one\\ntwo\"");
        assert_eq!(s("say \"hi\"\r\n"), "\"say \\\"hi\\\"\\r\\n\"");
        assert_eq!(s("bell\u{7}"), "\"bell\\x07\"");
        assert_eq!(s("back\\slash\n"), "\"back\\\\slash\\n\"");
        assert_eq!(s("sep\u{2028}"), "\"sep\\u2028\"");
        assert_eq!(s("tab\tok"), "'tab\tok'");
    }

    #[test]
    fn numbers_keep_their_type() {
        let joined = args(
            r#"
            neg_float = -1.2135
            neg_int = -1
            zero = 0.0
            neg_zero = -0.0
            big = 20000.0
            huge = 1e21
            tiny = 1e-7
            int_max = 9223372036854775807
            baud = 460800
            off = false
            "#,
        );
        for want in [
            "-p neg_float:=-1.2135",
            "-p neg_int:=-1 ",
            "-p zero:=0.0",
            "-p neg_zero:=-0.0",
            "-p big:=20000.0",
            "-p huge:=1e21",
            "-p tiny:=1e-7",
            "-p int_max:=9223372036854775807",
            "-p baud:=460800",
            "-p off:=false",
        ] {
            assert!(format!("{joined} ").contains(want), "{want} not in {joined}");
        }
        // Every float must read as a float in YAML: a '.' or an exponent.
        for f in [0.0, 1.0, -3.0, 0.1, 1e15, 1e16, 1e300, 5e-324, 123456789.0, f64::MAX, f64::MIN_POSITIVE] {
            let text = yaml_scalar(&Value::Float(f)).unwrap();
            assert!(text.contains(['.', 'e']), "{f} -> {text}");
            assert_eq!(text.parse::<f64>().unwrap(), f);
            assert!(text.parse::<i64>().is_err(), "{text} would be read as an integer");
        }
        // rcl has no parameter type for these.
        assert!(yaml_scalar(&Value::Float(f64::NAN)).is_none());
        assert!(yaml_scalar(&Value::Float(f64::INFINITY)).is_none());
        let bad: toml::Table = toml::from_str("x = nan").unwrap();
        assert!(ros_param_args(&bad, None).unwrap_err().contains("parameter x"));
    }

    #[test]
    fn values_take_the_builtin_type() {
        let like: toml::Table = toml::from_str(
            r#"
            cruise_speed = 1.2
            beams = 450
            alsa_card = ""
            voice = "en-us"
            publish_tf = false
            [limits]
            max = 0.85
            "#,
        )
        .unwrap();
        let user: toml::Table = toml::from_str(
            r#"
            cruise_speed = 1          # integer for a float
            beams = 450.0             # whole float for an integer
            alsa_card = 1             # card number for a string
            voice = "en-gb"           # unchanged
            publish_tf = "true"       # string for a boolean
            extra = 7                 # not in the built-in configuration: as written
            [limits]
            max = 1
            "#,
        )
        .unwrap();
        let (args, warnings) = ros_param_args(&user, Some(&like)).unwrap();
        assert!(warnings.is_empty(), "{warnings:?}");
        assert_eq!(
            args.join(" "),
            "-p alsa_card:='1' -p beams:=450 -p cruise_speed:=1.0 -p extra:=7 -p limits.max:=1.0 \
             -p publish_tf:=true -p voice:='en-gb'"
        );

        // What cannot be converted is passed as written and reported.
        let user: toml::Table = toml::from_str(
            r#"
            cruise_speed = "fast"
            beams = 450.5
            publish_tf = 1
            alsa_card = ["a"]
            "#,
        )
        .unwrap();
        let (args, warnings) = ros_param_args(&user, Some(&like)).unwrap();
        assert_eq!(args.join(" "), "-p alsa_card:=['a'] -p beams:=450.5 -p cruise_speed:='fast' -p publish_tf:=1");
        assert_eq!(warnings.len(), 4, "{warnings:?}");
        assert!(warnings.iter().any(|w| w.starts_with("parameter beams: expected an integer, got 450.5")));
        assert!(warnings.iter().any(|w| w.starts_with("parameter cruise_speed: expected a number with a decimal point")));
    }

    #[test]
    fn coerces_between_scalars() {
        let c = |v: Value, like: Value| coerce(&v, &like);
        assert_eq!(c(Value::Integer(3), Value::Float(0.0)), Ok(Value::Float(3.0)));
        assert_eq!(c(Value::Integer(-2), Value::Float(0.0)), Ok(Value::Float(-2.0)));
        assert_eq!(c(Value::Float(-4.0), Value::Integer(0)), Ok(Value::Integer(-4)));
        assert!(c(Value::Float(0.5), Value::Integer(0)).is_err());
        assert!(c(Value::Float(1e30), Value::Integer(0)).is_err());
        assert_eq!(c(Value::Integer(1), Value::String(String::new())), Ok(Value::String("1".into())));
        assert_eq!(c(Value::Boolean(true), Value::String(String::new())), Ok(Value::String("true".into())));
        assert_eq!(c(Value::Float(2.5), Value::String(String::new())), Ok(Value::String("2.5".into())));
        assert_eq!(c(Value::String(" 12 ".into()), Value::Integer(0)), Ok(Value::Integer(12)));
        assert_eq!(c(Value::String("1.5".into()), Value::Float(0.0)), Ok(Value::Float(1.5)));
        assert_eq!(c(Value::String("2".into()), Value::Float(0.0)), Ok(Value::Float(2.0)));
        assert!(c(Value::String("nan".into()), Value::Float(0.0)).is_err());
        assert_eq!(c(Value::String("false".into()), Value::Boolean(true)), Ok(Value::Boolean(false)));
        assert!(c(Value::String("yes".into()), Value::Boolean(true)).is_err());
        // A number is not a boolean, in either direction.
        assert!(c(Value::Integer(1), Value::Boolean(true)).is_err());
        assert!(c(Value::Boolean(true), Value::Integer(0)).is_err());
        assert!(c(Value::Boolean(true), Value::Float(0.0)).is_err());
    }
}
