//! Turn TOML values into `--ros-args -p name:=value` arguments.
//!
//! rcl parses the value as YAML, so the text must keep its type: floats always carry a
//! decimal point (rcl would read `1` as an integer and the node's `f64` parameter would
//! reject it), and strings are single-quoted so `"true"` or `"1"` stay strings.

use toml::Value;

pub fn yaml_scalar(v: &Value) -> Option<String> {
    Some(match v {
        Value::String(s) => format!("'{}'", s.replace('\'', "''")),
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

/// `-p` arguments for a table of parameters (nested tables become dotted names).
pub fn ros_param_args(params: &toml::Table) -> Result<Vec<String>, String> {
    let mut out = Vec::new();
    flatten("", params, &mut out)?;
    Ok(out)
}

fn flatten(prefix: &str, t: &toml::Table, out: &mut Vec<String>) -> Result<(), String> {
    for (k, v) in t {
        let name = if prefix.is_empty() { k.clone() } else { format!("{prefix}.{k}") };
        if let Value::Table(sub) = v {
            flatten(&name, sub, out)?;
            continue;
        }
        let value = yaml_scalar(v).ok_or_else(|| format!("parameter {name}: unsupported value {v}"))?;
        out.push("-p".into());
        out.push(format!("{name}:={value}"));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keeps_types() {
        let t: toml::Table = toml::from_str(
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
        )
        .unwrap();
        let args = ros_param_args(&t).unwrap();
        let joined = args.join(" ");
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
}
