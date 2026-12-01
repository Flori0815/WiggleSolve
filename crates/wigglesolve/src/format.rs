//! JSON text in the repository's style: 2-space indentation, numeric arrays on
//! one line and numbers written as JavaScript writes them (`1`, not `1.0`), so
//! files generated here are identical to what the web tooling writes.

use serde::Serialize;
use serde_json::Value;

/// Rounds like JavaScript's `Math.round(v * scale) / scale`, without negative zero.
pub fn round_to(v: f64, scale: f64) -> f64 {
    let r = (v * scale + 0.5).floor() / scale;
    if r == 0.0 {
        0.0
    } else {
        r
    }
}

/// A number as `Number.prototype.toString` writes it.
pub fn js_number(v: f64) -> String {
    if v == 0.0 {
        return "0".into();
    }
    if !v.is_finite() {
        return "null".into();
    }
    let sci = format!("{:e}", v.abs());
    let (mantissa, exp) = sci.split_once('e').unwrap();
    let digits: String = mantissa.chars().filter(|c| *c != '.').collect();
    let n = exp.parse::<i32>().unwrap() + 1;
    let k = digits.len() as i32;
    let body = if k <= n && n <= 21 {
        format!("{digits}{}", "0".repeat((n - k) as usize))
    } else if 0 < n && n <= 21 {
        format!("{}.{}", &digits[..n as usize], &digits[n as usize..])
    } else if -6 < n && n <= 0 {
        format!("0.{}{digits}", "0".repeat((-n) as usize))
    } else {
        let rest = if k > 1 { format!(".{}", &digits[1..]) } else { String::new() };
        format!("{}{rest}e{}{}", &digits[..1], if n > 0 { "+" } else { "-" }, (n - 1).abs())
    };
    if v < 0.0 {
        format!("-{body}")
    } else {
        body
    }
}

fn write_value(out: &mut String, v: &Value, indent: usize) {
    let pad = |n: usize| "  ".repeat(n);
    match v {
        Value::Null => out.push_str("null"),
        Value::Bool(b) => out.push_str(if *b { "true" } else { "false" }),
        Value::Number(n) => match (n.as_i64(), n.as_u64(), n.as_f64()) {
            (Some(i), _, _) => out.push_str(&i.to_string()),
            (_, Some(u), _) => out.push_str(&u.to_string()),
            (_, _, Some(f)) => out.push_str(&js_number(f)),
            _ => out.push_str("null"),
        },
        Value::String(s) => out.push_str(&serde_json::to_string(s).unwrap()),
        Value::Array(items) if items.is_empty() => out.push_str("[]"),
        Value::Array(items) if items.iter().all(Value::is_number) => {
            out.push('[');
            for (i, item) in items.iter().enumerate() {
                if i > 0 {
                    out.push_str(", ");
                }
                write_value(out, item, indent);
            }
            out.push(']');
        }
        Value::Array(items) => {
            out.push_str("[\n");
            for (i, item) in items.iter().enumerate() {
                out.push_str(&pad(indent + 1));
                write_value(out, item, indent + 1);
                out.push_str(if i + 1 < items.len() { ",\n" } else { "\n" });
            }
            out.push_str(&pad(indent));
            out.push(']');
        }
        Value::Object(map) if map.is_empty() => out.push_str("{}"),
        Value::Object(map) => {
            out.push_str("{\n");
            for (i, (key, item)) in map.iter().enumerate() {
                out.push_str(&pad(indent + 1));
                out.push_str(&serde_json::to_string(key).unwrap());
                out.push_str(": ");
                write_value(out, item, indent + 1);
                out.push_str(if i + 1 < map.len() { ",\n" } else { "\n" });
            }
            out.push_str(&pad(indent));
            out.push('}');
        }
    }
}

/// Pretty JSON with numeric arrays on one line and a trailing newline.
pub fn to_pretty_json<T: Serialize>(value: &T) -> String {
    let mut out = String::new();
    write_value(&mut out, &serde_json::to_value(value).expect("serialisable"), 0);
    out.push('\n');
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn writes_numbers_like_javascript() {
        let cases = [
            (1.0, "1"),
            (-0.0, "0"),
            (0.5, "0.5"),
            (1e-6, "0.000001"),
            (1e-7, "1e-7"),
            (-1.5e-7, "-1.5e-7"),
            (123456.789, "123456.789"),
            (1e21, "1e+21"),
            (1e20, "100000000000000000000"),
            (std::f64::consts::PI, "3.141592653589793"),
            (0.1 + 0.2, "0.30000000000000004"),
        ];
        for (v, s) in cases {
            assert_eq!(js_number(v), s, "{v}");
        }
    }

    #[test]
    fn rounds_half_up() {
        assert_eq!(round_to(-0.0000005, 1e6), 0.0);
        assert_eq!(round_to(0.0000005, 1e6), 0.000001);
        assert_eq!(round_to(-1.5, 1.0), -1.0);
    }

    #[test]
    fn keeps_numeric_arrays_inline() {
        let v = serde_json::json!({ "a": [1.0, 2.5], "b": [["x", "y"]], "c": [], "d": {} });
        assert_eq!(
            to_pretty_json(&v),
            "{\n  \"a\": [1, 2.5],\n  \"b\": [\n    [\n      \"x\",\n      \"y\"\n    ]\n  ],\n  \"c\": [],\n  \"d\": {}\n}\n"
        );
    }
}
