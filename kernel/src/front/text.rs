//! Numbers as the front end's messages print them: JavaScript's Number to String (`${v}` in a template) and Java's
//! Double.toString, both from the shortest digits that read back as the value.

/// The shortest round-trip digits of a finite, non-zero |v|, and the decimal exponent of the first digit.
fn shortest(v: f64) -> (String, i32) {
    let s = format!("{:e}", v.abs());
    let (mantissa, exp) = s.split_once('e').expect("exponent form");
    let digits: String = mantissa.chars().filter(|c| *c != '.').collect();
    (digits, exp.parse().expect("exponent"))
}

/// JavaScript's Number.prototype.toString(): plain from 1e-7 up to 1e21, else "1.5e-7" or "1e+21".
pub fn js_number(v: f64) -> String {
    if v.is_nan() {
        return "NaN".into();
    }
    if v.is_infinite() {
        return if v > 0.0 {
            "Infinity".into()
        } else {
            "-Infinity".into()
        };
    }
    if v == 0.0 {
        return "0".into();
    }
    let sign = if v < 0.0 { "-" } else { "" };
    let (digits, e) = shortest(v);
    let k = digits.len() as i32;
    let n = e + 1;
    let body = if k <= n && n <= 21 {
        format!("{digits}{}", "0".repeat((n - k) as usize))
    } else if 0 < n && n <= 21 {
        format!("{}.{}", &digits[..n as usize], &digits[n as usize..])
    } else if -6 < n && n <= 0 {
        format!("0.{}{digits}", "0".repeat((-n) as usize))
    } else {
        let exp = if n > 0 {
            format!("+{}", n - 1)
        } else {
            format!("{}", n - 1)
        };
        if k == 1 {
            format!("{digits}e{exp}")
        } else {
            format!("{}.{}e{exp}", &digits[..1], &digits[1..])
        }
    };
    format!("{sign}{body}")
}

/// Double.toString, as a Java message prints a double: plain from 1e-3 up to 1e7, else computerized scientific
/// notation ("1.0E7"); the shortest digits, with at least one after the point.
pub fn java_double(v: f64) -> String {
    if v.is_nan() {
        return "NaN".into();
    }
    if v.is_infinite() {
        return if v > 0.0 {
            "Infinity".into()
        } else {
            "-Infinity".into()
        };
    }
    if v == 0.0 {
        return if v.is_sign_negative() {
            "-0.0".into()
        } else {
            "0.0".into()
        };
    }
    let abs = v.abs();
    if (1e-3..1e7).contains(&abs) {
        let s = js_number(v);
        return if s.contains('.') { s } else { format!("{s}.0") };
    }
    let sign = if v < 0.0 { "-" } else { "" };
    let (digits, e) = shortest(v);
    let mantissa = if digits.len() == 1 {
        format!("{digits}.0")
    } else {
        format!("{}.{}", &digits[..1], &digits[1..])
    };
    format!("{sign}{mantissa}E{e}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn javascript_text() {
        assert_eq!(js_number(1.0), "1");
        assert_eq!(js_number(-0.25), "-0.25");
        assert_eq!(js_number(1e21), "1e+21");
        assert_eq!(js_number(1.5e-7), "1.5e-7");
        assert_eq!(js_number(0.000001), "0.000001");
        assert_eq!(js_number(123456789012345680000.0), "123456789012345680000");
        assert_eq!(js_number(0.1 + 0.2), "0.30000000000000004");
    }

    #[test]
    fn java_text() {
        assert_eq!(java_double(1e6), "1000000.0");
        assert_eq!(java_double(1e7), "1.0E7");
        assert_eq!(java_double(-2.5), "-2.5");
        assert_eq!(java_double(1.5e-4), "1.5E-4");
        assert_eq!(java_double(-0.0), "-0.0");
    }
}
