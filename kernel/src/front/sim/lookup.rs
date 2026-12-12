//! A flight's drag and stability lookup tables: read as OpenRocketEngine.lookupOf reads the host's rows, the separator
//! detected from the first row (lookupSeparator), then CsvMachAoALookup.parse with its checks and messages, each
//! prefixed with the option's name. The kernel builds and interpolates the table (crate::aero::lookup); this side only
//! parses it, with java.lang's trim, lower-casing and Double.parseDouble.
use crate::front::expressions::formula::java_trim;

/// One parsed row: its Mach number, its angle of attack (degrees, 0 without that column) and its values in order.
#[derive(Clone, Debug, PartialEq)]
pub struct LookupTableRow {
    pub mach: f64,
    pub aoa: f64,
    pub values: Vec<f64>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct LookupTable {
    pub has_aoa: bool,
    pub rows: Vec<LookupTableRow>,
}

/// MachAoALookup.normalize: trimmed, lower-cased, with Java's `\s` and underscores removed.
fn normalize(value: &str) -> String {
    java_trim(value)
        .to_lowercase()
        .chars()
        .filter(|c| !matches!(c, ' ' | '\t' | '\n' | '\u{b}' | '\u{c}' | '\r' | '_'))
        .collect()
}

/// A column name as the header and normalizeColumns read it: "angle of attack" names the angle's column as "aoa" does.
fn column_name(value: &str) -> String {
    let name = normalize(value);
    if name == normalize("angle of attack") {
        "aoa".to_string()
    } else {
        name
    }
}

/// OpenRocketEngine.lookupSeparator: the most frequent of comma, semicolon and tab in the first row, else a comma.
fn lookup_separator(first_row: &str) -> char {
    let (mut commas, mut semicolons, mut tabs) = (0, 0, 0);
    for c in first_row.chars() {
        match c {
            ',' => commas += 1,
            ';' => semicolons += 1,
            '\t' => tabs += 1,
            _ => {}
        }
    }
    if commas >= semicolons && commas >= tabs && commas > 0 {
        ','
    } else if semicolons >= tabs && semicolons > 0 {
        ';'
    } else if tabs > 0 {
        '\t'
    } else {
        ','
    }
}

/// m (with `sticky` set when nonzero bits were dropped below it) times 2^e, rounded to the nearest double, ties to
/// even, as Double.parseDouble rounds a hexadecimal literal.
fn binary_to_double(m: u128, sticky: bool, e: i64) -> f64 {
    if m == 0 {
        return 0.0;
    }
    let length = 128 - i64::from(m.leading_zeros());
    let lowest = length - 1 + e - 52;
    let keep = if lowest < -1074 {
        53 - (-1074 - lowest)
    } else {
        53
    };
    let drop = length - keep;
    // Sticky bits only come with more than 120 significant bits, so a value that keeps every bit has none.
    if drop <= 0 {
        return scale(m as f64, e);
    }
    if drop > length {
        // Below half the finest step a double has there.
        return 0.0;
    }
    if drop == length {
        let half = 1u128 << (length - 1);
        let up = m > half || (m == half && sticky);
        return if up { scale(1.0, e + drop) } else { 0.0 };
    }
    let mut q = m >> drop;
    let rest = m - (q << drop);
    let half = 1u128 << (drop - 1);
    if rest > half || (rest == half && (sticky || q & 1 == 1)) {
        q += 1;
    }
    scale(q as f64, e + drop)
}

/// x times 2^n, exact for every result a double holds.
fn scale(mut x: f64, mut n: i64) -> f64 {
    while n > 1000 {
        x *= 2f64.powi(1000);
        n -= 1000;
    }
    while n < -1000 {
        x *= 2f64.powi(-1000);
        n += 1000;
    }
    x * 2f64.powi(n as i32)
}

/// The digits of a hexadecimal significand, as m with a sticky bit and the binary exponent of its last kept digit.
fn hex_significand(whole: &str, fraction: &str, exponent: i64) -> f64 {
    let mut m: u128 = 0;
    let mut sticky = false;
    let mut e = exponent - 4 * fraction.len() as i64;
    for c in whole.chars().chain(fraction.chars()) {
        let d = c.to_digit(16).unwrap() as u128;
        if m >> 120 == 0 {
            m = m * 16 + d;
        } else {
            sticky |= d != 0;
            e += 4;
        }
    }
    binary_to_double(m, sticky, e)
}

fn all(s: &str, f: impl Fn(char) -> bool) -> bool {
    s.chars().all(f)
}

/// The decimal form `(\d+\.?\d*|\.\d+)([eE][+-]?\d+)?`: whether it matches.
fn decimal_form(s: &str) -> bool {
    let (mantissa, exponent) = match s.find(['e', 'E']) {
        Some(i) => (&s[..i], Some(&s[i + 1..])),
        None => (s, None),
    };
    let mantissa_ok = match mantissa.find('.') {
        Some(i) => {
            let (w, f) = (&mantissa[..i], &mantissa[i + 1..]);
            all(w, |c| c.is_ascii_digit())
                && all(f, |c| c.is_ascii_digit())
                && !(w.is_empty() && f.is_empty())
        }
        None => !mantissa.is_empty() && all(mantissa, |c| c.is_ascii_digit()),
    };
    let exponent_ok = match exponent {
        None => true,
        Some(x) => {
            let digits = x.strip_prefix(['+', '-']).unwrap_or(x);
            !digits.is_empty() && all(digits, |c| c.is_ascii_digit())
        }
    };
    mantissa_ok && exponent_ok
}

/// Double.parseDouble, or None where it throws NumberFormatException.
pub fn java_parse_double(text: &str) -> Option<f64> {
    let s = java_trim(text);
    let (negative, body) = match s.strip_prefix('-') {
        Some(rest) => (true, rest),
        None => (false, s.strip_prefix('+').unwrap_or(s)),
    };
    let sign = |v: f64| if negative { -v } else { v };
    if body == "NaN" {
        return Some(f64::NAN);
    }
    if body == "Infinity" {
        return Some(sign(f64::INFINITY));
    }
    if let Some(hex) = body.strip_prefix("0x").or_else(|| body.strip_prefix("0X")) {
        let hex = hex.strip_suffix(['f', 'F', 'd', 'D']).unwrap_or(hex);
        let p = hex.find(['p', 'P'])?;
        let (significand, exponent) = (&hex[..p], &hex[p + 1..]);
        let digits = exponent.strip_prefix(['+', '-']).unwrap_or(exponent);
        if digits.is_empty() || !all(digits, |c| c.is_ascii_digit()) {
            return None;
        }
        let (whole, fraction) = match significand.find('.') {
            Some(i) => (&significand[..i], &significand[i + 1..]),
            None => (significand, ""),
        };
        if (whole.is_empty() && fraction.is_empty())
            || !all(whole, |c| c.is_ascii_hexdigit())
            || !all(fraction, |c| c.is_ascii_hexdigit())
        {
            return None;
        }
        // An exponent past any double's range saturates.
        let exponent: i64 = exponent
            .parse::<i64>()
            .unwrap_or(if exponent.starts_with('-') {
                -100_000
            } else {
                100_000
            });
        return Some(sign(hex_significand(
            whole,
            fraction,
            exponent.clamp(-100_000, 100_000),
        )));
    }
    let body = body.strip_suffix(['f', 'F', 'd', 'D']).unwrap_or(body);
    if !decimal_form(body) {
        return None;
    }
    body.parse::<f64>().ok().map(sign)
}

/// CsvMachAoALookup.parse's cell read: the trimmed token as a double, or its error.
fn cell(tokens: &[&str], index: usize, column: &str) -> Result<f64, String> {
    let Some(token) = tokens.get(index) else {
        return Err(format!("Row missing value for column '{column}'"));
    };
    let token = java_trim(token);
    java_parse_double(token)
        .ok_or_else(|| format!("Illegal numeric value '{token}' in column '{column}'"))
}

/// CsvMachAoALookup.parseHeader: each column's first index, checked for the Mach column and the required ones.
fn parse_header(
    line: &str,
    required: &[&str],
    separator: char,
) -> Result<Vec<(String, usize)>, String> {
    let mut result: Vec<(String, usize)> = Vec::new();
    for (i, header) in line.split(separator).enumerate() {
        let name = column_name(header);
        if !name.is_empty() && !result.iter().any(|(n, _)| *n == name) {
            result.push((name, i));
        }
    }
    let advice = "Make sure the column is included and you are using the correct field separator.";
    let has = |r: &[(String, usize)], n: &str| r.iter().any(|(k, _)| k == n);
    if !has(&result, "mach") {
        return Err(format!(
            "Lookup table header must contain a 'mach' column. {advice}"
        ));
    }
    for column in required {
        if !has(&result, &column_name(column)) {
            return Err(format!(
                "Lookup table header missing required column '{column}'. {advice}"
            ));
        }
    }
    Ok(result)
}

/// CsvMachAoALookup.parse over the rows, header first; blank rows and rows starting with # are skipped.
fn parse_rows(lines: &[String], required: &[&str], separator: char) -> Result<LookupTable, String> {
    let mut columns: Vec<String> = Vec::new();
    for c in required {
        let name = column_name(c);
        if name != "aoa" && !columns.contains(&name) {
            columns.push(name);
        }
    }
    let mut header: Option<Vec<(String, usize)>> = None;
    let mut rows = Vec::new();
    for raw in lines {
        let line = java_trim(raw);
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let Some(names) = &header else {
            header = Some(parse_header(line, required, separator)?);
            continue;
        };
        let tokens: Vec<&str> = line.split(separator).collect();
        let index = |column: &str| {
            names
                .iter()
                .find(|(n, _)| n == column)
                .map_or(tokens.len(), |(_, i)| *i)
        };
        let mach = cell(&tokens, index("mach"), "mach")?;
        let aoa = if names.iter().any(|(n, _)| n == "aoa") {
            cell(&tokens, index("aoa"), "aoa")?
        } else {
            0.0
        };
        let values = columns
            .iter()
            .map(|c| cell(&tokens, index(c), c))
            .collect::<Result<Vec<_>, _>>()?;
        rows.push(LookupTableRow { mach, aoa, values });
    }
    let Some(header) = header else {
        return Err("Lookup table is missing a header row".to_string());
    };
    if rows.is_empty() {
        return Err("No lookup data added".to_string());
    }
    Ok(LookupTable {
        has_aoa: header.iter().any(|(n, _)| n == "aoa"),
        rows,
    })
}

/// OpenRocketEngine.lookupOf: no rows is no table; a table it cannot read throws, the option's name first.
pub fn lookup_table(
    key: &str,
    lines: Option<&[String]>,
    required: &[&str],
) -> Result<Option<LookupTable>, String> {
    let Some(lines) = lines.filter(|l| !l.is_empty()) else {
        return Ok(None);
    };
    parse_rows(lines, required, lookup_separator(&lines[0]))
        .map(Some)
        .map_err(|e| format!("{key}: {e}"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_as_java_does() {
        assert_eq!(java_parse_double(" 1.5d "), Some(1.5));
        assert_eq!(java_parse_double("-.5e1"), Some(-5.0));
        assert_eq!(java_parse_double("0x1.8p1"), Some(3.0));
        assert_eq!(java_parse_double("0x1p-1074"), Some(f64::from_bits(1)));
        assert_eq!(java_parse_double("0x1p-1075"), Some(0.0));
        assert_eq!(java_parse_double("0x3p-1075"), Some(f64::from_bits(2)));
        assert!(java_parse_double("1e").is_none());
        assert!(java_parse_double(".").is_none());
        assert!(java_parse_double("inf").is_none());
        assert!(java_parse_double("NaN").unwrap().is_nan());
        assert_eq!(java_parse_double("+Infinity"), Some(f64::INFINITY));
        assert_eq!(java_parse_double("-Infinity"), Some(f64::NEG_INFINITY));
        assert_eq!(java_parse_double("+.5e1f"), Some(5.0));
        assert_eq!(
            java_parse_double("0x1.fffffffffffff8p1023"),
            Some(f64::INFINITY)
        );
        assert!(java_parse_double("").is_none());
        assert!(java_parse_double("1,5").is_none());
        assert!(java_parse_double("0x10").is_none());
        assert!(java_parse_double("infinity").is_none());
    }

    #[test]
    fn reads_a_table() {
        let lines: Vec<String> = ["Mach;Angle of attack;CD", "# c", "0.1;0;0.5", "0.2;2;0.6"]
            .iter()
            .map(|s| s.to_string())
            .collect();
        let t = lookup_table("dragLookup", Some(&lines), &["cd"])
            .unwrap()
            .unwrap();
        assert!(t.has_aoa);
        assert_eq!(t.rows[1].values, vec![0.6]);
        let bad: Vec<String> = vec!["mach,cd".into(), "0.1,".into()];
        assert_eq!(
            lookup_table("dragLookup", Some(&bad), &["cd"]).unwrap_err(),
            "dragLookup: Illegal numeric value '' in column 'cd'"
        );
    }
}
