//! OpenRocket's units as its texts print them (unit/Unit, GeneralUnit, InchUnit, DegreeUnit): lengths as the geometry
//! check compares them, in the unit the user chose, where two lengths are "the same" when their texts are, so the unit
//! decides which steps and gaps are reported; and the speeds and angles a flight's warnings print, in the default
//! units, which reach the host as OpenRocket writes them.
use crate::front::math::rint;

/// UnitGroup.UNITS_LENGTH: the symbols setLengthUnit accepts, each with its multiplier and whether it is InchUnit.
fn length_unit(symbol: &str) -> Option<(f64, bool)> {
    Some(match symbol {
        "mm" => (0.001, false),
        "cm" => (0.01, false),
        "m" => (1.0, false),
        "in" => (0.0254, true),
        "ft" => (0.3048, false),
        _ => return None,
    })
}

/// The fractional-inch unit OpenRocket also accepts (FractionalUnit: 64ths of an inch, labeled "in").
pub const FRACTIONAL_INCH: &str = "in/64";

/// setLengthUnit: a symbol OpenRocket does not know leaves the unit as it was.
pub fn is_length_unit(symbol: &str) -> bool {
    length_unit(symbol).is_some() || symbol == FRACTIONAL_INCH
}

/// Exact powers of ten for the few places formatted here.
fn ten_to(decimals: usize) -> f64 {
    [1.0, 10.0, 100.0, 1000.0][decimals]
}

/// The digits of |x| to `decimals` places, as JavaScript's toFixed writes them when x is no tie: the exact binary
/// value rounded, which is what Rust's formatting does too.
fn fixed(x: f64, decimals: usize) -> String {
    format!("{:.*}", decimals, x)
}

/// DecimalFormat with HALF_EVEN rounding to `decimals` places. A tie is only possible for a value with few binary
/// fraction bits, where the scaled value is exact, so it is detected there and rounded to even.
fn format_half_even(value: f64, decimals: usize, trim: bool) -> String {
    let scale = ten_to(decimals);
    let scaled = value.abs() * scale;
    let mut digits = if (scaled * 2.0).fract() == 0.0 && scaled.fract() != 0.0 {
        fixed(rint(scaled) / scale, decimals)
    } else {
        fixed(value.abs(), decimals)
    };
    if trim && decimals > 0 {
        // /0{1,2}$/ then /\.$/ to ".0".
        for _ in 0..2 {
            if digits.ends_with('0') {
                digits.pop();
            } else {
                break;
            }
        }
        if digits.ends_with('.') {
            digits.push('0');
        }
    }
    if value < 0.0 || (value == 0.0 && value.is_sign_negative()) {
        format!("-{digits}")
    } else {
        digits
    }
}

/// JavaScript's Math.sign.
fn sign(x: f64) -> f64 {
    if x.is_nan() || x == 0.0 {
        x
    } else if x > 0.0 {
        1.0
    } else {
        -1.0
    }
}

/// Unit.roundForDecimalFormat, or InchUnit's three places.
fn round_for_decimal_format(val: f64, inch: bool) -> f64 {
    if inch {
        return rint(val * 1000.0) / 1000.0;
    }
    let s = sign(val);
    let mut val = val.abs();
    let mut mul = 1.0;
    while val < 100.0 && mul < 1000.0 {
        mul *= 10.0;
        val *= 10.0;
    }
    (rint(val) / mul) * s
}

/// Unit.toString(value): "#" from 100 up, "0" near zero, else "0.0##" of the rounded value.
fn unit_to_string(value: f64, multiplier: f64, inch: bool) -> String {
    if value.is_nan() {
        return "N/A".into();
    }
    let mut val = value / multiplier;
    if val.abs() > 1.0e6 {
        let exponent = libm::floor(libm::log10(val.abs()));
        let mantissa = val / crate::front::crmath::pow(10.0, exponent);
        return format!(
            "{}E{}",
            format_half_even(mantissa, 2, false),
            exponent as i64
        );
    }
    if val.abs() >= 100.0 {
        return format_half_even(val, 0, false);
    }
    if val.abs() <= 0.0005 {
        return "0".into();
    }
    val = round_for_decimal_format(val, inch);
    if (val - libm::floor(val)).abs() < 0.0001 {
        return format_half_even(val, 0, false);
    }
    format_half_even(val, 3, true)
}

const SUPERSCRIPT: [char; 10] = ['⁰', '¹', '²', '³', '⁴', '⁵', '⁶', '⁷', '⁸', '⁹'];
const SUBSCRIPT: [char; 10] = ['₀', '₁', '₂', '₃', '₄', '₅', '₆', '₇', '₈', '₉'];

/// FractionalUnit's numeratorString and denominatorString: the digits as superscripts or subscripts.
fn digits_in(value: f64, set: &[char; 10]) -> String {
    if value == 0.0 {
        return "0".into();
    }
    let mut rep = Vec::new();
    let mut v = value as u64;
    while v > 0 {
        rep.push(set[(v % 10) as usize]);
        v /= 10;
    }
    rep.iter().rev().collect()
}

/// DecimalFormat("#") with HALF_EVEN rounding: a whole number, its sign kept even for zero.
fn whole_text(value: f64) -> String {
    let digits = fixed(rint(value.abs()), 0);
    if value < 0.0 || (value == 0.0 && value.is_sign_negative()) {
        format!("-{digits}")
    } else {
        digits
    }
}

/// FractionalUnit.toString for 64ths of an inch: the value rounded to the nearest 64th (Math.IEEEremainder, ties to
/// even), written as a whole number and a reduced fraction. A 64th is within the unit's own tolerance of any value, so
/// its decimal form is never taken.
fn fractional_inch_text(value: f64) -> String {
    let correct_val = value / 0.0254;
    let fraction_value = 1.0 / 64.0;
    let val = correct_val - (correct_val - rint(correct_val * 64.0) / 64.0);
    let s = sign(val);
    let mut pos_value = s * val;
    let int_part = libm::floor(pos_value);
    let mut frac = rint((pos_value - int_part) / fraction_value);
    let mut frac_base = 64.0;
    while frac > 0.0 && frac_base > 2.0 && frac % 2.0 == 0.0 {
        frac /= 2.0;
        frac_base /= 2.0;
    }
    pos_value *= s;
    // Chars.FRACTION, the fraction slash.
    let fraction = format!(
        "{}\u{2044}{}",
        digits_in(frac, &SUPERSCRIPT),
        digits_in(frac_base, &SUBSCRIPT)
    );
    if frac == 0.0 {
        return whole_text(pos_value);
    }
    if int_part == 0.0 {
        return format!("{}{fraction}", if s < 0.0 { "-" } else { "" });
    }
    format!("{} {fraction}", whole_text(s * int_part))
}

/// Unit.toStringUnit in the given length unit.
pub fn length_text(symbol: &str, value: f64) -> Result<String, String> {
    if symbol == FRACTIONAL_INCH {
        return Ok(if value.is_nan() {
            "N/A".into()
        } else {
            format!("{} in", fractional_inch_text(value))
        });
    }
    let (multiplier, inch) =
        length_unit(symbol).ok_or_else(|| format!("Unknown length unit '{symbol}'"))?;
    if value.is_nan() {
        return Ok("N/A".into());
    }
    Ok(format!(
        "{} {symbol}",
        unit_to_string(value, multiplier, inch)
    ))
}

/// UNITS_VELOCITY's default unit, m/s, as toStringUnit prints a speed.
pub fn velocity_text(value: f64) -> String {
    if value.is_nan() {
        return "N/A".into();
    }
    format!("{} m/s", unit_to_string(value, 1.0, false))
}

/// UNITS_ANGLE's default unit, DegreeUnit: DecimalFormat("0.#") of the degrees, the sign with no space before it.
pub fn degree_text(rad: f64) -> String {
    if rad.is_nan() {
        return "N/A".into();
    }
    let text = format_half_even(rad / (core::f64::consts::PI / 180.0), 1, false);
    let text = text.strip_suffix(".0").map_or(text.clone(), str::to_string);
    format!("{text}°")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lengths_print_as_openrocket_prints_them() {
        let t = |u: &str, v: f64| length_text(u, v).unwrap();
        assert_eq!(t("cm", 0.0254), "2.54 cm");
        assert_eq!(t("cm", 0.025), "2.5 cm");
        assert_eq!(t("mm", 0.1), "100 mm");
        assert_eq!(t("m", 0.0), "0 m");
        assert_eq!(t("m", f64::NAN), "N/A");
        assert_eq!(t("in", 0.0254), "1 in");
        assert_eq!(t("in", 0.03), "1.181 in");
        assert_eq!(t("cm", -0.0125), "-1.25 cm");
        assert_eq!(t(FRACTIONAL_INCH, 0.0254 * 1.5), "1 ¹\u{2044}₂ in");
        assert_eq!(t(FRACTIONAL_INCH, 0.0254 * 0.25), "¹\u{2044}₄ in");
        assert_eq!(t(FRACTIONAL_INCH, 0.0254 * 2.0), "2 in");
        assert!(length_text("yd", 1.0).is_err());
    }

    #[test]
    fn half_even_ties() {
        assert_eq!(format_half_even(0.125, 2, false), "0.12");
        assert_eq!(format_half_even(0.375, 2, false), "0.38");
        assert_eq!(format_half_even(2.5, 0, false), "2");
        assert_eq!(format_half_even(-0.0, 1, false), "-0.0");
        assert_eq!(degree_text(core::f64::consts::PI / 4.0), "45°");
        assert_eq!(velocity_text(343.2), "343 m/s");
    }
}
