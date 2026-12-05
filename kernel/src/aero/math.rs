//! OpenRocket's MathUtil and the java.lang.Math semantics the aero terms rely on. Every transcendental goes through
//! `libm`, so a native test build and the WASM build compute the same bits.
//!
//! The one exception is the square root, which the whole kernel takes from `f64::sqrt`: the WASM `f64.sqrt`
//! instruction, and the native build's own. IEEE 754 requires sqrt to be correctly rounded and the WASM spec requires
//! `f64.sqrt` to follow it, as `libm::sqrt` does, so the two give the same result for every argument (NaN for a
//! negative one). The instruction is far cheaper than `libm`'s software routine, which a flight calls many times a
//! step.

/// MathUtil.EPSILON.
pub const EPSILON: f64 = 0.000_000_01;

pub fn pow2(x: f64) -> f64 {
    x * x
}

/// MathUtil.equals: relative tolerance, absolute near zero.
pub fn equals(a: f64, b: f64) -> bool {
    equals_within(a, b, EPSILON)
}

pub fn equals_within(a: f64, b: f64, epsilon: f64) -> bool {
    let absb = b.abs();
    if absb < epsilon / 2.0 {
        return a.abs() < epsilon / 2.0;
    }
    (a - b).abs() < epsilon * absb
}

/// MathUtil.min: a NaN second argument is ignored.
pub fn mmin(x: f64, y: f64) -> f64 {
    if y.is_nan() {
        return x;
    }
    if x < y { x } else { y }
}

/// MathUtil.max: a NaN first argument is ignored.
pub fn mmax(x: f64, y: f64) -> f64 {
    if x.is_nan() {
        return y;
    }
    if x < y { y } else { x }
}

/// MathUtil.min(x, y, z).
pub fn mmin3(x: f64, y: f64, z: f64) -> f64 {
    if x < y || y.is_nan() {
        mmin(x, z)
    } else {
        mmin(y, z)
    }
}

/// MathUtil.clamp.
pub fn clamp(x: f64, min: f64, max: f64) -> f64 {
    if x < min {
        return min;
    }
    if x > max {
        return max;
    }
    x
}

/// MathUtil.safeSqrt: a negative argument gives 0.
pub fn safe_sqrt(d: f64) -> f64 {
    if d < 0.0 { 0.0 } else { f64::sqrt(d) }
}

/// MathUtil.hypot, deliberately not the rounding-careful hypot.
pub fn hypot(x: f64, y: f64) -> f64 {
    f64::sqrt(x * x + y * y)
}

/// java.lang.Math.max: NaN wins, and +0 is above -0.
pub fn jmax(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        return f64::NAN;
    }
    if a == b {
        return if a.is_sign_negative() { b } else { a };
    }
    if a > b { a } else { b }
}

/// java.lang.Math.min: NaN wins, and -0 is below +0.
pub fn jmin(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        return f64::NAN;
    }
    if a == b {
        return if a.is_sign_negative() { a } else { b };
    }
    if a < b { a } else { b }
}

/// MathUtil.reduce2Pi: into [0, 2 pi).
pub fn reduce_2pi(x: f64) -> f64 {
    let d = libm::floor(x / (2.0 * core::f64::consts::PI));
    x - d * 2.0 * core::f64::consts::PI
}

/// Coordinate.average, x and weight only (every CP here lies on the axis).
pub fn average(x0: f64, w0: f64, x1: f64, w1: f64) -> (f64, f64) {
    let w = w0 + w1;
    if w.abs() < pow2(EPSILON) {
        return ((x0 + x1) / 2.0, 0.0);
    }
    ((x0 * w0 + x1 * w1) / w, w)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn equals_is_relative_and_absolute_near_zero() {
        assert!(equals(1.0, 1.0 + 1e-9));
        assert!(!equals(1.0, 1.0 + 1e-7));
        assert!(equals(0.0, 4e-9));
        assert!(!equals(0.0, 6e-9));
    }

    #[test]
    fn mathutil_min_max_ignore_one_nan() {
        assert_eq!(mmin(1.0, f64::NAN), 1.0);
        assert_eq!(mmin(f64::NAN, 1.0), 1.0);
        assert_eq!(mmax(f64::NAN, 2.0), 2.0);
        assert_eq!(mmin3(3.0, f64::NAN, 2.0), 2.0);
    }

    #[test]
    fn java_min_max_propagate_nan_and_order_zeros() {
        assert!(jmax(f64::NAN, 1.0).is_nan());
        assert!(jmax(-0.0, 0.0).is_sign_positive());
        assert!(jmin(0.0, -0.0).is_sign_negative());
    }

    #[test]
    fn average_weights_and_falls_back_to_the_plain_mean() {
        assert_eq!(average(1.0, 1.0, 3.0, 3.0), (2.5, 4.0));
        assert_eq!(average(1.0, 0.0, 3.0, 0.0), (2.0, 0.0));
    }
}
