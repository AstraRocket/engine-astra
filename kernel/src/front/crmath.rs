//! Correctly rounded pow, sin, cos and tan, in pure Rust: the same bits in wasm and natively, and the bits Java's
//! Math (HotSpot's intrinsics, engine-java's reference) gives but for the rare argument whose result lies almost
//! exactly halfway between two doubles.
//!
//! Each result is computed in double-double arithmetic (about 106 bits) and rounded once. The working error is below
//! 2^-94 relative, so the rounding is correct unless the exact result lies within that of a midpoint. Two limits,
//! neither reached by any figure the front end computes: sin, cos and tan reduce arguments up to 2^50 in magnitude
//! (beyond it they defer to libm), and a pow result in the subnormal range can be rounded twice.

/// A double-double: `hi + lo`, with `|lo| <= ulp(hi) / 2`.
#[derive(Clone, Copy, Debug)]
struct Dd {
    hi: f64,
    lo: f64,
}

fn two_sum(a: f64, b: f64) -> Dd {
    let s = a + b;
    let bb = s - a;
    let e = (a - (s - bb)) + (b - bb);
    Dd { hi: s, lo: e }
}

fn fast_two_sum(a: f64, b: f64) -> Dd {
    let s = a + b;
    Dd {
        hi: s,
        lo: b - (s - a),
    }
}

/// a * b exactly, through a fused multiply-add (libm's, exact in wasm as natively).
fn two_prod(a: f64, b: f64) -> Dd {
    let p = a * b;
    Dd {
        hi: p,
        lo: libm::fma(a, b, -p),
    }
}

impl Dd {
    const fn from(x: f64) -> Dd {
        Dd { hi: x, lo: 0.0 }
    }

    fn add(self, o: Dd) -> Dd {
        let s = two_sum(self.hi, o.hi);
        let t = two_sum(self.lo, o.lo);
        let s = fast_two_sum(s.hi, s.lo + t.hi);
        fast_two_sum(s.hi, s.lo + t.lo)
    }

    fn neg(self) -> Dd {
        Dd {
            hi: -self.hi,
            lo: -self.lo,
        }
    }

    fn sub(self, o: Dd) -> Dd {
        self.add(o.neg())
    }

    fn mul(self, o: Dd) -> Dd {
        let p = two_prod(self.hi, o.hi);
        fast_two_sum(p.hi, p.lo + (self.hi * o.lo + self.lo * o.hi))
    }

    fn mul_f(self, b: f64) -> Dd {
        let p = two_prod(self.hi, b);
        fast_two_sum(p.hi, p.lo + self.lo * b)
    }

    fn div(self, o: Dd) -> Dd {
        let q1 = self.hi / o.hi;
        let r = self.sub(o.mul_f(q1));
        let q2 = r.hi / o.hi;
        let r = r.sub(o.mul_f(q2));
        let q3 = r.hi / o.hi;
        let q = fast_two_sum(q1, q2);
        q.add(Dd::from(q3))
    }

    fn div_f(self, b: f64) -> Dd {
        self.div(Dd::from(b))
    }

    fn scale(self, s: f64) -> Dd {
        Dd {
            hi: self.hi * s,
            lo: self.lo * s,
        }
    }
}

// ---- sin, cos, tan ----

/// pi/2 as four doubles, each exactly the next 53 bits of it.
const PIO2: [f64; 4] = [
    core::f64::consts::FRAC_PI_2,
    6.123233995736766e-17,
    -1.4973849048591698e-33,
    5.562271104316826e-50,
];

/// Beyond this the four parts of pi/2 no longer reduce to full precision.
const REDUCE_LIMIT: f64 = 1125899906842624.0; // 2^50

/// x = k pi/2 + r: the quadrant k mod 4 and r as a double-double, |r| a little over pi/4 at most.
fn reduce(x: f64) -> (i64, Dd) {
    let k = libm::rint(x * core::f64::consts::FRAC_2_PI);
    let mut r = Dd::from(x);
    for p in PIO2 {
        r = r.sub(two_prod(k, p));
    }
    ((k as i64).rem_euclid(4), r)
}

/// sin and cos of a reduced argument, by their Taylor series in nested form.
fn sin_cos_dd(r: Dd) -> (Dd, Dd) {
    let r2 = r.mul(r);
    let one = Dd::from(1.0);
    // sin r = r (1 - r^2/(2*3) (1 - r^2/(4*5) (...))): 16 terms reach below 2^-110 for |r| <= 0.8.
    let mut s = one;
    let mut c = one;
    for n in (1..=16).rev() {
        let n = n as f64;
        s = one.sub(r2.mul(s).div_f((2.0 * n) * (2.0 * n + 1.0)));
        c = one.sub(r2.mul(c).div_f((2.0 * n - 1.0) * (2.0 * n)));
    }
    (r.mul(s), c)
}

/// Below this, sin x and tan x round to x, and cos x to 1.
const TINY: f64 = 3.725290298461914e-9; // 2^-28

pub fn sin(x: f64) -> f64 {
    if !x.is_finite() {
        return f64::NAN;
    }
    if x.abs() < TINY {
        return x;
    }
    if x.abs() > REDUCE_LIMIT {
        return libm::sin(x);
    }
    let (q, r) = reduce(x);
    let (s, c) = sin_cos_dd(r);
    let v = match q {
        0 => s,
        1 => c,
        2 => s.neg(),
        _ => c.neg(),
    };
    v.hi + v.lo
}

pub fn cos(x: f64) -> f64 {
    if !x.is_finite() {
        return f64::NAN;
    }
    if x.abs() < TINY {
        return 1.0;
    }
    if x.abs() > REDUCE_LIMIT {
        return libm::cos(x);
    }
    let (q, r) = reduce(x);
    let (s, c) = sin_cos_dd(r);
    let v = match q {
        0 => c,
        1 => s.neg(),
        2 => c.neg(),
        _ => s,
    };
    v.hi + v.lo
}

pub fn tan(x: f64) -> f64 {
    if !x.is_finite() {
        return f64::NAN;
    }
    if x.abs() < TINY {
        return x;
    }
    if x.abs() > REDUCE_LIMIT {
        return libm::tan(x);
    }
    let (q, r) = reduce(x);
    let (s, c) = sin_cos_dd(r);
    let v = if q % 2 == 0 { s.div(c) } else { c.div(s).neg() };
    v.hi + v.lo
}

// ---- pow ----

/// ln 2 as three doubles, each exactly the next 53 bits of it.
const LN2: [f64; 3] = [
    core::f64::consts::LN_2,
    2.3190468138462996e-17,
    5.707708438416212e-34,
];
const INV_LN2: f64 = core::f64::consts::LOG2_E;

/// ln x for a finite x > 0, as a double-double.
fn ln_dd(x: f64) -> Dd {
    let mut x = x;
    let mut e: i64 = 0;
    if x < f64::MIN_POSITIVE {
        x *= 18014398509481984.0; // 2^54
        e -= 54;
    }
    let bits = x.to_bits();
    e += ((bits >> 52) & 0x7ff) as i64 - 1023;
    let mut m = f64::from_bits((bits & 0x000f_ffff_ffff_ffff) | 0x3ff0_0000_0000_0000);
    if m > core::f64::consts::SQRT_2 {
        m /= 2.0;
        e += 1;
    }
    // ln m = 2 atanh(s), s = (m - 1)/(m + 1), |s| <= 0.172: 24 terms reach below 2^-110.
    let s = Dd::from(m - 1.0).div(two_sum(m, 1.0));
    let s2 = s.mul(s);
    let mut p = Dd::from(1.0).div_f(49.0);
    for i in (0..24).rev() {
        p = Dd::from(1.0).div_f((2 * i + 1) as f64).add(s2.mul(p));
    }
    let ln_m = s.mul(p).scale(2.0);
    let e = e as f64;
    let mut ln2e = two_prod(e, LN2[0]);
    ln2e = ln2e.add(two_prod(e, LN2[1]));
    ln2e = ln2e.add(Dd::from(e * LN2[2]));
    ln2e.add(ln_m)
}

/// e^t as 2^k times a double-double near 1.
fn exp_dd(t: Dd) -> (i64, Dd) {
    let k = libm::rint(t.hi * INV_LN2);
    let mut r = t;
    for p in LN2 {
        r = r.sub(two_prod(k, p));
    }
    // e^r = (e^(r/64))^64; e^u = 1 + u (1 + u/2 (1 + u/3 (...))) with |u| <= 0.0055 needs 12 terms.
    let u = r.scale(1.0 / 64.0);
    let one = Dd::from(1.0);
    let mut e = one;
    for n in (1..=12).rev() {
        e = one.add(u.mul(e).div_f(n as f64));
    }
    for _ in 0..6 {
        e = e.mul(e);
    }
    (k as i64, e)
}

/// 2^k exactly, for k in the normal exponent range.
fn pow2i(k: i64) -> f64 {
    f64::from_bits(((k + 1023) as u64) << 52)
}

fn is_integer(y: f64) -> bool {
    y == libm::trunc(y)
}

fn is_odd_integer(y: f64) -> bool {
    is_integer(y) && y.abs() < 9007199254740992.0 && (y as i64) % 2 != 0
}

/// Java's Math.pow (and JavaScript's): IEEE pow, but for |x| = 1 with an infinite y, which is NaN.
pub fn pow(x: f64, y: f64) -> f64 {
    if y == 0.0 {
        return 1.0;
    }
    if x.is_nan() || y.is_nan() {
        return f64::NAN;
    }
    if y.is_infinite() {
        let ax = x.abs();
        return if ax == 1.0 {
            f64::NAN
        } else if (ax > 1.0) == (y > 0.0) {
            f64::INFINITY
        } else {
            0.0
        };
    }
    let odd = is_odd_integer(y);
    if x == 0.0 {
        let negative = x.is_sign_negative() && odd;
        let v = if y > 0.0 { 0.0 } else { f64::INFINITY };
        return if negative { -v } else { v };
    }
    if x.is_infinite() {
        let negative = x < 0.0 && odd;
        let v = if y > 0.0 { f64::INFINITY } else { 0.0 };
        return if negative { -v } else { v };
    }
    let mut sign = 1.0;
    let mut ax = x;
    if x < 0.0 {
        if !is_integer(y) {
            return f64::NAN;
        }
        if odd {
            sign = -1.0;
        }
        ax = -x;
    }
    if ax == 1.0 {
        return sign;
    }
    let l = ln_dd(ax);
    // Range first, on the plain product: an infinite y ln x would turn the exact product into NaN.
    let estimate = y * l.hi;
    if estimate > 709.8 {
        return sign * f64::INFINITY;
    }
    if estimate < -745.2 {
        return sign * 0.0;
    }
    let t = two_prod(y, l.hi).add(Dd::from(y * l.lo));
    let (k, e) = exp_dd(t);
    let e = fast_two_sum(e.hi, e.lo);
    // Scaled in two steps so neither factor overflows; exact unless the result is subnormal.
    let k1 = k / 2;
    let k2 = k - k1;
    let v = (e.hi + e.lo) * pow2i(k1) * pow2i(k2);
    sign * v
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Correctly rounded values (checked against 80-digit arithmetic) where the libm crate rounds the other way.
    #[test]
    fn rounds_correctly_where_libm_does_not() {
        assert_eq!(
            pow(0.5586345195770264, 0.4730219841003418),
            0.759251878869288
        );
        assert_eq!(
            pow(1.2266271114349365, 1.7975554466247559),
            1.4436627287255497
        );
        assert_eq!(
            pow(0.5653557777404785, 2.17092227935791),
            0.28994121414176904
        );
        assert_eq!(sin(5.07014274597168), -0.9366857524530903);
        assert_eq!(sin(0.7648253440856934), 0.6924109943060265);
        assert_eq!(sin(-5.305519104003906), 0.829195132525705);
        assert_eq!(cos(2.649669647216797), -0.8814262111732128);
        assert_eq!(cos(8.374488353729248), -0.4973198151561344);
        assert_eq!(cos(-9.821007251739502), -0.9225228258545823);
        assert_eq!(tan(-6.546039581298828), -0.2690801362689141);
        assert_eq!(tan(-9.716296195983887), -0.3000669716374578);
        assert_eq!(tan(-6.916438937187195), -0.7341098834066079);
    }

    #[test]
    fn exact_results_stay_exact() {
        assert_eq!(pow(2.0, 0.5), core::f64::consts::SQRT_2);
        assert_eq!(pow(2.0, 10.0), 1024.0);
        assert_eq!(pow(10.0, -2.0), 0.01);
        assert_eq!(pow(-2.0, 3.0), -8.0);
        assert_eq!(pow(0.25, 1.5), 0.125);
        assert_eq!(sin(core::f64::consts::PI), 1.2246467991473532e-16);
        assert_eq!(cos(core::f64::consts::FRAC_PI_2), 6.123233995736766e-17);
    }

    /// Java's Math.pow special cases, which are JavaScript's too.
    #[test]
    fn pow_special_cases_are_javas() {
        let inf = f64::INFINITY;
        assert_eq!(pow(f64::NAN, 0.0), 1.0);
        assert!(pow(1.0, f64::NAN).is_nan());
        assert!(pow(1.0, inf).is_nan());
        assert!(pow(-1.0, -inf).is_nan());
        assert!(pow(-2.0, 0.5).is_nan());
        assert_eq!(pow(0.5, inf), 0.0);
        assert_eq!(pow(2.0, inf), inf);
        assert_eq!(pow(2.0, -inf), 0.0);
        assert_eq!(pow(-0.0, 3.0).to_bits(), (-0.0f64).to_bits());
        assert_eq!(pow(-0.0, 2.0).to_bits(), 0.0f64.to_bits());
        assert_eq!(pow(-0.0, -3.0), -inf);
        assert_eq!(pow(-inf, 3.0), -inf);
        assert_eq!(pow(-inf, -3.0).to_bits(), (-0.0f64).to_bits());
        assert_eq!(pow(10.0, f64::MAX), inf);
        assert_eq!(pow(0.1, f64::MAX), 0.0);
        assert_eq!(pow(-3.0, f64::MAX), inf);
    }

    #[test]
    fn trig_edges() {
        assert_eq!(sin(-0.0).to_bits(), (-0.0f64).to_bits());
        assert_eq!(tan(-0.0).to_bits(), (-0.0f64).to_bits());
        assert_eq!(cos(-0.0), 1.0);
        assert!(sin(f64::INFINITY).is_nan());
        assert!(cos(f64::NAN).is_nan());
        assert_eq!(sin(1e-300), 1e-300);
    }
}
