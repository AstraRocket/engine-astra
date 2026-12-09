//! OpenRocket's Coordinate and Transformation (util/Coordinate.java, util/Transformation.java) and the MathUtil the
//! mass model adds to `aero::math` with the same operation order, so results agree to the last bit. JavaScript's
//! Math.max and Math.min are Java's (`jmax`, `jmin`): NaN wins, and +0 is above -0.
pub use crate::aero::math::{
    EPSILON, clamp, equals, equals_within, hypot, jmax, jmin, mmax, mmin, pow2, safe_sqrt,
};
use core::f64::consts::PI;

pub fn pow3(x: f64) -> f64 {
    x * x * x
}

/// Java's Math.pow, correctly rounded (`crmath::pow`). The exact cases first, each already the correctly rounded
/// answer and cheaper: y of 0, 1, -1, 2 and a half.
pub fn jpow(x: f64, y: f64) -> f64 {
    if y == 0.0 {
        return 1.0;
    }
    if x.is_nan() || y.is_nan() {
        return f64::NAN;
    }
    if y == 1.0 {
        return x;
    }
    if y == -1.0 {
        return 1.0 / x;
    }
    if y == 2.0 {
        return x * x;
    }
    if y == 0.5 && x.is_sign_positive() {
        return f64::sqrt(x);
    }
    super::crmath::pow(x, y)
}

/// JavaScript's Math.round: the nearest whole number, a half toward positive infinity.
pub fn jround(x: f64) -> f64 {
    if !x.is_finite() {
        return x;
    }
    let f = libm::floor(x);
    if x - f >= 0.5 { f + 1.0 } else { f }
}

/// Java's Math.rint: round half to even.
pub fn rint(x: f64) -> f64 {
    if !x.is_finite() {
        return x;
    }
    let f = libm::floor(x);
    let diff = x - f;
    if diff < 0.5 {
        return f;
    }
    if diff > 0.5 {
        return f + 1.0;
    }
    if f % 2.0 == 0.0 { f } else { f + 1.0 }
}

/// MathUtil.reducePi: into [-pi, pi].
pub fn reduce_pi(x: f64) -> f64 {
    let d = rint(x / (2.0 * PI));
    x - d * 2.0 * PI
}

/// MathUtil.reduce2Pi: into [0, 2 pi).
pub fn reduce_2pi(x: f64) -> f64 {
    let d = libm::floor(x / (2.0 * PI));
    x - d * 2.0 * PI
}

/// Java's String.hashCode, over UTF-16 code units, which keys OpenRocket's analysis rows for motors.
pub fn java_string_hash(s: &str) -> i32 {
    let mut h: i32 = 0;
    for u in s.encode_utf16() {
        h = h.wrapping_mul(31).wrapping_add(i32::from(u));
    }
    h
}

/// util/Coordinate: x along the rocket axis from the nose tip, w the mass (or a volume or area).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Coord {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub w: f64,
}

impl Coord {
    pub const ZERO: Coord = Coord::new(0.0, 0.0, 0.0, 0.0);
    pub const NAN: Coord = Coord::new(f64::NAN, f64::NAN, f64::NAN, f64::NAN);

    pub const fn new(x: f64, y: f64, z: f64, w: f64) -> Coord {
        Coord { x, y, z, w }
    }

    pub const fn x(x: f64) -> Coord {
        Coord::new(x, 0.0, 0.0, 0.0)
    }

    pub fn is_nan(&self) -> bool {
        self.x.is_nan() || self.y.is_nan() || self.z.is_nan() || self.w.is_nan()
    }

    pub fn set_x(&self, x: f64) -> Coord {
        Coord::new(x, self.y, self.z, self.w)
    }

    pub fn set_y(&self, y: f64) -> Coord {
        Coord::new(self.x, y, self.z, self.w)
    }

    pub fn set_weight(&self, w: f64) -> Coord {
        Coord::new(self.x, self.y, self.z, w)
    }

    /// Coordinate.add(CoordinateIF): weights add too.
    pub fn add(&self, o: &Coord) -> Coord {
        Coord::new(self.x + o.x, self.y + o.y, self.z + o.z, self.w + o.w)
    }

    /// Coordinate.add(x, y, z): the weight is kept.
    pub fn add_xyz(&self, x: f64, y: f64, z: f64) -> Coord {
        Coord::new(self.x + x, self.y + y, self.z + z, self.w)
    }

    pub fn multiply(&self, m: f64) -> Coord {
        Coord::new(self.x * m, self.y * m, self.z * m, self.w * m)
    }

    /// Coordinate.average: the weighted mean, the weights summed; a near-zero total takes the plain mean.
    pub fn average(&self, o: Option<&Coord>) -> Coord {
        let Some(o) = o else { return *self };
        let mut w1 = self.w + o.w;
        let (x1, y1, z1);
        if w1.abs() < pow2(EPSILON) {
            x1 = (self.x + o.x) / 2.0;
            y1 = (self.y + o.y) / 2.0;
            z1 = (self.z + o.z) / 2.0;
            w1 = 0.0;
        } else {
            x1 = (self.x * self.w + o.x * o.w) / w1;
            y1 = (self.y * self.w + o.y * o.w) / w1;
            z1 = (self.z * self.w + o.z * o.w) / w1;
        }
        Coord::new(x1, y1, z1, w1)
    }
}

/// Coordinate.sub: the weight is kept.
pub fn sub(a: &Coord, b: &Coord) -> Coord {
    Coord::new(a.x - b.x, a.y - b.y, a.z - b.z, a.w)
}

/// Transformation.ANGLE_EPSILON: a smaller rotation is the identity.
const ANGLE_EPSILON: f64 = 0.000_000_001;

pub type Matrix = [[f64; 3]; 3];

const IDENTITY_MATRIX: Matrix = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// util/Transformation: a rotation matrix applied before a translation, composed in OpenRocket's order.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Transformation {
    rotation: Matrix,
    translate: Coord,
}

impl Transformation {
    pub const IDENTITY: Transformation = Transformation {
        rotation: IDENTITY_MATRIX,
        translate: Coord::ZERO,
    };

    /// getTranslationTransform(CoordinateIF): the coordinate itself, weight included, is the translation.
    pub fn translation(t: Coord) -> Transformation {
        Transformation {
            rotation: IDENTITY_MATRIX,
            translate: t,
        }
    }

    pub fn rotate_x(theta: f64) -> Transformation {
        if ANGLE_EPSILON > theta.abs() {
            return Transformation::IDENTITY;
        }
        let (c, s) = (super::crmath::cos(theta), super::crmath::sin(theta));
        Transformation {
            rotation: [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]],
            translate: Coord::ZERO,
        }
    }

    pub fn rotate_y(theta: f64) -> Transformation {
        if ANGLE_EPSILON > theta.abs() {
            return Transformation::IDENTITY;
        }
        let (c, s) = (super::crmath::cos(theta), super::crmath::sin(theta));
        Transformation {
            rotation: [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]],
            translate: Coord::ZERO,
        }
    }

    pub fn get_translate(&self) -> Coord {
        self.translate
    }

    /// The rotation's rows.
    pub fn matrix(&self) -> &Matrix {
        &self.rotation
    }

    /// The rotation's first row, which takes a local x to the absolute frame.
    pub fn rotation_row_x(&self) -> [f64; 3] {
        self.rotation[0]
    }

    /// getXrotation: the roll about the axis.
    pub fn get_x_rotation(&self) -> f64 {
        let r = &self.rotation;
        libm::atan2((r[2][1] - r[1][2]) / 2.0, (r[1][1] + r[2][2]) / 2.0)
    }

    pub fn transform(&self, c: &Coord) -> Coord {
        let r = &self.rotation;
        let t = &self.translate;
        let x = r[0][0] * c.x + r[0][1] * c.y + r[0][2] * c.z + t.x;
        let y = r[1][0] * c.x + r[1][1] * c.y + r[1][2] * c.z + t.y;
        let z = r[2][0] * c.x + r[2][1] * c.y + r[2][2] * c.z + t.z;
        Coord::new(x, y, z, c.w)
    }

    pub fn linear_transform(&self, c: &Coord) -> Coord {
        let r = &self.rotation;
        let x = r[0][0] * c.x + r[0][1] * c.y + r[0][2] * c.z;
        let y = r[1][0] * c.x + r[1][1] * c.y + r[1][2] * c.z;
        let z = r[2][0] * c.x + r[2][1] * c.y + r[2][2] * c.z;
        Coord::new(x, y, z, c.w)
    }

    /// applyTransformation: this after other, C(Ax + b) + d.
    pub fn apply_transformation(&self, other: &Transformation) -> Transformation {
        let translate = self.linear_transform(&other.translate).add(&self.translate);
        let o = &other.rotation;
        let row = |i: usize| -> [f64; 3] {
            let [x, y, z] = self.rotation[i];
            [
                x * o[0][0] + y * o[1][0] + z * o[2][0],
                x * o[0][1] + y * o[1][1] + z * o[2][1],
                x * o[0][2] + y * o[1][2] + z * o[2][2],
            ]
        };
        Transformation {
            rotation: [row(0), row(1), row(2)],
            translate,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rint_rounds_half_to_even() {
        assert_eq!(rint(0.5), 0.0);
        assert_eq!(rint(1.5), 2.0);
        assert_eq!(rint(2.5), 2.0);
        assert_eq!(rint(-1.5), -2.0);
        assert_eq!(rint(2.4), 2.0);
    }

    #[test]
    fn java_string_hash_matches_java() {
        assert_eq!(java_string_hash(""), 0);
        assert_eq!(java_string_hash("abc"), 96354);
        assert_eq!(
            java_string_hash("Estes C6"),
            "Estes C6"
                .encode_utf16()
                .fold(0i32, |h, u| h.wrapping_mul(31).wrapping_add(i32::from(u)))
        );
    }
}
