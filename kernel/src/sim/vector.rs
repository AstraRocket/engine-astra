//! The vector arithmetic the integrator runs on, in OpenRocket's operation order so a result agrees to the last bit:
//! util/Coordinate and MutableCoordinate (x, y, z only: the weight never reaches a flight figure), Quaternion and
//! Rotation2D.
use crate::aero::math::{EPSILON, hypot, safe_sqrt};

/// A point or vector in the simulation's frames.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    pub const ZERO: Vec3 = Vec3 {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    /// CoordinateIF.length: safeSqrt of the squared components.
    pub fn length(self) -> f64 {
        safe_sqrt(self.x * self.x + self.y * self.y + self.z * self.z)
    }

    /// CoordinateIF.length2.
    pub fn length2(self) -> f64 {
        self.x * self.x + self.y * self.y + self.z * self.z
    }

    pub fn plus(self, o: Vec3) -> Vec3 {
        Vec3::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }

    pub fn minus(self, o: Vec3) -> Vec3 {
        Vec3::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }

    /// addScaled: each component plus the other's times the scale.
    pub fn add_scaled(self, o: Vec3, scale: f64) -> Vec3 {
        Vec3::new(
            self.x + o.x * scale,
            self.y + o.y * scale,
            self.z + o.z * scale,
        )
    }

    pub fn multiply(self, m: f64) -> Vec3 {
        Vec3::new(self.x * m, self.y * m, self.z * m)
    }

    pub fn dot(self, o: Vec3) -> f64 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }

    pub fn is_nan(self) -> bool {
        self.x.is_nan() || self.y.is_nan() || self.z.is_nan()
    }

    /// The RK4 sum `clear().addScaled(b, 2).addScaled(c, 2).add(a).add(d).multiply(h)`, in that order.
    pub fn rk4(a: Vec3, b: Vec3, c: Vec3, d: Vec3, h: f64) -> Vec3 {
        let mut s = Vec3::ZERO.add_scaled(b, 2.0);
        s = s.add_scaled(c, 2.0);
        s = s.plus(a);
        s = s.plus(d);
        s.multiply(h)
    }
}

/// util/Quaternion: w + xi + yj + zk.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quat {
    pub w: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Quat {
    pub const IDENTITY: Quat = Quat {
        w: 1.0,
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    /// Quaternion.rotation(CoordinateIF): a rotation by the vector's length about its direction.
    pub fn rotation(r: Vec3) -> Quat {
        let length = r.length();
        if length < 0.000001 {
            return Quat::IDENTITY;
        }
        let sin = libm::sin(length / 2.0);
        let cos = libm::cos(length / 2.0);
        Quat {
            w: cos,
            x: sin * r.x / length,
            y: sin * r.y / length,
            z: sin * r.z / length,
        }
    }

    /// multiplyLeft: `other * self`.
    pub fn multiply_left(self, o: Quat) -> Quat {
        Quat {
            w: o.w * self.w - o.x * self.x - o.y * self.y - o.z * self.z,
            x: o.w * self.x + o.x * self.w + o.y * self.z - o.z * self.y,
            y: o.w * self.y + o.y * self.w + o.z * self.x - o.x * self.z,
            z: o.w * self.z + o.z * self.w + o.x * self.y - o.y * self.x,
        }
    }

    pub fn norm2(self) -> f64 {
        self.x * self.x + self.y * self.y + self.z * self.z + self.w * self.w
    }

    /// normalizeIfNecessary: divided by its norm only when the squared norm drifts past 1e-6.
    pub fn normalize_if_necessary(self) -> Quat {
        let n2 = self.norm2();
        if !(n2 < 0.999999 || n2 > 1.000001) {
            return self;
        }
        let n = safe_sqrt(self.x * self.x + self.y * self.y + self.z * self.z + self.w * self.w);
        Quat {
            w: self.w / n,
            x: self.x / n,
            y: self.y / n,
            z: self.z / n,
        }
    }

    /// rotate and rotateInPlace: rocket coordinates into world coordinates.
    pub fn rotate(self, c: Vec3) -> Vec3 {
        let (w, x, y, z) = (self.w, self.x, self.y, self.z);
        let a = -x * c.x - y * c.y - z * c.z;
        let b = w * c.x + y * c.z - z * c.y;
        let cc = w * c.y - x * c.z + z * c.x;
        let d = w * c.z + x * c.y - y * c.x;
        Vec3::new(
            -a * x + b * w - cc * z + d * y,
            -a * y + b * z + cc * w - d * x,
            -a * z - b * y + cc * x + d * w,
        )
    }

    /// invRotate and invRotateInPlace: world coordinates into rocket coordinates.
    pub fn inv_rotate(self, c: Vec3) -> Vec3 {
        let (w, x, y, z) = (self.w, self.x, self.y, self.z);
        let a = x * c.x + y * c.y + z * c.z;
        let b = w * c.x - y * c.z + z * c.y;
        let cc = w * c.y + x * c.z - z * c.x;
        let d = w * c.z - x * c.y + y * c.x;
        Vec3::new(
            a * x + b * w + cc * z - d * y,
            a * y - b * z + cc * w + d * x,
            a * z + b * y - cc * x + d * w,
        )
    }

    /// rotateZ: where the rocket's axis points in world coordinates.
    pub fn rotate_z(self) -> Vec3 {
        let (w, x, y, z) = (self.w, self.x, self.y, self.z);
        Vec3::new(
            2.0 * (w * y + x * z),
            2.0 * (y * z - w * x),
            w * w - x * x - y * y + z * z,
        )
    }

    pub fn is_nan(self) -> bool {
        self.x.is_nan() || self.y.is_nan() || self.z.is_nan() || self.w.is_nan()
    }
}

/// util/Rotation2D: a rotation about the z axis by its sine and cosine.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rotation2D {
    pub sin: f64,
    pub cos: f64,
}

impl Rotation2D {
    pub const ID: Rotation2D = Rotation2D { sin: 0.0, cos: 1.0 };

    /// rotateZInPlace.
    pub fn rotate_z(self, c: Vec3) -> Vec3 {
        Vec3::new(
            self.cos * c.x - self.sin * c.y,
            self.cos * c.y + self.sin * c.x,
            c.z,
        )
    }
}

/// MathUtil.hypot of a vector's x and y.
pub fn hypot_xy(v: Vec3) -> f64 {
    hypot(v.x, v.y)
}

/// MathUtil.equals for a distance from zero.
pub fn is_zero(d: f64) -> bool {
    d.abs() < EPSILON / 2.0
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::PI;

    #[test]
    fn a_rotation_turns_and_its_inverse_turns_back() {
        let q = Quat::rotation(Vec3::new(0.0, 0.0, PI / 2.0));
        let v = q.rotate(Vec3::new(1.0, 0.0, 0.0));
        assert!((v.x).abs() < 1e-15 && (v.y - 1.0).abs() < 1e-15);
        let back = q.inv_rotate(v);
        assert!((back.x - 1.0).abs() < 1e-15 && back.y.abs() < 1e-15);
        assert_eq!(Quat::rotation(Vec3::new(1e-7, 0.0, 0.0)), Quat::IDENTITY);
    }

    #[test]
    fn the_axis_of_an_unrotated_rocket_is_up() {
        assert_eq!(Quat::IDENTITY.rotate_z(), Vec3::new(0.0, 0.0, 1.0));
        let tilted = Quat::rotation(Vec3::new(0.0, 0.1, 0.0));
        let z = tilted.rotate_z();
        assert!((z.x - libm::sin(0.1)).abs() < 1e-15 && (z.z - libm::cos(0.1)).abs() < 1e-15);
    }

    #[test]
    fn composed_rotations_multiply_left() {
        let a = Quat::rotation(Vec3::new(0.0, 0.0, 0.3));
        let b = Quat::rotation(Vec3::new(0.0, 0.0, 0.4));
        let ab = a.multiply_left(b);
        let one = Quat::rotation(Vec3::new(0.0, 0.0, 0.7));
        assert!((ab.w - one.w).abs() < 1e-15 && (ab.z - one.z).abs() < 1e-15);
        let drifted = Quat {
            w: 1.01,
            ..Quat::IDENTITY
        };
        assert_eq!(drifted.normalize_if_necessary(), Quat::IDENTITY);
        let close = Quat {
            w: 1.0000001,
            ..Quat::IDENTITY
        };
        assert_eq!(close.normalize_if_necessary(), close);
    }

    #[test]
    fn the_rk4_sum_weights_the_middle_samples_twice() {
        let s = Vec3::rk4(
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(3.0, 0.0, 0.0),
            Vec3::new(4.0, 0.0, 0.0),
            0.5,
        );
        assert_eq!(s.x, (2.0 * 2.0 + 3.0 * 2.0 + 1.0 + 4.0) * 0.5);
        assert_eq!(
            Rotation2D::ID.rotate_z(Vec3::new(1.0, 2.0, 3.0)),
            Vec3::new(1.0, 2.0, 3.0)
        );
    }
}
