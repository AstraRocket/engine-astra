//! The mass arithmetic the simulation's mass model runs on: util/Coordinate's weighted points, Transformation.transform,
//! and masscalc/RigidBody, in OpenRocket's operation order so a result agrees to the last bit.
use crate::aero::math::{EPSILON, pow2};
use crate::layout::{MassBody, MotorPlacement};

/// MassCalculation.MIN_MASS: below this, a running CG is replaced rather than averaged.
pub const MIN_MASS: f64 = EPSILON;

/// util/Coordinate: x along the rocket axis from the nose tip, and a weight (a mass here).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Coord {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub w: f64,
}

impl Coord {
    pub const ZERO: Coord = Coord {
        x: 0.0,
        y: 0.0,
        z: 0.0,
        w: 0.0,
    };

    pub fn new(x: f64, y: f64, z: f64, w: f64) -> Self {
        Self { x, y, z, w }
    }

    /// Coordinate.add(CoordinateIF): the weights add too.
    pub fn plus(self, o: Coord) -> Coord {
        Coord::new(self.x + o.x, self.y + o.y, self.z + o.z, self.w + o.w)
    }

    /// Coordinate.sub: the weight is kept.
    pub fn minus(self, o: Coord) -> Coord {
        Coord::new(self.x - o.x, self.y - o.y, self.z - o.z, self.w)
    }

    pub fn multiply(self, m: f64) -> Coord {
        Coord::new(self.x * m, self.y * m, self.z * m, self.w * m)
    }

    pub fn set_weight(self, w: f64) -> Coord {
        Coord { w, ..self }
    }

    /// Coordinate.average: the weighted mean with the weights summed; a near-zero total takes the plain mean.
    pub fn average(self, o: Coord) -> Coord {
        let w1 = self.w + o.w;
        if w1.abs() < pow2(EPSILON) {
            return Coord::new(
                (self.x + o.x) / 2.0,
                (self.y + o.y) / 2.0,
                (self.z + o.z) / 2.0,
                0.0,
            );
        }
        Coord::new(
            (self.x * self.w + o.x * o.w) / w1,
            (self.y * self.w + o.y * o.w) / w1,
            (self.z * self.w + o.z * o.w) / w1,
            w1,
        )
    }

    pub fn is_nan(self) -> bool {
        self.x.is_nan() || self.y.is_nan() || self.z.is_nan() || self.w.is_nan()
    }
}

/// MassCalculation.addMass: the first real mass replaces the running CG, later ones are averaged in.
pub fn add_mass(running: Coord, point: Coord) -> Coord {
    if MIN_MASS > running.w {
        point
    } else {
        running.average(point)
    }
}

/// Transformation.transform of a point by a placement's rotation and translation.
pub fn transform(p: &MotorPlacement, c: Coord) -> Coord {
    let x = p.r00 * c.x + p.r01 * c.y + p.r02 * c.z + p.tx;
    let y = p.r10 * c.x + p.r11 * c.y + p.r12 * c.z + p.ty;
    let z = p.r20 * c.x + p.r21 * c.y + p.r22 * c.z + p.tz;
    Coord::new(x, y, z, c.w)
}

/// masscalc/RigidBody. Its constructor's check for a negative inertia is not repeated: masses and unit inertias are
/// never negative here.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RigidBody {
    pub cm: Coord,
    pub ixx: f64,
    pub iyy: f64,
    pub izz: f64,
}

impl RigidBody {
    pub const EMPTY: RigidBody = RigidBody {
        cm: Coord::ZERO,
        ixx: 0.0,
        iyy: 0.0,
        izz: 0.0,
    };

    pub fn from_layout(b: &MassBody) -> Self {
        Self {
            cm: Coord::new(b.x, b.y, b.z, b.mass),
            ixx: b.ixx,
            iyy: b.iyy,
            izz: b.izz,
        }
    }

    /// RigidBody.rebase: the parallel axis theorem to a new reference point.
    pub fn rebase(&self, new_location: Coord) -> RigidBody {
        let delta = self.cm.minus(new_location).set_weight(0.0);
        let x2 = pow2(delta.x);
        let y2 = pow2(delta.y);
        let z2 = pow2(delta.z);
        RigidBody {
            cm: new_location,
            ixx: self.ixx + self.cm.w * (y2 + z2),
            iyy: self.iyy + self.cm.w * (x2 + z2),
            izz: self.izz + self.cm.w * (x2 + y2),
        }
    }

    /// RigidBody.add: both bodies moved to their joint CG and summed.
    pub fn add(&self, that: &RigidBody) -> RigidBody {
        let new_cm = self.cm.average(that.cm);
        let moved_this = self.rebase(new_cm);
        let moved_that = that.rebase(new_cm);
        RigidBody {
            cm: new_cm,
            ixx: moved_this.ixx + moved_that.ixx,
            iyy: moved_this.iyy + moved_that.iyy,
            izz: moved_this.izz + moved_that.izz,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn average_weights_and_falls_back_to_the_plain_mean() {
        let a = Coord::new(1.0, 2.0, 0.0, 1.0);
        let b = Coord::new(3.0, 0.0, 4.0, 3.0);
        assert_eq!(a.average(b), Coord::new(2.5, 0.5, 3.0, 4.0));
        let z = Coord::new(1.0, 0.0, 0.0, 0.0).average(Coord::new(3.0, 0.0, 0.0, 0.0));
        assert_eq!(z, Coord::new(2.0, 0.0, 0.0, 0.0));
    }

    #[test]
    fn add_mass_replaces_a_massless_running_cg() {
        let p = Coord::new(0.4, 0.0, 0.0, 0.2);
        assert_eq!(add_mass(Coord::ZERO, p), p);
        assert_eq!(add_mass(Coord::new(0.0, 0.0, 0.0, 1e-9), p), p);
        assert_eq!(
            add_mass(
                Coord::new(0.0, 0.0, 0.0, 0.5),
                Coord::new(1.0, 0.0, 0.0, 0.5)
            ),
            Coord::new(0.5, 0.0, 0.0, 1.0)
        );
    }

    #[test]
    fn rigid_bodies_add_by_the_parallel_axis_theorem() {
        // Two 1 kg points 2 m apart on x, each with no inertia of its own: 2 kg at the middle, 1 kg m² of pitch
        // inertia each, and no roll inertia.
        let a = RigidBody {
            cm: Coord::new(0.0, 0.0, 0.0, 1.0),
            ..RigidBody::EMPTY
        };
        let b = RigidBody {
            cm: Coord::new(2.0, 0.0, 0.0, 1.0),
            ..RigidBody::EMPTY
        };
        let s = a.add(&b);
        assert_eq!(s.cm, Coord::new(1.0, 0.0, 0.0, 2.0));
        assert_eq!((s.ixx, s.iyy, s.izz), (0.0, 2.0, 2.0));
        // Off the axis, roll inertia appears.
        let c = RigidBody {
            cm: Coord::new(0.0, 0.5, 0.0, 4.0),
            ixx: 0.1,
            iyy: 0.2,
            izz: 0.2,
        };
        let r = c.rebase(Coord::ZERO);
        assert_eq!(
            (r.ixx, r.iyy, r.izz),
            (0.1 + 4.0 * 0.25, 0.2, 0.2 + 4.0 * 0.25)
        );
    }

    #[test]
    fn transform_rotates_then_translates() {
        let p = MotorPlacement {
            r00: 1.0,
            r11: 0.0,
            r12: -1.0,
            r21: 1.0,
            r22: 0.0,
            tx: 0.5,
            ty: 0.1,
            tz: -0.25,
            ..MotorPlacement::default()
        };
        let c = transform(&p, Coord::new(2.0, 0.5, 0.0, 7.0));
        assert_eq!(c, Coord::new(2.5, 0.1, 0.25, 7.0));
    }
}
