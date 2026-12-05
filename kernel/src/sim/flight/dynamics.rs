//! What each evaluation computes: the flight conditions, the aerodynamic forces (Barrowman's, or the lookup tables'),
//! the thrust, and the accelerations (AbstractSimulationStepper and AbstractRKSimulationStepper).
use super::record::Failed;
use super::state::{Derivatives, Kinematics};
use super::{Flight, RK};
use crate::aero::conditions::Conditions;
use crate::aero::damping::damping_moments;
use crate::aero::drag::{axial_cd, lookup_axial_cd};
use crate::aero::math::{EPSILON, hypot, pow2};
use crate::aero::{DragTotals, NonAxial, PartForces, non_axial_into, rocket_drag_into};
use crate::layout::{
    ABORT_ACTIVE_MASS_ZERO, FAIL_NAN_ACCELERATION, FAIL_NAN_ANGULAR_ACCELERATION,
    FAIL_NAN_PRESSURE, FAIL_NAN_ROTATION, FAIL_NAN_TEMPERATURE, FAIL_NAN_THRUST, FAIL_NAN_VELOCITY,
    FAIL_NAN_WIND, KIND_ASSEMBLY, WARN_LISTED, WARNING_GEOMETRY, WARNING_SUPERSONIC,
};
use crate::sim::vector::{Rotation2D, Vec3, hypot_xy};

/// PITCH_YAW_RANDOM: the random nudge added to the pitch and yaw moments.
const PITCH_YAW_RANDOM: f64 = 0.0005;

/// SymmetricComponentCalc's supersonic warning: above this Mach number.
const SUPERSONIC_MACH: f64 = 1.1;

/// Math.toDegrees as java.lang.Math defines it.
const RADIANS_TO_DEGREES: f64 = 57.29577951308232;

/// The aerodynamic forces a step uses (AerodynamicForces after getAerodynamicForces and calculateForces).
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Forces {
    pub(super) non_axial: NonAxial,
    pub(super) drag: DragTotals,
    pub(super) cd_axial: f64,
    pub(super) cm: f64,
    pub(super) cside: f64,
    pub(super) cyaw: f64,
    pub(super) pitch_damping: f64,
    /// A fresh AerodynamicForces with only its drag set (landedValues', the Euler steppers'): a zero CP, and the
    /// non-axial coefficients NaN.
    pub(super) fresh: bool,
}

impl Forces {
    /// A fresh AerodynamicForces given its drag coefficients: total, axial, friction, pressure and base.
    pub(super) fn fresh(cd: f64, axial: f64, friction: f64, pressure: f64, base: f64) -> Self {
        Self {
            drag: DragTotals {
                total: cd,
                friction,
                pressure,
                base,
                ..DragTotals::default()
            },
            cd_axial: axial,
            fresh: true,
            ..Self::default()
        }
    }
}

impl Flight<'_> {
    /// calculateThrust at the status, with the pressure of the last flight conditions computed.
    pub(super) fn thrust_now(&self) -> f64 {
        let pressure = self.stores[RK]
            .conditions
            .map_or(f64::NAN, |c| c.atmosphere.pressure);
        self.motors.thrust_force(self.branch.time, pressure).0
    }

    /// calculateFlightConditions at a point, into the store.
    pub(super) fn conditions(&mut self, k: &Kinematics) -> Result<Conditions, Failed> {
        let altitude = k.position.z + self.settings.site.alt;
        let atmosphere = self.settings.atmosphere.conditions(altitude);
        if atmosphere.pressure.is_nan() {
            return Err(Failed::at(FAIL_NAN_PRESSURE));
        }
        if atmosphere.temperature.is_nan() {
            return Err(Failed::at(FAIL_NAN_TEMPERATURE));
        }
        let mut c = self.model.conditions();
        c.set_atmosphere(atmosphere);
        let wind = self.settings.wind.velocity(k.time, altitude, k.position.z);
        if wind.iter().any(|v| v.is_nan()) {
            return Err(Failed::with(
                FAIL_NAN_WIND,
                Vec3::new(wind[0], wind[1], wind[2]),
            ));
        }
        let slot = self.slot();
        let store = &mut self.stores[slot];
        store.wind = Vec3::new(wind[0], wind[1], wind[2]);
        let air = k.orientation.inv_rotate(k.velocity.plus(store.wind));
        let len = hypot_xy(air);
        if len > 0.0001 {
            store.theta_rotation = Rotation2D {
                sin: air.y / len,
                cos: air.x / len,
            };
            c.set_theta(libm::atan2(air.y, air.x));
        } else {
            store.theta_rotation = Rotation2D::ID;
            c.set_theta(0.0);
        }
        let velocity = air.length();
        c.set_velocity(velocity);
        if velocity > 0.01 {
            c.set_aoa_sin(libm::acos(air.z / velocity), len / velocity);
        } else {
            c.set_aoa(0.0);
        }
        let rot = k.orientation.inv_rotate(k.rotation);
        c.set_roll_rate(rot.z);
        if len < 0.001 {
            c.set_pitch_rate(0.0);
            c.set_yaw_rate(0.0);
            store.lateral_pitch_rate = 0.0;
        } else {
            c.set_pitch_rate(rot.y);
            c.set_yaw_rate(rot.x);
            store.lateral_pitch_rate = hypot(rot.x, rot.y);
        }
        store.conditions = Some(c);
        // setThrustingNozzleExitAreas: each assembly's thrusting nozzles, read by the base drag.
        self.nozzle_areas.fill(0.0);
        for (i, part) in self.model.parts.iter().enumerate() {
            if part.kind == KIND_ASSEMBLY {
                self.nozzle_areas[i] = self.motors.assembly_nozzle_area(i as u32);
            }
        }
        Ok(c)
    }

    /// getAerodynamicForces, then calculateForces' random nudge to the pitch and yaw moments. A stability lookup
    /// table gives the whole rocket's CN, Cm and CP (a CNa of 1) with no roll, side force or damping moment, and
    /// leaves every part's forces zero; a drag lookup table gives the drag coefficient, all of it friction.
    fn forces(&mut self, c: &Conditions, cg_x: f64) -> Forces {
        let n = self.model.parts.len();
        let aoa_deg = c.aoa * RADIANS_TO_DEGREES;
        let (non_axial, pitch, yaw) = if let Some(t) = &self.settings.stability_table {
            let cn = t.interpolate(c.mach, aoa_deg, 0);
            let cm = t.interpolate(c.mach, aoa_deg, 1);
            let cp = t.interpolate(c.mach, aoa_deg, 2);
            self.parts[..n].fill(PartForces::default());
            let non_axial = NonAxial {
                moment: cp * 1.0,
                cna: 1.0,
                cn,
                cm,
                croll: 0.0,
                roll_force: 0.0,
                roll_damp: 0.0,
            };
            (non_axial, 0.0, 0.0)
        } else {
            let non_axial = non_axial_into(self.model, c, &mut self.parts[..n]);
            let (pitch, yaw) = damping_moments(
                &self.damping_body,
                self.damping_fins,
                c,
                non_axial.cm,
                non_axial.cn,
                cg_x,
            );
            (non_axial, pitch, yaw)
        };
        let (drag, cd_axial) = if let Some(t) = &self.settings.drag_table {
            let cd = t.interpolate(c.mach, aoa_deg, 0);
            let drag = DragTotals {
                friction: cd,
                pressure: 0.0,
                base: 0.0,
                override_cd: 0.0,
                total: cd,
            };
            (drag, lookup_axial_cd(c.aoa, cd))
        } else {
            let drag = rocket_drag_into(
                self.model,
                c,
                &mut self.noses[self.branch.set],
                &mut self.part_drag[..n],
                Some(&self.nozzle_areas[..n]),
            );
            (drag, axial_cd(c.aoa, drag.total))
        };
        let mut f = Forces {
            non_axial,
            drag,
            cd_axial,
            cm: non_axial.cm - pitch,
            cside: 0.0,
            cyaw: 0.0 - yaw,
            pitch_damping: pitch,
            fresh: false,
        };
        f.cm += PITCH_YAW_RANDOM * 2.0 * (self.random.next_double() - 0.5);
        f.cyaw += PITCH_YAW_RANDOM * 2.0 * (self.random.next_double() - 0.5);
        f
    }

    /// computeAcceleration at a point: the forces into the store, the accelerations out.
    pub(super) fn acceleration(&mut self, k: &Kinematics) -> Result<Derivatives, Failed> {
        let (rocket, motor) = self.motors.rocket_mass(k.time);
        self.stores[RK].motor_mass = Some(motor);
        self.stores[RK].rocket_mass = Some(rocket);
        if rocket.cm.w < EPSILON {
            self.add_abort(ABORT_ACTIVE_MASS_ZERO);
        }
        let c = self.conditions(k)?;
        // calculateForces: the calculation's warnings, while the status at this point records warnings.
        if !self.coast && self.record_warnings(k.time, k.velocity.z) {
            let sets = self.sets;
            for w in &sets[self.branch.set].tables.warnings {
                if w.flags & WARNING_GEOMETRY == 0
                    && (w.flags & WARNING_SUPERSONIC == 0 || c.mach > SUPERSONIC_MACH)
                {
                    self.add_warning(WARN_LISTED, w.id, f64::NAN, k.time);
                }
            }
        }
        let forces = self.forces(&c, rocket.cm.x);
        self.stores[RK].forces = Some(forces);

        let dyn_p = 0.5 * c.atmosphere.density() * pow2(c.velocity());
        let ref_area = c.ref_area;
        let ref_length = c.ref_length;
        self.stores[RK].drag_force = forces.cd_axial * dyn_p * ref_area;
        let f_n = forces.non_axial.cn * dyn_p * ref_area;
        let f_side = forces.cside * dyn_p * ref_area;
        let (thrust, correction) = self.motors.thrust_force(k.time, c.atmosphere.pressure);
        if thrust.is_nan() {
            return Err(Failed::at(FAIL_NAN_THRUST));
        }
        self.stores[RK].thrust_force = thrust;
        self.stores[RK].thrust_correction = correction;
        let force_z = thrust - self.stores[RK].drag_force;
        let mass = rocket.cm.w;
        let mut linear = Vec3::new(-f_n / mass, -f_side / mass, force_z / mass);
        linear = self.stores[RK].theta_rotation.rotate_z(linear);
        linear = k.orientation.rotate(linear);
        let gravity = self
            .settings
            .gravity
            .gravity(self.branch.world.lat, self.branch.world.alt);
        self.stores[RK].gravity = gravity;
        linear = Vec3::new(linear.x - 0.0, linear.y - 0.0, linear.z - gravity);
        let coriolis = self
            .settings
            .geodetic
            .coriolis(&self.branch.world, k.velocity);
        self.stores[RK].coriolis = Some(coriolis);
        linear = linear.plus(coriolis);

        let angular;
        if !self.branch.liftoff {
            angular = Vec3::ZERO;
            if linear.z < 0.0 {
                linear = Vec3::ZERO;
            }
        } else if !self.branch.rod_cleared {
            let projection = linear.dot(self.rod_direction);
            let r = self.rod_direction;
            linear = Vec3::new(r.x * projection, r.y * projection, r.z * projection);
            angular = Vec3::ZERO;
        } else {
            let cg_x = rocket.cm.x;
            let cm = forces.cm - forces.non_axial.cn * cg_x / ref_length;
            let cyaw = forces.cyaw - forces.cside * cg_x / ref_length;
            let mom_x = -cyaw * dyn_p * ref_area * ref_length;
            let mom_y = cm * dyn_p * ref_area * ref_length;
            let mom_z = forces.non_axial.croll * dyn_p * ref_area * ref_length;
            let mut a = Vec3::new(mom_x / rocket.iyy, mom_y / rocket.iyy, mom_z / rocket.ixx);
            a = self.stores[RK].theta_rotation.rotate_z(a);
            let jet = self.motors.jet_damping(k.time, cg_x);
            if jet > 0.0 {
                let rv = k.orientation.inv_rotate(k.rotation);
                let inertia = rocket.iyy;
                a = Vec3::new(
                    a.x - jet * rv.x / inertia,
                    a.y - jet * rv.y / inertia,
                    a.z - 0.0,
                );
            }
            angular = k.orientation.rotate(a);
        }
        self.stores[RK].acceleration = Some((linear, angular, k.orientation));
        // computeParameters' checks, in its order.
        for (code, v) in [
            (FAIL_NAN_ACCELERATION, linear),
            (FAIL_NAN_ANGULAR_ACCELERATION, angular),
            (FAIL_NAN_VELOCITY, k.velocity),
            (FAIL_NAN_ROTATION, k.rotation),
        ] {
            if v.is_nan() {
                return Err(Failed::with(code, v));
            }
        }
        Ok(Derivatives {
            a: linear,
            v: k.velocity,
            ra: angular,
            rv: k.rotation,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::PI;

    #[test]
    fn a_lookup_table_keeps_the_axial_drag_positive_at_ninety_degrees() {
        assert_eq!(lookup_axial_cd(0.0, 0.5), axial_cd(0.0, 0.5));
        assert_eq!(lookup_axial_cd(1.0, 0.5), axial_cd(1.0, 0.5));
        assert_eq!(lookup_axial_cd(2.5, 0.5), axial_cd(2.5, 0.5));
        assert!(lookup_axial_cd(PI / 2.0, 0.5).is_sign_positive());
        assert!(axial_cd(PI / 2.0, 0.5).is_sign_negative());
    }
}
