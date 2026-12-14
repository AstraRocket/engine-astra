//! The recorded points: the steppers' DataStores, SimulationStatus.storeData's new point (with the clock read for
//! `tc`), DataStore.storeData's figures into it, and the damping and stability figures they derive.
use super::Flight;
use super::dynamics::Forces;
use crate::aero::conditions::Conditions;
use crate::aero::math::{hypot, jmax, pow2, reduce_2pi};
use crate::layout::{
    FlightRow, KIND_ASSEMBLY, STORED_ACCELERATION, STORED_CONDITIONS, STORED_CORIOLIS, STORED_DATA,
    STORED_FORCES, STORED_MASS, STORED_MOTOR_MASS, STORED_PAST_GUIDE, STORED_STABILITY,
};
use crate::sim::clock;
use crate::sim::mass::RigidBody;
use crate::sim::vector::{Quat, Rotation2D, Vec3};
use core::f64::consts::PI;
use core::mem::size_of;

/// DataStore: what the last evaluation computed, recorded at the start of a step.
#[derive(Clone)]
pub(super) struct Store {
    pub(super) time_step: f64,
    pub(super) conditions: Option<Conditions>,
    pub(super) wind: Vec3,
    pub(super) theta_rotation: Rotation2D,
    pub(super) lateral_pitch_rate: f64,
    pub(super) rocket_mass: Option<RigidBody>,
    pub(super) motor_mass: Option<RigidBody>,
    pub(super) forces: Option<Forces>,
    pub(super) gravity: f64,
    pub(super) thrust_force: f64,
    pub(super) thrust_correction: f64,
    pub(super) drag_force: f64,
    pub(super) coriolis: Option<Vec3>,
    /// AccelerationData: the linear and rotational accelerations in world coordinates, and the orientation that
    /// turns them into rocket coordinates.
    pub(super) acceleration: Option<(Vec3, Vec3, Quat)>,
}

impl Store {
    pub(super) fn new() -> Self {
        Self {
            time_step: f64::NAN,
            conditions: None,
            wind: Vec3::new(f64::NAN, f64::NAN, f64::NAN),
            theta_rotation: Rotation2D::ID,
            lateral_pitch_rate: f64::NAN,
            rocket_mass: None,
            motor_mass: None,
            forces: None,
            gravity: f64::NAN,
            thrust_force: f64::NAN,
            thrust_correction: f64::NAN,
            drag_force: f64::NAN,
            coriolis: None,
            acceleration: None,
        }
    }
}

impl FlightRow {
    /// A point with nothing stored yet (DataBranch.addPoint).
    pub(crate) fn nan() -> Self {
        // SAFETY: FlightRow is repr(C) and every field is an f64 (the layout tests list them, with no padding).
        unsafe {
            core::mem::transmute::<[f64; size_of::<FlightRow>() / 8], FlightRow>(
                [f64::NAN; size_of::<FlightRow>() / 8],
            )
        }
    }
}

impl Flight<'_> {
    /// SimulationStatus.storeData's new point. The point before it is final then: the expressions' series take it in,
    /// and so does a batch flight's first branch (`point_final`). A summarized flight keeps only the last point, so
    /// the one before it is dropped.
    fn push_row(&mut self, r: FlightRow) {
        self.observe_step();
        let n = self.expression_count;
        let evaluating = self.evaluating();
        if let Some(last) = self.branch.rows.last()
            && evaluating
            && let Some(e) = self.evaluator.as_mut()
        {
            let at = (self.branch.rows.len() - 1) * n;
            e.feed(last, &self.branch.values[at..at + n]);
        }
        if self.summary.is_some() && !self.branch.rows.is_empty() {
            self.point_final();
            self.branch.rows.pop();
            self.branch.values.truncate(self.branch.rows.len() * n);
        }
        self.branch.rows.push(r);
        self.branch
            .values
            .resize(self.branch.values.len() + n, f64::NAN);
    }

    /// The branch's last point is final (the next is stored, or the branch has ended): in the first branch of a
    /// batch flight, its summary and its expressions' figures take it in.
    pub(super) fn point_final(&mut self) {
        if !self.finished.is_empty() {
            return;
        }
        let (Some(s), Some(last)) = (self.summary.as_mut(), self.branch.rows.last()) else {
            return;
        };
        s.point(last);
        if let Some(reducer) = self.reducer.as_mut() {
            let n = self.expression_count;
            let at = (self.branch.rows.len() - 1) * n;
            reducer.point(last, &self.branch.values[at..at + n]);
        }
    }

    /// SimulationStatus.storeData: a new point and the status' own figures.
    pub(super) fn store_status(&mut self) {
        let mut r = FlightRow::nan();
        let p = self.branch.position;
        let v = self.branch.velocity;
        r.time = self.branch.time;
        r.altitude = p.z;
        r.altitude_above_sea = self.branch.world.alt;
        r.position_x = p.x;
        r.position_y = p.y;
        r.latitude = self.branch.world.latitude_deg();
        r.longitude = self.branch.world.longitude_deg();
        r.position_xy = hypot(p.x, p.y);
        r.position_direction = (libm::atan2(p.x, p.y) + 2.0 * PI) % (2.0 * PI);
        r.velocity_xy = hypot(v.x, v.y);
        r.velocity_z = v.z;
        // setMaxZVelocity(Math.max(vz, max)): a NaN never replaces the most.
        let most = jmax(v.z, self.branch.max_z_velocity);
        if most > self.branch.max_z_velocity {
            self.branch.max_z_velocity = most;
        }
        r.velocity_total = v.length();
        let c = self.branch.orientation.rotate_z();
        r.orientation_theta = libm::atan2(c.z, hypot(c.x, c.y));
        r.orientation_phi = (libm::atan2(c.x, c.y) + 2.0 * PI) % (2.0 * PI);
        // (System.nanoTime() - simulationStartWallTime) / 1e9: seconds. Only `tc` reads it, so a flight none of whose
        // expressions does reads no clock.
        if !self.clock_start.is_nan() {
            r.computation_time = (clock::now_ms() - self.clock_start) / 1000.0;
        }
        self.push_row(r);
    }

    /// The current stepper's DataStore.storeData into the last point.
    pub(super) fn store_data(&mut self) {
        let rod_cleared = self.branch.rod_cleared;
        let length_aerodynamic = self.model.header.length_aerodynamic;
        let aero_damping = self.aerodynamic_damping();
        let s = &self.stores[self.slot()];
        let jet = s
            .rocket_mass
            .map(|m| self.motors.jet_damping(self.branch.time, m.cm.x));
        let Some(r) = self.branch.rows.last_mut() else {
            return;
        };
        let past_guide = rod_cleared && s.forces.is_some();
        // The types this point stores, which the branch has from now on.
        let stored = [
            (true, STORED_DATA),
            (s.coriolis.is_some(), STORED_CORIOLIS),
            (s.acceleration.is_some(), STORED_ACCELERATION),
            (s.rocket_mass.is_some(), STORED_MASS),
            (s.motor_mass.is_some(), STORED_MOTOR_MASS),
            (s.conditions.is_some(), STORED_CONDITIONS),
            (s.forces.is_some(), STORED_FORCES),
            (past_guide, STORED_PAST_GUIDE),
            (
                past_guide && s.rocket_mass.is_some() && s.conditions.is_some(),
                STORED_STABILITY,
            ),
        ]
        .iter()
        .fold(0, |bits, &(on, bit)| if on { bits | bit } else { bits });
        self.branch.stored |= stored;
        r.thrust_force = s.thrust_force;
        r.thrust_correction = s.thrust_correction;
        r.gravity = s.gravity;
        r.drag_force = s.drag_force;
        r.wind_velocity = s.wind.length();
        r.wind_direction = reduce_2pi(libm::atan2(s.wind.x, s.wind.y));
        r.time_step = s.time_step;
        if let Some(c) = s.coriolis {
            r.coriolis_acceleration = c.length();
        }
        if let Some((lin, _, q)) = s.acceleration {
            r.acceleration_xy = hypot(lin.x, lin.y);
            r.acceleration_total = lin.length();
            r.acceleration_z = lin.z;
            r.acceleration_x = lin.x;
            r.acceleration_y = lin.y;
            let rc = q.inv_rotate(lin);
            r.acceleration_body_z = rc.z;
            r.acceleration_body_x = rc.x;
            r.acceleration_body_y = rc.y;
        }
        if let Some(m) = s.rocket_mass {
            let weight = m.cm.w * s.gravity;
            r.thrust_weight_ratio = s.thrust_force / weight;
            r.cg_location = m.cm.x;
            r.mass = m.cm.w;
            r.longitudinal_inertia = m.iyy;
            r.rotational_inertia = m.ixx;
        }
        if let Some(m) = s.motor_mass {
            r.motor_mass = m.cm.w;
        }
        if let Some(c) = s.conditions {
            r.reynolds_number =
                c.velocity() * length_aerodynamic / c.atmosphere.kinematic_viscosity();
            r.mach_number = c.mach;
            r.reference_length = c.ref_length;
            r.reference_area = c.ref_area;
            r.pitch_rate = c.pitch_rate;
            r.yaw_rate = c.yaw_rate;
            r.roll_rate = c.roll_rate;
            r.aoa = c.aoa;
            r.air_temperature = c.atmosphere.temperature;
            r.air_pressure = c.atmosphere.pressure;
            r.air_density = c.atmosphere.density();
            r.speed_of_sound = c.atmosphere.mach_speed();
        }
        // computeDampingMomentCoefficientComponents, computeCorrectiveMomentCoefficient, the ratio and frequency.
        let (damping, aero_part, propulsive) = match (s.conditions, s.rocket_mass) {
            (Some(c), Some(_)) => {
                if !rod_cleared {
                    (0.0, 0.0, 0.0)
                } else if c.aoa.is_nan() {
                    (f64::NAN, f64::NAN, f64::NAN)
                } else {
                    let a = aero_damping;
                    let p = jet.unwrap_or(f64::NAN);
                    (a + p, a, p)
                }
            }
            _ => (f64::NAN, f64::NAN, f64::NAN),
        };
        r.damping_moment_coeff = damping;
        r.damping_moment_coeff_aerodynamic = aero_part;
        r.damping_moment_coeff_propulsive = propulsive;
        let corrective = match (s.conditions, s.rocket_mass, s.forces) {
            (Some(c), Some(m), Some(f)) => {
                if !rod_cleared {
                    0.0
                } else if c.aoa.is_nan() {
                    f64::NAN
                } else {
                    let (cp, cna) = total_cp(&f);
                    0.5 * c.atmosphere.density()
                        * pow2(c.velocity())
                        * c.ref_area
                        * cna
                        * (cp - m.cm.x)
                }
            }
            _ => f64::NAN,
        };
        r.corrective_moment_coeff = corrective;
        r.damping_ratio = match s.rocket_mass {
            None => f64::NAN,
            Some(_) if !rod_cleared => 0.0,
            Some(m) => damping_ratio(damping, corrective, m.iyy),
        };
        r.natural_frequency = if !rod_cleared {
            0.0
        } else {
            match s.rocket_mass {
                None => f64::NAN,
                Some(m) => natural_frequency(corrective, m.iyy),
            }
        };
        if let Some(f) = s.forces {
            r.drag_coeff = f.drag.total;
            r.axial_drag_coeff = f.cd_axial;
            r.friction_drag_coeff = f.drag.friction;
            r.pressure_drag_coeff = f.drag.pressure;
            r.base_drag_coeff = f.drag.base;
            if rod_cleared {
                let (cp, cna) = total_cp(&f);
                r.cp_location = cp;
                r.cna = cna;
                let (cn, cside, croll, force, damp, pitch_damping, cm, cyaw) = if f.fresh {
                    (
                        f64::NAN,
                        f64::NAN,
                        f64::NAN,
                        f64::NAN,
                        f64::NAN,
                        f64::NAN,
                        f64::NAN,
                        f64::NAN,
                    )
                } else {
                    (
                        f.non_axial.cn,
                        f.cside,
                        f.non_axial.croll,
                        f.non_axial.roll_force,
                        f.non_axial.roll_damp,
                        f.pitch_damping,
                        f.cm,
                        f.cyaw,
                    )
                };
                r.normal_force_coeff = cn;
                r.side_force_coeff = cside;
                r.roll_moment_coeff = croll;
                r.roll_forcing_coeff = force;
                r.roll_damping_coeff = damp;
                r.pitch_damping_moment_coeff = pitch_damping;
                if let (Some(m), Some(c)) = (s.rocket_mass, s.conditions) {
                    r.stability = (cp - m.cm.x) / c.ref_length;
                    r.pitch_moment_coeff = cm - cn * m.cm.x / c.ref_length;
                    r.yaw_moment_coeff = cyaw - cside * m.cm.x / c.ref_length;
                }
            }
        }
    }

    /// The aerodynamic part of the damping moment coefficient: getForceAnalysis' per-part CP and CNa, which are the
    /// last evaluation's (the same conditions), moved to the CG.
    fn aerodynamic_damping(&self) -> f64 {
        let s = &self.stores[self.slot()];
        let (Some(c), Some(m)) = (s.conditions, s.rocket_mass) else {
            return f64::NAN;
        };
        let cg = m.cm.x;
        let mut part = 0.0;
        for (p, f) in self.model.parts.iter().zip(&self.parts) {
            if p.kind == KIND_ASSEMBLY {
                continue;
            }
            let (z, cna) = f.cp();
            part += cna * pow2(z - cg);
        }
        let v = c.velocity();
        let rho = c.atmosphere.density();
        0.5 * rho * v * c.ref_area * part
    }
}

/// The total CP: (x, CNa); fresh forces have a zero CP.
fn total_cp(f: &Forces) -> (f64, f64) {
    if f.fresh {
        (0.0, 0.0)
    } else {
        f.non_axial.cp()
    }
}

/// computeDampingRatio, past the launch guide.
fn damping_ratio(damping: f64, corrective: f64, longitudinal_inertia: f64) -> f64 {
    if damping.is_nan() || corrective.is_nan() {
        return f64::NAN;
    }
    if longitudinal_inertia <= 0.0 {
        return f64::NAN;
    }
    let product = corrective * longitudinal_inertia;
    if product.is_nan() || product <= 0.0 {
        return f64::NAN;
    }
    let denominator = 2.0 * f64::sqrt(product);
    if denominator.is_nan() || denominator <= 0.0 {
        return f64::NAN;
    }
    damping / denominator
}

/// computeNaturalFrequency, past the launch guide.
fn natural_frequency(corrective: f64, longitudinal_inertia: f64) -> f64 {
    if corrective.is_nan() {
        return f64::NAN;
    }
    if longitudinal_inertia <= 0.0 {
        return f64::NAN;
    }
    let ratio = corrective / longitudinal_inertia;
    if ratio.is_nan() || ratio < 0.0 {
        return f64::NAN;
    }
    f64::sqrt(ratio)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fresh_forces_have_a_zero_cp_and_only_their_drag() {
        let f = Forces::fresh(1.2, 1.2, 0.0, 1.2, 0.0);
        assert_eq!(total_cp(&f), (0.0, 0.0));
        assert_eq!((f.drag.total, f.cd_axial, f.drag.pressure), (1.2, 1.2, 1.2));
        assert_eq!((f.drag.friction, f.drag.base), (0.0, 0.0));
    }
}
