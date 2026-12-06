//! The facade's aero sweep (OpenRocketEngine.getAeroSweep): for each Mach number, the CP and CNa, the power-off and
//! power-on drag, and each part's drag, roll and CP, as BarrowmanCalculator.getAerodynamicForces and
//! getForceAnalysis report them. And AbstractAerodynamicCalculator.getWorstCP's roll angle.
use super::atmosphere::standard_atmosphere;
use super::body_drag::NoseTable;
use super::conditions::Conditions;
use super::math::EPSILON;
use super::{Model, part_report, rocket_drag, rocket_forces_at};
use crate::layout::{SweepPartResult, SweepPoint, SweepPointResult};
use core::f64::consts::PI;

/// The angles and roll rate every point of a sweep shares.
#[derive(Clone, Copy, Debug, Default)]
pub struct SweepAngles {
    pub aoa: f64,
    pub theta: f64,
    pub roll_rate: f64,
}

/// `new FlightConditions(config)` moved to one sweep point, power off or on.
fn point_conditions(
    model: &Model,
    point: &SweepPoint,
    angles: SweepAngles,
    thrusting: bool,
) -> Conditions {
    let mut c = model.conditions();
    if point.has_altitude != 0 {
        c.set_atmosphere(standard_atmosphere(point.altitude));
    }
    c.set_mach(point.mach);
    c.set_aoa(angles.aoa);
    c.set_theta(angles.theta);
    c.set_roll_rate(angles.roll_rate);
    c.thrusting = thrusting;
    c
}

/// Every point of a sweep: the whole rocket's figures, and each part's, part-major within a point.
pub fn sweep(
    model: &Model,
    points: &[SweepPoint],
    angles: SweepAngles,
) -> (Vec<SweepPointResult>, Vec<SweepPartResult>) {
    let mut noses: Vec<Option<NoseTable>> = (0..model.bodies.len()).map(|_| None).collect();
    let mut totals = Vec::with_capacity(points.len());
    let mut rows = Vec::with_capacity(points.len() * model.parts.len());
    for point in points {
        let off = point_conditions(model, point, angles, false);
        let forces = rocket_forces_at(model, &off);
        let off_drag = rocket_drag(model, &off, &mut noses);
        let on = point_conditions(model, point, angles, true);
        let on_drag = rocket_drag(model, &on, &mut noses);
        totals.push(SweepPointResult {
            cp: forces.cp,
            cna: forces.cna,
            off_total: off_drag.total,
            off_friction: off_drag.friction,
            off_pressure: off_drag.pressure,
            off_base: off_drag.base,
            on_total: on_drag.total,
            on_friction: on_drag.friction,
            on_pressure: on_drag.pressure,
            on_base: on_drag.base,
        });
        for (n, p) in model.parts.iter().enumerate() {
            let r = part_report(p, &off_drag.parts[n]);
            let f = forces.parts[n];
            let (cp, cna) = f.cp();
            rows.push(SweepPartResult {
                cd_total: r.cd_total,
                cd: r.cd,
                friction: r.friction,
                pressure: r.pressure,
                base: r.base,
                roll_force: f.roll_force,
                roll_damp: f.roll_damp,
                cna,
                cp,
            });
        }
    }
    (totals, rows)
}

/// AbstractAerodynamicCalculator.DIVISIONS: the roll angles getWorstCP tries.
const DIVISIONS: u32 = 360;

/// getWorstCP: the roll angle (rad) whose CP lies furthest forward, with conditions moved to Mach and angle.
pub fn worst_theta(model: &Model, mach: f64, aoa: f64) -> f64 {
    let mut c = model.conditions();
    c.set_mach(mach);
    c.set_aoa(aoa);
    let mut worst_x = f64::MAX;
    let mut theta = 0.0;
    for i in 0..DIVISIONS {
        c.set_theta(2.0 * PI * i as f64 / DIVISIONS as f64);
        let f = rocket_forces_at(model, &c);
        if f.cna > EPSILON && f.cp < worst_x {
            worst_x = f.cp;
            theta = c.theta;
        }
    }
    theta
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::aero::models::ModelSet;
    use crate::layout::{AeroInstance, KIND_BODY};
    use crate::layout::{AeroPart, BodyAero, ModelHeader, NOSE_OTHER, SHAPE_CONICAL};

    fn cone() -> Model {
        let body = BodyAero {
            nose_shape: NOSE_OTHER,
            shape: SHAPE_CONICAL,
            cna: 2.0 * PI * 0.025 * 0.025,
            cp: 0.1,
            length: 0.15,
            aft_radius: 0.025,
            fineness: 3.0,
            sinphi: 1.0 / (1.0f64 + 36.0).sqrt(),
            frontal_area: PI * 0.025 * 0.025,
            wet_area: 0.012,
            disk_area: f64::NAN,
            base_area: PI * 0.025 * 0.025,
            terminal: 1,
            nozzle_area: 1e-4,
            ..BodyAero::default()
        };
        Model {
            models: ModelSet::default(),
            model_ids: vec![],
            header: ModelHeader {
                reference_length: 0.05,
                reference_area: PI * 0.025 * 0.025,
                part_count: 1,
                instance_count: 1,
                body_count: 1,
                length_aerodynamic: 0.15,
                body_friction_correction: 1.25,
                ..ModelHeader::default()
            },
            parts: vec![AeroPart {
                kind: KIND_BODY,
                active_instances: 1,
                instance_count: 1,
                roughness: 60e-6,
                ..AeroPart::default()
            }],
            instances: vec![AeroInstance {
                component: 0,
                kind: KIND_BODY,
                rotation_xx: 1.0,
                ..AeroInstance::default()
            }],
            bodies: vec![body],
            fins: vec![],
            tube_fins: vec![],
            lugs: vec![],
            buttons: vec![],
            pool: vec![],
            roughness_limits: vec![],
            end: 0,
            body_reference: None,
        }
        .with_roughness_limits()
    }

    #[test]
    fn power_on_cuts_base_drag_by_the_nozzle_area() {
        let points: Vec<SweepPoint> = [0.3, 1.5]
            .iter()
            .map(|&mach| SweepPoint {
                mach,
                ..SweepPoint::default()
            })
            .collect();
        let (totals, rows) = sweep(&cone(), &points, SweepAngles::default());
        assert_eq!(totals.len(), 2);
        assert_eq!(rows.len(), 2);
        for t in &totals {
            assert!(t.on_base < t.off_base && t.on_friction == t.off_friction);
        }
        assert!(totals[1].off_pressure > totals[0].off_pressure);
        assert_eq!(
            rows[0].cd,
            rows[0].friction + rows[0].pressure + rows[0].base
        );
    }

    #[test]
    fn altitude_thins_the_air_and_raises_the_friction() {
        let low = SweepPoint {
            mach: 0.5,
            altitude: 0.0,
            has_altitude: 1,
            reserved: 0,
        };
        let high = SweepPoint {
            altitude: 10000.0,
            ..low
        };
        // A mirror finish, so the friction follows the Reynolds number rather than the roughness limit.
        let mut m = cone();
        m.parts[0].roughness = 0.0;
        let m = m.with_roughness_limits();
        let (t, _) = sweep(&m, &[low, high], SweepAngles::default());
        assert!(t[1].off_friction > t[0].off_friction);
    }

    #[test]
    fn a_lone_nose_has_no_preferred_roll_angle() {
        assert_eq!(worst_theta(&cone(), 0.3, 0.0), 0.0);
    }
}
