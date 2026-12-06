//! The motor tests' curve and rocket.
use super::{Curve, MotorModel};
use crate::aero::Model;
use crate::layout::{
    AeroPart, IGNITION_AUTOMATIC, MassBody, ModelHeader, MotorEntry, MotorPlacement, NO_STAGE,
    StageEntry,
};

pub(super) const TIMES: [f64; 4] = [0.0, 0.1, 0.5, 1.0];
const THRUSTS: [f64; 4] = [0.0, 20.0, 10.0, 0.0];
const CG: [f64; 4] = [0.05, 0.05, 0.06, 0.07];
const MASSES: [f64; 4] = [0.08, 0.075, 0.05, 0.04];

pub(super) fn curve() -> Curve<'static> {
    Curve::new(&TIMES, &THRUSTS, &CG, &MASSES)
}

/// Three stages: a sustainer (0) above a middle stage (1) above a booster (2), and a pair of boosters (3) on the
/// middle stage's tube. Motor 0 in the booster, motor 1 in the middle stage, motor 2 in the sustainer, motor 3
/// on the parallel boosters.
pub(super) struct Fixture {
    pub(super) aero: Model,
    pub(super) motors: MotorModel,
}

pub(super) fn fixture(events: [u32; 4], delays: [f64; 4], ejection: [f64; 4]) -> Fixture {
    let mut pool = Vec::new();
    let mut entries = Vec::new();
    let stages = [2, 1, 0, 3];
    for i in 0..4 {
        let curve_offset = pool.len() as u32;
        pool.extend_from_slice(&TIMES);
        pool.extend_from_slice(&THRUSTS);
        pool.extend_from_slice(&CG);
        pool.extend_from_slice(&MASSES);
        let radial_offset = pool.len() as u32;
        pool.push(0.0);
        let count = if i == 3 { 2 } else { 1 };
        let nozzle_offset = pool.len() as u32;
        pool.extend(core::iter::repeat_n(1.0 + i as f64 * 0.2, count));
        entries.push(MotorEntry {
            point_count: 4,
            curve_offset,
            ignition_event: events[i],
            stage: stages[i],
            motor_count: count as u32,
            instance_count: 1,
            radial_offset,
            placement_offset: i as u32,
            placement_count: if i == 3 { 2 } else { 1 },
            nozzle_offset,
            nozzle_count: count as u32,
            ignition_delay: delays[i],
            ejection_delay: ejection[i],
            mount_x: 0.2 * i as f64,
            motor_x: 0.1,
            unit_rotational_inertia: 0.0001,
            unit_longitudinal_inertia: 0.001,
            ..MotorEntry::default()
        });
    }
    let ident = MotorPlacement {
        r00: 1.0,
        r11: 1.0,
        r22: 1.0,
        ..MotorPlacement::default()
    };
    let mut placements = vec![ident; 5];
    placements[3].ty = 0.03;
    placements[4].ty = -0.03;
    let stage = |core: u32, upper: u32| StageEntry {
        core,
        active: 1,
        upper,
        ..StageEntry::default()
    };
    Fixture {
        aero: Model {
            header: ModelHeader::default(),
            models: crate::aero::models::ModelSet::default(),
            model_ids: vec![],
            parts: vec![AeroPart::default()],
            instances: vec![],
            bodies: vec![],
            fins: vec![],
            tube_fins: vec![],
            lugs: vec![],
            buttons: vec![],
            pool,
            roughness_limits: vec![],
            end: 0,
            body_reference: None,
        }
        .with_roughness_limits(),
        motors: MotorModel {
            stages: vec![stage(1, NO_STAGE), stage(1, 0), stage(1, 1), stage(0, 1)],
            motors: entries,
            placements,
            mass_bodies: vec![MassBody {
                x: 0.4,
                mass: 1.0,
                ixx: 0.001,
                iyy: 0.05,
                izz: 0.05,
                ..MassBody::default()
            }],
            ..MotorModel::default()
        },
    }
}

pub(super) const AUTO: [u32; 4] = [IGNITION_AUTOMATIC; 4];
