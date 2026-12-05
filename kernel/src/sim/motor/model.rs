//! The flight tables of a model buffer: read after the aero tables, and checked.
use crate::aero::Model;
use crate::layout::{
    DEPLOY_NEVER, DampingFin, IGNITION_NEVER, MassBody, ModelWarning, MotorEntry, MotorPlacement,
    NO_PART, NO_STAGE, RecoveryEntry, SEPARATION_NEVER, StageEntry,
};

/// The flight tables of a model buffer, which follow the aero tables and the pool: the motors, the structure, the
/// recovery devices and the fin sets the pitch damping reads.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MotorModel {
    pub stages: Vec<StageEntry>,
    pub motors: Vec<MotorEntry>,
    pub placements: Vec<MotorPlacement>,
    pub mass_bodies: Vec<MassBody>,
    pub recovery: Vec<RecoveryEntry>,
    pub damping_fins: Vec<DampingFin>,
    pub warnings: Vec<ModelWarning>,
    /// The byte offset where the model ends, where a flight buffer's next stage set begins.
    pub end: usize,
}

impl MotorModel {
    /// The motor tables, which follow the aero model's (`Model::end`); None when the buffer is too short for the
    /// header's counts.
    pub fn read(model: &Model, bytes: &[u8]) -> Option<Self> {
        let header = &model.header;
        let mut at = model.end;
        let stages = crate::bytes::read_table(bytes, &mut at, header.stage_entry_count)?;
        let motors = crate::bytes::read_table(bytes, &mut at, header.motor_count)?;
        let placements = crate::bytes::read_table(bytes, &mut at, header.placement_count)?;
        let mass_bodies = crate::bytes::read_table(bytes, &mut at, header.mass_body_count)?;
        let recovery = crate::bytes::read_table(bytes, &mut at, header.recovery_count)?;
        let damping_fins = crate::bytes::read_table(bytes, &mut at, header.damping_fin_count)?;
        let warnings = crate::bytes::read_table(bytes, &mut at, header.warning_count)?;
        Some(Self {
            stages,
            motors,
            placements,
            mass_bodies,
            recovery,
            damping_fins,
            warnings,
            end: at,
        })
    }

    /// Every index a motor follows exists, and a model with motors carries its structure.
    pub fn valid(&self, model: &Model) -> bool {
        let pool = model.pool.len();
        let span = |offset: u32, count: usize| (offset as usize).saturating_add(count) <= pool;
        let stages = self.stages.len();
        let stages_ok = self
            .stages
            .iter()
            .all(|s| s.upper == NO_STAGE || (s.upper as usize) < stages);
        let motors_ok = self.motors.iter().all(|m| {
            let n = m.point_count as usize;
            n >= 2
                && span(m.curve_offset, n.saturating_mul(4))
                && span(m.radial_offset, m.instance_count as usize)
                && span(m.nozzle_offset, m.nozzle_count as usize)
                && (m.placement_offset as usize).saturating_add(m.placement_count as usize)
                    <= self.placements.len()
                && (m.stage as usize) < stages
                && m.ignition_event <= IGNITION_NEVER
                && (m.assembly == NO_PART || (m.assembly as usize) < model.parts.len())
        });
        let separations_ok = self
            .stages
            .iter()
            .all(|s| s.separation_event <= SEPARATION_NEVER);
        let parts = model.parts.len();
        let recovery_ok = self.recovery.iter().all(|r| {
            r.deploy_event <= DEPLOY_NEVER
                && (r.assembly as usize) < parts
                && (r.stage as usize) < stages
        });
        let bodies_ok = model.bodies.iter().all(|b| (b.assembly as usize) < parts);
        stages_ok
            && separations_ok
            && motors_ok
            && recovery_ok
            && bodies_ok
            && (self.motors.is_empty() || !self.mass_bodies.is_empty())
    }
}
