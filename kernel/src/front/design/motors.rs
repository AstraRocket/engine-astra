//! The design's motor reads: astra only, with no contract read. The model is compiled with its motors in the launch
//! configuration, and the kernel runs the motor events alone (sim::motor::run_timeline).
use super::{Design, reference_length};
use crate::bytes::read_rows;
use crate::front::aero::compile::compile_aero_with;
use crate::front::sim::motors::CompiledMotors;
use crate::front::tree::SELECTED;
use crate::layout::{MotorEvalResult, MotorEvalRow, MotorTimelineRow, PlacementEvalRow, STATUS_OK};

/// AtmosphericConditions.STANDARD_PRESSURE (Pa): the pressure thrust curves are measured at.
pub const STANDARD_PRESSURE: f64 = 101_325.0;

/// Who a motor is: its mount's node id ('' for none) and its designation.
#[derive(Clone, Debug, PartialEq)]
pub struct MotorIdentity {
    pub mount_id: String,
    pub designation: String,
}

/// One loaded motor's ignition, burnout and ejection from launch (s).
#[derive(Clone, Debug, PartialEq)]
pub struct MotorTiming {
    pub who: MotorIdentity,
    pub timeline: MotorTimelineRow,
}

/// One motor at a time on its timeline.
#[derive(Clone, Debug, PartialEq)]
pub struct MotorStateRow {
    pub who: MotorIdentity,
    pub row: MotorEvalRow,
}

/// One placement of a motor's cluster at a time on its timeline, and the motor it is a placement of.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacementState {
    pub row: PlacementEvalRow,
    pub motor: usize,
}

/// The motors and the rocket at a time on the motor timeline.
#[derive(Clone, Debug, PartialEq)]
pub struct MotorState {
    pub totals: MotorEvalResult,
    pub motors: Vec<MotorStateRow>,
    pub placements: Vec<PlacementState>,
}

impl Design {
    /// The model with its motors, and who each motor is.
    fn motor_model(&mut self) -> Result<(Vec<u8>, CompiledMotors, Vec<MotorIdentity>), String> {
        let ref_length = reference_length(&mut self.tree, SELECTED);
        let models = self.aero_models();
        let compiled = compile_aero_with(&mut self.tree, ref_length, &models, 0.0, true, None)?;
        let motors = compiled.motors.ok_or("compiled motors")?;
        let who = motors
            .compiled
            .iter()
            .map(|m| MotorIdentity {
                mount_id: self.tree.nodes[m.mount].app_id.clone().unwrap_or_default(),
                designation: m.designation.clone(),
            })
            .collect();
        Ok((compiled.model, motors, who))
    }

    /// Each loaded motor's ignition, burnout and ejection from launch, the motor events handled alone with the
    /// simulation time landing on each event (sim::motor::run_timeline). Equal events can come out in another order
    /// than a flight takes them.
    pub fn motor_timeline(&mut self) -> Result<Vec<MotorTiming>, String> {
        let (model, _, who) = self.motor_model()?;
        let mut out = vec![0u8; who.len().max(1) * size_of::<MotorTimelineRow>()];
        let status = crate::motor_timeline(&model, &mut out);
        if status != STATUS_OK {
            return Err(format!(
                "astra kernel refused the motor timeline (status {status})"
            ));
        }
        let rows: Vec<MotorTimelineRow> =
            read_rows(&out, 0, who.len()).ok_or("motor timeline rows")?;
        Ok(who
            .into_iter()
            .zip(rows)
            .map(|(who, timeline)| MotorTiming { who, timeline })
            .collect())
    }

    /// The motors and the rocket at a time (s) on the motor timeline: thrust (corrected for an air pressure in Pa,
    /// STANDARD_PRESSURE for the curves' own), the motors' mass and the launch configuration's mass, CG and inertia.
    pub fn motor_state(&mut self, time: f64, pressure: f64) -> Result<MotorState, String> {
        if !time.is_finite() || !pressure.is_finite() {
            return Err(format!(
                "motorState time and pressure must be finite (got {}, {})",
                crate::front::text::js_number(time),
                crate::front::text::js_number(pressure)
            ));
        }
        let (model, motors, who) = self.motor_model()?;
        let (n, p) = (who.len(), motors.placements.len());
        let mut out = vec![0u8; crate::motor_eval_size(n, p)];
        let status = crate::motor_eval(&model, time, pressure, &mut out);
        if status != STATUS_OK {
            return Err(format!(
                "astra kernel refused the motor evaluation (status {status})"
            ));
        }
        let totals: MotorEvalResult = read_rows(&out, 0, 1)
            .and_then(|r| r.into_iter().next())
            .ok_or("motor evaluation")?;
        let at = size_of::<MotorEvalResult>();
        let rows: Vec<MotorEvalRow> = read_rows(&out, at, n).ok_or("motor rows")?;
        let at = at + n * size_of::<MotorEvalRow>();
        let placed: Vec<PlacementEvalRow> = read_rows(&out, at, p).ok_or("placement rows")?;
        let mut motor_of = vec![0; p];
        for (i, m) in motors.compiled.iter().enumerate() {
            for k in 0..m.placement_count {
                if let Some(slot) = motor_of.get_mut(m.placement_offset + k) {
                    *slot = i;
                }
            }
        }
        Ok(MotorState {
            totals,
            motors: who
                .into_iter()
                .zip(rows)
                .map(|(who, row)| MotorStateRow { who, row })
                .collect(),
            placements: placed
                .into_iter()
                .zip(motor_of)
                .map(|(row, motor)| PlacementState { row, motor })
                .collect(),
        })
    }
}
