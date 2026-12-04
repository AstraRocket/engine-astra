//! The flight's warnings and checks: SimulationStatus.addWarning into the flight's WarningSet with its SIM_WARN,
//! recordWarnings' window, and checkGeometry.
use super::Flight;
use crate::aero::math::EPSILON;
use crate::aero::non_axial_into;
use crate::layout::{
    ABORT_ACTIVE_LENGTH_ZERO, ABORT_NO_CP, FlightEventRow, FlightWarningRow, SOURCE_NONE,
    WARN_EVENT_AFTER_LANDING, WARN_LARGE_AOA, WARN_LISTED, WARNING_GEOMETRY,
};
use crate::sim::events::{Event, Kind};

/// SimulationStatus.WARNINGS_VEL: and stop once the vertical speed falls below this share of its most.
const WARNINGS_VEL: f64 = 0.2;

/// A deployment within this much of now (s) silences checkGeometry's warnings.
const RECOVERY_SOON: f64 = 0.5;

impl Flight<'_> {
    /// SimulationStatus.addWarning into the flight's WarningSet: a warning equal to one already there (same kind, same
    /// source) is not added again, though a larger angle of attack replaces the one a LargeAOA holds; a new one records
    /// a SIM_WARN at `time` in the branch being flown. EventAfterLanding never equals another.
    pub(super) fn add_warning(&mut self, kind: u32, source: u32, value: f64, time: f64) {
        if self.coast {
            return;
        }
        if kind != WARN_EVENT_AFTER_LANDING
            && let Some(w) = self
                .warnings
                .iter_mut()
                .find(|w| w.kind == kind && w.source == source)
        {
            if kind == WARN_LARGE_AOA && (w.value.is_nan() || value > w.value) {
                w.value = value;
            }
            return;
        }
        self.events.push(FlightEventRow {
            kind: Kind::SimWarn as u32,
            source: SOURCE_NONE,
            index: self.warnings.len() as u32,
            reserved: 0,
            time,
        });
        self.warnings.push(FlightWarningRow {
            kind,
            source,
            value,
        });
    }

    /// A warning with no source or figure, at the simulation time.
    pub(super) fn warn(&mut self, kind: u32) {
        self.add_warning(kind, 0, f64::NAN, self.time);
    }

    /// SimulationStatus.recordWarnings at a time and vertical speed: from a quarter second past the launch guide
    /// until the vertical speed falls below a fifth of its most.
    pub(super) fn record_warnings(&self, time: f64, velocity_z: f64) -> bool {
        self.rod_cleared
            && !(time < self.start_warnings_time)
            && !(velocity_z < self.max_z_velocity * WARNINGS_VEL)
    }

    /// checkGeometry: an airframe of no length aborts; no CP aborts an active sustainer and tumbles anything else;
    /// then the configuration's geometry warnings, all of them dropped (filterOut drops every Warning.Other) when
    /// the rocket is unstable at launch, a device deploys within half a second, or one has deployed.
    pub(super) fn check_geometry(&mut self) {
        if self.model.header.length_aerodynamic < EPSILON {
            self.add_abort(ABORT_ACTIVE_LENGTH_ZERO);
        }
        let c = self.model.conditions();
        let n = self.model.parts.len();
        let (cp_x, cna) = non_axial_into(self.model, &c, &mut self.parts[..n]).cp();
        if cna < EPSILON {
            if self.motors.active.first().copied().unwrap_or(true) {
                self.add_abort(ABORT_NO_CP);
            } else {
                self.queue.add(Event::bare(Kind::Tumble, self.time));
            }
        }
        let sets = self.sets;
        let tables = &sets[self.set].tables;
        if !tables
            .warnings
            .iter()
            .any(|w| w.flags & WARNING_GEOMETRY != 0)
        {
            return;
        }
        let stable = self.model.header.launch_cg_x < cp_x;
        let soon = self.time + RECOVERY_SOON;
        let recovery_soon = self
            .queue
            .any(|e| e.kind == Kind::RecoveryDeviceDeployment && e.time < soon);
        let recovered = !self.deployed.is_empty();
        if !stable || recovery_soon || recovered {
            return;
        }
        for w in &tables.warnings {
            if w.flags & WARNING_GEOMETRY != 0 {
                self.add_warning(WARN_LISTED, w.id, f64::NAN, self.time);
            }
        }
    }
}
