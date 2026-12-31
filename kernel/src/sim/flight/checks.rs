//! The flight's warnings and checks: SimulationStatus.addWarning into the flight's WarningSet with its SIM_WARN,
//! recordWarnings' window, and checkGeometry.
use super::Flight;
use super::dynamics::RADIANS_TO_DEGREES;
use crate::aero::math::{EPSILON, mmax};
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
/// mmrocket-sim's tumbling rule (BasicEventSimulationEngine.staysNoseFirst in theirs): the two angles of attack the CP
/// is asked at, the lowest Mach number it is asked at broadside (the body lift is scaled down below it), how far
/// behind the CG a separated stage's broadside CP must lie, in reference lengths, and the roll planes over half a turn.
const GATE_SMALL_AOA: f64 = 1e-4;
const GATE_BROADSIDE_AOA: f64 = core::f64::consts::PI / 2.0;
const GATE_MIN_MACH: f64 = 0.05;
const GATE_STAGE_BROADSIDE_ARM: f64 = 0.5;
const GATE_ROLL_PLANES: u32 = 8;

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
        let row = FlightEventRow {
            kind: Kind::SimWarn as u32,
            source: SOURCE_NONE,
            index: self.warnings.len() as u32,
            reserved: 0,
            time,
        };
        self.branch.events.push(row);
        self.observe_event(&row);
        self.warnings.push(FlightWarningRow {
            kind,
            source,
            value,
        });
    }

    /// A warning with no source or figure, at the simulation time.
    pub(super) fn warn(&mut self, kind: u32) {
        self.add_warning(kind, 0, f64::NAN, self.branch.time);
    }

    /// SimulationStatus.recordWarnings at a time and vertical speed: from a quarter second past the launch guide
    /// until the vertical speed falls below a fifth of its most.
    pub(super) fn record_warnings(&self, time: f64, velocity_z: f64) -> bool {
        self.branch.rod_cleared
            && !(time < self.branch.start_warnings_time)
            && !(velocity_z < self.branch.max_z_velocity * WARNINGS_VEL)
    }

    /// staysNoseFirst (`Term::TumbleGate`): an airframe the air turns nose first nearly head-on and broadside, whichever
    /// side faces the wind. Its CP is behind its CG at a small angle of attack and at 90 degrees; a separated stage,
    /// mostly without a nose, must pass broadside by half a reference length. False whenever a number is missing, so
    /// the detector's verdict then stands. `mach` and `cg` are the last recorded row's.
    pub(super) fn stays_nose_first(&mut self, mach: f64, cg: f64) -> bool {
        let arm = if self.branch.separated {
            GATE_STAGE_BROADSIDE_ARM
        } else {
            0.0
        };
        self.cp_behind_cg(mach, cg, GATE_SMALL_AOA, 0.0, 0.0)
            && self.cp_behind_cg(mach, cg, GATE_BROADSIDE_AOA, GATE_MIN_MACH, arm)
    }

    /// cpBehindCG: the flight's calculator's CP, as `check_geometry` asks it, at a fresh FlightConditions with this Mach
    /// number and angle of attack, in each roll plane. One or two fins, or finned pods, move the CP with the side that
    /// faces the wind; lift repeats after half a turn.
    fn cp_behind_cg(&mut self, mach: f64, cg: f64, aoa: f64, min_mach: f64, min_arm: f64) -> bool {
        if mach.is_nan() || mach <= 0.0 || cg.is_nan() {
            return false;
        }
        let mut c = self.model.conditions();
        c.set_mach(mmax(mach, min_mach));
        c.set_aoa(aoa);
        let least = cg + min_arm * c.ref_length;
        let n = self.model.parts.len();
        for i in 0..GATE_ROLL_PLANES {
            c.set_theta(f64::from(i) * core::f64::consts::PI / f64::from(GATE_ROLL_PLANES));
            let (cp_x, cna) = match &self.settings.stability_table {
                Some(t) => (t.interpolate(c.mach, c.aoa * RADIANS_TO_DEGREES, 2), 1.0),
                None => {
                    let cant = self.control_cant();
                    non_axial_into(self.model, &c, &mut self.parts[..n], cant).cp()
                }
            };
            if cna > 0.0 && cp_x > least {
                continue;
            }
            return false;
        }
        true
    }

    /// checkGeometry: an airframe of no length aborts; no CP aborts an active sustainer and tumbles anything else;
    /// then the configuration's geometry warnings, all of them dropped (filterOut drops every Warning.Other) when
    /// the rocket is unstable at launch, a device deploys within half a second, or one has deployed. The CP is the
    /// flight's calculator's: with a stability lookup table, LookupTableStabilityCalculator.getCP, the table's CP at
    /// a fresh FlightConditions (Mach 0.3, no angle of attack) with a weight of 1, so it never aborts or tumbles here;
    /// and that calculator's checkGeometry adds no warning, so the front end lists none for such a flight.
    pub(super) fn check_geometry(&mut self) {
        if self.model.header.length_aerodynamic < EPSILON {
            self.add_abort(ABORT_ACTIVE_LENGTH_ZERO);
        }
        let c = self.model.conditions();
        let n = self.model.parts.len();
        let (cp_x, cna) = match &self.settings.stability_table {
            Some(t) => (t.interpolate(c.mach, c.aoa * RADIANS_TO_DEGREES, 2), 1.0),
            None => {
                let cant = self.control_cant();
                non_axial_into(self.model, &c, &mut self.parts[..n], cant).cp()
            }
        };
        if cna < EPSILON {
            if self.motors.active.first().copied().unwrap_or(true) {
                self.add_abort(ABORT_NO_CP);
            } else {
                self.branch
                    .queue
                    .add(Event::bare(Kind::Tumble, self.branch.time));
            }
        }
        let sets = self.sets;
        let tables = &sets[self.branch.set].tables;
        if !tables
            .warnings
            .iter()
            .any(|w| w.flags & WARNING_GEOMETRY != 0)
        {
            return;
        }
        let stable = self.model.header.launch_cg_x < cp_x;
        let soon = self.branch.time + RECOVERY_SOON;
        let recovery_soon = self
            .branch
            .queue
            .any(|e| e.kind == Kind::RecoveryDeviceDeployment && e.time < soon);
        let recovered = !self.branch.deployed.is_empty();
        if !stable || recovery_soon || recovered {
            return;
        }
        for w in &tables.warnings {
            if w.flags & WARNING_GEOMETRY != 0 {
                self.add_warning(WARN_LISTED, w.id, f64::NAN, self.branch.time);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::recorded;
    use super::*;

    /// A recorded flight with every part's instances taken away, so astra's own CP has no weight.
    fn without_lift(name: &str) -> (Vec<super::super::StageSet>, Vec<u8>) {
        let (mut sets, options) = recorded(name);
        for s in &mut sets {
            s.model.instances.clear();
        }
        (sets, options)
    }

    #[test]
    fn a_stability_table_s_cp_decides_the_geometry_check() {
        for (name, table) in [
            ("a-simple-model-rocket", false),
            (
                "a-stability-table-by-mach-number-alone-and-a-drag-table-no-stall-angle",
                true,
            ),
        ] {
            // The sustainer: no CP aborts, unless the table gives it one (LookupTableStabilityCalculator.getCP).
            let (sets, options) = without_lift(name);
            let mut f = Flight::new(&sets, &options, false, false).expect("a flight");
            assert_eq!(f.settings.stability_table.is_some(), table, "{name}");
            f.check_geometry();
            let aborted = f.branch.queue.any(|e| e.kind == Kind::SimAbort);
            assert_eq!(aborted, !table, "{name}: aborted");
            // A separated stage: no CP tumbles it, unless the table gives it one.
            let mut f = Flight::new(&sets, &options, false, false).expect("a flight");
            f.motors.active[0] = false;
            f.check_geometry();
            let tumbles = f.branch.queue.any(|e| e.kind == Kind::Tumble);
            assert_eq!(tumbles, !table, "{name}: tumbles");
            assert!(!f.branch.queue.any(|e| e.kind == Kind::SimAbort), "{name}");
        }
    }

    #[test]
    fn a_stability_table_s_flight_lists_no_geometry_warning() {
        // LookupTableStabilityCalculator.checkGeometry adds none, so the stable-at-launch test is never reached.
        let (sets, options) = recorded("a-stability-table-on-tube-fins-their-drag-still-warns");
        assert!(
            sets.iter()
                .flat_map(|s| &s.tables.warnings)
                .all(|w| w.flags & WARNING_GEOMETRY == 0)
        );
        let mut f = Flight::new(&sets, &options, false, false).expect("a flight");
        f.check_geometry();
        assert!(f.warnings.is_empty());
    }
}
