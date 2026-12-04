//! Recovery: DeploymentConfiguration.isActivationEvent, the RECOVERY_DEVICE_DEPLOYMENT case, and the coast flight
//! (computeCoastTime with OptimumCoastListener) that finds the optimum delay.
use super::record::{Failed, summarize};
use super::{Flight, Stepper, UNDER_THRUST_CONDITION};
use crate::layout::{
    ABORT_DEPLOY_UNDER_THRUST, DEPLOY_ALTITUDE, DEPLOY_APOGEE, DEPLOY_EJECTION, DEPLOY_LAUNCH,
    DEPLOY_LOWER_STAGE_SEPARATION, FAIL_NAN_RESULT, NO_PART, RecoveryEntry, WARN_MAIN_HIGH_SPEED,
    WARN_MAIN_LOW_SPEED, WARN_RECOVERY_HIGH_SPEED, WARN_RECOVERY_LAUNCH_ROD,
};
use crate::sim::events::{Event, Kind};

impl Flight<'_> {
    /// computeCoastTime: the same flight flown again from launch with every deployment ignored, to its apogee; the
    /// time of its first branch's highest point (FlightData.getTimeToApogee). Flown once: a second fly would repeat
    /// it exactly.
    /// A probe still measuring, which a coast flight carries a copy of.
    fn probe_live(&self) -> bool {
        self.probe.is_some_and(|p| !p.done)
    }

    fn coast_apogee(&mut self) -> Result<f64, Failed> {
        // A live probe's copy measures in the coast flight and may answer there, so that flight is flown each time.
        if let Some(t) = self.coast_apogee_time
            && !self.probe_live()
        {
            return Ok(t);
        }
        let mut coast = Flight::new(self.sets, self.options, true, self.summary.is_some())
            .map_err(|_| Failed::at(FAIL_NAN_RESULT))?;
        coast.probe = self.probe;
        let flown = coast.simulate();
        if coast.missing_set {
            self.missing_set = true;
        }
        if coast.probe_written {
            self.probe_result = coast.probe_result;
            self.probe_written = true;
        }
        flown?;
        let t = match coast.summary.as_mut() {
            None => summarize(&coast.rows, &coast.events, f64::NAN).time_to_apogee,
            Some(s) => {
                if let Some(last) = coast.rows.last() {
                    s.point(last);
                }
                match s.finish(f64::NAN) {
                    Some(h) => h.time_to_apogee,
                    None => {
                        self.inexact = true;
                        f64::NAN
                    }
                }
            }
        };
        if coast.inexact {
            self.inexact = true;
        }
        self.coast_apogee_time = Some(t);
        Ok(t)
    }

    /// DeploymentConfiguration.isActivationEvent for a recovery device.
    pub(super) fn deploys(&self, r: &RecoveryEntry, e: &Event) -> bool {
        match r.deploy_event {
            DEPLOY_LAUNCH => e.kind == Kind::Launch,
            DEPLOY_EJECTION => {
                // The charge pressurizes only its motor's own stage or pod set.
                e.kind == Kind::EjectionCharge && {
                    let assembly = self.motors.entries()[e.data as usize].assembly;
                    assembly != NO_PART && assembly == r.assembly
                }
            }
            DEPLOY_APOGEE => e.kind == Kind::Apogee,
            DEPLOY_ALTITUDE => match (e.kind, e.altitudes) {
                (Kind::Altitude, Some((before, after))) => {
                    before >= r.deploy_altitude && after <= r.deploy_altitude
                }
                _ => false,
            },
            // The stage just below the device's separating.
            DEPLOY_LOWER_STAGE_SEPARATION => {
                e.kind == Kind::StageSeparation && i64::from(r.stage) + 1 == e.stage
            }
            _ => false,
        }
    }

    /// The RECOVERY_DEVICE_DEPLOYMENT case for a device of an active stage not deployed yet: under thrust the flight
    /// aborts; on the launch guide, and at a deployment speed past the limits (a main chute's two when its stage has
    /// a drogue, a drogue's none, otherwise the one), it warns; then the device is out and the landing stepper takes
    /// over. Before the first branch's apogee, its optimum comes from a flight that never deployed.
    pub(super) fn deploy(&mut self, event: &Event, r: &RecoveryEntry) -> Result<(), Failed> {
        if self.stepper == Stepper::Flight && self.thrust_now() > UNDER_THRUST_CONDITION {
            self.add_abort(ABORT_DEPLOY_UNDER_THRUST);
        }
        if !self.rod_cleared {
            self.warn(WARN_RECOVERY_LAUNCH_ROD);
        }
        let speed = self.velocity.length();
        if r.stage_has_drogue != 0 {
            if r.drogue == 0 {
                if speed > self.settings.main_high_speed_warning {
                    self.add_warning(WARN_MAIN_HIGH_SPEED, r.id, speed, self.time);
                }
                if speed < self.settings.main_low_speed_warning {
                    self.add_warning(WARN_MAIN_LOW_SPEED, r.id, speed, self.time);
                }
            }
        } else if speed > self.settings.recovery_speed_warning {
            self.add_warning(WARN_RECOVERY_HIGH_SPEED, r.id, speed, self.time);
        }
        self.liftoff = true;
        self.deployed.push(r.id);
        // A separated stage's optimum is never read, so its coast flight is flown only for a live probe's copy.
        if !self.apogee_reached && (self.finished.is_empty() || self.probe_live()) {
            let t = self.coast_apogee()?;
            if self.finished.is_empty() {
                self.time_to_optimum = t;
            }
        }
        if !self.landed {
            self.stepper = Stepper::Landing;
        }
        self.record(event);
        Ok(())
    }
}
