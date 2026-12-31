//! The engine's loop: BasicEventSimulationEngine.simulate's checks and LAUNCH, then each branch's simulateLoop (its
//! stepper chosen, the guide and probe started, events handled, steps taken and the loop's events queued) until
//! every branch has landed or stopped.
use super::listeners::{effective_rod_length, guide_offset};
use super::record::{BranchRecord, Failed};
use super::{Flight, Lap, SEED_RANDOMIZATION, Stepper, UNDER_THRUST_CONDITION};
use crate::aero::math::{EPSILON, mmax};
use crate::aero::models::Term;
use crate::layout::{
    ABORT_NO_ACTIVE_STAGES, ABORT_NO_MOTORS_DEFINED, FAIL_NAN_RESULT, FlightRow, FlightWarningRow,
    MODEL_DROGUE_WITHOUT_MAIN, MODEL_HAS_RECOVERY, NO_STAGE, WARN_DROGUE_WITHOUT_MAIN,
    WARN_EMPTY_BRANCH, WARN_LARGE_AOA, WARN_NO_RECOVERY_DEVICE,
};
use crate::sim::environment::JavaRandom;
use crate::sim::events::{Event, Kind, Source};
use crate::sim::extension::{EXTEND_POST_STEP, EXTEND_PRE_STEP};
use crate::sim::vector::Vec3;

impl Flight<'_> {
    /// simulate's checks and LAUNCH, then the branches.
    pub(super) fn simulate(&mut self) -> Result<(), Failed> {
        let h = self.model.header;
        if h.top_stage == NO_STAGE {
            self.add_abort(ABORT_NO_ACTIVE_STAGES);
        }
        if self.motors.entries().is_empty() {
            self.add_abort(ABORT_NO_MOTORS_DEFINED);
        }
        if h.flags & MODEL_HAS_RECOVERY == 0 {
            self.warn(WARN_NO_RECOVERY_DEVICE);
        } else if h.flags & MODEL_DROGUE_WITHOUT_MAIN != 0 {
            self.warn(WARN_DROGUE_WITHOUT_MAIN);
        }
        self.branch
            .queue
            .add(Event::new(Kind::Launch, 0.0, Source::Rocket, -1));
        loop {
            self.simulate_loop()?;
            if self.coast {
                return Ok(());
            }
            self.finish_branch();
            let Some(next) = self.pending.pop() else {
                return Ok(());
            };
            self.put_status(next);
        }
    }

    /// The branch just flown, recorded; an empty one warns (FlightData's set, with no event).
    fn finish_branch(&mut self) {
        if self.finished.is_empty() {
            self.first_optimum = self.branch.time_to_optimum;
        }
        self.point_final();
        self.observe_step();
        if self.branch.rows.is_empty() {
            self.warnings.push(FlightWarningRow {
                kind: WARN_EMPTY_BRANCH,
                source: self.branch.stage,
                value: f64::NAN,
            });
        }
        self.finished.push(BranchRecord {
            stage: self.branch.stage,
            rows: core::mem::take(&mut self.branch.rows),
            values: core::mem::take(&mut self.branch.values),
            expressions: self.branch.expressions,
            events: core::mem::take(&mut self.branch.events),
            end: self.branch.end,
            abort_cause: self.branch.abort_cause,
            end_time: self.branch.time,
        });
    }

    /// simulateLoop for the branch being flown: the stepper its state calls for (RK4 reseeds its random draws as
    /// RK4SimulationStepper.initialize does), checkGeometry, then events and steps until the branch ends.
    fn simulate_loop(&mut self) -> Result<(), Failed> {
        self.stepper = if self.branch.landed {
            Stepper::Ground
        } else if self.branch.tumbling {
            Stepper::Tumble
        } else if !self.branch.deployed.is_empty() {
            Stepper::Landing
        } else {
            Stepper::Flight
        };
        if self.stepper == Stepper::Flight {
            self.random =
                JavaRandom::new(i64::from(self.settings.random_seed ^ SEED_RANDOMIZATION));
        }
        // startSimulationBranch: GuideClearanceListener measures each branch from where it starts, against its own
        // configuration's guides; RailSpeedProbe measures from where the first branch started.
        if self.settings.guide_aware {
            self.guide_origin = self.branch.position;
            self.guide_length = effective_rod_length(&self.model.header, self.settings.rod_length);
        }
        if let Some(p) = self.branch.probe.as_mut()
            && p.origin.is_none()
        {
            p.origin = Some(self.branch.position);
            if self.settings.guide_aware {
                p.offset = guide_offset(&self.model.header);
            }
        }
        self.lap = Lap {
            previous_time: self.branch.time,
            origin: self.branch.position,
            origin_velocity: self.branch.velocity,
            go: true,
        };
        self.observe_branch();
        self.check_geometry();
        self.laps(false)
    }

    /// simulateLoop's loop: events handled, a step taken and the loop's events queued, until the branch ends. A coast
    /// flight forked in the middle of a handleEvents (`resumed`) first handles the rest of the events at its instant.
    pub(super) fn laps(&mut self, mut resumed: bool) -> Result<(), Failed> {
        loop {
            let go = if resumed {
                resumed = false;
                self.more_events()?
            } else {
                self.handle_events()?
            };
            self.extension_check()?;
            if !go {
                return Ok(());
            }
            let old_alt = self.branch.position.z;
            self.extend_step(EXTEND_PRE_STEP);
            let mut max_step = f64::MAX;
            if let Some(next) = self.branch.queue.peek() {
                max_step = mmax(next.time - self.branch.time, 0.001);
            } else if self.branch.landed {
                max_step = 0.0;
            }
            if max_step > EPSILON {
                self.step(max_step)?;
            }
            self.post_step();
            self.extend_step(EXTEND_POST_STEP);
            self.extension_check()?;
            if self.branch.time.is_nan()
                || self.branch.position.is_nan()
                || self.branch.velocity.is_nan()
                || self.branch.orientation.is_nan()
                || self.branch.rotation.is_nan()
            {
                return Err(Failed::at(FAIL_NAN_RESULT));
            }
            if !self.branch.landed {
                let mut e = Event::new(Kind::Altitude, self.branch.time, Source::Rocket, -1);
                e.altitudes = Some((old_alt, self.branch.position.z));
                self.branch.queue.add(e);
            }
            if self.branch.position.z > self.branch.max_alt {
                self.branch.max_alt = self.branch.position.z;
            }
            let mut relative = self.branch.position.minus(self.lap.origin);
            if !self.branch.liftoff {
                if relative.z < 0.0 {
                    self.branch.position = self.lap.origin;
                    relative = Vec3::ZERO;
                    self.branch.velocity = self.lap.origin_velocity;
                }
                if relative.z > 0.02 {
                    self.branch
                        .queue
                        .add(Event::bare(Kind::Liftoff, self.branch.time));
                }
            } else if self.branch.position.z < EPSILON && !self.branch.landed {
                self.branch
                    .queue
                    .add(Event::bare(Kind::GroundHit, self.branch.time));
            }
            if self.branch.liftoff
                && !self.branch.rod_cleared
                && relative.length() > self.settings.rod_length
            {
                self.branch
                    .queue
                    .add(Event::bare(Kind::LaunchRod, self.branch.time));
            }
            if !self.branch.apogee_reached && self.branch.position.z < self.branch.max_alt - 0.01 {
                self.branch.max_alt_time = self.lap.previous_time;
                self.branch.queue.add(Event::new(
                    Kind::Apogee,
                    self.lap.previous_time,
                    Source::Rocket,
                    -1,
                ));
            }
            if !self.branch.tumbling && self.branch.deployed.is_empty() && !self.branch.landed {
                let last = self
                    .branch
                    .rows
                    .last()
                    .copied()
                    .unwrap_or_else(FlightRow::nan);
                let tumbling = self.branch.tumble.update(
                    self.branch.time,
                    self.branch.rod_cleared,
                    last.aoa,
                    last.mach_number * last.speed_of_sound,
                    last.air_density,
                    last.natural_frequency,
                );
                // Term::TumbleGate: an airframe that turns nose first even broadside is not handed to the tumble
                // descent while no motor thrusts. Under thrust the detector's verdict always stands. The thrust is
                // asked last, as theirs does.
                let tumbling = tumbling
                    && !(self.model.models.replaces(Term::TumbleGate)
                        && self.stays_nose_first(last.mach_number, last.cg_location)
                        && self.thrust_now() <= UNDER_THRUST_CONDITION);
                if tumbling {
                    self.branch
                        .queue
                        .add(Event::bare(Kind::Tumble, self.branch.time));
                } else if last.aoa > self.settings.stall_angle
                    && !self.branch.separated
                    && self.record_warnings(self.branch.time, self.branch.velocity.z)
                {
                    self.add_warning(WARN_LARGE_AOA, 0, last.aoa, self.branch.time);
                }
            }
            if self.branch.landed && self.branch.queue.is_empty() {
                self.branch
                    .queue
                    .add(Event::bare(Kind::SimulationEnd, self.branch.time));
            }
            self.lap.previous_time = self.branch.time;
        }
    }
}
