//! The engine's loop: BasicEventSimulationEngine.simulate's checks and LAUNCH, then each branch's simulateLoop (its
//! stepper chosen, the guide and probe started, events handled, steps taken and the loop's events queued) until
//! every branch has landed or stopped.
use super::listeners::{effective_rod_length, guide_offset};
use super::record::{BranchRecord, Failed};
use super::{Flight, SEED_RANDOMIZATION, Stepper};
use crate::aero::math::{EPSILON, mmax};
use crate::layout::{
    ABORT_NO_ACTIVE_STAGES, ABORT_NO_MOTORS_DEFINED, FAIL_NAN_RESULT, FlightRow, FlightWarningRow,
    MODEL_DROGUE_WITHOUT_MAIN, MODEL_HAS_RECOVERY, NO_STAGE, WARN_DROGUE_WITHOUT_MAIN,
    WARN_EMPTY_BRANCH, WARN_LARGE_AOA, WARN_NO_RECOVERY_DEVICE,
};
use crate::sim::environment::JavaRandom;
use crate::sim::events::{Event, Kind, Source};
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
        self.queue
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
            self.first_optimum = self.time_to_optimum;
            if let Some(s) = self.summary.as_mut()
                && let Some(last) = self.rows.last()
            {
                s.point(last);
                if let Some(reducer) = self.reducer.as_mut() {
                    let n = self.expression_count;
                    let at = (self.rows.len() - 1) * n;
                    reducer.point(last, &self.values[at..at + n]);
                }
            }
        }
        if self.rows.is_empty() {
            self.warnings.push(FlightWarningRow {
                kind: WARN_EMPTY_BRANCH,
                source: self.branch_stage,
                value: f64::NAN,
            });
        }
        self.finished.push(BranchRecord {
            stage: self.branch_stage,
            rows: core::mem::take(&mut self.rows),
            values: core::mem::take(&mut self.values),
            expressions: self.expressions,
            events: core::mem::take(&mut self.events),
            end: self.end,
            abort_cause: self.abort_cause,
            end_time: self.time,
        });
    }

    /// simulateLoop for the branch being flown: the stepper its state calls for (RK4 reseeds its random draws as
    /// RK4SimulationStepper.initialize does), checkGeometry, then events and steps until the branch ends.
    fn simulate_loop(&mut self) -> Result<(), Failed> {
        self.stepper = if self.landed {
            Stepper::Ground
        } else if self.tumbling {
            Stepper::Tumble
        } else if !self.deployed.is_empty() {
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
            self.guide_origin = self.position;
            self.guide_length = effective_rod_length(&self.model.header, self.settings.rod_length);
        }
        if let Some(p) = self.probe.as_mut()
            && p.origin.is_none()
        {
            p.origin = Some(self.position);
            if self.settings.guide_aware {
                p.offset = guide_offset(&self.model.header);
            }
        }
        let mut previous_time = self.time;
        let origin = self.position;
        let origin_velocity = self.velocity;
        self.check_geometry();
        loop {
            if !self.handle_events()? {
                return Ok(());
            }
            let old_alt = self.position.z;
            let mut max_step = f64::MAX;
            if let Some(next) = self.queue.peek() {
                max_step = mmax(next.time - self.time, 0.001);
            } else if self.landed {
                max_step = 0.0;
            }
            if max_step > EPSILON {
                self.step(max_step)?;
            }
            self.post_step();
            if self.time.is_nan()
                || self.position.is_nan()
                || self.velocity.is_nan()
                || self.orientation.is_nan()
                || self.rotation.is_nan()
            {
                return Err(Failed::at(FAIL_NAN_RESULT));
            }
            if !self.landed {
                let mut e = Event::new(Kind::Altitude, self.time, Source::Rocket, -1);
                e.altitudes = Some((old_alt, self.position.z));
                self.queue.add(e);
            }
            if self.position.z > self.max_alt {
                self.max_alt = self.position.z;
            }
            let mut relative = self.position.minus(origin);
            if !self.liftoff {
                if relative.z < 0.0 {
                    self.position = origin;
                    relative = Vec3::ZERO;
                    self.velocity = origin_velocity;
                }
                if relative.z > 0.02 {
                    self.queue.add(Event::bare(Kind::Liftoff, self.time));
                }
            } else if self.position.z < EPSILON && !self.landed {
                self.queue.add(Event::bare(Kind::GroundHit, self.time));
            }
            if self.liftoff && !self.rod_cleared && relative.length() > self.settings.rod_length {
                self.queue.add(Event::bare(Kind::LaunchRod, self.time));
            }
            if !self.apogee_reached && self.position.z < self.max_alt - 0.01 {
                self.max_alt_time = previous_time;
                self.queue
                    .add(Event::new(Kind::Apogee, previous_time, Source::Rocket, -1));
            }
            if !self.tumbling && self.deployed.is_empty() && !self.landed {
                let last = self.rows.last().copied().unwrap_or_else(FlightRow::nan);
                let tumbling = self.tumble.update(
                    self.time,
                    self.rod_cleared,
                    last.aoa,
                    last.mach_number * last.speed_of_sound,
                    last.air_density,
                    last.natural_frequency,
                );
                if tumbling {
                    self.queue.add(Event::bare(Kind::Tumble, self.time));
                } else if last.aoa > self.settings.stall_angle
                    && !self.separated
                    && self.record_warnings(self.time, self.velocity.z)
                {
                    self.add_warning(WARN_LARGE_AOA, 0, last.aoa, self.time);
                }
            }
            if self.landed && self.queue.is_empty() {
                self.queue.add(Event::bare(Kind::SimulationEnd, self.time));
            }
            previous_time = self.time;
        }
    }
}
