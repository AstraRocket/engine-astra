//! The events as the loop handles them: nextEvent, and handleEvents' reactions to each (the motors it ignites, the
//! stages it separates, the devices it deploys, then its own case), every handled event recorded in the branch and
//! in the first branch's summary.
use super::record::Failed;
use super::{Flight, Stepper, UNDER_THRUST_CONDITION};
use crate::aero::math::jmax;
use crate::aero::models::Term;
use crate::layout::{
    ABORT_NO_LIFTOFF, ABORT_NO_MOTORS_FIRED, ABORT_TUMBLE_UNDER_THRUST, END_ABORT, END_MAX_TIME,
    FlightEventRow, NO_STAGE, SOURCE_DEVICE, SOURCE_MOUNT, SOURCE_NONE, SOURCE_ROCKET,
    SOURCE_STAGE, WARN_EVENT_AFTER_LANDING,
};
use crate::sim::events::{Event, Kind, Source};
use crate::sim::motor::Trigger;

/// SimulationStatus.WARNINGS_WAIT: warnings start this long (s) after the launch guide.
const WARNINGS_WAIT: f64 = 0.25;

impl Flight<'_> {
    pub(super) fn add_abort(&mut self, cause: u32) {
        self.branch
            .queue
            .add(Event::bare(Kind::SimAbort, self.branch.time).with_data(cause));
    }

    /// An event as the branch records it.
    fn event_row(e: &Event) -> FlightEventRow {
        let (source, index) = match e.source {
            Source::None => (SOURCE_NONE, 0),
            Source::Rocket => (SOURCE_ROCKET, 0),
            Source::Mount(m) => (SOURCE_MOUNT, m),
            Source::Stage(s) => (SOURCE_STAGE, s),
            Source::Device(d) => (SOURCE_DEVICE, d),
        };
        FlightEventRow {
            kind: e.kind as u32,
            source,
            index,
            reserved: 0,
            time: e.time,
        }
    }

    pub(super) fn record(&mut self, e: &Event) {
        let row = Self::event_row(e);
        self.branch.events.push(row);
        self.observe_event(&row);
        if self.finished.is_empty()
            && let Some(s) = self.summary.as_mut()
        {
            s.event(e.kind as u32, e.time);
            if let Some(reducer) = self.reducer.as_mut() {
                reducer.event_at(e.kind as u32, e.time);
            }
        }
    }

    /// nextEvent: the time jumps to the next event until a motor has lit.
    fn next_event(&mut self) -> Option<Event> {
        let e = *self.branch.queue.peek()?;
        if !self.branch.motor_ignited && e.time > self.branch.time {
            self.branch.time = e.time;
        }
        if e.time <= self.branch.time {
            self.branch.queue.poll()
        } else {
            None
        }
    }

    /// What IgnitionEvent reads of an event.
    fn trigger(e: &Event) -> Trigger {
        let source_stage = match e.source {
            Source::None | Source::Rocket => NO_STAGE,
            _ => e.stage as u32,
        };
        Trigger {
            kind: e.kind,
            source_stage,
        }
    }

    /// handleEvents: false ends the flight.
    pub(super) fn handle_events(&mut self) -> Result<bool, Failed> {
        self.lap.go = true;
        self.more_events()
    }

    /// handleEvents from the event after the one handled last: its return value so far is `lap.go`, which a coast
    /// flight forked in the middle of it carries.
    pub(super) fn more_events(&mut self) -> Result<bool, Failed> {
        while let Some(event) = self.next_event() {
            // SimulationListener.handleFlightEvent: an extension may skip the event.
            if !self.extend_event(&event, &Self::event_row(&event)) {
                continue;
            }
            // The motors this event ignites, each IGNITION at the simulation time plus its delay; a stage a rule
            // lights follows the rule alone.
            let entries = self.motors.entries();
            let queue = &mut self.branch.queue;
            let ruled = &self.ruled_stages;
            self.motors
                .for_each_ignition(Self::trigger(&event), self.branch.time, |motor, at| {
                    if ruled.get(entries[motor].stage as usize) == Some(&true) {
                        return;
                    }
                    let stage = i64::from(entries[motor].stage);
                    queue.add(
                        Event::new(Kind::Ignition, at, Source::Mount(motor as u32), stage)
                            .with_data(motor as u32),
                    );
                });
            // OptimumCoastListener: a coast flight ends at apogee and ignores every deployment.
            if self.coast && event.kind == Kind::Apogee {
                self.branch
                    .queue
                    .add(Event::bare(Kind::SimulationEnd, self.branch.time));
            }
            if self.coast && event.kind == Kind::RecoveryDeviceDeployment {
                continue;
            }
            self.stop_rules(&event);
            // Each active stage but the sustainer that this event separates, at the event's time plus its delay.
            for stage in 1..self.motors.active.len() {
                if self.motors.active[stage] && self.separates(stage, &event) {
                    let delay = self.motors.stages()[stage].separation_delay;
                    self.branch.queue.add(Event::new(
                        Kind::StageSeparation,
                        event.time + delay,
                        Source::Stage(stage as u32),
                        stage as i64,
                    ));
                }
            }
            // A device deploys once: a later trigger (another motor's charge) is ignored.
            for r in self.recovery {
                if !self.branch.deployed.contains(&r.id)
                    && self.ruled_devices.get(r.id as usize) != Some(&true)
                    && self.deploys(r, &event)
                {
                    let at = event.time + jmax(0.001, r.deploy_delay);
                    self.branch.queue.add(Event::new(
                        Kind::RecoveryDeviceDeployment,
                        at,
                        Source::Device(r.id),
                        i64::from(r.stage),
                    ));
                }
            }
            match event.kind {
                Kind::Launch => self.record(&event),
                Kind::Ignition => {
                    let motor = event.data as usize;
                    let Some(burnout) =
                        self.motors.on_ignition(motor, event.time, self.branch.time)
                    else {
                        continue;
                    };
                    self.branch.motor_ignited = true;
                    self.record(&event);
                    let stage = i64::from(self.mount_stage(motor));
                    let curve = self.motors.curve(motor);
                    let from_ignition = self.model.models.replaces(Term::CurvePointTime);
                    for &point in curve.time_points() {
                        let point = if from_ignition {
                            event.time + point
                        } else {
                            point
                        };
                        if from_ignition && point < self.branch.time {
                            continue;
                        }
                        self.branch.queue.add(Event::new(
                            Kind::Altitude,
                            point,
                            Source::Mount(motor as u32),
                            stage,
                        ));
                    }
                    self.branch.queue.add(
                        Event::new(Kind::Burnout, burnout, Source::Mount(motor as u32), stage)
                            .with_data(motor as u32),
                    );
                }
                Kind::Liftoff => {
                    self.branch.liftoff = true;
                    self.record(&event);
                }
                Kind::LaunchRod => {
                    self.branch.rod_cleared = true;
                    self.branch.start_warnings_time = self.branch.time + WARNINGS_WAIT;
                    self.record(&event);
                }
                Kind::Burnout => {
                    if !self.branch.liftoff {
                        self.add_abort(ABORT_NO_LIFTOFF);
                    }
                    let motor = event.data as usize;
                    let stage = self.mount_stage(motor);
                    if let Some(ejection) =
                        self.motors.on_burnout(motor, event.time, self.branch.time)
                    {
                        self.branch.queue.add(
                            Event::new(
                                Kind::EjectionCharge,
                                ejection,
                                Source::Stage(stage),
                                i64::from(stage),
                            )
                            .with_data(motor as u32),
                        );
                    }
                    self.record(&event);
                }
                Kind::EjectionCharge => {
                    self.motors.on_ejection(event.data as usize, event.time);
                    self.record(&event);
                }
                Kind::Apogee => {
                    self.branch.apogee_reached = true;
                    self.record(&event);
                    // This apogee is the optimum only when no device has deployed.
                    if self.branch.deployed.is_empty() {
                        self.branch.time_to_optimum = self.branch.max_alt_time;
                    }
                }
                Kind::RecoveryDeviceDeployment => {
                    // Only a device of an active stage (the stage set's table holds those), once: two charges at
                    // one instant can queue it twice.
                    let device = match event.source {
                        Source::Device(id) => self.recovery.iter().find(|r| r.id == id).copied(),
                        _ => None,
                    };
                    if let Some(r) = device
                        && !self.branch.deployed.contains(&r.id)
                    {
                        self.deploy(&event, &r)?;
                    }
                }
                Kind::GroundHit => {
                    self.branch.landed = true;
                    self.step(f64::NAN)?;
                    self.stepper = Stepper::Ground;
                    self.record(&event);
                }
                Kind::SimAbort => {
                    self.lap.go = false;
                    self.store_status();
                    self.record(&event);
                    if self.branch.end != END_ABORT {
                        self.branch.end = END_ABORT;
                        self.branch.abort_cause = event.data;
                    }
                }
                Kind::SimulationEnd => {
                    self.lap.go = false;
                    self.record(&event);
                }
                Kind::Tumble => {
                    // Not once a device has deployed or on the ground.
                    if self.branch.deployed.is_empty() && !self.branch.landed {
                        if self.stepper == Stepper::Flight
                            && self.thrust_now() > UNDER_THRUST_CONDITION
                        {
                            self.add_abort(ABORT_TUMBLE_UNDER_THRUST);
                        } else {
                            self.stepper = Stepper::Tumble;
                            self.branch.tumbling = true;
                            self.record(&event);
                        }
                    }
                }
                Kind::StageSeparation => self.separate(&event),
                Kind::Altitude | Kind::SimWarn | Kind::Exception => {}
            }
            // Any event but these after the ground hit is reported.
            if self.branch.landed
                && !matches!(
                    event.kind,
                    Kind::GroundHit | Kind::Altitude | Kind::SimulationEnd
                )
            {
                self.add_warning(
                    WARN_EVENT_AFTER_LANDING,
                    event.kind as u32,
                    f64::NAN,
                    self.branch.time,
                );
            }
        }
        if self.branch.time >= self.settings.max_time {
            self.lap.go = false;
            self.record(&Event::bare(Kind::SimulationEnd, self.branch.time));
            self.branch.end = END_MAX_TIME;
        }
        if !self.branch.motor_ignited {
            self.add_abort(ABORT_NO_MOTORS_FIRED);
        }
        Ok(self.lap.go)
    }
}

#[cfg(test)]
mod tests {
    use super::super::recorded;
    use super::*;

    #[test]
    fn an_ignition_rule_reads_the_event_s_type_and_its_source_s_stage() {
        let t = |kind: Kind, source: Source, stage: i64| {
            Flight::trigger(&Event::new(kind, 0.0, source, stage))
        };
        assert_eq!(
            t(Kind::Launch, Source::Rocket, -1),
            Trigger {
                kind: Kind::Launch,
                source_stage: NO_STAGE
            }
        );
        assert_eq!(t(Kind::Apogee, Source::None, 3).source_stage, NO_STAGE);
        assert_eq!(
            t(Kind::Burnout, Source::Mount(2), 1),
            Trigger {
                kind: Kind::Burnout,
                source_stage: 1
            }
        );
        assert_eq!(t(Kind::EjectionCharge, Source::Stage(0), 0).source_stage, 0);
    }

    #[test]
    fn a_recorded_event_names_its_source() {
        let (sets, options) = recorded("two-stage-high-power-rocket");
        let mut f = Flight::new(&sets, &options, false, false).expect("a flight");
        let cases = [
            (Source::None, SOURCE_NONE, 0),
            (Source::Rocket, SOURCE_ROCKET, 0),
            (Source::Mount(1), SOURCE_MOUNT, 1),
            (Source::Stage(2), SOURCE_STAGE, 2),
            (Source::Device(3), SOURCE_DEVICE, 3),
        ];
        for (i, (source, code, index)) in cases.into_iter().enumerate() {
            f.record(&Event::new(Kind::Apogee, i as f64, source, 0));
            let row = f.branch.events[i];
            assert_eq!(
                (row.kind, row.source, row.index, row.time),
                (Kind::Apogee as u32, code, index, i as f64)
            );
        }
    }

    #[test]
    fn the_time_jumps_to_the_next_event_until_a_motor_lights() {
        let (sets, options) = recorded("two-stage-high-power-rocket");
        let mut f = Flight::new(&sets, &options, false, false).expect("a flight");
        f.branch.queue.add(Event::bare(Kind::Apogee, 2.0));
        f.branch.queue.add(Event::bare(Kind::GroundHit, 5.0));
        let e = f.next_event().expect("the time jumps to it");
        assert_eq!((e.kind, f.branch.time), (Kind::Apogee, 2.0));
        // Once a motor has lit, an event waits for the steps to reach it.
        f.branch.motor_ignited = true;
        assert!(f.next_event().is_none());
        assert_eq!(f.branch.time, 2.0);
        f.branch.time = 5.0;
        assert_eq!(f.next_event().map(|e| e.kind), Some(Kind::GroundHit));
        assert!(f.next_event().is_none());
    }
}
