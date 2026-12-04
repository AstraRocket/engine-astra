//! The events as the loop handles them: nextEvent, and handleEvents' reactions to each (the motors it ignites, the
//! stages it separates, the devices it deploys, then its own case), every handled event recorded in the branch and
//! in the first branch's summary.
use super::record::Failed;
use super::{Flight, Stepper, UNDER_THRUST_CONDITION};
use crate::aero::math::jmax;
use crate::layout::{
    ABORT_NO_LIFTOFF, ABORT_NO_MOTORS_FIRED, ABORT_TUMBLE_UNDER_THRUST, END_ABORT, END_MAX_TIME,
    FlightEventRow, NO_STAGE, SOURCE_DEVICE, SOURCE_MOUNT, SOURCE_NONE, SOURCE_ROCKET,
    SOURCE_STAGE, WARN_EVENT_AFTER_LANDING,
};
use crate::sim::events::{Event, Kind, Source};
use crate::sim::motor::{EventType, Trigger};

/// SimulationStatus.WARNINGS_WAIT: warnings start this long (s) after the launch guide.
const WARNINGS_WAIT: f64 = 0.25;

impl Flight<'_> {
    pub(super) fn add_abort(&mut self, cause: u32) {
        self.queue
            .add(Event::bare(Kind::SimAbort, self.time).with_data(cause));
    }

    pub(super) fn record(&mut self, e: &Event) {
        let (source, index) = match e.source {
            Source::None => (SOURCE_NONE, 0),
            Source::Rocket => (SOURCE_ROCKET, 0),
            Source::Mount(m) => (SOURCE_MOUNT, m),
            Source::Stage(s) => (SOURCE_STAGE, s),
            Source::Device(d) => (SOURCE_DEVICE, d),
        };
        self.events.push(FlightEventRow {
            kind: e.kind as u32,
            source,
            index,
            reserved: 0,
            time: e.time,
        });
        if self.finished.is_empty()
            && let Some(s) = self.summary.as_mut()
        {
            s.event(e.kind as u32, e.time);
        }
    }

    /// nextEvent: the time jumps to the next event until a motor has lit.
    fn next_event(&mut self) -> Option<Event> {
        let e = *self.queue.peek()?;
        if !self.motor_ignited && e.time > self.time {
            self.time = e.time;
        }
        if e.time <= self.time {
            self.queue.poll()
        } else {
            None
        }
    }

    /// What IgnitionEvent reads of an event.
    fn trigger(e: &Event) -> Trigger {
        let kind = match e.kind {
            Kind::Launch => EventType::Launch,
            Kind::Ignition => EventType::Ignition,
            Kind::Burnout => EventType::Burnout,
            Kind::EjectionCharge => EventType::EjectionCharge,
            _ => EventType::Other,
        };
        let source_stage = match e.source {
            Source::None | Source::Rocket => NO_STAGE,
            _ => e.stage as u32,
        };
        Trigger { kind, source_stage }
    }

    /// handleEvents: false ends the flight.
    pub(super) fn handle_events(&mut self) -> Result<bool, Failed> {
        let mut ret = true;
        while let Some(event) = self.next_event() {
            // The motors this event ignites, each IGNITION at the simulation time plus its delay.
            let trigger = Self::trigger(&event);
            for motor in 0..self.motors.entries().len() {
                if self.motors.is_active(motor) && self.motors.is_activation(motor, trigger) {
                    let at = self.time + self.motors.entries()[motor].ignition_delay;
                    let stage = i64::from(self.mount_stage(motor));
                    self.queue.add(
                        Event::new(Kind::Ignition, at, Source::Mount(motor as u32), stage)
                            .with_data(motor as u32),
                    );
                }
            }
            // OptimumCoastListener: a coast flight ends at apogee and ignores every deployment.
            if self.coast && event.kind == Kind::Apogee {
                self.queue.add(Event::bare(Kind::SimulationEnd, self.time));
            }
            if self.coast && event.kind == Kind::RecoveryDeviceDeployment {
                continue;
            }
            // Each active stage but the sustainer that this event separates, at the event's time plus its delay.
            for stage in 1..self.motors.active.len() {
                if self.motors.active[stage] && self.separates(stage, &event) {
                    let delay = self.motors.stages()[stage].separation_delay;
                    self.queue.add(Event::new(
                        Kind::StageSeparation,
                        event.time + delay,
                        Source::Stage(stage as u32),
                        stage as i64,
                    ));
                }
            }
            // A device deploys once: a later trigger (another motor's charge) is ignored.
            for r in self.recovery {
                if !self.deployed.contains(&r.id) && self.deploys(r, &event) {
                    let at = event.time + jmax(0.001, r.deploy_delay);
                    self.queue.add(Event::new(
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
                    let Some(burnout) = self.motors.on_ignition(motor, event.time, self.time)
                    else {
                        continue;
                    };
                    self.motor_ignited = true;
                    self.record(&event);
                    let stage = i64::from(self.mount_stage(motor));
                    let curve = self.motors.curve(motor);
                    for &point in curve.time_points() {
                        self.queue.add(Event::new(
                            Kind::Altitude,
                            point,
                            Source::Mount(motor as u32),
                            stage,
                        ));
                    }
                    self.queue.add(
                        Event::new(Kind::Burnout, burnout, Source::Mount(motor as u32), stage)
                            .with_data(motor as u32),
                    );
                }
                Kind::Liftoff => {
                    self.liftoff = true;
                    self.record(&event);
                }
                Kind::LaunchRod => {
                    self.rod_cleared = true;
                    self.start_warnings_time = self.time + WARNINGS_WAIT;
                    self.record(&event);
                }
                Kind::Burnout => {
                    if !self.liftoff {
                        self.add_abort(ABORT_NO_LIFTOFF);
                    }
                    let motor = event.data as usize;
                    let stage = self.mount_stage(motor);
                    if let Some(ejection) = self.motors.on_burnout(motor, event.time, self.time) {
                        self.queue.add(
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
                    self.apogee_reached = true;
                    self.record(&event);
                    // This apogee is the optimum only when no device has deployed.
                    if self.deployed.is_empty() {
                        self.time_to_optimum = self.max_alt_time;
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
                        && !self.deployed.contains(&r.id)
                    {
                        self.deploy(&event, &r)?;
                    }
                }
                Kind::GroundHit => {
                    self.landed = true;
                    self.step(f64::NAN)?;
                    self.stepper = Stepper::Ground;
                    self.record(&event);
                }
                Kind::SimAbort => {
                    ret = false;
                    self.store_status();
                    self.record(&event);
                    if self.end != END_ABORT {
                        self.end = END_ABORT;
                        self.abort_cause = event.data;
                    }
                }
                Kind::SimulationEnd => {
                    ret = false;
                    self.record(&event);
                }
                Kind::Tumble => {
                    // Not once a device has deployed or on the ground.
                    if self.deployed.is_empty() && !self.landed {
                        if self.stepper == Stepper::Flight
                            && self.thrust_now() > UNDER_THRUST_CONDITION
                        {
                            self.add_abort(ABORT_TUMBLE_UNDER_THRUST);
                        } else {
                            self.stepper = Stepper::Tumble;
                            self.tumbling = true;
                            self.record(&event);
                        }
                    }
                }
                Kind::StageSeparation => self.separate(&event),
                Kind::Altitude | Kind::SimWarn | Kind::Exception => {}
            }
            // Any event but these after the ground hit is reported.
            if self.landed
                && !matches!(
                    event.kind,
                    Kind::GroundHit | Kind::Altitude | Kind::SimulationEnd
                )
            {
                self.add_warning(
                    WARN_EVENT_AFTER_LANDING,
                    event.kind as u32,
                    f64::NAN,
                    self.time,
                );
            }
        }
        if self.time >= self.settings.max_time {
            ret = false;
            self.record(&Event::bare(Kind::SimulationEnd, self.time));
            self.end = END_MAX_TIME;
        }
        if !self.motor_ignited {
            self.add_abort(ABORT_NO_MOTORS_FIRED);
        }
        Ok(ret)
    }
}
