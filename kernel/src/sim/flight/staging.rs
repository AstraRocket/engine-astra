//! Stage separation: SeparationEvent.isSeparationEvent, and handleEvents' STAGE_SEPARATION case, which copies the
//! branch into the separated stages' own.
use super::{Flight, Status};
use crate::layout::{
    ABORT_NO_ACTIVE_STAGES, END_GROUND, FlightEventRow, SEPARATION_ALTITUDE_ASCENDING,
    SEPARATION_ALTITUDE_DESCENDING, SEPARATION_APOGEE, SEPARATION_BURNOUT, SEPARATION_EJECTION,
    SEPARATION_IGNITION, SEPARATION_LAUNCH, SEPARATION_UPPER_IGNITION, SOURCE_DEVICE, SOURCE_MOUNT,
    SOURCE_STAGE, WARN_EARLY_SEPARATION, WARN_SEPARATION_ORDER,
};
use crate::sim::events::{Event, Kind, Source};

impl Flight<'_> {
    /// SeparationEvent.isSeparationEvent: whether an event separates a stage, by the stage's configuration. The
    /// event's stage is its source's stage number.
    pub(super) fn separates(&self, stage: usize, e: &Event) -> bool {
        let s = &self.motors.stages()[stage];
        let k = stage as i64;
        match s.separation_event {
            SEPARATION_LAUNCH => e.kind == Kind::Launch,
            SEPARATION_IGNITION => e.kind == Kind::Ignition && e.stage == k,
            SEPARATION_BURNOUT => e.kind == Kind::Burnout && e.stage == k,
            SEPARATION_EJECTION => e.kind == Kind::EjectionCharge && e.stage == k,
            SEPARATION_UPPER_IGNITION => e.kind == Kind::Ignition && k == e.stage + 1,
            SEPARATION_ALTITUDE_ASCENDING => match (e.kind, e.altitudes) {
                (Kind::Altitude, Some((before, after))) => {
                    before <= s.separation_altitude && after >= s.separation_altitude
                }
                _ => false,
            },
            SEPARATION_APOGEE => e.kind == Kind::Apogee,
            SEPARATION_ALTITUDE_DESCENDING => match (e.kind, e.altitudes) {
                (Kind::Altitude, Some((before, after))) => {
                    before >= s.separation_altitude && after <= s.separation_altitude
                }
                _ => false,
            },
            _ => false,
        }
    }

    /// SimulationStatus.isAttached under a stage activeness: an event with no source, or from the rocket, or from a
    /// part of an active stage.
    fn attached(active: &[bool], e: &Event) -> bool {
        match e.source {
            Source::None | Source::Rocket => true,
            _ => usize::try_from(e.stage)
                .ok()
                .and_then(|s| active.get(s).copied())
                .unwrap_or(false),
        }
    }

    /// A recorded event's source stage number, as FlightDataBranch's copy reads it; none for no source or the rocket.
    fn row_stage(&self, row: &FlightEventRow) -> Option<u32> {
        match row.source {
            SOURCE_MOUNT => Some(self.motors.entries()[row.index as usize].stage),
            SOURCE_STAGE => Some(row.index),
            SOURCE_DEVICE => self.sets[0]
                .tables
                .recovery
                .get(row.index as usize)
                .map(|r| r.stage),
            _ => None,
        }
    }

    /// handleEvents' STAGE_SEPARATION case: the stages from the separating one down leave as a branch of their own
    /// (a copy of this branch, its points and its events from the separated stage, then the separation), pushed to be
    /// flown after this one; this branch flies on with the stages above. Nothing happens unless the stage just above
    /// is active.
    pub(super) fn separate(&mut self, event: &Event) {
        let Ok(k) = usize::try_from(event.stage) else {
            return;
        };
        if k == 0 || !self.motors.active.get(k - 1).copied().unwrap_or(false) {
            return;
        }
        self.record(event);
        let separation = *self.events.last().expect("recorded above");
        let active = self.motors.active.clone();
        let below = active[k..].iter().filter(|&&a| a).count();
        if below != 1 {
            self.warn(WARN_SEPARATION_ORDER);
        }
        if !self.rod_cleared {
            self.warn(WARN_EARLY_SEPARATION);
        }
        // The booster's status: SimulationStatus' copy constructor, which leaves the maximum altitude unset.
        let mut events: Vec<FlightEventRow> = self
            .events
            .iter()
            .filter(|row| {
                row.kind != Kind::StageSeparation as u32 && self.row_stage(row) == Some(k as u32)
            })
            .copied()
            .collect();
        events.push(separation);
        let lower: Vec<bool> = active
            .iter()
            .enumerate()
            .map(|(i, &a)| a && i >= k)
            .collect();
        let upper: Vec<bool> = active
            .iter()
            .enumerate()
            .map(|(i, &a)| a && i < k)
            .collect();
        let (Some(lower_set), Some(upper_set)) = (self.set_of(&lower), self.set_of(&upper)) else {
            self.missing_set = true;
            self.add_abort(ABORT_NO_ACTIVE_STAGES);
            return;
        };
        let mut booster_queue = self.queue.copy();
        booster_queue.retain(|e| Self::attached(&lower, e));
        let booster = Status {
            set: lower_set,
            stage: k as u32,
            separated: true,
            time: self.time,
            position: self.position,
            velocity: self.velocity,
            orientation: self.orientation,
            rotation: self.rotation,
            world: self.world,
            motor_ignited: self.motor_ignited,
            liftoff: self.liftoff,
            rod_cleared: self.rod_cleared,
            apogee_reached: self.apogee_reached,
            tumbling: self.tumbling,
            landed: self.landed,
            max_alt: f64::NEG_INFINITY,
            max_alt_time: 0.0,
            max_z_velocity: self.max_z_velocity,
            start_warnings_time: self.start_warnings_time,
            tumble: self.tumble,
            queue: booster_queue,
            time_to_optimum: f64::NAN,
            deployed: self.deployed.clone(),
            // FlightDataBranch's copy: every point and every type, the expressions' among them.
            rows: self.rows.clone(),
            values: self.values.clone(),
            stored: self.stored,
            expressions: self.expressions,
            events,
            end: END_GROUND,
            abort_cause: 0,
            probe: self.probe,
        };
        self.switch_set(upper_set);
        self.queue.retain(|e| Self::attached(&upper, e));
        self.pending.push(booster);
        self.check_geometry();
    }
}
