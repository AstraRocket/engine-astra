//! Stage separation: SeparationEvent.isSeparationEvent, and handleEvents' STAGE_SEPARATION case, which copies the
//! branch into the separated stages' own.
use super::{Flight, Status};
use crate::layout::{
    ABORT_NO_ACTIVE_STAGES, END_GROUND, FlightEventRow, SEPARATION_ALTITUDE_ASCENDING,
    SEPARATION_ALTITUDE_DESCENDING, SEPARATION_APOGEE, SEPARATION_BURNOUT, SEPARATION_EJECTION,
    SEPARATION_IGNITION, SEPARATION_LAUNCH, SEPARATION_UPPER_IGNITION, SOURCE_DEVICE, SOURCE_MOUNT,
    SOURCE_STAGE, WARN_EARLY_SEPARATION, WARN_SEPARATION_ORDER, WARN_SEPARATION_UNDER_THRUST,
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
        let separation = *self.branch.events.last().expect("recorded above");
        let active = self.motors.active.clone();
        let below = active[k..].iter().filter(|&&a| a).count();
        if below != 1 {
            self.warn(WARN_SEPARATION_ORDER);
        }
        if !self.branch.rod_cleared {
            self.warn(WARN_EARLY_SEPARATION);
        }
        // astra's own check, which OpenRocket does not make: a stage that leaves with a motor still burning.
        if self.motors.thrusting_from(k) {
            self.warn(WARN_SEPARATION_UNDER_THRUST);
        }
        // The booster's status: SimulationStatus' copy constructor, which leaves the maximum altitude unset.
        let mut events: Vec<FlightEventRow> = self
            .branch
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
        let mut booster_queue = self.branch.queue.copy();
        booster_queue.retain(|e| Self::attached(&lower, e));
        // The rest is this branch's: its state, deployments and probe, and FlightDataBranch's copy of every point and
        // every type, the expressions' among them.
        let booster = Status {
            set: lower_set,
            stage: k as u32,
            separated: true,
            max_alt: f64::NEG_INFINITY,
            max_alt_time: 0.0,
            queue: booster_queue,
            time_to_optimum: f64::NAN,
            events,
            end: END_GROUND,
            abort_cause: 0,
            ..self.branch.clone()
        };
        self.switch_set(upper_set);
        self.branch.queue.retain(|e| Self::attached(&upper, e));
        self.pending.push(booster);
        self.check_geometry();
    }
}

#[cfg(test)]
mod tests {
    use super::super::recorded;
    use super::*;
    use crate::layout::{SEPARATION_NEVER, SOURCE_NONE, SOURCE_ROCKET};

    fn event(kind: Kind, source: Source, stage: i64) -> Event {
        Event::new(kind, 1.0, source, stage)
    }

    fn altitude(before: f64, after: f64) -> Event {
        let mut e = event(Kind::Altitude, Source::Rocket, -1);
        e.altitudes = Some((before, after));
        e
    }

    #[test]
    fn an_event_is_attached_by_its_source_s_stage() {
        let active = [true, false];
        // No source and the rocket are attached whatever stage they carry.
        assert!(Flight::attached(
            &active,
            &event(Kind::Apogee, Source::None, 7)
        ));
        assert!(Flight::attached(
            &active,
            &event(Kind::Launch, Source::Rocket, -1)
        ));
        // A part's event, only while its stage is active.
        assert!(Flight::attached(
            &active,
            &event(Kind::Burnout, Source::Mount(0), 0)
        ));
        assert!(!Flight::attached(
            &active,
            &event(Kind::Burnout, Source::Mount(1), 1)
        ));
        assert!(!Flight::attached(
            &active,
            &event(Kind::StageSeparation, Source::Stage(1), 1)
        ));
        assert!(Flight::attached(
            &active,
            &event(Kind::RecoveryDeviceDeployment, Source::Device(3), 0)
        ));
        // A stage the activeness does not cover, or a negative one, is not attached.
        assert!(!Flight::attached(
            &active,
            &event(Kind::Burnout, Source::Mount(2), 2)
        ));
        assert!(!Flight::attached(
            &active,
            &event(Kind::Burnout, Source::Stage(0), -1)
        ));
    }

    #[test]
    fn a_recorded_event_s_stage_is_its_source_s() {
        let (sets, options) = recorded("two-stage-high-power-rocket");
        let f = Flight::new(&sets, &options, false, false).expect("a flight");
        let row = |source: u32, index: u32| FlightEventRow {
            source,
            index,
            ..FlightEventRow::default()
        };
        // A mount's event: its motor's stage, which differs between the two stages' motors.
        let motors = f.motors.entries();
        assert!(motors.len() >= 2 && motors[0].stage != motors[1].stage);
        for (i, m) in motors.iter().enumerate() {
            assert_eq!(f.row_stage(&row(SOURCE_MOUNT, i as u32)), Some(m.stage));
        }
        assert_eq!(f.row_stage(&row(SOURCE_STAGE, 1)), Some(1));
        // A device's event: its row in the launch configuration's recovery table; none past the table.
        let recovery = &sets[0].tables.recovery;
        assert!(!recovery.is_empty());
        for (i, r) in recovery.iter().enumerate() {
            assert_eq!(f.row_stage(&row(SOURCE_DEVICE, i as u32)), Some(r.stage));
        }
        assert_eq!(
            f.row_stage(&row(SOURCE_DEVICE, recovery.len() as u32)),
            None
        );
        assert_eq!(f.row_stage(&row(SOURCE_NONE, 0)), None);
        assert_eq!(f.row_stage(&row(SOURCE_ROCKET, 0)), None);
    }

    /// Whether stage 1, configured to separate on `separation` at 100 m, separates on the event.
    fn separates(separation: u32, e: &Event) -> bool {
        let (mut sets, options) = recorded("two-stage-high-power-rocket");
        let stage = &mut sets[0].tables.stages[1];
        stage.separation_event = separation;
        stage.separation_altitude = 100.0;
        let f = Flight::new(&sets, &options, false, false).expect("a flight");
        f.separates(1, e)
    }

    #[test]
    fn a_stage_separates_on_its_configured_event() {
        let own = |kind: Kind| event(kind, Source::Stage(1), 1);
        let other = |kind: Kind| event(kind, Source::Stage(0), 0);
        assert!(separates(
            SEPARATION_LAUNCH,
            &event(Kind::Launch, Source::Rocket, -1)
        ));
        assert!(!separates(SEPARATION_LAUNCH, &own(Kind::Ignition)));
        assert!(separates(SEPARATION_IGNITION, &own(Kind::Ignition)));
        assert!(!separates(SEPARATION_IGNITION, &other(Kind::Ignition)));
        assert!(separates(SEPARATION_BURNOUT, &own(Kind::Burnout)));
        assert!(!separates(SEPARATION_BURNOUT, &other(Kind::Burnout)));
        assert!(separates(SEPARATION_EJECTION, &own(Kind::EjectionCharge)));
        assert!(!separates(
            SEPARATION_EJECTION,
            &other(Kind::EjectionCharge)
        ));
        // The stage above's ignition: its stage number is one less.
        assert!(separates(SEPARATION_UPPER_IGNITION, &other(Kind::Ignition)));
        assert!(!separates(SEPARATION_UPPER_IGNITION, &own(Kind::Ignition)));
        assert!(separates(
            SEPARATION_APOGEE,
            &event(Kind::Apogee, Source::Rocket, -1)
        ));
        // Crossing the altitude in the configured direction, the altitude itself included.
        assert!(separates(
            SEPARATION_ALTITUDE_ASCENDING,
            &altitude(90.0, 110.0)
        ));
        assert!(separates(
            SEPARATION_ALTITUDE_ASCENDING,
            &altitude(100.0, 100.0)
        ));
        assert!(!separates(
            SEPARATION_ALTITUDE_ASCENDING,
            &altitude(110.0, 90.0)
        ));
        assert!(separates(
            SEPARATION_ALTITUDE_DESCENDING,
            &altitude(110.0, 90.0)
        ));
        assert!(!separates(
            SEPARATION_ALTITUDE_DESCENDING,
            &altitude(90.0, 110.0)
        ));
        // A thrust curve's step marker carries no altitudes.
        let marker = event(Kind::Altitude, Source::Mount(0), 1);
        assert!(!separates(SEPARATION_ALTITUDE_ASCENDING, &marker));
        assert!(!separates(SEPARATION_NEVER, &own(Kind::Burnout)));
    }
}
