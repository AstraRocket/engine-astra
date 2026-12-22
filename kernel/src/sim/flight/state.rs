//! The flight's state: `Flight::new` (SimulationStatus' constructor), the branch being flown put in place and its
//! stage set switched, and the kinematics and derivatives the steppers work with.
use super::listeners::Probe;
use super::settings::Settings;
use super::store::Store;
use super::tumble::Tumble;
use super::{
    Flight, GROUND, LANDING, Lap, RK, SEED_RANDOMIZATION, StageSet, Status, Stepper, TUMBLE,
};
use crate::aero::damping::DampingBody;
use crate::aero::{PartDrag, PartForces};
use crate::layout::{
    END_GROUND, RASAERO_MODELS, RULE_DEPLOY, RULE_IGNITE, STATUS_BAD_INDEX, STATUS_BAD_OPTIONS,
};
use crate::sim::environment::AtmosphereModel;
use crate::sim::environment::JavaRandom;
use crate::sim::events::EventQueue;
use crate::sim::expressions::Evaluator;
use crate::sim::motor::MotorSet;
use crate::sim::summary::Summary;
use crate::sim::vector::{Quat, Vec3};
use core::f64::consts::PI;

/// AbstractRKSimulationStepper.RECOMMENDED_MAX_TIME: the warnings' start before the guide is cleared (s).
const RECOMMENDED_MAX_TIME: f64 = 1200.0;

/// The rocket's state where the derivatives are taken: SimulationStatus' time, position, velocity, orientation and
/// rotation, which the RK4 sub-steps vary.
#[derive(Clone, Copy, Debug)]
pub(super) struct Kinematics {
    pub(super) time: f64,
    pub(super) position: Vec3,
    pub(super) velocity: Vec3,
    pub(super) orientation: Quat,
    pub(super) rotation: Vec3,
}

/// One RKParameters: the derivatives at a point.
#[derive(Clone, Copy, Debug)]
pub(super) struct Derivatives {
    pub(super) a: Vec3,
    pub(super) v: Vec3,
    pub(super) ra: Vec3,
    pub(super) rv: Vec3,
}

impl<'a> Flight<'a> {
    /// A flight of the stage sets (the launch configuration's first) under the options buffer; a coast flight when
    /// `coast`; recording only the first branch's summary, not its points, when `summarized`.
    pub fn new(
        sets: &'a [StageSet],
        options: &'a [u8],
        coast: bool,
        summarized: bool,
    ) -> Result<Self, u32> {
        let launch = sets.first().ok_or(STATUS_BAD_INDEX)?;
        let (model, motors) = (&launch.model, &launch.tables);
        let mut settings = Settings::read(options)?;
        // RASAero II's atmosphere is for comparing the rasaeroA aero model with RASAero II, and flies on nothing else.
        if matches!(settings.atmosphere, AtmosphereModel::Rasaero(_))
            && !RASAERO_MODELS.iter().all(|id| model.model_ids.contains(id))
        {
            return Err(STATUS_BAD_OPTIONS);
        }
        let probe = (!settings.rail_probe_speed.is_nan()).then(Probe::new);
        let evaluator = settings
            .expressions
            .take()
            .filter(|_| !coast)
            .map(|p| Evaluator::new(p, settings.time_step, settings.random_seed));
        let expression_count = evaluator.as_ref().map_or(0, Evaluator::count);
        let row_capacity = if summarized { 2 } else { 1024 };
        let rod_angle = settings.rod_angle;
        let rod_dir = settings.rod_direction;
        // SimulationStatus' constructor: the rocket turned to the launch guide, about a fresh FlightConditions' theta.
        let angle = -0.0 - (PI / 2.0 - rod_dir);
        let mut o = Quat::rotation(Vec3::new(0.0, 0.0, angle));
        o = o.multiply_left(Quat::rotation(Vec3::new(0.0, rod_angle, 0.0)));
        o = o.multiply_left(Quat::rotation(Vec3::new(0.0, 0.0, PI / 2.0 - rod_dir)));
        let rod_direction = Vec3::new(
            libm::sin(rod_angle) * libm::cos(PI / 2.0 - rod_dir),
            libm::sin(rod_angle) * libm::sin(PI / 2.0 - rod_dir),
            libm::cos(rod_angle),
        );
        let random = JavaRandom::new(i64::from(settings.random_seed ^ SEED_RANDOMIZATION));
        let curve_points: usize = motors.motors.iter().map(|m| m.point_count as usize).sum();
        let world = settings.site;
        let most_parts = sets.iter().map(|s| s.model.parts.len()).max().unwrap_or(0);
        // The stages and devices the rules take over; a rule naming one the rocket does not have is refused.
        let mut ruled_stages = vec![false; motors.stages.len()];
        let mut ruled_devices = vec![false; motors.recovery.len()];
        for r in &settings.rules {
            let slot = match r.action {
                RULE_IGNITE => ruled_stages.get_mut(r.target as usize),
                RULE_DEPLOY => ruled_devices.get_mut(r.target as usize),
                _ => continue,
            };
            *slot.ok_or(STATUS_BAD_OPTIONS)? = true;
        }
        let rules_fired = vec![false; settings.rules.len()];
        let rules_held = vec![None; settings.rules.len()];
        // AirStart's startSimulation: the rocket placed above the site, moving along its axis.
        let (position, velocity) = match settings.air_start {
            Some((altitude, speed)) => (
                Vec3::new(0.0, 0.0, altitude),
                o.rotate(Vec3::new(0.0, 0.0, speed)),
            ),
            None => (Vec3::ZERO, Vec3::ZERO),
        };
        Ok(Self {
            sets,
            model,
            options,
            coast,
            coast_apogee_time: None,
            summary: summarized.then(Summary::new),
            inexact: false,
            clock_start: f64::NAN,
            motors: MotorSet::new(model, motors),
            recovery: &motors.recovery,
            damping_body: DampingBody::of(&model.header),
            damping_fins: &motors.damping_fins,
            missing_set: false,
            stop_steps: 0,
            roll_rate: 0.0,
            roll: super::rules::RollState::default(),
            ruled_stages,
            ruled_devices,
            settings,
            branch: Status {
                set: 0,
                stage: model.header.top_stage,
                separated: false,
                time: 0.0,
                position,
                velocity,
                orientation: o,
                rotation: Vec3::ZERO,
                world,
                motor_ignited: false,
                liftoff: false,
                rod_cleared: false,
                apogee_reached: false,
                tumbling: false,
                landed: false,
                max_alt: f64::NEG_INFINITY,
                max_alt_time: 0.0,
                max_z_velocity: f64::NEG_INFINITY,
                start_warnings_time: RECOMMENDED_MAX_TIME,
                tumble: Tumble::default(),
                queue: EventQueue::with_capacity(32 + curve_points + 4 * motors.motors.len()),
                time_to_optimum: f64::NAN,
                deployed: Vec::with_capacity(motors.recovery.len()),
                rows: Vec::with_capacity(row_capacity),
                values: Vec::with_capacity(row_capacity * expression_count),
                stored: 0,
                expressions: false,
                events: Vec::with_capacity(32),
                end: END_GROUND,
                abort_cause: 0,
                probe,
                rules_fired,
                rules_held,
            },
            evaluator,
            expression_count,
            reducer: None,
            probe_result: f64::NAN,
            probe_written: false,
            guide_origin: Vec3::ZERO,
            guide_length: f64::NAN,
            lap: Lap {
                previous_time: 0.0,
                origin: Vec3::ZERO,
                origin_velocity: Vec3::ZERO,
                go: true,
            },
            pending: Vec::new(),
            finished: Vec::with_capacity(sets.len()),
            first_optimum: f64::NAN,
            warnings: Vec::new(),
            stepper: Stepper::Flight,
            stores: [Store::new(), Store::new(), Store::new(), Store::new()],
            random,
            rod_direction,
            parts: vec![PartForces::default(); most_parts],
            part_drag: vec![PartDrag::default(); most_parts],
            noses: sets
                .iter()
                .map(|s| (0..s.model.bodies.len()).map(|_| None).collect())
                .collect(),
            nozzle_areas: vec![0.0; most_parts],
        })
    }

    /// The branch's stage set changes: its model, tables and stage activeness, the motors keeping their states.
    pub(super) fn switch_set(&mut self, set: usize) {
        let s = &self.sets[set];
        self.branch.set = set;
        self.model = &s.model;
        self.recovery = &s.tables.recovery;
        self.damping_fins = &s.tables.damping_fins;
        self.damping_body = DampingBody::of(&s.model.header);
        self.motors.switch(&s.model, &s.tables);
    }

    /// The stage set whose active stages are these, if the front end compiled one.
    pub(super) fn set_of(&self, active: &[bool]) -> Option<usize> {
        self.sets.iter().position(|s| {
            s.tables.stages.len() == active.len()
                && s.tables
                    .stages
                    .iter()
                    .zip(active)
                    .all(|(e, &a)| (e.active != 0) == a)
        })
    }

    /// A branch's SimulationStatus becomes the one being flown.
    pub(super) fn put_status(&mut self, s: Status) {
        self.switch_set(s.set);
        self.branch = s;
        // BranchSeries reads a branch it has not read from its first point.
        let evaluating = self.evaluating();
        if let Some(e) = self.evaluator.as_mut() {
            e.restart();
            if evaluating && e.keeps_series() {
                let n = self.expression_count;
                let last = self.branch.rows.len().saturating_sub(1);
                for (i, r) in self.branch.rows[..last].iter().enumerate() {
                    e.feed(r, &self.branch.values[i * n..(i + 1) * n]);
                }
            }
        }
    }

    /// Whether the listener runs in the branch being flown: always, but in a batch flight, whose figures read only the
    /// first branch and which keeps no points to read a later branch's series from.
    pub(super) fn evaluating(&self) -> bool {
        self.evaluator.is_some() && (self.summary.is_none() || self.finished.is_empty())
    }

    /// The DataStore of the stepper moving the rocket.
    pub(super) fn slot(&self) -> usize {
        match self.stepper {
            Stepper::Flight => RK,
            Stepper::Landing => LANDING,
            Stepper::Tumble => TUMBLE,
            Stepper::Ground => GROUND,
        }
    }

    pub(super) fn kinematics(&self) -> Kinematics {
        Kinematics {
            time: self.branch.time,
            position: self.branch.position,
            velocity: self.branch.velocity,
            orientation: self.branch.orientation,
            rotation: self.branch.rotation,
        }
    }

    pub(super) fn mount_stage(&self, motor: usize) -> u32 {
        self.motors.entries()[motor].stage
    }
}
