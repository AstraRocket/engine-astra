//! The flight's state: `Flight::new` (SimulationStatus' constructor), the branch being flown put in place and its
//! stage set switched, and the kinematics and derivatives the steppers work with.
use super::listeners::Probe;
use super::settings::Settings;
use super::store::Store;
use super::tumble::Tumble;
use super::{Flight, GROUND, LANDING, RK, SEED_RANDOMIZATION, StageSet, Status, Stepper, TUMBLE};
use crate::aero::damping::DampingBody;
use crate::aero::{PartDrag, PartForces};
use crate::layout::{END_GROUND, STATUS_BAD_INDEX};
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
        Ok(Self {
            sets,
            set: 0,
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
            settings,
            branch_stage: model.header.top_stage,
            separated: false,
            max_z_velocity: f64::NEG_INFINITY,
            start_warnings_time: RECOMMENDED_MAX_TIME,
            time: 0.0,
            position: Vec3::ZERO,
            velocity: Vec3::ZERO,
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
            evaluator,
            expression_count,
            reducer: None,
            probe,
            probe_result: f64::NAN,
            probe_written: false,
            guide_origin: Vec3::ZERO,
            guide_length: f64::NAN,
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
        self.set = set;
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
        self.branch_stage = s.stage;
        self.separated = s.separated;
        self.time = s.time;
        self.position = s.position;
        self.velocity = s.velocity;
        self.orientation = s.orientation;
        self.rotation = s.rotation;
        self.world = s.world;
        self.motor_ignited = s.motor_ignited;
        self.liftoff = s.liftoff;
        self.rod_cleared = s.rod_cleared;
        self.apogee_reached = s.apogee_reached;
        self.tumbling = s.tumbling;
        self.landed = s.landed;
        self.max_alt = s.max_alt;
        self.max_alt_time = s.max_alt_time;
        self.max_z_velocity = s.max_z_velocity;
        self.start_warnings_time = s.start_warnings_time;
        self.tumble = s.tumble;
        self.queue = s.queue;
        self.time_to_optimum = s.time_to_optimum;
        self.deployed = s.deployed;
        self.rows = s.rows;
        self.values = s.values;
        self.stored = s.stored;
        self.expressions = s.expressions;
        self.events = s.events;
        self.end = s.end;
        self.abort_cause = s.abort_cause;
        self.probe = s.probe;
        // BranchSeries reads a branch it has not read from its first point.
        let evaluating = self.evaluating();
        if let Some(e) = self.evaluator.as_mut() {
            e.restart();
            if evaluating && e.keeps_series() {
                let n = self.expression_count;
                let last = self.rows.len().saturating_sub(1);
                for (i, r) in self.rows[..last].iter().enumerate() {
                    e.feed(r, &self.values[i * n..(i + 1) * n]);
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
            time: self.time,
            position: self.position,
            velocity: self.velocity,
            orientation: self.orientation,
            rotation: self.rotation,
        }
    }

    pub(super) fn mount_stage(&self, motor: usize) -> u32 {
        self.motors.entries()[motor].stage
    }
}
