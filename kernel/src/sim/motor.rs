//! Motors and thrust over a flight: the thrust curve (motor/ThrustCurveMotor), each loaded motor's state
//! (simulation/MotorClusterState and ThrustState), the ignition rules (motor/IgnitionEvent), the motor events
//! BasicEventSimulationEngine.handleEvents queues and handles, the motors' mass at a simulation time
//! (MassCalculator.calculateMotor for a SimulationStatus) and the rocket's (the structure plus the motors, as
//! AbstractRKSimulationStepper.computeAcceleration adds them), the thrust with its air-pressure correction
//! (calculateThrust) and the jet damping coefficient.
//!
//! The front end compiles what is fixed per design (curves, mount placements, stages, the structure) into the model
//! buffer; everything that moves with time is evaluated here.
//!
//! | here                          | OpenRocket                                                        |
//! | ----------------------------- | ----------------------------------------------------------------- |
//! | `Curve`                       | ThrustCurveMotor: getPseudoIndex, getThrust, getTotalMass, getCMx |
//! | `MotorState`                  | MotorClusterState and ThrustState                                 |
//! | `MotorSet::is_activation`     | IgnitionEvent.isActivationEvent                                   |
//! | `MotorSet::for_each_ignition` | handleEvents' ignition check                                      |
//! | `MotorSet::on_*`              | handleEvents' IGNITION, BURNOUT and EJECTION_CHARGE cases         |
//! | `MotorSet::thrust_force`      | AbstractRKSimulationStepper.calculateThrust                       |
//! | `MotorSet::motor_mass`        | MassCalculation.calculateMotors and calculateMountData            |
//! | `MotorSet::rocket_mass`       | calculateStructureMass, then RigidBody.add                        |
//! | `MotorSet::jet_damping`       | AbstractSimulationStepper.computeJetDampingCoefficient            |
//! | `run_timeline`                | the motor events alone, from launch                               |
use super::environment::STANDARD_PRESSURE;
use super::mass::{Coord, RigidBody, add_mass, transform};
use crate::aero::Model;
use crate::aero::math::{jmax, pow2};
use crate::layout::{
    AeroInstance, AeroPart, BodyAero, ButtonAero, DEPLOY_NEVER, DampingFin, FinAero,
    IGNITION_AUTOMATIC, IGNITION_BURNOUT, IGNITION_EJECTION_CHARGE, IGNITION_LAUNCH,
    IGNITION_NEVER, LugAero, MassBody, ModelEntry, ModelHeader, ModelWarning, MotorEntry,
    MotorPlacement, NO_PART, NO_STAGE, RecoveryEntry, SEPARATION_NEVER, StageEntry, THRUST_ARMED,
    THRUST_DELAYING, THRUST_SPENT, THRUST_THRUSTING, TubeFinAero,
};
use core::cmp::Ordering;
use core::f64::consts::PI;
use core::mem::size_of;

/// ThrustCurveMotor's snap: a pseudo index this close to a sample is the sample.
const SNAP: f64 = 0.0001;

/// AbstractSimulationStepper.MASS_RATE_TIME_DELTA: the half-width of the mass curve's central difference (s).
const MASS_RATE_TIME_DELTA: f64 = 1.0e-4;

/// The flight tables of a model buffer, which follow the aero tables and the pool: the motors, the structure, the
/// recovery devices and the fin sets the pitch damping reads.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MotorModel {
    pub stages: Vec<StageEntry>,
    pub motors: Vec<MotorEntry>,
    pub placements: Vec<MotorPlacement>,
    pub mass_bodies: Vec<MassBody>,
    pub recovery: Vec<RecoveryEntry>,
    pub damping_fins: Vec<DampingFin>,
    pub warnings: Vec<ModelWarning>,
    /// The byte offset where the model ends, where a flight buffer's next stage set begins.
    pub end: usize,
}

/// The byte offset where the aero tables and the pool end.
fn aero_end(h: &ModelHeader) -> Option<usize> {
    let tables = [
        (h.model_count, size_of::<ModelEntry>()),
        (h.part_count, size_of::<AeroPart>()),
        (h.instance_count, size_of::<AeroInstance>()),
        (h.body_count, size_of::<BodyAero>()),
        (h.fin_count, size_of::<FinAero>()),
        (h.tube_fin_count, size_of::<TubeFinAero>()),
        (h.lug_count, size_of::<LugAero>()),
        (h.button_count, size_of::<ButtonAero>()),
        (h.pool_count, size_of::<f64>()),
    ];
    tables
        .iter()
        .try_fold(size_of::<ModelHeader>(), |at, &(count, size)| {
            at.checked_add((count as usize).checked_mul(size)?)
        })
}

impl MotorModel {
    /// The motor tables; None when the buffer is too short for the header's counts.
    pub fn read(header: &ModelHeader, bytes: &[u8]) -> Option<Self> {
        let mut at = aero_end(header)?;
        let stages = crate::aero::read_table(bytes, &mut at, header.stage_entry_count)?;
        let motors = crate::aero::read_table(bytes, &mut at, header.motor_count)?;
        let placements = crate::aero::read_table(bytes, &mut at, header.placement_count)?;
        let mass_bodies = crate::aero::read_table(bytes, &mut at, header.mass_body_count)?;
        let recovery = crate::aero::read_table(bytes, &mut at, header.recovery_count)?;
        let damping_fins = crate::aero::read_table(bytes, &mut at, header.damping_fin_count)?;
        let warnings = crate::aero::read_table(bytes, &mut at, header.warning_count)?;
        Some(Self {
            stages,
            motors,
            placements,
            mass_bodies,
            recovery,
            damping_fins,
            warnings,
            end: at,
        })
    }

    /// Every index a motor follows exists, and a model with motors carries its structure.
    pub fn valid(&self, model: &Model) -> bool {
        let pool = model.pool.len();
        let span = |offset: u32, count: usize| (offset as usize).saturating_add(count) <= pool;
        let stages = self.stages.len();
        let stages_ok = self
            .stages
            .iter()
            .all(|s| s.upper == NO_STAGE || (s.upper as usize) < stages);
        let motors_ok = self.motors.iter().all(|m| {
            let n = m.point_count as usize;
            n >= 2
                && span(m.curve_offset, n.saturating_mul(4))
                && span(m.radial_offset, m.instance_count as usize)
                && span(m.nozzle_offset, m.nozzle_count as usize)
                && (m.placement_offset as usize).saturating_add(m.placement_count as usize)
                    <= self.placements.len()
                && (m.stage as usize) < stages
                && m.ignition_event <= IGNITION_NEVER
                && (m.assembly == NO_PART || (m.assembly as usize) < model.parts.len())
        });
        let separations_ok = self
            .stages
            .iter()
            .all(|s| s.separation_event <= SEPARATION_NEVER);
        let parts = model.parts.len();
        let recovery_ok = self.recovery.iter().all(|r| {
            r.deploy_event <= DEPLOY_NEVER
                && (r.assembly as usize) < parts
                && (r.stage as usize) < stages
        });
        let bodies_ok = model.bodies.iter().all(|b| (b.assembly as usize) < parts);
        stages_ok
            && separations_ok
            && motors_ok
            && recovery_ok
            && bodies_ok
            && (self.motors.is_empty() || !self.mass_bodies.is_empty())
    }
}

/// A ThrustCurveMotor's samples: time, thrust, and the CG points (x from the motor's front, and mass).
#[derive(Clone, Copy, Debug)]
pub struct Curve<'a> {
    time: &'a [f64],
    thrust: &'a [f64],
    cg_x: &'a [f64],
    mass: &'a [f64],
}

impl<'a> Curve<'a> {
    pub fn new(time: &'a [f64], thrust: &'a [f64], cg_x: &'a [f64], mass: &'a [f64]) -> Self {
        Self {
            time,
            thrust,
            cg_x,
            mass,
        }
    }

    /// A motor's curve out of the pool.
    pub fn of(pool: &'a [f64], m: &MotorEntry) -> Self {
        let n = m.point_count as usize;
        let at = m.curve_offset as usize;
        Self::new(
            &pool[at..at + n],
            &pool[at + n..at + 2 * n],
            &pool[at + 2 * n..at + 3 * n],
            &pool[at + 3 * n..at + 4 * n],
        )
    }

    pub fn time_points(&self) -> &'a [f64] {
        self.time
    }

    fn cg(&self, i: usize) -> Coord {
        Coord::new(self.cg_x[i], 0.0, 0.0, self.mass[i])
    }

    /// getPseudoIndex: the sample at or before the time, plus the fraction to the next; NaN before ignition.
    pub fn pseudo_index(&self, motor_time: f64) -> f64 {
        if self.time.is_empty() || 0.0 > motor_time {
            return f64::NAN;
        }
        let lower = self.index(motor_time);
        lower as f64 + self.index_fraction(motor_time, lower)
    }

    fn index(&self, motor_time: f64) -> usize {
        let mut lower = 0;
        let mut upper = 0;
        while upper < self.time.len() && motor_time >= self.time[upper] {
            lower = upper;
            upper += 1;
        }
        lower
    }

    fn index_fraction(&self, motor_time: f64, index: usize) -> f64 {
        let upper = index + 1;
        if upper == self.time.len() {
            return 0.0;
        }
        let lower_time = self.time[index];
        let upper_time = self.time[upper];
        let time_fraction = motor_time - lower_time;
        let index_fraction = time_fraction / (upper_time - lower_time);
        if SNAP > index_fraction {
            0.0
        } else if (1.0 - SNAP) < index_fraction {
            1.0
        } else {
            index_fraction
        }
    }

    /// Java's `(int)` of a pseudo index: truncation, and 0 for NaN.
    fn truncate(pseudo_index: f64) -> usize {
        pseudo_index as usize
    }

    /// interpolateAtIndex.
    fn interpolate_at_index(values: &[f64], pseudo_index: f64) -> f64 {
        let lower_index = Self::truncate(pseudo_index);
        let upper_index = lower_index + 1;
        let lower_frac = pseudo_index - lower_index as f64;
        let upper_frac = 1.0 - lower_frac;
        if SNAP > lower_frac {
            return values[lower_index];
        } else if SNAP > upper_frac {
            return values[upper_index];
        }
        let lower_value = values[lower_index];
        let upper_value = values[upper_index];
        lower_value * upper_frac + upper_value * lower_frac
    }

    /// interpolateCenterOfMassAtIndex.
    fn center_of_mass_at_index(&self, pseudo_index: f64) -> Coord {
        let upper_frac = pseudo_index % 1.0;
        let lower_frac = 1.0 - upper_frac;
        let lower_index = Self::truncate(pseudo_index);
        let upper_index = lower_index + 1;
        if SNAP > (1.0 - lower_frac) {
            return self.cg(Self::truncate(pseudo_index));
        } else if SNAP > upper_frac {
            return self.cg(upper_index);
        }
        let lower_value = self.cg(lower_index).multiply(lower_frac);
        let upper_value = self.cg(upper_index).multiply(upper_frac);
        lower_value.plus(upper_value)
    }

    /// getThrust (N).
    pub fn thrust(&self, motor_time: f64) -> f64 {
        Self::interpolate_at_index(self.thrust, self.pseudo_index(motor_time))
    }

    /// getTotalMass (kg).
    pub fn total_mass(&self, motor_time: f64) -> f64 {
        self.center_of_mass_at_index(self.pseudo_index(motor_time))
            .w
    }

    /// getCMx (m from the motor's front).
    pub fn cm_x(&self, motor_time: f64) -> f64 {
        self.center_of_mass_at_index(self.pseudo_index(motor_time))
            .x
    }

    /// getBurnTime: the curve's last time, which schedules the burnout.
    pub fn burn_time(&self) -> f64 {
        self.time[self.time.len() - 1]
    }
}

/// ThrustState.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThrustState {
    Armed,
    Thrusting,
    Delaying,
    Spent,
}

impl ThrustState {
    /// The layout's THRUST_* code.
    pub fn code(self) -> u32 {
        match self {
            ThrustState::Armed => THRUST_ARMED,
            ThrustState::Thrusting => THRUST_THRUSTING,
            ThrustState::Delaying => THRUST_DELAYING,
            ThrustState::Spent => THRUST_SPENT,
        }
    }
}

/// MotorClusterState's state: the event times and the ThrustState.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotorState {
    pub ignition_time: f64,
    pub cutoff_time: f64,
    pub ejection_time: f64,
    pub state: ThrustState,
}

impl Default for MotorState {
    fn default() -> Self {
        Self::new()
    }
}

impl MotorState {
    /// The constructor's reset: every event in the future, armed.
    pub fn new() -> Self {
        Self {
            ignition_time: f64::INFINITY,
            cutoff_time: f64::INFINITY,
            ejection_time: f64::INFINITY,
            state: ThrustState::Armed,
        }
    }

    pub fn ignite(&mut self, time: f64) {
        if self.state == ThrustState::Armed {
            self.ignition_time = time;
            self.state = ThrustState::Thrusting;
        }
    }

    /// burnOut: a plugged motor is spent at once.
    pub fn burn_out(&mut self, time: f64, has_ejection_charge: bool) {
        if self.state == ThrustState::Thrusting {
            self.cutoff_time = time;
            self.state = ThrustState::Delaying;
        }
        if !has_ejection_charge {
            self.state = ThrustState::Spent;
        }
    }

    pub fn expend(&mut self, time: f64) {
        if self.state == ThrustState::Delaying {
            self.ejection_time = time;
            self.state = ThrustState::Spent;
        }
    }

    /// getMotorTime: the time since ignition, 0 before it.
    pub fn motor_time(&self, simulation_time: f64) -> f64 {
        jmax(simulation_time - self.ignition_time, 0.0)
    }

    pub fn is_thrusting(&self) -> bool {
        self.state == ThrustState::Thrusting
    }
}

/// FlightEvent.Type, the events that touch motors, with their ordinals (the event queue's last tie-break).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EventType {
    Launch,
    Ignition,
    Burnout,
    EjectionCharge,
    /// Any event no ignition rule reads.
    Other,
}

impl EventType {
    fn ordinal(self) -> u32 {
        match self {
            EventType::Launch => 0,
            EventType::Ignition => 1,
            EventType::Burnout => 4,
            EventType::EjectionCharge => 5,
            EventType::Other => u32::MAX,
        }
    }
}

/// What an ignition rule reads of an event: its type and its source's stage (`NO_STAGE` for the rocket).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Trigger {
    pub kind: EventType,
    pub source_stage: u32,
}

/// Every loaded motor of a model and its state over a flight, with the stage activeness the flight is in.
pub struct MotorSet<'a> {
    pool: &'a [f64],
    model: &'a MotorModel,
    pub states: Vec<MotorState>,
    /// FlightConfiguration.isStageActive, by stage number.
    pub active: Vec<bool>,
    pub structure: RigidBody,
    /// The cluster bodies of the last motor_mass, kept so the step loop allocates nothing.
    bodies: Vec<RigidBody>,
}

impl<'a> MotorSet<'a> {
    /// Every motor armed, in the launch configuration.
    pub fn new(aero: &'a Model, model: &'a MotorModel) -> Self {
        Self {
            pool: &aero.pool,
            model,
            states: vec![MotorState::new(); model.motors.len()],
            active: model.stages.iter().map(|s| s.active != 0).collect(),
            structure: model
                .mass_bodies
                .first()
                .map_or(RigidBody::EMPTY, RigidBody::from_layout),
            bodies: Vec::with_capacity(model.placements.len()),
        }
    }

    /// Another stage set of the same rocket, the motors keeping their states (SimulationStatus shares its
    /// MotorClusterState objects with every branch copied from it): that set's stage activeness and structure.
    pub fn switch(&mut self, aero: &'a Model, model: &'a MotorModel) {
        self.pool = &aero.pool;
        self.model = model;
        self.active = model.stages.iter().map(|s| s.active != 0).collect();
        self.structure = model
            .mass_bodies
            .first()
            .map_or(RigidBody::EMPTY, RigidBody::from_layout);
        let more = model
            .placements
            .len()
            .saturating_sub(self.bodies.capacity());
        self.bodies.reserve(more);
    }

    pub fn entries(&self) -> &'a [MotorEntry] {
        &self.model.motors
    }

    /// Every stage by stage number, as the current stage set compiled it.
    pub fn stages(&self) -> &'a [StageEntry] {
        &self.model.stages
    }

    pub fn curve(&self, motor: usize) -> Curve<'a> {
        Curve::of(self.pool, &self.model.motors[motor])
    }

    /// SimulationStatus.getActiveMotors: the mount's stage is active.
    /// Whether any motor of the flight is thrusting, active or not (SimulationStatus.getMotors).
    pub fn any_thrusting(&self) -> bool {
        self.states.iter().any(|s| s.is_thrusting())
    }

    pub fn is_active(&self, motor: usize) -> bool {
        self.active[self.model.motors[motor].stage as usize]
    }

    /// isLaunchStage: a core stage when it is the last active one (AxialStage, Rocket.getBottomCoreStage), a
    /// parallel stage whenever it is active (ParallelStage).
    fn is_launch_stage(&self, stage: u32) -> bool {
        if self.model.stages[stage as usize].core == 0 {
            return self.active[stage as usize];
        }
        let bottom = (0..self.model.stages.len())
            .rev()
            .find(|&i| self.model.stages[i].core != 0 && self.active[i]);
        bottom == Some(stage as usize)
    }

    /// The upper stage of an event's source; none for the rocket or a stage with none above it.
    fn upper(&self, stage: u32) -> u32 {
        if stage == NO_STAGE {
            return NO_STAGE;
        }
        self.model.stages[stage as usize].upper
    }

    /// IgnitionEvent.isActivationEvent for a motor's ignition setting.
    pub fn is_activation(&self, motor: usize, ev: Trigger) -> bool {
        let m = &self.model.motors[motor];
        let launch = || ev.kind == EventType::Launch;
        let from_below = |kind: EventType| {
            ev.kind == kind && {
                let parent = self.upper(ev.source_stage);
                parent != NO_STAGE && parent == m.stage
            }
        };
        match m.ignition_event {
            IGNITION_AUTOMATIC => {
                if self.is_launch_stage(m.stage) {
                    launch()
                } else {
                    from_below(EventType::EjectionCharge)
                }
            }
            IGNITION_LAUNCH => launch(),
            IGNITION_EJECTION_CHARGE => from_below(EventType::EjectionCharge),
            IGNITION_BURNOUT => from_below(EventType::Burnout),
            _ => false,
        }
    }

    /// handleEvents' ignition check: each active motor this event ignites, in order, and when its IGNITION event
    /// falls (the simulation time plus the motor's ignition delay).
    pub fn for_each_ignition(
        &self,
        ev: Trigger,
        simulation_time: f64,
        mut f: impl FnMut(usize, f64),
    ) {
        for i in 0..self.model.motors.len() {
            if self.is_active(i) && self.is_activation(i, ev) {
                f(i, simulation_time + self.model.motors[i].ignition_delay);
            }
        }
    }

    /// The IGNITION case: None when the motor already lit before this time (the event is ignored), otherwise the
    /// time its BURNOUT falls. A handled event marks the flight's motors ignited.
    pub fn on_ignition(
        &mut self,
        motor: usize,
        event_time: f64,
        simulation_time: f64,
    ) -> Option<f64> {
        if self.states[motor].ignition_time < simulation_time {
            return None;
        }
        self.states[motor].ignite(event_time);
        Some(simulation_time + self.curve(motor).burn_time())
    }

    /// The BURNOUT case: the time its EJECTION_CHARGE falls, none for a plugged motor.
    pub fn on_burnout(
        &mut self,
        motor: usize,
        event_time: f64,
        simulation_time: f64,
    ) -> Option<f64> {
        let delay = self.model.motors[motor].ejection_delay;
        let has_charge = has_ejection_charge(delay);
        self.states[motor].burn_out(event_time, has_charge);
        has_charge.then_some(simulation_time + delay)
    }

    /// The EJECTION_CHARGE case.
    pub fn on_ejection(&mut self, motor: usize, event_time: f64) {
        self.states[motor].expend(event_time);
    }

    /// MotorClusterState.getThrust: every copy of the motor while it burns.
    pub fn motor_thrust(&self, motor: usize, simulation_time: f64) -> f64 {
        let s = &self.states[motor];
        if s.is_thrusting() {
            let motor_time = s.motor_time(simulation_time);
            self.model.motors[motor].motor_count as f64 * self.curve(motor).thrust(motor_time)
        } else {
            0.0
        }
    }

    /// The active motors' thrust, before any pressure correction.
    pub fn thrust(&self, simulation_time: f64) -> f64 {
        let mut thrust = 0.0;
        for i in 0..self.model.motors.len() {
            if self.is_active(i) {
                thrust += self.motor_thrust(i, simulation_time);
            }
        }
        thrust
    }

    fn has_thrusting_nozzle(&self, motor: usize) -> bool {
        self.is_active(motor)
            && self.states[motor].is_thrusting()
            && !(self.model.motors[motor].nozzle_exit_diameter <= 0.0)
    }

    fn nozzle_area(&self, motor: usize) -> f64 {
        let m = &self.model.motors[motor];
        m.motor_count as f64 * PI * pow2(m.nozzle_exit_diameter / 2.0)
    }

    /// setThrustingNozzleExitAreas then getThrustingNozzleExitArea: each thrusting motor's exit area, summed per
    /// stage or pod set in motor order, then over the assemblies in the order their first motor comes. OpenRocket
    /// sums the assemblies in its HashMap's order, keyed by random ids; with two or fewer the order cannot matter.
    pub fn nozzle_exit_area(&self) -> f64 {
        let motors = &self.model.motors;
        let mut total = 0.0;
        for i in 0..motors.len() {
            if !self.has_thrusting_nozzle(i)
                || (0..i).any(|j| {
                    self.has_thrusting_nozzle(j) && motors[j].assembly == motors[i].assembly
                })
            {
                continue;
            }
            let mut area = self.nozzle_area(i);
            for j in i + 1..motors.len() {
                if self.has_thrusting_nozzle(j) && motors[j].assembly == motors[i].assembly {
                    area += self.nozzle_area(j);
                }
            }
            if area > 0.0 {
                total += area;
            }
        }
        total
    }

    /// One assembly's entry in setThrustingNozzleExitAreas' map: its thrusting motors' exit areas summed in motor
    /// order, or 0 when the map would leave it out.
    pub fn assembly_nozzle_area(&self, assembly: u32) -> f64 {
        let mut area = 0.0;
        let mut any = false;
        for i in 0..self.model.motors.len() {
            if self.has_thrusting_nozzle(i) && self.model.motors[i].assembly == assembly {
                area = if any {
                    area + self.nozzle_area(i)
                } else {
                    self.nozzle_area(i)
                };
                any = true;
            }
        }
        if area > 0.0 { area } else { 0.0 }
    }

    /// calculateThrust without listeners: the thrust, and the correction for the air pressure (Pa) at the nozzle
    /// exits that the thrust includes, (thrust, correction).
    pub fn thrust_force(&self, simulation_time: f64, pressure: f64) -> (f64, f64) {
        let mut thrust = self.thrust(simulation_time);
        let mut correction = 0.0;
        if thrust > 0.0 {
            let area = self.nozzle_exit_area();
            if area > 0.0 {
                correction = area * (STANDARD_PRESSURE - pressure);
                thrust += correction;
            }
        }
        (thrust, correction)
    }

    /// One motor's mass and CG from its front at a simulation time (calculateMountData for MOTOR, casing and
    /// propellant).
    pub fn each_mass(&self, motor: usize, simulation_time: f64) -> (f64, f64) {
        let motor_time = self.states[motor].motor_time(simulation_time);
        let curve = self.curve(motor);
        (curve.total_mass(motor_time), curve.cm_x(motor_time))
    }

    /// calculateMountData's cluster: its CG in the mount's parent frame, and its roll and pitch inertia about it.
    fn cluster(&self, motor: usize, simulation_time: f64) -> (Coord, f64, f64) {
        let m = &self.model.motors[motor];
        let (each_mass, each_cm_x) = self.each_mass(motor, simulation_time);
        let instance_count = m.instance_count as f64;
        let local = Coord::new(
            m.mount_x + m.motor_x + each_cm_x,
            0.0,
            0.0,
            each_mass * instance_count,
        );
        let base_ir = m.unit_rotational_inertia * instance_count * each_mass;
        let it = m.unit_longitudinal_inertia * instance_count * each_mass;
        // PATCH(offaxis-roll-inertia): every copy adds its distance from the parent's axis.
        let at = m.radial_offset as usize;
        let mut ir = base_ir;
        for r2 in &self.pool[at..at + m.instance_count as usize] {
            ir += each_mass * r2;
        }
        (local, ir, it)
    }

    /// Each placement's cluster CG at a time, in the rocket's frame, in motor then placement order.
    pub fn for_each_cluster(&self, simulation_time: f64, mut f: impl FnMut(usize, Coord)) {
        for (i, m) in self.model.motors.iter().enumerate() {
            let (local, _, _) = self.cluster(i, simulation_time);
            let from = m.placement_offset as usize;
            for (k, p) in self.model.placements[from..from + m.placement_count as usize]
                .iter()
                .enumerate()
            {
                f(from + k, transform(p, local));
            }
        }
    }

    /// MassCalculator.calculateMotor(status): every active motor's clusters, one per parent copy, merged in order,
    /// then each cluster's inertia moved to the joint CG and summed (calculateMomentOfInertia).
    pub fn motor_mass(&mut self, simulation_time: f64) -> RigidBody {
        self.bodies.clear();
        let mut cm = Coord::ZERO;
        for i in 0..self.model.motors.len() {
            if !self.is_active(i) {
                continue;
            }
            let m = &self.model.motors[i];
            let (local, ir, it) = self.cluster(i, simulation_time);
            let from = m.placement_offset as usize;
            for p in &self.model.placements[from..from + m.placement_count as usize] {
                let cluster_cm = transform(p, local);
                cm = add_mass(cm, cluster_cm);
                self.bodies.push(RigidBody {
                    cm: cluster_cm,
                    ixx: ir,
                    iyy: it,
                    izz: it,
                });
            }
        }
        let mut ir = 0.0;
        let mut it = 0.0;
        for body in &self.bodies {
            let global = body.rebase(cm);
            ir += global.ixx;
            it += global.iyy;
        }
        RigidBody {
            cm,
            ixx: ir,
            iyy: it,
            izz: it,
        }
    }

    /// computeAcceleration's mass: the structure plus the motors, (rocket, motors).
    pub fn rocket_mass(&mut self, simulation_time: f64) -> (RigidBody, RigidBody) {
        let motors = self.motor_mass(simulation_time);
        (self.structure.add(&motors), motors)
    }

    /// computeJetDampingCoefficient: each burning motor's mass flow times its nozzles' squared distance from the CG.
    pub fn jet_damping(&self, simulation_time: f64, cg_x: f64) -> f64 {
        let mut coefficient = 0.0;
        for (i, m) in self.model.motors.iter().enumerate() {
            if !self.is_active(i) || !self.states[i].is_thrusting() {
                continue;
            }
            let rate =
                mass_expulsion_rate(&self.curve(i), self.states[i].motor_time(simulation_time));
            if !(rate > 0.0) {
                continue;
            }
            let at = m.nozzle_offset as usize;
            for nozzle_x in &self.pool[at..at + m.nozzle_count as usize] {
                coefficient += rate * pow2(nozzle_x - cg_x);
            }
        }
        coefficient
    }
}

/// MotorClusterState.hasEjectionCharge: a plugged motor's delay is Motor.PLUGGED_DELAY, positive infinity.
pub fn has_ejection_charge(delay: f64) -> bool {
    delay != f64::INFINITY
}

/// computeMassExpulsionRate: the mass curve's central difference, clamped to the start of the burn.
pub fn mass_expulsion_rate(curve: &Curve, motor_time: f64) -> f64 {
    let t0 = jmax(motor_time - MASS_RATE_TIME_DELTA, 0.0);
    let t1 = motor_time + MASS_RATE_TIME_DELTA;
    (curve.total_mass(t0) - curve.total_mass(t1)) / (t1 - t0)
}

/// A queued motor event.
#[derive(Clone, Copy, Debug)]
struct Queued {
    time: f64,
    kind: EventType,
    /// The source's stage number, NO_STAGE for the rocket.
    stage: u32,
    motor: usize,
    seq: u64,
}

/// FlightEvent.compareTo: time, then the bigger stage number, then the type; queue order last.
fn event_order(a: &Queued, b: &Queued) -> Ordering {
    let stage = |q: &Queued| {
        if q.stage == NO_STAGE {
            -1
        } else {
            i64::from(q.stage)
        }
    };
    a.time
        .partial_cmp(&b.time)
        .unwrap_or(Ordering::Equal)
        .then(stage(b).cmp(&stage(a)))
        .then(a.kind.ordinal().cmp(&b.kind.ordinal()))
        .then(a.seq.cmp(&b.seq))
}

/// A bound on the motor events one timeline handles; every chain of them moves forward in time or ends.
const MAX_EVENTS: usize = 100_000;

/// The motor events alone, from LAUNCH at 0 with lift-off assumed, handled in queue order up to and including
/// `until` (s). Until a motor lights the simulation time jumps to each event, as nextEvent does; after that the
/// integrator's step is assumed to land on each event's time. Returns the simulation time reached.
pub fn run_timeline(set: &mut MotorSet, until: f64) -> f64 {
    let mut queue: Vec<Queued> = vec![Queued {
        time: 0.0,
        kind: EventType::Launch,
        stage: NO_STAGE,
        motor: usize::MAX,
        seq: 0,
    }];
    let mut seq = 1;
    let mut simulation_time = 0.0;
    let mut ignited = false;
    for _ in 0..MAX_EVENTS {
        let Some((k, _)) = queue
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| event_order(a, b))
        else {
            break;
        };
        let ev = queue[k];
        if ev.time > until {
            break;
        }
        if !ignited && ev.time > simulation_time {
            simulation_time = ev.time;
        }
        if ev.time > simulation_time {
            simulation_time = ev.time;
        }
        queue.swap_remove(k);
        let trigger = Trigger {
            kind: ev.kind,
            source_stage: ev.stage,
        };
        set.for_each_ignition(trigger, simulation_time, |motor, time| {
            queue.push(Queued {
                time,
                kind: EventType::Ignition,
                stage: set.entries()[motor].stage,
                motor,
                seq,
            });
            seq += 1;
        });
        let entries = set.entries();
        let stage = |m: usize| entries[m].stage;
        match ev.kind {
            EventType::Ignition => {
                if let Some(burnout) = set.on_ignition(ev.motor, ev.time, simulation_time) {
                    ignited = true;
                    queue.push(Queued {
                        time: burnout,
                        kind: EventType::Burnout,
                        stage: stage(ev.motor),
                        motor: ev.motor,
                        seq,
                    });
                    seq += 1;
                }
            }
            EventType::Burnout => {
                if let Some(ejection) = set.on_burnout(ev.motor, ev.time, simulation_time) {
                    queue.push(Queued {
                        time: ejection,
                        kind: EventType::EjectionCharge,
                        stage: stage(ev.motor),
                        motor: ev.motor,
                        seq,
                    });
                    seq += 1;
                }
            }
            EventType::EjectionCharge => set.on_ejection(ev.motor, ev.time),
            EventType::Launch | EventType::Other => {}
        }
    }
    simulation_time
}

#[cfg(test)]
mod tests {
    use super::*;

    const TIMES: [f64; 4] = [0.0, 0.1, 0.5, 1.0];
    const THRUSTS: [f64; 4] = [0.0, 20.0, 10.0, 0.0];
    const CG: [f64; 4] = [0.05, 0.05, 0.06, 0.07];
    const MASSES: [f64; 4] = [0.08, 0.075, 0.05, 0.04];

    fn curve() -> Curve<'static> {
        Curve::new(&TIMES, &THRUSTS, &CG, &MASSES)
    }

    #[test]
    fn the_pseudo_index_snaps_to_samples_and_is_nan_before_ignition() {
        let c = curve();
        assert_eq!(c.pseudo_index(0.0), 0.0);
        assert_eq!(c.pseudo_index(0.3), 1.0 + (0.3 - 0.1) / (0.5 - 0.1));
        // Within a ten-thousandth of the interval of a sample, the sample itself.
        assert_eq!(c.pseudo_index(0.1 + 0.4 * 0.00005), 1.0);
        assert_eq!(c.pseudo_index(0.5 - 0.4 * 0.00005), 2.0);
        // At and past the end, the last sample.
        assert_eq!(c.pseudo_index(1.0), 3.0);
        assert_eq!(c.pseudo_index(7.0), 3.0);
        assert_eq!(c.pseudo_index(f64::MAX), 3.0);
        assert!(c.pseudo_index(-1e-12).is_nan());
        assert!(c.thrust(-1.0).is_nan());
        assert!(c.total_mass(-1.0).is_nan());
    }

    #[test]
    fn thrust_interpolates_as_interpolate_at_index_does() {
        let c = curve();
        assert_eq!(c.thrust(0.0), 0.0);
        assert_eq!(c.thrust(0.1), 20.0);
        let p: f64 = 1.0 + (0.3 - 0.1) / (0.5 - 0.1);
        let lower_frac = p - 1.0;
        assert_eq!(c.thrust(0.3), 20.0 * (1.0 - lower_frac) + 10.0 * lower_frac);
        assert_eq!(c.thrust(0.05), 0.0 * 0.5 + 20.0 * (0.05 / 0.1));
        assert_eq!(c.thrust(2.0), 0.0);
    }

    #[test]
    fn mass_and_cg_interpolate_through_coordinates() {
        let c = curve();
        assert_eq!(c.total_mass(0.0), 0.08);
        assert_eq!(c.total_mass(5.0), 0.04);
        assert_eq!(c.cm_x(5.0), 0.07);
        // interpolateCenterOfMassAtIndex: the fraction from `% 1`, each point scaled and the two added.
        let p: f64 = 2.0 + (0.75 - 0.5) / (1.0 - 0.5);
        let upper = p % 1.0;
        let lower = 1.0 - upper;
        assert_eq!(c.total_mass(0.75), 0.05 * lower + 0.04 * upper);
        assert_eq!(c.cm_x(0.75), 0.06 * lower + 0.07 * upper);
        assert_eq!(c.burn_time(), 1.0);
    }

    #[test]
    fn the_state_machine_follows_thrust_state() {
        let mut s = MotorState::new();
        assert_eq!(s.motor_time(3.0), 0.0);
        s.burn_out(1.0, true);
        assert_eq!(s.state, ThrustState::Armed);
        s.ignite(0.5);
        s.ignite(0.7);
        assert_eq!((s.state, s.ignition_time), (ThrustState::Thrusting, 0.5));
        assert_eq!(s.motor_time(0.25), 0.0);
        assert_eq!(s.motor_time(1.5), 1.0);
        s.expend(1.0);
        assert_eq!(s.state, ThrustState::Thrusting);
        s.burn_out(1.5, true);
        assert_eq!((s.state, s.cutoff_time), (ThrustState::Delaying, 1.5));
        s.expend(4.5);
        assert_eq!((s.state, s.ejection_time), (ThrustState::Spent, 4.5));
        let mut plugged = MotorState::new();
        plugged.ignite(0.0);
        plugged.burn_out(1.0, false);
        assert_eq!(plugged.state, ThrustState::Spent);
        assert!(has_ejection_charge(1e9) && !has_ejection_charge(f64::INFINITY));
    }

    #[test]
    fn the_mass_flow_is_a_central_difference_clamped_at_ignition() {
        let c = curve();
        let at =
            |t: f64| (c.total_mass(t - 1e-4) - c.total_mass(t + 1e-4)) / ((t + 1e-4) - (t - 1e-4));
        assert_eq!(mass_expulsion_rate(&c, 0.3), at(0.3));
        assert_eq!(
            mass_expulsion_rate(&c, 0.0),
            (c.total_mass(0.0) - c.total_mass(1e-4)) / 1e-4
        );
    }

    /// Three stages: a sustainer (0) above a middle stage (1) above a booster (2), and a pair of boosters (3) on the
    /// middle stage's tube. Motor 0 in the booster, motor 1 in the middle stage, motor 2 in the sustainer, motor 3
    /// on the parallel boosters.
    struct Fixture {
        aero: Model,
        motors: MotorModel,
    }

    fn fixture(events: [u32; 4], delays: [f64; 4], ejection: [f64; 4]) -> Fixture {
        let mut pool = Vec::new();
        let mut entries = Vec::new();
        let stages = [2, 1, 0, 3];
        for i in 0..4 {
            let curve_offset = pool.len() as u32;
            pool.extend_from_slice(&TIMES);
            pool.extend_from_slice(&THRUSTS);
            pool.extend_from_slice(&CG);
            pool.extend_from_slice(&MASSES);
            let radial_offset = pool.len() as u32;
            pool.push(0.0);
            let count = if i == 3 { 2 } else { 1 };
            let nozzle_offset = pool.len() as u32;
            pool.extend(core::iter::repeat_n(1.0 + i as f64 * 0.2, count));
            entries.push(MotorEntry {
                point_count: 4,
                curve_offset,
                ignition_event: events[i],
                stage: stages[i],
                motor_count: count as u32,
                instance_count: 1,
                radial_offset,
                placement_offset: i as u32,
                placement_count: if i == 3 { 2 } else { 1 },
                nozzle_offset,
                nozzle_count: count as u32,
                ignition_delay: delays[i],
                ejection_delay: ejection[i],
                mount_x: 0.2 * i as f64,
                motor_x: 0.1,
                unit_rotational_inertia: 0.0001,
                unit_longitudinal_inertia: 0.001,
                ..MotorEntry::default()
            });
        }
        let ident = MotorPlacement {
            r00: 1.0,
            r11: 1.0,
            r22: 1.0,
            ..MotorPlacement::default()
        };
        let mut placements = vec![ident; 5];
        placements[3].ty = 0.03;
        placements[4].ty = -0.03;
        let stage = |core: u32, upper: u32| StageEntry {
            core,
            active: 1,
            upper,
            ..StageEntry::default()
        };
        Fixture {
            aero: Model {
                header: ModelHeader::default(),
                models: crate::aero::models::ModelSet::default(),
                model_ids: vec![],
                parts: vec![AeroPart::default()],
                instances: vec![],
                bodies: vec![],
                fins: vec![],
                tube_fins: vec![],
                lugs: vec![],
                buttons: vec![],
                pool,
            },
            motors: MotorModel {
                stages: vec![stage(1, NO_STAGE), stage(1, 0), stage(1, 1), stage(0, 1)],
                motors: entries,
                placements,
                mass_bodies: vec![MassBody {
                    x: 0.4,
                    mass: 1.0,
                    ixx: 0.001,
                    iyy: 0.05,
                    izz: 0.05,
                    ..MassBody::default()
                }],
                ..MotorModel::default()
            },
        }
    }

    const AUTO: [u32; 4] = [IGNITION_AUTOMATIC; 4];

    #[test]
    fn automatic_ignition_lights_the_bottom_stage_at_launch_and_each_upper_stage_from_the_charge_below()
     {
        let f = fixture(AUTO, [0.0; 4], [2.0, 3.0, 4.0, 5.0]);
        assert!(f.motors.valid(&f.aero));
        let mut set = MotorSet::new(&f.aero, &f.motors);
        run_timeline(&mut set, f64::INFINITY);
        let s = &set.states;
        // The booster lights at launch, burns 1 s, ejects 2 s later; that charge lights the middle stage, whose
        // charge lights the sustainer.
        assert_eq!(
            (s[0].ignition_time, s[0].cutoff_time, s[0].ejection_time),
            (0.0, 1.0, 3.0)
        );
        assert_eq!(
            (s[1].ignition_time, s[1].cutoff_time, s[1].ejection_time),
            (3.0, 4.0, 7.0)
        );
        // A parallel stage is a launch stage while it flies; its charge comes after the middle stage lit.
        assert_eq!(
            (s[3].ignition_time, s[3].cutoff_time, s[3].ejection_time),
            (0.0, 1.0, 6.0)
        );
        assert_eq!((s[2].ignition_time, s[2].ejection_time), (7.0, 12.0));
        assert!(s.iter().all(|m| m.state == ThrustState::Spent));
    }

    #[test]
    fn explicit_events_delays_and_plugged_motors() {
        let f = fixture(
            [
                IGNITION_LAUNCH,
                IGNITION_BURNOUT,
                IGNITION_EJECTION_CHARGE,
                IGNITION_LAUNCH,
            ],
            [0.5, 0.25, 0.0, 2.0],
            [f64::INFINITY, 1.0, 1.0, f64::INFINITY],
        );
        let mut set = MotorSet::new(&f.aero, &f.motors);
        run_timeline(&mut set, f64::INFINITY);
        let s = &set.states;
        // A delayed launch ignition: the simulation time jumps to it. The plugged booster never ejects.
        assert_eq!(
            (s[0].ignition_time, s[0].cutoff_time, s[0].ejection_time),
            (0.5, 1.5, f64::INFINITY)
        );
        assert_eq!(s[0].state, ThrustState::Spent);
        // The middle stage lights 0.25 s after the booster's burnout.
        assert_eq!(
            (s[1].ignition_time, s[1].cutoff_time, s[1].ejection_time),
            (1.75, 2.75, 3.75)
        );
        assert_eq!((s[2].ignition_time, s[2].cutoff_time), (3.75, 4.75));
        assert_eq!((s[3].ignition_time, s[3].cutoff_time), (2.0, 3.0));
    }

    #[test]
    fn never_and_a_grounded_launch_stage() {
        let mut f = fixture(
            [
                IGNITION_NEVER,
                IGNITION_AUTOMATIC,
                IGNITION_AUTOMATIC,
                IGNITION_NEVER,
            ],
            [0.0; 4],
            [1.0; 4],
        );
        f.motors.stages[2].active = 0;
        f.motors.motors.truncate(3);
        let mut set = MotorSet::new(&f.aero, &f.motors);
        run_timeline(&mut set, f64::INFINITY);
        // With the booster grounded the middle stage is the launch stage.
        assert_eq!(set.states[0].ignition_time, f64::INFINITY);
        assert_eq!(set.states[1].ignition_time, 0.0);
        assert_eq!(set.states[2].ignition_time, 2.0);
        assert!(!set.is_active(0));
        // An inactive motor neither thrusts nor weighs.
        let mut early = MotorSet::new(&f.aero, &f.motors);
        run_timeline(&mut early, 0.05);
        assert_eq!(early.thrust(0.05), curve().thrust(0.05));
        assert_eq!(early.motor_mass(0.05).cm.w, curve().total_mass(0.05) + 0.08);
    }

    #[test]
    fn thrust_mass_and_damping_follow_the_states() {
        let f = fixture(
            [
                IGNITION_AUTOMATIC,
                IGNITION_AUTOMATIC,
                IGNITION_AUTOMATIC,
                IGNITION_NEVER,
            ],
            [0.0; 4],
            [2.0, 3.0, 4.0, 5.0],
        );
        let mut set = MotorSet::new(&f.aero, &f.motors);
        run_timeline(&mut set, 0.3);
        let c = curve();
        assert_eq!(set.thrust(0.3), c.thrust(0.3));
        assert_eq!(set.thrust_force(0.3, 90000.0), (c.thrust(0.3), 0.0));

        // The motors' mass: four clusters at launch mass but the booster's, merged in order.
        let (rocket, motors) = set.rocket_mass(0.3);
        let cluster = |x: f64, y: f64, m: f64| Coord::new(x, y, 0.0, m);
        let mut cm = Coord::ZERO;
        let booster = cluster(0.0 + 0.1 + c.cm_x(0.3), 0.0, c.total_mass(0.3));
        cm = add_mass(cm, booster);
        let middle = cluster(0.2 + 0.1 + 0.05, 0.0, 0.08);
        cm = add_mass(cm, middle);
        let top = cluster(0.4 + 0.1 + 0.05, 0.0, 0.08);
        cm = add_mass(cm, top);
        let side = 0.2 * 3.0 + 0.1 + 0.05;
        cm = add_mass(cm, cluster(side, 0.03, 0.08));
        cm = add_mass(cm, cluster(side, -0.03, 0.08));
        assert_eq!(motors.cm, cm);
        assert!(motors.ixx > 2.0 * 0.08 * 0.03 * 0.03);
        assert_eq!(rocket, set.structure.add(&motors));
        assert_eq!(rocket.cm.w, 1.0 + cm.w);

        // Jet damping: the booster's flow at its nozzle.
        let rate = mass_expulsion_rate(&c, 0.3);
        assert_eq!(set.jet_damping(0.3, 0.4), rate * pow2(1.0 - 0.4));
    }

    #[test]
    fn nozzle_areas_sum_per_assembly_and_correct_the_thrust() {
        let mut f = fixture([IGNITION_LAUNCH; 4], [0.0; 4], [5.0; 4]);
        f.motors.stages[1].core = 1;
        let d = |i: usize| 0.01 * (i + 1) as f64;
        for (i, m) in f.motors.motors.iter_mut().enumerate() {
            m.nozzle_exit_diameter = d(i);
        }
        f.aero.parts.push(AeroPart::default());
        f.motors.motors[2].assembly = 1;
        let mut set = MotorSet::new(&f.aero, &f.motors);
        run_timeline(&mut set, 0.3);
        let area = |count: f64, d: f64| count * PI * pow2(d / 2.0);
        let first = (area(1.0, d(0)) + area(1.0, d(1))) + area(2.0, d(3));
        assert_eq!(set.nozzle_exit_area(), 0.0 + first + area(1.0, d(2)));
        let (thrust, correction) = set.thrust_force(0.3, 90000.0);
        assert_eq!(
            correction,
            set.nozzle_exit_area() * (STANDARD_PRESSURE - 90000.0)
        );
        assert_eq!(thrust, set.thrust(0.3) + correction);
        // Past burnout nothing thrusts, so nothing is corrected.
        let mut later = MotorSet::new(&f.aero, &f.motors);
        run_timeline(&mut later, 1.5);
        assert_eq!(later.thrust_force(1.5, 90000.0), (0.0, 0.0));
    }
}
