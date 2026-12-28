//! Every loaded motor of a flight: the ignition rules, the motor events' cases, and the thrust, mass and jet damping
//! at a simulation time.
use super::tailoff::Tailoff;
use super::{Curve, MotorModel, MotorState, has_ejection_charge, mass_expulsion_rate};
use crate::aero::Model;
use crate::aero::math::pow2;
use crate::aero::models::Term;
use crate::layout::{
    IGNITION_AUTOMATIC, IGNITION_BURNOUT, IGNITION_EJECTION_CHARGE, IGNITION_LAUNCH, MotorEntry,
    NO_STAGE, StageEntry,
};
use crate::sim::environment::STANDARD_PRESSURE;
use crate::sim::events::Kind;
use crate::sim::mass::{Coord, RigidBody, add_mass, transform};
use core::f64::consts::PI;

/// What an ignition rule reads of an event: its type and its source's stage (`NO_STAGE` for no source or the
/// rocket).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Trigger {
    pub kind: Kind,
    pub source_stage: u32,
}

/// Every loaded motor of a model and its state over a flight, with the stage activeness the flight is in.
#[derive(Clone)]
pub struct MotorSet<'a> {
    pool: &'a [f64],
    model: &'a MotorModel,
    pub states: Vec<MotorState>,
    /// FlightConfiguration.isStageActive, by stage number.
    pub active: Vec<bool>,
    pub structure: RigidBody,
    /// The cluster bodies of the last motor_mass, kept so the step loop allocates nothing.
    bodies: Vec<RigidBody>,
    /// Each motor's tail-off, for one with a throat (the MMRocket model's): engine-java's
    /// AbstractSimulationStepper.setThrustingNozzleExitAreas patch.
    tailoffs: Vec<Option<Tailoff>>,
}

/// Each motor's tail-off, when the model replaces `Term::NozzleTailoff` and the motor has a throat and an exit.
fn tailoffs(aero: &Model, model: &MotorModel) -> Vec<Option<Tailoff>> {
    let on = aero.models.replaces(Term::NozzleTailoff);
    model
        .motors
        .iter()
        .map(|m| {
            (on && m.nozzle_throat_diameter > 0.0 && m.nozzle_exit_diameter > 0.0)
                .then(|| Tailoff::new(m.nozzle_throat_diameter, m.nozzle_exit_diameter))
        })
        .collect()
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
            tailoffs: tailoffs(aero, model),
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
        self.tailoffs = tailoffs(aero, model);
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

    /// Whether any motor of the flight is thrusting, active or not (SimulationStatus.getMotors).
    pub fn any_thrusting(&self) -> bool {
        self.states.iter().any(|s| s.is_thrusting())
    }

    /// Whether a motor mounted in an active stage numbered `stage` or higher (the stages a separation at `stage` drops)
    /// is thrusting.
    pub fn thrusting_from(&self, stage: usize) -> bool {
        self.states.iter().enumerate().any(|(i, s)| {
            let at = self.model.motors[i].stage as usize;
            s.is_thrusting() && at >= stage && self.active.get(at).copied().unwrap_or(false)
        })
    }

    /// SimulationStatus.getActiveMotors: the mount's stage is active.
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
        let launch = || ev.kind == Kind::Launch;
        let from_below = |kind: Kind| {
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
                    from_below(Kind::EjectionCharge)
                }
            }
            IGNITION_LAUNCH => launch(),
            IGNITION_EJECTION_CHARGE => from_below(Kind::EjectionCharge),
            IGNITION_BURNOUT => from_below(Kind::Burnout),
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

    /// A thrusting motor's tail-off factors at a simulation time and ambient pressure (Pa): (f, r), which scale its
    /// exit area for the pressure thrust and for the base drag. 1 for a motor without a throat, and without a
    /// pressure.
    fn fades(&self, motor: usize, simulation_time: f64, pressure: f64) -> (f64, f64) {
        match &self.tailoffs[motor] {
            Some(t) if !pressure.is_nan() => {
                let copies = self.model.motors[motor].motor_count as f64;
                t.fade(self.motor_thrust(motor, simulation_time) / copies, pressure)
            }
            _ => (1.0, 1.0),
        }
    }

    /// A thrusting motor's exit area as the pressure thrust (`relief` false) or the base drag (`relief` true) credits
    /// it at a simulation time and ambient pressure.
    fn credited_area(
        &self,
        motor: usize,
        simulation_time: f64,
        pressure: f64,
        relief: bool,
    ) -> f64 {
        let area = self.nozzle_area(motor);
        let (f, r) = self.fades(motor, simulation_time, pressure);
        let factor = if relief { r } else { f };
        if factor != 1.0 { area * factor } else { area }
    }

    /// setThrustingNozzleExitAreas then getThrustingNozzleExitArea (getPressureThrustNozzleExitArea with the
    /// MMRocket model's tail-off): each thrusting motor's exit area as the pressure thrust credits it, summed per stage
    /// or pod set in motor order, then over the assemblies in the order their first motor comes. OpenRocket sums the
    /// assemblies in its HashMap's order, keyed by random ids; with two or fewer the order cannot matter.
    pub fn nozzle_exit_area(&self, simulation_time: f64, pressure: f64) -> f64 {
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
            let mut area = self.credited_area(i, simulation_time, pressure, false);
            for j in i + 1..motors.len() {
                if self.has_thrusting_nozzle(j) && motors[j].assembly == motors[i].assembly {
                    area += self.credited_area(j, simulation_time, pressure, false);
                }
            }
            if area > 0.0 {
                total += area;
            }
        }
        total
    }

    /// One assembly's entry in setThrustingNozzleExitAreas' map: its thrusting motors' exit areas as the base drag
    /// credits them at a simulation time and ambient pressure, summed in motor order, or 0 when the map would leave it
    /// out.
    pub fn assembly_nozzle_area(&self, assembly: u32, simulation_time: f64, pressure: f64) -> f64 {
        let mut area = 0.0;
        let mut any = false;
        for i in 0..self.model.motors.len() {
            if self.has_thrusting_nozzle(i) && self.model.motors[i].assembly == assembly {
                let credited = self.credited_area(i, simulation_time, pressure, true);
                area = if any { area + credited } else { credited };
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
            let area = self.nozzle_exit_area(simulation_time, pressure);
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

#[cfg(test)]
mod tests {
    use super::super::fixture::{curve, fixture};
    use super::super::run_timeline;
    use super::*;
    use crate::layout::{AeroPart, IGNITION_NEVER};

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
        assert_eq!(
            set.nozzle_exit_area(0.3, 90000.0),
            0.0 + first + area(1.0, d(2))
        );
        let (thrust, correction) = set.thrust_force(0.3, 90000.0);
        assert_eq!(
            correction,
            set.nozzle_exit_area(0.3, 90000.0) * (STANDARD_PRESSURE - 90000.0)
        );
        assert_eq!(thrust, set.thrust(0.3) + correction);
        // Past burnout nothing thrusts, so nothing is corrected.
        let mut later = MotorSet::new(&f.aero, &f.motors);
        run_timeline(&mut later, 1.5);
        assert_eq!(later.thrust_force(1.5, 90000.0), (0.0, 0.0));
    }
}
