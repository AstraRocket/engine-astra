//! A flight from launch to the ground, every separated stage flown as a branch of its own: BasicEventSimulationEngine's
//! loop and event handling, stage separation, RK4SimulationStepper with AbstractRKSimulationStepper's step-size
//! control, flight conditions, forces and accelerations, the launch guide, recovery device deployment with the coast
//! flight that finds the optimum delay, the landing and tumble steppers, the ground stepper, the tumble detector, the
//! flight's warnings with their SIM_WARN events, and SimulationStatus and DataStore's recording of every point, then
//! FlightData.calculateInterestingValues over what the first branch recorded.
//!
//! | here                     | OpenRocket                                                           |
//! | ------------------------ | -------------------------------------------------------------------- |
//! | `Settings::read`         | OpenRocketEngine.buildConditions (the front end applies its defaults) |
//! | `Flight::run`            | BasicEventSimulationEngine.simulate and simulateLoop                 |
//! | `Flight::handle_events`  | handleEvents and nextEvent                                           |
//! | `Flight::separate`       | handleEvents' STAGE_SEPARATION case                                  |
//! | `Flight::add_warning`    | SimulationStatus.addWarning into the flight's WarningSet             |
//! | `Flight::rk4_step`       | RK4SimulationStepper.step                                            |
//! | `Flight::rk6_step`       | RK6SimulationStepper.step                                            |
//! | `Flight::forces`         | getAerodynamicForces: Barrowman, or the LookupTable calculators       |
//! | `Flight::post_step`      | CustomExpressionSimulationListener (sim/expressions/), GuideClearanceListener and RailSpeedProbe.postStep |
//! | `Flight::time_step`      | AbstractRKSimulationStepper.computeTimeStep                          |
//! | `Flight::acceleration`   | computeAcceleration, calculateForces, calculateThrust                |
//! | `Flight::conditions`     | AbstractSimulationStepper.calculateFlightConditions                  |
//! | `Flight::euler_step`     | AbstractEulerStepper.step                                            |
//! | `Flight::euler_acceleration` | AbstractEulerStepper.calculateAcceleration                       |
//! | `Flight::euler_cd`       | BasicLandingStepper and BasicTumbleStepper.computeCD                 |
//! | `Flight::coast_apogee`   | computeCoastTime with OptimumCoastListener                           |
//! | `Flight::ground_step`    | GroundStepper.step and landedValues                                  |
//! | `Flight::store_status`   | SimulationStatus.storeData                                           |
//! | `Flight::store_data`     | DataStore.storeData                                                  |
//! | `Tumble`                 | TumbleDetector                                                       |
//! | `summarize`              | FlightData.calculateInterestingValues                                |
//!
//! Each set of active stages the flight can reach is a model of its own (a `StageSet`), compiled by the front end
//! with the same motors in the same order; a separation moves a branch to the set its stages leave. Branches share
//! what OpenRocket's share: the motor states, the steppers' DataStores and the flight's WarningSet.
//!
//! The step loop allocates nothing: every table it fills is sized when the flight starts. Only the recorded points,
//! events and warnings grow, as the flight's length decides; a separation copies the branch it leaves; and a
//! deployment before apogee forks its coast flight from the flight once (sim/flight/recovery.rs).
//!
//! Where each part lives:
//!
//! | module      | holds                                                                                          |
//! | ----------- | ---------------------------------------------------------------------------------------------- |
//! | here        | the shared constants, `StageSet`, `Stepper`, the branch's `Status` and the `Flight` itself     |
//! | `settings`  | `Settings::read`                                                                               |
//! | `state`     | `Flight::new`, the branch put in place (`put_status`), the stage set switched, `Kinematics`    |
//! | `entry`     | `fly`, `fly_summary` (the batch runner's flight), `Flight::run` and the clock's start for `tc` |
//! | `simulate`  | simulate and simulateLoop: the checks and LAUNCH, each branch's loop, a branch finished        |
//! | `dispatch`  | nextEvent and handleEvents: what each event triggers and does, every event recorded            |
//! | `checks`    | the warnings (`add_warning`, recordWarnings) and checkGeometry                                 |
//! | `staging`   | SeparationEvent.isSeparationEvent and the separation that copies a branch                      |
//! | `recovery`  | deployment's activation and case, and the coast flight for the optimum delay                   |
//! | `listeners` | `post_step`: the custom expressions' hook, the guide clearance and the rail exit probe         |
//! | `observe`   | the hooks a host's observer is told at (sim/observer.rs)                                       |
//! | `extend`    | the hooks a host's extension changes the flight at (sim/extension.rs)                          |
//! | `tumble`    | `Tumble`                                                                                       |
//! | `dynamics`  | `Forces`, the flight conditions, forces, thrust and accelerations                              |
//! | `stepper`   | the stepper's choice, the time step, and the RK4 and RK6 steps                                 |
//! | `landing`   | the landing and tumble (Euler) steppers, the ground stepper and landedValues                   |
//! | `store`     | the DataStores, `store_status` and `store_data`: every recorded point                          |
//! | `record`    | `FlightRecord`, `BranchRecord`, `Failed`, `Refused` and `summarize`                            |
mod checks;
mod dispatch;
mod dynamics;
mod entry;
mod extend;
mod landing;
mod listeners;
mod observe;
mod record;
mod recovery;
mod rules;
mod settings;
mod simulate;
mod staging;
mod state;
mod stepper;
mod store;
mod tumble;

#[cfg(test)]
pub(crate) use entry::streamed_exact;
pub use entry::{fly, fly_summary};
#[cfg(test)]
pub use record::summarize;
pub use record::{BranchRecord, Refused};
pub use settings::Settings;
pub use tumble::Tumble;

use crate::aero::body_drag::NoseTable;
use crate::aero::damping::DampingBody;
use crate::aero::{Model, PartDrag, PartForces};
use crate::layout::{FlightEventRow, FlightRow, FlightWarningRow, RecoveryEntry};
use crate::sim::environment::JavaRandom;
use crate::sim::events::EventQueue;
use crate::sim::expressions::{Evaluator, Reducer};
use crate::sim::geodetic::WorldCoordinate;
use crate::sim::motor::{MotorModel, MotorSet};
use crate::sim::summary::Summary;
use crate::sim::vector::{Quat, Vec3};
use listeners::Probe;
use store::Store;

/// AbstractRKSimulationStepper.SEED_RANDOMIZATION.
const SEED_RANDOMIZATION: i32 = 0x23E3A01F;

/// AbstractSimulationStepper.MIN_TIME_STEP (s).
const MIN_TIME_STEP: f64 = 0.001;
/// BasicEventSimulationEngine.UNDER_THRUST_CONDITION (N).
const UNDER_THRUST_CONDITION: f64 = 0.01;

/// Each stepper's DataStore: the RK4 stepper's, the landing stepper's, the tumble stepper's and the ground stepper's.
/// The engine keeps one stepper of each kind for the whole flight, so every branch finds what the branches before it
/// left in them.
const RK: usize = 0;
const LANDING: usize = 1;
const TUMBLE: usize = 2;
const GROUND: usize = 3;

/// One set of active stages: its compiled model and its flight tables.
pub struct StageSet {
    pub model: Model,
    pub tables: MotorModel,
}

/// A SimulationStatus: everything a branch carries. The flight holds the one being flown; a separation copies it into
/// the separated stage's branch, which waits in `Flight::pending` until it is put in place.
#[derive(Clone)]
struct Status {
    /// The branch's stage set: its model and tables.
    set: usize,
    /// The stage the branch is named for.
    stage: u32,
    /// SimulationStatus.isSeparatedStage.
    separated: bool,
    time: f64,
    position: Vec3,
    velocity: Vec3,
    orientation: Quat,
    rotation: Vec3,
    world: WorldCoordinate,
    motor_ignited: bool,
    liftoff: bool,
    rod_cleared: bool,
    apogee_reached: bool,
    tumbling: bool,
    landed: bool,
    max_alt: f64,
    max_alt_time: f64,
    max_z_velocity: f64,
    start_warnings_time: f64,
    tumble: Tumble,
    queue: EventQueue,
    time_to_optimum: f64,
    /// The deployed recovery devices by recovery id, in the order they deployed (a LinkedHashSet in the patched
    /// sources).
    deployed: Vec<u32>,
    rows: Vec<FlightRow>,
    /// The custom expressions' values at each point, `expression_count` per row (FlightDataBranch's custom types).
    values: Vec<f64>,
    /// The STORED_* parts the branch has stored at any of its points: a type the branch has.
    stored: u32,
    /// Whether the branch has the expressions' types (CustomExpressionSimulationListener has set them in it).
    expressions: bool,
    events: Vec<FlightEventRow>,
    end: u32,
    abort_cause: u32,
    /// RailSpeedProbe's state for the branch, when the flight is the rail exit probe's.
    probe: Option<Probe>,
    /// Which of the settings' event rules have acted in this branch (a separated branch inherits its parent's).
    rules_fired: Vec<bool>,
    /// Whether each condition rule's condition held at its last check; None before the first check past the guide.
    rules_held: Vec<Option<bool>>,
}

/// Which stepper is moving the rocket.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Stepper {
    /// RK4SimulationStepper.
    Flight,
    /// BasicLandingStepper: a recovery device has deployed.
    Landing,
    /// BasicTumbleStepper.
    Tumble,
    Ground,
}

/// simulateLoop's locals for the branch being flown, kept in the flight so a coast flight forked in the middle of a
/// handleEvents (sim/flight/recovery.rs) carries on from them.
#[derive(Clone, Copy)]
struct Lap {
    /// The time before the last step, which an apogee is dated to.
    previous_time: f64,
    /// Where the branch started, and its velocity there: the rocket is held to them until liftoff.
    origin: Vec3,
    origin_velocity: Vec3,
    /// handleEvents' return value, false once an event handled at this instant has ended the branch.
    go: bool,
}

/// One flight's whole state.
pub struct Flight<'a> {
    sets: &'a [StageSet],
    /// The current branch's model (`sets[branch.set]`'s).
    model: &'a Model,
    options: &'a [u8],
    settings: Settings,
    /// The motors' states, which every branch shares (SimulationStatus copies the MotorClusterState objects).
    motors: MotorSet<'a>,
    /// A coast flight (computeCoastTime): deployments are ignored (OptimumCoastListener) and apogee ends it.
    coast: bool,
    /// The coast flight's time to apogee, once flown: every later fly would give the same.
    coast_apogee_time: Option<f64>,
    /// A batch flight's first branch summarized as it flies (sim/summary.rs): only the last point is kept.
    summary: Option<Summary>,
    /// A coast flight's summary needed a point it no longer kept.
    inexact: bool,
    /// SimulationStatus.simulationStartWallTime: the host clock's milliseconds when the flight began, which every
    /// branch shares (the copy constructor copies it); NaN when the flight records no computation time.
    clock_start: f64,
    recovery: &'a [RecoveryEntry],
    damping_body: DampingBody,
    damping_fins: &'a [crate::layout::DampingFin],
    /// A separation left a set of stages the front end compiled no model for.
    missing_set: bool,
    /// StopSimulation's step count, over every branch (one listener serves the whole flight).
    stop_steps: u32,
    /// By stage number and by recovery id: the stages whose motors and the devices that only a rule triggers.
    ruled_stages: Vec<bool>,
    ruled_devices: Vec<bool>,
    /// RollControl: the roll rate the last calculateFlightConditions found (its postFlightConditions), and the
    /// controller, which one listener keeps for every branch.
    roll_rate: f64,
    roll: rules::RollState,

    /// SimulationStatus: the branch being flown.
    branch: Status,

    /// CustomExpressionSimulationListener: the custom expressions, evaluated after every step. None for a flight
    /// with none, and for a coast flight, whose values no one reads.
    evaluator: Option<Evaluator>,
    expression_count: usize,
    /// A batch flight's expression figures, reduced over the first branch as its points become final.
    reducer: Option<Reducer>,

    /// The rail exit probe's answer, which every copy of the probe shares (a one-slot array in the Java); NaN until one
    /// writes it.
    probe_result: f64,
    probe_written: bool,
    /// GuideClearanceListener for the branch being flown: where it started and the rod length that clears the
    /// guide; NaN when the clearance is not guide-aware.
    guide_origin: Vec3,
    guide_length: f64,

    /// simulateLoop's locals for the branch being flown.
    lap: Lap,

    /// BasicEventSimulationEngine.toSimulate: the separated stages' branches, flown last first.
    pending: Vec<Status>,
    finished: Vec<BranchRecord>,
    /// The first branch's time to its optimum altitude, which the summary's optimum delay reads.
    first_optimum: f64,
    /// FlightData's WarningSet, which every branch adds to.
    warnings: Vec<FlightWarningRow>,

    // The steppers, which every branch shares.
    stepper: Stepper,
    /// The DataStores, by RK, LANDING, TUMBLE and GROUND.
    stores: [Store; 4],
    random: JavaRandom,
    rod_direction: Vec3,

    // Tables the evaluations fill, sized once for the largest stage set; the nose tables once per set.
    parts: Vec<PartForces>,
    part_drag: Vec<PartDrag>,
    noses: Vec<Vec<Option<NoseTable>>>,
    nozzle_areas: Vec<f64>,
}

/// A flight recorded in tests/flights: its stage sets and its options buffer, for a test to set a `Flight` up from.
#[cfg(test)]
fn recorded(name: &str) -> (Vec<StageSet>, Vec<u8>) {
    let dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/flights");
    let model = std::fs::read(dir.join(format!("{name}.model.bin"))).expect("model");
    let options = std::fs::read(dir.join(format!("{name}.options.bin"))).expect("options");
    (crate::read_stage_sets(&model).expect("stage sets"), options)
}
