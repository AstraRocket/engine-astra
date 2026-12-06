//! The buffers the TypeScript front end and the kernel share. These `#[repr(C)]` structs ARE the layout: the
//! TypeScript side never computes an offset, it reads them from `ts/layout.generated.ts`, which the test at the
//! bottom of this file writes from what the compiler actually laid out (`offset_of!`, `size_of`).
//!
//! Changing a struct: bump `LAYOUT_VERSION`, then `npm run layout` in engine-astra/ to regenerate the TypeScript.
//! `cargo test` fails while the committed file is stale.
//!
//! A model buffer is a `ModelHeader`, then packed arrays of `ModelEntry`, `AeroPart`, `AeroInstance`, `BodyAero`, `FinAero`,
//! `TubeFinAero`, `LugAero`, `ButtonAero`, `f64` (the pool), `StageEntry`, `MotorEntry`, `MotorPlacement`, `MassBody`,
//! `RecoveryEntry`, `DampingFin` and `ModelWarning`, in that order, sized by the header's counts. A flight's model buffer
//! is the launch configuration's model followed by `stage_set_count` more, one per set of active stages a separation
//! can leave, each with the same motors in the same order.
//!
//! A flight reads a `FlightOptions` buffer, which `FlightLevel` rows follow (the atmosphere's, then the wind's), then
//! `FlightTableRow` rows (the drag lookup table's, then the stability table's), then its `FlightRule` rows, then, when it calculates custom
//! expressions, an `ExpressionSet` with its `ExpressionEntry`, `ExpressionPart` and `ExpressionOp` rows and its `f64`
//! constants. It answers with a `FlightHeader` buffer, which `FlightBranchRow` rows, then every branch's `FlightRow`
//! rows, then every branch's `FlightEventRow` rows, then `FlightWarningRow` rows follow, and last every branch's
//! expression values: an `f64` per row and expression, row by row.
//!
//! A batch reads a models buffer (flight model buffers, each where a `BatchModel` row says) and a samples buffer: a
//! `BatchHeader`, its `BatchModel` rows, its `BatchSample` rows, a `u32` reduction (REDUCE_*) per expression padded to
//! 8 bytes, then each sample's options buffers where its row says. It answers with one `BatchResultRow` per sample, in
//! order, then each sample's expression figures: an `f64` per expression, sample by sample.

/// Bumped on any change to a struct below; the kernel refuses a buffer written for another version.
pub const LAYOUT_VERSION: u32 = 17;

/// `ASTR`, little-endian, at the front of every model buffer.
pub const MODEL_MAGIC: u32 = u32::from_le_bytes(*b"ASTR");

/// The front of a compiled model.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ModelHeader {
    pub magic: u32,
    pub layout_version: u32,
    /// Parts with a normal-force term (the instance table's distinct parts).
    pub component_count: u32,
    pub stage_count: u32,
    /// m: the reference diameter (FlightConditions.getRefLength).
    pub reference_length: f64,
    /// m²: FlightConditions.getRefArea for that diameter.
    pub reference_area: f64,
    pub instance_count: u32,
    pub body_count: u32,
    pub fin_count: u32,
    pub tube_fin_count: u32,
    /// The alternative models selected: a `ModelEntry` table of this length follows the header.
    pub model_count: u32,
    /// Rocket.isPerfectFinish.
    pub perfect_finish: u32,
    /// Every active part in instance-map order, assemblies included.
    pub part_count: u32,
    pub lug_count: u32,
    pub button_count: u32,
    pub pool_count: u32,
    /// m: FlightConfiguration.getLengthAerodynamic, the friction Reynolds length.
    pub length_aerodynamic: f64,
    /// The body skin-friction correction (BarrowmanDragCalculator.calculateBodyFrictionCorrection).
    pub body_friction_correction: f64,
    /// Every stage, by stage number; 0 when the model carries no motors.
    pub stage_entry_count: u32,
    /// The configuration's motors in FlightConfiguration.getAllMotors order.
    pub motor_count: u32,
    pub placement_count: u32,
    /// 1 when the model carries the launch configuration's structure (MassCalculator.calculateStructure), else 0.
    pub mass_body_count: u32,
    /// The active recovery devices, in FlightConfiguration.getActiveComponents order.
    pub recovery_count: u32,
    /// The active fin sets getDampingMultiplier reads, in getActiveComponents order.
    pub damping_fin_count: u32,
    /// m: the active body parts' summed length (getDampingMultiplier's cacheLength).
    pub damping_length: f64,
    /// m: their summed planform area over that length (cacheDiameter).
    pub damping_diameter: f64,
    /// m from the nose tip: the foremost body front and the aftmost body end (cacheForeX, cacheAftX).
    pub damping_fore_x: f64,
    pub damping_aft_x: f64,
    /// m²: BasicTumbleStepper.computeCD's fin area, each active fin set copy's planform area times its fin
    /// efficiency over its fin count, summed in instance-map order.
    pub tumble_fin_area: f64,
    /// m²: its body area, each active body part copy's planform area, summed in instance-map order.
    pub tumble_body_area: f64,
    /// A flight buffer's further stage sets: this many complete models follow this one, one per other set of active
    /// stages a separation can leave. 0 for any model but a flight buffer's first.
    pub stage_set_count: u32,
    /// The `ModelWarning` rows after the damping fins: checkGeometry's warnings, then the aerodynamic calculation's.
    pub warning_count: u32,
    /// m from the nose tip: MassCalculator.calculateLaunch's CG x for the configuration, which checkGeometry weighs
    /// against the CP.
    pub launch_cg_x: f64,
    /// MODEL_HAS_RECOVERY and MODEL_DROGUE_WITHOUT_MAIN: what simulate checks of the launch configuration.
    pub flags: u32,
    /// Rocket.getTopmostStage's stage number, whose name the first branch takes; NO_STAGE for none.
    pub top_stage: u32,
    /// m: how far the airframe reaches aft of its last launch guide (MODEL_GUIDED): the farther of the lugs' aft end
    /// and the guiding station of the best rail button line, from the configuration's aftmost point.
    pub guide_overhang: f64,
    /// The fin row of the fin set desktop's RollControl extension turns (astra's own); NO_CONTROL_FIN for none.
    pub control_fin_row: u32,
    pub reserved: u32,
}

/// `ModelHeader.control_fin_row` when the model has no controlled fin set.
pub const NO_CONTROL_FIN: u32 = u32::MAX;

/// `ModelHeader.flags`: FlightConfiguration.hasRecoveryDevice.
pub const MODEL_HAS_RECOVERY: u32 = 1;
/// `ModelHeader.flags`: an active drogue and no active main, among the devices that ever deploy.
pub const MODEL_DROGUE_WITHOUT_MAIN: u32 = 2;
/// `ModelHeader.flags`: a launch lug, or rail buttons two stations long on one line, guide the rocket.
pub const MODEL_GUIDED: u32 = 4;
/// `ModelHeader.flags`: rail buttons stand on no line two stations long and no lug guides, so no rod guides it.
pub const MODEL_UNGUIDED_BUTTONS: u32 = 8;

/// One warning a configuration can raise, by its row in the front end's list of the flight's warnings.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ModelWarning {
    pub id: u32,
    /// WARNING_GEOMETRY for checkGeometry's, WARNING_SUPERSONIC for one raised only above Mach 1.1.
    pub flags: u32,
}

/// `ModelWarning.flags`: raised by checkGeometry, not by the aerodynamic calculation.
pub const WARNING_GEOMETRY: u32 = 1;
/// `ModelWarning.flags`: SymmetricComponentCalc's, raised only above Mach 1.1.
pub const WARNING_SUPERSONIC: u32 = 2;

/// One selected alternative model (aero/models.rs, REGISTRY).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ModelEntry {
    pub id: u32,
    pub reserved: u32,
}

pub const MODEL_ROGERS_KBF: u32 = 1;
pub const MODEL_SUPERSONIC_AERO: u32 = 2;
pub const MODEL_STUBBY_NOSE_FLOOR: u32 = 3;

/// `AeroPart.kind` and `AeroInstance.kind`: which table `index` points into.
pub const KIND_BODY: u32 = 0;
pub const KIND_FIN: u32 = 1;
pub const KIND_TUBE_FIN: u32 = 2;
pub const KIND_LUG: u32 = 3;
pub const KIND_BUTTON: u32 = 4;
/// A stage or pod set: no drag of its own beyond a CD override.
pub const KIND_ASSEMBLY: u32 = 5;

/// One active part, in instance-map order: what the drag calculator reads per part.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AeroPart {
    pub kind: u32,
    pub index: u32,
    /// The instance map's copies of the part (pods multiply them).
    pub active_instances: u32,
    /// RocketComponent.getInstanceCount: the part's own copies.
    pub instance_count: u32,
    pub cd_overridden: u32,
    pub cd_overridden_by_ancestor: u32,
    /// RocketComponent.getOverrideCD, read only when `cd_overridden`.
    pub override_cd: f64,
    /// m: the surface finish's roughness (ExternalComponent.Finish.getRoughnessSize); 0 for an assembly.
    pub roughness: f64,
    /// CD_BODY_*: an override that follows the body's own drag, as mmrocket-sim's shroud and protuberance carriers'
    /// are flown (astra's own); CD_BODY_NONE for a plain override.
    pub cd_body_mode: u32,
    /// Nonzero when the body drag it follows includes the base drag.
    pub cd_body_includes_base: u32,
    /// CD_BODY_RATIO: the part's drag as a share of the body's.
    pub cd_body_ratio: f64,
    /// m: the reference radius the override was worked out at, its drag area kept after a separation changes the
    /// live reference; NaN (or anything not positive) for none.
    pub cd_reference_radius: f64,
}

/// `AeroPart.cd_body_mode`: a plain override; the part's drag a fixed share of the body's drag at the moment
/// (a protuberance); or the override scaled by the body's drag at the moment over its drag at the model's reference
/// conditions, Mach 0.3 at sea level (a shroud).
pub const CD_BODY_NONE: u32 = 0;
pub const CD_BODY_RATIO: u32 = 1;
pub const CD_BODY_SCALED: u32 = 2;

/// One copy of a part (an InstanceContext): its calculation and where its transformation puts the local CP. The
/// copies of one part are consecutive and share `component`, the part's index in the part table.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AeroInstance {
    pub component: u32,
    pub kind: u32,
    pub index: u32,
    pub instance_number: u32,
    /// The first row of the instance transformation's rotation, and its x translation.
    pub rotation_xx: f64,
    pub rotation_xy: f64,
    pub rotation_xz: f64,
    pub translate_x: f64,
    /// Transformation.getXrotation: the copy's roll about the axis.
    pub x_rotation: f64,
}

/// SymmetricComponentCalc's precomputed geometry, and the base and disk areas the drag calculator measures.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BodyAero {
    /// Nonzero when the fore and aft radii are equal: body lift only.
    pub is_tube: u32,
    /// NOSE_NONE, NOSE_CONICAL or NOSE_OTHER: whether the part is a nose (fore radius zero), and its shape family.
    pub nose_shape: u32,
    /// SHAPE_*: the transition shape, SHAPE_NONE for a body tube.
    pub shape: u32,
    /// Nonzero when the part ends the active airframe (BarrowmanDragCalculator.isTerminalSymmetricComponent).
    pub terminal: u32,
    /// The part-table index of the part's stage or pod set (RocketComponent.getAssembly), whose thrusting nozzles a
    /// flight's power-on base drag reads.
    pub assembly: u32,
    pub reserved: u32,
    /// 2 (A1 - A0): the slender-body CNa before the reference area.
    pub cna: f64,
    /// (length A1 - full volume) / (A1 - A0).
    pub cp: f64,
    pub planform_area: f64,
    pub planform_center: f64,
    pub length: f64,
    pub fore_radius: f64,
    pub aft_radius: f64,
    pub fineness: f64,
    pub shape_parameter: f64,
    pub sinphi: f64,
    pub frontal_area: f64,
    pub wet_area: f64,
    /// m²: the forward-facing step over the previous active body part, 0 for none.
    pub disk_area: f64,
    /// m²: the aft-facing area one copy exposes (calculateSymmetricComponentBaseArea).
    pub base_area: f64,
    /// m²: the sweep's thrusting nozzle exit area of the part's assembly, for its power-on base drag.
    pub nozzle_area: f64,
}

pub const NOSE_NONE: u32 = 0;
pub const NOSE_CONICAL: u32 = 1;
pub const NOSE_OTHER: u32 = 2;

pub const SHAPE_CONICAL: u32 = 0;
pub const SHAPE_OGIVE: u32 = 1;
pub const SHAPE_ELLIPSOID: u32 = 2;
pub const SHAPE_POWER: u32 = 3;
pub const SHAPE_PARABOLIC: u32 = 4;
pub const SHAPE_HAACK: u32 = 5;
pub const SHAPE_NONE: u32 = 6;

/// FinSetCalc's precomputed geometry, and the NACA Report 1307 model's when the fin set has one.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FinAero {
    /// Fins overlapping this set along its root (calculateInterferenceFinCount).
    pub interference_fin_count: u32,
    /// Nonzero when createBodyFinInterferenceModel built an applicable NACA 1307 model.
    pub has_naca: u32,
    /// CROSS_SQUARE, CROSS_ROUNDED or CROSS_AIRFOIL.
    pub cross_section: u32,
    /// AIRFOIL_*: the fin airfoil section, AIRFOIL_NONE when none is set.
    pub airfoil: u32,
    /// Nonzero for a trapezoid whose root and tip chords are equal.
    pub rectangular: u32,
    /// Index into the pool of the DIVISIONS chord lengths.
    pub chord_offset: u32,
    pub fin_area: f64,
    pub span: f64,
    pub mac_span: f64,
    pub mac_lead: f64,
    pub mac_length: f64,
    pub cos_gamma: f64,
    pub cos_gamma_lead: f64,
    pub aspect_ratio: f64,
    pub body_radius: f64,
    pub afterbody_factor: f64,
    /// chordLead[0] and chordTrail[0]: the root chord's ends.
    pub root_lead: f64,
    pub root_trail: f64,
    pub naca_root_chord: f64,
    pub naca_tip_chord: f64,
    pub naca_sweep: f64,
    pub naca_body_end: f64,
    pub thickness: f64,
    pub roll_sum: f64,
    pub cant_angle: f64,
    pub airfoil_le_diamond: f64,
    pub airfoil_te_diamond: f64,
    pub fin_le_radius: f64,
}

pub const CROSS_SQUARE: u32 = 0;
pub const CROSS_ROUNDED: u32 = 1;
pub const CROSS_AIRFOIL: u32 = 2;

pub const AIRFOIL_NONE: u32 = 0;
pub const AIRFOIL_HEXAGONAL: u32 = 1;
pub const AIRFOIL_NACA: u32 = 2;
pub const AIRFOIL_DOUBLEWEDGE: u32 = 3;
pub const AIRFOIL_BICONVEX: u32 = 4;
pub const AIRFOIL_HEXBLUNTBASE: u32 = 5;
pub const AIRFOIL_SINGLEWEDGE: u32 = 6;

/// TubeFinSetCalc's and its TubeCalc's precomputed geometry.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TubeFinAero {
    pub outer_radius: f64,
    pub chord: f64,
    pub aspect_ratio: f64,
    /// Ribner's CNa before the reference area.
    pub cna: f64,
    pub body_radius: f64,
    /// 2 x the inner radius: the bore TubeCalc's pipe-flow drag reads.
    pub inner_diameter: f64,
    pub inner_area: f64,
    pub frontal_area: f64,
    pub interstice_area: f64,
    pub wetted_area: f64,
}

/// A launch lug's TubeCalc geometry.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LugAero {
    pub length: f64,
    pub inner_diameter: f64,
    pub inner_area: f64,
    pub frontal_area: f64,
}

/// RailButtonCalc's inputs.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ButtonAero {
    pub instance_count: u32,
    /// Index into the pool of each button's x from the nose tip.
    pub position_offset: u32,
    pub total_height: f64,
    pub outer_diameter: f64,
    pub inner_diameter: f64,
    pub inner_height: f64,
}

/// What `astra_aero_forces` reports: the status, and the whole rocket's CP, CNa and CN.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AeroResult {
    pub status: u32,
    pub instance_count: u32,
    /// m from the nose tip; 0 when the total CNa is zero.
    pub cp: f64,
    pub cna: f64,
    pub cn: f64,
}

/// The front of a sweep request: SweepPoint rows follow it.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SweepRequest {
    pub point_count: u32,
    pub reserved: u32,
    /// rad.
    pub aoa: f64,
    /// rad.
    pub theta: f64,
    /// rad/s.
    pub roll_rate: f64,
}

/// One Mach number of a sweep, and the altitude whose ISA conditions it is evaluated in.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SweepPoint {
    pub mach: f64,
    /// m; read only when `has_altitude`.
    pub altitude: f64,
    pub has_altitude: u32,
    pub reserved: u32,
}

/// The front of a sweep's output: SweepPointResult rows, then point_count x part_count SweepPartResult rows.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SweepResult {
    pub status: u32,
    pub point_count: u32,
    pub part_count: u32,
    pub reserved: u32,
}

/// The whole rocket at one Mach number, power off and power on.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SweepPointResult {
    pub cp: f64,
    pub cna: f64,
    pub off_total: f64,
    pub off_friction: f64,
    pub off_pressure: f64,
    pub off_base: f64,
    pub on_total: f64,
    pub on_friction: f64,
    pub on_pressure: f64,
    pub on_base: f64,
}

/// One part at one Mach number, power off, as BarrowmanCalculator.getForceAnalysis reports it.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SweepPartResult {
    /// AerodynamicForces.getCDTotal: every copy.
    pub cd_total: f64,
    /// AerodynamicForces.getCD: one copy.
    pub cd: f64,
    pub friction: f64,
    pub pressure: f64,
    pub base: f64,
    pub roll_force: f64,
    pub roll_damp: f64,
    /// The part's CP weight (CNa) and x (m from the nose tip).
    pub cna: f64,
    pub cp: f64,
}

/// The front of an aero table's grid: `mach_count` Mach numbers then `aoa_count` angles (rad), as `f64`, follow it.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TableGrid {
    pub mach_count: u32,
    pub aoa_count: u32,
}

/// One aero table node, or one direct evaluation: the whole rocket's CP (m), CNa, CN and drag power off and on.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TableRow {
    pub cp: f64,
    pub cna: f64,
    pub cn: f64,
    pub cd_off: f64,
    pub cd_on: f64,
}

/// One stage of the rocket, at its stage number's row: what IgnitionEvent and getBottomCoreStage read of it.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StageEntry {
    /// Nonzero for a child of the rocket (a core stage); zero for a parallel stage.
    pub core: u32,
    /// Nonzero when the configuration flies the stage (FlightConfiguration.isStageActive).
    pub active: u32,
    /// AxialStage.getUpperStage's stage number, `NO_STAGE` when it has none.
    pub upper: u32,
    /// SEPARATION_*: its StageSeparationConfiguration's event.
    pub separation_event: u32,
    /// s: getSeparationDelay.
    pub separation_delay: f64,
    /// m above the launch site: getSeparationAltitude.
    pub separation_altitude: f64,
}

pub const NO_STAGE: u32 = u32::MAX;

/// StageSeparationConfiguration.SeparationEvent.
pub const SEPARATION_LAUNCH: u32 = 0;
pub const SEPARATION_IGNITION: u32 = 1;
pub const SEPARATION_BURNOUT: u32 = 2;
pub const SEPARATION_EJECTION: u32 = 3;
pub const SEPARATION_UPPER_IGNITION: u32 = 4;
pub const SEPARATION_ALTITUDE_ASCENDING: u32 = 5;
pub const SEPARATION_APOGEE: u32 = 6;
pub const SEPARATION_ALTITUDE_DESCENDING: u32 = 7;
pub const SEPARATION_NEVER: u32 = 8;

/// One loaded motor (a MotorConfiguration and its ThrustCurveMotor): the curve's samples in the pool, what
/// MotorClusterState and MassCalculation.calculateMountData read once, and its ignition setup.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MotorEntry {
    /// The curve's sample count, at least 2.
    pub point_count: u32,
    /// Pool index of the curve: `point_count` times, then as many thrusts, CG x and masses.
    pub curve_offset: u32,
    /// IGNITION_*: MotorConfiguration.getIgnitionEvent.
    pub ignition_event: u32,
    /// The mount's stage number.
    pub stage: u32,
    /// MotorClusterState.motorCount: the mount's getComponentLocations, every copy of every parent.
    pub motor_count: u32,
    /// The mount's own copies (RocketComponent.getInstanceCount).
    pub instance_count: u32,
    /// Pool index of `instance_count` squared distances from the parent's axis, y*y + z*z of getInstanceOffsets.
    pub radial_offset: u32,
    /// The mount's `MotorPlacement` rows: one per parent copy (the instance contexts numbered 0).
    pub placement_offset: u32,
    pub placement_count: u32,
    /// Pool index of every copy's nozzle exit x (m from the nose tip), one per instance context.
    pub nozzle_offset: u32,
    pub nozzle_count: u32,
    /// The part-table index of the mount's stage or pod set (RocketComponent.getAssembly); NO_PART when the mount's
    /// stage is not active in this model's stage set.
    pub assembly: u32,
    /// s: MotorConfiguration.getIgnitionDelay.
    pub ignition_delay: f64,
    /// s: MotorConfiguration.getEjectionDelay; infinite for a plugged motor (Motor.PLUGGED_DELAY).
    pub ejection_delay: f64,
    /// m: MotorConfiguration.getNozzleExitDiameter; 0 when unknown.
    pub nozzle_exit_diameter: f64,
    /// m: the mount's position x, relative to its parent's front.
    pub mount_x: f64,
    /// m: MotorConfiguration.getX, the motor's front from the mount's front.
    pub motor_x: f64,
    /// MotorConfiguration.getUnitRotationalInertia and getUnitLongitudinalInertia.
    pub unit_rotational_inertia: f64,
    pub unit_longitudinal_inertia: f64,
}

/// `MotorEntry.assembly` for a mount the model's stage set leaves out.
pub const NO_PART: u32 = u32::MAX;

pub const IGNITION_AUTOMATIC: u32 = 0;
pub const IGNITION_LAUNCH: u32 = 1;
pub const IGNITION_EJECTION_CHARGE: u32 = 2;
pub const IGNITION_BURNOUT: u32 = 3;
pub const IGNITION_NEVER: u32 = 4;

/// One parent copy of a motor mount: the InstanceContext's parent transformation, which carries the cluster's CG
/// into the rocket's frame.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MotorPlacement {
    pub r00: f64,
    pub r01: f64,
    pub r02: f64,
    pub r10: f64,
    pub r11: f64,
    pub r12: f64,
    pub r20: f64,
    pub r21: f64,
    pub r22: f64,
    pub tx: f64,
    pub ty: f64,
    pub tz: f64,
}

/// A RigidBody: a mass at its CG, with inertias about that CG.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MassBody {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    /// kg.
    pub mass: f64,
    pub ixx: f64,
    pub iyy: f64,
    pub izz: f64,
}

/// One motor's events on the motor timeline (s); infinite for an event that never comes.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MotorTimelineRow {
    pub ignition: f64,
    pub burnout: f64,
    pub ejection: f64,
}

/// The motors and the rocket at one time on the motor timeline: the front of `astra_motor_eval`'s output, which
/// `MotorEvalRow` rows (one per motor) and `PlacementEvalRow` rows (one per placement) follow.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MotorEvalResult {
    pub status: u32,
    pub motor_count: u32,
    pub placement_count: u32,
    pub reserved: u32,
    /// N: every active motor's thrust, before the pressure correction.
    pub thrust: f64,
    /// m²: FlightConditions.getThrustingNozzleExitArea.
    pub nozzle_area: f64,
    /// N: the thrust's air-pressure correction (calculateThrust).
    pub thrust_correction: f64,
    /// N: the thrust with its correction.
    pub thrust_force: f64,
    /// MassCalculator.calculateMotor for the status: the motors' CG, mass and inertias.
    pub motor_x: f64,
    pub motor_y: f64,
    pub motor_z: f64,
    pub motor_mass: f64,
    pub motor_ixx: f64,
    pub motor_iyy: f64,
    /// The structure plus the motors (RigidBody.add): the rocket's CG, mass and inertias.
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub mass: f64,
    pub ixx: f64,
    pub iyy: f64,
    /// kg·m²/s: computeJetDampingCoefficient at the rocket's CG.
    pub jet_damping: f64,
}

/// One motor at the evaluated time.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MotorEvalRow {
    /// THRUST_*: the ThrustState.
    pub state: u32,
    /// Nonzero when the mount's stage is active.
    pub active: u32,
    /// s: MotorClusterState.getMotorTime.
    pub motor_time: f64,
    /// N: MotorClusterState.getThrust, every copy.
    pub thrust: f64,
    /// kg and m: one motor's mass and CG from its front.
    pub each_mass: f64,
    pub each_cm_x: f64,
}

pub const THRUST_ARMED: u32 = 0;
pub const THRUST_THRUSTING: u32 = 1;
pub const THRUST_DELAYING: u32 = 2;
pub const THRUST_SPENT: u32 = 3;

/// One placement's cluster at the evaluated time: its CG in the rocket's frame and the mass of its copies.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PlacementEvalRow {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub mass: f64,
}

/// One active recovery device and its DeploymentConfiguration: what queues its RECOVERY_DEVICE_DEPLOYMENT.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RecoveryEntry {
    /// DEPLOY_*: DeploymentConfiguration.getDeployEvent.
    pub deploy_event: u32,
    /// The part-table index of the device's stage or pod set (RocketComponent.getAssembly).
    pub assembly: u32,
    /// The device's stage number.
    pub stage: u32,
    /// The device's copies in the active instance map (InstanceMap.count).
    pub instances: u32,
    /// The device's row in the launch model's recovery table, which names it in every stage set.
    pub id: u32,
    /// RecoveryDevice.isDrogue.
    pub drogue: u32,
    /// Nonzero when an active device of the device's stage is a drogue that ever deploys.
    pub stage_has_drogue: u32,
    pub reserved: u32,
    /// s: getDeployDelay.
    pub deploy_delay: f64,
    /// m above the launch site: getDeployAltitude.
    pub deploy_altitude: f64,
    /// RecoveryDevice.getCD.
    pub cd: f64,
    /// m²: RecoveryDevice.getArea.
    pub area: f64,
}

pub const DEPLOY_LAUNCH: u32 = 0;
pub const DEPLOY_EJECTION: u32 = 1;
pub const DEPLOY_APOGEE: u32 = 2;
pub const DEPLOY_ALTITUDE: u32 = 3;
pub const DEPLOY_LOWER_STAGE_SEPARATION: u32 = 4;
pub const DEPLOY_NEVER: u32 = 5;

/// One active fin set as getDampingMultiplier reads it.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DampingFin {
    /// min(fin count, 4).
    pub fins: f64,
    /// m²: one fin's planform area (FinSet.getPlanformArea).
    pub planform_area: f64,
    /// m from the nose tip: the first copy's midchord (FinSetCalc.getMidchordPos, made absolute).
    pub midchord_x: f64,
}

/// A flight's conditions (OpenRocketEngine.buildConditions, with the facade's defaults applied by the front end).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FlightOptions {
    /// GEODETIC_*.
    pub geodetic: u32,
    /// GRAVITY_*.
    pub gravity_model: u32,
    /// ATMOSPHERE_*.
    pub atmosphere: u32,
    /// The atmosphere profile's levels (ATMOSPHERE_PROFILE); the first `FlightLevel` rows.
    pub atmosphere_level_count: u32,
    /// The wind's levels, after the atmosphere's; 0 flies a single pink-noise wind.
    pub wind_level_count: u32,
    /// Nonzero when wind level altitudes are above the launch site rather than sea level.
    pub wind_agl: u32,
    /// The random seed, an int's bits.
    pub random_seed: u32,
    /// STEPPER_*.
    pub stepper: u32,
    /// Nonzero for the guide-aware rod clearance: the guide is left where the last guide leaves the rod.
    pub guide_aware: u32,
    /// The drag lookup table's rows (`FlightTableRow`, after the levels); 0 flies the calculated drag.
    pub drag_row_count: u32,
    /// Nonzero when the drag table has an angle of attack column.
    pub drag_has_aoa: u32,
    /// The stability lookup table's rows, after the drag table's; 0 flies the calculated stability.
    pub stability_row_count: u32,
    pub stability_has_aoa: u32,
    /// Nonzero when an `ExpressionSet` follows the rule rows: the custom expressions the flight calculates.
    pub expressions: u32,
    /// Nonzero for desktop's AirStart extension: the flight starts at `air_start_altitude` and `air_start_velocity`.
    /// astra's own: the OpenRocket backends never fly it.
    pub air_start: u32,
    /// Nonzero for desktop's StopSimulation extension: the flight ends once its time reaches `stop_time` or its steps,
    /// counted over every branch, reach `stop_step`. astra's own.
    pub stop_simulation: u32,
    pub stop_step: u32,
    /// The event rules' rows (`FlightRule`, after the table rows). astra's own.
    pub rule_count: u32,
    /// Nonzero for desktop's RollControl extension: a PI controller turns the model's control fin set (its
    /// `ModelHeader.control_fin_row`) toward `roll_set_point` from `roll_start_time`. astra's own.
    pub roll_control: u32,
    pub roll_reserved: u32,
    /// m.
    pub rod_length: f64,
    /// rad from vertical.
    pub rod_angle: f64,
    /// rad, a compass heading.
    pub rod_direction: f64,
    /// Degrees.
    pub launch_latitude: f64,
    pub launch_longitude: f64,
    /// m above sea level.
    pub launch_altitude: f64,
    /// K, Pa and a fraction: the launch site's conditions (ATMOSPHERE_SITE).
    pub temperature: f64,
    pub pressure: f64,
    pub relative_humidity: f64,
    /// m/s² (GRAVITY_CONSTANT).
    pub constant_gravity: f64,
    /// rad: the most the rocket may turn in one step.
    pub max_angle_step: f64,
    /// s.
    pub time_step: f64,
    pub max_time: f64,
    /// m/s, m/s and rad: the single wind's average, standard deviation and direction.
    pub wind_average: f64,
    pub wind_std_deviation: f64,
    pub wind_direction: f64,
    /// m/s: the deployment speeds the recovery warnings compare against (getRecoverySpeedWarning, then the main
    /// chute's high and low limits when its stage has a drogue).
    pub recovery_speed_warning: f64,
    pub main_high_speed_warning: f64,
    pub main_low_speed_warning: f64,
    /// m/s: the rail exit probe's speed (RailSpeedProbe), which ends the flight once reached; NaN for no probe.
    pub rail_probe_speed: f64,
    /// m above the launch site and m/s along the rocket's axis: AirStart's start (getLaunchAltitude,
    /// getLaunchVelocity).
    pub air_start_altitude: f64,
    pub air_start_velocity: f64,
    /// s: StopSimulation's time, a whole number as its config's getInt reads it.
    pub stop_time: f64,
    /// RollControl's config: s, rad/s, rad/s, rad, and the proportional and integral gains.
    pub roll_start_time: f64,
    pub roll_set_point: f64,
    pub roll_fin_rate: f64,
    pub roll_max_fin_angle: f64,
    pub roll_kp: f64,
    pub roll_ki: f64,
}

/// One event rule, astra's own: when its event happens or its condition first holds once the rocket has left the
/// launch guide, its action, in every branch, once per branch.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FlightRule {
    /// RULE_*.
    pub action: u32,
    /// RULE_STOP: the EVENT_* it stops at.
    pub event: u32,
    /// RULE_IGNITE: the stage number whose motors it lights; RULE_DEPLOY: the device's recovery id.
    pub target: u32,
    /// RULE_ALTITUDE or RULE_SPEED: what the condition reads (RULE_IGNITE, RULE_DEPLOY).
    pub quantity: u32,
    /// RULE_ABOVE or RULE_BELOW.
    pub comparison: u32,
    pub reserved: u32,
    /// m above the launch site, or m/s.
    pub value: f64,
    /// s after the condition holds.
    pub delay: f64,
}

/// A rule's action: end the flight at an event, light a stage's motors, or deploy a recovery device. A stage or device
/// a rule names no longer follows its own configured ignition or deployment.
pub const RULE_STOP: u32 = 0;
pub const RULE_IGNITE: u32 = 1;
pub const RULE_DEPLOY: u32 = 2;
/// What a rule's condition reads: the altitude above the launch site, or the total speed.
pub const RULE_ALTITUDE: u32 = 0;
pub const RULE_SPEED: u32 = 1;
pub const RULE_ABOVE: u32 = 0;
pub const RULE_BELOW: u32 = 1;

/// RK4SimulationStepper.
pub const STEPPER_RK4: u32 = 0;
/// RK6SimulationStepper.
pub const STEPPER_RK6: u32 = 1;

/// One lookup table row: Mach number, angle of attack in degrees (0 when the table has none), and its values (cd; or
/// cn, cm and cp in m), in the table's order.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FlightTableRow {
    pub mach: f64,
    pub aoa: f64,
    pub a: f64,
    pub b: f64,
    pub c: f64,
}

pub const GEODETIC_FLAT: u32 = 0;
pub const GEODETIC_SPHERICAL: u32 = 1;
pub const GEODETIC_WGS84: u32 = 2;

pub const GRAVITY_WGS: u32 = 0;
pub const GRAVITY_CONSTANT: u32 = 1;

/// `new ExtendedISAModel()`.
pub const ATMOSPHERE_STANDARD: u32 = 0;
/// `new ExtendedISAModel(altitude, temperature, pressure, humidity)` at the launch site.
pub const ATMOSPHERE_SITE: u32 = 1;
/// The facade's AtmosphereProfile over the atmosphere levels.
pub const ATMOSPHERE_PROFILE: u32 = 2;

/// One atmosphere level (altitude m, temperature K, pressure Pa, relative humidity) or one wind level (altitude m,
/// speed m/s, direction rad, standard deviation m/s).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FlightLevel {
    pub altitude: f64,
    pub a: f64,
    pub b: f64,
    pub c: f64,
}

/// The custom expressions a flight calculates (CustomExpressionSimulationListener's list), each compiled by the front end
/// into postfix ops (`ExpressionOp`) over the formula's constants, the flight's types and its index and range parts.
/// Its `ExpressionEntry` rows, `ExpressionPart` rows, `ExpressionOp` rows and `f64` constants follow it, in that order.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ExpressionSet {
    pub expression_count: u32,
    pub part_count: u32,
    pub op_count: u32,
    pub constant_count: u32,
}

/// One expression: its formula's ops and its parts (the `x[...]` it reads), each a run of the set's rows.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ExpressionEntry {
    pub op_offset: u32,
    pub op_count: u32,
    pub part_offset: u32,
    pub part_count: u32,
}

/// One index (`x[t]`, an IndexExpression) or range (`x[a:b]`, a RangeExpression) of an expression: the series it reads
/// (`series_kind` is OP_BUILTIN, OP_EXPRESSION or OP_UNKNOWN, with `series` the type) and its formulas' ops, the index's
/// or the range's start, then the range's end.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ExpressionPart {
    /// PART_*.
    pub kind: u32,
    pub series_kind: u32,
    pub series: u32,
    pub op_offset: u32,
    pub op_count: u32,
    pub end_offset: u32,
    pub end_count: u32,
    pub reserved: u32,
}

/// One postfix step: OP_* and its argument (a constant, a type, an expression, a part or a function, by index).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ExpressionOp {
    pub code: u32,
    pub arg: u32,
}

/// Pushes the constant `arg`.
pub const OP_NUMBER: u32 = 0;
/// Pushes the built-in type `arg` (EXPRESSION_SYMBOLS' order) at the branch's last point, unknown while the branch
/// lacks it.
pub const OP_BUILTIN: u32 = 1;
/// Pushes the flight's expression `arg` at the branch's last point.
pub const OP_EXPRESSION: u32 = 2;
/// Pushes an unknown value: a type no branch has, or a part an index never sets.
pub const OP_UNKNOWN: u32 = 3;
/// Pushes the expression's part `arg`.
pub const OP_PART: u32 = 4;
/// Applies exp4j's function `arg` (FUNCTION_*) to the top.
pub const OP_FUNCTION: u32 = 5;
/// Applies OpenRocket's function `arg` (CUSTOM_*) to its arguments on the top.
pub const OP_CUSTOM: u32 = 6;
pub const OP_ADD: u32 = 7;
pub const OP_SUBTRACT: u32 = 8;
pub const OP_MULTIPLY: u32 = 9;
pub const OP_DIVIDE: u32 = 10;
pub const OP_MODULO: u32 = 11;
pub const OP_POWER: u32 = 12;
/// The sign `-` (exp4j's `#`).
pub const OP_NEGATE: u32 = 13;

/// FunctionToken's functions.
pub const FUNCTION_ABS: u32 = 0;
pub const FUNCTION_ACOS: u32 = 1;
pub const FUNCTION_ASIN: u32 = 2;
pub const FUNCTION_ATAN: u32 = 3;
pub const FUNCTION_CBRT: u32 = 4;
pub const FUNCTION_CEIL: u32 = 5;
pub const FUNCTION_COS: u32 = 6;
pub const FUNCTION_COSH: u32 = 7;
pub const FUNCTION_EXP: u32 = 8;
pub const FUNCTION_EXPM1: u32 = 9;
pub const FUNCTION_FLOOR: u32 = 10;
pub const FUNCTION_ROUND: u32 = 11;
pub const FUNCTION_RANDOM: u32 = 12;
pub const FUNCTION_LOG: u32 = 13;
pub const FUNCTION_SIN: u32 = 14;
pub const FUNCTION_SINH: u32 = 15;
pub const FUNCTION_SQRT: u32 = 16;
pub const FUNCTION_TAN: u32 = 17;
pub const FUNCTION_TANH: u32 = 18;
pub const FUNCTION_LOG10: u32 = 19;

/// Functions.getAllFunction's functions, each taking its own count of arguments.
pub const CUSTOM_MEAN: u32 = 0;
pub const CUSTOM_MIN: u32 = 1;
pub const CUSTOM_MAX: u32 = 2;
pub const CUSTOM_VAR: u32 = 3;
pub const CUSTOM_STDEV: u32 = 4;
pub const CUSTOM_RMS: u32 = 5;
pub const CUSTOM_LCLIP: u32 = 6;
pub const CUSTOM_UCLIP: u32 = 7;
pub const CUSTOM_BINF: u32 = 8;
pub const CUSTOM_TRAPZ: u32 = 9;
pub const CUSTOM_TNEAR: u32 = 10;

/// An IndexExpression: the series at the time its formula gives.
pub const PART_INDEX: u32 = 0;
/// A RangeExpression: the series' samples from its start to its end.
pub const PART_RANGE: u32 = 1;

/// A batch's expression figures: the largest and smallest value of the first branch, its last value, its value at
/// the point FlightData takes as apogee (the first whose altitude equals the highest within MathUtil.EPSILON), and its
/// value at the branch's first burnout, recovery device deployment or stage separation, interpolated at the event's
/// time. The event-based ones are astra's own; the OpenRocket backends refuse them.
pub const REDUCE_MAX: u32 = 0;
pub const REDUCE_MIN: u32 = 1;
pub const REDUCE_FINAL: u32 = 2;
pub const REDUCE_APOGEE: u32 = 3;
pub const REDUCE_BURNOUT: u32 = 4;
pub const REDUCE_DEPLOYMENT: u32 = 5;
pub const REDUCE_SEPARATION: u32 = 6;

/// A built-in type no branch has: OpenRocket never stores the yaw damping moment coefficient.
pub const STORED_NEVER: u32 = u32::MAX;

/// One built-in type an expression reads: its symbol, its column of a point, and the STORED_* parts a branch must have
/// stored to have it (0: the status stores it at every point; STORED_NEVER: no branch has it).
pub type ExpressionType = (&'static str, fn(&FlightRow) -> f64, u32);

/// The built-in types an expression reads: FlightDataType.ALL_TYPES' order, which is the order a `[` tries them in,
/// then `tc`, the computation time. OP_BUILTIN's argument indexes this list; EXPRESSION_SYMBOLS is its symbols.
pub const EXPRESSION_TYPES: [ExpressionType; 71] = [
    ("t", |r| r.time, 0),
    ("h", |r| r.altitude, 0),
    ("ha", |r| r.altitude_above_sea, 0),
    ("Vz", |r| r.velocity_z, 0),
    ("Az", |r| r.acceleration_z, STORED_ACCELERATION),
    ("Abz", |r| r.acceleration_body_z, STORED_ACCELERATION),
    ("Vt", |r| r.velocity_total, 0),
    ("At", |r| r.acceleration_total, STORED_ACCELERATION),
    ("Px", |r| r.position_x, 0),
    ("Ax", |r| r.acceleration_x, STORED_ACCELERATION),
    ("Abx", |r| r.acceleration_body_x, STORED_ACCELERATION),
    ("Py", |r| r.position_y, 0),
    ("Ay", |r| r.acceleration_y, STORED_ACCELERATION),
    ("Aby", |r| r.acceleration_body_y, STORED_ACCELERATION),
    ("Pl", |r| r.position_xy, 0),
    ("θl", |r| r.position_direction, 0),
    ("Vl", |r| r.velocity_xy, 0),
    ("Al", |r| r.acceleration_xy, STORED_ACCELERATION),
    ("φ", |r| r.latitude, 0),
    ("λ", |r| r.longitude, 0),
    ("g", |r| r.gravity, STORED_DATA),
    ("α", |r| r.aoa, STORED_CONDITIONS),
    ("dΦ", |r| r.roll_rate, STORED_CONDITIONS),
    ("dθ", |r| r.pitch_rate, STORED_CONDITIONS),
    ("dΨ", |r| r.yaw_rate, STORED_CONDITIONS),
    ("m", |r| r.mass, STORED_MASS),
    ("mp", |r| r.motor_mass, STORED_MOTOR_MASS),
    ("Il", |r| r.longitudinal_inertia, STORED_MASS),
    ("Ir", |r| r.rotational_inertia, STORED_MASS),
    ("Cp", |r| r.cp_location, STORED_PAST_GUIDE),
    ("Cg", |r| r.cg_location, STORED_MASS),
    ("S", |r| r.stability, STORED_STABILITY),
    ("M", |r| r.mach_number, STORED_CONDITIONS),
    ("R", |r| r.reynolds_number, STORED_CONDITIONS),
    ("Ft", |r| r.thrust_force, STORED_DATA),
    ("Twr", |r| r.thrust_weight_ratio, STORED_MASS),
    ("Fd", |r| r.drag_force, STORED_DATA),
    ("Cd", |r| r.drag_coeff, STORED_FORCES),
    ("Cda", |r| r.axial_drag_coeff, STORED_FORCES),
    ("Cdf", |r| r.friction_drag_coeff, STORED_FORCES),
    ("Cdp", |r| r.pressure_drag_coeff, STORED_FORCES),
    ("Cdb", |r| r.base_drag_coeff, STORED_FORCES),
    ("Cn", |r| r.normal_force_coeff, STORED_PAST_GUIDE),
    ("CNα", |r| r.cna, STORED_PAST_GUIDE),
    ("Cθ", |r| r.pitch_moment_coeff, STORED_STABILITY),
    ("CτΨ", |r| r.yaw_moment_coeff, STORED_STABILITY),
    ("Cτs", |r| r.side_force_coeff, STORED_PAST_GUIDE),
    ("CτΦ", |r| r.roll_moment_coeff, STORED_PAST_GUIDE),
    ("CfΦ", |r| r.roll_forcing_coeff, STORED_PAST_GUIDE),
    ("CζΦ", |r| r.roll_damping_coeff, STORED_PAST_GUIDE),
    ("Cζθ", |r| r.pitch_damping_moment_coeff, STORED_PAST_GUIDE),
    ("CζΨ", |_| f64::NAN, STORED_NEVER),
    ("Cdm", |r| r.damping_moment_coeff, STORED_DATA),
    (
        "Cdm_aero",
        |r| r.damping_moment_coeff_aerodynamic,
        STORED_DATA,
    ),
    (
        "Cdm_prop",
        |r| r.damping_moment_coeff_propulsive,
        STORED_DATA,
    ),
    ("Ccm", |r| r.corrective_moment_coeff, STORED_DATA),
    ("ζ", |r| r.damping_ratio, STORED_DATA),
    ("ωn", |r| r.natural_frequency, STORED_DATA),
    ("Ac", |r| r.coriolis_acceleration, STORED_CORIOLIS),
    ("Lr", |r| r.reference_length, STORED_CONDITIONS),
    ("Ar", |r| r.reference_area, STORED_CONDITIONS),
    ("Θ", |r| r.orientation_theta, 0),
    ("Φ", |r| r.orientation_phi, 0),
    ("Vw", |r| r.wind_velocity, STORED_DATA),
    ("θw", |r| r.wind_direction, STORED_DATA),
    ("T", |r| r.air_temperature, STORED_CONDITIONS),
    ("P", |r| r.air_pressure, STORED_CONDITIONS),
    ("ρ", |r| r.air_density, STORED_CONDITIONS),
    ("Vs", |r| r.speed_of_sound, STORED_CONDITIONS),
    ("dt", |r| r.time_step, STORED_DATA),
    // astra's own clock (SimulationStatus.storeData's computation time), recorded at every point.
    ("tc", |r| r.computation_time, 0),
];

/// EXPRESSION_TYPES' symbols, in its order: what the front end parses a formula's variables against.
pub const EXPRESSION_SYMBOLS: [&str; EXPRESSION_TYPES.len()] = {
    let mut out = [""; EXPRESSION_TYPES.len()];
    let mut i = 0;
    while i < out.len() {
        out[i] = EXPRESSION_TYPES[i].0;
        i += 1;
    }
    out
};

/// The replay of a recorded branch through the expressions (`astra_expression_replay`, for comparing the evaluator
/// with OpenRocket's on OpenRocket's own data): beside each `FlightRow`, which STORED_* parts it stored, whether the
/// listener ran while it was the branch's last point, and its time step then.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ReplayPoint {
    pub stored: u32,
    pub posted: u32,
    pub time_step: f64,
}

/// The front of a replay's answer (`astra_expression_replay`), which the expressions' values follow, an `f64` per
/// point and expression, point by point.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ReplayHeader {
    /// 1 when the listener ran at all.
    pub ran: u32,
    /// The expressions replayed: the values hold this many per point.
    pub expression_count: u32,
}

/// The front of a flight's answer: how its first branch ended, the counts, and FlightData.calculateInterestingValues'
/// figures over what the first branch recorded (NaN where it did not get that far).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FlightHeader {
    pub status: u32,
    /// END_*.
    pub end: u32,
    /// ABORT_* when the flight ended in a SIM_ABORT.
    pub abort_cause: u32,
    /// Every branch's rows and events together.
    pub row_count: u32,
    pub event_count: u32,
    /// The branches, in the order OpenRocket adds them to FlightData: the first is the rocket flown on.
    pub branch_count: u32,
    /// The flight's WarningSet, in the order its warnings were added.
    pub warning_count: u32,
    /// FAIL_* when the status is STATUS_FLIGHT_FAILED: which check stopped the flight.
    pub failure: u32,
    /// The custom expressions calculated: each branch's values hold this many per row.
    pub expression_count: u32,
    pub reserved: u32,
    /// s: the simulation time the flight stopped at.
    pub end_time: f64,
    pub max_altitude: f64,
    pub max_velocity: f64,
    pub max_acceleration: f64,
    pub max_mach: f64,
    pub time_to_apogee: f64,
    pub flight_time: f64,
    pub ground_hit_velocity: f64,
    pub launch_rod_velocity: f64,
    pub deployment_velocity: f64,
    pub optimum_delay: f64,
    /// m: the rail exit probe's rod length, NaN when the flight has no probe or the probe found none.
    pub rail_length: f64,
    /// The value a failed check printed (FAIL_BACKWARDS: the step) or the vector it printed.
    pub failure_x: f64,
    pub failure_y: f64,
    pub failure_z: f64,
    /// The weight of the coordinate a failed check printed (FAIL_NAN_MOTOR_CG: the motors' mass), NaN for the others.
    pub failure_w: f64,
}

/// BasicEventSimulationEngine.checkNaN: a NaN in the rocket's state after a step.
pub const FAIL_NAN_RESULT: u32 = 1;
/// A speed, distance or rotation past 1e9 after a step.
pub const FAIL_VALUES_TOO_LARGE: u32 = 2;
/// A negative time step.
pub const FAIL_BACKWARDS: u32 = 3;
/// checkNaN of the air pressure, the air temperature, the thrust or the time step.
pub const FAIL_NAN_PRESSURE: u32 = 4;
pub const FAIL_NAN_TEMPERATURE: u32 = 5;
pub const FAIL_NAN_THRUST: u32 = 6;
pub const FAIL_NAN_TIME_STEP: u32 = 7;
/// checkNaN of the wind, then of an RK evaluation's acceleration, angular acceleration, velocity and rotation: each
/// prints the vector.
pub const FAIL_NAN_WIND: u32 = 8;
pub const FAIL_NAN_ACCELERATION: u32 = 9;
pub const FAIL_NAN_ANGULAR_ACCELERATION: u32 = 10;
pub const FAIL_NAN_VELOCITY: u32 = 11;
pub const FAIL_NAN_ROTATION: u32 = 12;
/// calculateStructureMass' checkNaN of the structure's CG (printed: the stage set flown is in the failure's x, so the
/// front end prints the CG it compiled for that set), then of its longitudinal and rotational inertias.
pub const FAIL_NAN_STRUCTURE_CG: u32 = 13;
pub const FAIL_NAN_STRUCTURE_LONGITUDINAL_INERTIA: u32 = 14;
pub const FAIL_NAN_STRUCTURE_ROTATIONAL_INERTIA: u32 = 15;
/// calculateMotorMass' checkNaN of the motors' CG (printed: x, y, z and the weight in the failure's w), then of their
/// longitudinal and rotational inertias.
pub const FAIL_NAN_MOTOR_CG: u32 = 16;
pub const FAIL_NAN_MOTOR_LONGITUDINAL_INERTIA: u32 = 17;
pub const FAIL_NAN_MOTOR_ROTATIONAL_INERTIA: u32 = 18;

/// One branch of a flight (a FlightDataBranch): the stage it is named for, how it ended, and its counts. Its rows and
/// events follow the previous branch's.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FlightBranchRow {
    /// The topmost active stage for the first branch, the separated stage for the others; NO_STAGE for none.
    pub stage: u32,
    /// END_*.
    pub end: u32,
    pub abort_cause: u32,
    pub row_count: u32,
    pub event_count: u32,
    /// 1 when the branch has the expressions' types (the listener ran in it, or in the branch it was copied from at
    /// its separation): only then are its expression values series of its own.
    pub expressions: u32,
    /// s: the simulation time the branch stopped at.
    pub end_time: f64,
}

/// One warning of the flight's WarningSet: its kind, what it names, and the figure its text carries.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FlightWarningRow {
    /// WARN_*.
    pub kind: u32,
    /// WARN_LISTED: the front end's warning row; the speed warnings: the device's recovery id; WARN_EVENT_AFTER_LANDING:
    /// the event's EVENT_* type; WARN_EMPTY_BRANCH: the branch's stage.
    pub source: u32,
    /// rad for WARN_LARGE_AOA, m/s for the speed warnings, else NaN.
    pub value: f64,
}

/// A warning from the front end's list (`ModelWarning`): checkGeometry's and the aerodynamic calculation's.
pub const WARN_LISTED: u32 = 0;
pub const WARN_NO_RECOVERY_DEVICE: u32 = 1;
pub const WARN_DROGUE_WITHOUT_MAIN: u32 = 2;
pub const WARN_LARGE_AOA: u32 = 3;
pub const WARN_SEPARATION_ORDER: u32 = 4;
pub const WARN_EARLY_SEPARATION: u32 = 5;
pub const WARN_RECOVERY_LAUNCH_ROD: u32 = 6;
pub const WARN_RECOVERY_HIGH_SPEED: u32 = 7;
pub const WARN_MAIN_HIGH_SPEED: u32 = 8;
pub const WARN_MAIN_LOW_SPEED: u32 = 9;
pub const WARN_EVENT_AFTER_LANDING: u32 = 10;
/// Added to the flight's set with no SIM_WARN event.
pub const WARN_EMPTY_BRANCH: u32 = 11;
/// astra's own: a stage separated while a motor in it, or in a stage below it, was still burning. OpenRocket does not
/// make this check.
pub const WARN_SEPARATION_UNDER_THRUST: u32 = 12;

/// The flight ended on the ground (SIMULATION_END after GROUND_HIT).
pub const END_GROUND: u32 = 0;
/// SIMULATION_END at the maximum simulation time.
pub const END_MAX_TIME: u32 = 1;
/// A SIM_ABORT.
pub const END_ABORT: u32 = 2;

pub const ABORT_NO_MOTORS_DEFINED: u32 = 0;
pub const ABORT_NO_LIFTOFF: u32 = 1;
pub const ABORT_NO_MOTORS_FIRED: u32 = 2;
pub const ABORT_ACTIVE_LENGTH_ZERO: u32 = 3;
pub const ABORT_NO_CP: u32 = 4;
pub const ABORT_ACTIVE_MASS_ZERO: u32 = 5;
pub const ABORT_TUMBLE_UNDER_THRUST: u32 = 6;
pub const ABORT_DEPLOY_UNDER_THRUST: u32 = 7;
pub const ABORT_NO_ACTIVE_STAGES: u32 = 8;

/// One recorded point of the flight: every FlightDataType a flight stores, in SI units and radians, NaN where the
/// flight stored nothing at that point.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FlightRow {
    pub time: f64,
    pub altitude: f64,
    pub altitude_above_sea: f64,
    pub velocity_z: f64,
    pub velocity_total: f64,
    pub acceleration_z: f64,
    pub acceleration_x: f64,
    pub acceleration_y: f64,
    pub acceleration_body_x: f64,
    pub acceleration_body_y: f64,
    pub acceleration_body_z: f64,
    pub acceleration_total: f64,
    pub position_x: f64,
    pub position_y: f64,
    pub position_xy: f64,
    pub position_direction: f64,
    pub velocity_xy: f64,
    pub acceleration_xy: f64,
    /// Degrees.
    pub latitude: f64,
    pub longitude: f64,
    pub aoa: f64,
    pub roll_rate: f64,
    pub pitch_rate: f64,
    pub yaw_rate: f64,
    pub orientation_theta: f64,
    pub orientation_phi: f64,
    pub mass: f64,
    pub motor_mass: f64,
    pub longitudinal_inertia: f64,
    pub rotational_inertia: f64,
    pub gravity: f64,
    pub cp_location: f64,
    pub cg_location: f64,
    /// Calibers.
    pub stability: f64,
    pub damping_ratio: f64,
    pub natural_frequency: f64,
    pub mach_number: f64,
    pub reynolds_number: f64,
    pub thrust_force: f64,
    pub thrust_correction: f64,
    pub thrust_weight_ratio: f64,
    pub drag_force: f64,
    pub drag_coeff: f64,
    pub friction_drag_coeff: f64,
    pub pressure_drag_coeff: f64,
    pub base_drag_coeff: f64,
    pub axial_drag_coeff: f64,
    pub normal_force_coeff: f64,
    pub cna: f64,
    pub pitch_moment_coeff: f64,
    pub yaw_moment_coeff: f64,
    pub side_force_coeff: f64,
    pub roll_moment_coeff: f64,
    pub roll_forcing_coeff: f64,
    pub roll_damping_coeff: f64,
    pub pitch_damping_moment_coeff: f64,
    pub damping_moment_coeff: f64,
    pub damping_moment_coeff_aerodynamic: f64,
    pub damping_moment_coeff_propulsive: f64,
    pub corrective_moment_coeff: f64,
    pub wind_velocity: f64,
    pub wind_direction: f64,
    pub air_temperature: f64,
    pub air_pressure: f64,
    pub air_density: f64,
    pub speed_of_sound: f64,
    pub reference_length: f64,
    pub reference_area: f64,
    pub time_step: f64,
    pub coriolis_acceleration: f64,
    /// Seconds of host clock since the flight began (SimulationStatus.storeData's computation time), which only a
    /// custom expression reads (`tc`): wall-clock, so no two runs agree. NaN in a flight none of whose expressions
    /// reads it, which reads no clock.
    pub computation_time: f64,
}

/// The parts of a point DataStore.storeData stores, a bit each, which the custom expressions read through (a branch
/// has a type once it has stored it at any of its points): storeData ran (thrust, gravity, drag force, wind, time step,
/// the damping figures), and each part it stores only when it has it. A replay (ReplayPoint) names them too.
pub const STORED_DATA: u32 = 1;
pub const STORED_CORIOLIS: u32 = 2;
pub const STORED_ACCELERATION: u32 = 4;
pub const STORED_MASS: u32 = 8;
pub const STORED_MOTOR_MASS: u32 = 16;
pub const STORED_CONDITIONS: u32 = 32;
pub const STORED_FORCES: u32 = 64;
/// The CP and the force and moment coefficients, stored once the launch guide is cleared.
pub const STORED_PAST_GUIDE: u32 = 128;
/// The stability and the pitch and yaw moments, which need the mass and the conditions as well.
pub const STORED_STABILITY: u32 = 256;

/// One recorded flight event, in the order the flight handled it.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FlightEventRow {
    /// EVENT_*: FlightEvent.Type.
    pub kind: u32,
    /// SOURCE_*: what the event came from.
    pub source: u32,
    /// The motor, stage or recovery device `source` names; for a SIM_WARN, its warning's row.
    pub index: u32,
    pub reserved: u32,
    pub time: f64,
}

pub const EVENT_LAUNCH: u32 = 0;
pub const EVENT_IGNITION: u32 = 1;
pub const EVENT_LIFTOFF: u32 = 2;
pub const EVENT_LAUNCHROD: u32 = 3;
pub const EVENT_BURNOUT: u32 = 4;
pub const EVENT_EJECTION_CHARGE: u32 = 5;
pub const EVENT_STAGE_SEPARATION: u32 = 6;
pub const EVENT_APOGEE: u32 = 7;
pub const EVENT_RECOVERY_DEVICE_DEPLOYMENT: u32 = 8;
pub const EVENT_GROUND_HIT: u32 = 9;
pub const EVENT_SIMULATION_END: u32 = 10;
pub const EVENT_ALTITUDE: u32 = 11;
pub const EVENT_TUMBLE: u32 = 12;
pub const EVENT_SIM_WARN: u32 = 13;
pub const EVENT_SIM_ABORT: u32 = 14;
pub const EVENT_EXCEPTION: u32 = 15;

pub const SOURCE_NONE: u32 = 0;
pub const SOURCE_ROCKET: u32 = 1;
/// A loaded motor's mount; `index` is the motor.
pub const SOURCE_MOUNT: u32 = 2;
/// A stage; `index` is its stage number.
pub const SOURCE_STAGE: u32 = 3;
/// A recovery device; `index` is its recovery id, its row in the launch model's recovery table.
pub const SOURCE_DEVICE: u32 = 4;

/// What `astra_check_model` reports back: the status, and the header as the kernel read it.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CheckResult {
    pub status: u32,
    pub layout_version: u32,
    pub component_count: u32,
    pub stage_count: u32,
    pub reference_length: f64,
    pub reference_area: f64,
    pub instance_count: u32,
    pub body_count: u32,
    pub fin_count: u32,
    pub tube_fin_count: u32,
}

pub const STATUS_OK: u32 = 0;
pub const STATUS_TOO_SHORT: u32 = 1;
pub const STATUS_BAD_MAGIC: u32 = 2;
pub const STATUS_BAD_VERSION: u32 = 3;
/// An instance or part names a kind or table row the model does not have, or a model id is not in the registry.
pub const STATUS_BAD_INDEX: u32 = 4;
/// An output buffer is shorter than its answer (a sweep's, a table's, a batch's, the motors'); also a request buffer
/// shorter than its counts need (a sweep's points, a table's grid or rows).
pub const STATUS_SHORT_OUTPUT: u32 = 5;
/// A flight's options name a model the kernel does not have, or a value it refuses (an atmosphere or wind level).
pub const STATUS_BAD_OPTIONS: u32 = 6;
/// A flight's numbers ran out of range (NaN, or a speed or distance past 1e9).
pub const STATUS_FLIGHT_FAILED: u32 = 7;
/// A batch's samples buffer is shorter than its counts need, or a row points outside it.
pub const STATUS_BAD_BATCH: u32 = 8;

/// The front of a batch's samples buffer: how many samples, how many compiled models they fly, which figures to record.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BatchHeader {
    pub sample_count: u32,
    pub model_count: u32,
    /// BATCH_* bits: the summary figures every sample records; the rest stay NaN.
    pub metrics: u32,
    /// The expressions every sample's options calculate, each reduced to one figure (its REDUCE_* code follows the
    /// sample rows).
    pub expression_count: u32,
}

/// One compiled flight model (the stage sets' models, the launch configuration's first) in the models buffer.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BatchModel {
    /// Bytes from the front of the models buffer.
    pub offset: u32,
    pub length: u32,
}

/// One sample: the model it flies, its FlightOptions buffer and, when it asks for the rail exit probe, the probe
/// flight's; offsets are bytes from the front of the samples buffer.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BatchSample {
    pub model: u32,
    pub options_offset: u32,
    pub options_length: u32,
    pub probe_offset: u32,
    /// 0 for a sample with no probe flight.
    pub probe_length: u32,
    pub reserved: u32,
}

/// One sample's answer: the status and failed check as a flight's header gives them (the probe flight's when the
/// flight answered and its probe did not), and the figures asked for, FlightHeader's.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BatchResultRow {
    pub status: u32,
    /// FAIL_* when the status is STATUS_FLIGHT_FAILED.
    pub failure: u32,
    /// 1 when the summary streamed as the sample flew needed a point it no longer kept, so the sample was flown again
    /// with every point recorded.
    pub flown_again: u32,
    pub reserved: u32,
    pub failure_x: f64,
    pub failure_y: f64,
    pub failure_z: f64,
    pub failure_w: f64,
    pub max_altitude: f64,
    pub max_velocity: f64,
    pub max_acceleration: f64,
    pub max_mach: f64,
    pub time_to_apogee: f64,
    pub flight_time: f64,
    pub ground_hit_velocity: f64,
    pub launch_rod_velocity: f64,
    pub deployment_velocity: f64,
    pub optimum_delay: f64,
}

/// BatchHeader.metrics: one bit per summary figure.
pub const BATCH_MAX_ALTITUDE: u32 = 1;
pub const BATCH_MAX_VELOCITY: u32 = 2;
pub const BATCH_MAX_ACCELERATION: u32 = 4;
pub const BATCH_MAX_MACH: u32 = 8;
pub const BATCH_TIME_TO_APOGEE: u32 = 16;
pub const BATCH_FLIGHT_TIME: u32 = 32;
pub const BATCH_GROUND_HIT_VELOCITY: u32 = 64;
pub const BATCH_LAUNCH_ROD_VELOCITY: u32 = 128;
pub const BATCH_DEPLOYMENT_VELOCITY: u32 = 256;
pub const BATCH_OPTIMUM_DELAY: u32 = 512;

/// Bytes in an `f64`: each value in the `f64` tails of a buffer (a table grid's Mach numbers and angles, a flight's
/// expression values, a batch's expression figures, a replay's values).
pub const F64_BYTES: u32 = core::mem::size_of::<f64>() as u32;

/// The constants the TypeScript side needs, by name.
pub const CONSTANTS: &[(&str, u32)] = &[
    ("F64_BYTES", F64_BYTES),
    ("STATUS_OK", STATUS_OK),
    ("STATUS_TOO_SHORT", STATUS_TOO_SHORT),
    ("STATUS_BAD_MAGIC", STATUS_BAD_MAGIC),
    ("STATUS_BAD_VERSION", STATUS_BAD_VERSION),
    ("STATUS_BAD_INDEX", STATUS_BAD_INDEX),
    ("STATUS_SHORT_OUTPUT", STATUS_SHORT_OUTPUT),
    ("MODEL_ROGERS_KBF", MODEL_ROGERS_KBF),
    ("MODEL_SUPERSONIC_AERO", MODEL_SUPERSONIC_AERO),
    ("MODEL_STUBBY_NOSE_FLOOR", MODEL_STUBBY_NOSE_FLOOR),
    ("KIND_BODY", KIND_BODY),
    ("KIND_FIN", KIND_FIN),
    ("KIND_TUBE_FIN", KIND_TUBE_FIN),
    ("KIND_LUG", KIND_LUG),
    ("KIND_BUTTON", KIND_BUTTON),
    ("KIND_ASSEMBLY", KIND_ASSEMBLY),
    ("NOSE_NONE", NOSE_NONE),
    ("NOSE_CONICAL", NOSE_CONICAL),
    ("NOSE_OTHER", NOSE_OTHER),
    ("SHAPE_CONICAL", SHAPE_CONICAL),
    ("SHAPE_OGIVE", SHAPE_OGIVE),
    ("SHAPE_ELLIPSOID", SHAPE_ELLIPSOID),
    ("SHAPE_POWER", SHAPE_POWER),
    ("SHAPE_PARABOLIC", SHAPE_PARABOLIC),
    ("SHAPE_HAACK", SHAPE_HAACK),
    ("SHAPE_NONE", SHAPE_NONE),
    ("CROSS_SQUARE", CROSS_SQUARE),
    ("CROSS_ROUNDED", CROSS_ROUNDED),
    ("CROSS_AIRFOIL", CROSS_AIRFOIL),
    ("AIRFOIL_NONE", AIRFOIL_NONE),
    ("AIRFOIL_HEXAGONAL", AIRFOIL_HEXAGONAL),
    ("AIRFOIL_NACA", AIRFOIL_NACA),
    ("AIRFOIL_DOUBLEWEDGE", AIRFOIL_DOUBLEWEDGE),
    ("AIRFOIL_BICONVEX", AIRFOIL_BICONVEX),
    ("AIRFOIL_HEXBLUNTBASE", AIRFOIL_HEXBLUNTBASE),
    ("AIRFOIL_SINGLEWEDGE", AIRFOIL_SINGLEWEDGE),
    ("NO_STAGE", NO_STAGE),
    ("IGNITION_AUTOMATIC", IGNITION_AUTOMATIC),
    ("IGNITION_LAUNCH", IGNITION_LAUNCH),
    ("IGNITION_EJECTION_CHARGE", IGNITION_EJECTION_CHARGE),
    ("IGNITION_BURNOUT", IGNITION_BURNOUT),
    ("IGNITION_NEVER", IGNITION_NEVER),
    ("THRUST_ARMED", THRUST_ARMED),
    ("THRUST_THRUSTING", THRUST_THRUSTING),
    ("THRUST_DELAYING", THRUST_DELAYING),
    ("THRUST_SPENT", THRUST_SPENT),
    ("STATUS_BAD_OPTIONS", STATUS_BAD_OPTIONS),
    ("STATUS_FLIGHT_FAILED", STATUS_FLIGHT_FAILED),
    ("STATUS_BAD_BATCH", STATUS_BAD_BATCH),
    ("BATCH_MAX_ALTITUDE", BATCH_MAX_ALTITUDE),
    ("BATCH_MAX_VELOCITY", BATCH_MAX_VELOCITY),
    ("BATCH_MAX_ACCELERATION", BATCH_MAX_ACCELERATION),
    ("BATCH_MAX_MACH", BATCH_MAX_MACH),
    ("BATCH_TIME_TO_APOGEE", BATCH_TIME_TO_APOGEE),
    ("BATCH_FLIGHT_TIME", BATCH_FLIGHT_TIME),
    ("BATCH_GROUND_HIT_VELOCITY", BATCH_GROUND_HIT_VELOCITY),
    ("BATCH_LAUNCH_ROD_VELOCITY", BATCH_LAUNCH_ROD_VELOCITY),
    ("BATCH_DEPLOYMENT_VELOCITY", BATCH_DEPLOYMENT_VELOCITY),
    ("BATCH_OPTIMUM_DELAY", BATCH_OPTIMUM_DELAY),
    ("DEPLOY_LAUNCH", DEPLOY_LAUNCH),
    ("DEPLOY_EJECTION", DEPLOY_EJECTION),
    ("DEPLOY_APOGEE", DEPLOY_APOGEE),
    ("DEPLOY_ALTITUDE", DEPLOY_ALTITUDE),
    (
        "DEPLOY_LOWER_STAGE_SEPARATION",
        DEPLOY_LOWER_STAGE_SEPARATION,
    ),
    ("DEPLOY_NEVER", DEPLOY_NEVER),
    ("GEODETIC_FLAT", GEODETIC_FLAT),
    ("GEODETIC_SPHERICAL", GEODETIC_SPHERICAL),
    ("GEODETIC_WGS84", GEODETIC_WGS84),
    ("GRAVITY_WGS", GRAVITY_WGS),
    ("GRAVITY_CONSTANT", GRAVITY_CONSTANT),
    ("ATMOSPHERE_STANDARD", ATMOSPHERE_STANDARD),
    ("ATMOSPHERE_SITE", ATMOSPHERE_SITE),
    ("ATMOSPHERE_PROFILE", ATMOSPHERE_PROFILE),
    ("END_GROUND", END_GROUND),
    ("END_MAX_TIME", END_MAX_TIME),
    ("END_ABORT", END_ABORT),
    ("ABORT_NO_MOTORS_DEFINED", ABORT_NO_MOTORS_DEFINED),
    ("ABORT_NO_LIFTOFF", ABORT_NO_LIFTOFF),
    ("ABORT_NO_MOTORS_FIRED", ABORT_NO_MOTORS_FIRED),
    ("ABORT_ACTIVE_LENGTH_ZERO", ABORT_ACTIVE_LENGTH_ZERO),
    ("ABORT_NO_CP", ABORT_NO_CP),
    ("ABORT_ACTIVE_MASS_ZERO", ABORT_ACTIVE_MASS_ZERO),
    ("ABORT_TUMBLE_UNDER_THRUST", ABORT_TUMBLE_UNDER_THRUST),
    ("ABORT_DEPLOY_UNDER_THRUST", ABORT_DEPLOY_UNDER_THRUST),
    ("ABORT_NO_ACTIVE_STAGES", ABORT_NO_ACTIVE_STAGES),
    ("EVENT_LAUNCH", EVENT_LAUNCH),
    ("EVENT_IGNITION", EVENT_IGNITION),
    ("EVENT_LIFTOFF", EVENT_LIFTOFF),
    ("EVENT_LAUNCHROD", EVENT_LAUNCHROD),
    ("EVENT_BURNOUT", EVENT_BURNOUT),
    ("EVENT_EJECTION_CHARGE", EVENT_EJECTION_CHARGE),
    ("EVENT_STAGE_SEPARATION", EVENT_STAGE_SEPARATION),
    ("EVENT_APOGEE", EVENT_APOGEE),
    (
        "EVENT_RECOVERY_DEVICE_DEPLOYMENT",
        EVENT_RECOVERY_DEVICE_DEPLOYMENT,
    ),
    ("EVENT_GROUND_HIT", EVENT_GROUND_HIT),
    ("EVENT_SIMULATION_END", EVENT_SIMULATION_END),
    ("EVENT_ALTITUDE", EVENT_ALTITUDE),
    ("EVENT_TUMBLE", EVENT_TUMBLE),
    ("EVENT_SIM_WARN", EVENT_SIM_WARN),
    ("EVENT_SIM_ABORT", EVENT_SIM_ABORT),
    ("EVENT_EXCEPTION", EVENT_EXCEPTION),
    ("SOURCE_NONE", SOURCE_NONE),
    ("SOURCE_ROCKET", SOURCE_ROCKET),
    ("SOURCE_MOUNT", SOURCE_MOUNT),
    ("SOURCE_STAGE", SOURCE_STAGE),
    ("SOURCE_DEVICE", SOURCE_DEVICE),
    ("MODEL_HAS_RECOVERY", MODEL_HAS_RECOVERY),
    ("MODEL_DROGUE_WITHOUT_MAIN", MODEL_DROGUE_WITHOUT_MAIN),
    ("WARNING_GEOMETRY", WARNING_GEOMETRY),
    ("WARNING_SUPERSONIC", WARNING_SUPERSONIC),
    ("NO_PART", NO_PART),
    ("SEPARATION_LAUNCH", SEPARATION_LAUNCH),
    ("SEPARATION_IGNITION", SEPARATION_IGNITION),
    ("SEPARATION_BURNOUT", SEPARATION_BURNOUT),
    ("SEPARATION_EJECTION", SEPARATION_EJECTION),
    ("SEPARATION_UPPER_IGNITION", SEPARATION_UPPER_IGNITION),
    (
        "SEPARATION_ALTITUDE_ASCENDING",
        SEPARATION_ALTITUDE_ASCENDING,
    ),
    ("SEPARATION_APOGEE", SEPARATION_APOGEE),
    (
        "SEPARATION_ALTITUDE_DESCENDING",
        SEPARATION_ALTITUDE_DESCENDING,
    ),
    ("SEPARATION_NEVER", SEPARATION_NEVER),
    ("WARN_LISTED", WARN_LISTED),
    ("WARN_NO_RECOVERY_DEVICE", WARN_NO_RECOVERY_DEVICE),
    ("WARN_DROGUE_WITHOUT_MAIN", WARN_DROGUE_WITHOUT_MAIN),
    ("WARN_LARGE_AOA", WARN_LARGE_AOA),
    ("WARN_SEPARATION_ORDER", WARN_SEPARATION_ORDER),
    ("WARN_EARLY_SEPARATION", WARN_EARLY_SEPARATION),
    ("WARN_RECOVERY_LAUNCH_ROD", WARN_RECOVERY_LAUNCH_ROD),
    ("WARN_RECOVERY_HIGH_SPEED", WARN_RECOVERY_HIGH_SPEED),
    ("WARN_MAIN_HIGH_SPEED", WARN_MAIN_HIGH_SPEED),
    ("WARN_MAIN_LOW_SPEED", WARN_MAIN_LOW_SPEED),
    ("WARN_EVENT_AFTER_LANDING", WARN_EVENT_AFTER_LANDING),
    ("WARN_EMPTY_BRANCH", WARN_EMPTY_BRANCH),
    ("WARN_SEPARATION_UNDER_THRUST", WARN_SEPARATION_UNDER_THRUST),
    ("MODEL_GUIDED", MODEL_GUIDED),
    ("MODEL_UNGUIDED_BUTTONS", MODEL_UNGUIDED_BUTTONS),
    ("STEPPER_RK4", STEPPER_RK4),
    ("STEPPER_RK6", STEPPER_RK6),
    ("NO_CONTROL_FIN", NO_CONTROL_FIN),
    ("CD_BODY_NONE", CD_BODY_NONE),
    ("CD_BODY_RATIO", CD_BODY_RATIO),
    ("CD_BODY_SCALED", CD_BODY_SCALED),
    ("RULE_STOP", RULE_STOP),
    ("RULE_IGNITE", RULE_IGNITE),
    ("RULE_DEPLOY", RULE_DEPLOY),
    ("RULE_ALTITUDE", RULE_ALTITUDE),
    ("RULE_SPEED", RULE_SPEED),
    ("RULE_ABOVE", RULE_ABOVE),
    ("RULE_BELOW", RULE_BELOW),
    ("FAIL_NAN_RESULT", FAIL_NAN_RESULT),
    ("FAIL_VALUES_TOO_LARGE", FAIL_VALUES_TOO_LARGE),
    ("FAIL_BACKWARDS", FAIL_BACKWARDS),
    ("FAIL_NAN_PRESSURE", FAIL_NAN_PRESSURE),
    ("FAIL_NAN_TEMPERATURE", FAIL_NAN_TEMPERATURE),
    ("FAIL_NAN_THRUST", FAIL_NAN_THRUST),
    ("FAIL_NAN_TIME_STEP", FAIL_NAN_TIME_STEP),
    ("FAIL_NAN_WIND", FAIL_NAN_WIND),
    ("FAIL_NAN_ACCELERATION", FAIL_NAN_ACCELERATION),
    (
        "FAIL_NAN_ANGULAR_ACCELERATION",
        FAIL_NAN_ANGULAR_ACCELERATION,
    ),
    ("FAIL_NAN_VELOCITY", FAIL_NAN_VELOCITY),
    ("FAIL_NAN_ROTATION", FAIL_NAN_ROTATION),
    ("FAIL_NAN_STRUCTURE_CG", FAIL_NAN_STRUCTURE_CG),
    (
        "FAIL_NAN_STRUCTURE_LONGITUDINAL_INERTIA",
        FAIL_NAN_STRUCTURE_LONGITUDINAL_INERTIA,
    ),
    (
        "FAIL_NAN_STRUCTURE_ROTATIONAL_INERTIA",
        FAIL_NAN_STRUCTURE_ROTATIONAL_INERTIA,
    ),
    ("FAIL_NAN_MOTOR_CG", FAIL_NAN_MOTOR_CG),
    (
        "FAIL_NAN_MOTOR_LONGITUDINAL_INERTIA",
        FAIL_NAN_MOTOR_LONGITUDINAL_INERTIA,
    ),
    (
        "FAIL_NAN_MOTOR_ROTATIONAL_INERTIA",
        FAIL_NAN_MOTOR_ROTATIONAL_INERTIA,
    ),
    ("STORED_DATA", STORED_DATA),
    ("STORED_CORIOLIS", STORED_CORIOLIS),
    ("STORED_ACCELERATION", STORED_ACCELERATION),
    ("STORED_MASS", STORED_MASS),
    ("STORED_MOTOR_MASS", STORED_MOTOR_MASS),
    ("STORED_CONDITIONS", STORED_CONDITIONS),
    ("STORED_FORCES", STORED_FORCES),
    ("STORED_PAST_GUIDE", STORED_PAST_GUIDE),
    ("STORED_STABILITY", STORED_STABILITY),
    ("OP_NUMBER", OP_NUMBER),
    ("OP_BUILTIN", OP_BUILTIN),
    ("OP_EXPRESSION", OP_EXPRESSION),
    ("OP_UNKNOWN", OP_UNKNOWN),
    ("OP_PART", OP_PART),
    ("OP_FUNCTION", OP_FUNCTION),
    ("OP_CUSTOM", OP_CUSTOM),
    ("OP_ADD", OP_ADD),
    ("OP_SUBTRACT", OP_SUBTRACT),
    ("OP_MULTIPLY", OP_MULTIPLY),
    ("OP_DIVIDE", OP_DIVIDE),
    ("OP_MODULO", OP_MODULO),
    ("OP_POWER", OP_POWER),
    ("OP_NEGATE", OP_NEGATE),
    ("FUNCTION_ABS", FUNCTION_ABS),
    ("FUNCTION_ACOS", FUNCTION_ACOS),
    ("FUNCTION_ASIN", FUNCTION_ASIN),
    ("FUNCTION_ATAN", FUNCTION_ATAN),
    ("FUNCTION_CBRT", FUNCTION_CBRT),
    ("FUNCTION_CEIL", FUNCTION_CEIL),
    ("FUNCTION_COS", FUNCTION_COS),
    ("FUNCTION_COSH", FUNCTION_COSH),
    ("FUNCTION_EXP", FUNCTION_EXP),
    ("FUNCTION_EXPM1", FUNCTION_EXPM1),
    ("FUNCTION_FLOOR", FUNCTION_FLOOR),
    ("FUNCTION_ROUND", FUNCTION_ROUND),
    ("FUNCTION_RANDOM", FUNCTION_RANDOM),
    ("FUNCTION_LOG", FUNCTION_LOG),
    ("FUNCTION_SIN", FUNCTION_SIN),
    ("FUNCTION_SINH", FUNCTION_SINH),
    ("FUNCTION_SQRT", FUNCTION_SQRT),
    ("FUNCTION_TAN", FUNCTION_TAN),
    ("FUNCTION_TANH", FUNCTION_TANH),
    ("FUNCTION_LOG10", FUNCTION_LOG10),
    ("CUSTOM_MEAN", CUSTOM_MEAN),
    ("CUSTOM_MIN", CUSTOM_MIN),
    ("CUSTOM_MAX", CUSTOM_MAX),
    ("CUSTOM_VAR", CUSTOM_VAR),
    ("CUSTOM_STDEV", CUSTOM_STDEV),
    ("CUSTOM_RMS", CUSTOM_RMS),
    ("CUSTOM_LCLIP", CUSTOM_LCLIP),
    ("CUSTOM_UCLIP", CUSTOM_UCLIP),
    ("CUSTOM_BINF", CUSTOM_BINF),
    ("CUSTOM_TRAPZ", CUSTOM_TRAPZ),
    ("CUSTOM_TNEAR", CUSTOM_TNEAR),
    ("PART_INDEX", PART_INDEX),
    ("PART_RANGE", PART_RANGE),
    ("REDUCE_MAX", REDUCE_MAX),
    ("REDUCE_MIN", REDUCE_MIN),
    ("REDUCE_FINAL", REDUCE_FINAL),
    ("REDUCE_APOGEE", REDUCE_APOGEE),
    ("REDUCE_BURNOUT", REDUCE_BURNOUT),
    ("REDUCE_DEPLOYMENT", REDUCE_DEPLOYMENT),
    ("REDUCE_SEPARATION", REDUCE_SEPARATION),
];

#[cfg(test)]
mod generate {
    use super::*;
    use std::path::PathBuf;

    /// A scalar the TypeScript side can read and write through a `DataView`.
    trait Scalar {
        const TAG: &'static str;
    }
    impl Scalar for u32 {
        const TAG: &'static str = "u32";
    }
    impl Scalar for f64 {
        const TAG: &'static str = "f64";
    }

    #[derive(Debug)]
    struct StructLayout {
        name: &'static str,
        size: usize,
        align: usize,
        fields: Vec<(&'static str, usize, &'static str, usize)>,
    }

    /// Lists a struct's fields. The closure fails to compile if a declared type is not the field's real type, and the
    /// test below fails if a field is left out (the listed sizes must cover the struct exactly).
    macro_rules! describe {
        ($ty:ident { $($field:ident : $t:ty),* $(,)? }) => {{
            $( let _: fn(&$ty) -> &$t = |s| &s.$field; )*
            StructLayout {
                name: stringify!($ty),
                size: core::mem::size_of::<$ty>(),
                align: core::mem::align_of::<$ty>(),
                fields: vec![$((
                    stringify!($field),
                    core::mem::offset_of!($ty, $field),
                    <$t as Scalar>::TAG,
                    core::mem::size_of::<$t>(),
                )),*],
            }
        }};
    }

    fn layouts() -> Vec<StructLayout> {
        vec![
            describe!(ModelHeader {
                magic: u32,
                layout_version: u32,
                component_count: u32,
                stage_count: u32,
                reference_length: f64,
                reference_area: f64,
                instance_count: u32,
                body_count: u32,
                fin_count: u32,
                tube_fin_count: u32,
                model_count: u32,
                perfect_finish: u32,
                part_count: u32,
                lug_count: u32,
                button_count: u32,
                pool_count: u32,
                length_aerodynamic: f64,
                body_friction_correction: f64,
                stage_entry_count: u32,
                motor_count: u32,
                placement_count: u32,
                mass_body_count: u32,
                recovery_count: u32,
                damping_fin_count: u32,
                damping_length: f64,
                damping_diameter: f64,
                damping_fore_x: f64,
                damping_aft_x: f64,
                tumble_fin_area: f64,
                tumble_body_area: f64,
                stage_set_count: u32,
                warning_count: u32,
                launch_cg_x: f64,
                flags: u32,
                top_stage: u32,
                guide_overhang: f64,
                control_fin_row: u32,
                reserved: u32,
            }),
            describe!(ModelWarning {
                id: u32,
                flags: u32
            }),
            describe!(TableGrid {
                mach_count: u32,
                aoa_count: u32,
            }),
            describe!(TableRow {
                cp: f64,
                cna: f64,
                cn: f64,
                cd_off: f64,
                cd_on: f64,
            }),
            describe!(CheckResult {
                status: u32,
                layout_version: u32,
                component_count: u32,
                stage_count: u32,
                reference_length: f64,
                reference_area: f64,
                instance_count: u32,
                body_count: u32,
                fin_count: u32,
                tube_fin_count: u32,
            }),
            describe!(ModelEntry {
                id: u32,
                reserved: u32,
            }),
            describe!(AeroPart {
                kind: u32,
                index: u32,
                active_instances: u32,
                instance_count: u32,
                cd_overridden: u32,
                cd_overridden_by_ancestor: u32,
                override_cd: f64,
                roughness: f64,
                cd_body_mode: u32,
                cd_body_includes_base: u32,
                cd_body_ratio: f64,
                cd_reference_radius: f64,
            }),
            describe!(AeroInstance {
                component: u32,
                kind: u32,
                index: u32,
                instance_number: u32,
                rotation_xx: f64,
                rotation_xy: f64,
                rotation_xz: f64,
                translate_x: f64,
                x_rotation: f64,
            }),
            describe!(BodyAero {
                is_tube: u32,
                nose_shape: u32,
                shape: u32,
                terminal: u32,
                assembly: u32,
                reserved: u32,
                cna: f64,
                cp: f64,
                planform_area: f64,
                planform_center: f64,
                length: f64,
                fore_radius: f64,
                aft_radius: f64,
                fineness: f64,
                shape_parameter: f64,
                sinphi: f64,
                frontal_area: f64,
                wet_area: f64,
                disk_area: f64,
                base_area: f64,
                nozzle_area: f64,
            }),
            describe!(FinAero {
                interference_fin_count: u32,
                has_naca: u32,
                cross_section: u32,
                airfoil: u32,
                rectangular: u32,
                chord_offset: u32,
                fin_area: f64,
                span: f64,
                mac_span: f64,
                mac_lead: f64,
                mac_length: f64,
                cos_gamma: f64,
                cos_gamma_lead: f64,
                aspect_ratio: f64,
                body_radius: f64,
                afterbody_factor: f64,
                root_lead: f64,
                root_trail: f64,
                naca_root_chord: f64,
                naca_tip_chord: f64,
                naca_sweep: f64,
                naca_body_end: f64,
                thickness: f64,
                roll_sum: f64,
                cant_angle: f64,
                airfoil_le_diamond: f64,
                airfoil_te_diamond: f64,
                fin_le_radius: f64,
            }),
            describe!(TubeFinAero {
                outer_radius: f64,
                chord: f64,
                aspect_ratio: f64,
                cna: f64,
                body_radius: f64,
                inner_diameter: f64,
                inner_area: f64,
                frontal_area: f64,
                interstice_area: f64,
                wetted_area: f64,
            }),
            describe!(LugAero {
                length: f64,
                inner_diameter: f64,
                inner_area: f64,
                frontal_area: f64,
            }),
            describe!(ButtonAero {
                instance_count: u32,
                position_offset: u32,
                total_height: f64,
                outer_diameter: f64,
                inner_diameter: f64,
                inner_height: f64,
            }),
            describe!(AeroResult {
                status: u32,
                instance_count: u32,
                cp: f64,
                cna: f64,
                cn: f64,
            }),
            describe!(SweepRequest {
                point_count: u32,
                reserved: u32,
                aoa: f64,
                theta: f64,
                roll_rate: f64,
            }),
            describe!(SweepPoint {
                mach: f64,
                altitude: f64,
                has_altitude: u32,
                reserved: u32,
            }),
            describe!(SweepResult {
                status: u32,
                point_count: u32,
                part_count: u32,
                reserved: u32,
            }),
            describe!(SweepPointResult {
                cp: f64,
                cna: f64,
                off_total: f64,
                off_friction: f64,
                off_pressure: f64,
                off_base: f64,
                on_total: f64,
                on_friction: f64,
                on_pressure: f64,
                on_base: f64,
            }),
            describe!(StageEntry {
                core: u32,
                active: u32,
                upper: u32,
                separation_event: u32,
                separation_delay: f64,
                separation_altitude: f64,
            }),
            describe!(MotorEntry {
                point_count: u32,
                curve_offset: u32,
                ignition_event: u32,
                stage: u32,
                motor_count: u32,
                instance_count: u32,
                radial_offset: u32,
                placement_offset: u32,
                placement_count: u32,
                nozzle_offset: u32,
                nozzle_count: u32,
                assembly: u32,
                ignition_delay: f64,
                ejection_delay: f64,
                nozzle_exit_diameter: f64,
                mount_x: f64,
                motor_x: f64,
                unit_rotational_inertia: f64,
                unit_longitudinal_inertia: f64,
            }),
            describe!(MotorPlacement {
                r00: f64,
                r01: f64,
                r02: f64,
                r10: f64,
                r11: f64,
                r12: f64,
                r20: f64,
                r21: f64,
                r22: f64,
                tx: f64,
                ty: f64,
                tz: f64,
            }),
            describe!(MassBody {
                x: f64,
                y: f64,
                z: f64,
                mass: f64,
                ixx: f64,
                iyy: f64,
                izz: f64,
            }),
            describe!(MotorTimelineRow {
                ignition: f64,
                burnout: f64,
                ejection: f64,
            }),
            describe!(MotorEvalResult {
                status: u32,
                motor_count: u32,
                placement_count: u32,
                reserved: u32,
                thrust: f64,
                nozzle_area: f64,
                thrust_correction: f64,
                thrust_force: f64,
                motor_x: f64,
                motor_y: f64,
                motor_z: f64,
                motor_mass: f64,
                motor_ixx: f64,
                motor_iyy: f64,
                x: f64,
                y: f64,
                z: f64,
                mass: f64,
                ixx: f64,
                iyy: f64,
                jet_damping: f64,
            }),
            describe!(MotorEvalRow {
                state: u32,
                active: u32,
                motor_time: f64,
                thrust: f64,
                each_mass: f64,
                each_cm_x: f64,
            }),
            describe!(PlacementEvalRow {
                x: f64,
                y: f64,
                z: f64,
                mass: f64,
            }),
            describe!(RecoveryEntry {
                deploy_event: u32,
                assembly: u32,
                stage: u32,
                instances: u32,
                id: u32,
                drogue: u32,
                stage_has_drogue: u32,
                reserved: u32,
                deploy_delay: f64,
                deploy_altitude: f64,
                cd: f64,
                area: f64,
            }),
            describe!(DampingFin {
                fins: f64,
                planform_area: f64,
                midchord_x: f64,
            }),
            describe!(FlightOptions {
                geodetic: u32,
                gravity_model: u32,
                atmosphere: u32,
                atmosphere_level_count: u32,
                wind_level_count: u32,
                wind_agl: u32,
                random_seed: u32,
                stepper: u32,
                guide_aware: u32,
                drag_row_count: u32,
                drag_has_aoa: u32,
                stability_row_count: u32,
                stability_has_aoa: u32,
                expressions: u32,
                air_start: u32,
                stop_simulation: u32,
                stop_step: u32,
                rule_count: u32,
                roll_control: u32,
                roll_reserved: u32,
                rod_length: f64,
                rod_angle: f64,
                rod_direction: f64,
                launch_latitude: f64,
                launch_longitude: f64,
                launch_altitude: f64,
                temperature: f64,
                pressure: f64,
                relative_humidity: f64,
                constant_gravity: f64,
                max_angle_step: f64,
                time_step: f64,
                max_time: f64,
                wind_average: f64,
                wind_std_deviation: f64,
                wind_direction: f64,
                recovery_speed_warning: f64,
                main_high_speed_warning: f64,
                main_low_speed_warning: f64,
                rail_probe_speed: f64,
                air_start_altitude: f64,
                air_start_velocity: f64,
                stop_time: f64,
                roll_start_time: f64,
                roll_set_point: f64,
                roll_fin_rate: f64,
                roll_max_fin_angle: f64,
                roll_kp: f64,
                roll_ki: f64,
            }),
            describe!(FlightRule {
                action: u32,
                event: u32,
                target: u32,
                quantity: u32,
                comparison: u32,
                reserved: u32,
                value: f64,
                delay: f64,
            }),
            describe!(FlightTableRow {
                mach: f64,
                aoa: f64,
                a: f64,
                b: f64,
                c: f64,
            }),
            describe!(FlightLevel {
                altitude: f64,
                a: f64,
                b: f64,
                c: f64,
            }),
            describe!(ExpressionSet {
                expression_count: u32,
                part_count: u32,
                op_count: u32,
                constant_count: u32,
            }),
            describe!(ExpressionEntry {
                op_offset: u32,
                op_count: u32,
                part_offset: u32,
                part_count: u32,
            }),
            describe!(ExpressionPart {
                kind: u32,
                series_kind: u32,
                series: u32,
                op_offset: u32,
                op_count: u32,
                end_offset: u32,
                end_count: u32,
                reserved: u32,
            }),
            describe!(ExpressionOp {
                code: u32,
                arg: u32
            }),
            describe!(ReplayPoint {
                stored: u32,
                posted: u32,
                time_step: f64,
            }),
            describe!(ReplayHeader {
                ran: u32,
                expression_count: u32,
            }),
            describe!(FlightHeader {
                status: u32,
                end: u32,
                abort_cause: u32,
                row_count: u32,
                event_count: u32,
                branch_count: u32,
                warning_count: u32,
                failure: u32,
                expression_count: u32,
                reserved: u32,
                end_time: f64,
                max_altitude: f64,
                max_velocity: f64,
                max_acceleration: f64,
                max_mach: f64,
                time_to_apogee: f64,
                flight_time: f64,
                ground_hit_velocity: f64,
                launch_rod_velocity: f64,
                deployment_velocity: f64,
                optimum_delay: f64,
                rail_length: f64,
                failure_x: f64,
                failure_y: f64,
                failure_z: f64,
                failure_w: f64,
            }),
            describe!(FlightRow {
                time: f64,
                altitude: f64,
                altitude_above_sea: f64,
                velocity_z: f64,
                velocity_total: f64,
                acceleration_z: f64,
                acceleration_x: f64,
                acceleration_y: f64,
                acceleration_body_x: f64,
                acceleration_body_y: f64,
                acceleration_body_z: f64,
                acceleration_total: f64,
                position_x: f64,
                position_y: f64,
                position_xy: f64,
                position_direction: f64,
                velocity_xy: f64,
                acceleration_xy: f64,
                latitude: f64,
                longitude: f64,
                aoa: f64,
                roll_rate: f64,
                pitch_rate: f64,
                yaw_rate: f64,
                orientation_theta: f64,
                orientation_phi: f64,
                mass: f64,
                motor_mass: f64,
                longitudinal_inertia: f64,
                rotational_inertia: f64,
                gravity: f64,
                cp_location: f64,
                cg_location: f64,
                stability: f64,
                damping_ratio: f64,
                natural_frequency: f64,
                mach_number: f64,
                reynolds_number: f64,
                thrust_force: f64,
                thrust_correction: f64,
                thrust_weight_ratio: f64,
                drag_force: f64,
                drag_coeff: f64,
                friction_drag_coeff: f64,
                pressure_drag_coeff: f64,
                base_drag_coeff: f64,
                axial_drag_coeff: f64,
                normal_force_coeff: f64,
                cna: f64,
                pitch_moment_coeff: f64,
                yaw_moment_coeff: f64,
                side_force_coeff: f64,
                roll_moment_coeff: f64,
                roll_forcing_coeff: f64,
                roll_damping_coeff: f64,
                pitch_damping_moment_coeff: f64,
                damping_moment_coeff: f64,
                damping_moment_coeff_aerodynamic: f64,
                damping_moment_coeff_propulsive: f64,
                corrective_moment_coeff: f64,
                wind_velocity: f64,
                wind_direction: f64,
                air_temperature: f64,
                air_pressure: f64,
                air_density: f64,
                speed_of_sound: f64,
                reference_length: f64,
                reference_area: f64,
                time_step: f64,
                coriolis_acceleration: f64,
                computation_time: f64,
            }),
            describe!(FlightEventRow {
                kind: u32,
                source: u32,
                index: u32,
                reserved: u32,
                time: f64,
            }),
            describe!(FlightBranchRow {
                stage: u32,
                end: u32,
                abort_cause: u32,
                row_count: u32,
                event_count: u32,
                expressions: u32,
                end_time: f64,
            }),
            describe!(FlightWarningRow {
                kind: u32,
                source: u32,
                value: f64,
            }),
            describe!(BatchHeader {
                sample_count: u32,
                model_count: u32,
                metrics: u32,
                expression_count: u32,
            }),
            describe!(BatchModel {
                offset: u32,
                length: u32,
            }),
            describe!(BatchSample {
                model: u32,
                options_offset: u32,
                options_length: u32,
                probe_offset: u32,
                probe_length: u32,
                reserved: u32,
            }),
            describe!(BatchResultRow {
                status: u32,
                failure: u32,
                flown_again: u32,
                reserved: u32,
                failure_x: f64,
                failure_y: f64,
                failure_z: f64,
                failure_w: f64,
                max_altitude: f64,
                max_velocity: f64,
                max_acceleration: f64,
                max_mach: f64,
                time_to_apogee: f64,
                flight_time: f64,
                ground_hit_velocity: f64,
                launch_rod_velocity: f64,
                deployment_velocity: f64,
                optimum_delay: f64,
            }),
            describe!(SweepPartResult {
                cd_total: f64,
                cd: f64,
                friction: f64,
                pressure: f64,
                base: f64,
                roll_force: f64,
                roll_damp: f64,
                cna: f64,
                cp: f64,
            }),
        ]
    }

    fn camel(snake: &str) -> String {
        let mut out = String::new();
        let mut upper = false;
        for c in snake.chars() {
            if c == '_' {
                upper = true;
            } else if upper {
                out.extend(c.to_uppercase());
                upper = false;
            } else {
                out.push(c);
            }
        }
        out
    }

    /// web/.prettierrc.json's printWidth: the generated file is laid out as Prettier lays it out.
    const PRINT_WIDTH: usize = 120;

    /// `export const Name: StructLayout<'a' | 'b'>`, its field union wrapped the way Prettier wraps a long one.
    fn declaration(name: &str, keys: &[String]) -> String {
        let union = keys.join(" | ");
        let one_line = format!("export const {name}: StructLayout<{union}>");
        if one_line.len() + " = {".len() <= PRINT_WIDTH {
            return one_line;
        }
        if 2 + union.len() <= PRINT_WIDTH {
            return format!("export const {name}: StructLayout<\n  {union}\n>");
        }
        let lines: Vec<String> = keys.iter().map(|k| format!("  | {k}")).collect();
        format!(
            "export const {name}: StructLayout<\n{}\n>",
            lines.join("\n")
        )
    }

    fn typescript() -> String {
        let mut out = String::new();
        out.push_str("// GENERATED from engine-astra/kernel/src/layout.rs by `npm run layout` in engine-astra/. Do not edit.\n");
        out.push_str("// Offsets and sizes are what rustc laid out for each #[repr(C)] struct, read with offset_of!.\n\n");
        out.push_str("export type ScalarTag = 'u32' | 'f64';\n\n");
        out.push_str("export interface FieldLayout {\n  readonly offset: number;\n  readonly type: ScalarTag;\n}\n\n");
        out.push_str("export interface StructLayout<F extends string> {\n  readonly size: number;\n  readonly align: number;\n  readonly fields: Readonly<Record<F, FieldLayout>>;\n}\n\n");
        out.push_str(&format!(
            "export const LAYOUT_VERSION = {LAYOUT_VERSION};\n\n"
        ));
        out.push_str(&format!("export const MODEL_MAGIC = {MODEL_MAGIC};\n\n"));
        for (name, value) in CONSTANTS {
            out.push_str(&format!("export const {name} = {value};\n"));
        }
        out.push_str("\nexport const EXPRESSION_SYMBOLS: readonly string[] = [\n");
        for symbol in EXPRESSION_SYMBOLS {
            out.push_str(&format!("  '{symbol}',\n"));
        }
        out.push_str("];\n");
        for l in layouts() {
            let keys: Vec<String> = l
                .fields
                .iter()
                .map(|f| format!("'{}'", camel(f.0)))
                .collect();
            out.push_str(&format!(
                "\n{} = {{\n  size: {},\n  align: {},\n  fields: {{\n",
                declaration(l.name, &keys),
                l.size,
                l.align
            ));
            for (field, offset, tag, _) in &l.fields {
                out.push_str(&format!(
                    "    {}: {{ offset: {offset}, type: '{tag}' }},\n",
                    camel(field)
                ));
            }
            out.push_str("  },\n};\n");
        }
        out
    }

    #[test]
    fn every_field_is_listed_with_no_padding() {
        for l in layouts() {
            let covered: usize = l.fields.iter().map(|f| f.3).sum();
            assert_eq!(
                covered, l.size,
                "{}: the listed fields do not cover the struct",
                l.name
            );
            let mut sorted = l.fields.clone();
            sorted.sort_by_key(|f| f.1);
            let mut next = 0;
            for (field, offset, _, size) in sorted {
                assert_eq!(offset, next, "{}.{field}: padding before it", l.name);
                next = offset + size;
            }
        }
    }

    #[test]
    fn typescript_layout_is_current() {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../ts/layout.generated.ts");
        let want = typescript();
        if std::env::var("ASTRA_WRITE_LAYOUT").as_deref() == Ok("1") {
            std::fs::write(&path, &want).expect("write ts/layout.generated.ts");
            return;
        }
        let have = std::fs::read_to_string(&path)
            .unwrap_or_default()
            .replace("\r\n", "\n");
        assert!(
            have == want,
            "ts/layout.generated.ts is stale: run `npm run layout` in engine-astra/"
        );
    }
}
