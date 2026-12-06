// GENERATED from engine-astra/kernel/src/layout.rs by `npm run layout` in engine-astra/. Do not edit.
// Offsets and sizes are what rustc laid out for each #[repr(C)] struct, read with offset_of!.

export type ScalarTag = 'u32' | 'f64';

export interface FieldLayout {
  readonly offset: number;
  readonly type: ScalarTag;
}

export interface StructLayout<F extends string> {
  readonly size: number;
  readonly align: number;
  readonly fields: Readonly<Record<F, FieldLayout>>;
}

export const LAYOUT_VERSION = 17;

export const MODEL_MAGIC = 1381258049;

export const F64_BYTES = 8;
export const STATUS_OK = 0;
export const STATUS_TOO_SHORT = 1;
export const STATUS_BAD_MAGIC = 2;
export const STATUS_BAD_VERSION = 3;
export const STATUS_BAD_INDEX = 4;
export const STATUS_SHORT_OUTPUT = 5;
export const MODEL_ROGERS_KBF = 1;
export const MODEL_SUPERSONIC_AERO = 2;
export const MODEL_STUBBY_NOSE_FLOOR = 3;
export const KIND_BODY = 0;
export const KIND_FIN = 1;
export const KIND_TUBE_FIN = 2;
export const KIND_LUG = 3;
export const KIND_BUTTON = 4;
export const KIND_ASSEMBLY = 5;
export const NOSE_NONE = 0;
export const NOSE_CONICAL = 1;
export const NOSE_OTHER = 2;
export const SHAPE_CONICAL = 0;
export const SHAPE_OGIVE = 1;
export const SHAPE_ELLIPSOID = 2;
export const SHAPE_POWER = 3;
export const SHAPE_PARABOLIC = 4;
export const SHAPE_HAACK = 5;
export const SHAPE_NONE = 6;
export const CROSS_SQUARE = 0;
export const CROSS_ROUNDED = 1;
export const CROSS_AIRFOIL = 2;
export const AIRFOIL_NONE = 0;
export const AIRFOIL_HEXAGONAL = 1;
export const AIRFOIL_NACA = 2;
export const AIRFOIL_DOUBLEWEDGE = 3;
export const AIRFOIL_BICONVEX = 4;
export const AIRFOIL_HEXBLUNTBASE = 5;
export const AIRFOIL_SINGLEWEDGE = 6;
export const NO_STAGE = 4294967295;
export const IGNITION_AUTOMATIC = 0;
export const IGNITION_LAUNCH = 1;
export const IGNITION_EJECTION_CHARGE = 2;
export const IGNITION_BURNOUT = 3;
export const IGNITION_NEVER = 4;
export const THRUST_ARMED = 0;
export const THRUST_THRUSTING = 1;
export const THRUST_DELAYING = 2;
export const THRUST_SPENT = 3;
export const STATUS_BAD_OPTIONS = 6;
export const STATUS_FLIGHT_FAILED = 7;
export const STATUS_BAD_BATCH = 8;
export const BATCH_MAX_ALTITUDE = 1;
export const BATCH_MAX_VELOCITY = 2;
export const BATCH_MAX_ACCELERATION = 4;
export const BATCH_MAX_MACH = 8;
export const BATCH_TIME_TO_APOGEE = 16;
export const BATCH_FLIGHT_TIME = 32;
export const BATCH_GROUND_HIT_VELOCITY = 64;
export const BATCH_LAUNCH_ROD_VELOCITY = 128;
export const BATCH_DEPLOYMENT_VELOCITY = 256;
export const BATCH_OPTIMUM_DELAY = 512;
export const DEPLOY_LAUNCH = 0;
export const DEPLOY_EJECTION = 1;
export const DEPLOY_APOGEE = 2;
export const DEPLOY_ALTITUDE = 3;
export const DEPLOY_LOWER_STAGE_SEPARATION = 4;
export const DEPLOY_NEVER = 5;
export const GEODETIC_FLAT = 0;
export const GEODETIC_SPHERICAL = 1;
export const GEODETIC_WGS84 = 2;
export const GRAVITY_WGS = 0;
export const GRAVITY_CONSTANT = 1;
export const ATMOSPHERE_STANDARD = 0;
export const ATMOSPHERE_SITE = 1;
export const ATMOSPHERE_PROFILE = 2;
export const END_GROUND = 0;
export const END_MAX_TIME = 1;
export const END_ABORT = 2;
export const ABORT_NO_MOTORS_DEFINED = 0;
export const ABORT_NO_LIFTOFF = 1;
export const ABORT_NO_MOTORS_FIRED = 2;
export const ABORT_ACTIVE_LENGTH_ZERO = 3;
export const ABORT_NO_CP = 4;
export const ABORT_ACTIVE_MASS_ZERO = 5;
export const ABORT_TUMBLE_UNDER_THRUST = 6;
export const ABORT_DEPLOY_UNDER_THRUST = 7;
export const ABORT_NO_ACTIVE_STAGES = 8;
export const EVENT_LAUNCH = 0;
export const EVENT_IGNITION = 1;
export const EVENT_LIFTOFF = 2;
export const EVENT_LAUNCHROD = 3;
export const EVENT_BURNOUT = 4;
export const EVENT_EJECTION_CHARGE = 5;
export const EVENT_STAGE_SEPARATION = 6;
export const EVENT_APOGEE = 7;
export const EVENT_RECOVERY_DEVICE_DEPLOYMENT = 8;
export const EVENT_GROUND_HIT = 9;
export const EVENT_SIMULATION_END = 10;
export const EVENT_ALTITUDE = 11;
export const EVENT_TUMBLE = 12;
export const EVENT_SIM_WARN = 13;
export const EVENT_SIM_ABORT = 14;
export const EVENT_EXCEPTION = 15;
export const SOURCE_NONE = 0;
export const SOURCE_ROCKET = 1;
export const SOURCE_MOUNT = 2;
export const SOURCE_STAGE = 3;
export const SOURCE_DEVICE = 4;
export const MODEL_HAS_RECOVERY = 1;
export const MODEL_DROGUE_WITHOUT_MAIN = 2;
export const WARNING_GEOMETRY = 1;
export const WARNING_SUPERSONIC = 2;
export const NO_PART = 4294967295;
export const SEPARATION_LAUNCH = 0;
export const SEPARATION_IGNITION = 1;
export const SEPARATION_BURNOUT = 2;
export const SEPARATION_EJECTION = 3;
export const SEPARATION_UPPER_IGNITION = 4;
export const SEPARATION_ALTITUDE_ASCENDING = 5;
export const SEPARATION_APOGEE = 6;
export const SEPARATION_ALTITUDE_DESCENDING = 7;
export const SEPARATION_NEVER = 8;
export const WARN_LISTED = 0;
export const WARN_NO_RECOVERY_DEVICE = 1;
export const WARN_DROGUE_WITHOUT_MAIN = 2;
export const WARN_LARGE_AOA = 3;
export const WARN_SEPARATION_ORDER = 4;
export const WARN_EARLY_SEPARATION = 5;
export const WARN_RECOVERY_LAUNCH_ROD = 6;
export const WARN_RECOVERY_HIGH_SPEED = 7;
export const WARN_MAIN_HIGH_SPEED = 8;
export const WARN_MAIN_LOW_SPEED = 9;
export const WARN_EVENT_AFTER_LANDING = 10;
export const WARN_EMPTY_BRANCH = 11;
export const WARN_SEPARATION_UNDER_THRUST = 12;
export const MODEL_GUIDED = 4;
export const MODEL_UNGUIDED_BUTTONS = 8;
export const STEPPER_RK4 = 0;
export const STEPPER_RK6 = 1;
export const NO_CONTROL_FIN = 4294967295;
export const CD_BODY_NONE = 0;
export const CD_BODY_RATIO = 1;
export const CD_BODY_SCALED = 2;
export const RULE_STOP = 0;
export const RULE_IGNITE = 1;
export const RULE_DEPLOY = 2;
export const RULE_ALTITUDE = 0;
export const RULE_SPEED = 1;
export const RULE_ABOVE = 0;
export const RULE_BELOW = 1;
export const FAIL_NAN_RESULT = 1;
export const FAIL_VALUES_TOO_LARGE = 2;
export const FAIL_BACKWARDS = 3;
export const FAIL_NAN_PRESSURE = 4;
export const FAIL_NAN_TEMPERATURE = 5;
export const FAIL_NAN_THRUST = 6;
export const FAIL_NAN_TIME_STEP = 7;
export const FAIL_NAN_WIND = 8;
export const FAIL_NAN_ACCELERATION = 9;
export const FAIL_NAN_ANGULAR_ACCELERATION = 10;
export const FAIL_NAN_VELOCITY = 11;
export const FAIL_NAN_ROTATION = 12;
export const FAIL_NAN_STRUCTURE_CG = 13;
export const FAIL_NAN_STRUCTURE_LONGITUDINAL_INERTIA = 14;
export const FAIL_NAN_STRUCTURE_ROTATIONAL_INERTIA = 15;
export const FAIL_NAN_MOTOR_CG = 16;
export const FAIL_NAN_MOTOR_LONGITUDINAL_INERTIA = 17;
export const FAIL_NAN_MOTOR_ROTATIONAL_INERTIA = 18;
export const STORED_DATA = 1;
export const STORED_CORIOLIS = 2;
export const STORED_ACCELERATION = 4;
export const STORED_MASS = 8;
export const STORED_MOTOR_MASS = 16;
export const STORED_CONDITIONS = 32;
export const STORED_FORCES = 64;
export const STORED_PAST_GUIDE = 128;
export const STORED_STABILITY = 256;
export const OP_NUMBER = 0;
export const OP_BUILTIN = 1;
export const OP_EXPRESSION = 2;
export const OP_UNKNOWN = 3;
export const OP_PART = 4;
export const OP_FUNCTION = 5;
export const OP_CUSTOM = 6;
export const OP_ADD = 7;
export const OP_SUBTRACT = 8;
export const OP_MULTIPLY = 9;
export const OP_DIVIDE = 10;
export const OP_MODULO = 11;
export const OP_POWER = 12;
export const OP_NEGATE = 13;
export const FUNCTION_ABS = 0;
export const FUNCTION_ACOS = 1;
export const FUNCTION_ASIN = 2;
export const FUNCTION_ATAN = 3;
export const FUNCTION_CBRT = 4;
export const FUNCTION_CEIL = 5;
export const FUNCTION_COS = 6;
export const FUNCTION_COSH = 7;
export const FUNCTION_EXP = 8;
export const FUNCTION_EXPM1 = 9;
export const FUNCTION_FLOOR = 10;
export const FUNCTION_ROUND = 11;
export const FUNCTION_RANDOM = 12;
export const FUNCTION_LOG = 13;
export const FUNCTION_SIN = 14;
export const FUNCTION_SINH = 15;
export const FUNCTION_SQRT = 16;
export const FUNCTION_TAN = 17;
export const FUNCTION_TANH = 18;
export const FUNCTION_LOG10 = 19;
export const CUSTOM_MEAN = 0;
export const CUSTOM_MIN = 1;
export const CUSTOM_MAX = 2;
export const CUSTOM_VAR = 3;
export const CUSTOM_STDEV = 4;
export const CUSTOM_RMS = 5;
export const CUSTOM_LCLIP = 6;
export const CUSTOM_UCLIP = 7;
export const CUSTOM_BINF = 8;
export const CUSTOM_TRAPZ = 9;
export const CUSTOM_TNEAR = 10;
export const PART_INDEX = 0;
export const PART_RANGE = 1;
export const REDUCE_MAX = 0;
export const REDUCE_MIN = 1;
export const REDUCE_FINAL = 2;
export const REDUCE_APOGEE = 3;
export const REDUCE_BURNOUT = 4;
export const REDUCE_DEPLOYMENT = 5;
export const REDUCE_SEPARATION = 6;

export const EXPRESSION_SYMBOLS: readonly string[] = [
  't',
  'h',
  'ha',
  'Vz',
  'Az',
  'Abz',
  'Vt',
  'At',
  'Px',
  'Ax',
  'Abx',
  'Py',
  'Ay',
  'Aby',
  'Pl',
  'θl',
  'Vl',
  'Al',
  'φ',
  'λ',
  'g',
  'α',
  'dΦ',
  'dθ',
  'dΨ',
  'm',
  'mp',
  'Il',
  'Ir',
  'Cp',
  'Cg',
  'S',
  'M',
  'R',
  'Ft',
  'Twr',
  'Fd',
  'Cd',
  'Cda',
  'Cdf',
  'Cdp',
  'Cdb',
  'Cn',
  'CNα',
  'Cθ',
  'CτΨ',
  'Cτs',
  'CτΦ',
  'CfΦ',
  'CζΦ',
  'Cζθ',
  'CζΨ',
  'Cdm',
  'Cdm_aero',
  'Cdm_prop',
  'Ccm',
  'ζ',
  'ωn',
  'Ac',
  'Lr',
  'Ar',
  'Θ',
  'Φ',
  'Vw',
  'θw',
  'T',
  'P',
  'ρ',
  'Vs',
  'dt',
  'tc',
];

export const ModelHeader: StructLayout<
  | 'magic'
  | 'layoutVersion'
  | 'componentCount'
  | 'stageCount'
  | 'referenceLength'
  | 'referenceArea'
  | 'instanceCount'
  | 'bodyCount'
  | 'finCount'
  | 'tubeFinCount'
  | 'modelCount'
  | 'perfectFinish'
  | 'partCount'
  | 'lugCount'
  | 'buttonCount'
  | 'poolCount'
  | 'lengthAerodynamic'
  | 'bodyFrictionCorrection'
  | 'stageEntryCount'
  | 'motorCount'
  | 'placementCount'
  | 'massBodyCount'
  | 'recoveryCount'
  | 'dampingFinCount'
  | 'dampingLength'
  | 'dampingDiameter'
  | 'dampingForeX'
  | 'dampingAftX'
  | 'tumbleFinArea'
  | 'tumbleBodyArea'
  | 'stageSetCount'
  | 'warningCount'
  | 'launchCgX'
  | 'flags'
  | 'topStage'
  | 'guideOverhang'
  | 'controlFinRow'
  | 'reserved'
> = {
  size: 200,
  align: 8,
  fields: {
    magic: { offset: 0, type: 'u32' },
    layoutVersion: { offset: 4, type: 'u32' },
    componentCount: { offset: 8, type: 'u32' },
    stageCount: { offset: 12, type: 'u32' },
    referenceLength: { offset: 16, type: 'f64' },
    referenceArea: { offset: 24, type: 'f64' },
    instanceCount: { offset: 32, type: 'u32' },
    bodyCount: { offset: 36, type: 'u32' },
    finCount: { offset: 40, type: 'u32' },
    tubeFinCount: { offset: 44, type: 'u32' },
    modelCount: { offset: 48, type: 'u32' },
    perfectFinish: { offset: 52, type: 'u32' },
    partCount: { offset: 56, type: 'u32' },
    lugCount: { offset: 60, type: 'u32' },
    buttonCount: { offset: 64, type: 'u32' },
    poolCount: { offset: 68, type: 'u32' },
    lengthAerodynamic: { offset: 72, type: 'f64' },
    bodyFrictionCorrection: { offset: 80, type: 'f64' },
    stageEntryCount: { offset: 88, type: 'u32' },
    motorCount: { offset: 92, type: 'u32' },
    placementCount: { offset: 96, type: 'u32' },
    massBodyCount: { offset: 100, type: 'u32' },
    recoveryCount: { offset: 104, type: 'u32' },
    dampingFinCount: { offset: 108, type: 'u32' },
    dampingLength: { offset: 112, type: 'f64' },
    dampingDiameter: { offset: 120, type: 'f64' },
    dampingForeX: { offset: 128, type: 'f64' },
    dampingAftX: { offset: 136, type: 'f64' },
    tumbleFinArea: { offset: 144, type: 'f64' },
    tumbleBodyArea: { offset: 152, type: 'f64' },
    stageSetCount: { offset: 160, type: 'u32' },
    warningCount: { offset: 164, type: 'u32' },
    launchCgX: { offset: 168, type: 'f64' },
    flags: { offset: 176, type: 'u32' },
    topStage: { offset: 180, type: 'u32' },
    guideOverhang: { offset: 184, type: 'f64' },
    controlFinRow: { offset: 192, type: 'u32' },
    reserved: { offset: 196, type: 'u32' },
  },
};

export const ModelWarning: StructLayout<'id' | 'flags'> = {
  size: 8,
  align: 4,
  fields: {
    id: { offset: 0, type: 'u32' },
    flags: { offset: 4, type: 'u32' },
  },
};

export const TableGrid: StructLayout<'machCount' | 'aoaCount'> = {
  size: 8,
  align: 4,
  fields: {
    machCount: { offset: 0, type: 'u32' },
    aoaCount: { offset: 4, type: 'u32' },
  },
};

export const TableRow: StructLayout<'cp' | 'cna' | 'cn' | 'cdOff' | 'cdOn'> = {
  size: 40,
  align: 8,
  fields: {
    cp: { offset: 0, type: 'f64' },
    cna: { offset: 8, type: 'f64' },
    cn: { offset: 16, type: 'f64' },
    cdOff: { offset: 24, type: 'f64' },
    cdOn: { offset: 32, type: 'f64' },
  },
};

export const CheckResult: StructLayout<
  | 'status'
  | 'layoutVersion'
  | 'componentCount'
  | 'stageCount'
  | 'referenceLength'
  | 'referenceArea'
  | 'instanceCount'
  | 'bodyCount'
  | 'finCount'
  | 'tubeFinCount'
> = {
  size: 48,
  align: 8,
  fields: {
    status: { offset: 0, type: 'u32' },
    layoutVersion: { offset: 4, type: 'u32' },
    componentCount: { offset: 8, type: 'u32' },
    stageCount: { offset: 12, type: 'u32' },
    referenceLength: { offset: 16, type: 'f64' },
    referenceArea: { offset: 24, type: 'f64' },
    instanceCount: { offset: 32, type: 'u32' },
    bodyCount: { offset: 36, type: 'u32' },
    finCount: { offset: 40, type: 'u32' },
    tubeFinCount: { offset: 44, type: 'u32' },
  },
};

export const ModelEntry: StructLayout<'id' | 'reserved'> = {
  size: 8,
  align: 4,
  fields: {
    id: { offset: 0, type: 'u32' },
    reserved: { offset: 4, type: 'u32' },
  },
};

export const AeroPart: StructLayout<
  | 'kind'
  | 'index'
  | 'activeInstances'
  | 'instanceCount'
  | 'cdOverridden'
  | 'cdOverriddenByAncestor'
  | 'overrideCd'
  | 'roughness'
  | 'cdBodyMode'
  | 'cdBodyIncludesBase'
  | 'cdBodyRatio'
  | 'cdReferenceRadius'
> = {
  size: 64,
  align: 8,
  fields: {
    kind: { offset: 0, type: 'u32' },
    index: { offset: 4, type: 'u32' },
    activeInstances: { offset: 8, type: 'u32' },
    instanceCount: { offset: 12, type: 'u32' },
    cdOverridden: { offset: 16, type: 'u32' },
    cdOverriddenByAncestor: { offset: 20, type: 'u32' },
    overrideCd: { offset: 24, type: 'f64' },
    roughness: { offset: 32, type: 'f64' },
    cdBodyMode: { offset: 40, type: 'u32' },
    cdBodyIncludesBase: { offset: 44, type: 'u32' },
    cdBodyRatio: { offset: 48, type: 'f64' },
    cdReferenceRadius: { offset: 56, type: 'f64' },
  },
};

export const AeroInstance: StructLayout<
  | 'component'
  | 'kind'
  | 'index'
  | 'instanceNumber'
  | 'rotationXx'
  | 'rotationXy'
  | 'rotationXz'
  | 'translateX'
  | 'xRotation'
> = {
  size: 56,
  align: 8,
  fields: {
    component: { offset: 0, type: 'u32' },
    kind: { offset: 4, type: 'u32' },
    index: { offset: 8, type: 'u32' },
    instanceNumber: { offset: 12, type: 'u32' },
    rotationXx: { offset: 16, type: 'f64' },
    rotationXy: { offset: 24, type: 'f64' },
    rotationXz: { offset: 32, type: 'f64' },
    translateX: { offset: 40, type: 'f64' },
    xRotation: { offset: 48, type: 'f64' },
  },
};

export const BodyAero: StructLayout<
  | 'isTube'
  | 'noseShape'
  | 'shape'
  | 'terminal'
  | 'assembly'
  | 'reserved'
  | 'cna'
  | 'cp'
  | 'planformArea'
  | 'planformCenter'
  | 'length'
  | 'foreRadius'
  | 'aftRadius'
  | 'fineness'
  | 'shapeParameter'
  | 'sinphi'
  | 'frontalArea'
  | 'wetArea'
  | 'diskArea'
  | 'baseArea'
  | 'nozzleArea'
> = {
  size: 144,
  align: 8,
  fields: {
    isTube: { offset: 0, type: 'u32' },
    noseShape: { offset: 4, type: 'u32' },
    shape: { offset: 8, type: 'u32' },
    terminal: { offset: 12, type: 'u32' },
    assembly: { offset: 16, type: 'u32' },
    reserved: { offset: 20, type: 'u32' },
    cna: { offset: 24, type: 'f64' },
    cp: { offset: 32, type: 'f64' },
    planformArea: { offset: 40, type: 'f64' },
    planformCenter: { offset: 48, type: 'f64' },
    length: { offset: 56, type: 'f64' },
    foreRadius: { offset: 64, type: 'f64' },
    aftRadius: { offset: 72, type: 'f64' },
    fineness: { offset: 80, type: 'f64' },
    shapeParameter: { offset: 88, type: 'f64' },
    sinphi: { offset: 96, type: 'f64' },
    frontalArea: { offset: 104, type: 'f64' },
    wetArea: { offset: 112, type: 'f64' },
    diskArea: { offset: 120, type: 'f64' },
    baseArea: { offset: 128, type: 'f64' },
    nozzleArea: { offset: 136, type: 'f64' },
  },
};

export const FinAero: StructLayout<
  | 'interferenceFinCount'
  | 'hasNaca'
  | 'crossSection'
  | 'airfoil'
  | 'rectangular'
  | 'chordOffset'
  | 'finArea'
  | 'span'
  | 'macSpan'
  | 'macLead'
  | 'macLength'
  | 'cosGamma'
  | 'cosGammaLead'
  | 'aspectRatio'
  | 'bodyRadius'
  | 'afterbodyFactor'
  | 'rootLead'
  | 'rootTrail'
  | 'nacaRootChord'
  | 'nacaTipChord'
  | 'nacaSweep'
  | 'nacaBodyEnd'
  | 'thickness'
  | 'rollSum'
  | 'cantAngle'
  | 'airfoilLeDiamond'
  | 'airfoilTeDiamond'
  | 'finLeRadius'
> = {
  size: 200,
  align: 8,
  fields: {
    interferenceFinCount: { offset: 0, type: 'u32' },
    hasNaca: { offset: 4, type: 'u32' },
    crossSection: { offset: 8, type: 'u32' },
    airfoil: { offset: 12, type: 'u32' },
    rectangular: { offset: 16, type: 'u32' },
    chordOffset: { offset: 20, type: 'u32' },
    finArea: { offset: 24, type: 'f64' },
    span: { offset: 32, type: 'f64' },
    macSpan: { offset: 40, type: 'f64' },
    macLead: { offset: 48, type: 'f64' },
    macLength: { offset: 56, type: 'f64' },
    cosGamma: { offset: 64, type: 'f64' },
    cosGammaLead: { offset: 72, type: 'f64' },
    aspectRatio: { offset: 80, type: 'f64' },
    bodyRadius: { offset: 88, type: 'f64' },
    afterbodyFactor: { offset: 96, type: 'f64' },
    rootLead: { offset: 104, type: 'f64' },
    rootTrail: { offset: 112, type: 'f64' },
    nacaRootChord: { offset: 120, type: 'f64' },
    nacaTipChord: { offset: 128, type: 'f64' },
    nacaSweep: { offset: 136, type: 'f64' },
    nacaBodyEnd: { offset: 144, type: 'f64' },
    thickness: { offset: 152, type: 'f64' },
    rollSum: { offset: 160, type: 'f64' },
    cantAngle: { offset: 168, type: 'f64' },
    airfoilLeDiamond: { offset: 176, type: 'f64' },
    airfoilTeDiamond: { offset: 184, type: 'f64' },
    finLeRadius: { offset: 192, type: 'f64' },
  },
};

export const TubeFinAero: StructLayout<
  | 'outerRadius'
  | 'chord'
  | 'aspectRatio'
  | 'cna'
  | 'bodyRadius'
  | 'innerDiameter'
  | 'innerArea'
  | 'frontalArea'
  | 'intersticeArea'
  | 'wettedArea'
> = {
  size: 80,
  align: 8,
  fields: {
    outerRadius: { offset: 0, type: 'f64' },
    chord: { offset: 8, type: 'f64' },
    aspectRatio: { offset: 16, type: 'f64' },
    cna: { offset: 24, type: 'f64' },
    bodyRadius: { offset: 32, type: 'f64' },
    innerDiameter: { offset: 40, type: 'f64' },
    innerArea: { offset: 48, type: 'f64' },
    frontalArea: { offset: 56, type: 'f64' },
    intersticeArea: { offset: 64, type: 'f64' },
    wettedArea: { offset: 72, type: 'f64' },
  },
};

export const LugAero: StructLayout<'length' | 'innerDiameter' | 'innerArea' | 'frontalArea'> = {
  size: 32,
  align: 8,
  fields: {
    length: { offset: 0, type: 'f64' },
    innerDiameter: { offset: 8, type: 'f64' },
    innerArea: { offset: 16, type: 'f64' },
    frontalArea: { offset: 24, type: 'f64' },
  },
};

export const ButtonAero: StructLayout<
  'instanceCount' | 'positionOffset' | 'totalHeight' | 'outerDiameter' | 'innerDiameter' | 'innerHeight'
> = {
  size: 40,
  align: 8,
  fields: {
    instanceCount: { offset: 0, type: 'u32' },
    positionOffset: { offset: 4, type: 'u32' },
    totalHeight: { offset: 8, type: 'f64' },
    outerDiameter: { offset: 16, type: 'f64' },
    innerDiameter: { offset: 24, type: 'f64' },
    innerHeight: { offset: 32, type: 'f64' },
  },
};

export const AeroResult: StructLayout<'status' | 'instanceCount' | 'cp' | 'cna' | 'cn'> = {
  size: 32,
  align: 8,
  fields: {
    status: { offset: 0, type: 'u32' },
    instanceCount: { offset: 4, type: 'u32' },
    cp: { offset: 8, type: 'f64' },
    cna: { offset: 16, type: 'f64' },
    cn: { offset: 24, type: 'f64' },
  },
};

export const SweepRequest: StructLayout<'pointCount' | 'reserved' | 'aoa' | 'theta' | 'rollRate'> = {
  size: 32,
  align: 8,
  fields: {
    pointCount: { offset: 0, type: 'u32' },
    reserved: { offset: 4, type: 'u32' },
    aoa: { offset: 8, type: 'f64' },
    theta: { offset: 16, type: 'f64' },
    rollRate: { offset: 24, type: 'f64' },
  },
};

export const SweepPoint: StructLayout<'mach' | 'altitude' | 'hasAltitude' | 'reserved'> = {
  size: 24,
  align: 8,
  fields: {
    mach: { offset: 0, type: 'f64' },
    altitude: { offset: 8, type: 'f64' },
    hasAltitude: { offset: 16, type: 'u32' },
    reserved: { offset: 20, type: 'u32' },
  },
};

export const SweepResult: StructLayout<'status' | 'pointCount' | 'partCount' | 'reserved'> = {
  size: 16,
  align: 4,
  fields: {
    status: { offset: 0, type: 'u32' },
    pointCount: { offset: 4, type: 'u32' },
    partCount: { offset: 8, type: 'u32' },
    reserved: { offset: 12, type: 'u32' },
  },
};

export const SweepPointResult: StructLayout<
  | 'cp'
  | 'cna'
  | 'offTotal'
  | 'offFriction'
  | 'offPressure'
  | 'offBase'
  | 'onTotal'
  | 'onFriction'
  | 'onPressure'
  | 'onBase'
> = {
  size: 80,
  align: 8,
  fields: {
    cp: { offset: 0, type: 'f64' },
    cna: { offset: 8, type: 'f64' },
    offTotal: { offset: 16, type: 'f64' },
    offFriction: { offset: 24, type: 'f64' },
    offPressure: { offset: 32, type: 'f64' },
    offBase: { offset: 40, type: 'f64' },
    onTotal: { offset: 48, type: 'f64' },
    onFriction: { offset: 56, type: 'f64' },
    onPressure: { offset: 64, type: 'f64' },
    onBase: { offset: 72, type: 'f64' },
  },
};

export const StageEntry: StructLayout<
  'core' | 'active' | 'upper' | 'separationEvent' | 'separationDelay' | 'separationAltitude'
> = {
  size: 32,
  align: 8,
  fields: {
    core: { offset: 0, type: 'u32' },
    active: { offset: 4, type: 'u32' },
    upper: { offset: 8, type: 'u32' },
    separationEvent: { offset: 12, type: 'u32' },
    separationDelay: { offset: 16, type: 'f64' },
    separationAltitude: { offset: 24, type: 'f64' },
  },
};

export const MotorEntry: StructLayout<
  | 'pointCount'
  | 'curveOffset'
  | 'ignitionEvent'
  | 'stage'
  | 'motorCount'
  | 'instanceCount'
  | 'radialOffset'
  | 'placementOffset'
  | 'placementCount'
  | 'nozzleOffset'
  | 'nozzleCount'
  | 'assembly'
  | 'ignitionDelay'
  | 'ejectionDelay'
  | 'nozzleExitDiameter'
  | 'mountX'
  | 'motorX'
  | 'unitRotationalInertia'
  | 'unitLongitudinalInertia'
> = {
  size: 104,
  align: 8,
  fields: {
    pointCount: { offset: 0, type: 'u32' },
    curveOffset: { offset: 4, type: 'u32' },
    ignitionEvent: { offset: 8, type: 'u32' },
    stage: { offset: 12, type: 'u32' },
    motorCount: { offset: 16, type: 'u32' },
    instanceCount: { offset: 20, type: 'u32' },
    radialOffset: { offset: 24, type: 'u32' },
    placementOffset: { offset: 28, type: 'u32' },
    placementCount: { offset: 32, type: 'u32' },
    nozzleOffset: { offset: 36, type: 'u32' },
    nozzleCount: { offset: 40, type: 'u32' },
    assembly: { offset: 44, type: 'u32' },
    ignitionDelay: { offset: 48, type: 'f64' },
    ejectionDelay: { offset: 56, type: 'f64' },
    nozzleExitDiameter: { offset: 64, type: 'f64' },
    mountX: { offset: 72, type: 'f64' },
    motorX: { offset: 80, type: 'f64' },
    unitRotationalInertia: { offset: 88, type: 'f64' },
    unitLongitudinalInertia: { offset: 96, type: 'f64' },
  },
};

export const MotorPlacement: StructLayout<
  'r00' | 'r01' | 'r02' | 'r10' | 'r11' | 'r12' | 'r20' | 'r21' | 'r22' | 'tx' | 'ty' | 'tz'
> = {
  size: 96,
  align: 8,
  fields: {
    r00: { offset: 0, type: 'f64' },
    r01: { offset: 8, type: 'f64' },
    r02: { offset: 16, type: 'f64' },
    r10: { offset: 24, type: 'f64' },
    r11: { offset: 32, type: 'f64' },
    r12: { offset: 40, type: 'f64' },
    r20: { offset: 48, type: 'f64' },
    r21: { offset: 56, type: 'f64' },
    r22: { offset: 64, type: 'f64' },
    tx: { offset: 72, type: 'f64' },
    ty: { offset: 80, type: 'f64' },
    tz: { offset: 88, type: 'f64' },
  },
};

export const MassBody: StructLayout<'x' | 'y' | 'z' | 'mass' | 'ixx' | 'iyy' | 'izz'> = {
  size: 56,
  align: 8,
  fields: {
    x: { offset: 0, type: 'f64' },
    y: { offset: 8, type: 'f64' },
    z: { offset: 16, type: 'f64' },
    mass: { offset: 24, type: 'f64' },
    ixx: { offset: 32, type: 'f64' },
    iyy: { offset: 40, type: 'f64' },
    izz: { offset: 48, type: 'f64' },
  },
};

export const MotorTimelineRow: StructLayout<'ignition' | 'burnout' | 'ejection'> = {
  size: 24,
  align: 8,
  fields: {
    ignition: { offset: 0, type: 'f64' },
    burnout: { offset: 8, type: 'f64' },
    ejection: { offset: 16, type: 'f64' },
  },
};

export const MotorEvalResult: StructLayout<
  | 'status'
  | 'motorCount'
  | 'placementCount'
  | 'reserved'
  | 'thrust'
  | 'nozzleArea'
  | 'thrustCorrection'
  | 'thrustForce'
  | 'motorX'
  | 'motorY'
  | 'motorZ'
  | 'motorMass'
  | 'motorIxx'
  | 'motorIyy'
  | 'x'
  | 'y'
  | 'z'
  | 'mass'
  | 'ixx'
  | 'iyy'
  | 'jetDamping'
> = {
  size: 152,
  align: 8,
  fields: {
    status: { offset: 0, type: 'u32' },
    motorCount: { offset: 4, type: 'u32' },
    placementCount: { offset: 8, type: 'u32' },
    reserved: { offset: 12, type: 'u32' },
    thrust: { offset: 16, type: 'f64' },
    nozzleArea: { offset: 24, type: 'f64' },
    thrustCorrection: { offset: 32, type: 'f64' },
    thrustForce: { offset: 40, type: 'f64' },
    motorX: { offset: 48, type: 'f64' },
    motorY: { offset: 56, type: 'f64' },
    motorZ: { offset: 64, type: 'f64' },
    motorMass: { offset: 72, type: 'f64' },
    motorIxx: { offset: 80, type: 'f64' },
    motorIyy: { offset: 88, type: 'f64' },
    x: { offset: 96, type: 'f64' },
    y: { offset: 104, type: 'f64' },
    z: { offset: 112, type: 'f64' },
    mass: { offset: 120, type: 'f64' },
    ixx: { offset: 128, type: 'f64' },
    iyy: { offset: 136, type: 'f64' },
    jetDamping: { offset: 144, type: 'f64' },
  },
};

export const MotorEvalRow: StructLayout<'state' | 'active' | 'motorTime' | 'thrust' | 'eachMass' | 'eachCmX'> = {
  size: 40,
  align: 8,
  fields: {
    state: { offset: 0, type: 'u32' },
    active: { offset: 4, type: 'u32' },
    motorTime: { offset: 8, type: 'f64' },
    thrust: { offset: 16, type: 'f64' },
    eachMass: { offset: 24, type: 'f64' },
    eachCmX: { offset: 32, type: 'f64' },
  },
};

export const PlacementEvalRow: StructLayout<'x' | 'y' | 'z' | 'mass'> = {
  size: 32,
  align: 8,
  fields: {
    x: { offset: 0, type: 'f64' },
    y: { offset: 8, type: 'f64' },
    z: { offset: 16, type: 'f64' },
    mass: { offset: 24, type: 'f64' },
  },
};

export const RecoveryEntry: StructLayout<
  | 'deployEvent'
  | 'assembly'
  | 'stage'
  | 'instances'
  | 'id'
  | 'drogue'
  | 'stageHasDrogue'
  | 'reserved'
  | 'deployDelay'
  | 'deployAltitude'
  | 'cd'
  | 'area'
> = {
  size: 64,
  align: 8,
  fields: {
    deployEvent: { offset: 0, type: 'u32' },
    assembly: { offset: 4, type: 'u32' },
    stage: { offset: 8, type: 'u32' },
    instances: { offset: 12, type: 'u32' },
    id: { offset: 16, type: 'u32' },
    drogue: { offset: 20, type: 'u32' },
    stageHasDrogue: { offset: 24, type: 'u32' },
    reserved: { offset: 28, type: 'u32' },
    deployDelay: { offset: 32, type: 'f64' },
    deployAltitude: { offset: 40, type: 'f64' },
    cd: { offset: 48, type: 'f64' },
    area: { offset: 56, type: 'f64' },
  },
};

export const DampingFin: StructLayout<'fins' | 'planformArea' | 'midchordX'> = {
  size: 24,
  align: 8,
  fields: {
    fins: { offset: 0, type: 'f64' },
    planformArea: { offset: 8, type: 'f64' },
    midchordX: { offset: 16, type: 'f64' },
  },
};

export const FlightOptions: StructLayout<
  | 'geodetic'
  | 'gravityModel'
  | 'atmosphere'
  | 'atmosphereLevelCount'
  | 'windLevelCount'
  | 'windAgl'
  | 'randomSeed'
  | 'stepper'
  | 'guideAware'
  | 'dragRowCount'
  | 'dragHasAoa'
  | 'stabilityRowCount'
  | 'stabilityHasAoa'
  | 'expressions'
  | 'airStart'
  | 'stopSimulation'
  | 'stopStep'
  | 'ruleCount'
  | 'rollControl'
  | 'rollReserved'
  | 'rodLength'
  | 'rodAngle'
  | 'rodDirection'
  | 'launchLatitude'
  | 'launchLongitude'
  | 'launchAltitude'
  | 'temperature'
  | 'pressure'
  | 'relativeHumidity'
  | 'constantGravity'
  | 'maxAngleStep'
  | 'timeStep'
  | 'maxTime'
  | 'windAverage'
  | 'windStdDeviation'
  | 'windDirection'
  | 'recoverySpeedWarning'
  | 'mainHighSpeedWarning'
  | 'mainLowSpeedWarning'
  | 'railProbeSpeed'
  | 'airStartAltitude'
  | 'airStartVelocity'
  | 'stopTime'
  | 'rollStartTime'
  | 'rollSetPoint'
  | 'rollFinRate'
  | 'rollMaxFinAngle'
  | 'rollKp'
  | 'rollKi'
> = {
  size: 312,
  align: 8,
  fields: {
    geodetic: { offset: 0, type: 'u32' },
    gravityModel: { offset: 4, type: 'u32' },
    atmosphere: { offset: 8, type: 'u32' },
    atmosphereLevelCount: { offset: 12, type: 'u32' },
    windLevelCount: { offset: 16, type: 'u32' },
    windAgl: { offset: 20, type: 'u32' },
    randomSeed: { offset: 24, type: 'u32' },
    stepper: { offset: 28, type: 'u32' },
    guideAware: { offset: 32, type: 'u32' },
    dragRowCount: { offset: 36, type: 'u32' },
    dragHasAoa: { offset: 40, type: 'u32' },
    stabilityRowCount: { offset: 44, type: 'u32' },
    stabilityHasAoa: { offset: 48, type: 'u32' },
    expressions: { offset: 52, type: 'u32' },
    airStart: { offset: 56, type: 'u32' },
    stopSimulation: { offset: 60, type: 'u32' },
    stopStep: { offset: 64, type: 'u32' },
    ruleCount: { offset: 68, type: 'u32' },
    rollControl: { offset: 72, type: 'u32' },
    rollReserved: { offset: 76, type: 'u32' },
    rodLength: { offset: 80, type: 'f64' },
    rodAngle: { offset: 88, type: 'f64' },
    rodDirection: { offset: 96, type: 'f64' },
    launchLatitude: { offset: 104, type: 'f64' },
    launchLongitude: { offset: 112, type: 'f64' },
    launchAltitude: { offset: 120, type: 'f64' },
    temperature: { offset: 128, type: 'f64' },
    pressure: { offset: 136, type: 'f64' },
    relativeHumidity: { offset: 144, type: 'f64' },
    constantGravity: { offset: 152, type: 'f64' },
    maxAngleStep: { offset: 160, type: 'f64' },
    timeStep: { offset: 168, type: 'f64' },
    maxTime: { offset: 176, type: 'f64' },
    windAverage: { offset: 184, type: 'f64' },
    windStdDeviation: { offset: 192, type: 'f64' },
    windDirection: { offset: 200, type: 'f64' },
    recoverySpeedWarning: { offset: 208, type: 'f64' },
    mainHighSpeedWarning: { offset: 216, type: 'f64' },
    mainLowSpeedWarning: { offset: 224, type: 'f64' },
    railProbeSpeed: { offset: 232, type: 'f64' },
    airStartAltitude: { offset: 240, type: 'f64' },
    airStartVelocity: { offset: 248, type: 'f64' },
    stopTime: { offset: 256, type: 'f64' },
    rollStartTime: { offset: 264, type: 'f64' },
    rollSetPoint: { offset: 272, type: 'f64' },
    rollFinRate: { offset: 280, type: 'f64' },
    rollMaxFinAngle: { offset: 288, type: 'f64' },
    rollKp: { offset: 296, type: 'f64' },
    rollKi: { offset: 304, type: 'f64' },
  },
};

export const FlightRule: StructLayout<
  'action' | 'event' | 'target' | 'quantity' | 'comparison' | 'reserved' | 'value' | 'delay'
> = {
  size: 40,
  align: 8,
  fields: {
    action: { offset: 0, type: 'u32' },
    event: { offset: 4, type: 'u32' },
    target: { offset: 8, type: 'u32' },
    quantity: { offset: 12, type: 'u32' },
    comparison: { offset: 16, type: 'u32' },
    reserved: { offset: 20, type: 'u32' },
    value: { offset: 24, type: 'f64' },
    delay: { offset: 32, type: 'f64' },
  },
};

export const FlightTableRow: StructLayout<'mach' | 'aoa' | 'a' | 'b' | 'c'> = {
  size: 40,
  align: 8,
  fields: {
    mach: { offset: 0, type: 'f64' },
    aoa: { offset: 8, type: 'f64' },
    a: { offset: 16, type: 'f64' },
    b: { offset: 24, type: 'f64' },
    c: { offset: 32, type: 'f64' },
  },
};

export const FlightLevel: StructLayout<'altitude' | 'a' | 'b' | 'c'> = {
  size: 32,
  align: 8,
  fields: {
    altitude: { offset: 0, type: 'f64' },
    a: { offset: 8, type: 'f64' },
    b: { offset: 16, type: 'f64' },
    c: { offset: 24, type: 'f64' },
  },
};

export const ExpressionSet: StructLayout<'expressionCount' | 'partCount' | 'opCount' | 'constantCount'> = {
  size: 16,
  align: 4,
  fields: {
    expressionCount: { offset: 0, type: 'u32' },
    partCount: { offset: 4, type: 'u32' },
    opCount: { offset: 8, type: 'u32' },
    constantCount: { offset: 12, type: 'u32' },
  },
};

export const ExpressionEntry: StructLayout<'opOffset' | 'opCount' | 'partOffset' | 'partCount'> = {
  size: 16,
  align: 4,
  fields: {
    opOffset: { offset: 0, type: 'u32' },
    opCount: { offset: 4, type: 'u32' },
    partOffset: { offset: 8, type: 'u32' },
    partCount: { offset: 12, type: 'u32' },
  },
};

export const ExpressionPart: StructLayout<
  'kind' | 'seriesKind' | 'series' | 'opOffset' | 'opCount' | 'endOffset' | 'endCount' | 'reserved'
> = {
  size: 32,
  align: 4,
  fields: {
    kind: { offset: 0, type: 'u32' },
    seriesKind: { offset: 4, type: 'u32' },
    series: { offset: 8, type: 'u32' },
    opOffset: { offset: 12, type: 'u32' },
    opCount: { offset: 16, type: 'u32' },
    endOffset: { offset: 20, type: 'u32' },
    endCount: { offset: 24, type: 'u32' },
    reserved: { offset: 28, type: 'u32' },
  },
};

export const ExpressionOp: StructLayout<'code' | 'arg'> = {
  size: 8,
  align: 4,
  fields: {
    code: { offset: 0, type: 'u32' },
    arg: { offset: 4, type: 'u32' },
  },
};

export const ReplayPoint: StructLayout<'stored' | 'posted' | 'timeStep'> = {
  size: 16,
  align: 8,
  fields: {
    stored: { offset: 0, type: 'u32' },
    posted: { offset: 4, type: 'u32' },
    timeStep: { offset: 8, type: 'f64' },
  },
};

export const ReplayHeader: StructLayout<'ran' | 'expressionCount'> = {
  size: 8,
  align: 4,
  fields: {
    ran: { offset: 0, type: 'u32' },
    expressionCount: { offset: 4, type: 'u32' },
  },
};

export const FlightHeader: StructLayout<
  | 'status'
  | 'end'
  | 'abortCause'
  | 'rowCount'
  | 'eventCount'
  | 'branchCount'
  | 'warningCount'
  | 'failure'
  | 'expressionCount'
  | 'reserved'
  | 'endTime'
  | 'maxAltitude'
  | 'maxVelocity'
  | 'maxAcceleration'
  | 'maxMach'
  | 'timeToApogee'
  | 'flightTime'
  | 'groundHitVelocity'
  | 'launchRodVelocity'
  | 'deploymentVelocity'
  | 'optimumDelay'
  | 'railLength'
  | 'failureX'
  | 'failureY'
  | 'failureZ'
  | 'failureW'
> = {
  size: 168,
  align: 8,
  fields: {
    status: { offset: 0, type: 'u32' },
    end: { offset: 4, type: 'u32' },
    abortCause: { offset: 8, type: 'u32' },
    rowCount: { offset: 12, type: 'u32' },
    eventCount: { offset: 16, type: 'u32' },
    branchCount: { offset: 20, type: 'u32' },
    warningCount: { offset: 24, type: 'u32' },
    failure: { offset: 28, type: 'u32' },
    expressionCount: { offset: 32, type: 'u32' },
    reserved: { offset: 36, type: 'u32' },
    endTime: { offset: 40, type: 'f64' },
    maxAltitude: { offset: 48, type: 'f64' },
    maxVelocity: { offset: 56, type: 'f64' },
    maxAcceleration: { offset: 64, type: 'f64' },
    maxMach: { offset: 72, type: 'f64' },
    timeToApogee: { offset: 80, type: 'f64' },
    flightTime: { offset: 88, type: 'f64' },
    groundHitVelocity: { offset: 96, type: 'f64' },
    launchRodVelocity: { offset: 104, type: 'f64' },
    deploymentVelocity: { offset: 112, type: 'f64' },
    optimumDelay: { offset: 120, type: 'f64' },
    railLength: { offset: 128, type: 'f64' },
    failureX: { offset: 136, type: 'f64' },
    failureY: { offset: 144, type: 'f64' },
    failureZ: { offset: 152, type: 'f64' },
    failureW: { offset: 160, type: 'f64' },
  },
};

export const FlightRow: StructLayout<
  | 'time'
  | 'altitude'
  | 'altitudeAboveSea'
  | 'velocityZ'
  | 'velocityTotal'
  | 'accelerationZ'
  | 'accelerationX'
  | 'accelerationY'
  | 'accelerationBodyX'
  | 'accelerationBodyY'
  | 'accelerationBodyZ'
  | 'accelerationTotal'
  | 'positionX'
  | 'positionY'
  | 'positionXy'
  | 'positionDirection'
  | 'velocityXy'
  | 'accelerationXy'
  | 'latitude'
  | 'longitude'
  | 'aoa'
  | 'rollRate'
  | 'pitchRate'
  | 'yawRate'
  | 'orientationTheta'
  | 'orientationPhi'
  | 'mass'
  | 'motorMass'
  | 'longitudinalInertia'
  | 'rotationalInertia'
  | 'gravity'
  | 'cpLocation'
  | 'cgLocation'
  | 'stability'
  | 'dampingRatio'
  | 'naturalFrequency'
  | 'machNumber'
  | 'reynoldsNumber'
  | 'thrustForce'
  | 'thrustCorrection'
  | 'thrustWeightRatio'
  | 'dragForce'
  | 'dragCoeff'
  | 'frictionDragCoeff'
  | 'pressureDragCoeff'
  | 'baseDragCoeff'
  | 'axialDragCoeff'
  | 'normalForceCoeff'
  | 'cna'
  | 'pitchMomentCoeff'
  | 'yawMomentCoeff'
  | 'sideForceCoeff'
  | 'rollMomentCoeff'
  | 'rollForcingCoeff'
  | 'rollDampingCoeff'
  | 'pitchDampingMomentCoeff'
  | 'dampingMomentCoeff'
  | 'dampingMomentCoeffAerodynamic'
  | 'dampingMomentCoeffPropulsive'
  | 'correctiveMomentCoeff'
  | 'windVelocity'
  | 'windDirection'
  | 'airTemperature'
  | 'airPressure'
  | 'airDensity'
  | 'speedOfSound'
  | 'referenceLength'
  | 'referenceArea'
  | 'timeStep'
  | 'coriolisAcceleration'
  | 'computationTime'
> = {
  size: 568,
  align: 8,
  fields: {
    time: { offset: 0, type: 'f64' },
    altitude: { offset: 8, type: 'f64' },
    altitudeAboveSea: { offset: 16, type: 'f64' },
    velocityZ: { offset: 24, type: 'f64' },
    velocityTotal: { offset: 32, type: 'f64' },
    accelerationZ: { offset: 40, type: 'f64' },
    accelerationX: { offset: 48, type: 'f64' },
    accelerationY: { offset: 56, type: 'f64' },
    accelerationBodyX: { offset: 64, type: 'f64' },
    accelerationBodyY: { offset: 72, type: 'f64' },
    accelerationBodyZ: { offset: 80, type: 'f64' },
    accelerationTotal: { offset: 88, type: 'f64' },
    positionX: { offset: 96, type: 'f64' },
    positionY: { offset: 104, type: 'f64' },
    positionXy: { offset: 112, type: 'f64' },
    positionDirection: { offset: 120, type: 'f64' },
    velocityXy: { offset: 128, type: 'f64' },
    accelerationXy: { offset: 136, type: 'f64' },
    latitude: { offset: 144, type: 'f64' },
    longitude: { offset: 152, type: 'f64' },
    aoa: { offset: 160, type: 'f64' },
    rollRate: { offset: 168, type: 'f64' },
    pitchRate: { offset: 176, type: 'f64' },
    yawRate: { offset: 184, type: 'f64' },
    orientationTheta: { offset: 192, type: 'f64' },
    orientationPhi: { offset: 200, type: 'f64' },
    mass: { offset: 208, type: 'f64' },
    motorMass: { offset: 216, type: 'f64' },
    longitudinalInertia: { offset: 224, type: 'f64' },
    rotationalInertia: { offset: 232, type: 'f64' },
    gravity: { offset: 240, type: 'f64' },
    cpLocation: { offset: 248, type: 'f64' },
    cgLocation: { offset: 256, type: 'f64' },
    stability: { offset: 264, type: 'f64' },
    dampingRatio: { offset: 272, type: 'f64' },
    naturalFrequency: { offset: 280, type: 'f64' },
    machNumber: { offset: 288, type: 'f64' },
    reynoldsNumber: { offset: 296, type: 'f64' },
    thrustForce: { offset: 304, type: 'f64' },
    thrustCorrection: { offset: 312, type: 'f64' },
    thrustWeightRatio: { offset: 320, type: 'f64' },
    dragForce: { offset: 328, type: 'f64' },
    dragCoeff: { offset: 336, type: 'f64' },
    frictionDragCoeff: { offset: 344, type: 'f64' },
    pressureDragCoeff: { offset: 352, type: 'f64' },
    baseDragCoeff: { offset: 360, type: 'f64' },
    axialDragCoeff: { offset: 368, type: 'f64' },
    normalForceCoeff: { offset: 376, type: 'f64' },
    cna: { offset: 384, type: 'f64' },
    pitchMomentCoeff: { offset: 392, type: 'f64' },
    yawMomentCoeff: { offset: 400, type: 'f64' },
    sideForceCoeff: { offset: 408, type: 'f64' },
    rollMomentCoeff: { offset: 416, type: 'f64' },
    rollForcingCoeff: { offset: 424, type: 'f64' },
    rollDampingCoeff: { offset: 432, type: 'f64' },
    pitchDampingMomentCoeff: { offset: 440, type: 'f64' },
    dampingMomentCoeff: { offset: 448, type: 'f64' },
    dampingMomentCoeffAerodynamic: { offset: 456, type: 'f64' },
    dampingMomentCoeffPropulsive: { offset: 464, type: 'f64' },
    correctiveMomentCoeff: { offset: 472, type: 'f64' },
    windVelocity: { offset: 480, type: 'f64' },
    windDirection: { offset: 488, type: 'f64' },
    airTemperature: { offset: 496, type: 'f64' },
    airPressure: { offset: 504, type: 'f64' },
    airDensity: { offset: 512, type: 'f64' },
    speedOfSound: { offset: 520, type: 'f64' },
    referenceLength: { offset: 528, type: 'f64' },
    referenceArea: { offset: 536, type: 'f64' },
    timeStep: { offset: 544, type: 'f64' },
    coriolisAcceleration: { offset: 552, type: 'f64' },
    computationTime: { offset: 560, type: 'f64' },
  },
};

export const FlightEventRow: StructLayout<'kind' | 'source' | 'index' | 'reserved' | 'time'> = {
  size: 24,
  align: 8,
  fields: {
    kind: { offset: 0, type: 'u32' },
    source: { offset: 4, type: 'u32' },
    index: { offset: 8, type: 'u32' },
    reserved: { offset: 12, type: 'u32' },
    time: { offset: 16, type: 'f64' },
  },
};

export const FlightBranchRow: StructLayout<
  'stage' | 'end' | 'abortCause' | 'rowCount' | 'eventCount' | 'expressions' | 'endTime'
> = {
  size: 32,
  align: 8,
  fields: {
    stage: { offset: 0, type: 'u32' },
    end: { offset: 4, type: 'u32' },
    abortCause: { offset: 8, type: 'u32' },
    rowCount: { offset: 12, type: 'u32' },
    eventCount: { offset: 16, type: 'u32' },
    expressions: { offset: 20, type: 'u32' },
    endTime: { offset: 24, type: 'f64' },
  },
};

export const FlightWarningRow: StructLayout<'kind' | 'source' | 'value'> = {
  size: 16,
  align: 8,
  fields: {
    kind: { offset: 0, type: 'u32' },
    source: { offset: 4, type: 'u32' },
    value: { offset: 8, type: 'f64' },
  },
};

export const BatchHeader: StructLayout<'sampleCount' | 'modelCount' | 'metrics' | 'expressionCount'> = {
  size: 16,
  align: 4,
  fields: {
    sampleCount: { offset: 0, type: 'u32' },
    modelCount: { offset: 4, type: 'u32' },
    metrics: { offset: 8, type: 'u32' },
    expressionCount: { offset: 12, type: 'u32' },
  },
};

export const BatchModel: StructLayout<'offset' | 'length'> = {
  size: 8,
  align: 4,
  fields: {
    offset: { offset: 0, type: 'u32' },
    length: { offset: 4, type: 'u32' },
  },
};

export const BatchSample: StructLayout<
  'model' | 'optionsOffset' | 'optionsLength' | 'probeOffset' | 'probeLength' | 'reserved'
> = {
  size: 24,
  align: 4,
  fields: {
    model: { offset: 0, type: 'u32' },
    optionsOffset: { offset: 4, type: 'u32' },
    optionsLength: { offset: 8, type: 'u32' },
    probeOffset: { offset: 12, type: 'u32' },
    probeLength: { offset: 16, type: 'u32' },
    reserved: { offset: 20, type: 'u32' },
  },
};

export const BatchResultRow: StructLayout<
  | 'status'
  | 'failure'
  | 'flownAgain'
  | 'reserved'
  | 'failureX'
  | 'failureY'
  | 'failureZ'
  | 'failureW'
  | 'maxAltitude'
  | 'maxVelocity'
  | 'maxAcceleration'
  | 'maxMach'
  | 'timeToApogee'
  | 'flightTime'
  | 'groundHitVelocity'
  | 'launchRodVelocity'
  | 'deploymentVelocity'
  | 'optimumDelay'
> = {
  size: 128,
  align: 8,
  fields: {
    status: { offset: 0, type: 'u32' },
    failure: { offset: 4, type: 'u32' },
    flownAgain: { offset: 8, type: 'u32' },
    reserved: { offset: 12, type: 'u32' },
    failureX: { offset: 16, type: 'f64' },
    failureY: { offset: 24, type: 'f64' },
    failureZ: { offset: 32, type: 'f64' },
    failureW: { offset: 40, type: 'f64' },
    maxAltitude: { offset: 48, type: 'f64' },
    maxVelocity: { offset: 56, type: 'f64' },
    maxAcceleration: { offset: 64, type: 'f64' },
    maxMach: { offset: 72, type: 'f64' },
    timeToApogee: { offset: 80, type: 'f64' },
    flightTime: { offset: 88, type: 'f64' },
    groundHitVelocity: { offset: 96, type: 'f64' },
    launchRodVelocity: { offset: 104, type: 'f64' },
    deploymentVelocity: { offset: 112, type: 'f64' },
    optimumDelay: { offset: 120, type: 'f64' },
  },
};

export const SweepPartResult: StructLayout<
  'cdTotal' | 'cd' | 'friction' | 'pressure' | 'base' | 'rollForce' | 'rollDamp' | 'cna' | 'cp'
> = {
  size: 72,
  align: 8,
  fields: {
    cdTotal: { offset: 0, type: 'f64' },
    cd: { offset: 8, type: 'f64' },
    friction: { offset: 16, type: 'f64' },
    pressure: { offset: 24, type: 'f64' },
    base: { offset: 32, type: 'f64' },
    rollForce: { offset: 40, type: 'f64' },
    rollDamp: { offset: 48, type: 'f64' },
    cna: { offset: 56, type: 'f64' },
    cp: { offset: 64, type: 'f64' },
  },
};
