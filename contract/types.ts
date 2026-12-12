// The shapes the app and every engine backend share. SI and radians unless a field says otherwise.
// It lives with astra and imports nothing, so astra builds without the app; web re-exports it as src/engine/types.ts.

export const MATERIAL_TYPES = ["bulk", "surface", "line"] as const;

export type MaterialType = (typeof MATERIAL_TYPES)[number];

/** Desktop's document material database (`DocumentPreferences.getDatabase(type)`), in `<docprefs><docmaterials>`. */
export interface DocumentMaterial {
  name: string;
  type: MaterialType;
  // SI: bulk kg/m^3, surface kg/m^2, line kg/m.
  density: number;
  // Pa: desktop's `inPlaneShearModulus`, 0 when unset.
  shearModulus?: number;
  group?: string;
}

/** Desktop's custom expressions (`OpenRocketDocument.getCustomExpressions`, `<datatypes>`). */
export interface CustomExpression {
  name: string;
  /** What other expressions call it. */
  symbol: string;
  unit: string;
  expression: string;
}

export type NoseShape =
  "ogive" | "conical" | "ellipsoid" | "power" | "parabolic" | "haack";

export interface MotorSpec {
  /** The common name (`F67`) the kernel and a `.ork` match on; F67C and F67W share it. */
  designation: string;
  code?: string;
  manufacturer?: string;
  diameter: number;
  length: number;
  /** s, N, and motor mass in kg at each time. */
  times: number[];
  thrusts: number[];
  masses: number[];
  /** m, from the motor's leading end. */
  cgX: number;
  /** s. Use {@link PLUGGED_DELAY} for a plugged motor. */
  ejectionDelay: number;
  curveSrc?: string;
  /** A save embeds this curve even under a catalog motor's name. */
  imported?: true;
  type?: MotorType;
  /**
   * m: the manufacturer's published nozzle exit, for the MMRocket model only. Flown when the stage leaves its nozzle
   * exit diameter blank and the aerodynamic model is `mmrocket`; never on OpenRocket's model, which flies a blank as
   * no nozzle, as desktop does.
   */
  publishedNozzleExit?: number;
}

export type MotorType = "SU" | "reload" | "hybrid";

/** The kernel's `Motor.PLUGGED_DELAY` is Infinity, which JSON turns into null. */
export const PLUGGED_DELAY = 1e9;

export type SimStepper = "rk4" | "rk6";

/**
 * The aerodynamic models, by the id the app stores: OpenRocket's own Extended Barrowman, or MMRocket, mmrocket-sim's
 * model built on RASAero II's methods. Astra flies each (engine-astra/ts/aero/models.ts); OpenRocket only its own.
 */
export const AERO_MODEL_IDS = ["openrocket", "mmrocket"] as const;
export type AeroModelId = (typeof AERO_MODEL_IDS)[number];

export interface SimulationOptions {
  launchRodLength?: number;
  /** Radians from vertical. */
  launchRodAngle?: number;
  /** Compass heading, radians (default π/2). */
  launchRodDirection?: number;
  windAverage?: number;
  windStdDeviation?: number;
  /** Radians. Ignored when windLevels is set. */
  windDirection?: number;
  /** altitude m, speed m/s, direction radians, stddev m/s. */
  windLevels?: {
    altitude: number;
    speed: number;
    direction: number;
    stddev: number;
  }[];
  windAltitudeReference?: "msl" | "agl";
  geodetic?: "flat" | "spherical" | "wgs84";
  gravityModel?: "wgs" | "constant";
  /** m/s^2. */
  constantGravity?: number;
  /** Radians. */
  maxAngleStep?: number;
  stepper?: SimStepper;
  launchAltitude?: number;
  /** K. */
  temperature?: number;
  /** Pa. */
  pressure?: number;
  /** Fraction (0..1). */
  relativeHumidity?: number;
  /** altitude m MSL, K, Pa, humidity fraction. */
  atmosphereLevels?: {
    altitude: number;
    temperature: number;
    pressure: number;
    relativeHumidity: number;
  }[];
  /** Degrees, not radians. */
  launchLatitude?: number;
  /** Degrees, not radians. */
  launchLongitude?: number;
  timeStep?: number;
  maxTime?: number;
  randomSeed?: number;
  /** m/s. */
  recoverySpeedWarn?: number;
  mainHighSpeedWarn?: number;
  mainLowSpeedWarn?: number;
  /** Off keeps the flight bit-identical to upstream (`api/GuideClearanceListener.java`). */
  guideAwareRodClearance?: boolean;
  /**
   * What the rocket leaves from, for `guideAwareRodClearance`: a rail follows the rail buttons, a rod the launch lugs,
   * each falling back to the other kind when the design has none of its own. Absent means a rod.
   */
  launcher?: 'rail' | 'rod';
  /** m/s. */
  railExitMinSpeed?: number;
  /**
   * Omitted follows the backend's default (`setAeroModelDefault`); it stays set on the design afterward. A backend
   * that does not fly the model refuses it.
   */
  aeroModel?: AeroModelId;
  /** CSV rows, header first (`mach[,aoa],cd`): flies this drag table in place of Barrowman. */
  dragLookup?: string[];
  /** CSV rows, header first (`mach[,aoa],cn,cm,cp`, CP in m): flies this table in place of Barrowman. */
  stabilityLookup?: string[];
  series?: "summary" | "full";
  /** Recorded as series keyed by `$` and the symbol. One with a fault is left out. */
  expressions?: CustomExpression[];
  /** Astra only ({@link ASTRA_ONLY_OPTIONS}): desktop's AirStart extension. */
  airStart?: AirStart;
  /** Astra only: desktop's StopSimulation extension. */
  stopSimulation?: StopSimulation;
  /** Astra only: the event rules, in order. */
  rules?: FlightRule[];
  /** Astra only: desktop's RollControl extension. */
  rollControl?: RollControl;
}

/** The options only astra flies; the OpenRocket backends refuse a flight that sets one. */
export const ASTRA_ONLY_OPTIONS = [
  "airStart",
  "stopSimulation",
  "rules",
  "rollControl",
] as const satisfies readonly (keyof SimulationOptions)[];

/** Desktop OpenRocket's AirStart extension: the flight starts this far above the launch site (m), moving this fast (m/s) along the rocket's axis. */
export interface AirStart {
  altitude: number;
  velocity: number;
}

/**
 * Desktop OpenRocket's StopSimulation extension: the flight ends once its time reaches `time` (s, a whole number, as
 * desktop reads it) or its steps, over every branch, reach `step`.
 */
export interface StopSimulation {
  time: number;
  step: number;
}

/**
 * Desktop OpenRocket's RollControl extension: from `startTime` (s) a PI controller (gains `kp`, `ki`) turns the fin
 * set named `controlFinName` toward a roll rate of `setPoint` (rad/s), at no more than `finRate` (rad/s) and within
 * `maxFinAngle` (rad).
 */
export interface RollControl {
  controlFinName: string;
  startTime: number;
  setPoint: number;
  finRate: number;
  maxFinAngle: number;
  kp: number;
  ki: number;
}

/** The events a stop rule can end a flight at. */
export type FlightRuleEvent =
  | "LAUNCHROD"
  | "BURNOUT"
  | "STAGE_SEPARATION"
  | "APOGEE"
  | "RECOVERY_DEVICE_DEPLOYMENT";

/** What a rule waits for: the altitude above the launch site (m) or the total speed (m/s) going above or below a value. */
export interface RuleCondition {
  quantity: "altitude" | "speed";
  comparison: "above" | "below";
  value: number;
}

/**
 * An event rule, astra's own. A stop rule ends each branch at the first such event it handles. An ignite or deploy rule
 * acts once its condition first holds after the rocket has left the launch guide, `delay` seconds later, and the stage
 * or device it names no longer follows its own configured ignition or deployment.
 */
export type FlightRule =
  | { action: "stop"; event: FlightRuleEvent }
  | { action: "ignite"; stageId: string; when: RuleCondition; delay?: number }
  | { action: "deploy"; deviceId: string; when: RuleCondition; delay?: number };

export interface StaticInfo {
  length: number;
  lengthAerodynamic: number;
  /** kg, with the motor. */
  mass: number;
  /** kg, no motor. */
  massEmpty: number;
  /** m from nose tip, no motor. */
  cgEmpty: number;
  /** m from nose tip, with the motor. */
  cg: number;
  cp: number;
  cna: number;
  /** Do not re-derive: the app lacks `CaliberUnit`'s denominator. */
  stabilityCalibers: number;
  /** Not `(cp - cg) / length`: `length` includes non-aerodynamic parts. */
  stabilityPercent: number;
  refDiameter: number;
  /** kg·m², with the motor. */
  rollInertia: number;
  /** kg·m², with the motor. */
  pitchInertia: number;
  warnings: number;
  warningTexts: string[];
  /** Not from the engine's static JSON: filled by `computeStaticInfo`. */
  cd?: number;
}

export type ComponentType =
  | "stage"
  | "nosecone"
  | "transition"
  | "bodytube"
  | "trapezoidfinset"
  | "ellipticalfinset"
  | "freeformfinset"
  | "tubefinset"
  | "innertube"
  | "tubecoupler"
  | "centeringring"
  | "bulkhead"
  | "engineblock"
  | "launchlug"
  | "railbutton"
  // mmrocket-sim's .ork extension elements. A fairing flies as mass alone on OpenRocket and with
  // mmrocket-sim's drag and strake lift on astra; a protuberance flies on astra only.
  | "fairing"
  | "protuberance"
  | "parachute"
  | "streamer"
  | "shockcord"
  | "masscomponent"
  // Nested under a body component, never at the rocket root.
  | "podset"
  | "parallelstage";

export type IgnitionEvent =
  "automatic" | "launch" | "ejectioncharge" | "burnout" | "never";

export interface ComponentPosition {
  /** `after` forces offset to 0 (RocketComponent.setAfter), not getAsPosition's `outerLength + offset`. */
  method: "top" | "middle" | "bottom" | "absolute" | "after";
  /** meters */
  offset: number;
  /** `orkExport` restores this only while `resolved` still matches the offset. */
  ork?: { method: "absolute" | "after"; offset: number; resolved: number };
}

/** Remaining keys are SI, radians (engine-java ComponentFactory). */
export interface ComponentNode {
  type: ComponentType;
  id?: string;
  name?: string;
  /** kg/m^3 */
  density?: number;
  position?: ComponentPosition;
  children?: ComponentNode[];
  [param: string]: unknown;
}

export interface RevisionEntry {
  id: string;
  /** `YYYY-MM-DD`. */
  date: string;
  note: string;
}

export interface RocketTree {
  name?: string;
  designer?: string;
  kitName?: string;
  comment?: string;
  revision?: string;
  /** App-only notes: desktop has no field for these three, see `orkDesignNotes`. */
  kitManufacturer?: string;
  kitPartNumber?: string;
  revisionLog?: RevisionEntry[];
  designType?: string;
  /** Carried only: the app always measures against `maximum`. */
  referenceType?: string;
  customReference?: number;
  xmlExtra?: string[];
  docExtra?: string[];
  documentMaterials?: DocumentMaterial[];
  customExpressions?: CustomExpression[];
  /** Desktop's Photo Studio settings, as its core keeps them: element name to text (`photoSettings.ts`). */
  photoStudio?: Record<string, string>;
  /** Static readouts add a massless tail cone; flights never do (`engineTree.ts`). Saved as that cone in an .ork. */
  baseDragHack?: boolean;
  components: ComponentNode[];
}

export const DESIGN_TYPES = [
  "original",
  "commercial_kit",
  "clone_kit",
  "upscale_kit",
  "downscale_kit",
  "modified_kit",
  "kit_bash",
] as const;

export interface FlightSummary {
  maxAltitude: number;
  maxVelocity: number;
  maxAcceleration: number;
  maxMachNumber: number;
  timeToApogee: number;
  flightTime: number;
  groundHitVelocity: number;
  launchRodVelocity: number;
  deploymentVelocity: number | null;
  /** s. */
  optimumDelay: number | null;
  /** m. Null when no rod is long enough; absent when not requested. */
  railLengthNeeded?: number | null;
}

/** `FlightEvent.Type` names, so a misspelled event fails to compile. */
export type FlightEventType =
  | "LAUNCH"
  | "IGNITION"
  | "LIFTOFF"
  | "LAUNCHROD"
  | "BURNOUT"
  | "EJECTION_CHARGE"
  | "STAGE_SEPARATION"
  | "APOGEE"
  | "RECOVERY_DEVICE_DEPLOYMENT"
  | "GROUND_HIT"
  | "SIMULATION_END"
  | "ALTITUDE"
  | "TUMBLE"
  | "SIM_WARN"
  | "SIM_ABORT"
  | "EXCEPTION";

export interface FlightEvent {
  type: FlightEventType;
  time: number;
  /** Not unique: unnamed parts share a default name. */
  source?: string;
  /** Absent from a result read from a file. */
  sourceId?: string;
}

export interface FlightSeries {
  time: number[];
  altitude: number[];
  velocity: number[];
  acceleration: number[];
  mass: number[];
  thrust: number[];
  drag: number[];
  mach: number[];
  /** calibers */
  stability: number[];
  cpLocation: number[];
  cgLocation: number[];
  /** rad */
  aoa: number[];
  /** NaN/Infinity arrive as JSON null. */
  [symbol: string]: (number | null)[] | undefined;
}

/** Branch 0 is the sustainer stack (same as the top-level data). */
export interface FlightBranch {
  name: string;
  events: FlightEvent[];
  series: FlightSeries;
}

export interface EngineWarning {
  key: string;
  message: string;
  priority?: "LOW" | "NORMAL" | "HIGH";
  sourceIds?: string[];
}

export interface FlightResult {
  summary: FlightSummary;
  events: FlightEvent[];
  series: FlightSeries;
  branches?: FlightBranch[];
  warnings?: EngineWarning[];
  warningTexts?: string[];
  /** The custom expressions flown, in their order. */
  expressions?: Pick<CustomExpression, "symbol" | "name" | "unit">[];
}

/** SI. */
export interface ComponentInfo {
  length: number;
  /** A fin set's is all fins combined. */
  mass: number;
  sectionMass: number;
  /** From the component's own front. */
  cgX: number;
  /** From the nose tip. */
  positionX: number;
  cordLength?: number;
  lineLength?: number;
  cd?: number;
}

/** SI. */
export interface ComponentMass {
  key?: string;
  /** Not unique; join on `key`. */
  name: string;
  eachMass: number;
  mass: number;
  /** From the nose tip. */
  cg: number;
}

export interface AeroSweepOptions {
  machMin?: number;
  machMax?: number;
  machStep?: number;
  aoaDeg?: number;
  /** Degrees. */
  thetaDeg?: number;
  /** rad/s; roll damping reads zero without it. */
  rollRate?: number;
  /** [mach, altitude m] pairs. */
  machAlt?: [number, number][];
}

export interface DragCurve {
  total: number[];
  friction: number[];
  pressure: number[];
  base: number[];
}

export interface AeroSweep {
  machs: number[];
  hasNozzle: boolean;
  /** Non-finite cells arrive as null, not 0 (a genuine 0 is valid). */
  nonFinite?: number;
  /** m from the nose tip. */
  cp: number[];
  /** Per radian, kernel reference area. */
  cna: number[];
  powerOff: DragCurve;
  powerOn: DragCurve;
  components: {
    /** Join on this, not `name` (unnamed parts share one). */
    key?: string;
    name: string;
    /** All instances; sums to the rocket's drag. */
    cd: (number | null)[];
    cdInstance?: (number | null)[];
    instances?: number;
    type?: string;
    friction?: (number | null)[];
    pressure?: (number | null)[];
    base?: (number | null)[];
    cna?: (number | null)[];
    /** m from the nose tip. */
    cp?: (number | null)[];
    rollForce?: (number | null)[];
    rollDamp?: (number | null)[];
  }[];
}

export interface MotorStatistics {
  /** s between the crossings of 5% of peak thrust, not to the last sample. */
  burnTime: number;
  averageThrust: number;
  maxThrust: number;
  totalImpulse: number;
}

/** The flight summary figures a batch can report. */
export type BatchMetric =
  | "maxAltitude"
  | "maxVelocity"
  | "maxAcceleration"
  | "maxMachNumber"
  | "timeToApogee"
  | "flightTime"
  | "groundHitVelocity"
  | "launchRodVelocity"
  | "deploymentVelocity"
  | "optimumDelay";

/**
 * How a batch reduces a custom expression's series to one figure, over the first branch's points that have a value:
 * the largest, the smallest, the last, or the value at apogee (the first point whose altitude equals the highest
 * within MathUtil.EPSILON, the point the summary's time to apogee reads). The event-based ones
 * ({@link AstraOnlyReduction}) are astra's alone.
 */
export type ExpressionReduction =
  "max" | "min" | "final" | "apogee" | AstraOnlyReduction;

/**
 * The value at the first branch's first burnout, recovery device deployment or stage separation, interpolated at the
 * event's time as the summary reads the speed at a deployment; none when the event never happens. Only astra
 * computes these: the OpenRocket backends refuse a batch that asks for one (`batchBySimulating`).
 */
export type AstraOnlyReduction = "atBurnout" | "atDeployment" | "atSeparation";

export const ASTRA_ONLY_REDUCTIONS: readonly AstraOnlyReduction[] = [
  "atBurnout",
  "atDeployment",
  "atSeparation",
];

/** A custom expression a batch calculates in every sample, and how it is reduced. */
export interface BatchExpression extends CustomExpression {
  reduction: ExpressionReduction;
}

/**
 * Many flights of one built design. Each sample's options are laid over `base`. The batch calculates `expressions`
 * (in list order, each reading those before it, as a flight does) and no others: `expressions` in `base` or a sample
 * is ignored.
 */
export interface BatchRequest {
  base?: SimulationOptions;
  samples: SimulationOptions[];
  metrics: readonly BatchMetric[];
  expressions?: readonly BatchExpression[];
}

/**
 * One per sample, in order. A sample that fails reports why and does not stop the rest. `expressions` holds one
 * figure per requested expression, in the request's order (null for one that has a fault or no finite value), when
 * the request has any.
 */
export type BatchSummary =
  | {
      figures: Partial<Record<BatchMetric, number | null>>;
      expressions?: (number | null)[];
    }
  | { error: string };
