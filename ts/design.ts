// The astra front end's design: built from the app's tree, set up like an OpenRocket design (motors, ignition,
// grounded stages), and read through the same methods. A read astra does not implement yet throws
// AstraNotImplemented; astra never hands a read to another engine.
//
// The contract's shapes are astra's own (../contract/types.ts), so the front end imports nothing from the app.
import type {
  AstraKernel,
  MotorEvalResultValues,
  MotorEvalRowValues,
  MotorTimelineRowValues,
  PlacementEvalRowValues,
  TableRowValues,
} from "./kernel";
import type {
  AeroModelId,
  AeroSweep,
  AeroSweepOptions,
  BatchRequest,
  BatchSummary,
  ComponentInfo,
  ComponentMass,
  IgnitionEvent,
  MotorSpec,
  SimulationOptions,
  StaticInfo,
} from "../contract/types";
import type { AstraFlight } from "./sim/flight";

export type { AstraFlight, FlightEnd } from "./sim/flight";

/** What a design reads from its backend: the loaded kernel, and the length unit warnings compare text in. */
export interface DesignEnvironment {
  /** Read at each call that needs it: a backend may replace a kernel that trapped. */
  readonly kernel: AstraKernel | null;
  /** Read at each staticInfo, as OpenRocket reads its global default unit. */
  lengthUnit: () => string;
}

/** A design's aero table and, beside it, direct evaluation at any point. Angles in radians. */
export interface AeroTable {
  lookup(mach: number, aoaRad: number): TableRowValues;
  direct(mach: number, aoaRad: number): TableRowValues;
}

/** One loaded motor, in FlightConfiguration.getAllMotors order: its mount's app id and its designation. */
export interface MotorIdentity {
  mountId: string;
  designation: string;
}

/** A motor's events on the motor timeline (s): infinite for one that never comes. */
export type MotorTiming = MotorIdentity & MotorTimelineRowValues;

/** The motors and the rocket at one time on the motor timeline. */
export interface MotorState {
  /** Thrust, nozzle area and correction, the motors' and the rocket's CG, mass and inertias, jet damping. */
  totals: MotorEvalResultValues;
  motors: (MotorIdentity & MotorEvalRowValues)[];
  /** One per parent copy of each mount: the cluster's CG and mass, with its motor's index. */
  placements: (PlacementEvalRowValues & { motor: number })[];
}

/** A read astra does not implement yet. */
export class AstraNotImplemented extends Error {
  constructor(readonly method: string) {
    super(`astra does not implement ${method} yet`);
    this.name = "AstraNotImplemented";
  }
}

/**
 * A read that needs the kernel while none is loaded: it is loading (again, after one that trapped was dropped), or
 * its load failed. Not AstraNotImplemented: astra implements the read, and answers it once the kernel is back.
 */
export class AstraKernelUnavailable extends Error {
  constructor(readonly method: string) {
    super(
      `astra cannot answer ${method}: its kernel is not loaded (it is loading, or its load failed)`,
    );
    this.name = "AstraKernelUnavailable";
  }
}

export interface AstraDesign {
  setMotorById(componentId: string, motor: MotorSpec): void;
  setMotorIgnitionById(
    componentId: string,
    event: IgnitionEvent,
    delayS?: number,
  ): void;
  setStageActiveById(componentId: string, active: boolean): void;
  /** The app's aerodynamic model (aero/models.ts): exactly its term replacements, every other one off. */
  setAeroModel(model: AeroModelId): void;
  setRogersKbf(enabled: boolean): void;
  /** astra only, with no contract setter yet: OpenRocket's setSupersonicAero. */
  setSupersonicAero(enabled: boolean): void;
  /** astra only, with no contract setter yet: OpenRocket's setStubbyNoseDrag. */
  setStubbyNoseFloor(enabled: boolean): void;
  /** Rows in OpenRocket's order: every active part in tree order, then one row per motor designation by name. */
  componentMasses(): ComponentMass[];
  /** OpenRocketEngine.getComponentInfo: one part by its app id, recovery Cd included. */
  componentInfo(componentId: string): ComponentInfo;
  /** OpenRocketEngine.getStaticInfo. */
  staticInfo(): StaticInfo;
  /** OpenRocketEngine.getAeroSweep. */
  aeroSweep(options?: AeroSweepOptions): AeroSweep;
  /** The design's CP, CNa, CN and drag tabulated up to a Mach number and angle (degrees), on the stated grid. */
  aeroTable(maxMach: number, maxAoaDeg: number): AeroTable;
  /** OpenRocketEngine.getWorstThetaDeg. */
  worstThetaDeg(mach?: number, aoaDeg?: number): number;
  /** The first three stages: each one's structure mass alone, and the structure CG of the stack through it. */
  stageFigures(): { mass: number; stackCg: number }[];
  /**
   * The whole rocket's CP (m), CNa and CN from the kernel at a Mach number, angle of attack and roll angle (rad): what
   * BarrowmanStabilityCalculator.calculateNonAxialForces gives a fresh FlightConditions moved to them.
   */
  aeroForces(
    mach: number,
    aoaRad: number,
    thetaRad: number,
  ): { cp: number; cna: number; cn: number };
  /**
   * astra only, with no contract read: each loaded motor's ignition, burnout and ejection from launch, the motor
   * events handled alone with the simulation time landing on each event (kernel/src/sim/motor/timeline.rs,
   * run_timeline). Equal events can come out in another order than a flight takes them.
   */
  motorTimeline(): MotorTiming[];
  /**
   * astra only, with no contract read: the motors and the rocket at a time (s) on that timeline: thrust (corrected for
   * an air pressure in Pa, standard by default), the motors' mass and the launch configuration's mass, CG and inertia.
   */
  motorState(timeS: number, pressurePa?: number): MotorState;
  /**
   * OpenRocketEngine.simulateJson's FlightResult, with where and why each branch stopped: the flight to the ground,
   * every separated stage flown as a branch of its own, recovery, tumbling and warnings included, under either
   * stepper, the lookup tables, the guide-aware rod clearance and the rail exit probe, with the custom expressions
   * compiled by expressions/expressions.ts and calculated by the kernel after each step (kernel/src/sim/expressions/).
   */
  flight(options?: SimulationOptions): AstraFlight;
  /**
   * astra only: the model and options buffers a flight hands the kernel, and the rail exit probe's options when asked
   * for, for the kernel's own goldens.
   */
  flightBuffers(options?: SimulationOptions): {
    model: Uint8Array;
    options: Uint8Array;
    probe: Uint8Array | null;
  };
  /**
   * The contract's runBatch on this design: every sample flown in one kernel call for its summary figures and its
   * expressions' figures alone (kernel/src/sim/batch.rs), each the figures flight gives the same options to the bit,
   * or the message it throws.
   */
  batch(request: BatchRequest): BatchSummary[];
  /**
   * astra only: the models and samples buffers batch hands the kernel, for the kernel's own goldens, with the sample
   * and expression counts its answer holds.
   */
  batchBuffers(request: BatchRequest): {
    models: Uint8Array;
    samples: Uint8Array;
    count: number;
    expressions: number;
  };
}

export { buildAstraDesign } from "./mass/build";
