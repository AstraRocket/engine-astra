// The astra design: a handle on a design the kernel built from the app's tree (kernel/src/api.rs), set up like an
// OpenRocket design (motors, ignition, grounded stages) and read through the same methods. Every answer is the
// kernel's; this file only calls it.
//
// The design keeps its tree and the setters it was given, so a design built before a kernel trapped is built again,
// as it was, on the kernel loaded after it.
//
// The contract's shapes are astra's own (../contract/types.ts), so this imports nothing from the app.
import type { AstraKernel } from './kernel';
import type {
  AeroModelId,
  AeroSweep,
  AeroSweepOptions,
  BatchRequest,
  BatchSummary,
  ComponentInfo,
  ComponentMass,
  FlightResult,
  IgnitionEvent,
  MotorSpec,
  MotorStatistics,
  SimulationOptions,
  StaticInfo,
} from '../contract/types';

/** What a design reads from its backend: the loaded kernel, and the length unit warnings compare text in. */
export interface DesignEnvironment {
  /** Read at each call that needs it: a backend may replace a kernel that trapped. */
  readonly kernel: AstraKernel | null;
  /** Read at each call, as OpenRocket reads its global default unit. */
  lengthUnit: () => string;
}

/** What is wrong with a custom expression's symbol and formula: the facade's codes, null for nothing. */
export interface ExpressionFault {
  symbol: 'empty' | 'characters' | 'function' | 'taken' | null;
  expression: 'empty' | 'characters' | 'formula' | null;
}

/** One aero table node, or one direct evaluation: the whole rocket's CP (m), CNa, CN and drag power off and on. */
export interface TableRowValues {
  cp: number;
  cna: number;
  cn: number;
  cdOff: number;
  cdOn: number;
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
export interface MotorTiming extends MotorIdentity {
  ignition: number;
  burnout: number;
  ejection: number;
}

/** The motors and the rocket at one time on the motor timeline (kernel/src/layout.rs, MotorEvalResult). */
export interface MotorTotals {
  status: number;
  motorCount: number;
  placementCount: number;
  reserved: number;
  thrust: number;
  nozzleArea: number;
  thrustCorrection: number;
  thrustForce: number;
  motorX: number;
  motorY: number;
  motorZ: number;
  motorMass: number;
  motorIxx: number;
  motorIyy: number;
  x: number;
  y: number;
  z: number;
  mass: number;
  ixx: number;
  iyy: number;
  jetDamping: number;
}

/** One motor at a time on its timeline (MotorEvalRow): THRUST_* state, its stage active, its time, thrust and mass. */
export interface MotorStateRow extends MotorIdentity {
  state: number;
  active: number;
  motorTime: number;
  thrust: number;
  eachMass: number;
  eachCmX: number;
}

/** The motors and the rocket at one time on the motor timeline. */
export interface MotorState {
  /** Thrust, nozzle area and correction, the motors' and the rocket's CG, mass and inertias, jet damping. */
  totals: MotorTotals;
  motors: MotorStateRow[];
  /** One per parent copy of each mount: the cluster's CG and mass, with its motor's index. */
  placements: { x: number; y: number; z: number; mass: number; motor: number }[];
}

export type FlightEnd = 'ground' | 'maxTime' | 'abort';

/** Where and why a flight or one of its branches stopped. */
export interface FlightStop {
  reason: FlightEnd;
  time: number;
  abortCause?: string;
}

/** OpenRocket's FlightResult, with where and why each branch stopped. */
export interface AstraFlight extends FlightResult {
  /** The first branch's. */
  end: FlightStop;
  /** Every branch's, in the branches' order. */
  branchEnds: FlightStop[];
}

/** A read astra does not implement. */
export class AstraNotImplemented extends Error {
  constructor(readonly method: string) {
    super(`astra does not implement ${method} yet`);
    this.name = 'AstraNotImplemented';
  }
}

/**
 * A read that needs the kernel while none is loaded: it is loading (again, after one that trapped was dropped), or
 * its load failed. Not AstraNotImplemented: astra implements the read, and answers it once the kernel is back.
 */
export class AstraKernelUnavailable extends Error {
  constructor(readonly method: string) {
    super(`astra cannot answer ${method}: its kernel is not loaded (it is loading, or its load failed)`);
    this.name = 'AstraKernelUnavailable';
  }
}

export interface AstraDesign {
  setMotorById(componentId: string, motor: MotorSpec): void;
  setMotorIgnitionById(componentId: string, event: IgnitionEvent, delayS?: number): void;
  setStageActiveById(componentId: string, active: boolean): void;
  /** The app's aerodynamic model: exactly its term replacements, every other one off. */
  setAeroModel(model: AeroModelId): void;
  setRogersKbf(enabled: boolean): void;
  /** astra only, with no contract setter: OpenRocket's setSupersonicAero. */
  setSupersonicAero(enabled: boolean): void;
  /** astra only, with no contract setter: OpenRocket's setStubbyNoseDrag. */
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
  /** kg: the structure with every stage on but these, as a build of the configuration that grounds them weighs it. */
  dryMass(groundedStageIds: readonly string[]): number;
  /**
   * The whole rocket's CP (m), CNa and CN at a Mach number, angle of attack and roll angle (rad): what
   * BarrowmanStabilityCalculator.calculateNonAxialForces gives a fresh FlightConditions moved to them.
   */
  aeroForces(mach: number, aoaRad: number, thetaRad: number): { cp: number; cna: number; cn: number };
  /**
   * astra only, with no contract read: each loaded motor's ignition, burnout and ejection from launch, the motor
   * events handled alone (kernel/src/sim/motor/timeline.rs). Equal events can come out in another order than a flight
   * takes them.
   */
  motorTimeline(): MotorTiming[];
  /**
   * astra only, with no contract read: the motors and the rocket at a time (s) on that timeline: thrust (corrected for
   * an air pressure in Pa, standard by default), the motors' mass and the launch configuration's mass, CG and inertia.
   */
  motorState(timeS: number, pressurePa?: number): MotorState;
  /**
   * OpenRocketEngine.simulateJson's FlightResult, with where and why each branch stopped: the flight to the ground,
   * every separated stage flown as a branch of its own, recovery, tumbling and warnings included.
   */
  flight(options?: SimulationOptions): AstraFlight;
  /**
   * The contract's runBatch on this design: every sample flown for its summary figures and its expressions' figures
   * alone, each the figures flight gives the same options to the bit, or the message it throws.
   */
  batch(request: BatchRequest): BatchSummary[];
  /**
   * astra only, for the kernel's goldens: the model and options buffers the flight's front end compiles, and the rail
   * exit probe's options when asked for, each as its bytes.
   */
  flightBuffers(options?: SimulationOptions): { model: number[]; options: number[]; probe: number[] | null };
  /** astra only, for the kernel's batch goldens: the batch runner's models and samples buffers for a request. */
  batchBuffers(request: BatchRequest): { models: number[]; samples: number[] };
  /**
   * astra only, for comparing the kernel's evaluator with OpenRocket's on OpenRocket's own data: a recorded branch
   * replayed through the expressions the options calculate. Each point holds the built-in types' values in
   * expressionSymbols' order, whether the listener ran there, the time step then, and the storedBits parts stored by it.
   */
  replayExpressions(options: SimulationOptions, points: readonly ReplayPoint[]): { ran: boolean; expressions: number[][] };
  /** Frees the design in the kernel; every call after it throws. */
  free(): void;
}

/** One recorded point of a branch, as replayExpressions reads it. */
export interface ReplayPoint {
  values: number[];
  posted: boolean;
  timeStep: number;
  stored: number;
}

/** The kernel's handle on a design, and the kernel and length unit it was made in. */
interface Handle {
  kernel: AstraKernel;
  id: number;
  unit: string;
}

/** Frees a dropped design's handle, unless its kernel has since trapped. */
const dropped = new FinalizationRegistry<{ handle: Handle | null }>((held) => {
  const h = held.handle;
  if (h !== null && !h.kernel.dead()) h.kernel.designFree(h.id);
});

class KernelDesign implements AstraDesign {
  /** The setters this design took, in order, to build it again on a fresh kernel. */
  private readonly calls: [string, unknown[]][] = [];
  private readonly held: { handle: Handle | null } = { handle: null };
  private freed = false;

  constructor(
    private readonly tree: unknown,
    private readonly env: DesignEnvironment,
  ) {
    dropped.register(this, this.held, this);
    // A bad tree is refused at once when the kernel is loaded; otherwise at the first call.
    if (env.kernel !== null) this.handle('build');
  }

  /** The design in the kernel loaded now, built and set up again when the kernel is not the one it was made in. */
  private handle(method: string): Handle {
    if (this.freed) throw new Error('This astra design was freed');
    const kernel = this.env.kernel;
    if (kernel === null) throw new AstraKernelUnavailable(method);
    let h = this.held.handle;
    if (h === null || h.kernel !== kernel) {
      if (h !== null && !h.kernel.dead()) h.kernel.designFree(h.id);
      this.held.handle = null;
      const unit = this.env.lengthUnit();
      const id = kernel.designNew(this.tree, unit);
      h = { kernel, id, unit };
      try {
        for (const [name, args] of this.calls) kernel.designCall(id, name, args);
      } catch (e) {
        if (!kernel.dead()) kernel.designFree(id);
        throw e;
      }
      this.held.handle = h;
    }
    const unit = this.env.lengthUnit();
    if (unit !== h.unit) {
      kernel.designCall(h.id, 'setLengthUnit', [unit]);
      h.unit = unit;
    }
    return h;
  }

  private read<T>(method: string, ...args: unknown[]): T {
    const h = this.handle(method);
    return h.kernel.designCall(h.id, method, args) as T;
  }

  private set(method: string, ...args: unknown[]): void {
    this.read(method, ...args);
    this.calls.push([method, args]);
  }

  setMotorById(componentId: string, motor: MotorSpec): void {
    this.set('setMotorById', componentId, motor);
  }
  setMotorIgnitionById(componentId: string, event: IgnitionEvent, delayS?: number): void {
    this.set('setMotorIgnitionById', componentId, event, delayS ?? null);
  }
  setStageActiveById(componentId: string, active: boolean): void {
    this.set('setStageActiveById', componentId, active);
  }
  setAeroModel(model: AeroModelId): void {
    this.set('setAeroModel', model);
  }
  setRogersKbf(enabled: boolean): void {
    this.set('setRogersKbf', enabled);
  }
  setSupersonicAero(enabled: boolean): void {
    this.set('setSupersonicAero', enabled);
  }
  setStubbyNoseFloor(enabled: boolean): void {
    this.set('setStubbyNoseFloor', enabled);
  }
  componentMasses(): ComponentMass[] {
    return this.read('componentMasses');
  }
  componentInfo(componentId: string): ComponentInfo {
    return this.read('componentInfo', componentId);
  }
  staticInfo(): StaticInfo {
    return this.read('staticInfo');
  }
  aeroSweep(options: AeroSweepOptions = {}): AeroSweep {
    return this.read('aeroSweep', options);
  }
  aeroTable(maxMach: number, maxAoaDeg: number): AeroTable {
    // The table lives in the kernel beside its design, and is built again with it.
    let built: { handle: Handle; index: number } | null = null;
    const table = (): { handle: Handle; index: number } => {
      const handle = this.handle('aeroTable');
      if (built === null || built.handle !== handle) {
        built = { handle, index: this.read<number>('aeroTable', maxMach, maxAoaDeg) };
      }
      return built;
    };
    table();
    const at = (method: string, mach: number, aoaRad: number): TableRowValues => {
      const { handle, index } = table();
      return handle.kernel.designCall(handle.id, method, [index, mach, aoaRad]) as TableRowValues;
    };
    return {
      lookup: (mach, aoaRad) => at('tableLookup', mach, aoaRad),
      direct: (mach, aoaRad) => at('tableDirect', mach, aoaRad),
    };
  }
  worstThetaDeg(mach?: number, aoaDeg?: number): number {
    return this.read('worstThetaDeg', mach ?? null, aoaDeg ?? null);
  }
  stageFigures(): { mass: number; stackCg: number }[] {
    return this.read('stageFigures');
  }

  dryMass(groundedStageIds: readonly string[]): number {
    return this.read('dryMass', [...groundedStageIds]);
  }
  aeroForces(mach: number, aoaRad: number, thetaRad: number): { cp: number; cna: number; cn: number } {
    return this.read('aeroForces', mach, aoaRad, thetaRad);
  }
  motorTimeline(): MotorTiming[] {
    return this.read('motorTimeline');
  }
  motorState(timeS: number, pressurePa?: number): MotorState {
    return this.read('motorState', timeS, pressurePa ?? null);
  }
  flight(options: SimulationOptions = {}): AstraFlight {
    return this.read('flight', options);
  }
  batch(request: BatchRequest): BatchSummary[] {
    return this.read('batch', request);
  }
  flightBuffers(options: SimulationOptions = {}): { model: number[]; options: number[]; probe: number[] | null } {
    return this.read('flightBuffers', options);
  }
  batchBuffers(request: BatchRequest): { models: number[]; samples: number[] } {
    return this.read('batchBuffers', request);
  }
  replayExpressions(options: SimulationOptions, points: readonly ReplayPoint[]): { ran: boolean; expressions: number[][] } {
    return this.read('replayExpressions', options, points);
  }
  free(): void {
    if (this.freed) return;
    this.freed = true;
    dropped.unregister(this);
    const h = this.held.handle;
    this.held.handle = null;
    if (h !== null && !h.kernel.dead()) h.kernel.designFree(h.id);
  }
}

/** Builds a design from the app's tree: refused at once (a bad tree) when the kernel is loaded. */
export function buildAstraDesign(tree: unknown, env: DesignEnvironment): AstraDesign {
  return new KernelDesign(tree, env);
}

type Curve = readonly (readonly [number, number])[];
type FairingEnd = 'streamlined' | 'halfround' | 'box';

/** The helpers web calls without a design, each the kernel's answer. */
export const astraHelpers = {
  /** api/Expressions read as OpenRocket reads it: what is wrong with each symbol and formula, in list order. */
  checkExpressions: (kernel: AstraKernel, list: readonly { symbol?: string; expression?: string }[]) =>
    kernel.call('checkExpressions', [list]) as ExpressionFault[],
  /** getMotorStatistics; throws for a curve OpenRocket cannot read. */
  motorStatistics: (kernel: AstraKernel, curve: Curve) => kernel.call('motorStatistics', [curve]) as MotorStatistics,
  /** getMotorSimilarity, 0 to 1; throws for a curve OpenRocket cannot read. */
  motorSimilarity: (kernel: AstraKernel, a: Curve, b: Curve) => kernel.call('motorSimilarity', [a, b]) as number,
  /** A fairing's two ends, as mmrocket-sim's shroudEnds reads them. */
  fairingEnds: (kernel: AstraKernel, node: unknown) =>
    kernel.call('fairingEnds', [node]) as { fore: FairingEnd; aft: FairingEnd },
  /** The app's tree with mmrocket-sim's fairings and drag bumps as the carriers astra flies. */
  attachmentCarriers: <T>(kernel: AstraKernel, tree: T) => kernel.call('attachmentCarriers', [tree]) as T,
  /** mmrocket-sim's frontal area (m²) of a W×H surface bump on a body of radius R, the crescent under it included. */
  surfaceBumpFrontalArea: (kernel: AstraKernel, radius: number, width: number, height: number) =>
    kernel.call('surfaceBumpFrontalArea', [radius, width, height]) as number,
  /** OpenRocketEngine.setLengthUnit's check: a length unit symbol OpenRocket knows. */
  isLengthUnit: (kernel: AstraKernel, symbol: string) => kernel.call('isLengthUnit', [symbol]) as boolean,
  /** The aero table's grid for a Mach number and angle (degrees): its nodes, angles in radians. */
  aeroTableGrid: (kernel: AstraKernel, maxMach: number, maxAoaDeg: number) =>
    kernel.call('aeroTableGrid', [maxMach, maxAoaDeg]) as { machs: number[]; aoasRad: number[] },
  /** The built-in symbols a custom expression can read, in FlightDataType.ALL_TYPES order. */
  expressionSymbols: (kernel: AstraKernel) => kernel.call('expressionSymbols', []) as string[],
  /** The STORED_* parts of a point (layout.rs), by name: what replayExpressions' points mark. */
  storedBits: (kernel: AstraKernel) => kernel.call('storedBits', []) as Record<string, number>,
  /** For the kernel's goldens: a recorded flight's buffers flown, as tests/flights/golden.txt prints it. */
  flightGoldenLine: (kernel: AstraKernel, name: string, model: Uint8Array, options: Uint8Array) =>
    kernel.call('flightGoldenLine', [name, [...model], [...options]]) as string,
  /** For the kernel's goldens: a recorded batch's buffers flown, as tests/batches/golden.txt prints it. */
  batchGoldenLine: (kernel: AstraKernel, name: string, models: Uint8Array, samples: Uint8Array) =>
    kernel.call('batchGoldenLine', [name, [...models], [...samples]]) as string,
};
