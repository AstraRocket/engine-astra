// astra's design: the app's tree built the way the facade builds it, set up through the same setters, and read through
// the facade's static reads (OpenRocketEngine.getComponentMasses, getComponentInfo and getStaticInfo). The design keeps
// its state between reads, as OpenRocket's does: a read can settle an automatic radius that the next read sees.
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
  RocketTree,
  SimulationOptions,
  StaticInfo,
} from "../../contract/types";
import {
  AstraKernelUnavailable,
  type AeroTable,
  type AstraDesign,
  type DesignEnvironment,
  type MotorIdentity,
  type MotorState,
  type MotorTiming,
} from "../design";
import { checkGeometry } from "../aero/checkGeometry";
import {
  AERO_MODEL_NAMES,
  compileAero,
  type AeroModel,
  type AeroOptions,
} from "../aero/compile";
import { AERO_MODEL_TERMS } from "../aero/models";
import { aeroSweep, finiteArg, toDegrees, toRadians } from "../aero/sweep";
import { aoaGrid, machGrid } from "../aero/table";
import {
  FlightWarningList,
  warningPriority,
  warningText,
} from "../aero/warnings";
import { FlightFailed, type AstraKernel, type FlightOutput } from "../kernel";
import type { CompiledMotors, MassBodyValues } from "../sim/motors";
import {
  failureMessage,
  flightSetup,
  shapeFlight,
  type AstraFlight,
  type FlightSetup,
} from "../sim/flight";
import type { RuleTargets } from "../sim/rules";
import {
  batchBuffers,
  batchReductions,
  batchSummary,
  type BatchFlight,
} from "../sim/batch";
import { STATUS_OK } from "../layout.generated";
import { SymmetricComponent } from "./body";
import { FinSet } from "./finSet";
import { ParallelStage } from "./assemblies";
import {
  AxialStage,
  FlightConfiguration,
  isMotorMount,
  type MotorConfig,
  type Rocket,
  type RocketComponent,
} from "./component";
import { buildRocket, ignitionEventOf } from "./factory";
import {
  calculateLaunch,
  calculateStructure,
  componentMassRows,
} from "./massCalculation";
import {
  MassObject,
  Parachute,
  RecoveryDevice,
  ShockCord,
} from "./massObjects";
import { CurveMotor } from "./motor";
import { mmax, must } from "./math";
import { withAttachmentCarriers } from "./bodyAttachments";

/** The contract's PLUGGED_DELAY (contract/types.ts): an ejection delay at or above it means a plugged motor. */
const PLUGGED_DELAY = 1e9;

/** AtmosphericConditions.STANDARD_PRESSURE (Pa): the pressure thrust curves are measured at. */
const STANDARD_PRESSURE = 101325;

/** Rocket.DEFAULT_REFERENCE_LENGTH: the reference diameter of a rocket with no body to measure. */
const DEFAULT_REFERENCE_LENGTH = 0.01;

/** The facade writes NaN and infinity as JSON null, which is what the app receives. */
const jsonNumber = (v: number): number =>
  Number.isFinite(v) ? v : (null as unknown as number);

/** OpenRocketEngine.requireFinite. */
function requireFinite(what: string, value: number): void {
  if (!Number.isFinite(value)) {
    throw new Error(
      `The design's ${what} is not a finite number (${value}); a dimension is probably out of range.`,
    );
  }
}

/** errorMessage's text of anything thrown. */
const errorText = (e: unknown): string =>
  e instanceof Error ? e.message : String(e);

/** stageFigures reports this many stages at most. */
const STAGE_FIGURES_LIMIT = 3;

/** The Mach number and angle of attack getStaticInfo evaluates the CP at. */
const STATIC_MACH = 0.3;

/** CaliberUnit.calculateCaliber over the active parts: the widest body diameter, or 1 cm. */
function caliber(rocket: Rocket): number {
  let cal = 0;
  for (const c of rocket.config.getActiveComponents()) {
    if (c instanceof SymmetricComponent) {
      const r1 = c.getForeRadius() * 2;
      const r2 = c.getAftRadius() * 2;
      cal = mmax3(cal, r1, r2);
    }
  }
  if (cal < 0.0001) cal = 0.01;
  return cal;
}

/** MathUtil.max(x, y, z). */
function mmax3(x: number, y: number, z: number): number {
  if (x > y || Number.isNaN(y)) return mmax(x, z);
  return mmax(y, z);
}

/** ReferenceType.MAXIMUM, the facade's: twice the widest body radius among the active parts. */
function referenceLength(
  rocket: Rocket,
  config: FlightConfiguration = rocket.config,
): number {
  let r = 0;
  for (const c of config.getActiveComponents()) {
    if (c instanceof SymmetricComponent) {
      r = Math.max(r, c.getForeRadius());
      r = Math.max(r, c.getAftRadius());
    }
  }
  r *= 2;
  if (r < 0.001) r = DEFAULT_REFERENCE_LENGTH;
  return r;
}

/**
 * Every set of active stages a flight can reach, as flags by stage number, the launch configuration's first. A stage
 * that can separate (not the sustainer, active, below an active stage, its separation event not NEVER) splits a set
 * into the stages above it, which fly on (clearStagesBelow), and itself with the stages below (clearStagesAbove).
 */
function stageSets(rocket: Rocket): boolean[][] {
  const stages = rocket.getStages();
  const launch = stages.map((s) =>
    rocket.config.isStageActive(s.getStageNumber()),
  );
  const sets = [launch];
  const seen = new Set([launch.join()]);
  for (let i = 0; i < sets.length; i++) {
    const set = sets[i]!;
    for (let k = 1; k < stages.length; k++) {
      if (!set[k] || !set[k - 1] || stages[k]!.separationEvent === "never")
        continue;
      for (const next of [
        set.map((a, j) => a && j < k),
        set.map((a, j) => a && j >= k),
      ]) {
        if (seen.has(next.join())) continue;
        seen.add(next.join());
        sets.push(next);
      }
    }
  }
  return sets;
}

/** A configuration of its own with exactly these stages active, the selected one left as it is. */
function configurationOf(
  rocket: Rocket,
  active: readonly boolean[],
): FlightConfiguration {
  const config = new FlightConfiguration(rocket);
  active.forEach((a, n) => config.setStageFlag(n, a));
  return config;
}

class Design implements AstraDesign {
  private readonly appIds = new Map<RocketComponent, string>();
  /** The kernel's term replacements this design evaluates with; none is OpenRocket's Extended Barrowman. */
  private readonly models = new Set<AeroModel>();
  /** Which published nozzle exits fly: only the MMRocket model's (resolveNozzle). */
  private aeroModel: AeroModelId = "openrocket";
  /**
   * The flight model last compiled and what it was compiled for (flightModelKey): a flight while the design stands
   * still flies it again. Every setter and every other read voids it, since a read can settle an automatic radius.
   */
  private compiledModel: {
    key: string;
    model: ReturnType<Design["compileFlightModel"]>;
  } | null = null;

  constructor(
    private readonly rocket: Rocket,
    private readonly ids: Map<string, RocketComponent>,
    private readonly env: DesignEnvironment,
  ) {
    for (const [id, c] of ids) this.appIds.set(c, id);
  }

  setMotorById(componentId: string, motor: MotorSpec): void {
    this.compiledModel = null;
    const mount = this.ids.get(componentId);
    if (mount === undefined || !isMotorMount(mount)) {
      throw new Error(`Component id '${componentId}' is not a motor mount`);
    }
    const published = motor.publishedNozzleExit;
    const config: MotorConfig = {
      motor: CurveMotor.fromSpec(motor),
      ignitionEvent: "automatic",
      ignitionDelay: 0,
      // The backend's toKernelDelay: the contract's plugged delay is Motor.PLUGGED_DELAY, infinity.
      ejectionDelay:
        motor.ejectionDelay >= PLUGGED_DELAY
          ? Number.POSITIVE_INFINITY
          : motor.ejectionDelay,
      nozzleExitDiameter: 0,
      publishedNozzleExit:
        published !== undefined && Number.isFinite(published) && published > 0
          ? published
          : 0,
    };
    mount.setMotorConfig(config);
    this.resolveNozzle(mount, config);
  }

  /**
   * The exit a motor flies: its stage's typed one, else on the MMRocket model its published one, else none (a blank
   * flies as no nozzle, as desktop does). A nozzle wider than the motor is clamped to it, as the facade does.
   */
  private resolveNozzle(mount: RocketComponent, config: MotorConfig): void {
    const diameter = config.motor?.diameter ?? 0;
    const typed = mount.getStage().nozzleExitDiameter;
    const published =
      this.aeroModel === "mmrocket" ? (config.publishedNozzleExit ?? 0) : 0;
    const exit = typed > 0 ? typed : published;
    config.nozzleExitDiameter = exit > 0 ? Math.min(exit, diameter) : 0;
  }

  /** Call after setMotorById. Ignition moves no mass at launch, but is checked as OpenRocket checks it. */
  setMotorIgnitionById(
    componentId: string,
    event: IgnitionEvent,
    delayS = 0,
  ): void {
    this.compiledModel = null;
    if (!Number.isFinite(delayS))
      throw new Error(`delayS must be finite, got ${delayS}`);
    const mount = this.ids.get(componentId);
    if (mount === undefined || !isMotorMount(mount)) {
      throw new Error(`Component id '${componentId}' is not a motor mount`);
    }
    const config = mount.motorConfig;
    if (config === null || config.motor === null) {
      throw new Error(
        `No motor loaded on mount '${componentId}'; call setMotorById first`,
      );
    }
    config.ignitionEvent = ignitionEventOf(event);
    config.ignitionDelay = delayS;
  }

  /** By id, not stage number; the stage's sub-stages follow it. */
  setStageActiveById(componentId: string, active: boolean): void {
    this.compiledModel = null;
    const stage = this.ids.get(componentId);
    if (!(stage instanceof AxialStage))
      throw new Error(`Component id '${componentId}' is not a stage`);
    this.rocket.config.setStageActive(stage.getStageNumber(), active);
  }

  /** One term replacement on or off: read each time the aerodynamics are evaluated. */
  private setModel(model: AeroModel, enabled: boolean): void {
    if (enabled === this.models.has(model)) return;
    this.compiledModel = null;
    if (enabled) this.models.add(model);
    else this.models.delete(model);
  }

  /** The app's aerodynamic model: exactly its term replacements (aero/models.ts), every other one off. */
  setAeroModel(model: AeroModelId): void {
    const terms = AERO_MODEL_TERMS[model] as readonly AeroModel[] | undefined;
    if (terms === undefined)
      throw new Error(`Unknown aerodynamic model '${String(model)}'`);
    for (const m of AERO_MODEL_NAMES) this.setModel(m, terms.includes(m));
    if (model === this.aeroModel) return;
    this.aeroModel = model;
    this.compiledModel = null;
    for (const mount of this.ids.values()) {
      if (isMotorMount(mount) && mount.motorConfig !== null)
        this.resolveNozzle(mount, mount.motorConfig);
    }
  }

  /** RASAeroStabilityCalculator.setRogersKbf. */
  setRogersKbf(enabled: boolean): void {
    this.setModel("rogersKbf", enabled);
  }

  /** RASAeroStabilityCalculator.setSupersonicAero. */
  setSupersonicAero(enabled: boolean): void {
    this.setModel("supersonicAero", enabled);
  }

  /** RASAeroDragCalculator.setStubbyNoseFloor. */
  setStubbyNoseFloor(enabled: boolean): void {
    this.setModel("stubbyNoseFloor", enabled);
  }

  /** A flight's or a sample's model; it stays set on the design, as OpenRocket's does. */
  private applyAero(options: SimulationOptions): void {
    if (options.aeroModel !== undefined) this.setAeroModel(options.aeroModel);
  }

  /** The replacements set, in the registry's order. */
  private aeroOptions(): AeroOptions {
    return { models: AERO_MODEL_NAMES.filter((m) => this.models.has(m)) };
  }

  /** OpenRocketEngine.getAeroSweep. Parts are keyed by the app's node ids, as componentMasses keys them. */
  aeroSweep(options: AeroSweepOptions = {}): AeroSweep {
    this.compiledModel = null;
    const kernel = this.kernel("aeroSweep");
    return aeroSweep(
      this.rocket,
      kernel,
      referenceLength(this.rocket),
      this.aeroOptions(),
      options,
      (c, i) => {
        return this.appIds.get(c) ?? `#${i}`;
      },
    );
  }

  aeroTable(maxMach: number, maxAoaDeg: number): AeroTable {
    this.compiledModel = null;
    const kernel = this.kernel("aeroTable");
    const { model } = compileAero(
      this.rocket,
      referenceLength(this.rocket),
      this.aeroOptions(),
      0,
    );
    const buffers = kernel.aeroTable(
      model,
      machGrid(maxMach),
      aoaGrid(maxAoaDeg),
    );
    return {
      lookup: (mach, aoaRad) => kernel.tableLookup(buffers, mach, aoaRad),
      direct: (mach, aoaRad) => kernel.aeroPoint(model, mach, aoaRad),
    };
  }

  /** OpenRocketEngine.getWorstThetaDeg: degrees in and out. */
  worstThetaDeg(mach = 0.3, aoaDeg = 0): number {
    this.compiledModel = null;
    const kernel = this.kernel("worstThetaDeg");
    if (finiteArg("getWorstThetaDeg mach", mach) < 0) {
      throw new Error(
        `getWorstThetaDeg mach must not be negative (got ${mach})`,
      );
    }
    finiteArg("getWorstThetaDeg aoaDeg", aoaDeg);
    const { model } = compileAero(
      this.rocket,
      referenceLength(this.rocket),
      this.aeroOptions(),
      mach,
    );
    const theta = kernel.worstTheta(model, mach, toRadians(aoaDeg));
    return toDegrees(theta);
  }

  /** OpenRocketEngine.getComponentInfo: cgX from the part's own front, positionX its first copy's front. */
  componentInfo(componentId: string): ComponentInfo {
    this.compiledModel = null;
    const c = this.ids.get(componentId);
    if (c === undefined)
      throw new Error(`Unknown component id: '${componentId}'`);
    // Only getRadius() settles an automatic radius and the length that follows it.
    if (c instanceof MassObject) c.getRadius();
    const positionX = c.getLocationX();
    const info: ComponentInfo = {
      length: jsonNumber(c.getLength()),
      mass: jsonNumber(c.getMass()),
      sectionMass: jsonNumber(c.getSectionMass()),
      cgX: jsonNumber(c.getCG().x),
      positionX: jsonNumber(positionX),
    };
    if (c instanceof ShockCord) info.cordLength = jsonNumber(c.getCordLength());
    else if (c instanceof Parachute)
      info.lineLength = jsonNumber(c.getLineLength());
    if (c instanceof RecoveryDevice) info.cd = jsonNumber(c.getCD());
    return info;
  }

  /**
   * OpenRocketEngine.getStaticInfo: the launch calculation (motors in) and the structure alone, then the CP and CNa at
   * Mach 0.3 and zero angle of attack with the geometry warnings, then the lengths and the margin in calibers and in
   * percent of the aerodynamic length. Read in the facade's order, because a read can settle an automatic radius.
   */
  staticInfo(): StaticInfo {
    this.compiledModel = null;
    const kernel = this.kernel("staticInfo");
    const unit = this.env.lengthUnit();
    const structure = calculateLaunch(this.rocket);
    const empty = calculateStructure(this.rocket);
    const refDiameter = referenceLength(this.rocket);
    const { model, warnings } = compileAero(
      this.rocket,
      refDiameter,
      this.aeroOptions(),
      STATIC_MACH,
    );
    const forces = kernel.aeroForces(model, STATIC_MACH, 0, 0);
    if (forces.status !== STATUS_OK)
      throw new Error(
        `astra kernel refused the model (status ${forces.status})`,
      );
    checkGeometry(this.rocket, this.rocket, unit, warnings);
    const cg = structure.cm.x;
    const length = this.rocket.getLength();
    requireFinite("length", length);
    requireFinite("mass", structure.cm.w);
    const margin = forces.cp - cg;
    const stabilityCalibers = margin / caliber(this.rocket);
    const lengthAerodynamic = this.rocket.config.getLengthAerodynamic();
    const stabilityPercent = margin / lengthAerodynamic / 0.01;
    return {
      length: jsonNumber(this.rocket.getLength()),
      lengthAerodynamic: jsonNumber(lengthAerodynamic),
      stabilityPercent: jsonNumber(stabilityPercent),
      mass: jsonNumber(structure.cm.w),
      massEmpty: jsonNumber(empty.cm.w),
      cgEmpty: jsonNumber(empty.cm.x),
      cg: jsonNumber(cg),
      cp: jsonNumber(forces.cp),
      cna: jsonNumber(forces.cna),
      stabilityCalibers: jsonNumber(stabilityCalibers),
      refDiameter: jsonNumber(refDiameter),
      rollInertia: jsonNumber(structure.Ixx),
      pitchInertia: jsonNumber(structure.Iyy),
      warnings: warnings.size,
      warningTexts: warnings.texts(),
    };
  }

  /**
   * The first three stages under the rocket, in order: each one's structure weighed alone, and the structure CG of the
   * stack from the sustainer through it. Each is weighed in a configuration of its own, so the selected
   * configuration, whose length an automatic shock cord reads, is left as it is.
   */
  stageFigures(): { mass: number; stackCg: number }[] {
    this.compiledModel = null;
    const stack = new FlightConfiguration(this.rocket);
    stack.clearAllStages();
    const out: { mass: number; stackCg: number }[] = [];
    for (const child of this.rocket.children) {
      if (!(child instanceof AxialStage) || out.length === STAGE_FIGURES_LIMIT)
        continue;
      const stageNumber = child.getStageNumber();
      const single = new FlightConfiguration(this.rocket);
      single.clearAllStages();
      single.setStageActive(stageNumber, true);
      stack.setStageActive(stageNumber, true);
      out.push({
        mass: jsonNumber(calculateStructure(this.rocket, single).cm.w),
        stackCg: jsonNumber(calculateStructure(this.rocket, stack).cm.x),
      });
    }
    return out;
  }

  aeroForces(
    mach: number,
    aoaRad: number,
    thetaRad: number,
  ): { cp: number; cna: number; cn: number } {
    this.compiledModel = null;
    const kernel = this.kernel("aeroForces");
    const { model } = compileAero(
      this.rocket,
      referenceLength(this.rocket),
      this.aeroOptions(),
      mach,
    );
    const forces = kernel.aeroForces(model, mach, aoaRad, thetaRad);
    if (forces.status !== STATUS_OK)
      throw new Error(
        `astra kernel refused the model (status ${forces.status})`,
      );
    return { cp: forces.cp, cna: forces.cna, cn: forces.cn };
  }

  /** The model with its motors, and who each motor is. */
  private motorModel(method: string): {
    kernel: AstraKernel;
    model: Uint8Array;
    motors: CompiledMotors;
  } {
    const kernel = this.kernel(method);
    const { model, motors } = compileAero(
      this.rocket,
      referenceLength(this.rocket),
      this.aeroOptions(),
      0,
      true,
    );
    return { kernel, model, motors: must(motors, "compiled motors") };
  }

  private identities(motors: CompiledMotors): MotorIdentity[] {
    return motors.compiled.map((m) => ({
      mountId: this.appIds.get(m.mount) ?? "",
      designation: m.designation,
    }));
  }

  motorTimeline(): MotorTiming[] {
    this.compiledModel = null;
    const { kernel, model, motors } = this.motorModel("motorTimeline");
    const who = this.identities(motors);
    return kernel
      .motorTimeline(model, who.length)
      .map((row, i) => ({ ...who[i]!, ...row }));
  }

  motorState(timeS: number, pressurePa = STANDARD_PRESSURE): MotorState {
    this.compiledModel = null;
    if (!Number.isFinite(timeS) || !Number.isFinite(pressurePa)) {
      throw new Error(
        `motorState time and pressure must be finite (got ${timeS}, ${pressurePa})`,
      );
    }
    const { kernel, model, motors } = this.motorModel("motorState");
    const who = this.identities(motors);
    const out = kernel.motorEval(
      model,
      who.length,
      motors.placements.length,
      timeS,
      pressurePa,
    );
    const motorOf: number[] = [];
    motors.compiled.forEach((m, i) => {
      for (let k = 0; k < m.placementCount; k++)
        motorOf[m.placementOffset + k] = i;
    });
    return {
      totals: out.result,
      motors: out.motors.map((row, i) => ({ ...who[i]!, ...row })),
      placements: out.placements.map((row, k) => ({
        ...row,
        motor: motorOf[k]!,
      })),
    };
  }

  /**
   * The flight's buffers and who its events can name; refuses what flight refuses. The model buffer is one model per
   * stage set the flight can reach (stageSets), the launch configuration's first, each compiled in its configuration
   * with the launch configuration's motors and recovery devices numbered alike.
   */
  private flightInput(options: SimulationOptions) {
    this.applyAero(options);
    const setup = flightSetup(options, this.ruleTargets());
    return {
      setup,
      ...this.flightModel(setup.tables, options.rollControl?.controlFinName),
    };
  }

  /**
   * What the event rules name, as the kernel numbers it: a stage by its place among the rocket's stages, a recovery
   * device by its place among the launch configuration's active devices (compileFlightModel's recovery ids).
   */
  private ruleTargets(): RuleTargets {
    const idOf = (c: RocketComponent) => this.appIds.get(c);
    const stages = this.rocket.getStages();
    const devices = this.rocket.config
      .getActiveComponents()
      .filter((c) => c instanceof RecoveryDevice);
    const at = (list: readonly RocketComponent[], id: string) => {
      const i = list.findIndex((c) => idOf(c) === id);
      return i < 0 ? undefined : i;
    };
    // The core stage the rocket lifts off on: its motors light at launch, before a rule could ever act.
    const launch = this.rocket.config
      .getActiveStages()
      .filter((s) => !(s instanceof ParallelStage))
      .at(-1);
    return {
      stage: (id) => at(stages, id),
      device: (id) => at(devices, id),
      isLaunchStage: (id) => launch !== undefined && idOf(launch) === id,
    };
  }

  /** What a flight's model depends on besides the design: its aerodynamic models, the unit, the lookup tables. */
  private flightModelKey(
    tables: FlightSetup["tables"],
    controlFin?: string,
  ): string {
    // The model id too: it also decides which nozzle exits fly (resolveNozzle).
    return JSON.stringify([
      this.aeroOptions(),
      this.aeroModel,
      this.env.lengthUnit(),
      tables,
      controlFin ?? null,
    ]);
  }

  /** The flight's model for the lookup tables in use: the one last compiled while the design has stood still. */
  private flightModel(
    tables: FlightSetup["tables"],
    controlFin?: string,
  ): ReturnType<Design["compileFlightModel"]> {
    const key = this.flightModelKey(tables, controlFin);
    if (this.compiledModel?.key === key) return this.compiledModel.model;
    const model = this.compileFlightModel(tables, controlFin);
    this.compiledModel = { key, model };
    return model;
  }

  /**
   * RollControl.startSimulation: the first fin set (not a tube fin set) of the launch configuration's active parts, in
   * the order getActiveComponents gives, whose name is exactly the one given; none at all fails the flight.
   */
  private controlFinSet(name: string): RocketComponent {
    const found = this.rocket.config
      .getActiveComponents()
      .find((c) => c instanceof FinSet && c.getName() === name);
    if (found === undefined)
      throw new Error(`A fin set with name '${name}' was not found`);
    return found;
  }

  /**
   * The flight's model buffer over the stage sets, compiled for the lookup tables in use and RollControl's fin set, and
   * who its rows name.
   */
  private compileFlightModel(
    tables: FlightSetup["tables"],
    controlFinName?: string,
  ) {
    const controlFin =
      controlFinName === undefined ? null : this.controlFinSet(controlFinName);
    const unit = this.env.lengthUnit();
    const listed = new FlightWarningList();
    const recoveryIds = new Map<RocketComponent, number>();
    for (const c of this.rocket.config.getActiveComponents()) {
      if (c instanceof RecoveryDevice) recoveryIds.set(c, recoveryIds.size);
    }
    const sets = stageSets(this.rocket);
    // OpenRocket flies a copy of the rocket, and computes the copy's bounds before it weighs anything (in
    // SimulationStatus' constructor when a launch lug is active, else in checkGeometry), which settles every active
    // mass object's automatic radius and the packed length that follows it. The design itself is left as it was.
    const masses = [...this.rocket.iterate(true)].filter(
      (c): c is MassObject => c instanceof MassObject,
    );
    const states = masses.map((m) => m.readState());
    const bounds = this.rocket.config.cachedBounds();
    let compiled;
    try {
      this.rocket.config.invalidateBounds();
      this.rocket.config.getLength();
      compiled = sets.map((active, i) => {
        const config =
          i === 0 ? this.rocket.config : configurationOf(this.rocket, active);
        // The bounds above settled every part, so each set's compile reads its instances once.
        return config.memoizeInstances(() =>
          compileAero(
            this.rocket,
            referenceLength(this.rocket, config),
            this.aeroOptions(),
            0,
            true,
            {
              config,
              warnings: listed,
              unit,
              recoveryIds,
              stageSetCount: i === 0 ? sets.length - 1 : 0,
              tables,
              controlFin,
            },
          ),
        );
      });
    } finally {
      masses.forEach((m, i) => m.restoreState(states[i]!));
      this.rocket.config.restoreBounds(bounds);
    }
    const launch = compiled[0]!;
    const model = new Uint8Array(
      compiled.reduce((n, c) => n + c.model.byteLength, 0),
    );
    let at = 0;
    for (const c of compiled) {
      model.set(c.model, at);
      at += c.model.byteLength;
    }
    return {
      model,
      motors: must(launch.motors, "compiled motors"),
      recovery: launch.recovery,
      listed,
      // Each set's structure, which a failed structure check prints.
      structures: compiled.map((c) => c.motors?.structure),
    };
  }

  flightBuffers(options: SimulationOptions = {}): {
    model: Uint8Array;
    options: Uint8Array;
    probe: Uint8Array | null;
  } {
    const { setup, model } = this.flightInput(options);
    // A copy: the kept model stays the design's own.
    return { model: model.slice(), options: setup.options, probe: setup.probe };
  }

  flight(options: SimulationOptions = {}): AstraFlight {
    const kernel = this.kernel("flight");
    const { setup, model, motors, recovery, listed, structures } =
      this.flightInput(options);
    const source = (c: RocketComponent) => {
      const id = this.appIds.get(c);
      return id === undefined
        ? { name: c.getName() }
        : { name: c.getName(), id };
    };
    // simulateJson: the flight, then the rail exit probe's flight under the same conditions; either one failing fails
    // the whole read, with the message OpenRocket's exception carries.
    const fly = (options: Uint8Array): FlightOutput => {
      try {
        return kernel.flight(model, options);
      } catch (e) {
        if (e instanceof FlightFailed)
          throw new Error(failureMessage(e.failure, e.value, structures), {
            cause: e,
          });
        throw e;
      }
    };
    const out = fly(setup.options);
    const railLength =
      setup.probe === null ? null : fly(setup.probe).header.railLength;
    return shapeFlight(
      out,
      {
        rocket: this.rocket.getName(),
        mounts: motors.compiled.map((m) => source(m.mount)),
        stages: this.rocket.getStages().map(source),
        devices: recovery.map(source),
        listed: (id) => {
          const w = listed.at(id);
          return {
            key: w.key,
            text: warningText(w),
            priority: warningPriority(w),
            sourceIds: (w.sources ?? []).flatMap(
              (c) => this.appIds.get(c) ?? [],
            ),
          };
        },
      },
      setup.series,
      railLength,
      setup.expressions,
    );
  }

  /**
   * The samples set up as batchBySimulating sets them up for flight, each over the base options in summary mode: a
   * sample's rogersKbf stays set on the design for the samples after it, as a flight's does, and each distinct model
   * is compiled once. A sample the front end refuses has its error in `out`; the rest are `flights`, sample `flown[k]`
   * being flight `k`.
   */
  private batchPlan(request: BatchRequest) {
    const out: BatchSummary[] = [];
    const flown: number[] = [];
    const flights: BatchFlight[] = [];
    const models: Uint8Array[] = [];
    // Each model's stage sets' structures, which a failed structure check prints.
    const structures: (MassBodyValues | undefined)[][] = [];
    const modelOf = new Map<string, number | { failed: unknown }>();
    // The batch's expressions fly in every sample, and no others (batchSampleOptions in web/src/engine/batch.ts).
    const list = request.expressions ?? [];
    const expressions =
      list.length > 0 ? list.map(({ reduction: _r, ...e }) => e) : undefined;
    let symbols: string[] = [];
    request.samples.forEach((sample, i) => {
      const options: SimulationOptions = {
        ...request.base,
        ...sample,
        series: "summary",
        expressions,
      };
      try {
        this.applyAero(options);
        const setup = flightSetup(options, this.ruleTargets());
        const key = this.flightModelKey(
          setup.tables,
          options.rollControl?.controlFinName,
        );
        let model = modelOf.get(key);
        if (model === undefined) {
          try {
            const compiled = this.flightModel(
              setup.tables,
              options.rollControl?.controlFinName,
            );
            models.push(compiled.model);
            structures.push(compiled.structures);
            model = models.length - 1;
          } catch (e) {
            model = { failed: e };
          }
          modelOf.set(key, model);
        }
        if (typeof model !== "number") throw model.failed;
        flights.push({ model, options: setup.options, probe: setup.probe });
        flown.push(i);
        symbols = setup.expressions?.symbols ?? [];
        out.push({ error: "" });
      } catch (e) {
        out.push({ error: errorText(e) });
      }
    });
    const reductions = list.length > 0 ? batchReductions(list, symbols) : null;
    return { out, flown, flights, models, structures, reductions };
  }

  batch(request: BatchRequest): BatchSummary[] {
    let kernel: AstraKernel;
    try {
      kernel = this.kernel("flight");
    } catch (e) {
      return request.samples.map(() => ({ error: errorText(e) }));
    }
    const { out, flown, flights, models, structures, reductions } =
      this.batchPlan(request);
    if (flights.length > 0) {
      const codes = reductions?.codes ?? [];
      const buffers = batchBuffers(models, flights, request.metrics, codes);
      const { rows, figures } = kernel.batch(
        buffers.models,
        buffers.samples,
        flights.length,
        codes.length,
      );
      rows.forEach(
        (row, k) =>
          (out[flown[k]!] = batchSummary(
            row,
            request.metrics,
            figures[k],
            reductions?.places ?? null,
            structures[flights[k]!.model],
          )),
      );
    }
    return out;
  }

  batchBuffers(request: BatchRequest): {
    models: Uint8Array;
    samples: Uint8Array;
    count: number;
    expressions: number;
  } {
    const { flights, models, reductions } = this.batchPlan(request);
    const codes = reductions?.codes ?? [];
    return {
      ...batchBuffers(models, flights, request.metrics, codes),
      count: flights.length,
      expressions: codes.length,
    };
  }

  private kernel(method: string): AstraKernel {
    if (this.env.kernel === null) throw new AstraKernelUnavailable(method);
    return this.env.kernel;
  }

  /** Keys are the app's node ids; the rocket and motor rows, which have none, get ''. */
  componentMasses(): ComponentMass[] {
    this.compiledModel = null;
    return componentMassRows(this.rocket).map((r) => ({
      key: r.component === null ? "" : (this.appIds.get(r.component) ?? ""),
      name: r.name,
      eachMass: r.eachMass,
      mass: r.mass,
      cg: r.cg,
    }));
  }
}

/**
 * With no kernel, the reads that need it (staticInfo) throw AstraKernelUnavailable. mmrocket-sim's camera shrouds
 * and drag bumps are built as the carriers mmrocket-sim flies (bodyAttachments.ts).
 */
export function buildAstraDesign(
  tree: RocketTree,
  env: DesignEnvironment = { kernel: null, lengthUnit: () => "cm" },
): AstraDesign {
  const { rocket, ids } = buildRocket(withAttachmentCarriers(tree));
  return new Design(rocket, ids, env);
}
