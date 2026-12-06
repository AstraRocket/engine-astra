// The compile step for the aerodynamics: every active part in instance-map order, with what its calculation object
// precomputes, the copies that carry a normal force, and the drag calculator's geometry (base and step areas, the
// body friction correction, thrusting nozzle areas), written into the model buffer whose layout the kernel defines
// (layout.generated.ts). Also the warnings the non-axial calculation raises, in the order it raises them. A model for
// a flight carries the motors too (sim/motors.ts), the recovery devices' deployment, the body and fin geometry the
// pitch and yaw damping reads, and the warnings its configuration raises in flight; a flight compiles one model per
// set of active stages it can reach, each in that configuration.
import { SymmetricComponent } from '../mass/body';
import {
  ComponentAssembly,
  ExternalComponent,
  isMotorMount,
  type FlightConfiguration,
  type Rocket,
  type RocketComponent,
} from '../mass/component';
import { InnerTube } from '../mass/rings';
import { FinSet } from '../mass/finSet';
import { calculateLaunch } from '../mass/massCalculation';
import { RecoveryDevice, type DeployEvent } from '../mass/massObjects';
import { writeStruct } from '../kernel';
import { checkGeometry, hasRecoveryDevice } from './checkGeometry';
import {
  AeroInstance,
  AeroPart,
  BodyAero,
  ButtonAero,
  DampingFin,
  DEPLOY_ALTITUDE,
  DEPLOY_APOGEE,
  DEPLOY_EJECTION,
  DEPLOY_LAUNCH,
  DEPLOY_LOWER_STAGE_SEPARATION,
  DEPLOY_NEVER,
  FinAero,
  KIND_ASSEMBLY,
  KIND_BODY,
  KIND_BUTTON,
  KIND_FIN,
  KIND_LUG,
  KIND_TUBE_FIN,
  LAYOUT_VERSION,
  LugAero,
  MODEL_DROGUE_WITHOUT_MAIN,
  MODEL_HAS_RECOVERY,
  MODEL_MAGIC,
  NO_CONTROL_FIN,
  MODEL_ROGERS_KBF,
  MODEL_STUBBY_NOSE_FLOOR,
  MODEL_SUPERSONIC_AERO,
  ModelEntry,
  ModelHeader,
  ModelWarning,
  MassBody,
  MotorEntry,
  MotorPlacement,
  NO_STAGE,
  RecoveryEntry,
  StageEntry,
  TubeFinAero,
  WARNING_GEOMETRY,
  WARNING_SUPERSONIC,
} from '../layout.generated';
import { compileMotors, type CompiledMotors } from '../sim/motors';
import { guideGeometry } from '../sim/guides';
import { EPSILON, pow2 } from '../mass/math';
import {
  partGeometry,
  type BodyGeometry,
  type ButtonGeometry,
  type FinGeometry,
  type LugGeometry,
  type PartGeometry,
  type TubeFinGeometry,
} from './geometry';
import { WarningSet, type FlightWarningList, type Warning } from './warnings';

/** The alternative aero models by name, as the kernel's registry knows them (kernel/src/aero/models.rs). */
const AERO_MODELS = {
  rogersKbf: MODEL_ROGERS_KBF,
  supersonicAero: MODEL_SUPERSONIC_AERO,
  stubbyNoseFloor: MODEL_STUBBY_NOSE_FLOOR,
} as const;

export type AeroModel = keyof typeof AERO_MODELS;

/** Every term replacement by name, in the registry's order. */
export const AERO_MODEL_NAMES = Object.keys(AERO_MODELS) as AeroModel[];

/** The models a design evaluates with; none is plain Barrowman. */
export interface AeroOptions {
  models: readonly AeroModel[];
}

/** One active part, as the sweep names it. */
export interface CompiledPart {
  component: RocketComponent;
  /** False for an assembly, which the sweep's part rows leave out. */
  aerodynamic: boolean;
}

export interface CompiledAero {
  model: Uint8Array;
  /** The parts in the model's order. */
  parts: CompiledPart[];
  /** Whether any loaded motor has a nozzle exit diameter (the sweep's hasNozzle). */
  hasNozzle: boolean;
  /** The warnings the non-axial calculation raises at `mach`, in order. */
  warnings: WarningSet;
  /** The motors, when the model was compiled with them. */
  motors: CompiledMotors | null;
  /** The recovery devices in the model's order, when compiled with the motors. */
  recovery: RecoveryDevice[];
}

/** What a flight's model carries beyond the aerodynamics and the motors. */
export interface FlightModelSetup {
  /** The stage set the model flies: the selected configuration, or one a separation leaves. */
  config: FlightConfiguration;
  /** Numbers every warning the flight's stage sets raise. */
  warnings: FlightWarningList;
  /** The length unit checkGeometry compares text in. */
  unit: string;
  /** Each recovery device's recovery id, its row in the launch configuration's model. */
  recoveryIds: ReadonlyMap<RocketComponent, number>;
  /** The stage sets that follow this model in the flight buffer: the launch model's count, 0 for the rest. */
  stageSetCount: number;
  /**
   * Which lookup tables replace the calculators. A stability table checks no geometry and raises none of the
   * stability calculator's warnings; a drag table none of the drag calculator's (the tube fins' geometry warnings,
   * which its pressure drag raises for each part whose drag is not overridden).
   */
  tables: { drag: boolean; stability: boolean };
  /** The fin set desktop's RollControl extension turns, if the flight runs it: its fin row goes in the header. */
  controlFin?: RocketComponent | null;
}

interface PartValues {
  kind: number;
  index: number;
  activeInstances: number;
  instanceCount: number;
  cdOverridden: number;
  cdOverriddenByAncestor: number;
  overrideCd: number;
  roughness: number;
  cdBodyMode: number;
  cdBodyIncludesBase: number;
  cdBodyRatio: number;
  cdReferenceRadius: number;
}

interface InstanceValues {
  component: number;
  kind: number;
  index: number;
  instanceNumber: number;
  rotationXx: number;
  rotationXy: number;
  rotationXz: number;
  translateX: number;
  xRotation: number;
}

interface BodyDrag {
  terminal: number;
  /** The part-table index of the body's stage or pod set, filled once every part is listed. */
  assembly: number;
  reserved: number;
  /** NaN when the part has no forward step. */
  diskArea: number;
  baseArea: number;
  nozzleArea: number;
}

type BodyValues = BodyGeometry & BodyDrag;

/** FlightConditions.setRefLength on a fresh object: a 1 m reference keeps the default area. */
function referenceArea(refLength: number): number {
  return refLength === 1.0 ? Math.PI * 0.25 : Math.PI * pow2(refLength / 2);
}

/** The sweep's nozzle areas: each loaded motor's exit area, times its cluster, summed per stage or pod set. */
function nozzleAreas(rocket: Rocket): Map<ComponentAssembly, number> {
  const areas = new Map<ComponentAssembly, number>();
  for (const c of rocket.iterate(true)) {
    if (!isMotorMount(c) || !c.isMotorMount()) continue;
    const config = c.motorConfig;
    if (config === null) continue;
    const d = config.nozzleExitDiameter;
    if (d <= 0) continue;
    const motorCount = c instanceof InnerTube ? c.getInstanceCount() : 1;
    const area = motorCount * Math.PI * (d / 2) * (d / 2);
    const assembly = c.getAssembly();
    areas.set(assembly, (areas.get(assembly) ?? 0) + area);
  }
  return areas;
}

/** The drag calculator's reads of a body part: its forward step, its exposed base, and whether it ends the airframe. */
function bodyDragGeometry(s: SymmetricComponent, config: FlightConfiguration): BodyDrag {
  // calculatePressureCD's step over the previous active body part.
  let foreRadius = s.getForeRadius();
  const aftRadiusForStep = s.getAftRadius();
  if (s.getLength() === 0) foreRadius = Math.max(foreRadius, aftRadiusForStep);
  let radius = 0;
  const prev = s.getPreviousSymmetricComponent();
  if (prev !== null && config.isComponentActive(prev)) radius = prev.getAftRadius();
  const diskArea = radius < foreRadius ? Math.PI * (pow2(foreRadius) - pow2(radius)) : Number.NaN;
  // calculateBaseCD: terminal, then the base area.
  const nextForTerminal = s.getNextSymmetricComponent();
  const terminal = nextForTerminal === null || !config.isComponentActive(nextForTerminal) ? 1 : 0;
  const fore = s.getForeRadius();
  let aft = s.getAftRadius();
  if (s.getLength() === 0) aft = Math.max(fore, aft);
  const next = s.getNextSymmetricComponent();
  const nextRadius = next !== null && config.isComponentActive(next) ? next.getForeRadius() : 0;
  const baseArea = nextRadius >= aft ? 0 : Math.PI * (pow2(aft) - pow2(nextRadius));
  return { terminal, assembly: 0, reserved: 0, diskArea, baseArea, nozzleArea: 0 };
}

const cdOverridden = (c: RocketComponent): boolean => c.isCDOverridden() || c.isCDOverriddenByAncestor();

/** calculateBodyFrictionCorrection over the active body parts the friction loop reads. */
function bodyFrictionCorrection(parts: readonly RocketComponent[]): number {
  let maxR = 0;
  let minX = Number.MAX_VALUE;
  let maxX = 0;
  for (const c of parts) {
    if (!(c instanceof SymmetricComponent) || cdOverridden(c)) continue;
    const componentMinX = c.getAxialOffsetAs('absolute');
    minX = Math.min(minX, componentMinX);
    const componentMaxX = componentMinX + c.getLength();
    maxX = Math.max(maxX, componentMaxX);
    const componentMaxR = Math.max(c.getForeRadius(), c.getAftRadius());
    maxR = Math.max(maxR, componentMaxR);
  }
  const bodyLength = maxX - minX + 0.0001;
  const bodyDiameter = 2 * maxR;
  const finenessRatio = bodyLength / bodyDiameter;
  return 1 + 1.0 / (2 * finenessRatio);
}

/** DeploymentConfiguration.DeployEvent as the kernel's DEPLOY_* codes. */
const DEPLOY_CODES: Record<DeployEvent, number> = {
  launch: DEPLOY_LAUNCH,
  ejection: DEPLOY_EJECTION,
  apogee: DEPLOY_APOGEE,
  altitude: DEPLOY_ALTITUDE,
  lowerstageseparation: DEPLOY_LOWER_STAGE_SEPARATION,
  never: DEPLOY_NEVER,
};

interface RecoveryValues {
  deployEvent: number;
  assembly: number;
  stage: number;
  instances: number;
  id: number;
  drogue: number;
  stageHasDrogue: number;
  reserved: number;
  deployDelay: number;
  deployAltitude: number;
  cd: number;
  area: number;
}

/** BasicTumbleStepper's fin efficiency by fin count (the technical documentation); index 0 only offsets the table. */
const TUMBLE_FIN_EFFICIENCY = [0.0, 0.5, 1.0, 1.41, 1.81, 1.73, 1.9, 1.85];

/**
 * What BasicTumbleStepper.computeCD sums over the active instance map, copy by copy in its order: each fin set's
 * planform area times its fin efficiency over its fin count, and each body part's planform area.
 */
function tumbleAreas(config: FlightConfiguration): { fins: number; body: number } {
  let fins = 0;
  let body = 0;
  for (const [component, contexts] of config.getActiveInstances()) {
    if (!component.isAerodynamic()) continue;
    for (let i = 0; i < contexts.length; i++) {
      if (component instanceof FinSet) {
        const count = Math.min(component.getFinCount(), TUMBLE_FIN_EFFICIENCY.length - 1);
        fins += (component.getPlanformArea() * TUMBLE_FIN_EFFICIENCY[count]!) / component.getFinCount();
      } else if (component instanceof SymmetricComponent) {
        body += component.getComponentPlanformArea();
      }
    }
  }
  return { fins, body };
}

interface DampingValues {
  length: number;
  diameter: number;
  foreX: number;
  aftX: number;
  fins: { fins: number; planformArea: number; midchordX: number }[];
}

/**
 * What BarrowmanStabilityCalculator.getDampingMultiplier caches of the configuration, over getActiveComponents in its
 * order: the body parts' summed length and planform area, their foremost front and aftmost end, and each fin set's
 * count (at most 4), one fin's area and its first copy's midchord.
 */
function dampingGeometry(config: FlightConfiguration, geometry: Map<RocketComponent, PartGeometry>): DampingValues {
  let area = 0;
  let length = 0;
  let foreX = Number.MAX_VALUE;
  let aftX = -Number.MAX_VALUE;
  const fins: DampingValues['fins'] = [];
  for (const c of config.getActiveComponents()) {
    if (c instanceof SymmetricComponent) {
      area += c.getComponentPlanformArea();
      length += c.getLength();
      const x = c.getLocationX();
      foreX = Math.min(foreX, x);
      aftX = Math.max(aftX, x + c.getLength());
    } else if (c instanceof FinSet) {
      const g = geometry.get(c);
      if (g?.kind !== 'fin') throw new Error(`fin set ${c.getName()} has no fin calculation`);
      fins.push({
        fins: Math.min(c.getFinCount(), 4),
        planformArea: c.getPlanformArea(),
        midchordX: c.getLocationX() + (g.values.macLead + 0.5 * g.values.macLength),
      });
    }
  }
  return { length, diameter: length > 0 ? area / length : 0, foreX, aftX, fins };
}

/** The recovery devices of a configuration that ever deploy: whether any is a drogue, and whether any is not. */
function deployingDevices(devices: readonly RocketComponent[]): { drogue: boolean; main: boolean } {
  let drogue = false;
  let main = false;
  for (const c of devices) {
    if (!(c instanceof RecoveryDevice) || c.deployEvent === 'never') continue;
    if (c.drogue) drogue = true;
    else main = true;
  }
  return { drogue, main };
}

/**
 * The calculators are built for every part, active or not (buildCalcMap over getAllComponents), before any is
 * evaluated; only active parts are evaluated and warn. With `withMotors` the model carries the motors, their stages
 * and the configuration's structure, for the kernel's flight reads; a flight's model (`flight`) is compiled in its
 * stage set's configuration and lists the warnings that configuration raises.
 */
// eslint-disable-next-line max-lines-per-function, complexity -- one pass over the instance map writes every table, in the buffer's order
export function compileAero(
  rocket: Rocket,
  refLength: number,
  options: AeroOptions,
  mach: number,
  withMotors = false,
  flight: FlightModelSetup | null = null,
): CompiledAero {
  const geometry = new Map<RocketComponent, PartGeometry>();
  for (const c of rocket.iterate(true)) {
    if (c.isAerodynamic() || c instanceof ComponentAssembly) geometry.set(c, partGeometry(c));
  }
  const config = flight?.config ?? rocket.config;
  const nozzles = nozzleAreas(rocket);
  // The calculation's warnings in flight, in the order one evaluation raises them; SUPERSONIC only above Mach 1.1.
  // Under a stability table only the drag calculator's are raised.
  const stabilityTable = flight?.tables.stability === true;
  const flightAero: { warning: Warning; supersonic: boolean }[] = [];

  const parts: PartValues[] = [];
  const compiledParts: CompiledPart[] = [];
  // The controlled fin set's row, when this stage set has it.
  let controlFinRow = NO_CONTROL_FIN;
  const bodies: BodyValues[] = [];
  const bodyComponents: RocketComponent[] = [];
  const fins: FinGeometry[] = [];
  const finOffsets: number[] = [];
  const tubeFins: TubeFinGeometry[] = [];
  const lugs: LugGeometry[] = [];
  const buttons: ButtonGeometry[] = [];
  const buttonOffsets: number[] = [];
  const pool: number[] = [];
  const instances: InstanceValues[] = [];
  const warnings = new WarningSet();
  const activeParts: RocketComponent[] = [];
  let componentCount = 0;
  for (const [component, contexts] of config.getActiveInstances()) {
    const g = geometry.get(component);
    if (g === undefined) continue;
    activeParts.push(component);
    let kind: number;
    let index = 0;
    switch (g.kind) {
      case 'body': {
        kind = KIND_BODY;
        const drag = bodyDragGeometry(component as SymmetricComponent, config);
        drag.nozzleArea = nozzles.get(component.getAssembly()) ?? 0;
        index = bodies.push({ ...g.values, ...drag }) - 1;
        bodyComponents.push(component);
        break;
      }
      case 'fin':
        kind = KIND_FIN;
        index = fins.push(g.values) - 1;
        if (component === flight?.controlFin) controlFinRow = index;
        finOffsets.push(pool.length);
        pool.push(...g.values.chordLengths);
        break;
      case 'tubeFin':
        kind = KIND_TUBE_FIN;
        index = tubeFins.push(g.values) - 1;
        break;
      case 'lug':
        kind = KIND_LUG;
        index = lugs.push(g.values) - 1;
        break;
      case 'button':
        kind = KIND_BUTTON;
        index = buttons.push(g.values) - 1;
        buttonOffsets.push(pool.length);
        pool.push(...g.values.positions);
        break;
      case 'assembly':
        kind = KIND_ASSEMBLY;
        break;
    }
    const partIndex = parts.length;
    parts.push({
      kind,
      index,
      activeInstances: contexts.length,
      instanceCount: component.getInstanceCount(),
      cdOverridden: component.isCDOverridden() ? 1 : 0,
      cdOverriddenByAncestor: component.isCDOverriddenByAncestor() ? 1 : 0,
      overrideCd: component.getOverrideCD(),
      roughness: component instanceof ExternalComponent ? component.roughness : 0,
      cdBodyMode: component.cdBody.mode,
      cdBodyIncludesBase: component.cdBody.includesBase ? 1 : 0,
      cdBodyRatio: component.cdBody.ratio,
      cdReferenceRadius: component.cdBody.referenceRadius,
    });
    compiledParts.push({ component, aerodynamic: g.kind !== 'assembly' });
    if (g.kind !== 'body' && g.kind !== 'fin' && g.kind !== 'tubeFin') continue;
    for (const context of contexts) {
      if (g.kind === 'fin') {
        warnings.addAll(g.warnings);
        if (!stabilityTable) for (const warning of g.warnings.list()) flightAero.push({ warning, supersonic: false });
        const degenerate = g.values.finArea < EPSILON || g.values.macSpan < EPSILON;
        if (!degenerate && g.parallelFins) {
          warnings.addUnsourced('PARALLEL_FINS');
          if (!stabilityTable) flightAero.push({ warning: { key: 'PARALLEL_FINS', sources: null }, supersonic: false });
        }
      } else if (g.kind === 'tubeFin') {
        warnings.addAll(g.warnings);
        const raised = !stabilityTable || (flight?.tables.drag === false && !cdOverridden(component));
        if (raised) for (const warning of g.warnings.list()) flightAero.push({ warning, supersonic: false });
      } else {
        if (mach > 1.1) warnings.addUnsourced('SUPERSONIC');
        if (!stabilityTable) flightAero.push({ warning: { key: 'SUPERSONIC', sources: null }, supersonic: true });
      }
      const [rotationXx, rotationXy, rotationXz] = context.transform.rotationRowX();
      instances.push({
        component: partIndex,
        kind,
        index,
        instanceNumber: context.instanceNumber,
        rotationXx,
        rotationXy,
        rotationXz,
        translateX: context.transform.getTranslate().x,
        xRotation: context.transform.getXrotation(),
      });
    }
    componentCount++;
  }

  const partIndex = (c: RocketComponent): number => compiledParts.findIndex((p) => p.component === c);
  bodyComponents.forEach((c, i) => (bodies[i]!.assembly = partIndex(c.getAssembly())));
  const motors = withMotors ? compileMotors(rocket, pool, partIndex, config) : null;
  const recovery: RecoveryValues[] = [];
  const devices: RecoveryDevice[] = [];
  const damping = withMotors ? dampingGeometry(config, geometry) : null;
  const tumble = withMotors ? tumbleAreas(config) : { fins: 0, body: 0 };
  const active = config.getActiveComponents();
  if (withMotors) {
    const instances = config.getActiveInstances();
    for (const c of active) {
      if (!(c instanceof RecoveryDevice)) continue;
      const stage = c.getStage();
      const ofStage = active.filter((d) => d instanceof RecoveryDevice && d.getStage() === stage);
      recovery.push({
        deployEvent: DEPLOY_CODES[c.deployEvent],
        assembly: partIndex(c.getAssembly()),
        stage: c.getStageNumber(),
        instances: instances.get(c)?.length ?? 0,
        id: flight?.recoveryIds.get(c) ?? devices.length,
        drogue: c.drogue ? 1 : 0,
        stageHasDrogue: deployingDevices(ofStage).drogue ? 1 : 0,
        reserved: 0,
        deployDelay: c.deployDelay,
        deployAltitude: c.deployAltitude,
        cd: c.getCD(),
        area: c.getArea(),
      });
      devices.push(c);
    }
  }
  // checkGeometry's warnings in the configuration, then the calculation's, each listed once.
  const modelWarnings: { id: number; flags: number }[] = [];
  if (flight !== null) {
    const geometryWarnings = new WarningSet();
    if (!flight.tables.stability) checkGeometry(rocket, rocket, flight.unit, geometryWarnings, config);
    for (const w of geometryWarnings.list()) modelWarnings.push({ id: flight.warnings.id(w), flags: WARNING_GEOMETRY });
    const seen = new Set<number>();
    for (const { warning, supersonic } of flightAero) {
      const id = flight.warnings.id(warning);
      if (seen.has(id)) continue;
      seen.add(id);
      modelWarnings.push({ id, flags: supersonic ? WARNING_SUPERSONIC : 0 });
    }
  }
  const deploying = deployingDevices(active);
  const hasRecovery = config.getActiveStages().some(hasRecoveryDevice);
  const guides = flight === null ? { flags: 0, overhang: 0 } : guideGeometry(config);
  const flags =
    (hasRecovery ? MODEL_HAS_RECOVERY : 0) |
    (deploying.drogue && !deploying.main ? MODEL_DROGUE_WITHOUT_MAIN : 0) |
    guides.flags;
  const models = options.models.map((m) => AERO_MODELS[m]);
  const motorTables = motors === null ? 0 : 1;
  const size =
    ModelHeader.size +
    models.length * ModelEntry.size +
    parts.length * AeroPart.size +
    instances.length * AeroInstance.size +
    bodies.length * BodyAero.size +
    fins.length * FinAero.size +
    tubeFins.length * TubeFinAero.size +
    lugs.length * LugAero.size +
    buttons.length * ButtonAero.size +
    pool.length * 8 +
    (motors === null
      ? 0
      : motors.stages.length * StageEntry.size +
        motors.motors.length * MotorEntry.size +
        motors.placements.length * MotorPlacement.size +
        motorTables * MassBody.size) +
    recovery.length * RecoveryEntry.size +
    (damping?.fins.length ?? 0) * DampingFin.size +
    modelWarnings.length * ModelWarning.size;
  const model = new Uint8Array(size);
  const view = new DataView(model.buffer);
  writeStruct(view, 0, ModelHeader, {
    magic: MODEL_MAGIC,
    layoutVersion: LAYOUT_VERSION,
    componentCount,
    stageCount: config.getActiveStages().length,
    referenceLength: refLength,
    referenceArea: referenceArea(refLength),
    instanceCount: instances.length,
    bodyCount: bodies.length,
    finCount: fins.length,
    tubeFinCount: tubeFins.length,
    modelCount: models.length,
    perfectFinish: 0,
    partCount: parts.length,
    lugCount: lugs.length,
    buttonCount: buttons.length,
    poolCount: pool.length,
    lengthAerodynamic: config.getLengthAerodynamic(),
    bodyFrictionCorrection: bodyFrictionCorrection(activeParts),
    stageEntryCount: motors?.stages.length ?? 0,
    motorCount: motors?.motors.length ?? 0,
    placementCount: motors?.placements.length ?? 0,
    massBodyCount: motorTables,
    recoveryCount: recovery.length,
    dampingFinCount: damping?.fins.length ?? 0,
    dampingLength: damping?.length ?? 0,
    dampingDiameter: damping?.diameter ?? 0,
    dampingForeX: damping?.foreX ?? 0,
    dampingAftX: damping?.aftX ?? 0,
    tumbleFinArea: tumble.fins,
    tumbleBodyArea: tumble.body,
    stageSetCount: flight?.stageSetCount ?? 0,
    warningCount: modelWarnings.length,
    launchCgX: flight === null ? 0 : calculateLaunch(rocket, config).cm.x,
    flags,
    topStage: config.getActiveStages()[0]?.getStageNumber() ?? NO_STAGE,
    guideOverhang: guides.overhang,
    controlFinRow,
    reserved: 0,
  });
  let at = ModelHeader.size;
  const put = <F extends string>(layout: Parameters<typeof writeStruct<F>>[2], values: Record<F, number>) => {
    writeStruct(view, at, layout, values);
    at += layout.size;
  };
  for (const id of models) put(ModelEntry, { id, reserved: 0 });
  for (const v of parts) put(AeroPart, v);
  for (const v of instances) put(AeroInstance, v);
  for (const v of bodies) put(BodyAero, v);
  fins.forEach((v, i) => put(FinAero, { ...v, chordOffset: finOffsets[i]! }));
  for (const v of tubeFins) put(TubeFinAero, v);
  for (const v of lugs) put(LugAero, v);
  buttons.forEach((v, i) => put(ButtonAero, { ...v, positionOffset: buttonOffsets[i]! }));
  for (const v of pool) {
    view.setFloat64(at, v, true);
    at += 8;
  }
  if (motors !== null) {
    for (const v of motors.stages) put(StageEntry, v);
    for (const v of motors.motors) put(MotorEntry, v);
    for (const v of motors.placements) put(MotorPlacement, v);
    put(MassBody, motors.structure);
  }
  for (const v of recovery) put(RecoveryEntry, v);
  for (const v of damping?.fins ?? []) put(DampingFin, v);
  for (const v of modelWarnings) put(ModelWarning, v);
  return { model, parts: compiledParts, hasNozzle: nozzles.size > 0, warnings, motors, recovery: devices };
}
