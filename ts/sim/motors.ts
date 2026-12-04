// The compile step for the motors: what a flight reads of each loaded motor once (its curve, its mount's placements
// and nozzles, its ignition setup), the stages the ignition rules read, and the launch configuration's structure,
// written into the model buffer after the pool (kernel/src/layout.rs: StageEntry, MotorEntry, MotorPlacement,
// MassBody). Everything that moves with time is the kernel's (kernel/src/sim/motor.rs).
import {
  AxialStage,
  type ComponentAssembly,
  type FlightConfiguration,
  type Rocket,
  type RocketComponent,
  type SeparationEvent,
} from '../mass/component';
import { activeMotorMounts, calculateStructure } from '../mass/massCalculation';
import { Coord, must, pow2 } from '../mass/math';
import {
  IGNITION_AUTOMATIC,
  IGNITION_BURNOUT,
  IGNITION_EJECTION_CHARGE,
  IGNITION_LAUNCH,
  IGNITION_NEVER,
  NO_PART,
  NO_STAGE,
  SEPARATION_ALTITUDE_ASCENDING,
  SEPARATION_ALTITUDE_DESCENDING,
  SEPARATION_APOGEE,
  SEPARATION_BURNOUT,
  SEPARATION_EJECTION,
  SEPARATION_IGNITION,
  SEPARATION_LAUNCH,
  SEPARATION_NEVER,
  SEPARATION_UPPER_IGNITION,
} from '../layout.generated';

/** The factory's ignition event keys (factory.ts, ignitionEventOf) as the kernel's IGNITION_* codes. */
const IGNITION_CODES: Record<string, number> = {
  automatic: IGNITION_AUTOMATIC,
  launch: IGNITION_LAUNCH,
  ejectioncharge: IGNITION_EJECTION_CHARGE,
  burnout: IGNITION_BURNOUT,
  never: IGNITION_NEVER,
};

/** The factory's separation event keys as the kernel's SEPARATION_* codes. */
const SEPARATION_CODES: Record<SeparationEvent, number> = {
  launch: SEPARATION_LAUNCH,
  ignition: SEPARATION_IGNITION,
  burnout: SEPARATION_BURNOUT,
  ejection: SEPARATION_EJECTION,
  upperignition: SEPARATION_UPPER_IGNITION,
  altitudeascending: SEPARATION_ALTITUDE_ASCENDING,
  apogee: SEPARATION_APOGEE,
  altitudedescending: SEPARATION_ALTITUDE_DESCENDING,
  never: SEPARATION_NEVER,
};

export interface StageValues {
  core: number;
  active: number;
  upper: number;
  separationEvent: number;
  separationDelay: number;
  separationAltitude: number;
}

export interface MotorValues {
  pointCount: number;
  curveOffset: number;
  ignitionEvent: number;
  stage: number;
  motorCount: number;
  instanceCount: number;
  radialOffset: number;
  placementOffset: number;
  placementCount: number;
  nozzleOffset: number;
  nozzleCount: number;
  assembly: number;
  ignitionDelay: number;
  ejectionDelay: number;
  nozzleExitDiameter: number;
  mountX: number;
  motorX: number;
  unitRotationalInertia: number;
  unitLongitudinalInertia: number;
}

export interface PlacementValues {
  r00: number;
  r01: number;
  r02: number;
  r10: number;
  r11: number;
  r12: number;
  r20: number;
  r21: number;
  r22: number;
  tx: number;
  ty: number;
  tz: number;
}

export interface MassBodyValues {
  x: number;
  y: number;
  z: number;
  mass: number;
  ixx: number;
  iyy: number;
  izz: number;
}

/** One compiled motor's mount and designation, in the model's motor order. */
export interface CompiledMotor {
  mount: RocketComponent;
  designation: string;
  /** The motor's first row among the placements. */
  placementOffset: number;
  placementCount: number;
}

export interface CompiledMotors {
  stages: StageValues[];
  motors: MotorValues[];
  placements: PlacementValues[];
  structure: MassBodyValues;
  compiled: CompiledMotor[];
}

/** AxialStage.getUpperStage: the stage above a core stage, or the stage a parallel stage hangs from. */
function upperStage(rocket: Rocket, stage: AxialStage): number {
  const parent = stage.parent;
  if (parent === null) return NO_STAGE;
  if (parent === rocket) {
    const index = rocket.children.indexOf(stage);
    const above = index > 0 ? rocket.children[index - 1] : undefined;
    return above instanceof AxialStage ? above.getStageNumber() : NO_STAGE;
  }
  return parent.getStage().getStageNumber();
}

/** MotorClusterState.motorCount: getComponentLocations, every copy of the part under every copy of its parents. */
function componentLocationCount(c: RocketComponent): number {
  let count = 1;
  for (let p: RocketComponent | null = c; p !== null; p = p.parent) count *= p.getInstanceLocations().length;
  return count;
}

/**
 * The motors of the selected configuration in FlightConfiguration.getAllMotors order, their samples and per-copy
 * figures appended to `pool`, placed and weighed in `config`: the selected one, or a stage set a separation leaves,
 * where a motor whose stage is gone has no copies and no assembly (NO_PART). `assemblyIndex` gives a stage's or pod
 * set's row in the model's part table.
 */
export function compileMotors(
  rocket: Rocket,
  pool: number[],
  assemblyIndex: (assembly: ComponentAssembly) => number,
  config: FlightConfiguration = rocket.config,
): CompiledMotors {
  const stages: StageValues[] = rocket.getStages().map((s, i) => {
    if (s.getStageNumber() !== i) throw new Error(`stage ${s.getName()} is numbered out of tree order`);
    return {
      core: s.parent === rocket ? 1 : 0,
      active: config.isStageActive(i) ? 1 : 0,
      upper: upperStage(rocket, s),
      separationEvent: SEPARATION_CODES[s.separationEvent],
      separationDelay: s.separationDelay,
      separationAltitude: s.separationAltitude,
    };
  });
  const instances = config.getActiveInstances();
  const motors: MotorValues[] = [];
  const placements: PlacementValues[] = [];
  const compiled: CompiledMotor[] = [];
  for (const mount of activeMotorMounts(rocket)) {
    const motorConfig = must(mount.motorConfig, 'active mount motor configuration');
    const motor = must(motorConfig.motor, 'active mount motor');
    const { time, thrust, cgX, mass } = motor.samples();
    const curveOffset = pool.length;
    pool.push(...time, ...thrust, ...cgX, ...mass);
    const radialOffset = pool.length;
    for (const o of mount.getInstanceOffsets()) pool.push(o.y * o.y + o.z * o.z);
    const contexts = instances.get(mount) ?? [];
    const placementOffset = placements.length;
    for (const context of contexts) {
      if (context.instanceNumber !== 0) continue;
      const [[r00, r01, r02], [r10, r11, r12], [r20, r21, r22]] = context.parentTransform.matrix();
      const t = context.parentTransform.getTranslate();
      placements.push({ r00, r01, r02, r10, r11, r12, r20, r21, r22, tx: t.x, ty: t.y, tz: t.z });
    }
    // computeJetDampingCoefficient: InstanceContext.getLocation's x, then the mount's length and overhang.
    const nozzleOffset = pool.length;
    for (const context of contexts) {
      pool.push(context.transform.transform(Coord.ZERO).x + mount.getLength() + mount.getMotorOverhang());
    }
    const radius = motor.diameter / 2;
    motors.push({
      pointCount: time.length,
      curveOffset,
      ignitionEvent: IGNITION_CODES[motorConfig.ignitionEvent]!,
      stage: mount.getStageNumber(),
      motorCount: componentLocationCount(mount),
      instanceCount: mount.getInstanceCount(),
      radialOffset,
      placementOffset,
      placementCount: placements.length - placementOffset,
      nozzleOffset,
      nozzleCount: contexts.length,
      assembly: config.isComponentActive(mount) ? assemblyIndex(mount.getAssembly()) : NO_PART,
      ignitionDelay: motorConfig.ignitionDelay,
      ejectionDelay: motorConfig.ejectionDelay,
      nozzleExitDiameter: motorConfig.nozzleExitDiameter,
      mountX: mount.getPositionX(),
      // MotorConfiguration.getX: the motor's front, from the mount's front.
      motorX: mount.getLength() - motor.length + mount.getMotorOverhang(),
      // Inertia.filledCylinderRotational and filledCylinderLongitudinal of the motor's size.
      unitRotationalInertia: pow2(radius) / 2,
      unitLongitudinalInertia: (3 * pow2(radius) + pow2(motor.length)) / 12,
    });
    compiled.push({
      mount,
      designation: motor.designation,
      placementOffset,
      placementCount: placements.length - placementOffset,
    });
  }
  const s = calculateStructure(rocket, config);
  return {
    stages,
    motors,
    placements,
    structure: { x: s.cm.x, y: s.cm.y, z: s.cm.z, mass: s.cm.w, ixx: s.Ixx, iyy: s.Iyy, izz: s.Izz },
    compiled,
  };
}
