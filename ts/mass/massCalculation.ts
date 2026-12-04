// MassCalculator (masscalc/MassCalculator.java, MassCalculation.java, RigidBody.java, CMAnalysisEntry.java):
// the launch, structure and component-analysis calculations. Each part's CG is carried through its parents' full
// transformations (translations and rolls), each part's inertia is a RigidBody about its own CG, and the totals are
// rebased to the overall CG at the end (calculateMomentOfInertia), in OpenRocket's order.
import {
  ComponentAssembly,
  isMotorMount,
  type FlightConfiguration,
  type InstanceContext,
  type MotorMount,
  type Rocket,
  type RocketComponent,
} from './component';
import { Coord, EPSILON, Transformation, javaStringHash, must, pow2, sub } from './math';

/** MassCalculator.MIN_MASS: below this, the running CG is replaced rather than averaged. */
const MIN_MASS = EPSILON;

/** Motor.PSEUDO_TIME_LAUNCH. */
const PSEUDO_TIME_LAUNCH = 0.0;

/** masscalc/RigidBody: a mass at its CG with inertias about that CG. */
export class RigidBody {
  constructor(
    readonly cm: Coord,
    readonly Ixx: number,
    readonly Iyy: number,
    readonly Izz: number,
  ) {
    if (0 > Ixx || 0 > Iyy || 0 > Izz) {
      throw new Error('  attempted to initialize an InertiaMatrix with a negative inertia value.');
    }
  }

  scaleMass(factor: number): RigidBody {
    return new RigidBody(
      this.cm.setWeight(this.cm.w * factor),
      this.Ixx * factor,
      this.Iyy * factor,
      this.Izz * factor,
    );
  }

  /** RigidBody.rebase: the parallel axis theorem to a new reference point. */
  rebase(newLocation: Coord): RigidBody {
    const delta = sub(this.cm, newLocation).setWeight(0.0);
    const x2 = pow2(delta.x);
    const y2 = pow2(delta.y);
    const z2 = pow2(delta.z);
    const newIxx = this.Ixx + this.cm.w * (y2 + z2);
    const newIyy = this.Iyy + this.cm.w * (x2 + z2);
    const newIzz = this.Izz + this.cm.w * (x2 + y2);
    return new RigidBody(newLocation, newIxx, newIyy, newIzz);
  }
}

/** CMAnalysisEntry. */
export class AnalysisEntry {
  eachMass = Number.NaN;
  totalCM: Coord = Coord.NaN;

  constructor(
    readonly name: string,
    readonly source: RocketComponent | null,
  ) {}

  updateEachMass(newMass: number): void {
    if (Number.isNaN(this.eachMass)) this.eachMass = newMass;
  }

  updateAverageCM(newCM: Coord): void {
    this.totalCM = this.totalCM.isNaN() ? newCM : this.totalCM.average(newCM);
  }

  updateAssemblyMass(aggregateCM: Coord, instanceCount: number): void {
    this.updateAverageCM(aggregateCM);
    this.eachMass = this.totalCM.w / instanceCount;
  }
}

interface Analysis {
  readonly parts: Map<RocketComponent, AnalysisEntry>;
  /** Keyed like OpenRocket's map, by the designation's String.hashCode, so equal hashes share a row. */
  readonly motors: Map<number, AnalysisEntry>;
}

/** MassCalculation.Type: which parts of the rocket a calculation weighs. */
interface CalcType {
  readonly structure: boolean;
  readonly motors: boolean;
}

const LAUNCH: CalcType = { structure: true, motors: true };
const STRUCTURE: CalcType = { structure: true, motors: false };

/** MassCalculation: a running center of mass and its bodies, for one subtree under one parent transformation. */
class Calc {
  cm: Coord = Coord.ZERO;
  bodies: RigidBody[] = [];

  constructor(
    readonly rocket: Rocket,
    readonly type: CalcType,
    readonly analysis: Analysis | null,
    readonly root: RocketComponent,
    readonly transform: Transformation,
    /** The configuration whose active stages are weighed; the rocket's selected one unless given. */
    readonly config: FlightConfiguration = rocket.config,
  ) {}

  copy(root: RocketComponent, transform: Transformation): Calc {
    return new Calc(this.rocket, this.type, this.analysis, root, transform, this.config);
  }

  addMass(pointMass: Coord): void {
    if (MIN_MASS > this.cm.w) this.cm = pointMass;
    else this.cm = this.cm.average(pointMass);
  }

  merge(other: Calc): void {
    this.addMass(other.cm);
    this.bodies.push(...other.bodies);
  }

  private active(c: RocketComponent): boolean {
    return this.config.isComponentActive(c);
  }

  /** calculateAssembly: the structure, then the motors, each in a calculation of its own. */
  calculateAssembly(): this {
    if (this.type.structure) this.merge(this.copy(this.root, this.transform).calculateStructure());
    if (this.type.motors) this.merge(this.copy(this.root, this.transform).calculateMotors());
    return this;
  }

  calculateStructure(): this {
    const component = this.root;
    const parentTransform = this.transform;
    const instanceCount = component.getInstanceCount();
    const allInstanceOffsets = component.getInstanceLocations();
    const allInstanceAngles = component.getInstanceAngles();
    const parts = this.analysis?.parts;
    if (parts !== undefined && this.active(component) && !parts.has(component)) {
      parts.set(component, new AnalysisEntry(component.getName(), component));
    }
    const children = this.copy(component, parentTransform);
    for (let i = 0; i < instanceCount; i++) {
      const offsetTransform = Transformation.translation(allInstanceOffsets[i]!);
      const angleTransform = Transformation.rotateX(allInstanceAngles[i]!);
      const currentTransform = parentTransform.applyTransformation(offsetTransform).applyTransformation(angleTransform);
      for (const child of component.children) children.merge(this.copy(child, currentTransform).calculateStructure());
    }
    if (this.active(component)) {
      let compCM = parentTransform.transform(component.getComponentCG().add(component.getPosition()));
      const compZero = parentTransform.transform(component.getPosition());
      const componentGeometricMass = compCM.w;
      let inertiaMass = componentGeometricMass;
      if (component.isMassOverridden()) {
        if (!component.isMassive()) compCM = children.cm;
        compCM = compCM.setWeight(component.getOverrideMass());
        if (component.isSubcomponentsOverriddenMass()) {
          // The override covers the subtree: its mass distribution is kept, rescaled to the overridden total.
          const geometricMass = componentGeometricMass + children.cm.w;
          const scale = geometricMass > MIN_MASS ? component.getOverrideMass() / geometricMass : 0.0;
          children.bodies = children.bodies.map((b) => b.scaleMass(scale));
          children.cm = children.cm.setWeight(0);
          inertiaMass = componentGeometricMass * scale;
        } else {
          inertiaMass = component.getOverrideMass();
        }
      }
      if (component.isCGOverridden()) {
        compCM = compCM.setX(compZero.x + component.getOverrideCGX());
        if (component.isSubcomponentsOverriddenCG()) children.cm = children.cm.setX(compCM.x);
      }
      this.addMass(compCM);
      if (parts !== undefined && !(component instanceof ComponentAssembly)) {
        const entry = must(parts.get(component), 'mass row');
        entry.updateEachMass(compCM.w);
        entry.updateAverageCM(compCM);
      }
      const compIx = component.getRotationalUnitInertia() * inertiaMass;
      const compIt = component.getLongitudinalUnitInertia() * inertiaMass;
      this.bodies.push(new RigidBody(compCM.setWeight(inertiaMass), compIx, compIt, compIt));
    }
    this.merge(children);
    if (parts !== undefined && this.active(component) && component instanceof ComponentAssembly) {
      must(parts.get(component), 'mass row').updateAssemblyMass(this.cm, component.getInstanceCount());
    }
    return this;
  }

  /** calculateMotors with no simulation state: every active motor, at launch, once per copy of its mount's parent. */
  calculateMotors(): this {
    const instances = this.config.getActiveInstances();
    for (const mount of activeMotorMounts(this.rocket, this.config)) {
      const contexts: InstanceContext[] | undefined = instances.get(mount);
      if (contexts === undefined) continue;
      for (const context of contexts) {
        if (context.instanceNumber !== 0) continue;
        const motor = this.copy(mount, context.parentTransform);
        motor.calculateMountData(mount);
        this.merge(motor);
        this.updateAssemblyMotorMass(mount, motor.cm);
      }
    }
    return this;
  }

  /**
   * calculateMountData, with the engine's PATCH(offaxis-roll-inertia): every copy of the mount adds its distance
   * from the parent's axis to the roll inertia, summed as y*y + z*z.
   */
  private calculateMountData(mount: MotorMount): void {
    if (!this.active(mount)) return;
    const config = mount.motorConfig;
    if (config === null || config.motor === null) return;
    const motor = config.motor;
    const mountXPosition = mount.getPositionX();
    const instanceCount = mount.getInstanceCount();
    // MotorConfiguration.getX: the motor's front, from the mount's front.
    const motorXPosition = mount.getLength() - motor.length + mount.getMotorOverhang();
    const offsets = mount.getInstanceOffsets();
    const eachMass = motor.getTotalMass(PSEUDO_TIME_LAUNCH);
    const eachCMx = motor.getCMx(PSEUDO_TIME_LAUNCH);
    const clusterLocalCM = new Coord(mountXPosition + motorXPosition + eachCMx, 0, 0, eachMass * instanceCount);
    // MotorConfiguration's unit inertias: a filled cylinder of the motor's size.
    const unitRotational = pow2(motor.diameter / 2) / 2;
    const unitLongitudinal = (3 * pow2(motor.diameter / 2) + pow2(motor.length)) / 12;
    const clusterBaseIr = unitRotational * instanceCount * eachMass;
    const clusterIt = unitLongitudinal * instanceCount * eachMass;
    let clusterIr = clusterBaseIr;
    for (const coord of offsets) clusterIr += eachMass * (coord.y * coord.y + coord.z * coord.z);
    const clusterCM = this.transform.transform(clusterLocalCM);
    this.addMass(clusterCM);
    if (this.analysis !== null) {
      const key = javaStringHash(motor.designation);
      let entry = this.analysis.motors.get(key);
      if (entry === undefined) {
        entry = new AnalysisEntry(motor.designation, null);
        this.analysis.motors.set(key, entry);
      }
      entry.updateEachMass(eachMass);
      entry.updateAverageCM(clusterCM);
    }
    this.bodies.push(new RigidBody(clusterCM, clusterIr, clusterIt, clusterIt));
  }

  /** Each active assembly above the mount carries the motor's mass in its own row. */
  private updateAssemblyMotorMass(mount: RocketComponent, motorCM: Coord): void {
    if (this.analysis === null || motorCM.w <= MIN_MASS) return;
    let component = mount.parent;
    while (component !== null) {
      if (component instanceof ComponentAssembly && this.active(component)) {
        this.analysis.parts.get(component)?.updateAssemblyMass(motorCM, component.getInstanceCount());
      }
      component = component.parent;
    }
  }

  /** calculateMomentOfInertia: every body rebased to the overall CG, summed. */
  calculateMomentOfInertia(): RigidBody {
    let Ir = 0;
    let It = 0;
    for (const eachLocal of this.bodies) {
      const eachGlobal = eachLocal.rebase(this.cm);
      Ir += eachGlobal.Ixx;
      It += eachGlobal.Iyy;
    }
    return new RigidBody(this.cm, Ir, It, It);
  }
}

/**
 * FlightConfiguration.updateMotors: mounts in getActiveComponents order (breadth first per active stage) that
 * carry a motor; a motor makes its tube a mount even when the tree did not say so.
 */
export function activeMotorMounts(rocket: Rocket, config: FlightConfiguration = rocket.config): MotorMount[] {
  const out: MotorMount[] = [];
  for (const c of config.getActiveComponents()) {
    if (isMotorMount(c) && c.isMotorMount() && c.motorConfig?.motor) out.push(c);
  }
  return out.filter((m) => config.isComponentActive(m));
}

/** MassCalculator.calculateLaunch: structure and motors at launch, with inertia, in the selected or a given one. */
export function calculateLaunch(rocket: Rocket, config: FlightConfiguration = rocket.config): RigidBody {
  return new Calc(rocket, LAUNCH, null, rocket, Transformation.IDENTITY, config)
    .calculateAssembly()
    .calculateMomentOfInertia();
}

/** MassCalculator.calculateStructure: the structure alone, with inertia, in the selected or a given configuration. */
export function calculateStructure(rocket: Rocket, config: FlightConfiguration = rocket.config): RigidBody {
  return new Calc(rocket, STRUCTURE, null, rocket, Transformation.IDENTITY, config)
    .calculateAssembly()
    .calculateMomentOfInertia();
}

export interface MassRow {
  component: RocketComponent | null;
  name: string;
  eachMass: number;
  mass: number;
  cg: number;
}

const finiteOr0 = (v: number): number => (Number.isFinite(v) ? v : 0);

/**
 * getCMAnalysis, then OpenRocketEngine.getComponentMassesImpl's ordering: tree order (the rocket first, its row the
 * whole configuration with motors), then one row per motor designation sorted by name. NaN and infinity read 0.
 */
export function componentMassRows(rocket: Rocket): MassRow[] {
  const analysis: Analysis = { parts: new Map(), motors: new Map() };
  const top = new Calc(rocket, LAUNCH, analysis, rocket, Transformation.IDENTITY).calculateAssembly();
  const totals = new AnalysisEntry(rocket.getName(), rocket);
  totals.totalCM = top.cm;
  totals.eachMass = top.cm.w;
  analysis.parts.set(rocket, totals);

  const row = (e: AnalysisEntry): MassRow => {
    const cm = e.totalCM;
    return {
      component: e.source,
      name: e.name,
      eachMass: finiteOr0(e.eachMass),
      mass: cm.isNaN() ? 0 : finiteOr0(cm.w),
      cg: cm.isNaN() ? 0 : finiteOr0(cm.x),
    };
  };
  const out: MassRow[] = [];
  for (const c of rocket.iterate(true)) {
    const e = analysis.parts.get(c);
    if (e) out.push(row(e));
  }
  const motors = [...analysis.motors.values()].sort((a, b) => (a.name < b.name ? -1 : a.name > b.name ? 1 : 0));
  for (const e of motors) out.push(row(e));
  return out;
}
