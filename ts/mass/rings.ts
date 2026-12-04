// OpenRocket's ring family (rocketcomponent/RingComponent, ThicknessRingComponent, RadiusRingComponent and the
// TubeCoupler, CenteringRing, Bulkhead, EngineBlock and InnerTube leaves), with their automatic radii, radial
// shift and inner tube clusters (ClusterConfiguration).
import {
  BOTH_CHANGE,
  defaultName,
  isRadialParent,
  MASS_CHANGE,
  MOTOR_CHANGE,
  type MotorConfig,
  type MotorMount,
  type RadialParent,
  type RocketComponent,
  StructuralComponent,
} from './component';
import { ringLongitudinalUnitInertia, ringMass, ringRotationalUnitInertia } from './body';
import { Coord, clamp, equals, reducePi } from './math';

export abstract class RingComponent extends StructuralComponent {
  protected outerRadiusAutomatic = false;
  protected innerRadiusAutomatic = false;
  protected radialDirection = 0;
  protected radialPosition = 0;
  private shiftY = 0;
  private shiftZ = 0;

  setRadialDirection(dir: number): void {
    dir = reducePi(dir);
    if (this.radialDirection === dir) return;
    this.radialDirection = dir;
    this.shiftY = this.radialPosition * Math.cos(this.radialDirection);
    this.shiftZ = this.radialPosition * Math.sin(this.radialDirection);
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  setRadialPosition(pos: number): void {
    pos = Math.max(pos, 0);
    if (this.radialPosition === pos) return;
    this.radialPosition = pos;
    this.shiftY = this.radialPosition * Math.cos(this.radialDirection);
    this.shiftZ = this.radialPosition * Math.sin(this.radialDirection);
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  getLongitudinalUnitInertia(): number {
    return ringLongitudinalUnitInertia(this.getOuterRadius(), this.getInnerRadius(), this.getLength());
  }

  /** The ring's own inertia, plus the spread of its copies (and radial shift) about the parent's axis. */
  getRotationalUnitInertia(): number {
    const own = ringRotationalUnitInertia(this.getOuterRadius(), this.getInnerRadius());
    const spread = this.instanceSpreadUnitInertia();
    return spread !== 0.0 ? own + spread : own;
  }

  private instanceSpreadUnitInertia(): number {
    const offsets = this.getInstanceOffsets();
    const count = offsets.length;
    let refY = 0.0;
    let refZ = 0.0;
    if (1 < this.getInstanceCount()) {
      for (const c of offsets) {
        refY += c.y;
        refZ += c.z;
      }
      refY /= count;
      refZ /= count;
    }
    // An inner tube's cluster offsets already carry its radial shift.
    const offsetsCarryShift = this instanceof InnerTube;
    const addY = offsetsCarryShift ? 0.0 : this.shiftY;
    const addZ = offsetsCarryShift ? 0.0 : this.shiftZ;
    let sum = 0.0;
    for (const c of offsets) {
      const dy = c.y + addY - refY;
      const dz = c.z + addZ - refZ;
      sum += dy * dy + dz * dz;
    }
    return sum / count;
  }

  override instanceBoxX(): readonly [number, number] {
    const length = this.getLength();
    this.getOuterRadius();
    return [Math.min(0, length), Math.max(0, length)];
  }

  abstract getOuterRadius(): number;
  abstract setOuterRadius(r: number): void;
  abstract getInnerRadius(): number;
  abstract setInnerRadius(r: number): void;
  abstract getThickness(): number;
  abstract setThickness(t: number): void;

  isOuterRadiusAutomatic(): boolean {
    return this.outerRadiusAutomatic;
  }

  setOuterRadiusAutomatic(auto: boolean): void {
    if (auto === this.outerRadiusAutomatic) return;
    this.outerRadiusAutomatic = auto;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  isInnerRadiusAutomatic(): boolean {
    return this.innerRadiusAutomatic;
  }

  protected setInnerRadiusAutomaticFlag(auto: boolean): void {
    if (auto === this.innerRadiusAutomatic) return;
    this.innerRadiusAutomatic = auto;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  setLength(length: number): void {
    const l = Math.max(length, 0);
    if (this.length === l) return;
    this.length = l;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  /** The automatic outer radius: the smaller of the parent's inner radii at this ring's two ends. */
  protected autoOuterRadius(): number | null {
    const parent = this.parent;
    if (!isRadialParent(parent)) return null;
    let pos1 = this.toRelativeX(0, parent);
    let pos2 = this.toRelativeX(this.getLength(), parent);
    pos1 = clamp(pos1, 0, parent.getLength());
    pos2 = clamp(pos2, 0, parent.getLength());
    return Math.min(parent.getInnerRadiusAt(pos1), parent.getInnerRadiusAt(pos2));
  }

  getComponentCG(): Coord {
    let cg = Coord.ZERO;
    const instanceCount = this.getInstanceCount();
    const instanceMass = ringMass(
      this.getOuterRadius(),
      this.getInnerRadius(),
      this.getLength(),
      this.getMaterial().density,
    );
    if (1 === instanceCount) {
      cg = new Coord(this.length / 2, 0, 0, instanceMass);
    } else {
      for (const c of this.getInstanceOffsets()) cg = cg.average(c.setWeight(instanceMass));
      cg = cg.addXYZ(this.length / 2, 0, 0);
    }
    return cg;
  }

  getComponentMass(): number {
    return (
      ringMass(this.getOuterRadius(), this.getInnerRadius(), this.getLength(), this.getMaterial().density) *
      this.getInstanceCount()
    );
  }
}

export abstract class ThicknessRingComponent extends RingComponent {
  protected outerRadius = 0;
  protected thickness = 0;

  getOuterRadius(): number {
    if (this.isOuterRadiusAutomatic()) {
      const r = this.autoOuterRadius();
      if (r !== null) this.outerRadius = r;
    }
    return this.outerRadius;
  }

  setOuterRadius(r: number): void {
    r = Math.max(r, 0);
    if (equals(this.outerRadius, r) && !this.isOuterRadiusAutomatic()) return;
    this.outerRadius = r;
    this.outerRadiusAutomatic = false;
    if (this.thickness > this.outerRadius) this.thickness = this.outerRadius;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  getThickness(): number {
    return Math.min(this.thickness, this.getOuterRadius());
  }

  setThickness(thickness: number): void {
    const outer = this.getOuterRadius();
    thickness = clamp(thickness, 0, outer);
    if (equals(this.getThickness(), thickness)) return;
    this.thickness = thickness;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  getInnerRadius(): number {
    return Math.max(this.getOuterRadius() - this.thickness, 0);
  }

  setInnerRadius(r: number): void {
    r = Math.max(r, 0);
    this.setThickness(this.getOuterRadius() - r);
  }
}

export abstract class RadiusRingComponent extends RingComponent {
  protected outerRadius = 0;
  protected innerRadius = 0;
  protected instanceCount = 1;
  protected instanceSeparation = 0;

  getOuterRadius(): number {
    if (this.outerRadiusAutomatic) {
      const r = this.autoOuterRadius();
      if (r !== null) this.outerRadius = r;
    }
    return this.outerRadius;
  }

  setOuterRadius(r: number): void {
    r = Math.max(r, 0);
    if (equals(this.outerRadius, r) && !this.isOuterRadiusAutomatic()) return;
    this.outerRadius = r;
    this.outerRadiusAutomatic = false;
    if (this.getInnerRadius() > r) {
      this.innerRadius = r;
      this.innerRadiusAutomatic = false;
    }
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  getInnerRadius(): number {
    return this.innerRadius;
  }

  setInnerRadius(r: number): void {
    r = Math.max(r, 0);
    if (equals(this.innerRadius, r)) return;
    this.innerRadius = r;
    this.innerRadiusAutomatic = false;
    if (this.getOuterRadius() < r) {
      this.outerRadius = r;
      this.outerRadiusAutomatic = false;
    }
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  getThickness(): number {
    return Math.max(this.getOuterRadius() - this.getInnerRadius(), 0);
  }

  setThickness(thickness: number): void {
    const outer = this.getOuterRadius();
    thickness = clamp(thickness, 0, outer);
    this.setInnerRadius(outer - thickness);
  }

  getInstanceSeparation(): number {
    return this.instanceSeparation;
  }

  setInstanceSeparation(separation: number): void {
    if (equals(this.instanceSeparation, separation)) return;
    this.instanceSeparation = separation;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setInstanceCount(newCount: number): void {
    if (newCount === this.instanceCount || newCount <= 0) return;
    this.instanceCount = newCount;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  override getInstanceCount(): number {
    return this.instanceCount;
  }

  override getInstanceOffsets(): Coord[] {
    const out: Coord[] = [];
    for (let index = 0; index < this.getInstanceCount(); index++)
      out.push(new Coord(index * this.instanceSeparation, 0, 0));
    return out;
  }
}

export class TubeCoupler extends ThicknessRingComponent implements RadialParent {
  constructor() {
    super();
    this.setOuterRadiusAutomatic(true);
    this.setThickness(0.002);
    this.setLength(0.06);
  }

  getComponentName(): string {
    return defaultName('TubeCoupler.TubeCoupler');
  }

  isCompatible(c: RocketComponent): boolean {
    return c.isInternalComponent();
  }

  getInnerRadiusAt(_x: number): number {
    return this.getInnerRadius();
  }
}

export class CenteringRing extends RadiusRingComponent {
  constructor() {
    super();
    this.setOuterRadiusAutomatic(true);
    this.setInnerRadiusAutomatic(true);
    this.setLength(0.002);
  }

  getComponentName(): string {
    return defaultName('CenteringRing.CenteringRing');
  }

  isCompatible(_c: RocketComponent): boolean {
    return false;
  }

  setInnerRadiusAutomatic(auto: boolean): void {
    this.setInnerRadiusAutomaticFlag(auto);
  }

  /** The automatic inner radius: the widest inner tube beside it that overlaps it, capped at its outer radius. */
  override getInnerRadius(): number {
    if (this.isInnerRadiusAutomatic()) {
      this.innerRadius = 0;
      if (this.parent !== null) {
        for (const sibling of this.parent.children) {
          if (!(sibling instanceof InnerTube)) continue;
          const pos1 = this.toRelativeX(0, sibling);
          const pos2 = this.toRelativeX(this.getLength(), sibling);
          if (pos2 < 0 || pos1 > sibling.getLength()) continue;
          this.innerRadius = Math.max(this.innerRadius, sibling.getOuterRadius());
        }
        this.innerRadius = Math.min(this.innerRadius, this.getOuterRadius());
      }
    }
    return super.getInnerRadius();
  }
}

export class Bulkhead extends RadiusRingComponent {
  constructor() {
    super();
    this.setOuterRadiusAutomatic(true);
    this.setLength(0.002);
  }

  getComponentName(): string {
    return defaultName('Bulkhead.Bulkhead');
  }

  isCompatible(_c: RocketComponent): boolean {
    return false;
  }

  override getInnerRadius(): number {
    return 0;
  }

  override setInnerRadius(_r: number): void {}
}

export class EngineBlock extends ThicknessRingComponent {
  constructor() {
    super();
    this.setOuterRadiusAutomatic(true);
    this.setThickness(0.005);
    this.setLength(0.005);
  }

  getComponentName(): string {
    return defaultName('EngineBlock.EngineBlock');
  }

  isCompatible(_c: RocketComponent): boolean {
    return false;
  }
}

/** ClusterConfiguration's constants. */
const R5 = 1.0 / (2 * Math.sin((2 * Math.PI) / 10));
const SQRT2 = 1.4142135623730951;
const SQRT3 = 1.7320508075688772;

/** ClusterConfiguration.CONFIGURATIONS: (y, z) pairs, the nearest tubes one unit apart. */
export const CLUSTERS: Readonly<Record<string, readonly number[]>> = {
  single: [0, 0],
  double: [-0.5, 0, 0.5, 0],
  '3-row': [-1.0, 0, 0.0, 0, 1.0, 0],
  '4-row': [-1.5, 0, -0.5, 0, 0.5, 0, 1.5, 0],
  '3-ring': [-0.5, -1.0 / (2 * SQRT3), 0.5, -1.0 / (2 * SQRT3), 0, 1.0 / SQRT3],
  '4-ring': [-0.5, 0.5, 0.5, 0.5, 0.5, -0.5, -0.5, -0.5],
  '5-ring': [
    0,
    R5,
    R5 * Math.sin((2 * Math.PI) / 5),
    R5 * Math.cos((2 * Math.PI) / 5),
    R5 * Math.sin((2 * Math.PI * 2) / 5),
    R5 * Math.cos((2 * Math.PI * 2) / 5),
    R5 * Math.sin((2 * Math.PI * 3) / 5),
    R5 * Math.cos((2 * Math.PI * 3) / 5),
    R5 * Math.sin((2 * Math.PI * 4) / 5),
    R5 * Math.cos((2 * Math.PI * 4) / 5),
  ],
  '6-ring': [0, 1, SQRT3 / 2, 0.5, SQRT3 / 2, -0.5, 0, -1, -SQRT3 / 2, -0.5, -SQRT3 / 2, 0.5],
  '3-star': [0, 0, 0, 1, SQRT3 / 2, -0.5, -SQRT3 / 2, -0.5],
  '4-star': [0, 0, -1 / SQRT2, 1 / SQRT2, 1 / SQRT2, 1 / SQRT2, 1 / SQRT2, -1 / SQRT2, -1 / SQRT2, -1 / SQRT2],
  '5-star': [
    0,
    0,
    0,
    1,
    Math.sin((2 * Math.PI) / 5),
    Math.cos((2 * Math.PI) / 5),
    Math.sin((2 * Math.PI * 2) / 5),
    Math.cos((2 * Math.PI * 2) / 5),
    Math.sin((2 * Math.PI * 3) / 5),
    Math.cos((2 * Math.PI * 3) / 5),
    Math.sin((2 * Math.PI * 4) / 5),
    Math.cos((2 * Math.PI * 4) / 5),
  ],
  '6-star': [0, 0, 0, 1, SQRT3 / 2, 0.5, SQRT3 / 2, -0.5, 0, -1, -SQRT3 / 2, -0.5, -SQRT3 / 2, 0.5],
  '9-grid': [-1.4, 1.4, 0, 1.4, 1.4, 1.4, -1.4, 0, 0, 0, 1.4, 0, -1.4, -1.4, 0, -1.4, 1.4, -1.4],
  '9-star': [
    0,
    0,
    1.4,
    0,
    1.4 / SQRT2,
    -1.4 / SQRT2,
    0,
    -1.4,
    -1.4 / SQRT2,
    -1.4 / SQRT2,
    -1.4,
    0,
    -1.4 / SQRT2,
    1.4 / SQRT2,
    0,
    1.4,
    1.4 / SQRT2,
    1.4 / SQRT2,
  ],
};

/** An inner tube, single or clustered (ClusterConfiguration, scale and rotation), and optionally shifted off axis. */
export class InnerTube extends ThicknessRingComponent implements RadialParent, MotorMount {
  readonly isMotorMountKind = true;
  motorConfig: MotorConfig | null = null;
  private overhang = 0;
  private isActingMount = false;
  private cluster: readonly number[] = CLUSTERS['single']!;
  private clusterScale = 1.0;
  private clusterRotation = 0.0;

  constructor() {
    super();
    this.setOuterRadius(0.019 / 2);
    this.setInnerRadius(0.018 / 2);
    this.setLength(0.07);
  }

  getComponentName(): string {
    return defaultName('InnerTube.InnerTube');
  }

  isCompatible(c: RocketComponent): boolean {
    return c.isInternalComponent();
  }

  getInnerRadiusAt(_x: number): number {
    return this.getInnerRadius();
  }

  override isAfter(): boolean {
    return false;
  }

  setClusterConfiguration(points: readonly number[]): void {
    if (points === this.cluster) return;
    this.cluster = points;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  setClusterScale(scale: number): void {
    scale = Math.max(scale, 0);
    if (equals(this.clusterScale, scale)) return;
    this.clusterScale = scale;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  setClusterRotation(rotation: number): void {
    rotation = reducePi(rotation);
    if (this.clusterRotation === rotation) return;
    this.clusterRotation = rotation;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  override getInstanceCount(): number {
    return this.cluster.length / 2;
  }

  /** getClusterPoints: the configuration turned by the cluster rotation, scaled, then shifted radially. */
  override getInstanceOffsets(): Coord[] {
    const rotation = this.clusterRotation - this.radialDirection;
    const cos = Math.cos(rotation);
    const sin = Math.sin(rotation);
    const separation = 2 * this.getOuterRadius() * this.clusterScale;
    const yOffset = this.radialPosition * Math.cos(this.radialDirection);
    const zOffset = this.radialPosition * Math.sin(this.radialDirection);
    const list: Coord[] = [];
    for (let i = 0; i < this.cluster.length / 2; i++) {
      const x = this.cluster[2 * i]!;
      const y = this.cluster[2 * i + 1]!;
      const py = x * cos + y * sin;
      const pz = -x * sin + y * cos;
      list.push(new Coord(0, py * separation + yOffset, pz * separation + zOffset));
    }
    return list;
  }

  isMotorMount(): boolean {
    return this.isActingMount;
  }

  setMotorMount(active: boolean): void {
    if (this.isActingMount === active) return;
    this.isActingMount = active;
    this.fireComponentChangeEvent(MOTOR_CHANGE);
  }

  setMotorConfig(config: MotorConfig): void {
    this.motorConfig = config;
    this.isActingMount = true;
  }

  getMotorOverhang(): number {
    return this.overhang;
  }

  setMotorOverhang(overhang: number): void {
    if (equals(this.overhang, overhang)) return;
    this.overhang = overhang;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }
}
