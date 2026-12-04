// OpenRocket's ring assemblies (rocketcomponent/PodSet.java, ParallelStage.java) and the radius methods that place
// them off their parent's axis (position/RadiusMethod.java). Their copies all sit at the assembly's own axial
// station, spread round the parent at the assembly's radius and angles.
import { AxialStage, BOTH_CHANGE, ComponentAssembly, defaultName, NONFUNCTIONAL_CHANGE } from './component';
import type { AxialMethod, RocketComponent } from './component';
import { BodyTube, Transition } from './body';
import { Coord, EPSILON, reducePi } from './math';

export type RadiusMethod = 'coaxial' | 'free' | 'relative' | 'surface';
export type AngleMethod = 'relative' | 'fixed' | 'mirrorxy';

/** RadiusMethod.clampToZero: only FREE and RELATIVE keep an offset. */
const clampToZero = (m: RadiusMethod): boolean => m === 'coaxial' || m === 'surface';

/** RadiusMethod.getRadius. */
export function radiusOf(m: RadiusMethod, parent: RocketComponent | null, c: RocketComponent, offset: number): number {
  switch (m) {
    case 'coaxial':
      return 0.0;
    case 'free':
      return offset;
    case 'relative':
    case 'surface': {
      let radius = m === 'relative' ? offset : 0.0;
      if (parent instanceof BodyTube) radius += parent.getOuterRadius();
      const bounding = c.boundingRadius();
      if (bounding !== null) radius += bounding;
      return radius;
    }
  }
}

/** RadiusMethod.getAsOffset. */
function asOffsetOf(m: RadiusMethod, parent: RocketComponent | null, c: RocketComponent, radius: number): number {
  switch (m) {
    case 'coaxial':
    case 'surface':
      return 0;
    case 'free':
      return radius;
    case 'relative': {
      let offset = radius;
      if (parent instanceof BodyTube) offset -= parent.getOuterRadius();
      const bounding = c.boundingRadius();
      if (bounding !== null) offset -= bounding;
      return offset;
    }
  }
}

/** ComponentAssembly.getBoundingRadius: the widest body tube or transition directly inside. */
function assemblyBoundingRadius(a: ComponentAssembly): number {
  let outerRadius = 0;
  for (const comp of a.children) {
    let thisRadius = 0;
    if (comp instanceof BodyTube) thisRadius = comp.getOuterRadius();
    else if (comp instanceof Transition) thisRadius = Math.max(comp.getForeRadius(), comp.getAftRadius());
    outerRadius = Math.max(outerRadius, thisRadius);
  }
  return outerRadius;
}

/** The state PodSet and ParallelStage share, as RingInstanceable and RadiusPositionable. */
interface RingState {
  instanceCount: number;
  radiusMethod: RadiusMethod;
  radiusOffset: number;
  angleSeparation: number;
  getAngleOffset(): number;
}

/** getInstanceAngles: the base angle, then equal steps. */
function ringAngles(a: RingState): number[] {
  const base = a.getAngleOffset();
  const result: number[] = [];
  for (let i = 0; i < a.instanceCount; ++i) result.push(base + a.angleSeparation * i);
  return result;
}

/** getInstanceOffsets: every copy at the assembly's station, at its radius and angle. */
function ringOffsets(a: ComponentAssembly & RingState): Coord[] {
  const radius = radiusOf(a.radiusMethod, a.parent, a, a.radiusOffset);
  const angles = ringAngles(a);
  const out: Coord[] = [];
  for (let i = 0; i < a.instanceCount; i++) {
    out.push(new Coord(0, radius * Math.cos(angles[i]!), radius * Math.sin(angles[i]!)));
  }
  return out;
}

export class PodSet extends ComponentAssembly implements RingState {
  instanceCount = 2;
  radiusMethod: RadiusMethod = 'relative';
  radiusOffset = 0;
  angleSeparation = Math.PI;
  private angleOffset = 0;

  getAngleOffset(): number {
    return this.angleOffset;
  }

  constructor() {
    super('bottom');
  }

  getComponentName(): string {
    return defaultName('PodSet.PodSet');
  }

  isCompatible(c: RocketComponent): boolean {
    return c.isBodyComponent();
  }

  override isRingAssembly(): boolean {
    return true;
  }

  override isAfter(): boolean {
    return false;
  }

  override getInstanceCount(): number {
    return this.instanceCount;
  }

  override getInstanceOffsets(): Coord[] {
    return ringOffsets(this);
  }

  override getInstanceAngles(): number[] {
    return ringAngles(this);
  }

  override ringRadiusFor(c: RocketComponent): number {
    return radiusOf(this.radiusMethod, this.parent, c, this.radiusOffset);
  }

  override boundingRadius(): number {
    return assemblyBoundingRadius(this);
  }

  /** PodSet.getAxialOffset(method): never AFTER, and snapped to zero under MathUtil.EPSILON. */
  override getAxialOffsetAs(method: AxialMethod): number {
    if (this.isAfter())
      throw new Error(`found a pod positioned via: AFTER, but is not on the centerline?!: ${this.name}`);
    let value = super.getAxialOffsetAs(method);
    if (EPSILON > Math.abs(value)) value = 0.0;
    return value;
  }

  /** ComponentAssembly.setAxialMethod: a pod cannot follow its sibling, so AFTER becomes TOP. */
  override setAxialMethod(method: AxialMethod): void {
    if (this.parent === null) throw new Error(' a Stage requires a parent before any positioning! ');
    super.setAxialMethod(method === 'after' ? 'top' : method);
    this.fireComponentChangeEvent(NONFUNCTIONAL_CHANGE);
    this.fireComponentChangeEvent(NONFUNCTIONAL_CHANGE);
  }

  setInstanceCount(n: number): void {
    if (n < 1) return;
    this.instanceCount = n;
    this.angleSeparation = (Math.PI * 2) / this.instanceCount;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setAngleOffset(angle: number): void {
    this.angleOffset = angle;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setRadiusOffset(r: number): void {
    if (r === this.radiusOffset) return;
    this.radiusOffset = clampToZero(this.radiusMethod) ? 0.0 : r;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setRadiusMethod(m: RadiusMethod): void {
    if (m === this.radiusMethod) return;
    const radius = radiusOf(this.radiusMethod, this.parent, this, this.radiusOffset);
    this.setRadius(m, radius);
  }

  /** PodSet.setRadius clamps by the method it is leaving, not the one requested. */
  setRadius(m: RadiusMethod, requestRadius: number): void {
    let newRadius = requestRadius;
    if (clampToZero(this.radiusMethod)) newRadius = 0.0;
    this.radiusMethod = m;
    this.radiusOffset = asOffsetOf(m, this.parent, this, newRadius);
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }
}

export class ParallelStage extends AxialStage implements RingState {
  instanceCount = 2;
  radiusMethod: RadiusMethod = 'relative';
  radiusOffset = 0;
  angleSeparation = (Math.PI * 2) / 2;
  private angleOffset = 0;

  constructor() {
    super();
    this.axialMethod = 'bottom';
  }

  override getComponentName(): string {
    return defaultName('BoosterSet.BoosterSet');
  }

  override isRingAssembly(): boolean {
    return true;
  }

  override isAfter(): boolean {
    return false;
  }

  override getInstanceCount(): number {
    return this.instanceCount;
  }

  override getInstanceOffsets(): Coord[] {
    return ringOffsets(this);
  }

  override getInstanceAngles(): number[] {
    return ringAngles(this);
  }

  override ringRadiusFor(c: RocketComponent): number {
    return radiusOf(this.radiusMethod, this.parent, c, this.radiusOffset);
  }

  override boundingRadius(): number {
    return assemblyBoundingRadius(this);
  }

  /** ParallelStage.setAxialMethod, through ComponentAssembly's: AFTER becomes TOP. */
  override setAxialMethod(method: AxialMethod): void {
    if (this.parent === null) throw new Error(' a Stage requires a parent before any positioning! ');
    super.setAxialMethod(method === 'after' ? 'top' : method);
    this.fireComponentChangeEvent(NONFUNCTIONAL_CHANGE);
    this.fireComponentChangeEvent(NONFUNCTIONAL_CHANGE);
  }

  setInstanceCount(n: number): void {
    if (n < 1) return;
    this.instanceCount = n;
    this.angleSeparation = (Math.PI * 2) / this.instanceCount;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setAngleOffset(angle: number): void {
    this.angleOffset = reducePi(angle);
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  getAngleOffset(): number {
    return this.angleOffset;
  }

  setAngleMethod(_m: AngleMethod): void {
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setRadiusOffset(r: number): void {
    if (r === this.radiusOffset) return;
    this.radiusOffset = clampToZero(this.radiusMethod) ? 0.0 : r;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setRadiusMethod(m: RadiusMethod): void {
    if (m === this.radiusMethod) return;
    const radius = radiusOf(this.radiusMethod, this.parent, this, this.radiusOffset);
    this.setRadius(m, radius);
  }

  /** ParallelStage.setRadius clamps by the requested method. */
  setRadius(m: RadiusMethod, requestRadius: number): void {
    let newRadius = requestRadius;
    if (clampToZero(m)) newRadius = 0.0;
    this.radiusMethod = m;
    this.radiusOffset = asOffsetOf(m, this.parent, this, newRadius);
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }
}
