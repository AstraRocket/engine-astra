// OpenRocket's LaunchLug and RailButton (rocketcomponent/*.java): axial spread, volume and material, and the angle
// and stand-off that place them off the axis (which inertia sees).
import {
  NONFUNCTIONAL_CHANGE,
  AERODYNAMIC_CHANGE,
  BOTH_CHANGE,
  defaultName,
  DELRIN,
  ExternalComponent,
  type AxialMethod,
  type RocketComponent,
} from './component';
import { BodyTube, SymmetricComponent } from './body';
import { Coord, clamp, equals, pow2 } from './math';

/** The angle setters clamp to [-pi, pi] and ignore a change within MathUtil.equals. */
function clampAngle(current: number, requested: number): number | null {
  const clamped = clamp(requested, -Math.PI, Math.PI);
  return equals(current, clamped) ? null : clamped;
}

export class LaunchLug extends ExternalComponent {
  private radius = 0.01 / 2;
  private thickness = 0.001;
  private instanceCount = 1;
  private instanceSeparation = 0;
  private angleOffsetRad = Math.PI;
  private radialOffset = 0;

  constructor() {
    super('middle');
    this.length = 0.03;
    this.setInstanceSeparation(this.length * 2);
  }

  getComponentName(): string {
    return defaultName('LaunchLug.Launchlug');
  }

  isCompatible(_c: RocketComponent): boolean {
    return false;
  }

  override isAfter(): boolean {
    return false;
  }

  getOuterRadius(): number {
    return this.radius;
  }

  getInnerRadius(): number {
    return this.radius - this.thickness;
  }

  setAngleOffset(angle: number): void {
    const next = clampAngle(this.angleOffsetRad, angle);
    if (next === null) return;
    this.angleOffsetRad = next;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  /** LaunchLug.componentChanged: the stand-off is the body's larger radius over the lug's span, plus its own. */
  override componentChanged(type: number): void {
    super.componentChanged(type);
    let body = this.parent;
    while (body !== null && !(body instanceof SymmetricComponent)) body = body.parent;
    let parentRadius: number;
    if (body === null) {
      parentRadius = 0;
    } else {
      const s = body;
      let x1 = this.toRelativeX(0, s);
      let x2 = this.toRelativeX(this.length, s);
      x1 = clamp(x1, 0, s.getLength());
      x2 = clamp(x2, 0, s.getLength());
      parentRadius = Math.max(s.getRadiusAt(x1), s.getRadiusAt(x2));
    }
    this.radialOffset = parentRadius + this.radius;
    this.clearCoordinateCaches();
  }

  setOuterRadius(radius: number): void {
    if (equals(this.radius, radius)) return;
    this.radius = radius;
    this.thickness = Math.min(this.thickness, this.radius);
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setThickness(thickness: number): void {
    if (equals(this.thickness, thickness)) return;
    this.thickness = clamp(thickness, 0, this.radius);
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setLength(length: number): void {
    if (equals(this.length, length)) return;
    this.length = length;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setInstanceSeparation(separation: number): void {
    if (equals(this.instanceSeparation, separation)) return;
    this.instanceSeparation = separation;
    this.fireComponentChangeEvent(AERODYNAMIC_CHANGE);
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
    const yOffset = Math.cos(this.angleOffsetRad) * this.radialOffset;
    const zOffset = Math.sin(this.angleOffsetRad) * this.radialOffset;
    const out: Coord[] = [];
    for (let index = 0; index < this.getInstanceCount(); index++) {
      out.push(new Coord(index * this.instanceSeparation, yOffset, zOffset));
    }
    return out;
  }

  getLongitudinalUnitInertia(): number {
    return (3 * (pow2(this.getOuterRadius()) + pow2(this.getInnerRadius())) + pow2(this.getLength())) / 12;
  }

  getRotationalUnitInertia(): number {
    return (pow2(this.getInnerRadius()) + pow2(this.getOuterRadius())) / 2;
  }

  override instanceBoxX(): readonly [number, number] {
    const length = this.getLength();
    return [Math.min(0, length), Math.max(0, length)];
  }

  getComponentVolume(): number {
    return this.length * Math.PI * (pow2(this.radius) - pow2(this.radius - this.thickness)) * this.getInstanceCount();
  }

  /** The parent's radius is read at the lug's axial offset value, as OpenRocket does. */
  getComponentCG(): Coord {
    const parentRadius = this.parent instanceof SymmetricComponent ? this.parent.getRadiusAt(this.axialOffset) : 0;
    const cmx = this.length / 2 + (this.instanceSeparation * (this.instanceCount - 1)) / 2;
    const cmy = Math.cos(this.angleOffsetRad) * (parentRadius + this.getOuterRadius());
    const cmz = Math.sin(this.angleOffsetRad) * (parentRadius + this.getOuterRadius());
    return new Coord(cmx, cmy, cmz, this.getComponentMass());
  }
}

/** Java's `2.0f / 3`: a float quotient, widened to double. */
const TWO_THIRDS_FLOAT = Math.fround(2 / 3);

export class RailButton extends ExternalComponent {
  private outerDiameter = 0;
  private innerDiameter = 0;
  private totalHeight = 0;
  private flangeHeight = 0;
  private baseHeight = 0;
  private screwHeight = 0;
  private instanceCount = 1;
  private instanceSeparation = 0;
  private angleOffsetRad = Math.PI;
  private radialDistance = 0;
  /** mmrocket-sim's carrier flag: false for a button that only carries a protuberance's drag, which guides nothing. */
  launchGuide = true;

  constructor() {
    super('middle');
    this.outerDiameter = 0.0097;
    this.totalHeight = 0.0097;
    this.innerDiameter = 0.008;
    this.flangeHeight = 0.002;
    this.setBaseHeight(0.002);
    this.setInstanceSeparation(this.outerDiameter * 6);
    this.setMaterial(DELRIN);
  }

  getComponentName(): string {
    return defaultName('RailButton.RailButton');
  }

  isCompatible(_c: RocketComponent): boolean {
    return false;
  }

  getBaseHeight(): number {
    return this.baseHeight;
  }

  setAngleOffset(angle: number): void {
    const next = clampAngle(this.angleOffsetRad, angle);
    if (next === null) return;
    this.angleOffsetRad = next;
    this.fireComponentChangeEvent(AERODYNAMIC_CHANGE);
  }

  override setAxialMethod(method: AxialMethod): void {
    super.setAxialMethod(method);
    this.fireComponentChangeEvent(NONFUNCTIONAL_CHANGE);
  }

  /** RailButton.componentChanged: the stand-off is the outer radius of the nearest body tube above it. */
  override componentChanged(type: number): void {
    super.componentChanged(type);
    let parentRadius = 0;
    for (let body = this.parent; body !== null; body = body.parent) {
      if (body instanceof BodyTube) {
        parentRadius = body.getOuterRadius();
        break;
      }
    }
    this.radialDistance = parentRadius;
    this.clearCoordinateCaches();
  }

  getRotationalUnitInertia(): number {
    return 0.0;
  }

  getLongitudinalUnitInertia(): number {
    return 0.0;
  }

  /** The button's box spans its diameter along the axis. */
  override instanceBoxX(): readonly [number, number] {
    const r = this.outerDiameter / 2;
    return [Math.min(0, r, -r), Math.max(0, r, -r)];
  }

  getOuterDiameter(): number {
    return this.outerDiameter;
  }

  getAngleOffset(): number {
    return this.angleOffsetRad;
  }

  getInnerDiameter(): number {
    return this.innerDiameter;
  }

  getTotalHeight(): number {
    return this.totalHeight;
  }

  getFlangeHeight(): number {
    return this.flangeHeight;
  }

  getInnerHeight(): number {
    return this.totalHeight - this.flangeHeight - this.baseHeight;
  }

  setBaseHeight(h: number): void {
    this.baseHeight = Math.max(h, 0);
    this.baseHeight = Math.min(this.baseHeight, this.totalHeight - this.flangeHeight);
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setFlangeHeight(h: number): void {
    this.flangeHeight = Math.max(h, 0);
    this.flangeHeight = Math.min(this.flangeHeight, this.totalHeight - this.baseHeight);
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setTotalHeight(h: number): void {
    this.totalHeight = Math.max(h, this.baseHeight + this.flangeHeight);
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setScrewHeight(h: number): void {
    this.screwHeight = Math.max(h, 0);
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setInnerDiameter(d: number): void {
    this.innerDiameter = Math.min(d, this.outerDiameter);
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setOuterDiameter(d: number): void {
    this.outerDiameter = d;
    this.setInnerDiameter(this.innerDiameter);
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setInstanceSeparation(separation: number): void {
    if (equals(this.instanceSeparation, separation)) return;
    this.instanceSeparation = separation;
    this.fireComponentChangeEvent(AERODYNAMIC_CHANGE);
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
    const yOffset = Math.cos(this.angleOffsetRad) * this.radialDistance;
    const zOffset = Math.sin(this.angleOffsetRad) * this.radialDistance;
    const out: Coord[] = [];
    for (let index = 0; index < this.getInstanceCount(); index++) {
      out.push(new Coord(index * this.instanceSeparation, yOffset, zOffset));
    }
    return out;
  }

  getComponentVolume(): number {
    const volOuter = Math.PI * Math.pow(this.outerDiameter / 2, 2) * this.flangeHeight;
    const volInner = Math.PI * Math.pow(this.innerDiameter / 2, 2) * this.getInnerHeight();
    const volStandoff = Math.PI * Math.pow(this.outerDiameter / 2, 2) * this.baseHeight;
    const volScrew = TWO_THIRDS_FLOAT * Math.PI * pow2(this.outerDiameter / 2) * this.screwHeight;
    const volInstance = volOuter + volInner + volStandoff + volScrew;
    return volInstance * this.getInstanceCount();
  }

  /** The CG height above the body comes from the stacked base, inner, flange and screw volumes. */
  getComponentCG(): Coord {
    const massBase = Math.pow(this.outerDiameter / 2, 2) * this.baseHeight;
    const massInner = Math.pow(this.innerDiameter / 2, 2) * this.getInnerHeight();
    const massFlange = Math.pow(this.outerDiameter / 2, 2) * this.flangeHeight;
    const massScrew = TWO_THIRDS_FLOAT * pow2(this.outerDiameter / 2) * this.screwHeight;
    const totalMass = massFlange + massInner + massBase + massScrew;
    const baseCM = this.baseHeight / 2;
    const innerCM = this.baseHeight + this.getInnerHeight() / 2;
    const flangeCM = this.totalHeight - this.getFlangeHeight() / 2;
    const screwCM = this.totalHeight + (4 * this.screwHeight) / (3 * Math.PI);
    const heightCM =
      (massBase * baseCM + massInner * innerCM + massFlange * flangeCM + massScrew * screwCM) / totalMass;
    const parentRadius = this.parent instanceof SymmetricComponent ? this.parent.getRadiusAt(this.axialOffset) : 0;
    if (heightCM > this.totalHeight + this.screwHeight) {
      throw new Error(` bug found while computing the CG of a RailButton: ${this.name}\n height of CG: ${heightCM}`);
    }
    const cmx = (this.instanceSeparation * (this.instanceCount - 1)) / 2;
    const cmy = Math.cos(this.angleOffsetRad) * (parentRadius + heightCM);
    const cmz = Math.sin(this.angleOffsetRad) * (parentRadius + heightCM);
    return new Coord(cmx, cmy, cmz, this.getComponentMass());
  }
}
