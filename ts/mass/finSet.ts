// OpenRocket's fin sets (rocketcomponent/FinSet.java and the TrapezoidFinSet, EllipticalFinSet, FreeformFinSet and
// TubeFinSet leaves): the planform, tab and fillet centroids, integrated over the parent body's surface points the
// way FinSet does it, root cant and all. A fin's roll angle only turns it about the axis, so it never reaches x.
import {
  AERODYNAMIC_CHANGE,
  BOTH_CHANGE,
  DEFAULT_BULK,
  defaultName,
  ExternalComponent,
  MASS_CHANGE,
  NONFUNCTIONAL_CHANGE,
  asOffset,
  asPosition,
  type AxialMethod,
  type Material,
  type RocketComponent,
} from './component';
import { SHAPES, SymmetricComponent, Transition } from './body';
import {
  Coord,
  EPSILON,
  Transformation,
  clamp,
  equals,
  mmax,
  mmin,
  must,
  pow2,
  reduce2Pi,
  reducePi,
  safeSqrt,
} from './math';

export type CrossSection = 'square' | 'rounded' | 'airfoil';

/** FinSet.CrossSection.getRelativeVolume. */
const RELATIVE_VOLUME: Record<CrossSection, number> = { square: 1.0, rounded: 0.99, airfoil: 0.85 };

const MAX_CANT_RADIANS = (15.0 * Math.PI) / 180;
const MAX_ROOT_DIVISIONS = 100;
/** FinSet.minimumTabArea. */
const MINIMUM_TAB_AREA = 1.0e-8;

/** A fin outline point; FinSet works in coordinates with no weight. */
interface Pt {
  x: number;
  y: number;
}

const pt = (x: number, y: number): Pt => ({ x, y });

export abstract class FinSet extends ExternalComponent {
  private finCount = 3;
  private firstFinOffsetRadians = 0;
  private cantRadians = 0;
  protected thickness = 0.003;
  private crossSection: CrossSection = 'square';
  private tabHeight = 0;
  private tabLength = 0.05;
  private tabPosition = 0.0;
  private tabOffsetMethod: AxialMethod = 'middle';
  private tabOffset = 0.0;
  private filletMaterial: Material = DEFAULT_BULK;
  private filletRadius = 0;
  /** The airfoil section, lower case; null when none is set. */
  private airfoilSection: string | null = null;
  private airfoilLeDiamond = 0;
  private airfoilTeDiamond = 0;
  private finLeRadius = 0;
  private totalVolume = Number.NaN;
  private singlePlanformArea = Number.NaN;
  private centerOfMass: Coord = Coord.NaN;

  constructor() {
    super('bottom');
  }

  abstract getFinPoints(): Pt[];
  /** getSpan: the fin's height above the root. */
  abstract getSpan(): number;

  isCompatible(_c: RocketComponent): boolean {
    return false;
  }

  override isAfter(): boolean {
    return false;
  }

  getFinCount(): number {
    return this.finCount;
  }

  setFinCount(n: number): void {
    if (this.finCount === n) return;
    if (n < 1) n = 1;
    if (n > 8) n = 8;
    this.finCount = n;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  override getInstanceCount(): number {
    return this.finCount;
  }

  /** FinSet.getInstanceAngles: the first fin's offset, then equal steps round the body. */
  override getInstanceAngles(): number[] {
    const increment = (2 * Math.PI) / this.getFinCount();
    const result: number[] = [];
    for (let finNumber = 0; finNumber < this.getFinCount(); ++finNumber) {
      result.push(reduce2Pi(this.firstFinOffsetRadians + increment * finNumber));
    }
    return result;
  }

  /** FinSet.getInstanceOffsets: the root on the body surface, canted about the root's middle, then rolled. */
  override getInstanceOffsets(): Coord[] {
    const bodyRadius = this.getBodyRadius();
    const angles = this.getInstanceAngles();
    const localCantRotation = Transformation.translation(new Coord(this.length / 2, 0, 0))
      .applyTransformation(this.getCantRotation())
      .applyTransformation(Transformation.translation(new Coord(-this.length / 2, 0, 0)));
    const out: Coord[] = [];
    for (let instanceNumber = 0; instanceNumber < this.finCount; instanceNumber++) {
      const raw = new Coord(0, bodyRadius, 0);
      const canted = localCantRotation.transform(raw);
      out.push(Transformation.rotateX(angles[instanceNumber]!).transform(canted));
    }
    return out;
  }

  private getCantRotation(): Transformation {
    return equals(this.cantRadians, 0) ? Transformation.IDENTITY : Transformation.rotateY(this.cantRadians);
  }

  /** The base rotation turns a single fin's CG about the axis. */
  private getBaseRotation(): Transformation {
    return equals(this.firstFinOffsetRadians, 0)
      ? Transformation.IDENTITY
      : Transformation.rotateX(this.firstFinOffsetRadians);
  }

  getBodyRadius(): number {
    return this.getFinFront().y;
  }

  /** getPlanformArea: one fin's area, from the same integral as its mass. */
  getPlanformArea(): number {
    if (Number.isNaN(this.singlePlanformArea)) this.calculateCM();
    return this.singlePlanformArea;
  }

  /** getFinPointsWithRoot: the outline, then the body surface under it back to the front. */
  getFinPointsWithRoot(): Pt[] {
    return combineCurves(this.getFinPoints(), this.getRootPoints());
  }

  /** A rectangular plate of the fin's area, averaged over its two transverse axes, moved to the set's axis. */
  getLongitudinalUnitInertia(): number {
    if (Number.isNaN(this.singlePlanformArea)) this.calculateCM();
    const w = this.getLength();
    const h = this.getSpan();
    let w2: number;
    let h2: number;
    if (equals(h * w, 0)) {
      w2 = this.singlePlanformArea;
      h2 = this.singlePlanformArea;
    } else {
      w2 = (w * this.singlePlanformArea) / h;
      h2 = (h * this.singlePlanformArea) / w;
    }
    const inertia = (h2 + 2 * w2) / 24;
    if (this.finCount === 1) return inertia;
    return inertia + pow2(safeSqrt(h2) / 2 + this.getBodyRadius()) / 2;
  }

  getRotationalUnitInertia(): number {
    if (Number.isNaN(this.singlePlanformArea)) this.calculateCM();
    const w = this.getLength();
    const h = this.getSpan();
    let h2: number;
    if (equals(w * h, 0)) h2 = this.singlePlanformArea;
    else h2 = (h * this.singlePlanformArea) / w;
    const inertia = h2 / 12;
    if (this.finCount === 1) return inertia;
    return inertia + pow2(safeSqrt(h2) / 2 + this.getBodyRadius());
  }

  /** getInstanceBoundingBox: the outline's points and the root's front, x extent only. */
  override instanceBoxX(): readonly [number, number] {
    let min = Number.MAX_VALUE;
    let max = -Number.MAX_VALUE;
    for (const p of this.getFinPoints()) {
      if (min > p.x) min = p.x;
      if (max < p.x) max = p.x;
    }
    if (min > 0) min = 0;
    if (max < 0) max = 0;
    return [min, max];
  }

  setAngleOffset(angle: number): void {
    const reduced = reducePi(angle);
    if (equals(reduced, this.firstFinOffsetRadians)) return;
    this.firstFinOffsetRadians = reduced;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  getCantAngle(): number {
    return this.cantRadians;
  }

  setCantAngle(cant: number): void {
    const clamped = clamp(cant, -MAX_CANT_RADIANS, MAX_CANT_RADIANS);
    if (equals(clamped, this.cantRadians)) return;
    this.cantRadians = clamped;
    this.fireComponentChangeEvent(AERODYNAMIC_CHANGE);
  }

  getThickness(): number {
    return this.thickness;
  }

  setThickness(r: number): void {
    if (this.thickness === r) return;
    this.thickness = Math.max(r, 0);
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  getCrossSection(): CrossSection {
    return this.crossSection;
  }

  getAirfoilSection(): string | null {
    return this.airfoilSection;
  }

  setAirfoilSection(section: string | null): void {
    this.airfoilSection = section === '' ? null : section;
  }

  getAirfoilLeDiamond(): number {
    return this.airfoilLeDiamond;
  }

  setAirfoilLeDiamond(length: number): void {
    length = Math.max(length, 0);
    if (equals(this.airfoilLeDiamond, length)) return;
    this.airfoilLeDiamond = length;
  }

  getAirfoilTeDiamond(): number {
    return this.airfoilTeDiamond;
  }

  setAirfoilTeDiamond(length: number): void {
    length = Math.max(length, 0);
    if (equals(this.airfoilTeDiamond, length)) return;
    this.airfoilTeDiamond = length;
  }

  getFinLeRadius(): number {
    return this.finLeRadius;
  }

  setFinLeRadius(radius: number): void {
    radius = Math.max(radius, 0);
    if (equals(this.finLeRadius, radius)) return;
    this.finLeRadius = radius;
  }

  setCrossSection(cs: CrossSection): void {
    if (this.crossSection === cs) return;
    this.crossSection = cs;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  // ---- tabs ----

  getTabHeight(): number {
    return this.tabHeight;
  }

  setTabHeight(newTabHeight: number, validateTabHeight = true): void {
    if (equals(this.tabHeight, mmax(newTabHeight, 0))) return;
    this.tabHeight = newTabHeight;
    if (validateTabHeight) this.tabHeight = Math.min(this.tabHeight, this.getMaxTabHeight());
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  getTabLength(): number {
    return this.tabLength;
  }

  setTabLength(lengthRequest: number, updateTabPosition = true): void {
    if (equals(this.tabLength, mmax(lengthRequest, 0))) return;
    this.tabLength = lengthRequest;
    if (updateTabPosition) this.updateTabPosition();
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  updateTabPosition(): void {
    this.tabPosition = asPosition(this.tabOffsetMethod, this.tabOffset, this.tabLength, this.length);
  }

  setTabOffset(offset: number): void {
    this.tabOffset = offset;
    this.updateTabPosition();
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  setTabOffsetMethod(method: AxialMethod): void {
    this.tabOffsetMethod = method;
    this.tabOffset = asOffset(method, this.tabPosition, this.tabLength, this.length);
    this.fireComponentChangeEvent(NONFUNCTIONAL_CHANGE);
  }

  private getTabFrontEdge(): number {
    return this.tabPosition;
  }

  protected getTabTrailingEdge(): number {
    return this.tabPosition + this.tabLength;
  }

  /** The tab may reach no deeper than the parent's radius at either of its ends. */
  getMaxTabHeight(): number {
    const front = this.getParentRadiusAtFin(this.getTabFrontEdge());
    const trailing = this.getParentRadiusAtFin(this.getTabTrailingEdge());
    if (front !== null && trailing !== null) return mmin(front, trailing);
    return Number.MAX_VALUE;
  }

  private getParentRadiusAtFin(xFromFinFront: number): number | null {
    if (!(this.parent instanceof SymmetricComponent)) return null;
    const finFront = this.getFinFront();
    return this.parent.getRadiusAt(finFront.x + xFromFinFront);
  }

  /** FinSet.validateFinTabLength: a tab may not run past the fin's trailing edge. */
  protected validateFinTabLength(): void {
    const xTabBack = this.getTabTrailingEdge();
    if (this.length < xTabBack) this.tabLength -= xTabBack - this.length;
    this.tabLength = Math.max(0, this.tabLength);
  }

  /** FinSet is RadiusPositionable with a bounding radius of 0. */
  override boundingRadius(): number {
    return 0.0;
  }

  private hasTab(): boolean {
    return this.getTabHeight() > 0 && this.getTabLength() > 0;
  }

  private isTabTrivial(): boolean {
    return MINIMUM_TAB_AREA > this.getTabLength() * this.getTabHeight();
  }

  // ---- fillets ----

  setFilletMaterial(mat: Material): void {
    if (mat.type !== 'bulk') throw new Error(`ExternalComponent requires a bulk material type=${mat.type}`);
    if (this.filletMaterial.equals(mat)) return;
    this.filletMaterial = mat;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  setFilletRadius(r: number): void {
    if (equals(this.filletRadius, r)) return;
    this.filletRadius = r;
    this.fireComponentChangeEvent(MASS_CHANGE);
  }

  // ---- mass ----

  override getComponentMass(): number {
    if (this.centerOfMass.isNaN()) this.calculateCM();
    return this.centerOfMass.w;
  }

  getComponentVolume(): number {
    if (Number.isNaN(this.totalVolume)) this.calculateCM();
    return this.totalVolume;
  }

  /** Every fin's mass at the CG of one fin, x from the fin set's front. */
  getComponentCG(): Coord {
    if (this.centerOfMass.isNaN()) this.calculateCM();
    return this.centerOfMass;
  }

  override componentChanged(type: number): void {
    if ((type & (AERODYNAMIC_CHANGE | MASS_CHANGE)) !== 0) {
      this.centerOfMass = Coord.NaN;
      this.totalVolume = Number.NaN;
      this.singlePlanformArea = Number.NaN;
    }
    super.componentChanged(type);
  }

  private calculateCM(): void {
    const density = this.material.density;
    const wettedCentroid = this.calculateSinglePlanformCentroid();
    this.singlePlanformArea = wettedCentroid.w;
    const wettedVolume = wettedCentroid.w * this.thickness * RELATIVE_VOLUME[this.crossSection];
    const finBulkMass = wettedVolume * density;
    const wettedCM = wettedCentroid.setWeight(finBulkMass);

    const tabCentroid = this.calculateTabCentroid();
    const tabVolume = tabCentroid.w * this.thickness;
    const tabMass = tabVolume * density;
    const tabCM = tabCentroid.setWeight(tabMass);

    const filletCentroid = this.calculateFilletVolumeCentroid();
    const filletVolume = filletCentroid.w;
    const filletMass = filletVolume * this.filletMaterial.density;
    const filletCM = filletCentroid.setWeight(filletMass);

    this.totalVolume = (wettedVolume + tabVolume + filletVolume) * this.finCount;
    const eachFinMass = finBulkMass + tabMass + filletMass;
    const eachFinCenterOfMass = wettedCM.average(tabCM).average(filletCM).setWeight(eachFinMass);
    // A single fin is turned about the axis by its base rotation; more fins average out to the axis.
    if (this.finCount === 1) this.centerOfMass = this.getBaseRotation().transform(eachFinCenterOfMass);
    else this.centerOfMass = eachFinCenterOfMass.setY(0.0).setWeight(eachFinMass * this.finCount);
  }

  private symmetricParent(): SymmetricComponent | null {
    if (this.parent === null) return null;
    if (!(this.parent instanceof SymmetricComponent)) {
      throw new Error(`${this.parent.getComponentName()} cannot be cast to SymmetricComponent`);
    }
    return this.parent;
  }

  /** getFinFront: the fin's front, x in the parent's frame, y the parent's radius there. */
  getFinFront(): Pt {
    const xFinFront = this.getAxialFront();
    const parent = this.symmetricParent();
    if (parent === null) return pt(0, 0);
    return pt(xFinFront, parent.getRadiusAt(xFinFront));
  }

  private calculateSinglePlanformCentroid(): Coord {
    const finLead = this.getFinFront();
    const xFinTrail = finLead.x + this.getLength();
    const upperCurve = translatePoints(this.getFinPoints(), 0, finLead.y);
    const lowerCurve = this.getMountPoints(finLead.x, xFinTrail, -finLead.x, 0);
    return calculateCurveIntegral(combineCurves(upperCurve, lowerCurve));
  }

  private calculateTabCentroid(): Coord {
    if (!(this.parent instanceof SymmetricComponent) || this.isTabTrivial()) return Coord.ZERO;
    const xTabFront_fin = this.getTabFrontEdge();
    const xTabTrail_fin = this.getTabTrailingEdge();
    const finFront = this.getFinFront();
    const xFinFront_body = finFront.x;
    const xTabFront_body = xFinFront_body + xTabFront_fin;
    const xTabTrail_body = xFinFront_body + xTabTrail_fin;
    const upperCurve = this.getMountPoints(xTabFront_body, xTabTrail_body, -xFinFront_body, 0);
    const lowerCurve = translatePoints(this.getTabPointsWithRoot(), 0.0, this.getFinFront().y);
    return calculateCurveIntegral(combineCurves(upperCurve, lowerCurve));
  }

  private calculateFilletVolumeCentroid(): Coord {
    if (this.filletRadius === 0 || this.parent === null || !(this.parent instanceof SymmetricComponent)) {
      return Coord.ZERO;
    }
    const mountPoints = this.getRootPoints();
    const sym = this.parent;
    const finLead = this.getFinFront();
    const xFinEnd = finLead.x + this.getLength();
    const rootPoints = this.getMountPoints(finLead.x, xFinEnd, -finLead.x, -finLead.y);
    if (rootPoints.length === 0) return Coord.ZERO;
    let filletVolumeCentroid = Coord.ZERO;
    let prev = mountPoints[0]!;
    for (let index = 1; index < mountPoints.length; index++) {
      const cur = mountPoints[index]!;
      const xAvg = (prev.x + cur.x) / 2;
      const bodyRadius = sym.getRadiusAt(xAvg);
      const segmentCrossSection = calculateFilletCrossSection(this.filletRadius, bodyRadius).setX(xAvg);
      const dx = cur.x - prev.x;
      const dy = cur.y - prev.y;
      // Geo2D.distance, the engine's shim of it.
      const segmentLength = Math.sqrt(dx * dx + dy * dy);
      const segmentVolume = segmentLength * segmentCrossSection.w;
      filletVolumeCentroid = filletVolumeCentroid.average(segmentCrossSection.setWeight(segmentVolume));
      prev = cur;
    }
    if (this.finCount === 1) return Transformation.rotateX(this.firstFinOffsetRadians).transform(filletVolumeCentroid);
    return filletVolumeCentroid.setY(0.0);
  }

  /** getRootPoints: the body surface under the fin, relative to the fin front and the axis. */
  protected getRootPoints(maximumBodyDivisionCount = MAX_ROOT_DIVISIONS): Pt[] {
    if (this.parent === null) return [pt(0, 0)];
    const finLead = this.getFinFront();
    const xFinEnd = finLead.x + this.getLength();
    return this.getMountPoints(finLead.x, xFinEnd, -finLead.x, -finLead.y, maximumBodyDivisionCount);
  }

  private getMountPoints(
    xStart: number,
    xEnd: number,
    xOffset: number,
    yOffset: number,
    maximumBodyDivisionCount = MAX_ROOT_DIVISIONS,
  ): Pt[] {
    const parent = this.symmetricParent();
    if (parent === null) return [pt(0, 0)];
    let divisionCount = 1;
    const intervalLength = xEnd - xStart;
    if (!equals(this.getCantAngle(), 0) || (parent instanceof Transition && parent.getShapeType() !== SHAPES.conical)) {
      // FinSet's 2.5 mm step on a curved or canted root, capped.
      const xWidth = 0.0025;
      divisionCount = Math.trunc(Math.ceil(intervalLength / xWidth));
      divisionCount = Math.min(maximumBodyDivisionCount, divisionCount);
    }
    const xIncrement = intervalLength / divisionCount;
    let xCurr = xStart;
    const points: Pt[] = [];
    for (let index = 0; index < divisionCount + 1; index++) {
      let yCurr = parent.getRadiusAt(xCurr);
      const dy = this.getFinCantYOffset(xStart, xEnd, xCurr);
      yCurr += dy;
      points.push(pt(xCurr, yCurr));
      xCurr += xIncrement;
    }
    const parentLength = parent.getLength();
    if (xStart < 0 && xEnd > 0) insertPointByX(points, 0, points[0]!.y);
    if (xEnd > parentLength && xStart < parentLength)
      insertPointByX(points, parentLength, points[points.length - 1]!.y);
    let rootPoints = points;
    const lastIndex = rootPoints.length - 1;
    if (Math.abs(rootPoints[lastIndex]!.x - parent.getLength()) < EPSILON) {
      rootPoints[lastIndex] = pt(parent.getLength(), rootPoints[lastIndex]!.y);
    }
    if (Math.abs(xOffset) + Math.abs(yOffset) > EPSILON) rootPoints = translatePoints(rootPoints, xOffset, yOffset);
    return rootPoints;
  }

  private getFinCantYOffset(xStart: number, xEnd: number, xCurr: number): number {
    const parent = must(this.symmetricParent(), 'fin parent body');
    const cantAngle = this.getCantAngle();
    const parentLength = parent.getLength();
    if (equals(cantAngle, 0) || (xStart > parentLength && xEnd > parentLength) || (xStart < 0 && xEnd < 0)) {
      return 0;
    }
    let x = Math.max(xCurr, 0);
    x = Math.min(x, parent.getLength());
    const xCenter = (xStart + xEnd) / 2;
    const dx = x - xCenter;
    const xCurrRot = xCenter + dx * Math.abs(Math.cos(cantAngle));
    const radiusRot = parent.getRadiusAt(xCurrRot);
    const dz = Math.abs(Math.sin(cantAngle)) * dx;
    let dy: number;
    if (dz >= radiusRot) dy = 0;
    else dy = radiusRot - Math.sqrt(Math.pow(radiusRot, 2) - Math.pow(dz, 2));
    return -dy;
  }

  private getTabPointsWithRoot(): Pt[] {
    if (!this.hasTab()) return [];
    const xTabFront = this.getTabFrontEdge();
    const xTabTrail = this.getTabTrailingEdge();
    const rootPoints: Pt[] = [];
    for (const point of this.getRootPoints()) {
      if (point.x > xTabFront && point.x < xTabTrail) rootPoints.push(point);
    }
    const tabPoints = this.getTabPoints();
    rootPoints.unshift(pt(tabPoints[0]!.x, tabPoints[0]!.y));
    return combineCurves(tabPoints, rootPoints);
  }

  private getTabPoints(): Pt[] {
    const xTabFront = this.getTabFrontEdge();
    const xTabTrail = this.getTabTrailingEdge();
    const finFront = this.getFinFront();
    const body = this.symmetricParent();
    let yTabFront = Number.NaN;
    let yTabTrail = Number.NaN;
    let yTabBottom = Number.NaN;
    if (body !== null) {
      yTabFront = body.getRadiusAt(finFront.x + xTabFront) - finFront.y;
      yTabTrail = body.getRadiusAt(finFront.x + xTabTrail) - finFront.y;
      yTabBottom = mmin(yTabFront, yTabTrail) - this.tabHeight;
    }
    return [pt(xTabFront, yTabFront), pt(xTabFront, yTabBottom), pt(xTabTrail, yTabBottom), pt(xTabTrail, yTabTrail)];
  }
}

function translatePoints(inp: readonly Pt[], xDelta: number, yDelta: number): Pt[] {
  return inp.map((p) => pt(p.x + xDelta, p.y + yDelta));
}

/** The first curve forward, then the second backward: one closed outline. */
function combineCurves(c1: readonly Pt[], c2: readonly Pt[]): Pt[] {
  return [...c1, ...[...c2].reverse()];
}

function insertPointByX(points: Pt[], x: number, y: number): void {
  for (const point of points) if (Math.abs(point.x - x) < EPSILON) return;
  let insertIndex = 0;
  while (insertIndex < points.length && points[insertIndex]!.x < x) insertIndex++;
  points.splice(insertIndex, 0, pt(x, y));
}

/** FinSet.calculateCurveIntegral: the area under a closed outline as trapezoids, and their centroid. */
function calculateCurveIntegral(points: readonly Pt[]): Coord {
  let centroidSum = new Coord(0);
  if (points.length === 0) return centroidSum;
  let prev = points[0]!;
  for (let index = 1; index < points.length; index++) {
    const cur = points[index]!;
    const deltaX = cur.x - prev.x;
    const yAvg = (cur.y + prev.y) * 0.5;
    const areaIncrement = deltaX * yAvg;
    if (equals(0, areaIncrement)) {
      prev = cur;
      continue;
    }
    const common = 1 / (3 * (cur.y + prev.y));
    const xCtr = common * (prev.x * (2 * prev.y + cur.y) + cur.x * (2 * cur.y + prev.y));
    const yCtr = common * (cur.y * prev.y + Math.pow(cur.y, 2) + Math.pow(prev.y, 2));
    centroidSum = centroidSum.average(new Coord(xCtr, yCtr, 0, areaIncrement));
    prev = cur;
  }
  if (centroidSum.w < 0) {
    centroidSum = new Coord(centroidSum.x, -centroidSum.y, centroidSum.z, Math.abs(centroidSum.w));
  }
  return centroidSum;
}

function calculateFilletCrossSection(filletRadius: number, bodyRadius: number): Coord {
  const hypotenuse = filletRadius + bodyRadius;
  const innerArcAngle = Math.asin(filletRadius / hypotenuse);
  const outerArcAngle = Math.acos(filletRadius / hypotenuse);
  const triangleArea = (Math.tan(outerArcAngle) * filletRadius * filletRadius) / 2;
  let crossSectionArea =
    triangleArea - (outerArcAngle * filletRadius * filletRadius) / 2 - (innerArcAngle * bodyRadius * bodyRadius) / 2;
  if (Number.isNaN(crossSectionArea)) crossSectionArea = 0.0;
  else crossSectionArea *= 2;
  const yCentroid = bodyRadius + filletRadius / 5;
  return new Coord(0, yCentroid, 0, crossSectionArea);
}

export class TrapezoidFinSet extends FinSet {
  private tipChord = 0;
  private height = 0;
  private sweep = 0;

  constructor(fins = 3, rootChord = 0.05, tipChord = 0.05, sweep = 0.025, height = 0.03) {
    super();
    this.setFinCount(fins);
    this.length = rootChord;
    this.tipChord = tipChord;
    this.sweep = sweep;
    this.height = height;
  }

  getComponentName(): string {
    return defaultName('TrapezoidFinSet.TrapezoidFinSet');
  }

  getSpan(): number {
    return this.height;
  }

  getRootChord(): number {
    return this.length;
  }

  getTipChord(): number {
    return this.tipChord;
  }

  getSweep(): number {
    return this.sweep;
  }

  getFinPoints(): Pt[] {
    const points: Pt[] = [pt(0, 0), pt(this.sweep, this.height)];
    if (this.tipChord > 0.0001) points.push(pt(this.sweep + this.tipChord, this.height));
    points.push(pt(mmax(this.length, 0.0001), 0));
    const rootPoints = this.getRootPoints();
    if (rootPoints.length > 1) {
      points[0] = pt(rootPoints[0]!.x, rootPoints[0]!.y);
      points[points.length - 1] = pt(rootPoints[rootPoints.length - 1]!.x, rootPoints[rootPoints.length - 1]!.y);
    }
    return points;
  }
}

/** EllipticalFinSet's outline: 31 points on a half ellipse, ends pinned to the root. */
const ELLIPSE_POINTS = 31;
const ELLIPSE_X: number[] = [];
const ELLIPSE_Y: number[] = [];
for (let i = 0; i < ELLIPSE_POINTS; i++) {
  const a = (Math.PI * (ELLIPSE_POINTS - 1 - i)) / (ELLIPSE_POINTS - 1);
  ELLIPSE_X.push((Math.cos(a) + 1) / 2);
  ELLIPSE_Y.push(Math.sin(a));
}
ELLIPSE_X[0] = 0;
ELLIPSE_Y[0] = 0;
ELLIPSE_X[ELLIPSE_POINTS - 1] = 1;
ELLIPSE_Y[ELLIPSE_POINTS - 1] = 0;

export class EllipticalFinSet extends FinSet {
  private height = 0.05;

  constructor() {
    super();
    this.length = 0.05;
  }

  getComponentName(): string {
    return defaultName('EllipticalFinSet.Ellipticalfinset');
  }

  getSpan(): number {
    return this.height;
  }

  setHeight(height: number): void {
    if (equals(this.height, height)) return;
    this.height = height;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setLength(length: number): void {
    if (equals(this.length, length)) return;
    this.length = length;
    this.validateFinTabLength();
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  getFinPoints(): Pt[] {
    const len = mmax(this.length, 0.0001);
    const points: Pt[] = [];
    for (let i = 0; i < ELLIPSE_POINTS; i++) points.push(pt(ELLIPSE_X[i]! * len, ELLIPSE_Y[i]! * this.height));
    pinEndsToRoot(points, this.getRootPoints());
    return points;
  }
}

/** The first and last outline points move onto the body surface, as every FinSet.getFinPoints does. */
function pinEndsToRoot(points: Pt[], rootPoints: readonly Pt[]): void {
  if (rootPoints.length > 1) {
    points[0] = pt(rootPoints[0]!.x, rootPoints[0]!.y);
    points[points.length - 1] = pt(rootPoints[rootPoints.length - 1]!.x, rootPoints[rootPoints.length - 1]!.y);
  }
}

/** FreeformFinSet's limits: points past 2.5 m are pulled in; shifts under 1e-12 are ignored. */
const SNAP_LARGER_THAN = 2.5;
const IGNORE_SMALLER_THAN = 1.0e-12;

/** Geo2D.relativeCCW (the engine's shim). */
function relativeCCW(x1: number, y1: number, x2: number, y2: number, px: number, py: number): number {
  x2 -= x1;
  y2 -= y1;
  px -= x1;
  py -= y1;
  let ccw = px * y2 - py * x2;
  if (ccw === 0.0) {
    ccw = px * x2 + py * y2;
    if (ccw > 0.0) {
      px -= x2;
      py -= y2;
      ccw = px * x2 + py * y2;
      if (ccw < 0.0) ccw = 0.0;
    }
  }
  return ccw < 0.0 ? -1 : ccw > 0.0 ? 1 : 0;
}

/** Geo2D.segmentsIntersect. */
function segmentsIntersect(
  x1: number,
  y1: number,
  x2: number,
  y2: number,
  x3: number,
  y3: number,
  x4: number,
  y4: number,
): boolean {
  return (
    relativeCCW(x1, y1, x2, y2, x3, y3) * relativeCCW(x1, y1, x2, y2, x4, y4) <= 0 &&
    relativeCCW(x3, y3, x4, y4, x1, y1) * relativeCCW(x3, y3, x4, y4, x2, y2) <= 0
  );
}

/**
 * FreeformFinSet: its outline is clamped to the body surface on every update pass (FreeformFinSet.update), which
 * also re-derives its length and can move its axial offset when the first or last point moves.
 */
export class FreeformFinSet extends FinSet {
  private points: Pt[] = [pt(0, 0), pt(0.025, 0.05), pt(0.075, 0.05), pt(0.05, 0)];
  private outlineRefused = false;

  constructor() {
    super();
    this.length = 0.05;
  }

  getComponentName(): string {
    return defaultName('FreeformFinSet.FreeformFinSet');
  }

  override isFreeformFinSet(): boolean {
    return true;
  }

  /** The highest point, less the trailing point's depth below the root (if any). */
  getSpan(): number {
    let max = 0;
    for (const c of this.points) if (c.y > max) max = c.y;
    return max - Math.min(this.points[this.points.length - 1]!.y, 0);
  }

  isOutlineRefused(): boolean {
    return this.outlineRefused;
  }

  /** setPoints: moved so the first point is the origin, snapped, and rolled back if the outline crosses itself. */
  setPoints(newPoints: readonly Pt[], validateFinTab = true): void {
    const p0 = newPoints[0]!;
    const dx = p0.x * -1;
    const dy = p0.y * -1;
    let moved: Pt[];
    // Coordinate.length2 of the shift, z included.
    if (IGNORE_SMALLER_THAN < dx * dx + dy * dy + 0) moved = newPoints.map((p) => pt(p.x + dx, p.y + dy));
    else moved = [...newPoints];
    for (let i = 0; i < moved.length; ++i) {
      const p = moved[i]!;
      if (p.x > SNAP_LARGER_THAN) moved[i] = pt(SNAP_LARGER_THAN, p.y);
      // From the unsnapped point, as OpenRocket does: a y snap undoes an x snap.
      if (p.y > SNAP_LARGER_THAN) moved[i] = pt(p.x, SNAP_LARGER_THAN);
    }
    const pointsCopy = this.points;
    const lengthCopy = this.length;
    this.points = moved;
    this.updateFreeform(validateFinTab);
    this.outlineRefused = this.intersects();
    if (this.outlineRefused) {
      this.points = pointsCopy;
      this.length = lengthCopy;
    }
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  getFinPoints(): Pt[] {
    const points = [...this.points];
    pinEndsToRoot(points, this.getRootPoints());
    return points;
  }

  override update(): void {
    this.updateFreeform(true);
  }

  private updateFreeform(validateFinTab: boolean): void {
    const oldLength = this.length;
    this.length = this.points[this.points.length - 1]!.x - this.points[0]!.x;
    this.setAxialOffsetWith(this.axialMethod, this.axialOffset);
    if (this.parent !== null) {
      this.clampFirstPoint();
      for (let i = 1; i < this.points.length - 1; i++) this.clampInteriorPoint(i);
      this.clampLastPoint(0);
      if (oldLength !== this.length && validateFinTab) this.validateFinTabLength();
    }
  }

  private body(): SymmetricComponent {
    if (!(this.parent instanceof SymmetricComponent)) {
      throw new Error(`${this.parent?.getComponentName() ?? 'null'} cannot be cast to SymmetricComponent`);
    }
    return this.parent;
  }

  /** A first point off the origin moves the whole outline (and a TOP or MIDDLE fin set) to put it back. */
  private clampFirstPoint(): void {
    const body = this.body();
    const finFront = this.getFinFront();
    const p0 = this.points[0]!;
    // Coordinate.ZERO.equals(p0): each coordinate within MathUtil.equals of zero.
    if (!(equals(0, p0.x) && equals(0, p0.y))) {
      let xDelta = p0.x;
      const xTrail = this.points[this.points.length - 1]!.x;
      if (xDelta > xTrail) xDelta = xTrail;
      const yDelta = body.getRadiusAt(finFront.x + xDelta) - finFront.y;
      this.points[0] = pt(0, 0);
      for (let index = 1; index < this.points.length; ++index) {
        const old = this.points[index]!;
        this.points[index] = pt(old.x + -xDelta, old.y + -yDelta);
      }
      if (this.axialMethod === 'top') {
        this.axialOffset = this.axialOffset + xDelta;
        this.positionX = this.positionX + xDelta;
      } else if (this.axialMethod === 'middle') {
        this.axialOffset = this.axialOffset + xDelta / 2;
      }
    }
    this.length = this.points[this.points.length - 1]!.x;
  }

  /** An interior point over the body is lifted to its surface. */
  private clampInteriorPoint(index: number): void {
    const sym = this.body();
    const finFront = this.getFinFront();
    const xBodyFront = -finFront.x;
    const xBodyBack = xBodyFront + sym.getLength();
    const prior = this.points[index]!;
    if (xBodyFront <= prior.x && prior.x <= xBodyBack) {
      const yBody = sym.getRadiusAt(prior.x + finFront.x) - finFront.y;
      if (yBody > prior.y) this.points[index] = pt(prior.x, yBody);
    }
  }

  /** The last point sits on the body surface. */
  private clampLastPoint(xDelta: number): void {
    const body = this.body();
    const finFront = this.getFinFront();
    const lastIndex = this.points.length - 1;
    const last = this.points[lastIndex]!;
    const yBody = body.getRadiusAt(finFront.x + last.x) - finFront.y;
    const yDelta = yBody - last.y;
    if (IGNORE_SMALLER_THAN < Math.abs(yDelta)) this.points[lastIndex] = pt(last.x, yBody);
    if (IGNORE_SMALLER_THAN < Math.abs(xDelta)) {
      this.length = this.points[lastIndex]!.x;
      if (this.axialMethod === 'middle') this.axialOffset = this.axialOffset + xDelta / 2;
      else if (this.axialMethod === 'bottom') this.axialOffset = this.axialOffset + xDelta;
    }
  }

  private intersects(): boolean {
    for (let index = 0; index < this.points.length - 1; ++index) if (this.intersectsAt(index)) return true;
    return false;
  }

  private intersectsAt(targetIndex: number): boolean {
    const pts = this.points;
    const t1 = pts[targetIndex]!;
    const t2 = pts[targetIndex + 1]!;
    for (let comparisonIndex = targetIndex + 1; comparisonIndex < pts.length - 1; ++comparisonIndex) {
      if (2 > Math.abs(targetIndex - comparisonIndex)) continue;
      const c1 = pts[comparisonIndex]!;
      const c2 = pts[comparisonIndex + 1]!;
      // The closing edge may meet the first point (Geo2D.distance under 1e-12).
      if (0 === targetIndex && pts.length === comparisonIndex + 2) {
        const dx = c2.x - t1.x;
        const dy = c2.y - t1.y;
        if (IGNORE_SMALLER_THAN > Math.abs(Math.sqrt(dx * dx + dy * dy))) continue;
      }
      if (segmentsIntersect(t1.x, t1.y, t2.x, t2.y, c1.x, c1.y, c2.x, c2.y)) return true;
    }
    return false;
  }
}

/** TubeFinSet's default outer radius, before it is set or made automatic. */
const TUBE_FIN_DEFAULT_RADIUS = 0.025;

/**
 * TubeFinSet: a ring of tubes on the body. Its automatic radius touches its neighbors (or the body, under three
 * tubes), and its wall is NaN until set, in which case its mass is NaN as in OpenRocket.
 */
export class TubeFinSet extends ExternalComponent {
  private autoRadius = true;
  private outerRadius = TUBE_FIN_DEFAULT_RADIUS;
  private thickness = Number.NaN;
  private fins = 6;
  private firstFinOffsetRadians = 0;

  constructor() {
    super('bottom');
    this.length = 0.1;
  }

  getComponentName(): string {
    return defaultName('TubeFinSet.TubeFinSet');
  }

  isCompatible(_c: RocketComponent): boolean {
    return false;
  }

  override isAfter(): boolean {
    return false;
  }

  override onAttachedToBodyTube(tubeThickness: () => number): void {
    if (Number.isNaN(this.getThickness())) this.setThickness(tubeThickness());
  }

  setLength(length: number): void {
    if (equals(this.length, length)) return;
    this.length = length;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  getOuterRadius(): number {
    if (this.autoRadius) return this.fins < 3 ? this.getBodyRadius() : this.getTouchingRadius();
    return this.outerRadius;
  }

  /**
   * Java's `r *= sin / (1 - sin)`, followed in the source's order: r * (sin / (1 - sin)). The TeaVM JavaScript build
   * (or-js) evaluates `(r * sin) / (1 - sin)` and can differ by rounding.
   */
  getFinCount(): number {
    return this.fins;
  }

  /** getTubeSeparation: twice the gap to the touching radius; negative when the tubes overlap. */
  getTubeSeparation(): number {
    return 2.0 * (this.getTouchingRadius() - this.getOuterRadius());
  }

  private getTouchingRadius(): number {
    const r = this.getBodyRadius();
    const finSep = Math.PI / this.fins;
    return r * (Math.sin(finSep) / (1.0 - Math.sin(finSep)));
  }

  setOuterRadius(radius: number): void {
    if (this.outerRadius === radius && this.autoRadius === false) return;
    this.autoRadius = false;
    this.outerRadius = Math.max(radius, 0);
    if (this.thickness > this.outerRadius) this.thickness = this.outerRadius;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setOuterRadiusAutomatic(auto: boolean): void {
    if (this.autoRadius === auto) return;
    this.autoRadius = auto;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  getInnerRadius(): number {
    return Math.max(this.getOuterRadius() - this.thickness, 0);
  }

  getThickness(): number {
    return Math.min(this.thickness, this.getOuterRadius());
  }

  setThickness(thickness: number): void {
    if (this.thickness === thickness) return;
    this.thickness = clamp(thickness, 0, this.getOuterRadius());
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setFinCount(n: number): void {
    if (this.fins === n) return;
    if (n < 1) n = 1;
    if (n > 8) n = 8;
    this.fins = n;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  setBaseRotation(r: number): void {
    const reduced = reducePi(r);
    if (equals(reduced, this.firstFinOffsetRadians)) return;
    this.firstFinOffsetRadians = reduced;
    this.fireComponentChangeEvent(BOTH_CHANGE);
  }

  override setAxialMethod(method: AxialMethod): void {
    super.setAxialMethod(method);
    this.fireComponentChangeEvent(NONFUNCTIONAL_CHANGE);
  }

  override getInstanceCount(): number {
    return this.fins;
  }

  override getInstanceAngles(): number[] {
    const increment = (2 * Math.PI) / this.fins;
    const result: number[] = [];
    for (let finNumber = 0; finNumber < this.fins; ++finNumber) {
      result.push(reduce2Pi(this.firstFinOffsetRadians + increment * finNumber));
    }
    return result;
  }

  /** Each tube sits on the body surface, rolled to its angle. */
  override getInstanceOffsets(): Coord[] {
    const bodyRadius = this.getBodyRadius();
    const angles = this.getInstanceAngles();
    const out: Coord[] = [];
    for (let i = 0; i < this.fins; i++)
      out.push(Transformation.rotateX(angles[i]!).transform(new Coord(0, bodyRadius, 0)));
    return out;
  }

  /** TubeFinSet's parallel-axis shift uses its axial offset value, as OpenRocket does. */
  getLongitudinalUnitInertia(): number {
    const inertia = (3 * (pow2(this.getOuterRadius()) + pow2(this.getInnerRadius())) + pow2(this.getLength())) / 12;
    if (this.fins === 1) return inertia;
    let totalInertia = 0.0;
    for (let i = 0; i < this.fins; i++) totalInertia += inertia + pow2(this.axialOffset);
    return totalInertia;
  }

  getRotationalUnitInertia(): number {
    const iCenterMass = (pow2(this.getInnerRadius()) + pow2(this.getOuterRadius())) / 2;
    if (this.fins === 1) return iCenterMass;
    return this.fins * (iCenterMass + pow2(this.getOuterRadius()) + this.getBodyRadius());
  }

  override instanceBoxX(): readonly [number, number] {
    this.getOuterRadius();
    return [Math.min(0, this.length), Math.max(0, this.length)];
  }

  /** The radius of the nearest body part above it, at this set's front in its parent's frame. */
  getBodyRadius(): number {
    let s = this.parent;
    const x = this.positionX;
    while (s !== null) {
      if (s instanceof SymmetricComponent) return s.getRadiusAt(x);
      s = s.parent;
    }
    return 0;
  }

  override boundingRadius(): number {
    return this.getBodyRadius() + this.getOuterRadius();
  }

  getComponentVolume(): number {
    const or = this.getOuterRadius();
    const ir = this.getInnerRadius();
    let volume = or * or - ir * ir;
    volume *= Math.PI;
    volume *= this.length;
    volume *= this.fins;
    return volume;
  }

  /** One tube sits off the axis, turned by the base rotation; more average out to the axis. */
  getComponentCG(): Coord {
    const mass = this.getComponentMass();
    const halfLength = this.length / 2;
    const rotation = equals(this.firstFinOffsetRadians, 0)
      ? Transformation.IDENTITY
      : Transformation.rotateX(this.firstFinOffsetRadians);
    if (this.fins === 1) {
      return rotation.transform(new Coord(halfLength, this.getOuterRadius() + this.getBodyRadius(), 0, mass));
    }
    return rotation.transform(new Coord(halfLength, 0, 0, mass));
  }
}
